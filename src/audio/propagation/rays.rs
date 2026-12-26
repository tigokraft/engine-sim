//! The rays of one source, read and filtered eight at a time.
//!
//! Every ray keeps its own allpass state and only looks at the delay lines, so
//! the rays of a source do not depend on each other. They are laid out in lanes
//! of [`WIDTH`], one array for each coefficient and state, and every step is a
//! loop over such an array: the compiler turns those into vector instructions
//! on any processor that has them, and there is nothing to choose at run time.
//!
//! What is heard must not depend on the layout. The lanes do the arithmetic of
//! the filters they stand for, operation by operation, and add the rays of a
//! fan up in their order, so the output is that of one ray after another to the
//! last bit.

use super::{Fan, Ray, RAYS};
use crate::audio::car_body::SHELVES;
use crate::audio::filters::{flush, DelayLine};

/// Rays in a lane.
const WIDTH: usize = 8;
/// Lanes that hold every ray of a source.
const LANES: usize = (4 * RAYS).div_ceil(WIDTH);

type Row = [f32; WIDTH];

/// One value for each ray of a lane.
#[inline(always)]
fn row(value: impl Fn(usize) -> f32) -> Row {
    let mut out = [0.0; WIDTH];
    for (i, out) in out.iter_mut().enumerate() {
        *out = value(i);
    }
    out
}

/// A one-pole lowpass for each ray.
#[derive(Debug, Clone, Copy)]
struct Poles {
    a: Row,
    z: Row,
}

impl Poles {
    const EMPTY: Self = Self {
        a: [0.0; WIDTH],
        z: [0.0; WIDTH],
    };

    #[inline(always)]
    fn next(&self, x: &Row) -> Row {
        row(|i| flush(self.z[i] + (x[i] - self.z[i]) * self.a[i]))
    }
}

/// A first-order shelf for each ray.
#[derive(Debug, Clone, Copy)]
struct Shelves {
    b0: Row,
    b1: Row,
    a1: Row,
    z: Row,
}

/// Up to [`WIDTH`] rays, from any of the source's fans. The rest of a lane
/// filters silence.
#[derive(Debug, Clone, Copy)]
struct Lane {
    /// Which line each ray reads, in the order of the fans.
    line: [usize; WIDTH],
    /// How far back its tap is [samples].
    back: [usize; WIDTH],
    /// The delay of a ray too close for the allpass, which is read linearly.
    near: [Option<f32>; WIDTH],
    any_near: bool,
    allpass: Row,
    allpass_x: Row,
    allpass_y: Row,
    /// Whether the ray comes off the road.
    off_road: [bool; WIDTH],
    any_off_road: bool,
    road: Poles,
    beam: Poles,
    air: Poles,
    body_gain: Row,
    shelves: [Shelves; SHELVES],
    gain: Row,
}

impl Lane {
    const EMPTY: Self = Self {
        line: [0; WIDTH],
        back: [1; WIDTH],
        near: [None; WIDTH],
        any_near: false,
        allpass: [0.0; WIDTH],
        allpass_x: [0.0; WIDTH],
        allpass_y: [0.0; WIDTH],
        off_road: [false; WIDTH],
        any_off_road: false,
        road: Poles::EMPTY,
        beam: Poles::EMPTY,
        air: Poles::EMPTY,
        body_gain: [0.0; WIDTH],
        shelves: [Shelves {
            b0: [0.0; WIDTH],
            b1: [0.0; WIDTH],
            a1: [0.0; WIDTH],
            z: [0.0; WIDTH],
        }; SHELVES],
        gain: [0.0; WIDTH],
    };

    /// Takes in `ray`, which reads `line`, the source's `index`th.
    fn load(&mut self, i: usize, ray: &Ray, index: usize, line: &DelayLine) {
        self.line[i] = index;
        match line.allpass_at(ray.delay) {
            Some((back, a)) => {
                self.back[i] = back;
                self.allpass[i] = a;
            }
            None => {
                self.near[i] = Some(ray.delay);
                self.any_near = true;
            }
        }
        self.allpass_x[i] = ray.allpass.x;
        self.allpass_y[i] = ray.allpass.y;
        self.off_road[i] = index >= 2;
        self.any_off_road |= index >= 2;
        for (poles, pole) in [
            (&mut self.road, &ray.road),
            (&mut self.beam, &ray.beam),
            (&mut self.air, &ray.air),
        ] {
            poles.a[i] = pole.coefficient();
            poles.z[i] = pole.z;
        }
        self.body_gain[i] = ray.body.gain;
        let body = ray.body.shelves.iter().zip(ray.body.state);
        for (shelves, (shelf, z)) in self.shelves.iter_mut().zip(body) {
            shelves.b0[i] = shelf.b0;
            shelves.b1[i] = shelf.b1;
            shelves.a1[i] = shelf.a1;
            shelves.z[i] = z;
        }
        self.gain[i] = ray.gain;
    }

    /// Gives `ray` the states it has come to.
    fn store(&self, i: usize, ray: &mut Ray) {
        ray.allpass.x = self.allpass_x[i];
        ray.allpass.y = self.allpass_y[i];
        ray.road.z = self.road.z[i];
        ray.beam.z = self.beam.z[i];
        ray.air.z = self.air.z[i];
        for (z, shelves) in ray.body.state.iter_mut().zip(&self.shelves) {
            *z = shelves.z[i];
        }
    }

    /// One sample of each ray at the ear.
    #[inline(always)]
    fn step(&mut self, lines: &[&DelayLine; 4], directivity: bool) -> Row {
        let tap = row(|i| lines[self.line[i] & 3].tap(self.back[i]));
        let mut x = row(|i| {
            self.allpass[i] * tap[i] + self.allpass_x[i] - self.allpass[i] * self.allpass_y[i]
        });
        let settled = (self.allpass_x, self.allpass_y);
        // The line flushed the tap when it was pushed.
        self.allpass_x = tap;
        self.allpass_y = row(|i| flush(x[i]));
        if self.any_near {
            for i in 0..WIDTH {
                if let Some(delay) = self.near[i] {
                    x[i] = lines[self.line[i] & 3].read_linear(delay);
                    self.allpass_x[i] = settled.0[i];
                    self.allpass_y[i] = settled.1[i];
                }
            }
        }

        if self.any_off_road {
            let road = self.road.next(&x);
            let on = &self.off_road;
            self.road.z = row(|i| if on[i] { road[i] } else { self.road.z[i] });
            x = row(|i| if on[i] { road[i] } else { x[i] });
        }
        if directivity {
            self.beam.z = self.beam.next(&x);
            x = self.beam.z;
        }
        self.air.z = self.air.next(&x);
        x = self.air.z;

        x = row(|i| self.body_gain[i] * x[i]);
        for shelf in &mut self.shelves {
            let out = row(|i| shelf.b0[i] * x[i] + shelf.z[i]);
            shelf.z = row(|i| flush(shelf.b1[i] * x[i] - shelf.a1[i] * out[i]));
            x = out;
        }
        row(|i| x[i] * self.gain[i])
    }
}

/// The fans of one source, `[direct, off the road][ear]`.
#[derive(Debug, Clone)]
pub(super) struct Rays {
    fans: [[Fan; 2]; 2],
    /// The rays heard, fan after fan with none left out between them. While
    /// `loaded`, their states are here and those in `fans` are out of date.
    lanes: [Lane; LANES],
    /// How many of the lanes hold a ray.
    in_use: usize,
    /// Whether the lanes stand for the fans, and if so whether they hold those
    /// off the road.
    loaded: Option<bool>,
    /// Works the rays out one at a time instead, to compare with.
    #[cfg(test)]
    one_by_one: bool,
}

impl Rays {
    pub(super) fn new(sample_rate: f32) -> Self {
        let fan = Fan {
            free: true,
            rays: [Ray::new(sample_rate); RAYS],
            count: 0,
        };
        Self {
            fans: [[fan; 2]; 2],
            lanes: [Lane::EMPTY; LANES],
            in_use: 0,
            loaded: None,
            #[cfg(test)]
            one_by_one: false,
        }
    }

    /// The fans, for whoever retunes, resets or inspects them. This is the only
    /// way to them, and it brings their rays' states back from the lanes.
    pub(super) fn fans_mut(&mut self) -> &mut [[Fan; 2]; 2] {
        self.unload();
        &mut self.fans
    }

    /// One sample of each fan, from `lines` that already hold it; `None` where
    /// the straight line is free. Without `off_road` the two road fans stand
    /// still: they give `None` and their rays keep their states.
    #[inline]
    pub(super) fn step(
        &mut self,
        lines: [[&DelayLine; 2]; 2],
        off_road: bool,
        directivity: bool,
    ) -> [[Option<f32>; 2]; 2] {
        #[cfg(test)]
        if self.one_by_one {
            return self.step_one_by_one(lines, off_road, directivity);
        }
        let [[a, b], [c, d]] = lines;
        let lines = [a, b, c, d];
        if self.loaded != Some(off_road) {
            self.unload();
            self.load(&lines, off_road);
        }
        let mut rays = [[0.0; WIDTH]; LANES];
        for (lane, out) in self.lanes[..self.in_use].iter_mut().zip(&mut rays) {
            *out = lane.step(&lines, directivity);
        }
        let mut rays = rays.as_flattened().iter();
        let mut heard = [[None; 2]; 2];
        let roads = 1 + usize::from(off_road);
        for (fans, heard) in self.fans.iter().zip(&mut heard).take(roads) {
            for (fan, heard) in fans.iter().zip(heard) {
                if !fan.free {
                    let mut sum = 0.0;
                    for ray in rays.by_ref().take(fan.count) {
                        sum += ray;
                    }
                    *heard = Some(sum);
                }
            }
        }
        heard
    }

    /// Lays the rays heard out in lanes. Those that start or jumped take their
    /// allpass state from the line as it now is.
    fn load(&mut self, lines: &[&DelayLine; 4], off_road: bool) {
        self.lanes = [Lane::EMPTY; LANES];
        let mut n = 0;
        for (index, ray) in heard_rays(&mut self.fans, off_road) {
            if ray.unsettled {
                ray.allpass = lines[index].settled(ray.delay);
                ray.unsettled = false;
            }
            self.lanes[n / WIDTH].load(n % WIDTH, ray, index, lines[index]);
            n += 1;
        }
        self.in_use = n.div_ceil(WIDTH);
        self.loaded = Some(off_road);
    }

    /// Takes the rays' states back from the lanes, if they are there.
    fn unload(&mut self) {
        if let Some(off_road) = self.loaded.take() {
            for (n, (_, ray)) in heard_rays(&mut self.fans, off_road).enumerate() {
                self.lanes[n / WIDTH].store(n % WIDTH, ray);
            }
        }
    }

    #[cfg(test)]
    fn step_one_by_one(
        &mut self,
        lines: [[&DelayLine; 2]; 2],
        off_road: bool,
        directivity: bool,
    ) -> [[Option<f32>; 2]; 2] {
        let mut heard = [[None; 2]; 2];
        for (road, (fans, lines)) in self.fans.iter_mut().zip(lines).enumerate() {
            let road = road == 1;
            if road && !off_road {
                break;
            }
            for (ear, (fan, line)) in fans.iter_mut().zip(lines).enumerate() {
                if !fan.free {
                    heard[usize::from(road)][ear] = Some(fan.read(line, road, directivity));
                }
            }
        }
        heard
    }
}

/// The rays of the fans that are heard, in order, each with its fan's index.
fn heard_rays(fans: &mut [[Fan; 2]; 2], off_road: bool) -> impl Iterator<Item = (usize, &mut Ray)> {
    let heard = if off_road { 4 } else { 2 };
    fans.iter_mut()
        .flatten()
        .enumerate()
        .take(heard)
        .filter(|(_, fan)| !fan.free)
        .flat_map(|(index, fan)| fan.rays[..fan.count].iter_mut().map(move |r| (index, r)))
}

#[cfg(test)]
mod tests;
