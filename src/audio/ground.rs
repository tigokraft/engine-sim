//! Reflection from soft ground.
//!
//! Asphalt is nearly rigid and returns what reaches it. Grass is porous: its
//! surface impedance is finite, the reflection is weaker and shifted in phase,
//! and close to grazing the spherical wavefront matters too, so that neither a
//! gain nor a plane-wave coefficient describes it. The standard model is used:
//! the impedance of Delany and Bazley (1970) for a porous ground of given flow
//! resistivity, and the spherical-wave reflection coefficient of Attenborough,
//! Hayek and Lawther (1980),
//!
//! ```text
//! Q = Rp + (1 - Rp) F(w),   F(w) = 1 + i sqrt(pi) w W(w)
//! ```
//!
//! with `Rp` the plane-wave coefficient, `w` the numerical distance and `W` the
//! Faddeeva function. Each ear's reflection from each source is that `Q`, with
//! the source's beaming and the air's loss, turned into a short filter when the
//! synth is built.

use std::f64::consts::{PI, TAU};
use std::sync::OnceLock;

use crate::audio::propagation::{distance, Aperture, Listener, SPEED_OF_SOUND_AIR};
use crate::audio::reflections::{beaming, off_axis};
use crate::audio::room::{AIR_ATTENUATION_DB_PER_M, OCTAVE_CENTRES_HZ};

/// Effective flow resistivity of grass-covered ground [Pa s/m^2], in the middle
/// of the 150 000 to 300 000 measured by Embleton, Piercy and Daigle (1983).
pub const GRASS_FLOW_RESISTIVITY: f64 = 200_000.0;

/// Density of air at 20 °C and 101.3 kPa [kg/m^3].
const AIR_DENSITY: f64 = 1.204;

/// Points of the frequency grid the filters are designed on.
const DESIGN_POINTS: usize = 1024;

/// Length of each reflection filter [samples]: 2.7 ms at 48 kHz.
const TAPS: usize = 128;

/// Samples of the filter that come before the geometric arrival.
const LEAD: usize = 16;

#[derive(Debug, Clone, Copy)]
struct C {
    re: f64,
    im: f64,
}

impl C {
    const ONE: C = C { re: 1.0, im: 0.0 };

    fn new(re: f64, im: f64) -> Self {
        C { re, im }
    }

    fn polar(r: f64, angle: f64) -> Self {
        C::new(r * angle.cos(), r * angle.sin())
    }

    fn add(self, o: C) -> C {
        C::new(self.re + o.re, self.im + o.im)
    }

    fn sub(self, o: C) -> C {
        C::new(self.re - o.re, self.im - o.im)
    }

    fn mul(self, o: C) -> C {
        C::new(
            self.re * o.re - self.im * o.im,
            self.re * o.im + self.im * o.re,
        )
    }

    fn div(self, o: C) -> C {
        let d = o.re * o.re + o.im * o.im;
        let n = self.mul(C::new(o.re, -o.im));
        C::new(n.re / d, n.im / d)
    }

    fn scale(self, k: f64) -> C {
        C::new(self.re * k, self.im * k)
    }
}

/// The Faddeeva function `exp(-z^2) erfc(-iz)` in the upper half plane, by
/// Weideman's rational expansion (SIAM J. Numer. Anal. 31, 1994).
fn faddeeva(z: C) -> C {
    const N: usize = 32;
    let m = 2 * N as i32;
    let l = (N as f64 / 2f64.sqrt()).sqrt();
    let iz = C::new(-z.im, z.re);
    let denominator = C::new(l, 0.0).sub(iz);
    let ratio = C::new(l, 0.0).add(iz).div(denominator);
    // The coefficients do not depend on `z`, and every bin of every filter
    // needs them.
    static COEFFICIENTS: OnceLock<[f64; N]> = OnceLock::new();
    let coefficients = COEFFICIENTS.get_or_init(|| {
        std::array::from_fn(|i| {
            let n = i + 1;
            (1 - m..m)
                .map(|k| {
                    let angle = k as f64 * PI / m as f64;
                    let t = l * (0.5 * angle).tan();
                    (-t * t).exp() * (l * l + t * t) * (n as f64 * angle).cos()
                })
                .sum::<f64>()
                / (2 * m) as f64
        })
    });
    let mut polynomial = C::new(0.0, 0.0);
    for &coefficient in coefficients.iter().rev() {
        polynomial = polynomial.mul(ratio).add(C::new(coefficient, 0.0));
    }
    polynomial
        .scale(2.0)
        .div(denominator.mul(denominator))
        .add(C::new(1.0 / PI.sqrt(), 0.0).div(denominator))
}

/// Spherical-wave reflection coefficient of porous ground at `frequency`, for a
/// reflected path of `path` metres leaving the ground at a grazing angle of
/// sine `sine`. In the `exp(-i omega t)` convention of the literature.
fn spherical_reflection(frequency: f64, path: f64, sine: f64, flow_resistivity: f64) -> C {
    if frequency <= 0.0 {
        // The impedance is infinite at rest.
        return C::ONE;
    }
    let x = AIR_DENSITY * frequency / flow_resistivity;
    let impedance = C::new(1.0 + 0.0571 * x.powf(-0.754), 0.087 * x.powf(-0.732));
    let admittance = C::ONE.div(impedance);
    let incidence = admittance.add(C::new(sine, 0.0));
    let plane = C::new(sine, 0.0).sub(admittance).div(incidence);
    let k = TAU * frequency / f64::from(SPEED_OF_SOUND_AIR);
    let w = C::polar((0.5 * k * path).sqrt(), 0.25 * PI).mul(incidence);
    let i_root_pi_w = C::new(0.0, PI.sqrt()).mul(w);
    let boundary = C::ONE.add(i_root_pi_w.mul(faddeeva(w)));
    plane.add(C::ONE.sub(plane).mul(boundary))
}

/// Past samples of one source, newest first and always contiguous, so that a
/// filter is one straight run through memory.
#[derive(Debug, Clone)]
struct History {
    /// Twice the capacity: every sample is written in both halves.
    buffer: Vec<f32>,
    newest: usize,
}

impl History {
    fn new(capacity: usize) -> Self {
        Self {
            buffer: vec![0.0; 2 * capacity],
            newest: 0,
        }
    }

    #[inline]
    fn push(&mut self, sample: f32) {
        let capacity = self.buffer.len() / 2;
        self.newest = self.newest.checked_sub(1).unwrap_or(capacity - 1);
        self.buffer[self.newest] = sample;
        self.buffer[self.newest + capacity] = sample;
    }

    /// The [`TAPS`] samples that are `delay` and more pushes old.
    #[inline]
    fn window(&self, delay: usize) -> &[f32] {
        &self.buffer[self.newest + delay..][..TAPS]
    }

    fn reset(&mut self) {
        self.buffer.fill(0.0);
    }
}

/// One reflection off the ground.
#[derive(Debug, Clone)]
struct Bounce {
    source: usize,
    delay: usize,
    taps: [f32; TAPS],
}

impl Bounce {
    fn new(
        index: usize,
        source: &Aperture,
        ear: [f32; 3],
        flow_resistivity: f64,
        sample_rate: f32,
    ) -> Self {
        let mut image = source.position;
        image[2] = -image[2];
        let mut facing = source.facing;
        facing[2] = -facing[2];
        let path = distance(image, ear).max(0.1);
        let sine = f64::from((source.position[2] + ear[2]) / path).clamp(0.0, 1.0);
        let angle = off_axis(facing, image, ear);

        let spectrum: Vec<C> = (0..=DESIGN_POINTS / 2)
            .map(|bin| {
                let hz = bin as f64 * f64::from(sample_rate) / DESIGN_POINTS as f64;
                let q = spherical_reflection(hz, f64::from(path), sine, flow_resistivity);
                // The literature's time convention is the conjugate of the
                // one a sampled signal uses.
                let q = C::new(q.re, -q.im);
                let beam = f64::from(beaming(source, angle, hz as f32, sample_rate));
                let air = 10f64.powf(-f64::from(air_db_per_m(hz as f32) * path) / 20.0);
                q.scale(beam * air / f64::from(path))
            })
            .collect();

        let taps = std::array::from_fn(|i| {
            let n = i as f64 - LEAD as f64;
            let half = DESIGN_POINTS / 2;
            let value: f64 = (0..=half)
                .map(|bin| {
                    let weight = if bin == 0 || bin == half { 1.0 } else { 2.0 };
                    let phase = TAU * bin as f64 * n / DESIGN_POINTS as f64;
                    weight * spectrum[bin].mul(C::polar(1.0, phase)).re
                })
                .sum::<f64>()
                / DESIGN_POINTS as f64;
            // Ease the last quarter to nothing.
            let fade = (TAPS - i) as f64 / (TAPS / 4) as f64;
            (value * fade.min(1.0)) as f32
        });
        Self {
            source: index,
            delay: ((path / SPEED_OF_SOUND_AIR * sample_rate).round() as usize)
                .saturating_sub(LEAD),
            taps,
        }
    }
}

/// Atmospheric attenuation between the tabulated octaves [dB/m].
fn air_db_per_m(frequency: f32) -> f32 {
    let octave = (frequency.max(1.0) / OCTAVE_CENTRES_HZ[0]).log2();
    let last = AIR_ATTENUATION_DB_PER_M.len() - 1;
    let at = octave.clamp(0.0, last as f32);
    let below = (at as usize).min(last - 1);
    let t = at - below as f32;
    AIR_ATTENUATION_DB_PER_M[below] * (1.0 - t) + AIR_ATTENUATION_DB_PER_M[below + 1] * t
}

/// The soft ground under every source.
#[derive(Debug, Clone)]
pub struct SoftGround {
    /// One per source.
    lines: Vec<History>,
    ears: [Vec<Bounce>; 2],
}

impl SoftGround {
    /// Designs the reflections for these sources and this listener.
    pub fn new(
        sources: &[Aperture],
        listener: &Listener,
        flow_resistivity: f64,
        sample_rate: f32,
    ) -> Self {
        let (left, right) = listener.ears();
        let ears = [left, right].map(|ear| {
            sources
                .iter()
                .enumerate()
                .map(|(i, source)| Bounce::new(i, source, ear, flow_resistivity, sample_rate))
                .collect::<Vec<_>>()
        });
        let longest = ears.iter().flatten().map(|b| b.delay).max().unwrap_or(0);
        let lines = vec![History::new(longest + TAPS); sources.len()];
        Self { lines, ears }
    }

    /// Hands source `index` its sample for this instant.
    #[inline]
    pub fn push(&mut self, index: usize, sample: f32) {
        self.lines[index].push(sample);
    }

    /// The reflected pressure at the left and right ears.
    #[inline]
    pub fn mix(&self) -> (f32, f32) {
        let ear = |bounces: &[Bounce]| {
            bounces
                .iter()
                .map(|bounce| {
                    // Eight sums side by side, which the compiler can do at once.
                    let mut lanes = [0.0f32; 8];
                    let past = self.lines[bounce.source].window(bounce.delay);
                    for (taps, past) in bounce.taps.chunks_exact(8).zip(past.chunks_exact(8)) {
                        for i in 0..8 {
                            lanes[i] += taps[i] * past[i];
                        }
                    }
                    lanes.iter().sum::<f32>()
                })
                .sum()
        };
        (ear(&self.ears[0]), ear(&self.ears[1]))
    }

    /// Silences the ground.
    pub fn reset(&mut self) {
        self.lines.iter_mut().for_each(History::reset);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f32 = 48_000.0;

    fn magnitude(c: C) -> f64 {
        c.re.hypot(c.im)
    }

    #[test]
    fn faddeeva_matches_its_known_values() {
        let at_zero = faddeeva(C::new(0.0, 0.0));
        assert!((at_zero.re - 1.0).abs() < 1e-7 && at_zero.im.abs() < 1e-7);
        // w(i) = e erfc(1).
        let at_i = faddeeva(C::new(0.0, 1.0));
        assert!((at_i.re - 0.427_583_576).abs() < 1e-7, "{}", at_i.re);
        // w(1) = exp(-1) + 2i/sqrt(pi) D(1), D the Dawson integral.
        let at_one = faddeeva(C::new(1.0, 0.0));
        assert!((at_one.re - (-1.0f64).exp()).abs() < 1e-7);
        assert!((at_one.im - 2.0 / PI.sqrt() * 0.538_079_507).abs() < 1e-7);
    }

    #[test]
    fn hard_ground_reflects_everything() {
        for hz in [100.0, 1_000.0, 10_000.0] {
            let q = spherical_reflection(hz, 5.0, 0.3, 1.0e12);
            assert!(
                (magnitude(q) - 1.0).abs() < 0.01,
                "{hz} Hz: {}",
                magnitude(q)
            );
        }
    }

    #[test]
    fn the_filter_has_the_reflections_response() {
        let source = Aperture::new([0.0, 0.0, 0.5], 1.0e-6, [0.0, 0.0, 1.0]);
        let ear = [7.5, 0.0, 1.2];
        let bounce = Bounce::new(0, &source, ear, GRASS_FLOW_RESISTIVITY, FS);
        let path = f64::from(distance([0.0, 0.0, -0.5], ear));
        for hz in [250.0f64, 500.0, 1_000.0, 2_000.0, 4_000.0] {
            let response = bounce
                .taps
                .iter()
                .enumerate()
                .fold(C::new(0.0, 0.0), |sum, (i, &h)| {
                    let phase = -TAU * hz * (i as f64 - LEAD as f64) / f64::from(FS);
                    sum.add(C::polar(f64::from(h), phase))
                });
            let q = spherical_reflection(hz, path, 1.7 / path, GRASS_FLOW_RESISTIVITY);
            // The air takes 0.2 dB at most here.
            let expected = magnitude(q) / path;
            let db = 20.0 * (magnitude(response) / expected).log10();
            assert!(db.abs() < 0.6, "{hz} Hz: {db} dB");
        }
    }

    #[test]
    fn the_reflection_arrives_at_the_image_time() {
        let source = Aperture::new([0.0, 0.0, 0.5], 1.0e-6, [0.0, 0.0, 1.0]);
        let listener = Listener {
            position: [7.5, 0.0, 1.2],
            ear_spacing: 0.0,
        };
        // Hard enough to be a mirror, so the filter is a single spike.
        let mut ground = SoftGround::new(&[source], &listener, 1.0e12, FS);
        let response: Vec<f32> = (0..2_048)
            .map(|n| {
                ground.push(0, if n == 0 { 1.0 } else { 0.0 });
                ground.mix().0
            })
            .collect();
        let peak = (0..response.len())
            .max_by(|&a, &b| response[a].abs().total_cmp(&response[b].abs()))
            .expect("a response");
        let path = distance([0.0, 0.0, -0.5], listener.position);
        assert_eq!(peak, (path / SPEED_OF_SOUND_AIR * FS).round() as usize);
        let level = response[peak] * path;
        assert!((level - 1.0).abs() < 0.05, "{level}");
    }

    #[test]
    fn grass_takes_more_than_asphalt_at_a_grazing_angle() {
        // The ground dip: a few hundred hertz arrives nearly inverted.
        let q = spherical_reflection(500.0, 7.7, 0.22, GRASS_FLOW_RESISTIVITY);
        let direct = 7.6;
        let delay = TAU * 500.0 * (7.7 - direct) / f64::from(SPEED_OF_SOUND_AIR);
        let total = C::ONE.add(q.mul(C::polar(direct / 7.7, delay)));
        let hard = C::ONE.add(C::polar(direct / 7.7, delay));
        assert!(magnitude(total) < 0.8 * magnitude(hard));
    }
}
