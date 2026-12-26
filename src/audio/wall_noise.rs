//! The pressure inside the exhaust heard through its metal walls.
//!
//! # Transmission loss
//!
//! [`transmission_loss_db`] is the pipe wall's of IEC 60534-8-3:2011, the
//! control valve noise standard, as the open `fluids` library has it
//! (`control_valve_noise_g_2011` in `fluids/control_valve.py`):
//!
//! ```text
//! TL = 10 lg[8.25e-7 (c2/(t f))^2 Gx / den * p_a/p_s] - dTL
//! den = (rho2 c2 + 2 pi t f rho_s eta) / (415 Gy) + 1,   eta = sqrt(0.01/f)
//! fr = c_s/(pi D),  fo = fr/4 * c2/343,  fg = sqrt(3) 343^2/(pi t c_s)
//! f < fo:  Gx = (fo/fr)^(2/3) (f/fo)^4,  Gy = fo/fg if fo < fg else 1
//! f >= fo: Gx = sqrt(f/fr) below fr, else 1;  Gy = f/fg below fg, else 1
//! dTL = 9 dB under D = 50 mm, 0 over 150 mm, a cubic in D between
//! ```
//!
//! `c2`, `rho2` are the gas inside, `t`, `rho_s`, `c_s` the wall, `D` the bore.
//! The library takes `dTL` by the valve's size; a plain pipe has no valve, so
//! it is the pipe's bore here.
//!
//! The `8.25e-7` and `dTL` are for steel, and the library does not scale them.
//! Here the loss follows the mass law the constant comes from: the power let
//! through goes as one over the square of the wall's mass per area, so it is
//! multiplied by `(7800 / rho_s)^2`, 7800 kg/m^3 being the density the library
//! takes for steel. `dTL` is kept for every metal [est].
//!
//! Left out: the standard's spectrum is a smooth mean over the pipe's modes, so
//! no single mode of the shell rings; nothing a flange, a hanger or a dent
//! does; nothing between the two skins of a double-skinned shell; and the
//! metal's stiffness at temperature.
//!
//! # The filter
//!
//! [`WallFilter`] is a first difference, for the rise towards high frequencies
//! and no standing pressure, and eight first-order shelves fitted by least
//! squares to what is left of the loss.
//!
//! # The sources
//!
//! [`WallVoice`] takes each group's solved pressure through its wall and gives
//! the pressure at one metre of a source that radiates the power of the group's
//! outside surface, `p_wall^2 / (rho c) * pi D_o L`. Along a pipe those add as
//! a line source of finite length does. Neighbouring groups keep the timing
//! the solver gave them, so at wavelengths longer than the gap between them
//! they add in amplitude, not in power. [`places`] puts them on the car.

use std::f64::consts::PI;

use crate::audio::gas_path::PASCALS_PER_UNIT;
use crate::materials::Wall;
use crate::physics::gas_exhaust::walls::{Part, Tap, WallGroup};

/// Speed of sound of the air outside, as the formula takes it [m/s].
const C_AIR: f64 = 343.0;
/// Density of the steel the formula's constants are for [kg/m^3].
const FORMULA_DENSITY: f64 = 7800.0;
/// The formula's standard atmosphere [Pa].
const P_STANDARD: f64 = 101_325.0;

/// A round wall as sound meets it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PipeShell {
    /// [m].
    pub inner_diameter: f64,
    pub wall: Wall,
}

/// What the wall of `shell` takes from a wave of `frequency` [Hz] in gas of
/// sound speed `c2` [m/s] and density `rho2` [kg/m^3], with `p_air` outside
/// [Pa]: the level just outside the wall less the level inside [dB], negative.
pub fn transmission_loss_db(
    shell: &PipeShell,
    frequency: f64,
    c2: f64,
    rho2: f64,
    p_air: f64,
) -> f64 {
    let f = frequency;
    let d = shell.inner_diameter;
    let t = shell.wall.thickness;
    let density = shell.wall.metal.density;
    let c_wall = shell.wall.metal.plate_wave_speed();
    let ring = c_wall / (PI * d);
    let fo = 0.25 * ring * c2 / C_AIR;
    let fg = 3.0_f64.sqrt() * C_AIR * C_AIR / (PI * t * c_wall);
    let correction = if d > 0.15 {
        0.0
    } else if d >= 0.05 {
        -16_660.0 * d.powi(3) + 6_370.0 * d * d - 813.0 * d + 35.8
    } else {
        9.0
    };
    let (gx, gy) = if f < fo {
        let gy = if fo < fg { fo / fg } else { 1.0 };
        ((fo / ring).powf(2.0 / 3.0) * (f / fo).powi(4), gy)
    } else {
        let gx = if f < ring { (f / ring).sqrt() } else { 1.0 };
        (gx, if f < fg { f / fg } else { 1.0 })
    };
    let damping = (0.01 / f).sqrt();
    let den = (rho2 * c2 + 2.0 * PI * t * f * density * damping) / (415.0 * gy) + 1.0;
    let mass_law = (FORMULA_DENSITY / density).powi(2);
    10.0 * (8.25e-7 * (c2 / (t * f)).powi(2) * gx / den * p_air / P_STANDARD * mass_law).log10()
        - correction
}

/// Shelves of a [`WallFilter`].
const SHELVES: usize = 8;
/// Where they turn [Hz].
const PIVOTS: [f64; SHELVES] = [
    175.0, 500.0, 1_000.0, 2_000.0, 3_000.0, 4_500.0, 7_000.0, 11_000.0,
];
/// The gain and each shelf's gain [dB].
const PARAMS: usize = SHELVES + 1;
/// Frequencies the fit is made at: thirds of an octave up from 88 Hz.
const POINTS: usize = 22;
/// Largest gain of one shelf either way [dB].
const MOST_DB: f64 = 40.0;
/// Weight holding the shelves near flat.
const RIDGE: f64 = 1.0e-3;
/// Steps of the fit.
const STEPS: usize = 10;

fn point(i: usize) -> f64 {
    88.4 * 2.0_f64.powf(i as f64 / 3.0)
}

/// `[b0, b1, a1]` of a first-order shelf, flat at DC and `gain` dB at the top.
fn shelf(pivot: f64, gain: f64, sample_rate: f64) -> [f64; 3] {
    let a = 10.0_f64.powf(gain / 40.0);
    let k = (PI * (pivot / sample_rate).min(0.45)).tan();
    let a0 = 1.0 + a * k;
    [a * (a + k) / a0, a * (k - a) / a0, (a * k - 1.0) / a0]
}

/// Gain of a first-order section at `cos` of its angle per sample [dB].
fn gain_db([b0, b1, a1]: [f64; 3], cos: f64) -> f64 {
    10.0 * ((b0 * b0 + b1 * b1 + 2.0 * b0 * b1 * cos) / (1.0 + a1 * a1 + 2.0 * a1 * cos)).log10()
}

/// Solves `a x = b` for a symmetric positive definite `a`, in place.
fn solve(a: &mut [[f64; PARAMS]; PARAMS], b: &mut [f64; PARAMS]) {
    for i in 0..PARAMS {
        for j in i + 1..PARAMS {
            let factor = a[j][i] / a[i][i];
            let row = a[i];
            for (to, from) in a[j].iter_mut().zip(row).skip(i) {
                *to -= factor * from;
            }
            b[j] -= factor * b[i];
        }
    }
    for i in (0..PARAMS).rev() {
        for k in i + 1..PARAMS {
            b[i] -= a[i][k] * b[k];
        }
        b[i] /= a[i][i];
    }
}

/// A filter whose amplitude follows a wall's transmission loss. Designing it
/// and running it allocate nothing.
#[derive(Debug, Clone, Copy)]
pub struct WallFilter {
    sample_rate: f64,
    /// The last design, which the next starts from.
    params: [f64; PARAMS],
    gain: f64,
    shelves: [[f64; 3]; SHELVES],
    states: [f64; SHELVES],
    previous: Option<f64>,
}

impl WallFilter {
    /// A silent filter, to be [designed](Self::design).
    pub fn new(sample_rate: f64) -> Self {
        Self {
            sample_rate,
            params: [0.0; PARAMS],
            gain: 0.0,
            shelves: [[1.0, 0.0, 0.0]; SHELVES],
            states: [0.0; SHELVES],
            previous: None,
        }
    }

    /// Fits the filter to `target`, a gain in dB for each frequency [Hz].
    pub fn design(&mut self, target: impl Fn(f64) -> f64) {
        let sample_rate = self.sample_rate;
        let mut cos = [0.0; POINTS];
        let mut wanted = [0.0; POINTS];
        for i in 0..POINTS {
            let omega = 2.0 * PI * point(i) / sample_rate;
            cos[i] = omega.cos();
            // Less the first difference's own.
            wanted[i] = target(point(i)) - 20.0 * (2.0 * (0.5 * omega).sin()).log10();
        }
        let errors = |p: &[f64; PARAMS]| {
            let shelves: [[f64; 3]; SHELVES] =
                std::array::from_fn(|k| shelf(PIVOTS[k], p[k + 1], sample_rate));
            let error: [f64; POINTS] = std::array::from_fn(|i| {
                wanted[i] - p[0] - shelves.iter().map(|&s| gain_db(s, cos[i])).sum::<f64>()
            });
            let cost = error.iter().map(|e| e * e).sum::<f64>()
                + RIDGE * p[1..].iter().map(|g| g * g).sum::<f64>();
            (error, cost)
        };
        let mut p = self.params;
        if self.gain == 0.0 {
            p[0] = wanted.iter().sum::<f64>() / POINTS as f64;
        }
        let (mut error, mut cost) = errors(&p);
        let mut damping = 1.0e-2;
        for _ in 0..STEPS {
            let mut slopes = [[1.0; PARAMS]; POINTS];
            for k in 0..SHELVES {
                let here = shelf(PIVOTS[k], p[k + 1], sample_rate);
                let there = shelf(PIVOTS[k], p[k + 1] + 0.1, sample_rate);
                for i in 0..POINTS {
                    slopes[i][k + 1] = (gain_db(there, cos[i]) - gain_db(here, cos[i])) / 0.1;
                }
            }
            let mut a = [[0.0; PARAMS]; PARAMS];
            let mut b = [0.0; PARAMS];
            for (row, &e) in slopes.iter().zip(&error) {
                for i in 0..PARAMS {
                    b[i] += row[i] * e;
                    for j in 0..PARAMS {
                        a[i][j] += row[i] * row[j];
                    }
                }
            }
            for i in 0..PARAMS {
                if i > 0 {
                    a[i][i] += RIDGE;
                    b[i] -= RIDGE * p[i];
                }
                a[i][i] += damping;
            }
            solve(&mut a, &mut b);
            let mut tried: [f64; PARAMS] = std::array::from_fn(|i| p[i] + b[i]);
            for gain in &mut tried[1..] {
                *gain = gain.clamp(-MOST_DB, MOST_DB);
            }
            let (tried_error, tried_cost) = errors(&tried);
            if tried_cost < cost {
                (p, error, cost) = (tried, tried_error, tried_cost);
                damping *= 0.3;
            } else {
                damping *= 8.0;
            }
        }
        self.params = p;
        self.gain = 10.0_f64.powf(p[0] / 20.0);
        self.shelves = std::array::from_fn(|k| shelf(PIVOTS[k], p[k + 1], sample_rate));
    }

    /// The designed gain at `frequency` [dB].
    pub fn response_db(&self, frequency: f64) -> f64 {
        let omega = 2.0 * PI * frequency / self.sample_rate;
        20.0 * (self.gain * 2.0 * (0.5 * omega).sin()).log10()
            + self
                .shelves
                .iter()
                .map(|&s| gain_db(s, omega.cos()))
                .sum::<f64>()
    }

    /// One sample through the wall.
    #[inline]
    pub fn process(&mut self, x: f64) -> f64 {
        // The first sample is where the pressure stands, not a step up to it.
        let previous = self.previous.replace(x).unwrap_or(x);
        let mut y = self.gain * (x - previous);
        for (&[b0, b1, a1], state) in self.shelves.iter().zip(&mut self.states) {
            let out = b0 * y + *state;
            *state = b1 * y - a1 * out;
            y = out;
        }
        y
    }
}

/// Samples between looks at the gas behind the walls.
const LOOK: u32 = 2_048;
/// Share of each look taken into the mean state the filters are designed at.
const SETTLE: f64 = 0.1;
/// Change of the mean state that is worth a new design.
const MOVED: f64 = 0.03;

/// The gas behind one group's wall: the state now, the mean, and that the
/// filter was designed for, each sound speed [m/s] and density [kg/m^3].
#[derive(Debug, Clone, Copy, Default)]
struct Behind {
    mean: (f64, f64),
    designed: (f64, f64),
}

/// The exhaust's walls as sources.
#[derive(Debug, Clone)]
pub struct WallVoice {
    groups: Vec<WallGroup>,
    filters: Vec<WallFilter>,
    behind: Vec<Behind>,
    /// Each group's pressure at one metre, in mix units.
    out: Vec<f32>,
    /// [Pa].
    p_air: f64,
    until_look: u32,
    on: bool,
}

impl WallVoice {
    /// The walls of `groups` heard at `sample_rate`, with `p_air` outside [Pa].
    pub fn new(groups: &[WallGroup], sample_rate: f64, p_air: f64) -> Self {
        Self {
            groups: groups.to_vec(),
            filters: vec![WallFilter::new(sample_rate); groups.len()],
            behind: vec![Behind::default(); groups.len()],
            out: vec![0.0; groups.len()],
            p_air,
            until_look: 0,
            on: true,
        }
    }

    /// The stretches of wall, in the order of [`Self::pressures`].
    pub fn groups(&self) -> &[WallGroup] {
        &self.groups
    }

    /// Lets the walls be heard or not; they are from the start.
    pub fn set_on(&mut self, on: bool) {
        self.on = on;
        if !on {
            self.out.fill(0.0);
        }
    }

    /// Follows the gas behind each wall and refits what has moved; `gas` is
    /// the sound speed and density behind a group, given its place.
    fn look(&mut self, gas: impl Fn(usize, &WallGroup) -> (f64, f64)) {
        let groups = self.groups.iter().zip(&mut self.filters);
        for (i, ((group, filter), behind)) in groups.zip(&mut self.behind).enumerate() {
            let (c, rho) = gas(i, group);
            let first = behind.mean.0 == 0.0;
            let share = if first { 1.0 } else { SETTLE };
            behind.mean.0 += share * (c - behind.mean.0);
            behind.mean.1 += share * (rho - behind.mean.1);
            let moved = |now: f64, then: f64| (now - then).abs() > MOVED * then;
            if first
                || moved(behind.mean.0, behind.designed.0)
                || moved(behind.mean.1, behind.designed.1)
            {
                behind.designed = behind.mean;
                let shell = PipeShell {
                    inner_diameter: group.diameter,
                    wall: group.wall,
                };
                let (c2, rho2) = behind.mean;
                let p_air = self.p_air;
                filter.design(|f| transmission_loss_db(&shell, f, c2, rho2, p_air));
            }
        }
    }

    /// One sample: `pressures` behind the walls, one for each tap of the
    /// groups in their order [Pa], and `gas` the sound speed and density at a
    /// tap.
    pub fn step(&mut self, pressures: &[f64], gas: impl Fn(&Tap) -> (f64, f64)) {
        if self.look_is_due() {
            self.look(|_, group| {
                let count = group.taps.len() as f64;
                group.taps.iter().fold((0.0, 0.0), |(c, rho), tap| {
                    let here = gas(tap);
                    (c + here.0 / count, rho + here.1 / count)
                })
            });
        }
        let mut pressures = pressures.iter();
        let groups = self.groups.iter().zip(&mut self.filters);
        for ((group, filter), out) in groups.zip(&mut self.out) {
            let inside: f64 = group
                .taps
                .iter()
                .zip(&mut pressures)
                .map(|(tap, &p)| tap.weight * p)
                .sum();
            *out = heard(filter, inside, self.on);
        }
    }

    /// [`Self::step`] for a caller that has each group's sum already: `sums`,
    /// the weighted pressures behind each group [Pa] in the groups' order, and
    /// `gas` the mean sound speed and density behind the group at a place. The
    /// taps are not read.
    pub fn step_groups(&mut self, sums: &[f64], gas: impl Fn(usize) -> (f64, f64)) {
        if self.look_is_due() {
            self.look(|i, _| gas(i));
        }
        let filters = self.filters.iter_mut().zip(&mut self.out);
        for ((filter, out), &inside) in filters.zip(sums) {
            *out = heard(filter, inside, self.on);
        }
    }

    /// Counts one sample off and says whether the gas is to be looked at.
    fn look_is_due(&mut self) -> bool {
        let due = self.until_look == 0;
        if due {
            self.until_look = LOOK;
        }
        self.until_look -= 1;
        due
    }

    /// Each group's pressure at one metre at the last sample, in mix units.
    pub fn pressures(&self) -> &[f32] {
        &self.out
    }
}

/// One sample of a group's wall, in mix units. A muted wall's filter runs on.
fn heard(filter: &mut WallFilter, inside: f64, on: bool) -> f32 {
    let heard = filter.process(inside) as f32 / PASCALS_PER_UNIT;
    if on {
        heard
    } else {
        0.0
    }
}

/// Distance of each header from the car's middle line [m] [est].
const HEADER_SIDE: f64 = 0.2;

/// Where each group is on a car with its tailpipes at `tailpipes`, its engine
/// block at `block` and its floor `floor` above the road [m].
///
/// The headers are beside the block in the engine bay. Everything else runs
/// just under the floor, as far from the block towards its own tailpipe as it
/// is along the exhaust [est].
pub fn places(
    groups: &[WallGroup],
    tailpipes: &[[f64; 3]],
    block: [f64; 3],
    floor: f64,
) -> Vec<[f64; 3]> {
    let banks = groups.iter().map(|g| g.branch + 1).max().unwrap_or(1);
    groups
        .iter()
        .map(|group| {
            let tail = tailpipes[group.branch % tailpipes.len()];
            let side = if banks > 1 {
                block[0] + HEADER_SIDE.copysign(tail[0])
            } else {
                block[0]
            };
            if group.part == Part::Header {
                return [side, block[1], block[2]];
            }
            let to = |a: f64, b: f64| a + group.along * (b - a);
            [to(side, tail[0]), to(block[1], tail[1]), floor - 0.01]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::materials::Metal;

    /// A wall of the density and wave speed the library takes by default.
    fn library_wall(thickness: f64) -> Wall {
        let density = FORMULA_DENSITY;
        let poisson_ratio = 0.3;
        Wall {
            thickness,
            metal: Metal {
                name: "library",
                density,
                youngs_modulus: 5_000.0_f64.powi(2) * density * (1.0 - 0.3 * 0.3),
                poisson_ratio,
            },
        }
    }

    fn shell(inner_diameter: f64, wall: Wall) -> PipeShell {
        PipeShell {
            inner_diameter,
            wall,
        }
    }

    /// Within 0.1 dB of values worked from the library's formula outside this
    /// code, c2 = 600 m/s, rho2 = 0.45 kg/m^3, c_s = 5000 m/s.
    #[test]
    fn the_loss_is_the_librarys() {
        for (d, t, expected) in [
            (0.060, 0.0015, [-75.019, -63.566, -52.506]),
            (0.200, 0.001, [-47.522, -36.159, -26.236]),
        ] {
            let shell = shell(d, library_wall(t));
            for (f, want) in [250.0, 1_000.0, 4_000.0].into_iter().zip(expected) {
                let got = transmission_loss_db(&shell, f, 600.0, 0.45, P_STANDARD);
                assert!(
                    (got - want).abs() < 0.1,
                    "{d} m at {f} Hz: {got}, not {want}"
                );
            }
        }
    }

    /// Within 1e-6 dB of the formula's own terms: twice the wall divides by
    /// four and doubles the damping term.
    #[test]
    fn a_wall_twice_as_thick_lets_through_as_the_formula_says() {
        let (d, t, f, c2, rho2) = (0.06, 0.0015, 500.0, 600.0, 0.45);
        let level =
            |t: f64| transmission_loss_db(&shell(d, library_wall(t)), f, c2, rho2, P_STANDARD);
        // Below fo at both, where fo is over fg and so Gy is one at both.
        let den = |t: f64| {
            (rho2 * c2 + 2.0 * PI * t * f * FORMULA_DENSITY * (0.01 / f).sqrt()) / 415.0 + 1.0
        };
        let want = -20.0 * 2.0_f64.log10() - 10.0 * (den(2.0 * t) / den(t)).log10();
        let got = level(2.0 * t) - level(t);
        assert!((got - want).abs() < 1.0e-6, "{got} against {want}");
        assert!(got < -2.0, "a thicker wall is quieter: {got} dB");
    }

    /// An octave's power through the filter within 1.5 dB of the formula's,
    /// 125 Hz to 8 kHz.
    #[test]
    fn the_filter_follows_the_loss_in_every_octave() {
        let metal = Metal::load("stainless_1.4301").unwrap();
        for sample_rate in [44_100.0, 48_000.0] {
            for (d, t) in [
                (0.044, 0.0012),
                (0.063, 0.0015),
                (0.105, 0.0015),
                (0.143, 0.0016),
                (0.211, 0.0016),
                (0.30, 0.002),
            ] {
                let shell = shell(
                    d,
                    Wall {
                        thickness: t,
                        metal,
                    },
                );
                let mut filter = WallFilter::new(sample_rate);
                // Cooling gas, each design starting from the last.
                for (c2, rho2) in [(750.0, 0.25), (550.0, 0.45), (350.0, 1.0)] {
                    let target = |f| transmission_loss_db(&shell, f, c2, rho2, P_STANDARD);
                    filter.design(target);
                    for octave in 0..7 {
                        let centre = 125.0 * f64::from(1 << octave);
                        let (mut got, mut want) = (0.0, 0.0);
                        for k in 0..48 {
                            let f = centre * 2.0_f64.powf((f64::from(k) + 0.5) / 48.0 - 0.5);
                            got += 10.0_f64.powf(filter.response_db(f) / 10.0);
                            want += 10.0_f64.powf(target(f) / 10.0);
                        }
                        let off = 10.0 * (got / want).log10();
                        assert!(off.abs() < 1.5, "{d} m, {c2} m/s, {centre} Hz: {off} dB");
                    }
                }
            }
        }
    }

    /// What the running filter gives a tone is what it was designed to, and it
    /// passes nothing of a standing pressure.
    #[test]
    fn the_filter_runs_as_designed() {
        let sample_rate = 48_000.0;
        let shell = shell(0.063, library_wall(0.0015));
        let mut filter = WallFilter::new(sample_rate);
        filter.design(|f| transmission_loss_db(&shell, f, 600.0, 0.45, P_STANDARD));
        let mut peak = 0.0_f64;
        for n in 0..48_000 {
            let x = 30_000.0 + (2.0 * PI * 1_000.0 * f64::from(n) / sample_rate).sin();
            let y = filter.process(x);
            if n >= 24_000 {
                peak = peak.max(y.abs());
            }
        }
        let got = 20.0 * peak.log10();
        let want = filter.response_db(1_000.0);
        assert!((got - want).abs() < 0.05, "{got} against {want}");
    }

    /// A straight 63 mm pipe 4 m long with 1 kHz inside, in eight stretches.
    /// Heard 1 m from its side, the eight add in power to the formula's loss
    /// spread as from a line source that long.
    #[test]
    fn a_pipe_with_a_tone_in_it_is_a_line_source_outside() {
        let (d, t, length, inside, f) = (0.063, 0.0015, 4.0, 1_000.0, 1_000.0);
        let (c2, rho2) = (600.0, 0.45);
        let wall = library_wall(t);
        let outer = d + 2.0 * t;
        let pieces = 8;
        let piece = length / f64::from(pieces);
        let groups: Vec<WallGroup> = (0..pieces)
            .map(|i| {
                let area = PI * outer * piece;
                WallGroup {
                    part: Part::Pipe,
                    branch: 0,
                    wall,
                    diameter: d,
                    length: piece,
                    area,
                    along: 0.0,
                    taps: vec![Tap {
                        duct: i as usize,
                        cell: 0,
                        weight: 0.5 * (area / PI).sqrt(),
                    }],
                }
            })
            .collect();
        let sample_rate = 48_000.0;
        let mut walls = WallVoice::new(&groups, sample_rate, P_STANDARD);
        let mut square = vec![0.0; groups.len()];
        for n in 0..48_000 {
            let p = inside * (2.0 * PI * f * f64::from(n) / sample_rate).sin();
            walls.step(&vec![p; groups.len()], |_| (c2, rho2));
            if n >= 24_000 {
                for (sum, &out) in square.iter_mut().zip(walls.pressures()) {
                    let pascals = f64::from(out * PASCALS_PER_UNIT);
                    *sum += pascals * pascals / 24_000.0;
                }
            }
        }
        // One metre from the wall, beside the middle.
        let r = 1.0 + 0.5 * outer;
        let heard: f64 = square
            .iter()
            .enumerate()
            .map(|(i, mean)| {
                let x = (i as f64 + 0.5) * piece - 0.5 * length;
                mean / (r * r + x * x)
            })
            .sum();
        let loss = transmission_loss_db(&shell(d, wall), f, c2, rho2, P_STANDARD);
        let at_wall = 0.5 * inside * inside * 10.0_f64.powf(loss / 10.0);
        // Of a line source of this length, and of the library's endless one.
        let finite = at_wall * outer * (0.5 * length / r).atan() / (2.0 * r);
        let endless = at_wall * outer / (outer + 2.0);
        for (name, want) in [("finite", finite), ("endless", endless)] {
            let off = 10.0 * (heard / want).log10();
            println!(
                "{name} line: {off:.2} dB, {:.1} dB SPL",
                10.0 * (heard / 4.0e-10).log10()
            );
            assert!(off.abs() < 1.5, "{name}: {off} dB");
        }
    }

    /// The same taps through [`WallVoice::step`] and their sums through
    /// [`WallVoice::step_groups`], the gas changing under both: the same
    /// samples to the bit.
    #[test]
    fn group_sums_sound_as_their_taps_do() {
        let group = |duct: usize, taps: usize, diameter| WallGroup {
            part: Part::Pipe,
            branch: 0,
            wall: library_wall(0.0015),
            diameter,
            length: 1.0,
            area: 0.2,
            along: 0.5,
            taps: (0..taps)
                .map(|cell| Tap {
                    duct,
                    cell,
                    weight: 0.1 + 0.03 * cell as f64,
                })
                .collect(),
        };
        // A power of two of taps each, so that a mean of equal values is exact.
        let groups = [group(0, 1, 0.04), group(1, 2, 0.06), group(2, 4, 0.2)];
        let mut by_tap = WallVoice::new(&groups, 48_000.0, P_STANDARD);
        let mut by_group = by_tap.clone();
        let mut peak = 0.0f32;
        for n in 0..10_000 {
            let t = f64::from(n);
            let gas = |g: usize| {
                let k = 1.0 + 0.5 * t / 10_000.0 + 0.1 * g as f64;
                (500.0 * k, 0.5 / k)
            };
            let pressures: Vec<f64> = (0..7)
                .map(|i| 3_000.0 * (0.07 * t + f64::from(i)).sin())
                .collect();
            let mut left = pressures.iter();
            let sums: Vec<f64> = groups
                .iter()
                .map(|group| {
                    let taps = group.taps.iter().zip(&mut left);
                    taps.map(|(tap, &p)| tap.weight * p).sum()
                })
                .collect();
            // A tap's duct is its group's place.
            by_tap.step(&pressures, |tap| gas(tap.duct));
            by_group.step_groups(&sums, gas);
            for (&a, &b) in by_tap.pressures().iter().zip(by_group.pressures()) {
                assert_eq!(a.to_bits(), b.to_bits(), "sample {n}: {a} and {b}");
                peak = peak.max(a.abs());
            }
        }
        assert!(peak > 0.0, "silent");
    }

    /// The headers are by the block and the rest under the floor, further back
    /// the further along the exhaust, each bank on its own side.
    #[test]
    fn the_walls_are_placed_along_the_car() {
        let group = |part, branch, along| WallGroup {
            part,
            branch,
            wall: library_wall(0.0015),
            diameter: 0.063,
            length: 1.0,
            area: 0.2,
            along,
            taps: Vec::new(),
        };
        let groups = [
            group(Part::Header, 0, 0.1),
            group(Part::Pipe, 0, 0.5),
            group(Part::Tail, 1, 1.0),
        ];
        let tails = [[-0.45, -2.3, 0.35], [0.45, -2.3, 0.35]];
        let at = places(&groups, &tails, [0.0, 1.1, 0.55], 0.12);
        assert_eq!(at[0], [-0.2, 1.1, 0.55]);
        assert!(at[1][1] < 1.1 && at[1][1] > -2.3 && at[1][0] < 0.0 && at[1][2] < 0.12);
        assert!((at[2][0] - 0.45).abs() < 1e-12 && (at[2][1] + 2.3).abs() < 1e-12);
    }
}
