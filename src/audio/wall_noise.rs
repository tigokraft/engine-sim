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

use std::f64::consts::PI;

use crate::materials::Wall;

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
}
