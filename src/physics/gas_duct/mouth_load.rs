//! The reaction of the air outside an open end on the volume flow through it:
//! the radiation impedance of a circular mouth of radius `a`.
//!
//! In units of the plane wave's `rho c / A`, and with `s = j ka`,
//!
//! ```text
//!              s (delta + b s)
//! zeta(s) = ---------------------,    b = delta a1 - kappa
//!            1 + a1 s + a2 s^2
//! ```
//!
//! Two numbers are fixed by the long waves: the end correction `delta a` and the
//! resistance `kappa (ka)^2`, with `delta` 0.6133 and `kappa` 1/4 for a plain
//! pipe, 0.8216 and 1/2 for a flanged one. `a1` and `a2` were fitted once,
//! minimising the worst error in `|R| = |(zeta - 1) / (zeta + 1)|` and in the
//! end correction over `0 < ka <= 3`:
//!
//! | mouth | `a1` | `a2` | `b` | against | worst `|R|` | worst end correction, `ka <= 2` | `ka <= 3` |
//! |---|---|---|---|---|---|---|---|
//! | unflanged | 0.5840 | 0.1487 | 0.1082 | Levine and Schwinger (1948) | 0.014 | 0.009 a | 0.035 a |
//! | flanged | 0.8215 | 0.2083 | 0.1749 | Norris and Sheng (1989) | 0.010 | 0.010 a | 0.025 a |
//!
//! It is passive at every frequency, since its real part is
//! `x^2 (kappa + b a2 x^2)` over a square, `x = ka`, with `a1`, `a2` and `b`
//! positive. Beyond `ka` of about 3 it is an extrapolation: it tends to the
//! resistance `b / a2`, 0.73 and 0.84, where a real mouth tends to 1, and the
//! pipe is not one-dimensional there anyway.

use crate::audio::radiation::{FLANGED_END_CORRECTION, UNFLANGED_END_CORRECTION};

/// The coefficients of one kind of mouth, all dimensionless.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MouthLoad {
    /// End correction over the radius at long waves.
    pub delta: f64,
    /// Resistance over `(ka)^2` at long waves.
    pub kappa: f64,
    pub a1: f64,
    pub a2: f64,
}

impl MouthLoad {
    pub const UNFLANGED: Self = Self {
        delta: UNFLANGED_END_CORRECTION,
        kappa: 0.25,
        a1: 0.5840,
        a2: 0.1487,
    };

    pub const FLANGED: Self = Self {
        delta: FLANGED_END_CORRECTION,
        kappa: 0.5,
        a1: 0.8215,
        a2: 0.2083,
    };

    pub fn of(flanged: bool) -> Self {
        if flanged {
            Self::FLANGED
        } else {
            Self::UNFLANGED
        }
    }

    /// The numerator's `s^2` coefficient.
    pub fn b(&self) -> f64 {
        self.delta * self.a1 - self.kappa
    }

    /// Real and imaginary parts of `zeta` at `ka`.
    pub fn impedance(&self, ka: f64) -> (f64, f64) {
        let (re, im) = (1.0 - self.a2 * ka * ka, self.a1 * ka);
        let (top_re, top_im) = (-self.b() * ka * ka, self.delta * ka);
        let square = re * re + im * im;
        (
            (top_re * re + top_im * im) / square,
            (top_im * re - top_re * im) / square,
        )
    }
}

/// Time over which the load follows the density and speed of sound of the gas
/// at the mouth [s]: long against any wave, short against warming up.
const GAS_FOLLOWS: f64 = 0.01;

/// The load on one open end of a duct, and the two states it carries.
///
/// The outside pressure is `ambient + z`, with `z = rho c zeta u` of the
/// outward velocity `u` on the face. In time, `zeta` is `b / a2` of `u` plus
/// the response of
///
/// ```text
/// a2 x'' + a1 x' + x = u,    ' = (a / c) d/dt
/// z / (rho c) = D u + (delta - D a1) x' - D x,    D = b / a2
/// ```
///
/// stepped by the implicit midpoint rule, which takes the face velocity at the
/// middle of the substep, where the solver has it, and is stable and passive
/// for a substep of any length. The states are velocities [m/s], so a change of
/// `rho c` rescales the load without moving them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Radiator {
    load: MouthLoad,
    radius: f64,
    pub(super) density: f64,
    pub(super) sound_speed: f64,
    x: f64,
    v: f64,
}

impl Radiator {
    /// A load at rest on a mouth of `radius` [m] in gas of this density and
    /// speed of sound.
    pub(super) fn new(load: MouthLoad, radius: f64, density: f64, sound_speed: f64) -> Self {
        Self {
            load,
            radius,
            density,
            sound_speed,
            x: 0.0,
            v: 0.0,
        }
    }

    /// The substep `h` in units of `a / c`, and `v` in the middle of it as
    /// `(at rest + gain u)`.
    fn midpoint(&self, h: f64) -> (f64, f64, f64) {
        let step = h * self.sound_speed / self.radius;
        let k = step / (2.0 * self.load.a2);
        let divide = 1.0 / (1.0 + k * (self.load.a1 + 0.5 * step));
        (step, (self.v - k * self.x) * divide, k * divide)
    }

    /// `z` in the middle of a substep of `h` seconds as `(resistance, rest)`,
    /// `z = resistance u + rest` [Pa], `u` the face velocity there [m/s].
    pub(super) fn over(&self, h: f64) -> (f64, f64) {
        let (step, rest, gain) = self.midpoint(h);
        let direct = self.load.b() / self.load.a2;
        let slope = self.load.delta - direct * (self.load.a1 + 0.5 * step);
        let z = self.density * self.sound_speed;
        (
            z * (direct + slope * gain),
            z * (slope * rest - direct * self.x),
        )
    }

    /// Moves the states over a substep whose face velocity was `u`, and the
    /// load towards the gas now on the face.
    pub(super) fn advance(&mut self, h: f64, u: f64, density: f64, sound_speed: f64) {
        let (step, rest, gain) = self.midpoint(h);
        let v = rest + gain * u;
        self.x += step * v;
        self.v = 2.0 * v - self.v;
        let share = h / (GAS_FOLLOWS + h);
        self.density += share * (density - self.density);
        self.sound_speed += share * (sound_speed - self.sound_speed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `(ka, |R|, end correction / a)` of Levine and Schwinger's integrals.
    const LEVINE_SCHWINGER: [(f64, f64, f64); 9] = [
        (0.05, 0.9988, 0.6123),
        (0.1, 0.9951, 0.6110),
        (0.25, 0.9707, 0.6032),
        (0.5, 0.8964, 0.5818),
        (1.0, 0.6951, 0.5274),
        (1.5, 0.5008, 0.4713),
        (2.0, 0.3462, 0.4169),
        (2.5, 0.2332, 0.3636),
        (3.0, 0.1543, 0.3083),
    ];

    /// Norris and Sheng's formulas for a flanged pipe.
    fn norris_sheng(ka: f64) -> (f64, f64) {
        let top = 1.0 + 0.323 * ka - 0.077 * ka * ka;
        let reflection = top / (1.0 + 0.323 * ka + (1.0 - 0.077) * ka * ka);
        let shorter = 1.0 + (0.77 * ka).powi(2) / (1.0 + 0.77 * ka);
        (reflection, FLANGED_END_CORRECTION / shorter)
    }

    /// `|R|` and the end correction over the radius.
    fn reflection(load: MouthLoad, ka: f64) -> (f64, f64) {
        let (re, im) = load.impedance(ka);
        // R = (zeta - 1) / (zeta + 1) = -|R| exp(-2 i ka l / a).
        let square = (re + 1.0).powi(2) + im * im;
        let (r, i) = ((re * re + im * im - 1.0) / square, 2.0 * im / square);
        (r.hypot(i), (-i).atan2(-r) / (-2.0 * ka))
    }

    fn assert_follows(load: MouthLoad, ka: f64, theory: (f64, f64)) {
        let got = reflection(load, ka);
        let correction = if ka <= 2.0 { 0.01 } else { 0.036 };
        assert!(
            (got.0 - theory.0).abs() <= 0.015 && (got.1 - theory.1).abs() <= correction,
            "ka {ka}: {got:?} against {theory:?}"
        );
    }

    #[test]
    fn the_unflanged_load_follows_levine_and_schwinger() {
        for (ka, r, l) in LEVINE_SCHWINGER {
            assert_follows(MouthLoad::UNFLANGED, ka, (r, l));
        }
    }

    #[test]
    fn the_flanged_load_follows_norris_and_sheng() {
        for i in 1..=60 {
            let ka = 0.05 * f64::from(i);
            assert_follows(MouthLoad::FLANGED, ka, norris_sheng(ka));
        }
    }

    #[test]
    fn long_waves_see_the_textbook_resistance_and_end_correction() {
        for (load, kappa, delta) in [
            (MouthLoad::UNFLANGED, 0.25, 0.6133),
            (MouthLoad::FLANGED, 0.5, 0.8216),
        ] {
            let ka = 1e-3;
            let (re, im) = load.impedance(ka);
            assert!((re / (ka * ka) - kappa).abs() < 1e-5, "{re}");
            assert!((im / ka - delta).abs() < 1e-5, "{im}");
        }
    }

    /// Driven by a sine, the stepped load settles to its impedance.
    #[test]
    fn the_stepped_load_has_the_impedance_it_was_given() {
        let (density, c, radius) = (1.2, 340.0, 0.05);
        for load in [MouthLoad::UNFLANGED, MouthLoad::FLANGED] {
            for ka in [0.1, 0.5, 1.0, 2.0] {
                let omega = ka * c / radius;
                let h = std::f64::consts::TAU / omega / 400.0;
                let mut radiator = Radiator::new(load, radius, density, c);
                let (mut re, mut im) = (0.0, 0.0);
                for i in 0..400 * 60 {
                    // The face velocity in the middle of the substep.
                    let phase = omega * h * (f64::from(i) + 0.5);
                    let u = phase.sin();
                    let (resistance, rest) = radiator.over(h);
                    if i >= 400 * 59 {
                        let z = (resistance * u + rest) / (density * c);
                        re += z * phase.sin() / 200.0;
                        im += z * phase.cos() / 200.0;
                    }
                    radiator.advance(h, u, density, c);
                }
                let theory = load.impedance(ka);
                assert!(
                    (re - theory.0).hypot(im - theory.1) < 1e-3,
                    "ka {ka}: {re} {im} against {theory:?}"
                );
            }
        }
    }

    #[test]
    fn the_load_is_passive_at_every_frequency() {
        for load in [MouthLoad::UNFLANGED, MouthLoad::FLANGED] {
            assert!(load.a1 > 0.0 && load.a2 > 0.0 && load.b() > 0.0);
            assert_eq!(load.impedance(0.0).0, 0.0);
            for i in -4000..=4000 {
                let ka = 10f64.powf(f64::from(i) / 1000.0);
                assert!(load.impedance(ka).0 >= 0.0, "ka {ka}");
            }
        }
    }
}
