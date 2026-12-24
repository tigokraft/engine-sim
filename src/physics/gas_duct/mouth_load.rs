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
//!
//! # Hot gas leaving into cold air
//!
//! With `s = j ka` taken in the gas at the lip, hot gas raises the resistance
//! and leaves the reactance alone. Mahan, Cline and Jones (JASA 75, 1984,
//! 63-71), pooling their own measurements with Fricker and Roberts' up to
//! 1000 C and Cummings', fit `log10` of the resistance over the hot gas's
//! `rho c` by `0.0008 dT - 0.508 + 1.968 log10(ka)`, `dT` the gas over the
//! air outside [K]. So the long waves' `kappa` becomes `kappa m` with
//! `m = 10^(0.0008 dT)`, `dT` held within the measured 0 to 1000 K. The
//! measurements are of unflanged pipes; a flanged mouth is given the same `m`.
//!
//! A passive load cannot raise its resistance up to high `ka` and keep its
//! reactance (Kramers and Kronig), so `a1` and `a2` follow `m` to fit
//! resistance `m` times the cold load's and the cold load's reactance below
//! `ka` of 1:
//!
//! ```text
//! u = m - 1,   b = b_cold / m^4,   a1 = (kappa m + b) / delta
//! a2 = a2_cold + p u + q u^2
//! ```
//!
//! with `p`, `q` 0.11, 0.127 unflanged and 0.28, 0.27 flanged; `m = 1` is the
//! cold load. Worst relative errors, resistance / reactance:
//!
//! | mouth | `m` (`dT` [K]) | `ka <= 0.35` | `ka <= 0.7` | `ka <= 1` |
//! |---|---|---|---|---|
//! | unflanged | 1.5 (220) | 0.005 / 0.009 | 0.015 / 0.047 | 0.016 / 0.12 |
//! | unflanged | 2 (376) | 0.007 / 0.027 | 0.011 / 0.14 | 0.051 / 0.34 |
//! | unflanged | 3 (596) | 0.018 / 0.079 | 0.061 / 0.43 | 0.34 / 0.91 |
//! | unflanged | 4 (753) | 0.031 / 0.16 | 0.26 / 0.84 | 0.67 / 1.23 |
//! | unflanged | 6 (973) | 0.054 / 0.47 | 0.73 / 1.25 | 0.93 / 1.26 |
//! | flanged | 1.5 (220) | 0.013 / 0.023 | 0.026 / 0.13 | 0.026 / 0.33 |
//! | flanged | 2 (376) | 0.016 / 0.065 | 0.030 / 0.35 | 0.22 / 0.78 |
//! | flanged | 3 (596) | 0.022 / 0.20 | 0.33 / 0.93 | 0.70 / 1.28 |
//!
//! Above `ka` of 1 a hot load is only passive and bounded: its `b` all but
//! vanishes, so at `ka` of 2 an unflanged mouth resists 0.8 of what the cold
//! one does at `m` of 2 and 0.3 at 3, and reflects more.

use crate::audio::radiation::{FLANGED_END_CORRECTION, UNFLANGED_END_CORRECTION};

/// Decades the resistance rises by per kelvin of gas over the air outside.
const DECADES_PER_KELVIN: f64 = 0.0008;

/// Largest temperature excess the rise was measured at [K].
const MEASURED_EXCESS: f64 = 1000.0;

/// Change of the followed temperature excess below which a load keeps its
/// coefficients [K]: under 0.1 % of resistance.
const EXCESS_STEP: f64 = 0.5;

/// Factor on the resistance of a mouth passing gas `excess` kelvin hotter than
/// the air outside.
pub fn resistance_rise(excess: f64) -> f64 {
    (std::f64::consts::LN_10 * DECADES_PER_KELVIN * excess.clamp(0.0, MEASURED_EXCESS)).exp()
}

/// The gas at a mouth's lip, as its load and the sound it radiates need it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LipGas {
    /// [kg/m^3].
    pub density: f64,
    /// [m/s].
    pub sound_speed: f64,
    /// Temperature over that of the air outside [K].
    pub excess: f64,
}

/// The coefficients of one kind of mouth, all dimensionless.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MouthLoad {
    /// End correction over the radius at long waves.
    pub delta: f64,
    /// Resistance over `(ka)^2` at long waves.
    pub kappa: f64,
    pub a1: f64,
    pub a2: f64,
    /// `p` and `q` of the growth of `a2` with a hot mouth's `m`.
    growth: [f64; 2],
}

impl MouthLoad {
    pub const UNFLANGED: Self = Self {
        delta: UNFLANGED_END_CORRECTION,
        kappa: 0.25,
        a1: 0.5840,
        a2: 0.1487,
        growth: [0.11, 0.127],
    };

    pub const FLANGED: Self = Self {
        delta: FLANGED_END_CORRECTION,
        kappa: 0.5,
        a1: 0.8215,
        a2: 0.2083,
        growth: [0.28, 0.27],
    };

    pub fn of(flanged: bool) -> Self {
        if flanged {
            Self::FLANGED
        } else {
            Self::UNFLANGED
        }
    }

    /// This cold load on a mouth passing gas `excess` kelvin hotter than the
    /// air outside.
    pub fn heated(&self, excess: f64) -> Self {
        self.raised(resistance_rise(excess))
    }

    /// This cold load with `m` times the resistance.
    fn raised(&self, m: f64) -> Self {
        let u = m - 1.0;
        let cold = self.b();
        let b = cold / (m * m * m * m);
        let [p, q] = self.growth;
        Self {
            kappa: self.kappa * m,
            // Written as a change, so that `m = 1` is the cold load to the bit.
            a1: self.a1 + (self.kappa * u + b - cold) / self.delta,
            a2: self.a2 + u * (p + q * u),
            ..*self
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

/// Time over which the load follows the gas at the mouth [s]: long against any wave, short against warming up.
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
/// `rho c` rescales the load without moving them. A hot mouth's coefficients
/// follow the gas too: with `a1` and `a2` positive the states' energy
/// `x^2 + a2 v^2` is only fed by `u`, and by `a2` rising, which is slow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Radiator {
    cold: MouthLoad,
    /// `cold` heated by `heated_at` kelvin.
    load: MouthLoad,
    heated_at: f64,
    radius: f64,
    pub(super) gas: LipGas,
    x: f64,
    v: f64,
}

impl Radiator {
    /// The cold `load` at rest on a mouth of `radius` [m] with this gas on it.
    pub(super) fn new(load: MouthLoad, radius: f64, gas: LipGas) -> Self {
        Self {
            cold: load,
            load: load.heated(gas.excess),
            heated_at: gas.excess,
            radius,
            gas,
            x: 0.0,
            v: 0.0,
        }
    }

    /// The substep `h` in units of `a / c`, and `v` in the middle of it as
    /// `(at rest + gain u)`.
    fn midpoint(&self, h: f64) -> (f64, f64, f64) {
        let step = h * self.gas.sound_speed / self.radius;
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
        let z = self.gas.density * self.gas.sound_speed;
        (
            z * (direct + slope * gain),
            z * (slope * rest - direct * self.x),
        )
    }

    /// Moves the states over a substep whose face velocity was `u`, and the
    /// load towards the gas now on the face.
    pub(super) fn advance(&mut self, h: f64, u: f64, gas: LipGas) {
        let (step, rest, gain) = self.midpoint(h);
        let v = rest + gain * u;
        self.x += step * v;
        self.v = 2.0 * v - self.v;
        let share = h / (GAS_FOLLOWS + h);
        self.gas.density += share * (gas.density - self.gas.density);
        self.gas.sound_speed += share * (gas.sound_speed - self.gas.sound_speed);
        self.gas.excess += share * (gas.excess - self.gas.excess);
        if (self.gas.excess - self.heated_at).abs() > EXCESS_STEP {
            self.load = self.cold.heated(self.gas.excess);
            self.heated_at = self.gas.excess;
        }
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

    fn cold(density: f64, sound_speed: f64) -> LipGas {
        LipGas {
            density,
            sound_speed,
            excess: 0.0,
        }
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
                let gas = cold(density, c);
                let mut radiator = Radiator::new(load, radius, gas);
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
                    radiator.advance(h, u, gas);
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

    #[test]
    fn a_mouth_no_hotter_than_the_air_has_the_cold_load() {
        for load in [MouthLoad::UNFLANGED, MouthLoad::FLANGED] {
            for excess in [-200.0, 0.0] {
                assert_eq!(load.heated(excess), load);
            }
        }
    }

    /// Against Mahan, Cline and Jones: `m` times the resistance and the same
    /// reactance. The resistance is held to 20 %, the scatter of their fit
    /// (`r^2` of 0.91 on the intercept is about 0.07 decades), or at `ka` of 1
    /// and 900 K to the 35 % this form of load can do. Their reactance shows
    /// no trend, so it is held only to what the form can do while raising the
    /// resistance, which grows with `ka` and temperature.
    #[test]
    fn a_hot_mouth_follows_the_measured_resistance() {
        let ambient = 300.0;
        // (temperature, [(ka, resistance limit, reactance limit)]).
        let limits = [
            (
                500.0,
                [(0.35, 0.2, 0.02), (0.6, 0.2, 0.05), (1.0, 0.2, 0.13)],
            ),
            (
                700.0,
                [(0.35, 0.2, 0.04), (0.6, 0.2, 0.15), (1.0, 0.2, 0.4)],
            ),
            (
                900.0,
                [(0.35, 0.2, 0.09), (0.6, 0.2, 0.45), (1.0, 0.36, 0.95)],
            ),
        ];
        let load = MouthLoad::UNFLANGED;
        for (temperature, rows) in limits {
            let excess: f64 = temperature - ambient;
            let rise = 10f64.powf(0.0008 * excess);
            for (ka, resistance, reactance) in rows {
                let (hot, cold) = (load.heated(excess).impedance(ka), load.impedance(ka));
                let r = hot.0 / cold.0 / rise - 1.0;
                let x = hot.1 / cold.1 - 1.0;
                assert!(r.abs() <= resistance, "{temperature} K, ka {ka}: {r}");
                assert!(x.abs() <= reactance, "{temperature} K, ka {ka}: {x}");
            }
        }
    }

    #[test]
    fn a_hot_load_is_passive_at_every_frequency() {
        for cold in [MouthLoad::UNFLANGED, MouthLoad::FLANGED] {
            for j in 0..=900 {
                let load = cold.raised(1.0 + f64::from(j) / 100.0);
                assert!(load.a1 > 0.0 && load.a2 > 0.0 && load.b() > 0.0);
                for i in -300..=300 {
                    let ka = 10f64.powf(f64::from(i) / 100.0);
                    let (re, im) = load.impedance(ka);
                    assert!(re >= 0.0 && re.hypot(im) < 3.0, "ka {ka}: {re} {im}");
                }
            }
        }
    }

    /// The gas on the lip swinging between 400 and 1100 K at 200 Hz, under a
    /// tone and then silence: the load never gives out more than it took, and
    /// rings down.
    #[test]
    fn the_load_stays_stable_while_the_gas_swings() {
        let (ambient, pressure, radius, h) = (300.0, 101_325.0, 0.03, 1.0 / 192_000.0);
        let gas = |temperature: f64| LipGas {
            density: pressure / (287.0 * temperature),
            sound_speed: (1.4 * 287.0 * temperature).sqrt(),
            excess: temperature - ambient,
        };
        for load in [MouthLoad::UNFLANGED, MouthLoad::FLANGED] {
            let mut radiator = Radiator::new(load, radius, gas(400.0));
            let (mut work, mut largest) = (0.0, 0.0f64);
            for i in 0..192_000 {
                let t = f64::from(i) * h;
                let temperature = 750.0 - 350.0 * (std::f64::consts::TAU * 200.0 * t).cos();
                let u = if i < 96_000 {
                    (std::f64::consts::TAU * 1500.0 * t).sin()
                } else {
                    0.0
                };
                let (resistance, rest) = radiator.over(h);
                let z = resistance * u + rest;
                radiator.advance(h, u, gas(temperature));
                work += z * u * h;
                largest = largest.max(z.abs());
                assert!(work >= -1e-9, "step {i}: {work}");
            }
            // No more than the pressure of a plane wave of that velocity, twice.
            assert!(largest < 2.0 * 1.2 * 340.0, "{largest}");
            assert!(radiator.x.abs() < 1e-9 && radiator.v.abs() < 1e-9);
        }
    }
}
