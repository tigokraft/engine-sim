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
//! With `s = j ka` taken in the gas at the lip, hot gas raises the resistance.
//! Mahan, Cline and Jones (JASA 75, 1984, 63-71), pooling their own
//! measurements with Fricker and Roberts' up to 1000 C and Cummings', fit
//! `log10` of the resistance over the hot gas's `rho c` by
//! `0.0008 dT - 0.508 + 1.968 log10(ka)`, `dT` the gas over the air outside
//! [K]. So the long waves' `kappa` becomes `kappa m` with `m = 10^(0.0008 dT)`,
//! `dT` held within the measured 0 to 1000 K. The measurements are of
//! unflanged pipes; a flanged mouth is given the same `m`.
//!
//! In a causal passive load resistance and reactance are one function's two
//! parts (Kramers and Kronig), so a resistance raised over a wider band needs
//! a larger reactance. Their finding no trend in the reactance, which is
//! within its scatter, cannot hold exactly, and holding it would instead take
//! the resistance away from high tones, which leave a pipe freely.
//!
//! So the end correction grows by the least that keeps the resistance within
//! 15 % of `m` times the cold load's up to `ka` of 0.7, and the high-`ka`
//! limit `b / a2` stays the cold one:
//!
//! ```text
//! u = m - 1,   a2 = a2_cold + (2 - a2_cold) u^2 / (1 + u^2)
//! delta = delta_cold (1 + F(m)^8 - F(1)^8)^(1/8),   F^2 = m (c1 m + c2)
//! b = a2 b_cold / a2_cold,   a1 = (kappa m + b) / delta
//! ```
//!
//! `c1`, `c2` are 0.0695, 0.413 unflanged and 0.1405, 0.482 flanged, fitted to
//! that least end correction; `m = 1` is the cold load. Worst errors against
//! `m` times the cold load's resistance / the cold load's reactance, and the
//! power passed, `1 - |R|^2`, over the cold load's [dB]:
//!
//! | mouth | `m` (`dT` [K]) | `delta / delta_cold` | `ka <= 0.35` | `ka <= 0.7` | `ka <= 1` | power at `ka` .35 .7 1 2 3 |
//! |---|---|---|---|---|---|---|
//! | unflanged | 1.5 (220) | 1.03 | 0.012 / 0.034 | 0.015 / 0.048 | 0.070 / 0.163 | +1.7 +1.4 +1.1 +0.3 -0.0 |
//! | unflanged | 2 (376) | 1.12 | 0.017 / 0.117 | 0.064 / 0.117 | 0.234 / 0.267 | +2.8 +2.1 +1.4 +0.2 -0.1 |
//! | unflanged | 3 (596) | 1.38 | 0.025 / 0.378 | 0.137 / 0.378 | 0.365 / 0.378 | +4.3 +2.9 +1.8 +0.3 -0.1 |
//! | unflanged | 4 (753) | 1.67 | 0.044 / 0.666 | 0.148 / 0.666 | 0.416 / 0.666 | +5.2 +3.4 +2.2 +0.4 -0.0 |
//! | unflanged | 6 (973) | 2.23 | 0.074 / 1.232 | 0.150 / 1.232 | 0.476 / 1.232 | +6.4 +4.0 +2.5 +0.5 +0.0 |
//! | flanged | 1.5 (220) | 1.09 | 0.024 / 0.092 | 0.102 / 0.092 | 0.198 / 0.172 | +1.4 +0.9 +0.6 +0.1 -0.0 |
//! | flanged | 2 (376) | 1.26 | 0.019 / 0.258 | 0.139 / 0.258 | 0.296 / 0.258 | +2.4 +1.5 +0.9 +0.2 -0.0 |
//! | flanged | 3 (596) | 1.65 | 0.020 / 0.650 | 0.151 / 0.650 | 0.382 / 0.650 | +3.7 +2.1 +1.3 +0.2 +0.0 |
//! | flanged | 4 (753) | 2.04 | 0.046 / 1.044 | 0.151 / 1.044 | 0.430 / 1.044 | +4.4 +2.4 +1.4 +0.3 +0.1 |
//! | flanged | 6 (973) | 2.82 | 0.078 / 1.820 | 0.150 / 1.820 | 0.488 / 1.820 | +5.1 +2.5 +1.5 +0.3 +0.1 |
//!
//! Up to `m` of 6 the power passed at `ka` of 2 and 3 is within 0.51 dB of the
//! cold load's.

use crate::audio::radiation::{FLANGED_END_CORRECTION, UNFLANGED_END_CORRECTION};

/// Decades the resistance rises by per kelvin of gas over the air outside.
const DECADES_PER_KELVIN: f64 = 0.0008;

/// Largest temperature excess the rise was measured at [K].
const MEASURED_EXCESS: f64 = 1000.0;

/// `a2` a very hot mouth tends to, about `1 / 0.7^2`, which puts the load's
/// resonance at the top of the band its resistance is held over.
const HOT_A2: f64 = 2.0;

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
    /// `c1` and `c2` of the growth of `delta` with a hot mouth's `m`.
    stretch: [f64; 2],
}

impl MouthLoad {
    pub const UNFLANGED: Self = Self {
        delta: UNFLANGED_END_CORRECTION,
        kappa: 0.25,
        a1: 0.5840,
        a2: 0.1487,
        stretch: [0.0695, 0.413],
    };

    pub const FLANGED: Self = Self {
        delta: FLANGED_END_CORRECTION,
        kappa: 0.5,
        a1: 0.8215,
        a2: 0.2083,
        stretch: [0.1405, 0.482],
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
        let rise = u * u / (1.0 + u * u);
        let more_a2 = (HOT_A2 - self.a2) * rise;
        let [c1, c2] = self.stretch;
        // `F^8` of the module's formula.
        let eighth = |m: f64| (m * (c1 * m + c2)).powi(4);
        // The difference first: it is exactly nothing at `m = 1`.
        let delta = self.delta * (1.0 + (eighth(m) - eighth(1.0))).sqrt().sqrt().sqrt();
        // `b` over `a2`, the resistance short waves see.
        let limit = self.b() / self.a2;
        // Written as a change, so that `m = 1` is the cold load to the bit.
        let more_a1 = self.kappa * u + limit * more_a2 - self.a1 * (delta - self.delta);
        Self {
            delta,
            kappa: self.kappa * m,
            a1: self.a1 + more_a1 / delta,
            a2: self.a2 + more_a2,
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

    /// Against Mahan, Cline and Jones: `m` times the cold load's resistance,
    /// held to 20 %, the scatter of their fit (`r^2` of 0.91 on the intercept
    /// is about 0.07 decades). At `ka` of 1, above the band the load was
    /// fitted over, 700 and 900 K are held to the 40 % of the module's table.
    #[test]
    fn a_hot_mouth_follows_the_measured_resistance() {
        let ambient = 300.0;
        let load = MouthLoad::UNFLANGED;
        for (temperature, at_one) in [(500.0, 0.2), (700.0, 0.4), (900.0, 0.4)] {
            let excess: f64 = temperature - ambient;
            let rise = 10f64.powf(0.0008 * excess);
            for (ka, limit) in [(0.35, 0.2), (0.6, 0.2), (1.0, at_one)] {
                let (hot, cold) = (load.heated(excess).impedance(ka), load.impedance(ka));
                let off = hot.0 / cold.0 / rise - 1.0;
                assert!(off.abs() <= limit, "{temperature} K, ka {ka}: {off}");
            }
        }
    }

    /// Short waves leave a pipe freely whatever its gas.
    #[test]
    fn a_hot_mouth_passes_high_tones_as_a_cold_one() {
        let passed = |load: MouthLoad, ka| {
            let (re, im) = load.impedance(ka);
            4.0 * re / ((1.0 + re).powi(2) + im * im)
        };
        for cold in [MouthLoad::UNFLANGED, MouthLoad::FLANGED] {
            for j in 0..=500 {
                let m = 1.0 + f64::from(j) / 100.0;
                for ka in [2.0, 3.0] {
                    let db = 10.0 * (passed(cold.raised(m), ka) / passed(cold, ka)).log10();
                    assert!(db.abs() <= 1.0, "m {m}, ka {ka}: {db} dB");
                }
            }
        }
    }

    /// The end correction only grows with temperature, and stays short of what
    /// the air outside as the load's gas would give, `T / T0` times the cold
    /// one in units of the hot gas's `ka`.
    #[test]
    fn a_hot_mouth_lengthens_no_more_than_the_outside_air_would() {
        let ambient = 300.0;
        for cold in [MouthLoad::UNFLANGED, MouthLoad::FLANGED] {
            let mut last = cold.delta;
            for excess in (0..=1000).map(f64::from) {
                let delta = cold.heated(excess).delta;
                let most = cold.delta * (ambient + excess) / ambient;
                assert!(delta >= last && delta <= most, "{excess} K: {delta}");
                last = delta;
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
