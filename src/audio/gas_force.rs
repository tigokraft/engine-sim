//! The gas pressure of each cylinder, and what of it reaches the listener.
//!
//! Gas pushes on the head face with `F = p A` and, through the piston, rod and
//! crank, on the main bearings with the same force the other way. The head is
//! bolted down and the force is reacted inside the structure, so how much of it
//! the surfaces let out is not to be had from a free plate or a free beam: both
//! came out 14 to 19 dB over measured blocks at 0.5 to 2 kHz. What is used is
//! a measured one, [`ATTENUATION`], and each cylinder's share of it,
//! [`cylinder_share`].
//!
//! # Two bands, one crossover
//!
//! Above [`CROSSOVER_HZ`] the pressure goes into the modes of the casting (see
//! [`crate::audio::impacts`]), each cylinder's where its bore is on the head.
//! The band about every mode carries the curve, by a gain of its own beside the
//! one a valve seating uses, through the same filter.
//!
//! Below it the casting has no modes, and [`LowBand`] puts the curve on the
//! cylinders' summed pressures.
//!
//! Both bands are cut by a fourth-order Linkwitz-Riley at the crossover, so
//! neither is counted twice.

use crate::audio::filters::{Biquad, BiquadCoeffs};
use crate::physics::engine_block::CYCLE_TABLE;

/// Frequency where the block's bending hands over to the casting's modes [Hz].
pub const CROSSOVER_HZ: f64 = crate::audio::impacts::CASTING_BAND_HZ.0;

/// The structure attenuation: sound pressure at one metre over cylinder
/// pressure, both in pascals, as `(Hz, dB)`, not A-weighted.
///
/// The AVL generic curve, read from Figs. 9 and 20 of SAE 2014-01-1272
/// (<https://www.osti.gov/servlets/purl/1123537>). It relates one cylinder's
/// pressure to the noise of the whole engine.
pub const ATTENUATION: [(f64, f64); 21] = [
    (100.0, -141.8),
    (125.0, -137.8),
    (160.0, -133.2),
    (200.0, -128.9),
    (250.0, -123.9),
    (315.0, -118.3),
    (400.0, -112.6),
    (500.0, -107.7),
    (630.0, -103.3),
    (800.0, -99.4),
    (1_000.0, -96.4),
    (1_250.0, -93.6),
    (1_600.0, -90.9),
    (2_000.0, -89.9),
    (2_500.0, -90.1),
    (3_150.0, -91.5),
    (4_000.0, -94.8),
    (5_000.0, -99.8),
    (6_300.0, -107.6),
    (8_000.0, -119.2),
    (10_000.0, -132.9),
];

/// Cylinders of the engine [`ATTENUATION`] is taken to stand for [-]. Our
/// inference: the source does not say which engine its curve sums over.
pub const REFERENCE_CYLINDERS: f64 = 4.0;

/// [`ATTENUATION`] at `hz` [dB], straight in dB over log frequency and
/// continuing the end slopes beyond its ends.
pub fn attenuation_db(hz: f64) -> f64 {
    let above = ATTENUATION.partition_point(|&(f, _)| f < hz);
    let i = above.clamp(1, ATTENUATION.len() - 1);
    let ((low, from), (high, to)) = (ATTENUATION[i - 1], ATTENUATION[i]);
    from + (to - from) * (hz / low).ln() / (high / low).ln()
}

/// Mean square pressure at one metre per mean square pressure in one cylinder
/// at `hz` [-]: its share of [`ATTENUATION`], an equal one for each of the
/// [`REFERENCE_CYLINDERS`]. That share is our inference too.
pub fn cylinder_share(hz: f64) -> f64 {
    10f64.powf(attenuation_db(hz) / 10.0) / REFERENCE_CYLINDERS
}

/// Coefficients of the periodic cubic spline through a cycle table.
///
/// A table has one point every few crank degrees, and at idle that is under a
/// thousand points a second. Straight lines between them leave images of the
/// pressure in the band the casting rings in; a cubic spline through the same
/// points puts them far lower.
pub fn spline(table: &[f32; CYCLE_TABLE]) -> [f32; CYCLE_TABLE] {
    let pole = 3f32.sqrt() - 2.0;
    let mut out = *table;
    // Each pass runs twice round, by when its start is forgotten.
    let mut last = 0.0;
    for k in 0..2 * CYCLE_TABLE {
        last = 6.0 * table[k % CYCLE_TABLE] + pole * last;
        out[k % CYCLE_TABLE] = last;
    }
    let causal = out;
    let mut next = 0.0;
    for k in (0..2 * CYCLE_TABLE).rev() {
        next = pole * (next - causal[k % CYCLE_TABLE]);
        out[k % CYCLE_TABLE] = next;
    }
    out
}

/// The spline of `coefficients` at cycle `phase`, point `k` of its table
/// standing at `(k + 0.5) / CYCLE_TABLE`.
#[inline]
pub fn read_spline(coefficients: &[f32; CYCLE_TABLE], phase: f32) -> f32 {
    let x = phase.rem_euclid(1.0) * CYCLE_TABLE as f32 - 0.5;
    let floor = x.floor();
    let t = x - floor;
    let i = (floor as i32).rem_euclid(CYCLE_TABLE as i32) as usize;
    let at = |k: usize| coefficients[(i + k + CYCLE_TABLE - 1) % CYCLE_TABLE];
    let (t2, t3, u) = (t * t, t * t * t, 1.0 - t);
    (at(0) * u * u * u
        + at(1) * (3.0 * t3 - 6.0 * t2 + 4.0)
        + at(2) * (-3.0 * t3 + 3.0 * t2 + 3.0 * t + 1.0)
        + at(3) * t3)
        / 6.0
}

/// A fourth-order Linkwitz-Riley half: two equal Butterworth sections.
#[derive(Debug, Clone, Copy)]
pub struct Crossover([Biquad; 2]);

impl Crossover {
    /// The half above the crossover.
    pub fn above(sample_rate: f32) -> Self {
        let c = BiquadCoeffs::highpass(sample_rate, CROSSOVER_HZ as f32, (0.5f32).sqrt());
        Self([Biquad::new(c); 2])
    }

    /// The half below it.
    pub fn below(sample_rate: f32) -> Self {
        let c = BiquadCoeffs::lowpass(sample_rate, CROSSOVER_HZ as f32, (0.5f32).sqrt());
        Self([Biquad::new(c); 2])
    }

    /// One sample through.
    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.0[0].process(x);
        self.0[1].process(y)
    }

    /// Stills it.
    pub fn reset(&mut self) {
        self.0.iter_mut().for_each(Biquad::reset);
    }
}

/// Corner, sharpness and passband level of the second-order high pass that
/// follows [`cylinder_share`] below the crossover [Hz, -, dB]: fitted to the
/// curve from 100 to 300 Hz, within 0.2 dB there.
const LOW_BAND_CORNER_HZ: f64 = 485.0;
const LOW_BAND_Q: f32 = 2.75;
const LOW_BAND_GAIN_DB: f64 = -120.87;

/// The block below the crossover: the cylinders' pressures summed, in pascals,
/// to pascals at one metre out.
#[derive(Debug, Clone)]
pub struct LowBand {
    shape: Biquad,
    /// Passband pressure per pascal in a cylinder [-].
    gain: f32,
    crossover: Crossover,
}

impl LowBand {
    /// The low band at `sample_rate`.
    pub fn new(sample_rate: f32) -> Self {
        Self {
            shape: Biquad::new(BiquadCoeffs::highpass(
                sample_rate,
                LOW_BAND_CORNER_HZ as f32,
                LOW_BAND_Q,
            )),
            gain: 10f64.powf(LOW_BAND_GAIN_DB / 20.0) as f32,
            crossover: Crossover::below(sample_rate),
        }
    }

    /// Pressure at one metre over this sample for the sum of the cylinders'
    /// pressures [Pa].
    #[inline]
    pub fn process(&mut self, pressure: f32) -> f32 {
        let shaped = self.shape.process(pressure) * self.gain;
        self.crossover.process(shaped)
    }

    /// Stills it.
    pub fn reset(&mut self) {
        self.shape.reset();
        self.crossover.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::orders::fft;
    use crate::audio::impacts::{drive_points, Casting, CastingRadiator, BORE_CENTRE};
    use crate::audio::structure::StructuralSpec;
    use std::f64::consts::TAU;

    const FS: f32 = 48_000.0;

    #[test]
    fn the_spline_passes_through_its_table_and_has_small_images() {
        let table: [f32; CYCLE_TABLE] = std::array::from_fn(|k| {
            (TAU as f32 * 8.0 * (k as f32 + 0.5) / CYCLE_TABLE as f32).sin()
        });
        let c = spline(&table);
        for (k, &want) in table.iter().enumerate() {
            let got = read_spline(&c, (k as f32 + 0.5) / CYCLE_TABLE as f32);
            assert!((got - want).abs() < 1e-5, "{k}: {got} against {want}");
        }
        // Between the points it keeps to the sine a table this coarse means.
        for i in 0..1_000 {
            let phase = i as f32 / 1_000.0;
            let want = (TAU as f32 * 8.0 * phase).sin();
            assert!((read_spline(&c, phase) - want).abs() < 2e-4);
        }
    }

    #[test]
    fn the_curve_is_read_in_db_over_log_frequency() {
        for (hz, db) in ATTENUATION {
            assert!((attenuation_db(hz) - db).abs() < 1e-9, "{hz}");
        }
        let middle = attenuation_db((100.0f64 * 125.0).sqrt());
        assert!((middle + 139.8).abs() < 1e-9, "{middle}");
        // The end slopes go on.
        assert!((attenuation_db(80.0) + 145.8).abs() < 1e-9);
        assert!((attenuation_db(12_500.0) - (-132.9 - 13.7)).abs() < 0.1);
        // Four cylinders of equal share add up to the engine.
        let whole = 10.0 * (4.0 * cylinder_share(1_000.0)).log10();
        assert!((whole + 96.4).abs() < 1e-9, "{whole}");
    }

    #[test]
    fn the_low_band_follows_the_curve_up_to_the_crossover() {
        // Its shape alone, since the crossover is made up by the casting.
        for fs in [44_100.0f32, FS, 96_000.0] {
            for i in 0..=20 {
                let hz = 100.0 * (CROSSOVER_HZ / 100.0).powf(f64::from(i) / 20.0);
                let mut band = LowBand::new(fs);
                let (mut re, mut im) = (0.0, 0.0);
                for n in 0..fs as usize {
                    let impulse = if n == 0 { 1.0 } else { 0.0 };
                    let y = f64::from(band.shape.process(impulse) * band.gain);
                    let (s, c) = (TAU * hz * n as f64 / f64::from(fs)).sin_cos();
                    re += y * c;
                    im += y * s;
                }
                let got = 10.0 * (re * re + im * im).log10();
                let want = 10.0 * cylinder_share(hz).log10();
                assert!((got - want).abs() < 2.0, "{fs} {hz}: {got} against {want}");
            }
        }
    }

    fn s65() -> Casting {
        Casting::of(
            &StructuralSpec::new(202.0, 0.092, 4).with_bore_spacing(0.098),
            2,
        )
    }

    /// Power in each bin of `x` up to half the sample rate, the two sides
    /// together.
    fn spectrum(mut re: Vec<f64>) -> Vec<f64> {
        let size = re.len();
        let mut im = vec![0.0; size];
        let twiddle: Vec<(f64, f64)> = (0..size / 2)
            .map(|k| {
                let (s, c) = (-TAU * k as f64 / size as f64).sin_cos();
                (c, s)
            })
            .collect();
        fft(&mut re, &mut im, &twiddle);
        (0..size / 2)
            .map(|k| 2.0 * (re[k] * re[k] + im[k] * im[k]) / (size * size) as f64)
            .collect()
    }

    #[test]
    fn cylinders_at_different_places_sound_different() {
        const SIZE: usize = 1 << 16;
        let points = drive_points(&[0, 0, 0, 0, 1, 1, 1, 1]);
        let third_octaves = |cylinder: usize| {
            let mut radiator = CastingRadiator::new(FS, &s65(), &points);
            let forces = vec![0.0f32; points.len()];
            let mut row = vec![0.0f32; points.len()];
            let got = spectrum(
                (0..SIZE)
                    .map(|n| {
                        row[cylinder * 3 + BORE_CENTRE] = if n == 0 { 1.0e5 } else { 0.0 };
                        f64::from(radiator.process(&forces, &row))
                    })
                    .collect(),
            );
            let bin = f64::from(FS) / SIZE as f64;
            (0..12)
                .map(|band| {
                    let low = 400.0 * 2f64.powf(f64::from(band) / 3.0);
                    let first = (low / bin) as usize;
                    let last = (low * 2f64.cbrt() / bin) as usize;
                    10.0 * got[first..last].iter().sum::<f64>().log10()
                })
                .collect::<Vec<f64>>()
        };
        // Neighbours on one head.
        let apart = third_octaves(0)
            .iter()
            .zip(third_octaves(1))
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        println!("apart {apart:.1}");
        assert!(apart > 3.0, "{apart}");
    }
}
