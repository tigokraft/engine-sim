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
//! # Where the pressure comes from
//!
//! An offline render with the coupled engine
//! ([`EnginePath`](crate::audio::gas_path::EnginePath)), boosted or not, gives
//! each cylinder's solved pressure sample by sample, so that no two pulses need
//! be alike. Live play and the rotary's one-way fallback read the physics
//! frame's cycle table through [`spline`] instead: one cycle of
//! [`CYCLE_TABLE`] points, played for every cylinder, which carries little
//! above `64 rpm / 120` Hz. Knock is added to either.
//!
//! The casting's modes go up to [`CASTING_BAND_HZ`]'s top, beyond the last
//! point of [`ATTENUATION`] on its end slope; above the last mode only the
//! modes' own skirts remain.
//!
//! # Two bands, one crossover
//!
//! The crossover is twice the mode spacing of one head, [`crossover_hz`]: below
//! it the head has too few modes to stand for a spectrum.
//!
//! Above it the pressure goes into the modes of the casting (see
//! [`crate::audio::impacts`]), each cylinder's where its bore is on the head.
//! The band about every mode carries the curve, by a gain of its own beside the
//! one a valve seating uses, through the same filter.
//!
//! Below it [`LowBand`] puts the curve on the block's first three bending
//! shapes, each cylinder driving them by where it stands along its bank.
//!
//! Both bands are cut by a fourth-order Linkwitz-Riley at the crossover, so
//! neither is counted twice.

use crate::audio::filters::{Biquad, BiquadCoeffs};
use crate::audio::impacts::{Casting, CASTING_BAND_HZ};
use crate::audio::structure::BEAM_EIGENVALUES;
use crate::physics::engine_block::CYCLE_TABLE;
use std::f64::consts::TAU;

/// Lowest and highest crossover [Hz]: no lower than where the casting's modes
/// are resolved from, and no higher than [`LowBand`] follows the curve.
pub const CROSSOVER_LIMITS_HZ: (f64, f64) = (CASTING_BAND_HZ.0, 2_000.0);

/// Frequency where the block's bending hands the gas over to the modes of
/// `casting` [Hz]: twice the mode spacing of one head, within
/// [`CROSSOVER_LIMITS_HZ`].
pub fn crossover_hz(casting: &Casting) -> f64 {
    // The casting's spacing is that of all its heads together.
    let one_head = casting.mode_spacing() * casting.banks.max(1) as f64;
    (2.0 * one_head).clamp(CROSSOVER_LIMITS_HZ.0, CROSSOVER_LIMITS_HZ.1)
}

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
    /// The half above a crossover at `hz`.
    pub fn above(sample_rate: f32, hz: f64) -> Self {
        let c = BiquadCoeffs::highpass(sample_rate, hz as f32, (0.5f32).sqrt());
        Self([Biquad::new(c); 2])
    }

    /// The half below it.
    pub fn below(sample_rate: f32, hz: f64) -> Self {
        let c = BiquadCoeffs::lowpass(sample_rate, hz as f32, (0.5f32).sqrt());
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

/// Shape of bending mode `n` of a free-free beam at `xi` of its length, its
/// mean square one.
pub fn beam_shape(n: usize, xi: f64) -> f64 {
    let beta = f64::from(BEAM_EIGENVALUES[n]);
    let sigma = (beta.cosh() - beta.cos()) / (beta.sinh() - beta.sin());
    let x = beta * xi;
    x.cosh() + x.cos() - sigma * (x.sinh() + x.sin())
}

/// Bending shapes of the block that carry the low band.
pub const BENDING_SHAPES: usize = 3;

/// Corner [Hz] and sharpness of the three second-order high passes that follow
/// [`cylinder_share`] below the crossover, and their passband level [dB]:
/// fitted to the curve from 100 Hz to 2 kHz, within 0.4 dB there.
const LOW_BAND_SECTIONS: [(f64, f64); 3] = [(779.5, 0.562), (288.4, 0.136), (88.5, 2.26)];
const LOW_BAND_GAIN_DB: f64 = -91.77;

/// The two chains of a Hilbert pair, as the pole radii of allpasses in
/// `z^-2`: with one sample more on the first, their outputs are a quarter cycle
/// apart to within a degree from a thousandth of the sample rate up. Olli
/// Niemitalo's published set.
const QUADRATURE: [[f64; 4]; 2] = [
    [
        0.692_387_8,
        0.936_065_432_295_9,
        0.988_229_522_686_0,
        0.998_748_845_273_7,
    ],
    [
        0.402_192_116_242_6,
        0.856_171_088_242_0,
        0.972_290_954_565_1,
        0.995_288_479_127_8,
    ],
];

/// A second-order high pass in `f64`. Its corner is a thousandth of the sample
/// rate, where rounding in `f32` puts noise over what it is to take away.
#[derive(Debug, Clone, Copy)]
struct HighPass {
    b0: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl HighPass {
    fn new(sample_rate: f32, hz: f64, q: f64) -> Self {
        let (sin, cos) = (TAU * hz / f64::from(sample_rate)).sin_cos();
        let alpha = sin / (2.0 * q);
        let a0 = 1.0 + alpha;
        Self {
            b0: (1.0 + cos) / 2.0 / a0,
            a1: -2.0 * cos / a0,
            a2: (1.0 - alpha) / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[inline]
    fn process(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = -2.0 * self.b0 * x - self.a1 * y + self.z2;
        self.z2 = self.b0 * x - self.a2 * y;
        y
    }

    fn reset(&mut self) {
        (self.z1, self.z2) = (0.0, 0.0);
    }
}

/// Two signals to a quarter cycle apart, neither changed in level.
#[derive(Debug, Clone, Copy)]
struct QuadraturePair {
    chains: [[Biquad; 4]; 2],
    /// The first chain's output of the sample before.
    held: f32,
}

impl QuadraturePair {
    fn new() -> Self {
        let chains = QUADRATURE.map(|radii| {
            radii.map(|a| {
                let squared = (a * a) as f32;
                Biquad::new(BiquadCoeffs {
                    b0: squared,
                    b1: 0.0,
                    b2: -1.0,
                    a1: 0.0,
                    a2: -squared,
                })
            })
        });
        Self { chains, held: 0.0 }
    }

    /// `first` through the one chain and `second` through the other, summed.
    #[inline]
    fn process(&mut self, first: f32, second: f32) -> f32 {
        let run = |chain: &mut [Biquad; 4], x| chain.iter_mut().fold(x, |x, s| s.process(x));
        let delayed = self.held;
        self.held = run(&mut self.chains[0], first);
        delayed + run(&mut self.chains[1], second)
    }

    fn reset(&mut self) {
        self.chains.iter_mut().flatten().for_each(Biquad::reset);
        self.held = 0.0;
    }
}

/// How strongly each cylinder drives each of the block's bending shapes, for
/// cylinders that sit on `banks` and follow one another along the crank.
///
/// A shape is read at the cylinder's place along its bank and scaled to a mean
/// square over the cylinders of one, then all of them by the root of their
/// number, so that the shapes together take one share of the curve. A shape
/// with a node at every cylinder is left out and the others share its power.
/// One cylinder alone has nothing to tell apart and drives one channel whole.
fn bending_weights(banks: &[usize]) -> Vec<[f32; BENDING_SHAPES]> {
    let count = banks.len();
    if count == 1 {
        return vec![[1.0, 0.0, 0.0]];
    }
    let places: Vec<f64> = (0..count)
        .map(|cylinder| {
            let same = |b: &&usize| **b == banks[cylinder];
            let along = banks[..cylinder].iter().filter(same).count();
            let of = banks.iter().filter(same).count();
            (along as f64 + 1.0) / (of as f64 + 1.0)
        })
        .collect();
    let shapes: [Vec<f64>; BENDING_SHAPES] =
        std::array::from_fn(|n| places.iter().map(|&xi| beam_shape(n, xi)).collect());
    let squares: [f64; BENDING_SHAPES] =
        std::array::from_fn(|n| shapes[n].iter().map(|y| y * y).sum::<f64>() / count as f64);
    let moving = |n: usize| squares[n] > 1e-6;
    let channels = (0..BENDING_SHAPES).filter(|&n| moving(n)).count().max(1);
    (0..count)
        .map(|i| {
            std::array::from_fn(|n| {
                if moving(n) {
                    (shapes[n][i] / (squares[n] * channels as f64).sqrt()) as f32
                } else {
                    0.0
                }
            })
        })
        .collect()
}

/// The block below the crossover: the pressure in each cylinder, in pascals,
/// to pascals at one metre out.
///
/// Each bending shape is a channel of its own, so that what one cylinder does
/// is not cancelled by another standing somewhere else: summed in phase, an
/// evenly firing engine would leave only its firing orders. The first and third
/// shapes move the cylinders alike enough that their channels are put a quarter
/// cycle apart, where their powers add; the second is odd about the middle of
/// the block, orthogonal to both, and goes as it is. None of this changes a
/// channel's level, so cylinders with nothing in common radiate, on average,
/// each its share of the curve.
#[derive(Debug, Clone)]
pub struct LowBand {
    /// Each cylinder's drive of each shape [-].
    weights: Vec<[f32; BENDING_SHAPES]>,
    phases: QuadraturePair,
    shape: [HighPass; 3],
    /// Passband pressure per pascal in a cylinder [-].
    gain: f64,
    crossover: Crossover,
}

impl LowBand {
    /// The low band at `sample_rate`, handing over at `crossover_hz`, under
    /// cylinders that sit on `banks`.
    pub fn new(sample_rate: f32, crossover_hz: f64, banks: &[usize]) -> Self {
        Self {
            weights: bending_weights(banks),
            phases: QuadraturePair::new(),
            shape: LOW_BAND_SECTIONS.map(|(hz, q)| HighPass::new(sample_rate, hz, q)),
            gain: 10f64.powf(LOW_BAND_GAIN_DB / 20.0),
            crossover: Crossover::below(sample_rate, crossover_hz),
        }
    }

    /// Pressure at one metre over this sample for the pressure in each
    /// cylinder, in the cylinders' order [Pa].
    #[inline]
    pub fn process(&mut self, pressures: impl IntoIterator<Item = f32>) -> f32 {
        let mut drive = [0.0; BENDING_SHAPES];
        for (weights, pressure) in self.weights.iter().zip(pressures) {
            for (sum, weight) in drive.iter_mut().zip(weights) {
                *sum += weight * pressure;
            }
        }
        let [first, second, third] = drive;
        let summed = self.phases.process(first, third) + second;
        let shaped = self
            .shape
            .iter_mut()
            .fold(f64::from(summed), |x, s| s.process(x));
        self.crossover.process((shaped * self.gain) as f32)
    }

    /// Stills it.
    pub fn reset(&mut self) {
        self.phases.reset();
        self.shape.iter_mut().for_each(HighPass::reset);
        self.crossover.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::orders::fft;
    use crate::audio::filters::Noise;
    use crate::audio::impacts::{
        contact_time, drive_points, CastingRadiator, DrivePoint, BORE_CENTRE,
    };
    use crate::audio::structure::StructuralSpec;
    use std::f64::consts::PI;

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
    fn the_low_band_follows_the_curve_up_to_the_highest_crossover() {
        // Its shape alone: the crossover is made up by the casting, and the
        // channels' phases do not change a level.
        for fs in [44_100.0f32, FS, 96_000.0] {
            for i in 0..=40 {
                let hz = 100.0 * (CROSSOVER_LIMITS_HZ.1 / 100.0).powf(f64::from(i) / 40.0);
                let mut band = LowBand::new(fs, CROSSOVER_LIMITS_HZ.1, &[0]);
                let (mut re, mut im) = (0.0, 0.0);
                for n in 0..fs as usize {
                    let impulse = if n == 0 { 1.0 } else { 0.0 };
                    let y = band.shape.iter_mut().fold(impulse, |x, s| s.process(x)) * band.gain;
                    let (s, c) = (TAU * hz * n as f64 / f64::from(fs)).sin_cos();
                    re += y * c;
                    im += y * s;
                }
                let got = 10.0 * (re * re + im * im).log10();
                let want = 10.0 * cylinder_share(hz).log10();
                assert!((got - want).abs() < 1.5, "{fs} {hz}: {got} against {want}");
            }
        }
    }

    #[test]
    fn the_quadrature_chains_are_a_quarter_cycle_apart_and_level() {
        for fs in [44_100.0f32, FS, 96_000.0] {
            for hz in [100.0, 300.0, 1_000.0, 2_000.0] {
                let response = |first: f32, second: f32| {
                    let mut pair = QuadraturePair::new();
                    let (mut re, mut im) = (0.0, 0.0);
                    for n in 0..fs as usize {
                        let impulse = if n == 0 { 1.0 } else { 0.0 };
                        let y = f64::from(pair.process(first * impulse, second * impulse));
                        let (s, c) = (TAU * hz * n as f64 / f64::from(fs)).sin_cos();
                        re += y * c;
                        im -= y * s;
                    }
                    (re, im)
                };
                let (a, b) = (response(1.0, 0.0), response(0.0, 1.0));
                for (re, im) in [a, b] {
                    assert!((re.hypot(im) - 1.0).abs() < 0.01, "{fs} {hz}");
                }
                let apart = (a.0 * b.1 - a.1 * b.0).atan2(a.0 * b.0 + a.1 * b.1);
                assert!(
                    (apart.abs().to_degrees() - 90.0).abs() < 2.0,
                    "{fs} {hz}: {}",
                    apart.to_degrees()
                );
            }
        }
    }

    #[test]
    fn the_beam_shapes_have_a_mean_square_of_one_and_no_net_force() {
        for n in 0..BENDING_SHAPES {
            let (mut mean, mut square) = (0.0, 0.0);
            for i in 0..10_000 {
                let y = beam_shape(n, (f64::from(i) + 0.5) / 10_000.0);
                mean += y / 10_000.0;
                square += y * y / 10_000.0;
            }
            assert!(mean.abs() < 1e-3, "{n}: {mean}");
            assert!((square - 1.0).abs() < 1e-2, "{n}: {square}");
        }
    }

    #[test]
    fn the_shapes_share_one_cylinders_power_among_the_cylinders() {
        for banks in [
            &[0][..],
            &[0, 0],
            &[0, 1],
            &[0, 0, 0],
            &[0, 0, 0, 0],
            &[0, 0, 0, 0, 1, 1, 1, 1],
            &[0, 0, 0, 0, 0, 0],
        ] {
            let weights = bending_weights(banks);
            let mean = weights
                .iter()
                .flatten()
                .map(|w| f64::from(w * w))
                .sum::<f64>()
                / banks.len() as f64;
            assert!((mean - 1.0).abs() < 1e-6, "{banks:?}: {mean}");
        }
    }

    /// Power of the low band at cycle harmonics one to seven, for a pulse in
    /// each cylinder that `firing` gives a slot, in an eight-slot cycle.
    fn low_orders(band: &mut LowBand, firing: &[Option<usize>]) -> f64 {
        // A cycle of 800 samples is 7200 rpm: order one half at 60 Hz.
        const CYCLE: usize = 800;
        const CYCLES: usize = 60;
        let mut out = Vec::with_capacity(CYCLE * CYCLES);
        for n in 0..CYCLE * 2 * CYCLES {
            let pressures = firing.iter().map(|slot| {
                let since = slot.map(|s| (n + CYCLE - s * CYCLE / 8) % CYCLE);
                match since {
                    Some(t) if t < 48 => 1.0e6 * (PI * t as f64 / 48.0).sin() as f32,
                    _ => 0.0,
                }
            });
            let y = f64::from(band.process(pressures));
            if n >= CYCLE * CYCLES {
                out.push(y);
            }
        }
        (1..8)
            .map(|m| {
                let (mut re, mut im) = (0.0, 0.0);
                for (n, y) in out.iter().enumerate() {
                    let (s, c) = (TAU * (m * n) as f64 / CYCLE as f64).sin_cos();
                    re += y * c;
                    im += y * s;
                }
                re * re + im * im
            })
            .sum()
    }

    #[test]
    fn an_evenly_firing_v8_keeps_the_orders_below_its_firing_order() {
        // The S65's firing order, 1-5-4-8-7-2-6-3, as each cylinder's slot.
        let slots = [0, 5, 7, 2, 1, 6, 4, 3];
        let banks = [0, 0, 0, 0, 1, 1, 1, 1];
        let band = || LowBand::new(FS, crossover_hz(&s65()), &banks);
        let firing: Vec<Option<usize>> = slots.iter().map(|&s| Some(s)).collect();
        let together = low_orders(&mut band(), &firing);
        let alone: f64 = (0..8)
            .map(|i| {
                let mut only = vec![None; 8];
                only[i] = firing[i];
                low_orders(&mut band(), &only)
            })
            .sum();
        // All of them in one place is a plain sum, which cancels.
        let mut plain = LowBand::new(FS, crossover_hz(&s65()), &[0]);
        let mut summed = plain.clone();
        summed.weights = vec![[1.0, 0.0, 0.0]; 8];
        let cancelled = low_orders(&mut summed, &firing);
        let one = low_orders(&mut plain, &[Some(0)]);
        let kept = 10.0 * (together / alone).log10();
        println!("orders 0.5-3.5: {kept:.1} dB of the cylinders alone");
        assert!(10.0 * (cancelled / (8.0 * one)).log10() < -60.0);
        assert!(kept > -20.0, "{kept}");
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

    /// Octave levels of both bands under a random train of equal pressure
    /// impulses, each in a chamber of its own at one of `points`, against the
    /// cylinders' shares of the curve summed [dB]. A point is a cylinder to the
    /// low band.
    fn octave_errors(points: &[DrivePoint]) -> Vec<f64> {
        const SIZE: usize = 1 << 19;
        // Area under one impulse [Pa s], and how many a second.
        let (area, rate) = (100.0, 500.0);
        let tau = contact_time(0.075);
        let length = tau * f64::from(FS);
        let mut noise = Noise::new(5);
        // One pressure a sample and where it is; two that overlap share a
        // place.
        let mut pressure = vec![0.0f32; SIZE];
        let mut place = vec![0usize; SIZE];
        for _ in 0..(rate * SIZE as f64 / f64::from(FS)) as usize {
            let start = f64::from(noise.next_unit()) * SIZE as f64;
            let at = noise.next_u32() as usize % points.len();
            let mut n = start.ceil();
            while n - start < length {
                let shape = (PI * (n - start) / length).sin();
                pressure[n as usize % SIZE] += (area * PI / (2.0 * tau) * shape) as f32;
                place[n as usize % SIZE] = at;
                n += 1.0;
            }
        }
        let mut radiator = CastingRadiator::new(FS, &s65(), points);
        let crossover = crossover_hz(&s65());
        let banks: Vec<usize> = points.iter().map(|p| p.bank).collect();
        let mut passes = vec![Crossover::above(FS, crossover); points.len()];
        let mut low = LowBand::new(FS, crossover, &banks);
        let forces = vec![0.0f32; points.len()];
        let mut row = vec![0.0f32; points.len()];
        let mut play = |x: f32, at: usize| {
            for (i, (value, pass)) in row.iter_mut().zip(&mut passes).enumerate() {
                *value = pass.process(if i == at { x } else { 0.0 });
            }
            let alone = (0..points.len()).map(|i| if i == at { x } else { 0.0 });
            f64::from(radiator.process(&forces, &row) + low.process(alone))
        };
        // Once round to fill the casting, once to measure.
        for (&x, &at) in pressure.iter().zip(&place) {
            play(x, at);
        }
        let got = spectrum(
            pressure
                .iter()
                .zip(&place)
                .map(|(&x, &at)| play(x, at))
                .collect(),
        );
        let bin = f64::from(FS) / SIZE as f64;
        [125.0, 250.0, 500.0, 1_000.0, 2_000.0, 4_000.0, 8_000.0]
            .iter()
            .map(|centre| {
                let first = (centre / 2f64.sqrt() / bin).ceil() as usize;
                let last = (centre * 2f64.sqrt() / bin) as usize;
                let (mut have, mut want) = (0.0, 0.0);
                for (k, &power) in got.iter().enumerate().take(last + 1).skip(first) {
                    let f = k as f64 * bin;
                    let x = 2.0 * f * tau;
                    let shape = if (1.0 - x * x).abs() < 1e-3 {
                        PI / 4.0
                    } else {
                        (PI * f * tau).cos() / (1.0 - x * x)
                    };
                    have += power;
                    want += 2.0 * rate * (area * shape).powi(2) * cylinder_share(f) * bin;
                }
                10.0 * (have / want).log10()
            })
            .collect()
    }

    #[test]
    fn a_pressure_train_radiates_the_curve_in_every_octave() {
        // Places spread evenly over both heads, over which the mode shapes are
        // orthogonal up to eight half waves.
        let points: Vec<DrivePoint> = (0..128)
            .map(|i| DrivePoint {
                bank: i / 64,
                u: ((i % 64 / 8) as f64 + 0.5) / 8.0,
                v: ((i % 8) as f64 + 0.5) / 8.0,
            })
            .collect();
        let errors = octave_errors(&points);
        let bores: Vec<DrivePoint> = drive_points(&[0, 0, 0, 0, 1, 1, 1, 1])
            .into_iter()
            .skip(BORE_CENTRE)
            .step_by(3)
            .collect();
        println!("spread {errors:.2?}");
        println!("bores {:.2?}", octave_errors(&bores));
        assert!(errors.iter().all(|e| e.abs() < 2.0), "{errors:?}");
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

        // Below the crossover they differ by how hard they drive each shape,
        // which shows in phase and level.
        let low = |cylinder: usize| {
            let banks = [0, 0, 0, 0, 1, 1, 1, 1];
            let mut band = LowBand::new(FS, crossover_hz(&s65()), &banks);
            (0..SIZE)
                .map(|n| {
                    let x = if n == 0 { 1.0e5 } else { 0.0 };
                    let alone = (0..8).map(|i| if i == cylinder { x } else { 0.0 });
                    f64::from(band.process(alone))
                })
                .collect::<Vec<f64>>()
        };
        let (a, b) = (low(0), low(1));
        let difference: f64 = a.iter().zip(&b).map(|(a, b)| (a - b).powi(2)).sum();
        let power: f64 = a.iter().map(|a| a * a).sum();
        assert!(difference > 0.25 * power, "{difference} of {power}");
    }
}
