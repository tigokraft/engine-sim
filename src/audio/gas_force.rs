//! The gas force of each cylinder, and what it does to the block.
//!
//! Gas at pressure `p` pushes on the head face with `F = p A` and, through the
//! piston, rod and crank, on the main bearings with the same force the other
//! way. Nothing here is a level: a pressure, a bore, a mass and a geometry.
//!
//! # Two bands, one crossover
//!
//! Above [`CROSSOVER_HZ`] the head is what answers: the force on it goes into
//! the modes of the casting by the energy balance, as a valve seating does (see
//! [`crate::audio::impacts`]). Only the head's force is used there; the
//! bearings' goes into the crankcase, which has no modes here.
//!
//! Below it the casting has no modes, and the block answers as one body in its
//! three bending modes. There both forces are kept, because they cancel but
//! for the bending between them: with `phi` the shape of a free-free beam,
//! `xi` the cylinder's place along the deck and `h` half a bore spacing over
//! the deck's length, a cylinder drives mode `n` with
//!
//! ```text
//! F_n = F [phi_n(xi) - (phi_n(xi - h) + phi_n(xi + h)) / 2]
//! v_n / F_n = j w / (M (w_n^2 - w^2 + j eta w_n^2))
//! ```
//!
//! which is stiffness controlled below `w_n` and mass controlled above. A
//! compact body shaking radiates as a dipole, `W = rho c sigma S v^2` with
//! `sigma = (ka)^4 / (4 + (ka)^4)` and `a` the radius of the sphere of the
//! same surface, and `p^2 = rho c W / (2 pi R^2)`. The root of that `sigma` is
//! a second-order Butterworth high pass at `ka = sqrt(2)`.
//!
//! Both bands are cut by a fourth-order Linkwitz-Riley at the crossover, so
//! neither is counted twice. The rigid body is not driven: the two forces are
//! equal and opposite.

use crate::audio::filters::{Biquad, BiquadCoeffs};
use crate::audio::impacts::{AIR_IMPEDANCE, AIR_SOUND_SPEED};
use crate::audio::structure::{StructuralSpec, BEAM_EIGENVALUES, BLOCK_LOSS_FACTOR};
use crate::physics::engine_block::CYCLE_TABLE;
use std::f64::consts::{PI, SQRT_2, TAU};

/// Frequency where the block's bending hands over to the casting's modes [Hz].
pub const CROSSOVER_HZ: f64 = crate::audio::impacts::CASTING_BAND_HZ.0;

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

/// Shape of bending mode `n` of a free-free beam at `xi` of its length, its
/// mean square one.
pub fn beam_shape(n: usize, xi: f64) -> f64 {
    let beta = f64::from(BEAM_EIGENVALUES[n]);
    let sigma = (beta.cosh() - beta.cos()) / (beta.sinh() - beta.sin());
    let x = beta * xi;
    x.cosh() + x.cos() - sigma * (x.sinh() + x.sin())
}

/// The block's three bending modes under the cylinders' forces: newtons at
/// each cylinder, pascals at one metre out.
#[derive(Debug, Clone)]
pub struct BendingBlock {
    modes: [Biquad; 3],
    /// Velocity per modal force at resonance [m/(N s)].
    peak: [f32; 3],
    /// Each cylinder's share of its force that drives each mode [-].
    coupling: [Vec<f32>; 3],
    radiation: Biquad,
    /// Pascals per metre a second of surface velocity, where it radiates
    /// fully [Pa s/m].
    pascals: f32,
    crossover: Crossover,
}

impl BendingBlock {
    /// The block of `spec`, radiating from `surface` [m^2], with cylinders
    /// that sit on `banks` and follow one another along the crank.
    pub fn new(sample_rate: f32, spec: &StructuralSpec, surface: f64, banks: &[usize]) -> Self {
        let mass = spec.dressed_mass.max(1.0);
        let mut peak = [0.0; 3];
        let modes = std::array::from_fn(|n| {
            let hz = f64::from(spec.bending_hz(n));
            peak[n] = (1.0 / (f64::from(BLOCK_LOSS_FACTOR) * mass * TAU * hz)) as f32;
            Biquad::new(BiquadCoeffs::bandpass(
                sample_rate,
                hz as f32,
                1.0 / BLOCK_LOSS_FACTOR,
            ))
        });
        let coupling = std::array::from_fn(|n| {
            (0..banks.len())
                .map(|cylinder| {
                    let same = |b: &&usize| **b == banks[cylinder];
                    let along = banks[..cylinder].iter().filter(same).count();
                    let of = banks.iter().filter(same).count();
                    let xi = (along as f64 + 1.0) / (of as f64 + 1.0);
                    let h = 0.5 / (of as f64 + 1.0);
                    (beam_shape(n, xi) - 0.5 * (beam_shape(n, xi - h) + beam_shape(n, xi + h)))
                        as f32
                })
                .collect()
        });
        let radius = (surface / (4.0 * PI)).sqrt();
        let corner = SQRT_2 * AIR_SOUND_SPEED / (TAU * radius.max(1e-3));
        Self {
            modes,
            peak,
            coupling,
            radiation: Biquad::new(BiquadCoeffs::highpass(
                sample_rate,
                corner.min(0.45 * f64::from(sample_rate)) as f32,
                (0.5f32).sqrt(),
            )),
            pascals: (AIR_IMPEDANCE * (surface / TAU).sqrt()) as f32,
            crossover: Crossover::below(sample_rate),
        }
    }

    /// Pressure at one metre over this sample for a force at each cylinder
    /// [Pa].
    #[inline]
    pub fn process(&mut self, forces: &[f32]) -> f32 {
        let mut velocity = 0.0;
        for ((mode, coupling), peak) in self.modes.iter_mut().zip(&self.coupling).zip(self.peak) {
            let force: f32 = coupling.iter().zip(forces).map(|(c, f)| c * f).sum();
            velocity += mode.process(force) * peak;
        }
        let pressure = self.radiation.process(velocity) * self.pascals;
        self.crossover.process(pressure)
    }

    /// Stills the block.
    pub fn reset(&mut self) {
        self.modes.iter_mut().for_each(Biquad::reset);
        self.radiation.reset();
        self.crossover.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn the_beam_shapes_have_a_mean_square_of_one_and_no_net_force() {
        for n in 0..3 {
            let (mut square, mut mean) = (0.0, 0.0);
            for i in 0..10_000 {
                let y = beam_shape(n, (f64::from(i) + 0.5) / 10_000.0);
                square += y * y / 10_000.0;
                mean += y / 10_000.0;
            }
            assert!((square - 1.0).abs() < 1e-3, "mode {n}: {square}");
            assert!(mean.abs() < 1e-3, "mode {n}: {mean}");
        }
    }

    #[test]
    fn a_bending_mode_is_stiffness_controlled_below_its_frequency() {
        let spec = StructuralSpec::new(202.0, 0.092, 4).with_bore_spacing(0.098);
        let surface = 1.8;
        let mut block = BendingBlock::new(FS, &spec, surface, &[0; 4]);
        // A force at one cylinder, well below every mode and the radiation
        // corner: each octave down is the velocity halved and the dipole
        // another twelve decibels.
        let amplitude = |block: &mut BendingBlock, hz: f64| {
            block.reset();
            let mut peak = 0.0f32;
            for i in 0..FS as usize {
                let x = (TAU * hz * i as f64 / f64::from(FS)).sin() as f32;
                let y = block.process(&[1.0e4 * x, 0.0, 0.0, 0.0]);
                if i > FS as usize / 2 {
                    peak = peak.max(y.abs());
                }
            }
            f64::from(peak)
        };
        let ratio = amplitude(&mut block, 16.0) / amplitude(&mut block, 8.0);
        assert!((ratio / 8.0 - 1.0).abs() < 0.1, "{ratio}");

        // And at 8 Hz the level is that of a spring under a dipole.
        let radius = (surface / (4.0 * PI)).sqrt();
        let w = TAU * 8.0;
        let ka = w / AIR_SOUND_SPEED * radius;
        let velocity: f64 = (0..3)
            .map(|n| {
                let wn = TAU * f64::from(spec.bending_hz(n));
                let c = f64::from(block.coupling[n][0]);
                1.0e4 * c * w / (202.0 * (wn * wn - w * w))
            })
            .sum();
        let want = AIR_IMPEDANCE * (surface / TAU).sqrt() * ka * ka / 2.0 * velocity.abs();
        let got = amplitude(&mut block, 8.0);
        assert!((got / want - 1.0).abs() < 0.05, "{got} against {want}");
    }
}
