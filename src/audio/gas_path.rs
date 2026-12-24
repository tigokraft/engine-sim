//! The gas solver's exhaust as a source in the mix.
//!
//! [`GasExhaust`] gives the mass flow through each mouth. Outside, a mouth small
//! against the wavelength is a monopole, `p = mdot' / (4 pi r)`, and it stops
//! gaining 6 dB an octave where `ka` passes one: exactly what [`Mouth`] makes
//! of the wave a linear open end would have had arriving at it,
//! `p+ = c mdot / (2 A)`. What comes out here is that pressure at one metre
//! [Pa], divided by [`PASCALS_PER_UNIT`] for the mix.
//!
//! The one sound added is what a 1D model cannot make, the turbulence of the
//! jet leaving the mouth, by the same law as the port's jet on the waveguide
//! path.
//!
//! Not on this path: backfire and anti-lag pops, the port jets and a cutout
//! opening while the engine runs.

use std::f32::consts::TAU;

use crate::audio::filters::{Noise, OnePole};
use crate::audio::radiation::{
    reference_transmission, Mouth, REFERENCE_DISTANCE, REFERENCE_MOUTH_RADIUS,
};
use crate::audio::waveguide::{jet_peak_hz, jet_pressure_fluctuation_pa};
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_duct::DuctError;
use crate::physics::gas_exhaust::build::Grid;
use crate::physics::gas_exhaust::GasExhaust;

/// Sound pressure that one unit of the mix stands for [Pa].
///
/// With the default master gain of 0.2, full scale is then 100 Pa. The other
/// layers of the mix are not calibrated in pascals, so this also fixes their
/// balance against the exhaust, and nothing has measured that balance.
pub const PASCALS_PER_UNIT: f32 = 20.0;

/// The pressure at [`REFERENCE_DISTANCE`] of the wave `incident` on a mouth
/// built for that distance and `sample_rate` [Pa].
fn radiate(mouth: &mut Mouth, sample_rate: f32, incident: f32) -> f32 {
    // [`Mouth`] is levelled to a reference mouth; this takes that back off.
    let to_pascals = REFERENCE_MOUTH_RADIUS * reference_transmission() / (2.0 * REFERENCE_DISTANCE);
    // Its transmission is one less a one-pole lowpass, which below the corner
    // differentiates over `(1 - a) / a` samples where the mouth wants
    // `1 / (omega_c T)`: 2 dB short for a 60 mm pipe at 48 kHz. Putting that
    // back also brings the top of the band to unity.
    let step = TAU * mouth.corner_hz() / sample_rate;
    let a = 1.0 - (-step).exp();
    let discrete = a / ((1.0 - a) * step);
    mouth.step(incident).1 * to_pascals * discrete
}

/// The jet noise of one mouth.
#[derive(Debug, Clone)]
struct Jet {
    shaper: OnePole,
    previous: f32,
}

/// The gas exhaust and its mouths.
#[derive(Debug, Clone)]
pub struct GasPath {
    exhaust: GasExhaust,
    mouths: Vec<Mouth>,
    jets: Vec<Jet>,
    noise: Noise,
    flow: Vec<f64>,
    sample_rate: f32,
    failure: Option<DuctError>,
}

impl GasPath {
    /// The exhaust of `block` on a grid of `grid`, heard at `sample_rate`.
    pub fn new(block: &EngineBlock, sample_rate: f32, grid: Grid) -> Self {
        let exhaust = GasExhaust::new(block, f64::from(sample_rate), grid, false);
        let banks = exhaust.mouths();
        let mouths = (0..banks)
            .map(|bank| {
                let radius = (exhaust.mouth_area(bank) / std::f64::consts::PI).sqrt();
                Mouth::new(
                    sample_rate,
                    radius as f32,
                    block.exhaust.tailpipe_flanged,
                    exhaust.mouth_gas(bank).sound_speed as f32,
                )
            })
            .collect();
        Self {
            exhaust,
            mouths,
            jets: vec![
                Jet {
                    shaper: OnePole::new(sample_rate, 1_000.0),
                    previous: 0.0,
                };
                banks
            ],
            noise: Noise::new(0x9E37_79B9),
            flow: vec![0.0; banks],
            sample_rate,
            failure: None,
        }
    }

    /// Takes the block's state as it now stands.
    pub fn update(&mut self, block: &EngineBlock) {
        self.exhaust.update(block);
    }

    /// Standard deviation of the cycle-to-cycle scatter in blowdown pressure.
    pub fn set_variation(&mut self, sigma: f32) {
        self.exhaust.set_variation(f64::from(sigma));
    }

    /// Retunes each mouth to the gas now in it.
    pub fn tune(&mut self) {
        for (bank, mouth) in self.mouths.iter_mut().enumerate() {
            mouth.tune(self.exhaust.mouth_gas(bank).sound_speed as f32);
        }
    }

    /// Why the gas solver stopped, if it did. The path is silent from then on.
    pub fn failure(&self) -> Option<DuctError> {
        self.failure
    }

    /// One sample: each mouth's pressure at one metre, in mix units.
    pub fn step(&mut self, cycle_hz: f32, out: &mut [f32]) {
        out.fill(0.0);
        if self.failure.is_some() {
            return;
        }
        self.exhaust.set_cycle_hz(f64::from(cycle_hz));
        if let Err(error) = self.exhaust.next_sample(&mut self.flow) {
            self.failure = Some(error);
            return;
        }
        for (bank, out) in out.iter_mut().enumerate().take(self.mouths.len()) {
            let gas = self.exhaust.mouth_gas(bank);
            let area = self.exhaust.mouth_area(bank) as f32;
            let (density, c) = (gas.density as f32, gas.sound_speed as f32);
            let flow = self.flow[bank] as f32;
            let velocity = (flow.abs() / (density * area)).min(c);
            let jet = self.jet(bank, velocity, density, c, area);
            let incident = c * flow / (2.0 * area) + jet;
            *out = radiate(&mut self.mouths[bank], self.sample_rate, incident) / PASCALS_PER_UNIT;
        }
    }

    /// Noise of a jet at `velocity`, rising 6 dB an octave to its Strouhal
    /// peak and falling as fast beyond it.
    fn jet(&mut self, bank: usize, velocity: f32, density: f32, c: f32, area: f32) -> f32 {
        let amplitude = jet_pressure_fluctuation_pa(velocity, density, c, area, area);
        let white = self.noise.next_bipolar();
        let jet = &mut self.jets[bank];
        let step = white - jet.previous;
        jet.previous = white;
        jet.shaper
            .set_cutoff(self.sample_rate, jet_peak_hz(velocity, area).max(20.0));
        // The variance of the differenced noise through the pole, divided out.
        let a = jet.shaper.coefficient().max(1e-9);
        let unity = (0.5 * (2.0 - a)).sqrt() / a;
        amplitude * unity * jet.shaper.process(step)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::PI;

    /// Far below `ka = 1` the mouth is a monopole.
    #[test]
    fn a_slow_flow_radiates_as_a_monopole() {
        let (rate, c, radius) = (48_000.0f32, 600.0f32, 0.03f32);
        let area = PI * radius * radius;
        let mut mouth = Mouth::new(rate, radius, false, c);
        let (hz, amplitude) = (100.0f32, 0.05f32);
        let mut peak = 0.0f32;
        for i in 0..48_000 {
            let flow = amplitude * (TAU * hz * i as f32 / rate).sin();
            let p = radiate(&mut mouth, rate, c * flow / (2.0 * area));
            if i > 4_800 {
                peak = peak.max(p.abs());
            }
        }
        let monopole = TAU * hz * amplitude / (4.0 * PI);
        assert!(
            (peak / monopole - 1.0).abs() < 0.02,
            "{peak} against {monopole}"
        );
    }
}
