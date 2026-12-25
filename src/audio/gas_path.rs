//! The gas solver's exhaust as a source in the mix.
//!
//! [`GasExhaust`] gives the volume flow through each mouth. Outside, a mouth small
//! against the wavelength is a monopole of it, and it stops gaining 6 dB an
//! octave where `ka` passes one, which is what [`Mouth`] makes of the flow. The
//! sound carries the power the solver's load took from the pipe, so in cold gas
//! it is `p = rho_0 Q' / (4 pi r)`, `rho_0` the outside air's density, and hot
//! gas changes it as [`incident`] and [`Mouth::heat`] say. What comes out here
//! is that pressure at one metre [Pa], divided by [`PASCALS_PER_UNIT`] for the
//! mix.
//!
//! What a 1D model cannot make is turbulence. The valves' jets, and the flow
//! separating where it enters a muffler's tubes or a mouth, are injected
//! inside the network; the jet leaving each mouth radiates straight into the
//! open and is added here. See [`jet`](crate::physics::gas_exhaust::jet) and
//! [`separation`](crate::physics::gas_elements::separation).
//!
//! Not in the solver: backfire and anti-lag pops, which live play radiates from
//! the mouth ([`gas_live`](crate::audio::gas_live)) and offline renders leave
//! out, and noise from collectors and area steps.

use std::f32::consts::TAU;

use crate::audio::radiation::{
    reference_transmission, Mouth, REFERENCE_DISTANCE, REFERENCE_MOUTH_RADIUS,
};
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_duct::DuctError;
use crate::physics::gas_exhaust::build::Grid;
use crate::physics::gas_exhaust::frame::ExhaustFrame;
use crate::physics::gas_exhaust::jet::{free_jet, JetNoise};
use crate::physics::gas_exhaust::{GasExhaust, MouthGas};
use crate::physics::gas_intake::GasIntake;

/// Sound pressure that one unit of the mix stands for [Pa].
///
/// With the default master gain of 0.2, full scale is then 100 Pa. The block
/// and the intake are put in pascals beside the gas exhaust; the other layers
/// of the mix are not, so this also fixes their balance against it, and
/// nothing has measured that balance.
pub const PASCALS_PER_UNIT: f32 = 20.0;

/// Pascals at one metre per unit of the block's structural path, which carries
/// the shaking force, the mechanical rig and the starter.
///
/// Set by one published level. Anderton, "I.C. engine combustion noise and
/// methods for its reduction" (Proceedings of the Institute of Acoustics), has
/// direct injection diesels averaging 100 dBA at 1 m at 2000 rev/min and full
/// load, and petrol engines about 15 dBA below them, with 75 dBA the quietest
/// measured. The catalogue's Inline-4 there gave 71.3 dBA at 1 Pa a unit, so
/// this brings it to 85. Combustion has since left this path for pressures in
/// pascals (see [`crate::audio::gas_force`]), so what is left on it is no
/// longer what was anchored.
pub const BLOCK_PASCALS: f32 = 4.84;

/// Pascals at [`REFERENCE_DISTANCE`] per unit of what a [`Mouth`] with its
/// corner at `corner_hz` radiates, given an incident wave in pascals.
pub(crate) fn mouth_pascals(corner_hz: f32, sample_rate: f32) -> f32 {
    // [`Mouth`] is levelled to a reference mouth; this takes that back off.
    let to_pascals = REFERENCE_MOUTH_RADIUS * reference_transmission() / (2.0 * REFERENCE_DISTANCE);
    // Its transmission is one less a one-pole lowpass, which below the corner
    // differentiates over `(1 - a) / a` samples where the mouth wants
    // `1 / (omega_c T)`: 2 dB short for a 60 mm pipe at 48 kHz. Putting that
    // back also brings the top of the band to unity.
    let step = TAU * corner_hz / sample_rate;
    let a = 1.0 - (-step).exp();
    let discrete = a / ((1.0 - a) * step);
    to_pascals * discrete
}

/// The pressure at [`REFERENCE_DISTANCE`] of the wave `incident` on a mouth
/// built for that distance and sample rate [Pa], with the load the solver puts
/// on a pipe's end. A flow that the solver has already loaded goes through
/// [`Mouth::radiate_flow`] instead.
pub(crate) fn radiate(mouth: &mut Mouth, _sample_rate: f32, incident: f32) -> f32 {
    mouth.radiate_incident(incident)
}

/// What drives a solved mouth that passes `volume` [m^3/s] of the gas `lip`
/// into air of `rho c` `outside`, for [`Mouth::radiate_flow`] [Pa].
///
/// The sound carries away what the load takes from the pipe, `rho c` of the
/// lip's gas times the load's resistance on the flow, and spreads in the air
/// outside, hence the two impedances' geometric mean. In cold gas that is the
/// monopole of the volume passed, `p = rho_0 (dQ/dt) / (4 pi r)`. It is volume
/// that matters, not mass: where hot gas follows cold out of the pipe the mass
/// flow steps while the volume flow runs on unbroken, so radiating the mass
/// would put a click at every such boundary.
pub(crate) fn incident(volume: f32, outside: f32, lip: &MouthGas, area: f32) -> f32 {
    let inside = (lip.density * lip.sound_speed) as f32;
    (outside * inside).sqrt() * volume / (2.0 * area)
}

/// The tailpipes outside: each a radiator of the volume it passes and the jet
/// leaving it.
#[derive(Debug, Clone)]
struct Tailpipes {
    mouths: Vec<Mouth>,
    jets: Vec<JetNoise>,
    /// The ambient gas's speed of sound and characteristic impedance.
    ambient: (f64, f64),
    /// [kg/m^3].
    ambient_density: f32,
}

impl Tailpipes {
    /// The tailpipes of `block`, each given by its area [m^2] and the gas at
    /// its lip.
    fn new(
        block: &EngineBlock,
        sample_rate: f32,
        lips: impl Iterator<Item = (f64, MouthGas)>,
    ) -> Self {
        let mouths: Vec<Mouth> = lips
            .map(|(area, gas)| {
                let radius = (area / std::f64::consts::PI).sqrt();
                Mouth::new(
                    sample_rate,
                    radius as f32,
                    block.exhaust.tailpipe_flanged,
                    gas.sound_speed as f32,
                )
            })
            .collect();
        Self {
            jets: (0..mouths.len())
                .map(|bank| JetNoise::new(f64::from(sample_rate), 0xBB67_AE85 + bank as u32))
                .collect(),
            mouths,
            ambient: {
                let t = block.environment.temperature;
                let c = (1.4 * 287.05 * t).sqrt();
                (c, block.environment.pressure / (287.05 * t) * c)
            },
            ambient_density: block.environment.air_density() as f32,
        }
    }

    /// Pressure at one metre of mouth `bank` passing `volume` [m^3/s] and
    /// `mass_flow` [kg/s] through `area` [m^2], with `gas` at its lip [Pa].
    fn radiate(
        &mut self,
        bank: usize,
        area: f64,
        gas: &MouthGas,
        volume: f64,
        mass_flow: f64,
    ) -> f32 {
        let area = area as f32;
        let c = gas.sound_speed as f32;
        let flow = mass_flow as f32;
        let volume = volume as f32;
        let outside = self.ambient_density * self.ambient.0 as f32;
        let incident = incident(volume, outside, gas, area);
        let pulse = self.mouths[bank].radiate_flow(incident);
        let jet = free_jet(
            f64::from(flow),
            f64::from((volume.abs() / area).min(c)),
            2.0 * f64::from(area / std::f32::consts::PI).sqrt(),
            self.ambient.0,
        );
        // Spread over a sphere of the reference radius.
        let sphere = 4.0 * std::f64::consts::PI * f64::from(REFERENCE_DISTANCE).powi(2);
        let mean_square = jet.power * self.ambient.1 / sphere;
        let noise = self.jets[bank].next(mean_square, jet.peak_hz) as f32;
        pulse + noise
    }

    fn tune(&mut self, bank: usize, gas: &MouthGas) {
        self.mouths[bank].tune(gas.sound_speed as f32);
        self.mouths[bank].heat(gas.excess);
    }
}

/// The intake's mouths outside. No jet noise: a mouth mostly draws in.
#[derive(Debug, Clone)]
struct Trumpets {
    mouths: Vec<Mouth>,
    /// `rho c` of the air outside [Pa s/m].
    outside: f32,
}

impl Trumpets {
    fn new(
        block: &EngineBlock,
        sample_rate: f32,
        lips: impl Iterator<Item = (f64, MouthGas)>,
    ) -> Self {
        Self {
            mouths: lips
                .map(|(area, gas)| {
                    let radius = (area / std::f64::consts::PI).sqrt();
                    Mouth::new(
                        sample_rate,
                        radius as f32,
                        block.intake_system.trumpet_flanged,
                        gas.sound_speed as f32,
                    )
                })
                .collect(),
            outside: (block.environment.air_density()
                * (1.4 * 287.05 * block.environment.temperature).sqrt())
                as f32,
        }
    }

    /// Pressure at one metre of mouth `i` passing `volume` [m^3/s] through
    /// `area` [m^2], with `gas` at its lip [Pa].
    fn radiate(&mut self, i: usize, area: f64, gas: &MouthGas, volume: f64) -> f32 {
        let incident = incident(volume as f32, self.outside, gas, area as f32);
        self.mouths[i].radiate_flow(incident)
    }

    fn tune(&mut self, i: usize, gas: &MouthGas) {
        self.mouths[i].tune(gas.sound_speed as f32);
        self.mouths[i].heat(gas.excess);
    }
}

/// The gas exhaust and its mouths.
#[derive(Debug, Clone)]
pub struct GasPath {
    exhaust: GasExhaust,
    tailpipes: Tailpipes,
    flow: Vec<f64>,
    failure: Option<DuctError>,
}

impl GasPath {
    /// The exhaust of `block` on a grid of `grid`, heard at `sample_rate`.
    pub fn new(block: &EngineBlock, sample_rate: f32, grid: Grid) -> Self {
        Self::with_cutout(block, sample_rate, grid, false)
    }

    /// The same with the cutout flap open or shut.
    pub fn with_cutout(
        block: &EngineBlock,
        sample_rate: f32,
        grid: Grid,
        open_cutout: bool,
    ) -> Self {
        let exhaust = GasExhaust::new(block, f64::from(sample_rate), grid, open_cutout);
        let banks = exhaust.mouths();
        let tailpipes = Tailpipes::new(
            block,
            sample_rate,
            (0..banks).map(|bank| (exhaust.mouth_area(bank), exhaust.mouth_gas(bank))),
        );
        Self {
            exhaust,
            tailpipes,
            flow: vec![0.0; banks],
            failure: None,
        }
    }

    /// Takes the block's state as it now stands.
    pub fn update(&mut self, block: &EngineBlock) {
        self.exhaust.update(block);
    }

    /// Takes a frame made elsewhere.
    pub fn set_frame(&mut self, frame: &ExhaustFrame) {
        self.exhaust.set_frame(frame);
    }

    /// Where the gas's master crank is in its cycle, `0..1`.
    pub fn crank_phase(&self) -> f32 {
        self.exhaust.crank_phase() as f32
    }

    /// Number of tailpipes.
    pub fn mouths(&self) -> usize {
        self.tailpipes.mouths.len()
    }

    /// A copy of each mouth's radiator as it now stands, for something else
    /// that radiates from the same pipes.
    pub fn mouth_radiators(&self) -> Vec<Mouth> {
        self.tailpipes.mouths.clone()
    }

    /// Solves on `threads` threads; see [`GasExhaust::set_threads`].
    pub fn set_threads(&mut self, threads: usize) {
        self.exhaust.set_threads(threads);
    }

    /// Retunes each mouth to the gas now in it.
    pub fn tune(&mut self) {
        for bank in 0..self.mouths() {
            self.tailpipes.tune(bank, &self.exhaust.mouth_gas(bank));
        }
    }

    /// Why the gas solver stopped, if it did. The path is silent from then on.
    pub fn failure(&self) -> Option<DuctError> {
        self.failure
    }

    /// One sample: the mouths' pressures at one metre, in mix units. Where a
    /// shared muffler has more mouths than `out` has places, neighbours are
    /// summed: the first of the mouths into the first place.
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
        let (mouths, places) = (self.mouths(), out.len());
        for bank in 0..mouths {
            let pressure = self.tailpipes.radiate(
                bank,
                self.exhaust.mouth_area(bank),
                &self.exhaust.mouth_gas(bank),
                self.exhaust.volume_flow(bank),
                self.flow[bank],
            );
            out[bank * places / mouths] += pressure / PASCALS_PER_UNIT;
        }
    }
}

/// The solved intake and its mouths: each mouth's volume flow radiated as an
/// exhaust mouth's is, to be heard from where that mouth is.
///
/// Offline renders with the gas exhaust use it in place of the linear intake of
/// [`intake_voice`](crate::audio::intake_voice); live play still uses the
/// linear one.
#[derive(Debug, Clone)]
pub struct IntakePath {
    intake: GasIntake,
    trumpets: Trumpets,
    flow: Vec<f64>,
    failure: Option<DuctError>,
}

impl IntakePath {
    /// The intake of `block` on a grid of `grid`, heard at `sample_rate`.
    ///
    /// `None` for a boosted engine: the solved intake ends at the compressor,
    /// so it has no mouth to hear and the linear one has to stand in.
    pub fn new(block: &EngineBlock, sample_rate: f32, grid: Grid) -> Option<Self> {
        let intake = GasIntake::new(block, f64::from(sample_rate), grid);
        let trumpets = Trumpets::new(
            block,
            sample_rate,
            (0..intake.mouths()).map(|i| (intake.mouth_area(i), intake.mouth_gas(i))),
        );
        let mouths = trumpets.mouths.len();
        (mouths > 0).then(|| Self {
            flow: vec![0.0; mouths],
            intake,
            trumpets,
            failure: None,
        })
    }

    /// Takes the block's state as it now stands.
    pub fn update(&mut self, block: &EngineBlock) {
        self.intake.update(block);
    }

    /// Number of mouths: one a cylinder for open trumpets, else one.
    pub fn mouths(&self) -> usize {
        self.trumpets.mouths.len()
    }

    /// Solves on `threads` threads; see [`GasIntake::set_threads`].
    pub fn set_threads(&mut self, threads: usize) {
        self.intake.set_threads(threads);
    }

    /// Retunes each mouth to the gas now in it.
    pub fn tune(&mut self) {
        for i in 0..self.mouths() {
            self.trumpets.tune(i, &self.intake.mouth_gas(i));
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
        self.intake.set_cycle_hz(f64::from(cycle_hz));
        if let Err(error) = self.intake.next_sample(&mut self.flow) {
            self.failure = Some(error);
            return;
        }
        for (i, out) in out.iter_mut().enumerate().take(self.mouths()) {
            let pressure = self.trumpets.radiate(
                i,
                self.intake.mouth_area(i),
                &self.intake.mouth_gas(i),
                self.intake.volume_flow(i),
            );
            *out = pressure / PASCALS_PER_UNIT;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::intake_voice::IntakeNetwork;
    use crate::bench::EnginePreset;
    use crate::environment::Environment;
    use std::f32::consts::PI;

    /// The solved intake stands in the linear one's place in the mix, so it
    /// has to have the same mouths: the synth has placed them already.
    #[test]
    fn the_solved_intake_has_the_linear_ones_mouths() {
        for preset in EnginePreset::catalogue()
            .into_iter()
            .chain(EnginePreset::gt3_cup_collection())
        {
            let block = preset.block(Environment::default());
            let solved = IntakePath::new(&block, 48_000.0, Grid::default());
            if block.forced_induction.is_empty() {
                let linear = IntakeNetwork::new(&preset.intake, block.firing.len(), 48_000.0);
                assert_eq!(
                    solved.expect("a mouth").mouths(),
                    linear.mouths().len(),
                    "{}",
                    preset.name
                );
            } else {
                assert!(solved.is_none(), "{}", preset.name);
            }
        }
    }

    /// Far below `ka = 1` a cold mouth is a monopole of the volume it passes,
    /// `p = rho_0 (dQ/dt) / (4 pi r)`. A hot one keeps the power its load
    /// takes, which is that times `sqrt(rho c_0 / (rho_0 c) m)`.
    #[test]
    fn a_slow_flow_radiates_as_a_monopole() {
        let (rate, radius) = (48_000.0f32, 0.03f32);
        let (ambient, c0) = (1.2f32, 340.0f32);
        let area = PI * radius * radius;
        let (hz, amplitude) = (100.0f32, 0.05f32);
        // Cold air, and gas of 900 K into 300 K at the same pressure.
        for (ratio, excess) in [(1.0f32, 0.0), (3.0, 600.0)] {
            let c = c0 * ratio.sqrt();
            let lip = MouthGas {
                density: f64::from(ambient / ratio),
                sound_speed: f64::from(c),
                excess,
            };
            let mut mouth = Mouth::new(rate, radius, false, c);
            mouth.heat(excess);
            let mut peak = 0.0f32;
            for i in 0..48_000 {
                let volume = amplitude * (TAU * hz * i as f32 / rate).sin();
                let p = mouth.radiate_flow(incident(volume, ambient * c0, &lip, area));
                if i > 4_800 {
                    peak = peak.max(p.abs());
                }
            }
            let rise = 10f32.powf(0.0008 * excess as f32);
            let monopole = ambient * TAU * hz * amplitude / (4.0 * PI);
            let expected = monopole * ratio.powf(-0.75) * rise.sqrt();
            assert!(
                (peak / expected - 1.0).abs() < 0.02,
                "{excess} K: {peak} against {expected}"
            );
        }
    }
}
