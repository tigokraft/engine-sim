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

use crate::audio::dsp::MAX_CYLINDERS;
use crate::audio::radiation::{
    reference_transmission, Mouth, REFERENCE_DISTANCE, REFERENCE_MOUTH_RADIUS,
};
use crate::audio::wall_noise::WallVoice;
use crate::physics::cylinder::CYCLE_ANGLE;
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_duct::DuctError;
use crate::physics::gas_engine::{GasEngine, GasEngineError, MouthState};
use crate::physics::gas_exhaust::frame::ExhaustFrame;
use crate::physics::gas_exhaust::jet::{free_jet, JetNoise};
use crate::physics::gas_exhaust::{GasExhaust, MouthGas};
use crate::physics::gas_intake::GasIntake;
use crate::physics::pipework::build::Grid;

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
    walls: WallVoice,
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
        let walls = WallVoice::new(
            exhaust.wall_groups(),
            f64::from(sample_rate),
            block.environment.pressure,
        );
        Self {
            walls,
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

    /// Lets the exhaust's walls be heard or not; they are from the start.
    pub fn set_walls(&mut self, on: bool) {
        self.walls.set_on(on);
    }

    /// The exhaust's walls, and their pressures at one metre at the last
    /// sample.
    pub fn walls(&self) -> &WallVoice {
        &self.walls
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
        let exhaust = &self.exhaust;
        self.walls
            .step(exhaust.wall_pressures(), |tap| exhaust.wall_gas(tap));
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

/// Engine cycles the coupled engine is run before it is heard. On the S65 the
/// mouth flows of one cycle are then within 1 % rms of the cycle before, at
/// 850 rpm and at 7000; at 7000 they are after 12.
const SETTLING_CYCLES: u64 = 20;

/// Samples over which the solved crank closes on the synth's.
const CRANK_SERVO: f64 = 32.0;

/// What a free crank did over one engine cycle [rev/min].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleSpeed {
    /// The angle turned over the time it took.
    pub mean_rpm: f64,
    /// Slowest and fastest of its samples.
    pub min_rpm: f64,
    pub max_rpm: f64,
}

/// The speeds of a free crank, cycle by cycle.
#[derive(Debug, Clone)]
struct Speeds {
    /// Cycles the engine had completed at the last sample.
    cycles: u64,
    /// Angle [rad] and time [s] the present cycle was first seen at; `None`
    /// until one has been seen to begin.
    begun: Option<(f64, f64)>,
    slowest: f64,
    fastest: f64,
    done: Vec<CycleSpeed>,
}

impl Speeds {
    fn new(cycles: u64) -> Self {
        Self {
            cycles,
            begun: None,
            slowest: f64::INFINITY,
            fastest: 0.0,
            done: Vec::new(),
        }
    }

    /// Takes the engine as it is after one more sample.
    fn push(&mut self, engine: &GasEngine) {
        if engine.cycles() != self.cycles {
            self.cycles = engine.cycles();
            if let Some((angle, time)) = self.begun {
                let omega = (engine.angle() - angle) / (engine.time() - time);
                self.done.push(CycleSpeed {
                    mean_rpm: omega * 30.0 / std::f64::consts::PI,
                    min_rpm: self.slowest,
                    max_rpm: self.fastest,
                });
            }
            self.begun = Some((engine.angle(), engine.time()));
            (self.slowest, self.fastest) = (f64::INFINITY, 0.0);
        }
        self.slowest = self.slowest.min(engine.rpm());
        self.fastest = self.fastest.max(engine.rpm());
    }
}

/// The coupled engine and all its mouths: both sets of signals from one solve,
/// every cylinder its own, and each cylinder's pressure for the block.
///
/// The synth's crank is the master: each sample it says how far it turned, and
/// the solved crank is held to it, so that the sample heard belongs to the same
/// crank angle as the block's sources of that sample. The solve itself runs
/// ahead by [`GasEngine::delay`]. On a free crank, see [`Self::set_free`], it
/// is the other way round: the synth takes its crank from
/// [`Self::next_phase`].
///
/// Offline renders only: it is far from real time.
#[derive(Debug, Clone)]
pub struct EnginePath {
    engine: GasEngine,
    tailpipes: Tailpipes,
    trumpets: Trumpets,
    walls: WallVoice,
    intake_flow: Vec<f64>,
    exhaust_flow: Vec<f64>,
    /// Seconds a sample.
    period: f64,
    /// Samples taken from the engine, and the crank angle of the last one as
    /// the synth has it [rad].
    taken: u64,
    target: f64,
    /// `None` while the synth's crank is the master.
    free: Option<Speeds>,
    failure: Option<DuctError>,
}

impl EnginePath {
    /// The engine of `block` on a grid of `grid`, heard at `sample_rate`, its
    /// noise on and its cycles scattering, and not yet turning: see
    /// [`Self::prime`].
    pub fn new(block: &EngineBlock, sample_rate: f32, grid: Grid) -> Result<Self, GasEngineError> {
        let mut engine = GasEngine::new(block, f64::from(sample_rate), grid)?;
        engine.set_noise(true);
        engine.set_scatter(true);
        let (intake, exhaust) = engine.mouths();
        let lip = |mouth: MouthState| (mouth.area, mouth.gas);
        Ok(Self {
            walls: WallVoice::new(
                engine.wall_groups(),
                f64::from(sample_rate),
                block.environment.pressure,
            ),
            tailpipes: Tailpipes::new(
                block,
                sample_rate,
                (0..exhaust).map(|i| lip(engine.exhaust_mouth(i))),
            ),
            trumpets: Trumpets::new(
                block,
                sample_rate,
                (0..intake).map(|i| lip(engine.intake_mouth(i))),
            ),
            engine,
            intake_flow: vec![0.0; intake],
            exhaust_flow: vec![0.0; exhaust],
            period: 1.0 / f64::from(sample_rate),
            taken: 0,
            target: 0.0,
            free: None,
            failure: None,
        })
    }

    /// Runs the engine at `rpm` until it has settled, ending just past the
    /// start of a cycle. Once, before the first [`Self::step`]; the synth takes
    /// its crank from [`Self::crank_phase`].
    pub fn prime(&mut self, rpm: f64) {
        self.engine.set_rpm(rpm);
        let end = SETTLING_CYCLES as f64 * CYCLE_ANGLE;
        let turning = self.engine.rpm() > 0.0;
        while turning && self.failure.is_none() && self.heard_angle() < end {
            // The mouths are run too, so that they start in step.
            self.sample();
            if self.taken.is_multiple_of(64) {
                self.tune();
            }
        }
        self.target = self.heard_angle();
    }

    /// Frees the solved crank, with a rotating inertia of `inertia`
    /// [kg m^2], from the speed it now has: see [`GasEngine::set_free`]. After
    /// [`Self::prime`].
    pub fn set_free(&mut self, inertia: f64) {
        self.engine.set_free(inertia);
        self.free = Some(Speeds::new(self.engine.cycles()));
    }

    /// The speed a free crank goes on from, see [`GasEngine::set_rpm`]: a
    /// crank at rest turns through no angle, so no torque can move it, and
    /// whatever takes it up has to give it a first speed.
    pub fn set_rpm(&mut self, rpm: f64) {
        self.engine.set_rpm(rpm);
    }

    /// See [`GasEngine::set_resisting_torque`].
    pub fn set_resisting_torque(&mut self, torque: f64) {
        self.engine.set_resisting_torque(torque);
    }

    /// Where a free crank is in its cycle at the next sample to be heard,
    /// `0..1`; `None` while the crank is not free.
    pub fn next_phase(&self) -> Option<f64> {
        self.free.as_ref()?;
        let angle = self.angle_at(self.heard_time(self.taken));
        Some((angle / CYCLE_ANGLE).rem_euclid(1.0))
    }

    /// A free crank's cycles completed since the last call.
    pub fn take_cycle_speeds(&mut self) -> Vec<CycleSpeed> {
        self.free
            .as_mut()
            .map_or_else(Vec::new, |free| std::mem::take(&mut free.done))
    }

    /// Turns the cycle-to-cycle scatter off or on; see
    /// [`GasEngine::set_scatter`].
    pub fn set_scatter(&mut self, on: bool) {
        self.engine.set_scatter(on);
    }

    /// Turns the flow's noise inside the engine off or on; see
    /// [`GasEngine::set_noise`].
    pub fn set_noise(&mut self, on: bool) {
        self.engine.set_noise(on);
    }

    /// Lets the exhaust's walls be heard or not; they are from the start.
    pub fn set_walls(&mut self, on: bool) {
        self.walls.set_on(on);
    }

    /// The exhaust's walls, and their pressures at one metre at the last
    /// sample.
    pub fn walls(&self) -> &WallVoice {
        &self.walls
    }

    /// Solves on `threads` threads; see [`GasEngine::set_threads`].
    pub fn set_threads(&mut self, threads: usize) {
        self.engine.set_threads(threads);
    }

    /// Takes the block's state as it now stands.
    pub fn update(&mut self, block: &EngineBlock) {
        self.engine.update(block);
    }

    /// Number of intake mouths, none behind a compressor, and of tailpipes.
    pub fn mouths(&self) -> (usize, usize) {
        (self.intake_flow.len(), self.exhaust_flow.len())
    }

    /// The engine being solved.
    pub fn engine(&self) -> &GasEngine {
        &self.engine
    }

    /// Where the solved crank was in its cycle at the sample last heard,
    /// `0..1`.
    pub fn crank_phase(&self) -> f64 {
        (self.heard_angle() / CYCLE_ANGLE).rem_euclid(1.0)
    }

    /// Why the gas solver stopped, if it did. The path is silent from then on.
    pub fn failure(&self) -> Option<DuctError> {
        self.failure
    }

    /// Each cylinder's gas pressure above ambient over the sample last taken
    /// [Pa], in cylinder order, band-limited and delayed as the mouths are:
    /// what drives the block (see [`crate::audio::gas_force`]).
    pub fn cylinder_pressures(&self) -> &[f64] {
        self.engine.cylinder_pressures()
    }

    /// Each solved cylinder's knocks since it was built, in cylinder order,
    /// zero past the last: what
    /// [`EngineBlock::report_cylinder_knocks`] takes. Allocates nothing.
    pub fn knocks(&self) -> [u64; MAX_CYLINDERS] {
        let mut knocks = [0; MAX_CYLINDERS];
        for (out, cylinder) in knocks.iter_mut().zip(self.engine.cylinders()) {
            *out = cylinder.knocks();
        }
        knocks
    }

    /// Retunes each mouth to the gas now in it.
    pub fn tune(&mut self) {
        for i in 0..self.exhaust_flow.len() {
            let gas = self.engine.exhaust_mouth(i).gas;
            self.tailpipes.tune(i, &gas);
        }
        for i in 0..self.intake_flow.len() {
            let gas = self.engine.intake_mouth(i).gas;
            self.trumpets.tune(i, &gas);
        }
    }

    /// One sample, over which the synth's crank turned `turned` of a cycle,
    /// which a free crank takes no notice of:
    /// the pressures at one metre of the tailpipes, summed into `exhaust` as
    /// [`GasPath::step`] sums them, and of the intake's mouths, in mix units.
    /// `intake` is left alone by an engine that has no intake mouth.
    pub fn step(&mut self, turned: f64, exhaust: &mut [f32], intake: &mut [f32]) {
        exhaust.fill(0.0);
        if !self.intake_flow.is_empty() {
            intake.fill(0.0);
        }
        if self.failure.is_some() {
            return;
        }
        if self.free.is_none() {
            let turned = turned * CYCLE_ANGLE;
            self.target += turned;
            // The speed the synth has, and what closes what the solved crank
            // is off by, taking it on from the sample to be heard to where it
            // is now.
            let omega = turned / self.period;
            let ahead = self.engine.time() - self.heard_time(self.taken);
            let off = self.target + omega * ahead - self.engine.angle();
            let omega = omega + off / (CRANK_SERVO * self.period);
            self.engine.set_rpm(omega * 30.0 / std::f64::consts::PI);
        }
        if !self.run() {
            return;
        }
        if let Some(free) = &mut self.free {
            free.push(&self.engine);
        }
        let places = exhaust.len();
        let mouths = self.exhaust_flow.len();
        for i in 0..mouths {
            let pressure = self.radiate_exhaust(i);
            exhaust[i * places / mouths] += pressure / PASCALS_PER_UNIT;
        }
        for (i, out) in intake.iter_mut().enumerate().take(self.intake_flow.len()) {
            *out = self.radiate_intake(i) / PASCALS_PER_UNIT;
        }
    }

    /// When the engine's sample `k` falls [s].
    fn heard_time(&self, k: u64) -> f64 {
        k as f64 * self.period - self.engine.delay()
    }

    /// The solved crank angle of the sample last taken [rad].
    fn heard_angle(&self) -> f64 {
        self.angle_at(self.heard_time(self.taken.saturating_sub(1)))
    }

    /// The solved crank angle at `time` [rad], at the speed it now has.
    fn angle_at(&self, time: f64) -> f64 {
        let omega = self.engine.rpm() * std::f64::consts::PI / 30.0;
        self.engine.angle() - omega * (self.engine.time() - time)
    }

    fn run(&mut self) -> bool {
        let done = self
            .engine
            .next_sample(&mut self.intake_flow, &mut self.exhaust_flow);
        match done {
            Ok(()) => {
                self.taken += 1;
                let engine = &self.engine;
                self.walls
                    .step(engine.wall_pressures(), |tap| engine.wall_gas(tap));
            }
            Err(error) => self.failure = Some(error),
        }
        self.failure.is_none()
    }

    fn radiate_exhaust(&mut self, i: usize) -> f32 {
        let mouth = self.engine.exhaust_mouth(i);
        self.tailpipes.radiate(
            i,
            mouth.area,
            &mouth.gas,
            mouth.volume_flow,
            self.exhaust_flow[i],
        )
    }

    fn radiate_intake(&mut self, i: usize) -> f32 {
        let mouth = self.engine.intake_mouth(i);
        self.trumpets
            .radiate(i, mouth.area, &mouth.gas, mouth.volume_flow)
    }

    /// One sample of priming: run and radiated, heard by nobody.
    fn sample(&mut self) {
        if !self.run() {
            return;
        }
        for i in 0..self.exhaust_flow.len() {
            self.radiate_exhaust(i);
        }
        for i in 0..self.intake_flow.len() {
            self.radiate_intake(i);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::render::RenderPlan;
    use crate::analysis::script::{RenderScript, Segment};
    use crate::audio::intake_voice::IntakeNetwork;
    use crate::bench::EnginePreset;
    use crate::environment::Environment;
    use crate::physics::gas_exhaust::walls::{Part, Tap};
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

    use crate::audio::dsp::EngineSynth;
    use crate::audio::SnapshotSource;
    use crate::physics::engine_block::FiringOrder;
    use crate::physics::plumbing::{
        Collector, ExhaustSystem, IntakeSystem, PipeSection, ThrottleLayout,
    };
    use crate::physics::thermodynamics::CylinderModel;

    const COARSE: Grid = Grid {
        cell_length: 0.08,
        cfl: 0.8,
    };
    /// Samples of one cycle at 6000 rpm and 48 kHz.
    const CYCLE: usize = 960;

    /// Eight cylinders that share nothing: each has an open trumpet of the
    /// length given, a primary and a tailpipe.
    fn eight_apart(runners: [f64; 8]) -> EngineBlock {
        let firing = FiringOrder::new(&[1, 2, 3, 4, 5, 6, 7, 8], &|number| number - 1);
        let mut block = EngineBlock::new(CylinderModel::default(), firing, Environment::default());
        block.intake_system = IntakeSystem {
            runners: runners
                .iter()
                .map(|&length| PipeSection::from_diameter(length, 0.042, 300.0))
                .collect(),
            plenum_volume: 0.0,
            throttle: ThrottleLayout::IndividualBodies { bore: 0.05 },
            airbox: None,
            snorkel: None,
            filter_box: None,
            tube: None,
            trumpet_flanged: true,
        };
        let primary = PipeSection::from_diameter(0.4, 0.040, 700.0);
        let mut exhaust =
            ExhaustSystem::open_headers(vec![primary; 8], Collector::from_diameter(1, 0.040, 0.05));
        exhaust.tailpipe = PipeSection::from_diameter(0.3, 0.040, 600.0);
        block.exhaust = exhaust;
        block.rebuild_exhaust_banks();
        block.rebuild_intake_throttle();
        block.throttle = 1.0;
        for _ in 0..600 {
            block.update(1.0 / 240.0, 6000.0);
        }
        block
    }

    /// `n` samples of a primed path held at 6000 rpm: each tailpipe's, then
    /// each trumpet's.
    fn heard(path: &mut EnginePath, n: usize) -> Vec<Vec<f32>> {
        let (mut exhaust, mut intake) = ([0.0f32; 8], [0.0f32; 8]);
        let mut mouths: Vec<Vec<f32>> = (0..16).map(|_| Vec::with_capacity(n)).collect();
        for _ in 0..n {
            path.step(1.0 / CYCLE as f64, &mut exhaust, &mut intake);
            for (heard, &p) in mouths.iter_mut().zip(exhaust.iter().chain(&intake)) {
                heard.push(p);
            }
        }
        assert!(path.failure().is_none());
        assert_eq!(path.engine().clamped(), 0);
        mouths
    }

    fn primed(block: &EngineBlock, noise: bool, scatter: bool) -> EnginePath {
        let mut path = EnginePath::new(block, 48_000.0, COARSE).unwrap();
        path.set_noise(noise);
        path.set_scatter(scatter);
        path.prime(6000.0);
        path
    }

    /// The rms of `a - b` over that of `a`.
    fn apart(a: &[f32], b: &[f32]) -> f32 {
        let square = |v: f32| v * v;
        let difference: f32 = a.iter().zip(b).map(|(a, b)| square(a - b)).sum();
        (difference / a.iter().map(|&a| square(a)).sum::<f32>()).sqrt()
    }

    /// With nothing random the sound of one cycle is that of the last, and
    /// cylinders on pipes alike sound alike, a firing interval apart, where on
    /// pipes of their own lengths they do not.
    #[test]
    fn the_coupled_mouths_repeat_each_cycle_and_follow_their_plumbing() {
        let unequal = [0.20, 0.22, 0.24, 0.26, 0.28, 0.30, 0.32, 0.34];
        for (runners, alike) in [([0.3; 8], true), (unequal, false)] {
            let block = eight_apart(runners);
            let mut path = primed(&block, false, false);
            // The intake's noiseless mouths only: the tailpipes' own jets are
            // random, outside the pipes.
            let mouths = heard(&mut path, 3 * CYCLE);
            for trumpet in &mouths[8..] {
                // Settled to 1 % of the signal, by the priming's measure, and
                // on a grid this coarse the solver's steps fall elsewhere in
                // every cycle: 2 %.
                let change = apart(&trumpet[CYCLE..2 * CYCLE], &trumpet[2 * CYCLE..]);
                assert!(change < 0.02, "not periodic: {change}");
            }
            let shift = |i: usize| {
                let offset = block.firing.cylinders[i].firing_offset / CYCLE_ANGLE;
                (offset * CYCLE as f64).round() as usize % CYCLE
            };
            let pulse = |i: usize| &mouths[8 + i][CYCLE + shift(i)..2 * CYCLE + shift(i)];
            for i in 1..8 {
                let difference = apart(pulse(0), pulse(i));
                println!("alike {alike}: cylinder {i} differs by {difference:.4}");
                if alike {
                    // The same sum a firing interval on, off by the steps'
                    // places alone.
                    assert!(difference < 0.02);
                } else {
                    // The nearest, 2 cm longer, turns the wave at 1 kHz by
                    // some 0.7 rad.
                    assert!(difference > 0.1);
                }
            }
        }
    }

    #[test]
    fn scattering_paths_repeat_from_the_start_and_their_cycles_do_not() {
        let block = eight_apart([0.3; 8]);
        let run = |noise, scatter| heard(&mut primed(&block, noise, scatter), 4 * CYCLE);
        assert!(
            run(true, true) == run(true, true),
            "the same start gave other sound"
        );
        // How much a trumpet's cycles differ, with the draws and without.
        let change = |mouths: Vec<Vec<f32>>| {
            (1..3)
                .map(|c| {
                    apart(
                        &mouths[8][c * CYCLE..(c + 1) * CYCLE],
                        &mouths[8][(c + 1) * CYCLE..(c + 2) * CYCLE],
                    )
                })
                .sum::<f32>()
        };
        let (still, uneven) = (change(run(false, false)), change(run(false, true)));
        println!("cycles differ by {still:.2e} even, {uneven:.2e} scattered");
        assert!(uneven > still + 1e-4);
    }

    /// What is heard is the radiator's answer to the volume flow the engine
    /// reports, in the mix's units and by the functions the one-way paths use.
    #[test]
    fn the_coupled_mouths_radiate_the_volume_flow_they_report() {
        let block = eight_apart([0.3; 8]);
        let mut path = primed(&block, false, false);
        let mut tailpipes = path.tailpipes.clone();
        let mut trumpets = path.trumpets.clone();
        let (mut exhaust, mut intake) = ([0.0f32; 8], [0.0f32; 8]);
        let mut loudest = 0.0f32;
        for _ in 0..CYCLE {
            path.step(1.0 / CYCLE as f64, &mut exhaust, &mut intake);
            for i in 0..8 {
                let mouth = path.engine.exhaust_mouth(i);
                let expected = tailpipes.radiate(
                    i,
                    mouth.area,
                    &mouth.gas,
                    mouth.volume_flow,
                    path.exhaust_flow[i],
                ) / PASCALS_PER_UNIT;
                assert_eq!(exhaust[i], expected);
                let mouth = path.engine.intake_mouth(i);
                let incident = incident(
                    mouth.volume_flow as f32,
                    trumpets.outside,
                    &mouth.gas,
                    mouth.area as f32,
                );
                let expected = trumpets.mouths[i].radiate_flow(incident) / PASCALS_PER_UNIT;
                assert_eq!(intake[i], expected);
                loudest = loudest.max(intake[i].abs());
            }
        }
        assert!(loudest > 1e-3, "nothing was heard");
    }

    /// The S65 through a synth, driven as an offline render drives it, from
    /// `from` to `to` rpm: the farthest the solved crank got from the synth's
    /// [deg], and the loudest sample.
    fn driven(grid: Grid, from: f64, to: f64, seconds: f64) -> (f64, f32) {
        let preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
        let mut block = preset.block(Environment::default());
        block.throttle = 1.0;
        for _ in 0..600 {
            block.update(1.0 / 240.0, from);
        }
        let mut synth = EngineSynth::new(preset.synth_config(&block, 48_000.0));
        let mut path = EnginePath::new(&block, 48_000.0, grid).unwrap();
        path.prime(from);
        synth.set_engine_path(path);
        let mut source = SnapshotSource::with_induction(&block, preset.induction);
        let controls = Default::default();
        let mut chunk = vec![0.0f32; 400];
        let (mut worst, mut loudest) = (0.0f64, 0.0f32);
        let steps = (seconds * 240.0) as usize;
        for step in 0..steps {
            let rpm = from + (to - from) * step as f64 / steps as f64;
            block.update(1.0 / 240.0, rpm);
            synth.set_snapshot(&source.sample(&block, rpm, 1.0 / 240.0, controls));
            synth.update_gas_exhaust(&block);
            synth.render(&mut chunk, 2);
            assert!(chunk.iter().all(|s| s.is_finite()));
            loudest = chunk.iter().fold(loudest, |m, s| m.max(s.abs()));
            let (crank, path) = synth.crank_and_path();
            let off = f64::from(crank) - path.unwrap().crank_phase();
            worst = worst.max((off - off.round()).abs() * 720.0);
        }
        assert!(synth.gas_exhaust_failure().is_none());
        let (_, path) = synth.crank_and_path();
        assert_eq!(path.unwrap().engine().clamped(), 0);
        (worst, loudest)
    }

    #[test]
    fn the_solved_crank_stays_with_the_synths_through_a_ramp() {
        let (worst, _) = driven(COARSE, 1500.0, 7000.0, 5.0);
        println!("farthest apart {worst:.4} deg");
        assert!(worst < 0.1, "{worst} deg");
    }

    /// The block hears the engine's own cylinders and not the cycle table:
    /// pascal for pascal, sample by sample.
    #[test]
    fn the_block_is_driven_by_the_solved_cylinder_pressures() {
        let preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
        let mut block = preset.block(Environment::default());
        block.throttle = 1.0;
        for _ in 0..600 {
            block.update(1.0 / 240.0, 6000.0);
        }
        let mut synth = EngineSynth::new(preset.synth_config(&block, 48_000.0));
        let mut path = EnginePath::new(&block, 48_000.0, COARSE).unwrap();
        path.prime(6000.0);
        synth.set_engine_path(path);
        let mut source = SnapshotSource::with_induction(&block, preset.induction);
        synth.set_snapshot(&source.sample(&block, 6000.0, 1.0 / 240.0, Default::default()));
        let mut frame = [0.0f32; 2];
        let mut peak = [0.0f32; 8];
        for _ in 0..CYCLE {
            synth.render(&mut frame, 2);
            let solved = synth.crank_and_path().1.unwrap().cylinder_pressures();
            for ((&got, &want), peak) in synth.gas_pressure().iter().zip(solved).zip(&mut peak) {
                assert_eq!(got, want as f32);
                *peak = peak.max(got);
            }
        }
        // Every cylinder of an S65 at full load reaches some 80 bar.
        assert!(peak.iter().all(|&p| p > 4.0e6), "{peak:?}");
    }

    #[test]
    fn a_render_of_the_s65_from_the_coupled_engine_is_sound() {
        let (_, loudest) = driven(Grid::default(), 6000.0, 6000.0, 1.0);
        assert!(loudest > 0.01, "silent: {loudest}");
    }

    /// The walls are heard from the coupled engine until they are muted, and
    /// what they radiate is a small part of the sound inside the pipes, so
    /// that leaving it out of the gas's energy is justified.
    #[test]
    fn the_walls_radiate_a_little_of_what_is_inside_and_can_be_muted() {
        let preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
        let mut block = preset.block(Environment::default());
        block.throttle = 1.0;
        for _ in 0..2_000 {
            block.update(1.0 / 1_000.0, 6000.0);
        }
        let mut path = primed(&block, true, true);
        let count = path.walls().groups().len();
        let mut inside = [(0.0, 0.0); 8];
        let mut outside = 0.0;
        let (mut exhaust, mut intake) = ([0.0; 2], [0.0; 8]);
        let n = 4 * CYCLE;
        for _ in 0..n {
            path.step(1.0 / CYCLE as f64, &mut exhaust, &mut intake);
            for (sum, &p) in inside.iter_mut().zip(path.engine().wall_pressures()) {
                sum.0 += p;
                sum.1 += p * p;
            }
            for &p in path.walls().pressures() {
                outside += f64::from(p * PASCALS_PER_UNIT).powi(2) / n as f64;
            }
        }
        // Acoustic power out of the eight ports, as a travelling wave of the
        // swing of the pressure in each primary.
        let primaries: Vec<Tap> = path
            .walls()
            .groups()
            .iter()
            .filter(|g| g.part == Part::Header)
            .flat_map(|g| g.taps.clone())
            .collect();
        let inside: f64 = inside
            .iter()
            .zip(&primaries)
            .map(|(&(sum, square), tap)| {
                let (c, rho) = path.engine().wall_gas(tap);
                let swing = square / n as f64 - (sum / n as f64).powi(2);
                swing * std::f64::consts::PI * 0.022_f64.powi(2) / (rho * c)
            })
            .sum();
        let radiated = 4.0 * std::f64::consts::PI * outside / (1.2 * 343.0);
        println!(
            "walls {radiated:.3e} W, inside {inside:.3e} W, ratio {:.2e}",
            radiated / inside
        );
        assert!(count >= 8 && radiated > 0.0);
        assert!(radiated < 1.0e-2 * inside, "{}", radiated / inside);
        path.set_walls(false);
        path.step(1.0 / CYCLE as f64, &mut exhaust, &mut intake);
        assert!(path.walls().pressures().iter().all(|&p| p == 0.0));
    }

    /// The walls are in the render that ships, and its switch takes them out.
    #[test]
    fn a_render_hears_the_walls_unless_they_are_muted() {
        let preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
        let script = RenderScript::new("walls", "", vec![Segment::hold(0.2, 5000.0, 1.0)]);
        let plan = RenderPlan::new(&preset, &script).with_gas_exhaust(COARSE);
        let with = plan.render().unwrap().samples;
        let without = plan.without_walls().render().unwrap().samples;
        assert!(apart(&with, &without) > 1.0e-3);
    }
}
