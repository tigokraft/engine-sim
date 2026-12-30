//! The coupled engine: every cylinder its own gas state, both valves on the
//! solved intake and exhaust, one crank clock.
//!
//! [`GasEngine`] builds the two pipe networks the one-way paths use, on the
//! cylinders' own gas, and one [`GasCylinder`] a cylinder. One outer step of
//! `h` seconds goes:
//!
//! 1. `h` is the shorter of the two networks' stable steps, no more than
//!    [`MAX_CRANK_STEP`] of crank; output samples are resampled from the uneven
//!    steps, so none has to end on one;
//! 2. each cylinder with a valve open is predicted at `t + h/2` on the flows of
//!    the last step, and shown to both networks with its areas there;
//! 3. both networks advance by `h`, splitting it themselves if they have to;
//! 4. each cylinder takes exactly the mean rates its two valves report over the
//!    whole of `h`, with its own piston work, burn and wall heat.
//!
//! Nothing is replayed and nothing is lumped, so what leaves a network enters a
//! cylinder. Pumping work is inside the cylinders' own `p dV` and nowhere else.
//!
//! No two cycles need burn alike: with [`GasEngine::set_scatter`] every charge
//! is drawn from [`CombustionScatter`] as it is trapped, with the spread its
//! own cylinder's last gross IMEP gives.
//!
//! The crank speed is given; torque is an output. What the control unit decides,
//! spark, mixture, throttle, boost and wall temperatures, is read from an
//! [`EngineBlock`] by [`GasEngine::update`]. The gas itself is fixed when the
//! engine is built: the networks and the cylinders must count energy alike.
//!
//! For its sound the flow also makes noise, with [`GasEngine::set_noise`], and
//! each mouth tells what it passes and the gas at its lip.

use std::collections::VecDeque;
use std::fmt;

use crate::physics::cam::Switching;
use crate::physics::crank::speed_after;
use crate::physics::cylinder::CYCLE_ANGLE;
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_duct::{DuctError, End, Gas};
use crate::physics::gas_exhaust::ducts::ExhaustDucts;
use crate::physics::gas_exhaust::frame::ExhaustFrame;
use crate::physics::gas_exhaust::layout as exhaust_layout;
use crate::physics::gas_exhaust::walls::{self, Tap, WallGroup, WallTaps};
use crate::physics::gas_exhaust::{self, MouthGas, ValveNoise};
use crate::physics::gas_intake::ducts::IntakeDucts;
use crate::physics::gas_intake::layout as intake_layout;
use crate::physics::gas_intake::IntakeFrame;
use crate::physics::gas_junction::GasNetwork;
use crate::physics::gas_outlet::OutletResampler;
use crate::physics::gas_valve::ValveFlow;
use crate::physics::pipework::build::{Ambient, Grid};
use crate::physics::scatter::{imep_cov, CombustionScatter};

pub mod cylinder;

use cylinder::GasCylinder;

/// Longest outer step in crank angle [rad]. The pipes' stable step is shorter
/// than this at any speed an engine turns at; it bounds a coarse grid.
pub const MAX_CRANK_STEP: f64 = std::f64::consts::PI / 180.0;

/// Bins of the torque trace over one engine cycle: one a degree.
pub const TORQUE_BINS: usize = 720;

/// Why a block cannot be solved as a coupled engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GasEngineError {
    /// A rotary engine: its chambers and ports are not solved here.
    Rotary,
}

impl fmt::Display for GasEngineError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Rotary => write!(
                f,
                "the coupled gas solve has no model of a rotary engine's chambers and ports"
            ),
        }
    }
}

impl std::error::Error for GasEngineError {}

/// The books of the whole engine: what it holds now, and what has gone in and
/// out since it was built. Pipe walls are not counted: what they take is the
/// difference left in the energy.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Balance {
    /// Gas in both networks and all cylinders [kg].
    pub mass: f64,
    /// Its energy [J].
    pub energy: f64,
    /// Net mass in through the mouths and the supply, less what passed the
    /// piston rings [kg].
    pub mass_in: f64,
    /// Net energy in through them [J].
    pub energy_in: f64,
    /// Heat released by combustion [J].
    pub heat: f64,
    /// Heat lost to the cylinder walls [J].
    pub wall_heat: f64,
    /// Work done on the pistons [J].
    pub work: f64,
}

/// One mouth as it stands at the last output sample.
#[derive(Debug, Clone, Copy)]
pub struct MouthState {
    /// [m^2].
    pub area: f64,
    /// The gas at its lip, as its load has it.
    pub gas: MouthGas,
    /// Volume each second through it [m^3/s], positive outward.
    pub volume_flow: f64,
}

/// Mouth flows of one network, resampled to the output rate.
#[derive(Debug, Clone)]
struct Mouths {
    ducts: Vec<usize>,
    outlets: Vec<OutletResampler>,
    queues: Vec<VecDeque<f64>>,
    /// The same for the volume each mouth passes, and the latest sample of it.
    volume_outlets: Vec<OutletResampler>,
    volume_queues: Vec<VecDeque<f64>>,
    volume: Vec<f64>,
}

impl Mouths {
    fn new(ducts: &[usize], sample_rate: f64) -> Self {
        let outlets = vec![OutletResampler::new(sample_rate); ducts.len()];
        let queues = vec![VecDeque::with_capacity(64); ducts.len()];
        Self {
            ducts: ducts.to_vec(),
            volume_outlets: outlets.clone(),
            volume_queues: queues.clone(),
            volume: vec![0.0; ducts.len()],
            outlets,
            queues,
        }
    }

    fn push(&mut self, network: &GasNetwork, h: f64) {
        for (m, &duct) in self.ducts.iter().enumerate() {
            let mass = network.end_flux((duct, End::Right)).mass;
            // By the face's own density: where hot gas meets cold at the mouth
            // the mass flow jumps and the velocity does not.
            let volume = mass / network.duct(duct).end_state(End::Right).density;
            let queue = &mut self.queues[m];
            self.outlets[m].push(h, mass, |x| queue.push_back(x));
            let queue = &mut self.volume_queues[m];
            self.volume_outlets[m].push(h, volume, |x| queue.push_back(x));
        }
    }

    fn state(&self, network: &GasNetwork, mouth: usize) -> MouthState {
        let duct = network.duct(self.ducts[mouth]);
        MouthState {
            area: duct.cell_area(duct.cells() - 1),
            gas: duct.lip_gas(End::Right),
            volume_flow: self.volume[mouth],
        }
    }

    fn waiting(&self) -> bool {
        self.queues.iter().any(VecDeque::is_empty)
    }

    fn pop(&mut self, out: &mut [f64]) {
        for (out, queue) in out.iter_mut().zip(&mut self.queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
        for (out, queue) in self.volume.iter_mut().zip(&mut self.volume_queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
    }
}

/// Each cylinder's gas pressure above ambient [Pa], resampled to the output
/// rate as the mouth flows are, and so band-limited and late by the same.
#[derive(Debug, Clone)]
struct Indicators {
    outlets: Vec<OutletResampler>,
    queues: Vec<VecDeque<f64>>,
    /// Each at the end of the last step, and at the last output sample.
    last: Vec<f64>,
    sample: Vec<f64>,
}

impl Indicators {
    /// For `count` cylinders, all at ambient.
    fn new(count: usize, sample_rate: f64) -> Self {
        Self {
            outlets: vec![OutletResampler::new(sample_rate); count],
            queues: (0..count).map(|_| VecDeque::with_capacity(64)).collect(),
            last: vec![0.0; count],
            sample: vec![0.0; count],
        }
    }

    /// Takes a step of `h` seconds that left the cylinders at `pressures`
    /// above ambient. A resampler wants the mean over the step, which is that
    /// of its two ends to second order.
    fn push(&mut self, h: f64, pressures: impl IntoIterator<Item = f64>) {
        for (i, pressure) in pressures.into_iter().enumerate() {
            let mean = 0.5 * (self.last[i] + pressure);
            self.last[i] = pressure;
            let queue = &mut self.queues[i];
            self.outlets[i].push(h, mean, |x| queue.push_back(x));
        }
    }

    fn waiting(&self) -> bool {
        self.queues.iter().any(VecDeque::is_empty)
    }

    fn pop(&mut self) {
        for (out, queue) in self.sample.iter_mut().zip(&mut self.queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
    }
}

/// Running totals of a crank turning itself, since it was set free [J].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CrankTotals {
    /// Work of the gas on the crank, net of crankcase pressure.
    pub gas_work: f64,
    /// Work spent against the resisting torque. The step that stops the crank
    /// books all of its angle, more than the crank had to give.
    pub resisted_work: f64,
    /// Kinetic energy now; zero while the speed is held.
    pub kinetic_energy: f64,
}

/// A crank that turns itself.
#[derive(Debug, Clone, Copy)]
struct Free {
    /// Rotating inertia [kg m^2].
    inertia: f64,
    /// Torque against the crank [N m].
    resisting_torque: f64,
    gas_work: f64,
    resisted_work: f64,
}

/// One engine, cylinders and pipes solved together.
#[derive(Debug, Clone)]
pub struct GasEngine {
    intake: IntakeDucts,
    exhaust: ExhaustDucts,
    cylinders: Vec<GasCylinder>,
    /// Intake and exhaust valve flows of the last step, per cylinder.
    flows: Vec<(ValveFlow, ValveFlow)>,
    /// Master crank angle [rad], cycle coordinates, and the torque bin it is
    /// in.
    crank: f64,
    bin: usize,
    /// Crank speed [rad/s] and its rate of change [rad/s^2].
    omega: f64,
    alpha: f64,
    /// `None` while the speed is held or ramped.
    free: Option<Free>,
    crankcase_pressure: f64,
    time: f64,
    /// Seconds between output samples, and how many have been asked for.
    period: f64,
    ticks: u64,
    max_step: f64,
    cycles: u64,
    /// The low lobes' centres the cams are turning to and how fast they may
    /// [rad, rad/s]; `None` without cam phasing.
    phasing: Option<([f64; 2], f64)>,
    /// The block's cam switch and its command; each cylinder keeps the lobes
    /// it stands on itself. `None` without one.
    switching: Option<Switching>,
    /// Each exhaust valve's jet, whether it is open, and whether the flow
    /// sounds.
    jets: Vec<ValveNoise>,
    open: Vec<bool>,
    noise: bool,
    gas: Gas,
    /// The draws, while the cycles scatter.
    scatter: Option<CombustionScatter>,
    intake_mouths: Mouths,
    exhaust_mouths: Mouths,
    indicators: Indicators,
    /// The exhaust's shells, and the pressure behind them.
    walls: Vec<WallGroup>,
    wall_taps: WallTaps,
    /// Pressure outside [Pa].
    ambient_pressure: f64,
    /// Net mass [kg] and energy [J] in from outside.
    mass_in: f64,
    energy_in: f64,
    /// Work on the crank in each bin of the cycle being run [J], and the torque
    /// of the last complete one [N m].
    crank_work: Vec<f64>,
    torque: Vec<f64>,
}

impl GasEngine {
    /// The engine of `block` as it now stands, at rest: pipes and cylinders at
    /// ambient pressure, the crank at zero and not turning. `sample_rate` is
    /// that of the mouth flows [Hz].
    pub fn new(block: &EngineBlock, sample_rate: f64, grid: Grid) -> Result<Self, GasEngineError> {
        if block.rotary {
            return Err(GasEngineError::Rotary);
        }
        let gas = Gas::from(block.model.gas.mixture);
        let ambient = Ambient {
            pressure: block.environment.pressure,
            temperature: block.environment.temperature,
        };
        let banks = block.firing.banks();
        let mut exhaust = exhaust_layout::build(
            &block.exhaust,
            &banks,
            &block.firing.positions(),
            gas,
            ambient,
            grid,
            false,
        )
        .expect("from_toml's check_pipes refuses an exhaust whose layout does not check");
        let jets = gas_exhaust::add_noise(&mut exhaust, sample_rate, block.firing.len());
        exhaust.network.set_flow_noise(false);
        let mut intake = intake_layout::build(
            &block.intake_system,
            &block.firing,
            block.bore_spacing,
            gas,
            ambient,
            grid,
            !block.forced_induction.is_empty(),
        )
        .expect("from_toml's check_pipes refuses an intake whose layout does not check");
        intake.network.set_flow_noise(false);
        let cylinders: Vec<GasCylinder> = block
            .firing
            .cylinders
            .iter()
            .map(|c| {
                let mut cylinder =
                    GasCylinder::new(block.model, block.environment, c.firing_offset);
                // The block's valves may already stand on the high lobes.
                cylinder.on_high = block.switching.map_or([false; 2], |s| s.on_high);
                cylinder
            })
            .collect();
        // The supply's face is not a mouth: it is booked but not sounded.
        let intake_mouths = Mouths::new(&intake.mouths, sample_rate);
        let exhaust_mouths = Mouths::new(&exhaust.tailpipes, sample_rate);
        let indicators = Indicators::new(cylinders.len(), sample_rate);
        let walls = walls::groups(&exhaust.shells, &exhaust.network);
        let mut engine = Self {
            wall_taps: WallTaps::new(&walls, sample_rate),
            walls,
            indicators,
            ambient_pressure: ambient.pressure,
            flows: vec![Default::default(); cylinders.len()],
            intake,
            exhaust,
            cylinders,
            crank: 0.0,
            bin: 0,
            omega: 0.0,
            alpha: 0.0,
            free: None,
            crankcase_pressure: block.crankcase_pressure,
            time: 0.0,
            period: 1.0 / sample_rate,
            ticks: 0,
            max_step: f64::INFINITY,
            cycles: 0,
            phasing: None,
            switching: None,
            jets,
            open: vec![false; block.firing.len()],
            noise: false,
            gas,
            scatter: None,
            intake_mouths,
            exhaust_mouths,
            mass_in: 0.0,
            energy_in: 0.0,
            crank_work: vec![0.0; TORQUE_BINS],
            torque: vec![0.0; TORQUE_BINS],
        };
        engine.update(block);
        Ok(engine)
    }

    /// Takes what the control unit and the thermal model now say: spark timing,
    /// mixture, fuel cuts, throttle, boost, cam timing and switching, and every
    /// wall temperature. A charge already trapped burns as it was latched.
    /// `block` must be the engine this was built from.
    pub fn update(&mut self, block: &EngineBlock) {
        self.switching = block.switching;
        // Where the block's cams stand is where these turn to, a step at a
        // time: taken at once, an open valve's lift would jump. The block may
        // stand on other lobes than a cylinder, so it is the low lobes'
        // centres that are taken.
        self.phasing = block.cam.as_ref().map(|cam| {
            let valves = block.model.valves;
            let offsets = block.switching.map_or([0.0; 2], |s| s.offsets(s.on_high));
            let centres = [
                valves.intake_centreline() - offsets[0],
                valves.exhaust_centreline() - offsets[1],
            ];
            (centres, cam.slew())
        });
        for (i, cylinder) in self.cylinders.iter_mut().enumerate() {
            let mixture = cylinder.model().gas;
            let mut model = block.model;
            // Cams that move are each cylinder's own.
            if self.phasing.is_some() || self.switching.is_some() {
                model.valves = cylinder.model().valves;
            }
            model.gas = mixture;
            model.fuel_cut |= !block.is_cylinder_live(i);
            if let Some(angle) = block.cylinder_spark_angle(i) {
                let duration = model.combustion.duration();
                model.combustion.set_spark_timing(angle, duration);
            }
            cylinder.set_model(model);
        }
        crate::physics::gas_intake::apply_frame(&mut self.intake, &IntakeFrame::new(block));
        crate::physics::gas_exhaust::set_walls(&mut self.exhaust, &ExhaustFrame::new(block));
    }

    /// Holds the crank at this speed from now on; on a free crank, the speed
    /// it goes on from.
    pub fn set_rpm(&mut self, rpm: f64) {
        self.omega = rpm.max(0.0) * std::f64::consts::PI / 30.0;
        self.alpha = 0.0;
    }

    /// Ramps the crank speed at this rate from now on, never below rest. A free
    /// crank takes no ramp.
    pub fn set_ramp(&mut self, rpm_per_second: f64) {
        if self.free.is_none() {
            self.alpha = rpm_per_second * std::f64::consts::PI / 30.0;
        }
    }

    /// Frees the crank from its present speed: from now on the gas turns it,
    /// with a rotating inertia of `inertia` [kg m^2] and against the torque of
    /// [`Self::set_resisting_torque`], none until it is given. From rest it
    /// moves only forwards, when the gas and that torque together push it that
    /// way. Starts the totals afresh.
    pub fn set_free(&mut self, inertia: f64) {
        self.alpha = 0.0;
        self.free = Some(Free {
            inertia: inertia.max(1e-3),
            resisting_torque: self.free.map_or(0.0, |free| free.resisting_torque),
            gas_work: 0.0,
            resisted_work: 0.0,
        });
    }

    /// The torque against a free crank from now on [N m]; see
    /// [`EngineBlock::resisting_torque`]. Nothing while the speed is held.
    pub fn set_resisting_torque(&mut self, torque: f64) {
        if let Some(free) = &mut self.free {
            free.resisting_torque = torque;
        }
    }

    /// The free crank's books; all zero while the speed is held.
    pub fn crank_totals(&self) -> CrankTotals {
        self.free
            .map_or_else(CrankTotals::default, |free| CrankTotals {
                gas_work: free.gas_work,
                resisted_work: free.resisted_work,
                kinetic_energy: 0.5 * free.inertia * self.omega * self.omega,
            })
    }

    /// Turns the noise the flow makes on or off: the exhaust valves' jets and
    /// the flow separating inside the pipes. It is off from the start.
    pub fn set_noise(&mut self, on: bool) {
        self.noise = on;
        self.intake.network.set_flow_noise(on);
        self.exhaust.network.set_flow_noise(on);
    }

    /// Solves the engine on `threads` threads in all, this one among them: the
    /// two networks share the helpers. See [`GasNetwork::set_threads`].
    pub fn set_threads(&mut self, threads: usize) {
        self.intake.network.set_threads(threads);
        self.exhaust.network.set_threads(threads);
    }

    /// The threads the engine is solved on, the calling one and every helper
    /// running: 1 before the first substep. See [`GasNetwork::helpers`].
    pub fn threads(&self) -> usize {
        1 + self.intake.network.helpers() + self.exhaust.network.helpers()
    }

    /// Intake mouth `mouth` as of the last sample.
    pub fn intake_mouth(&self, mouth: usize) -> MouthState {
        self.intake_mouths.state(&self.intake.network, mouth)
    }

    /// Tailpipe `mouth` as of the last sample.
    pub fn exhaust_mouth(&self, mouth: usize) -> MouthState {
        self.exhaust_mouths.state(&self.exhaust.network, mouth)
    }

    /// Absolute pressure in the intake's chamber [Pa], as of the engine's last
    /// step: the plenum's, or the airbox's nearest its inlet; `None` on an
    /// intake with neither. It is not a load axis; use throttle: with
    /// individual throttles it lies upstream of them.
    pub fn intake_chamber_pressure(&self) -> Option<f64> {
        let chamber = self.intake.chamber?;
        Some(self.intake.network.junction_state(chamber).pressure)
    }

    /// The exhaust's stretches of wall with gas behind them.
    pub fn wall_groups(&self) -> &[WallGroup] {
        &self.walls
    }

    /// The pressure above ambient at each tap of [`Self::wall_groups`], in
    /// their order, at the last output sample [Pa].
    pub fn wall_pressures(&self) -> &[f64] {
        self.wall_taps.pressures()
    }

    /// Sound speed [m/s] and density [kg/m^3] of the gas in a tap's cell.
    pub fn wall_gas(&self, tap: &Tap) -> (f64, f64) {
        self.exhaust.network.cell_gas(tap.duct, tap.cell)
    }

    /// Lets every cycle of every cylinder burn differently, or all alike; they
    /// are alike from the start. The draws are seeded, the same from the same
    /// start, and apply from each cylinder's next intake valve close.
    pub fn set_scatter(&mut self, on: bool) {
        if on != self.scatter.is_some() {
            self.scatter = on.then(CombustionScatter::default);
        }
    }

    /// Caps the outer step [s], to see what its length does to a result.
    pub fn set_max_step(&mut self, seconds: f64) {
        self.max_step = seconds.max(1e-9);
    }

    /// [rev/min].
    pub fn rpm(&self) -> f64 {
        self.omega * 30.0 / std::f64::consts::PI
    }

    /// Seconds solved so far.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Crank angle turned since the engine was built [rad].
    pub fn angle(&self) -> f64 {
        self.cycles as f64 * CYCLE_ANGLE + self.crank
    }

    /// Each cylinder's gas pressure above ambient at the last output sample
    /// [Pa], in cylinder order.
    pub fn cylinder_pressures(&self) -> &[f64] {
        &self.indicators.sample
    }

    /// How far the mouth flows and cylinder pressures lag: sample `k`, counting from zero, is the
    /// engine at `k / sample_rate - delay()` seconds [s].
    pub fn delay(&self) -> f64 {
        OutletResampler::new(1.0 / self.period).delay()
    }

    /// Engine cycles, 720 degrees of crank, completed.
    pub fn cycles(&self) -> u64 {
        self.cycles
    }

    /// The cylinders, in cylinder order; each has its own
    /// [`last_cycle`](GasCylinder::last_cycle).
    pub fn cylinders(&self) -> &[GasCylinder] {
        &self.cylinders
    }

    /// Parts of steps cut back to the physical envelope, over all cylinders.
    /// Zero unless mass or energy has been made or lost.
    pub fn clamped(&self) -> u64 {
        self.cylinders.iter().map(GasCylinder::clamped).sum()
    }

    /// Torque of the gas on the crank over the last complete engine cycle, one
    /// value a degree, net of crankcase pressure and without friction [N m].
    /// Zero until a cycle has been completed.
    pub fn torque_trace(&self) -> &[f64] {
        &self.torque
    }

    /// Mean of [`Self::torque_trace`] [N m].
    pub fn mean_torque(&self) -> f64 {
        self.torque.iter().sum::<f64>() / self.torque.len() as f64
    }

    /// Number of intake mouths, none behind a compressor, and of tailpipes.
    pub fn mouths(&self) -> (usize, usize) {
        (
            self.intake_mouths.ducts.len(),
            self.exhaust_mouths.ducts.len(),
        )
    }

    /// What the engine holds, and what has gone in and out.
    pub fn balance(&self) -> Balance {
        let networks = [&self.intake.network, &self.exhaust.network];
        let mut balance = Balance {
            mass: networks.iter().map(|n| n.total_mass()).sum(),
            energy: networks.iter().map(|n| n.total_energy()).sum(),
            mass_in: self.mass_in,
            energy_in: self.energy_in,
            ..Balance::default()
        };
        for cylinder in &self.cylinders {
            let state = cylinder.state().cylinder;
            let mixture = cylinder.model().gas.mixture;
            let ring = cylinder.ring_gas();
            balance.mass += state.mass + ring.mass();
            balance.energy += state.mass
                * mixture.internal_energy(state.temperature, state.burned_fraction)
                + ring.energy(&mixture);
            // What passes the rings leaves the engine.
            balance.mass_in -= cylinder.totals().blow_by;
            balance.energy_in -= cylinder.totals().blow_by_energy;
            balance.heat += cylinder.totals().heat;
            balance.wall_heat += cylinder.totals().wall_heat;
            balance.work += cylinder.totals().work;
        }
        balance
    }

    /// Runs the engine until the next output sample is complete and writes the
    /// mass flow of each intake mouth and each tailpipe [kg/s], positive
    /// outward. The cylinders' pressures of that sample are then in
    /// [`Self::cylinder_pressures`]. After an error the engine is no longer whole and is to be
    /// dropped.
    pub fn next_sample(
        &mut self,
        intake: &mut [f64],
        exhaust: &mut [f64],
    ) -> Result<(), DuctError> {
        // With no mouth at all there is nothing to wait for but the time.
        self.ticks += 1;
        let until = self.ticks as f64 * self.period;
        while self.intake_mouths.waiting()
            || self.exhaust_mouths.waiting()
            || self.indicators.waiting()
            || self.wall_taps.waiting()
            || (self.mouths() == (0, 0) && self.time < until)
        {
            self.step()?;
        }
        self.intake_mouths.pop(intake);
        self.exhaust_mouths.pop(exhaust);
        self.indicators.pop();
        self.wall_taps.pop();
        Ok(())
    }

    /// One outer step of the whole engine.
    fn step(&mut self) -> Result<(), DuctError> {
        let mut h = self
            .intake
            .network
            .stable_dt()
            .min(self.exhaust.network.stable_dt())
            .min(self.max_step);
        if self.omega > 0.0 {
            h = h.min(MAX_CRANK_STEP / self.omega);
        }
        self.couple(h)?;
        self.time += h;
        Ok(())
    }

    /// Takes cylinders and networks through `h` seconds together. A network
    /// whose stable step is shorter splits `h` itself, against the cylinders
    /// as they are shown at its middle.
    fn couple(&mut self, h: f64) -> Result<(), DuctError> {
        let omega = (self.omega + 0.5 * self.alpha * h).max(0.0);

        if let Some(switching) = &self.switching {
            for cylinder in &mut self.cylinders {
                cylinder.switch_cams(switching);
            }
        }

        if let Some((low, slew)) = self.phasing {
            // Never half as fast as the crank, which only matters far below
            // any speed with the oil pressure to turn a cam.
            let most = (slew * h).min(0.5 * omega * h);
            for cylinder in &mut self.cylinders {
                let offsets = self
                    .switching
                    .map_or([0.0; 2], |s| s.offsets(cylinder.on_high()));
                cylinder.turn_cams([low[0] + offsets[0], low[1] + offsets[1]], most);
            }
        }

        for (i, cylinder) in self.cylinders.iter().enumerate() {
            let (inlet, outlet) = cylinder.valve_areas(h, omega);
            let valves = [self.intake.valves[i], self.exhaust.valves[i]];
            if inlet > 0.0 || outlet > 0.0 {
                let (drawn, expelled) = self.flows[i];
                let seen = cylinder.predict(h, omega, drawn, expelled);
                self.intake.network.set_cylinder(valves[0], seen);
                self.exhaust.network.set_cylinder(valves[1], seen);
            }
            let mut fluctuation = 0.0;
            if outlet > 0.0 {
                if !self.open[i] {
                    self.open[i] = true;
                    self.jets[i].opened(self.time);
                }
                if self.noise {
                    let (state, lift) = cylinder.at_exhaust_valve(h, omega);
                    fluctuation = self.jets[i].fluctuation(
                        &self.exhaust,
                        i,
                        self.gas,
                        state,
                        lift,
                        self.time,
                        self.period,
                    );
                }
            } else if self.open[i] {
                self.open[i] = false;
                self.jets[i].shut();
            }
            self.intake.network.set_valve_area(valves[0], inlet);
            self.exhaust
                .network
                .set_valve_area(valves[1], outlet * (1.0 + fluctuation));
        }

        // The networks step in turn, so one crew serves both. It goes back to
        // the intake, which shared its work out for it, even after an error.
        self.intake.network.step(h)?;
        self.intake.network.swap_crew(&mut self.exhaust.network);
        let stepped = self.exhaust.network.step(h);
        self.intake.network.swap_crew(&mut self.exhaust.network);
        stepped?;

        let mut work = 0.0;
        let mut swept = 0.0;
        for (i, cylinder) in self.cylinders.iter_mut().enumerate() {
            let flows = (
                self.intake.network.valve_flow(self.intake.valves[i]),
                self.exhaust.network.valve_flow(self.exhaust.valves[i]),
            );
            self.flows[i] = flows;
            let geometry = cylinder.model().geometry;
            let volume = geometry.safe_volume(cylinder.state().cylinder.theta);
            let done = cylinder.totals().work;
            let closed = cylinder.closed();
            cylinder.advance(h, omega, flows.0, flows.1);
            if let Some(scatter) = &mut self.scatter {
                if cylinder.closed() != closed {
                    scatter_charge(scatter, i, cylinder, omega);
                }
            }
            work += cylinder.totals().work - done;
            swept += geometry.safe_volume(cylinder.state().cylinder.theta) - volume;
        }

        self.book(h);
        self.intake_mouths.push(&self.intake.network, h);
        self.exhaust_mouths.push(&self.exhaust.network, h);
        let ambient = self.ambient_pressure;
        self.wall_taps.push(&self.exhaust.network, ambient, h);
        self.indicators
            .push(h, self.cylinders.iter().map(|c| c.gas().pressure - ambient));
        let work = work - self.crankcase_pressure * swept;
        self.turn(omega * h, work);

        if self.free.is_some() && self.omega <= 0.0 {
            self.leave_rest(h);
        } else if self.free.is_some() {
            self.drive(omega * h, work);
        } else {
            self.omega = (self.omega + self.alpha * h).max(0.0);
        }
        Ok(())
    }

    /// The speed of a free crank after turning `angle` radians with `work` done
    /// on it by the gas [J].
    fn drive(&mut self, angle: f64, work: f64) {
        let Some(free) = &mut self.free else {
            return;
        };
        free.gas_work += work;
        free.resisted_work += free.resisting_torque * angle;
        self.omega = speed_after(self.omega, work, free.resisting_torque, angle, free.inertia);
    }

    /// The speed of a free crank `h` seconds after standing still. It has
    /// turned through nothing, so there is nothing to book.
    fn leave_rest(&mut self, h: f64) {
        let gas: f64 = self
            .cylinders
            .iter()
            .map(|c| {
                let geometry = c.model().geometry;
                let slope = geometry.dvolume_dtheta(c.state().cylinder.theta);
                (c.gas().pressure - self.crankcase_pressure) * slope
            })
            .sum();
        if let Some(free) = &self.free {
            self.omega = speed_from_rest(gas - free.resisting_torque, free.inertia, h);
        }
    }

    /// Adds what crossed every open end over the step just taken.
    fn book(&mut self, h: f64) {
        let supply = self.intake.supply;
        let intake = self.intake.mouths.iter().copied().chain(supply);
        let ends = intake.map(|duct| (&self.intake.network, duct)).chain(
            self.exhaust
                .tailpipes
                .iter()
                .map(|&duct| (&self.exhaust.network, duct)),
        );
        for (network, duct) in ends {
            let flux = network.end_flux((duct, End::Right));
            self.mass_in -= flux.mass * h;
            self.energy_in -= flux.energy * h;
        }
    }

    /// Turns the crank through `angle` radians, sharing `work` over the bins
    /// it passes.
    fn turn(&mut self, angle: f64, work: f64) {
        let width = CYCLE_ANGLE / TORQUE_BINS as f64;
        let mut left = angle;
        while left > 0.0 {
            // The bin is counted, not read from the angle, which rounding can
            // leave a hair short of the edge it was just put on.
            let end = (self.bin + 1) as f64 * width;
            let part = left.min(end - self.crank).max(0.0);
            self.crank_work[self.bin] += work * part / angle;
            if left < end - self.crank {
                self.crank += left;
                break;
            }
            left -= part;
            self.crank = end;
            self.bin += 1;
            if self.bin == TORQUE_BINS {
                for (torque, work) in self.torque.iter_mut().zip(&mut self.crank_work) {
                    *torque = *work / width;
                    *work = 0.0;
                }
                self.cycles += 1;
                self.crank = 0.0;
                self.bin = 0;
            }
        }
    }
}

/// Draws the burn of the charge cylinder `i` has just trapped, from the
/// gross IMEP of the cycle before it.
fn scatter_charge(
    scatter: &mut CombustionScatter,
    i: usize,
    cylinder: &mut GasCylinder,
    omega: f64,
) {
    let Some(last) = cylinder.last_cycle().copied() else {
        return;
    };
    let model = cylinder.model();
    let cov = if model.fuel_cut || model.misfire {
        0.0
    } else {
        let swept = model.geometry.displacement().max(1e-9);
        imep_cov((last.work - last.pumping_work) / swept)
    };
    scatter.draw(i, cov);
    cylinder.scatter_burn(
        scatter.burn_shift(i),
        scatter.burn_scale(i),
        scatter.deviation(i),
        omega,
    );
}

/// The speed `h` seconds after standing still under `net_torque` [N m] with a
/// rotating inertia of `inertia` [kg m^2] [rad/s]. There is no work over an
/// angle not yet turned, so [`speed_after`] cannot leave rest; and a crank
/// pushed backwards stays where it is.
fn speed_from_rest(net_torque: f64, inertia: f64, h: f64) -> f64 {
    (net_torque / inertia * h).max(0.0)
}

#[cfg(test)]
mod tests;
