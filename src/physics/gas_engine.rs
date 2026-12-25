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
//! own cylinder's residual and last IMEP give.
//!
//! The crank speed is given; torque is an output. What the control unit decides,
//! spark, mixture, throttle, boost and wall temperatures, is read from an
//! [`EngineBlock`] by [`GasEngine::update`]. The gas itself is fixed when the
//! engine is built: the networks and the cylinders must count energy alike.
//!
//! It runs offline and has no caller in the sound path yet.

use std::collections::VecDeque;
use std::fmt;

use crate::physics::cylinder::CYCLE_ANGLE;
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_duct::{DuctError, End, Gas};
use crate::physics::gas_exhaust::build::{self as exhaust_build, Ambient, ExhaustDucts, Grid};
use crate::physics::gas_exhaust::frame::ExhaustFrame;
use crate::physics::gas_intake::build::{self as intake_build, IntakeDucts};
use crate::physics::gas_intake::IntakeFrame;
use crate::physics::gas_junction::GasNetwork;
use crate::physics::gas_outlet::OutletResampler;
use crate::physics::gas_valve::ValveFlow;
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
    /// Net mass in through the mouths and the supply [kg].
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

/// Mouth flows of one network, resampled to the output rate.
#[derive(Debug, Clone)]
struct Mouths {
    ducts: Vec<usize>,
    outlets: Vec<OutletResampler>,
    queues: Vec<VecDeque<f64>>,
}

impl Mouths {
    fn new(ducts: &[usize], sample_rate: f64) -> Self {
        Self {
            ducts: ducts.to_vec(),
            outlets: vec![OutletResampler::new(sample_rate); ducts.len()],
            queues: vec![VecDeque::with_capacity(64); ducts.len()],
        }
    }

    fn push(&mut self, network: &GasNetwork, h: f64) {
        for ((&duct, outlet), queue) in self
            .ducts
            .iter()
            .zip(&mut self.outlets)
            .zip(&mut self.queues)
        {
            let mass = network.end_flux((duct, End::Right)).mass;
            outlet.push(h, mass, |x| queue.push_back(x));
        }
    }

    fn waiting(&self) -> bool {
        self.queues.iter().any(VecDeque::is_empty)
    }

    fn pop(&mut self, out: &mut [f64]) {
        for (out, queue) in out.iter_mut().zip(&mut self.queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
    }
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
    crankcase_pressure: f64,
    time: f64,
    /// Seconds between output samples, and how many have been asked for.
    period: f64,
    ticks: u64,
    max_step: f64,
    cycles: u64,
    /// The draws, while the cycles scatter.
    scatter: Option<CombustionScatter>,
    intake_mouths: Mouths,
    exhaust_mouths: Mouths,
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
        let banks_fitted = block.firing.bank_count().max(1);
        let banks: Vec<usize> = block
            .firing
            .cylinders
            .iter()
            .map(|c| c.bank as usize % banks_fitted)
            .collect();
        let exhaust = exhaust_build::build(&block.exhaust, &banks, gas, ambient, grid, false);
        let intake = intake_build::build(
            &block.intake_system,
            &block.firing,
            block.bore_spacing,
            gas,
            ambient,
            grid,
            !block.forced_induction.is_empty(),
        );
        let cylinders: Vec<GasCylinder> = block
            .firing
            .cylinders
            .iter()
            .map(|c| GasCylinder::new(block.model, block.environment, c.firing_offset))
            .collect();
        // The supply's face is not a mouth: it is booked but not sounded.
        let intake_mouths = Mouths::new(&intake.mouths, sample_rate);
        let exhaust_mouths = Mouths::new(&exhaust.tailpipes, sample_rate);
        let mut engine = Self {
            flows: vec![Default::default(); cylinders.len()],
            intake,
            exhaust,
            cylinders,
            crank: 0.0,
            bin: 0,
            omega: 0.0,
            alpha: 0.0,
            crankcase_pressure: block.crankcase_pressure,
            time: 0.0,
            period: 1.0 / sample_rate,
            ticks: 0,
            max_step: f64::INFINITY,
            cycles: 0,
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
    /// mixture, fuel cuts, throttle, boost and every wall temperature. A charge
    /// already trapped burns as it was latched. `block` must be the engine this
    /// was built from.
    pub fn update(&mut self, block: &EngineBlock) {
        for (i, cylinder) in self.cylinders.iter_mut().enumerate() {
            let mixture = cylinder.model().gas;
            let mut model = block.model;
            model.gas = mixture;
            model.fuel_cut |= !block.is_cylinder_live(i);
            *cylinder.model_mut() = model;
        }
        crate::physics::gas_intake::apply_frame(&mut self.intake, &IntakeFrame::new(block));
        crate::physics::gas_exhaust::set_walls(&mut self.exhaust, &ExhaustFrame::new(block));
    }

    /// Holds the crank at this speed from now on.
    pub fn set_rpm(&mut self, rpm: f64) {
        self.omega = rpm.max(0.0) * std::f64::consts::PI / 30.0;
        self.alpha = 0.0;
    }

    /// Ramps the crank speed at this rate from now on, never below rest.
    pub fn set_ramp(&mut self, rpm_per_second: f64) {
        self.alpha = rpm_per_second * std::f64::consts::PI / 30.0;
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
            balance.mass += state.mass;
            balance.energy +=
                state.mass * mixture.internal_energy(state.temperature, state.burned_fraction);
            balance.heat += cylinder.totals().heat;
            balance.wall_heat += cylinder.totals().wall_heat;
            balance.work += cylinder.totals().work;
        }
        balance
    }

    /// Runs the engine until the next output sample is complete and writes the
    /// mass flow of each intake mouth and each tailpipe [kg/s], positive
    /// outward.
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
            || (self.mouths() == (0, 0) && self.time < until)
        {
            self.step()?;
        }
        self.intake_mouths.pop(intake);
        self.exhaust_mouths.pop(exhaust);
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

        for (i, cylinder) in self.cylinders.iter().enumerate() {
            let (inlet, outlet) = cylinder.valve_areas(h, omega);
            let valves = [self.intake.valves[i], self.exhaust.valves[i]];
            if inlet > 0.0 || outlet > 0.0 {
                let (drawn, expelled) = self.flows[i];
                let seen = cylinder.predict(h, omega, drawn, expelled);
                self.intake.network.set_cylinder(valves[0], seen);
                self.exhaust.network.set_cylinder(valves[1], seen);
            }
            self.intake.network.set_valve_area(valves[0], inlet);
            self.exhaust.network.set_valve_area(valves[1], outlet);
        }

        self.intake.network.step(h)?;
        self.exhaust.network.step(h)?;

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
        self.turn(omega * h, work - self.crankcase_pressure * swept);

        self.omega = (self.omega + self.alpha * h).max(0.0);
        Ok(())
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

/// Draws the burn of the charge cylinder `i` has just trapped, from that
/// charge's residual and the IMEP of the cycle before it.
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
        imep_cov(last.imep, cylinder.tally().residual)
    };
    scatter.draw(i, cov);
    cylinder.scatter_burn(
        scatter.burn_shift(i),
        scatter.burn_scale(i),
        scatter.deviation(i),
        omega,
    );
}

#[cfg(test)]
mod tests;
