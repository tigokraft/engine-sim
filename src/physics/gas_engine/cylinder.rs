//! One cylinder of the coupled engine: its own gas state, stepped with what its
//! two valves passed as the gas networks report it.
//!
//! One step of `h` seconds goes:
//!
//! 1. [`GasCylinder::predict`] gives the cylinder at `t + h/2`, on an estimate
//!    of the valve flows (those of the last step), and
//!    [`GasCylinder::valve_areas`] the areas there;
//! 2. the networks are stepped against that state and report what crossed;
//! 3. [`GasCylinder::advance`] takes exactly that mass, energy and burnt mass,
//!    and adds piston work, burn and wall heat by the midpoint rule.
//!
//! An estimate wrong by `O(h)` puts the predicted state wrong by `O(h^2)`, so
//! the whole is second order in `h`. Nothing here is implicit: the flows are
//! given, and piston work and wall heat are not stiff.
//!
//! The step is cut at every corner of the right-hand side inside it (valve
//! events, start and end of each burn stage), and intake valve close and
//! exhaust valve opening are acted on at their exact angle. The valve flows are
//! taken as constant over the step, so each part gets its share by time.
//!
//! The physics of burn, wall heat and gas properties is [`CylinderModel`]'s own.
//! Its mixture has to be the one the networks were built with, or the two count
//! energy from different gas.

use std::f64::consts::PI;

use crate::environment::Environment;
use crate::physics::cylinder::{wrap_cycle, CylinderState};
use crate::physics::gas_valve::{ValveCylinder, ValveFlow};
use crate::physics::thermodynamics::{
    CycleCombustion, CylinderModel, Holdings, ThermoState, Watchdog,
};

/// How near the end of a part an event counts as reached [rad], and how far
/// inside a part its start is read.
const ANGLE_TOLERANCE: f64 = 1e-7;
const NUDGE: f64 = 1e-9;

/// What one cycle did, from one intake valve close to the next.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CycleTally {
    /// Gas sealed in at intake valve close [kg].
    pub trapped_mass: f64,
    /// Fresh air in it [kg].
    pub trapped_air: f64,
    /// Fuel in it [kg].
    pub trapped_fuel: f64,
    /// Burnt mass fraction of it [-].
    pub residual: f64,
    /// Work done by the gas on the piston, pumping loop included [J].
    pub work: f64,
    /// Heat released by combustion [J].
    pub heat: f64,
    /// Heat lost to the walls [J].
    pub wall_heat: f64,
    /// Net mass drawn in through the intake valve [kg].
    pub drawn: f64,
    /// Net mass pushed out through the exhaust valve [kg].
    pub expelled: f64,
    /// Net total enthalpy brought in through both valves [J].
    pub enthalpy_in: f64,
    /// The part of `work` done in the exhaust and intake strokes, bottom dead
    /// centre to bottom dead centre [J].
    pub pumping_work: f64,
    /// Highest pressure at the end of any part of a step [Pa].
    pub peak_pressure: f64,
    /// Crank angle of it, in cycle coordinates [rad].
    pub peak_angle: f64,
    /// The gas as the exhaust valve opened, once it has.
    pub exhaust_opening: Option<ValveCylinder>,
    /// Indicated mean effective pressure, net, of a finished cycle [Pa].
    pub imep: f64,
}

/// Work and heat since the cylinder was built, never reset: what the books of a
/// whole engine are kept with.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Totals {
    /// Work done by the gas on the piston [J].
    pub work: f64,
    /// Heat released by combustion [J].
    pub heat: f64,
    /// Heat lost to the walls [J].
    pub wall_heat: f64,
}

/// What the two valves bring into the cylinder, per second.
#[derive(Debug, Clone, Copy)]
struct Inflow {
    mass: f64,
    burned: f64,
    energy: f64,
}

impl Inflow {
    /// [`ValveFlow`] is positive out of the cylinder.
    fn of(intake: ValveFlow, exhaust: ValveFlow) -> Self {
        Self {
            mass: -(intake.mass + exhaust.mass),
            burned: -(intake.burned + exhaust.burned),
            energy: -(intake.energy + exhaust.energy),
        }
    }
}

/// One part of a step, free of corners, as one evaluation of it gives it.
struct Part {
    state: CylinderState,
    heat: f64,
    wall_heat: f64,
    work: f64,
}

/// A cylinder of the coupled engine.
#[derive(Debug, Clone, Copy)]
pub struct GasCylinder {
    model: CylinderModel,
    env: Environment,
    /// Crank angle by which this cylinder runs behind the crank [rad].
    offset: f64,
    state: ThermoState,
    watchdog: Watchdog,
    clamped: u64,
    tally: CycleTally,
    last: Option<CycleTally>,
    /// Intake valve closings acted on.
    closed: u64,
    totals: Totals,
}

impl GasCylinder {
    /// A cylinder full of ambient air, with the crank at zero and this cylinder
    /// `offset` radians behind it.
    pub fn new(model: CylinderModel, env: Environment, offset: f64) -> Self {
        let mut state = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
        state.cylinder.theta = wrap_cycle(-offset);
        state.cylinder.mass *=
            model.geometry.safe_volume(state.cylinder.theta) / model.geometry.safe_volume(0.0);
        let mut cylinder = Self {
            model,
            env,
            offset,
            state,
            watchdog: Watchdog::default(),
            clamped: 0,
            tally: CycleTally::default(),
            last: None,
            closed: 0,
            totals: Totals::default(),
        };
        cylinder.set_state(state);
        cylinder
    }

    pub fn model(&self) -> &CylinderModel {
        &self.model
    }

    /// For what the control unit changes. The fuelling of a charge already
    /// trapped does not change.
    pub fn model_mut(&mut self) -> &mut CylinderModel {
        &mut self.model
    }

    /// [rad].
    pub fn offset(&self) -> f64 {
        self.offset
    }

    pub fn state(&self) -> &ThermoState {
        &self.state
    }

    /// Puts the cylinder in a given state and starts its tally afresh, taking
    /// the state's latch for the trapped charge.
    pub fn set_state(&mut self, state: ThermoState) {
        self.state = state;
        self.tally = self.open_tally(&state);
        self.last = None;
    }

    /// The gas as a valve sees it, now.
    pub fn gas(&self) -> ValveCylinder {
        self.seen(&self.state)
    }

    /// Effective areas of the intake and exhaust valves [m^2] at the middle of
    /// a step of `h` seconds at `omega` rad/s.
    pub fn valve_areas(&self, h: f64, omega: f64) -> (f64, f64) {
        let theta = wrap_cycle(self.state.cylinder.theta + 0.5 * h * omega.max(0.0));
        let valves = &self.model.valves;
        (
            valves.intake.effective_area(theta),
            valves.exhaust.effective_area(theta),
        )
    }

    /// The gas as it now stands and the exhaust valve's lift [m] at the
    /// middle of a step of `h` seconds at `omega` rad/s: what its jet is made
    /// from.
    pub fn at_exhaust_valve(&self, h: f64, omega: f64) -> (ValveCylinder, f64) {
        let theta = wrap_cycle(self.state.cylinder.theta + 0.5 * h * omega.max(0.0));
        (self.gas(), self.model.valves.exhaust.lift(theta))
    }

    /// The gas at `t + h/2` for the networks to see, on an estimate of what the
    /// valves will pass. Changes nothing.
    pub fn predict(
        &self,
        h: f64,
        omega: f64,
        intake: ValveFlow,
        exhaust: ValveFlow,
    ) -> ValveCylinder {
        let inflow = Inflow::of(intake, exhaust);
        let total = 0.5 * h * omega.max(0.0);
        let mut state = self.state;
        let (mut angle_left, mut time_left) = (total, 0.5 * h);
        loop {
            let from = state.cylinder.theta;
            let corner = self.model.next_corner(&state.latch, from, angle_left);
            let (piece, time) = match corner {
                Some(piece) => (piece, 0.5 * h * piece / total),
                None => (angle_left, time_left),
            };
            let burn = self.model.combustion_of(&state.latch);
            let start = Holdings::of(&state.cylinder, burn.mixture());
            let mut at = state;
            at.cylinder.theta = wrap_cycle(from + NUDGE);
            let part = self.part(&state, &start, &at, &burn, omega, inflow, piece, time);
            state.cylinder = part.state;
            if corner.is_none() {
                return self.seen(&state);
            }
            angle_left -= piece;
            time_left -= time;
        }
    }

    /// Takes the cylinder through `h` seconds at `omega` rad/s, with exactly
    /// what its valves passed: the mean rates over the step, positive out of
    /// the cylinder. A negative `omega` or `h` is taken as zero.
    pub fn advance(&mut self, h: f64, omega: f64, intake: ValveFlow, exhaust: ValveFlow) {
        if h.is_nan() || h <= 0.0 {
            return;
        }
        let inflow = Inflow::of(intake, exhaust);
        let total = h * omega.max(0.0);
        let (mut angle_left, mut time_left) = (total, h);
        loop {
            let from = self.state.cylinder.theta;
            let corner = self.model.next_corner(&self.state.latch, from, angle_left);
            let (piece, time) = match corner {
                Some(piece) => (piece, h * piece / total),
                None => (angle_left, time_left),
            };
            self.midpoint(omega, inflow, piece, time);
            self.tally.drawn -= time * intake.mass;
            self.tally.expelled += time * exhaust.mass;
            self.tally.enthalpy_in += time * inflow.energy;
            self.arrive(omega, from, piece);
            if corner.is_none() {
                break;
            }
            angle_left -= piece;
            time_left -= time;
        }
        if self.watchdog.guard(
            &mut self.state,
            &self.model.geometry,
            &self.model.gas,
            &self.env,
        ) {
            self.tally = self.open_tally(&self.state);
        }
    }

    /// The cycle being run.
    pub fn tally(&self) -> &CycleTally {
        &self.tally
    }

    /// Intake valve closings so far: a new one means a new charge.
    pub fn closed(&self) -> u64 {
        self.closed
    }

    /// Makes the burn of the charge just trapped differ from the mean one:
    /// see [`CycleCombustion::scattered`]. `deviation` is what the net work of
    /// this cycle is to differ by, as a share of it, the net work being the
    /// mean burn's closed cycle less the last pumping loop; the heat is sized
    /// for that, so the phasing shapes the pressure and adds no work of its
    /// own. Both are found by running the closed cylinder ahead at `omega`
    /// rad/s. To be called at intake valve close.
    pub(crate) fn scatter_burn(&mut self, shift: f64, stretch: f64, deviation: f64, omega: f64) {
        /// Step of the heat for the slope of the work against it [-].
        const PROBE: f64 = 0.05;
        let Some(burn) = self.state.latch.burn else {
            return;
        };
        let pumping = self.last.map_or(0.0, |last| last.pumping_work);
        let mut size = 1.0;
        if omega > 0.0 && self.state.latch.fuel_mass > 0.0 {
            let mean = self.closed_work(burn, omega);
            let moved = self.closed_work(burn.scattered(shift, stretch, 1.0), omega);
            let more = self.closed_work(burn.scattered(shift, stretch, 1.0 + PROBE), omega);
            let slope = (more - moved) / PROBE;
            if slope > 0.0 {
                let wanted = mean + deviation * (mean + pumping).max(0.0);
                size = (1.0 + (wanted - moved) / slope).max(0.0);
            }
        }
        self.state.latch.burn = Some(burn.scattered(shift, stretch, size));
    }

    /// Work on the piston from here to exhaust valve opening with every valve
    /// shut and `burn` for the charge's burn [J]. Changes nothing.
    fn closed_work(&self, burn: CycleCombustion, omega: f64) -> f64 {
        let mut ahead = *self;
        ahead.state.latch.burn = Some(burn);
        let angle = wrap_cycle(self.model.valves.exhaust.open_angle - ahead.state.cylinder.theta);
        // Two degrees: far finer than the differences asked of it.
        let steps = (angle / (PI / 90.0)).ceil().max(1.0);
        for _ in 0..steps as u32 {
            ahead.advance(
                angle / omega / steps,
                omega,
                ValveFlow::default(),
                ValveFlow::default(),
            );
        }
        ahead.totals.work - self.totals.work
    }

    /// The last cycle that closed.
    pub fn last_cycle(&self) -> Option<&CycleTally> {
        self.last.as_ref()
    }

    /// Work and heat since the cylinder was built.
    pub fn totals(&self) -> &Totals {
        &self.totals
    }

    pub fn watchdog(&self) -> &Watchdog {
        &self.watchdog
    }

    /// Parts of steps that left the physical envelope and were cut back to it.
    /// Each one has made or lost mass or energy.
    pub fn clamped(&self) -> u64 {
        self.clamped
    }

    fn seen(&self, state: &ThermoState) -> ValveCylinder {
        ValveCylinder {
            pressure: self.model.pressure(state),
            temperature: state.cylinder.temperature,
            burned_fraction: state.cylinder.burned_fraction,
        }
    }

    fn open_tally(&self, state: &ThermoState) -> CycleTally {
        let mass = state.cylinder.mass;
        let residual = state.cylinder.burned_fraction;
        let afr = self.model.air_fuel_ratio.max(1e-3);
        let fresh = mass * (1.0 - residual);
        CycleTally {
            trapped_mass: mass,
            trapped_air: fresh * afr / (1.0 + afr),
            trapped_fuel: state.latch.fuel_mass,
            residual,
            peak_pressure: self.model.pressure(state),
            peak_angle: state.cylinder.theta,
            ..CycleTally::default()
        }
    }

    /// The state after `angle` radians and `time` seconds from `start`, with
    /// work, burn and wall heat all read at `at`.
    #[allow(clippy::too_many_arguments)]
    fn part(
        &self,
        from: &ThermoState,
        start: &Holdings,
        at: &ThermoState,
        burn: &CycleCombustion,
        omega: f64,
        inflow: Inflow,
        angle: f64,
        time: f64,
    ) -> Part {
        let geometry = &self.model.geometry;
        let mixture = burn.mixture();
        let theta = from.cylinder.theta;
        let end = wrap_cycle(theta + angle);
        let pressure = self.model.pressure(at);
        let wall = self
            .model
            .wall_loss(at, burn, omega, pressure, at.cylinder.temperature);
        let burnt = if from.latch.fuel_mass > 0.0 {
            burn.increment(theta, angle)
        } else {
            0.0
        };
        let heat = burn.heat(&from.latch, self.model.fuel_lhv, burnt);
        let work = pressure * (geometry.safe_volume(end) - geometry.safe_volume(theta));
        let wall_heat = time * wall;

        let mass = start.mass + time * inflow.mass;
        let released = at.cylinder.mass * (1.0 - from.latch.dilution) * burnt;
        let held = start.burned + time * inflow.burned + released;
        let energy = start.energy + time * inflow.energy + heat - wall_heat - work;
        let x = (held / mass).clamp(0.0, 1.0);
        Part {
            state: CylinderState {
                theta: end,
                temperature: mixture.temperature_from_u(energy / mass, x),
                mass,
                burned_fraction: x,
            },
            heat,
            wall_heat,
            work,
        }
    }

    /// One corner-free part by the midpoint rule.
    fn midpoint(&mut self, omega: f64, inflow: Inflow, angle: f64, time: f64) {
        let from = self.state;
        let burn = self.model.combustion_of(&from.latch);
        let start = Holdings::of(&from.cylinder, burn.mixture());
        let mut first = from;
        first.cylinder.theta = wrap_cycle(from.cylinder.theta + NUDGE);
        let half = self.part(
            &from,
            &start,
            &first,
            &burn,
            omega,
            inflow,
            0.5 * angle,
            0.5 * time,
        );
        let mut middle = from;
        middle.cylinder = half.state;
        let full = self.part(&from, &start, &middle, &burn, omega, inflow, angle, time);

        let mut next = from;
        next.cylinder = full.state;
        let in_range = next.cylinder.mass > 0.0
            && next.cylinder.temperature > 1.0
            && next.cylinder.temperature < 6000.0;
        if from.latch.fuel_mass > 0.0 && !self.model.valves.in_gas_exchange(middle.cylinder.theta) {
            let pressure = self.model.pressure(&middle);
            let end_gas = from
                .latch
                .knock_end_gas_temperature(pressure, burn.mixture());
            next.knock_integral += time
                * self.model.knock.dknock_dt(pressure, end_gas)
                * from
                    .latch
                    .end_gas_share(from.cylinder.burned_fraction, next.cylinder.burned_fraction);
        }
        self.tally.work += full.work;
        self.tally.heat += full.heat;
        self.tally.wall_heat += full.wall_heat;
        self.totals.work += full.work;
        self.totals.heat += full.heat;
        self.totals.wall_heat += full.wall_heat;
        // Cycle angle zero is the top dead centre between exhaust and intake.
        let at = wrap_cycle(middle.cylinder.theta);
        if !(PI..3.0 * PI).contains(&at) {
            self.tally.pumping_work += full.work;
        }
        // A state gone non-finite is left as it is for the watchdog.
        if !in_range && !next.is_corrupt() {
            self.clamped += 1;
            next.cylinder.sanitize();
        }
        let pressure = self.model.pressure(&next);
        if pressure > self.tally.peak_pressure {
            self.tally.peak_pressure = pressure;
            self.tally.peak_angle = next.cylinder.theta;
        }
        self.state = next;
    }

    /// Acts on the events a part that started at `from` has reached.
    fn arrive(&mut self, omega: f64, from: f64, angle: f64) {
        let reached = |target: f64| {
            let distance = wrap_cycle(target - from);
            distance > 0.0 && distance <= angle + ANGLE_TOLERANCE
        };
        let exhaust = self.model.valves.exhaust.open_angle;
        if reached(exhaust) {
            self.state.cylinder.theta = exhaust;
            self.state.knock_integral = 0.0;
            self.tally.exhaust_opening = Some(self.gas());
        }
        let intake = self.model.valves.intake.close_angle();
        if reached(intake) {
            self.state.cylinder.theta = intake;
            self.state.latch = self.model.latch(&self.state.cylinder, omega);
            self.state.knock_integral = 0.0;
            let mut done = self.tally;
            done.imep = done.work / self.model.geometry.displacement();
            self.last = Some(done);
            self.closed += 1;
            self.tally = self.open_tally(&self.state);
        }
    }
}

#[cfg(test)]
mod tests;
