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
//! Crevices and ring blow-by ([`rings`]) are part of the cylinder. The top land
//! and groove are inside the clearance volume the compression ratio states, so
//! the chamber is that much smaller than it, and hold gas at the wall
//! temperature and the cylinder's pressure. What flows in is the cylinder's gas
//! as it then is, burnt and unburnt mixed: the one zone has no flame position to
//! say which reaches the gap first. What flows back comes at the wall
//! temperature. The flame burns only its share of the unburnt charge that is in
//! the chamber: what comes back while it still burns is burnt with the rest.
//!
//! What came back and the flame has not taken, much of what returns late in
//! the burn and all that returns after it, oxidises in the hot gas until the
//! intake valve opens, at the rate of [`oxidation`], and releases what the
//! flame would have. It does so as it returns: switched on only at the end of
//! the burn, what had gathered by then would go in microseconds, far inside a
//! step. Only that charge oxidises: the little the Wiebe itself leaves unburnt
//! is part of the burn law, so a piston without crevices is not touched.
//!
//! The physics of burn, wall heat and gas properties is [`CylinderModel`]'s own.
//! Its mixture has to be the one the networks were built with, or the two count
//! energy from different gas.

pub mod oxidation;
pub mod rings;

use std::f64::consts::PI;

use crate::environment::Environment;
use crate::physics::cam::{self, Switching};
use crate::physics::cylinder::{wrap_cycle, CylinderState};
use crate::physics::gas_mixture::GasMixture;
use crate::physics::gas_valve::{ValveCylinder, ValveFlow};
use crate::physics::thermodynamics::{
    CycleCombustion, CylinderModel, Holdings, ThermoState, Watchdog,
};

use rings::{Crankcase, PistonRings, RingGas};

/// How near the end of a part an event counts as reached [rad], and how far
/// inside a part its start is read.
const ANGLE_TOLERANCE: f64 = 1e-7;
const NUDGE: f64 = 1e-9;
/// How closely the top crevice is held at the cylinder's pressure, as a part of
/// the cylinder's mass, and the most tries at it.
const CREVICE_TOLERANCE: f64 = 1e-12;
const CREVICE_TRIES: u32 = 8;

/// What one cycle did, from one intake valve close to the next.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CycleTally {
    /// Gas sealed in at intake valve close, crevices included [kg].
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
    /// Net mass lost past the rings to the crankcase [kg].
    pub blow_by: f64,
    /// Unburnt charge from the crevices oxidised after the flame [kg].
    pub oxidised: f64,
    /// Unburnt charge from the crevices that left through the exhaust valve
    /// [kg].
    pub unburnt_exhausted: f64,
    /// Unburnt charge in the blow-by [kg].
    pub unburnt_blown: f64,
    /// Heat the gas passing through the crevices gave their walls, part of
    /// `wall_heat` [J].
    pub crevice_heat: f64,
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

impl CycleTally {
    /// The share of the trapped fuel that left unburnt by way of the crevices,
    /// through the exhaust valve or past the rings, at this air/fuel ratio [-].
    pub fn crevice_unburnt_share(&self, air_fuel_ratio: f64) -> f64 {
        if self.trapped_fuel <= 0.0 {
            return 0.0;
        }
        let charge = self.unburnt_exhausted + self.unburnt_blown;
        charge / (1.0 + air_fuel_ratio) / self.trapped_fuel
    }
}

/// Work and heat since the cylinder was built, never reset: what the books of a
/// whole engine are kept with.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Totals {
    /// Work done by the gas on the piston [J].
    pub work: f64,
    /// Heat released by combustion [J].
    pub heat: f64,
    /// Heat lost to the walls, crevices' included [J].
    pub wall_heat: f64,
    /// Net mass lost past the rings [kg] and its total enthalpy [J].
    pub blow_by: f64,
    pub blow_by_energy: f64,
}

/// What the two valves bring into the cylinder, per second.
#[derive(Debug, Clone, Copy)]
struct Inflow {
    mass: f64,
    burned: f64,
    energy: f64,
    /// What leaves through each valve, without what enters by the other.
    out_intake: f64,
    out_exhaust: f64,
}

impl Inflow {
    /// [`ValveFlow`] is positive out of the cylinder.
    fn of(intake: ValveFlow, exhaust: ValveFlow) -> Self {
        Self {
            mass: -(intake.mass + exhaust.mass),
            burned: -(intake.burned + exhaust.burned),
            energy: -(intake.energy + exhaust.energy),
            out_intake: intake.mass.max(0.0),
            out_exhaust: exhaust.mass.max(0.0),
        }
    }
}

/// One part of a step, free of corners, as one evaluation of it gives it.
struct Part {
    state: CylinderState,
    ring: RingGas,
    heat: f64,
    wall_heat: f64,
    work: f64,
    blow_by: f64,
    blow_by_energy: f64,
    oxidised: f64,
    unburnt_exhausted: f64,
    unburnt_blown: f64,
    crevice_heat: f64,
}

/// The returned charge at the end of a part, and what of it oxidised or left
/// through the exhaust valve on the way [kg].
#[derive(Debug, Clone, Copy, Default)]
struct Pool {
    left: f64,
    oxidised: f64,
    exhausted: f64,
}

/// What drains the returned charge over a part, each as a share of it.
#[derive(Debug, Clone, Copy)]
struct Drain {
    /// Oxidation.
    oxidising: f64,
    /// The exhaust valve.
    exhausting: f64,
    /// The intake valve and the way back into the crevice.
    elsewhere: f64,
}

impl Pool {
    /// From `start`, fed `source` over the part and drained in proportion to
    /// itself. The exact solution of `dm/dt = S - k m`, so it cannot go
    /// negative however large `k`.
    fn after(start: f64, source: f64, drain: Drain) -> Self {
        let all = drain.oxidising + drain.exhausting + drain.elsewhere;
        let decay = (-all).exp();
        let mean = if all > 1e-6 {
            -(-all).exp_m1() / all
        } else {
            1.0 - 0.5 * all
        };
        let left = start * decay + source * mean;
        let gone = if all > 0.0 {
            (start + source - left) / all
        } else {
            0.0
        };
        Self {
            left,
            oxidised: gone * drain.oxidising,
            exhausted: gone * drain.exhausting,
        }
    }
}

/// The cylinder's gas at the end of a part, given what it gave the crevice.
struct Chamber {
    mass: f64,
    temperature: f64,
    burned_fraction: f64,
}

/// A cylinder of the coupled engine.
#[derive(Debug, Clone, Copy)]
pub struct GasCylinder {
    model: CylinderModel,
    /// The lobes the valves of `model` stand on, intake and exhaust.
    pub(super) on_high: [bool; 2],
    env: Environment,
    /// Crank angle by which this cylinder runs behind the crank [rad].
    offset: f64,
    state: ThermoState,
    /// The piston's crevices, and the gas in them.
    rings: PistonRings,
    ring: RingGas,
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
        let (model, rings) = chamber_of(model);
        let mut state = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
        state.cylinder.theta = wrap_cycle(-offset);
        state.cylinder.mass *=
            model.geometry.safe_volume(state.cylinder.theta) / model.geometry.safe_volume(0.0);
        let mut cylinder = Self {
            model,
            on_high: [false; 2],
            env,
            offset,
            state,
            rings,
            ring: RingGas::default(),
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

    /// The cylinder as it is solved: its compression ratio is that of the
    /// chamber alone, without the crevice volume.
    pub fn model(&self) -> &CylinderModel {
        &self.model
    }

    /// For what the control unit changes. The fuelling of a charge already
    /// trapped does not change, and neither does the gas in the crevices.
    pub fn set_model(&mut self, model: CylinderModel) {
        (self.model, self.rings) = chamber_of(model);
    }

    /// Moves each side to the lobe `switching` commands, if the crank lets
    /// its pin slide: see [`Switching::change`].
    pub fn switch_cams(&mut self, switching: &Switching) {
        let theta = self.state.cylinder.theta;
        switching.change(&mut self.model.valves, &mut self.on_high, theta);
    }

    /// Whether this cylinder's intake and exhaust stand on their high lobes.
    pub fn on_high(&self) -> [bool; 2] {
        self.on_high
    }

    /// Turns the cams by at most `most` radians towards the lobe centres of
    /// `target`: see [`cam::turn`].
    pub fn turn_cams(&mut self, target: [f64; 2], most: f64) {
        let theta = self.state.cylinder.theta;
        cam::turn(&mut self.model.valves, target, most, theta);
    }

    /// The gas in the piston's crevices.
    pub fn ring_gas(&self) -> &RingGas {
        &self.ring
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
        self.ring = RingGas::filled(
            &self.rings,
            self.model.geometry.bore,
            &self.model.gas.mixture,
            self.model.pressure(&state),
            state.cylinder.burned_fraction,
            self.model.heat.wall_temperature,
            self.env.pressure,
        );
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
        let mut ring = self.ring;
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
            let part = self.part(
                (&state, &ring),
                &start,
                (&at, &ring),
                &burn,
                omega,
                inflow,
                piece,
                time,
            );
            state.cylinder = part.state;
            ring = part.ring;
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
            self.set_state(self.state);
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
        let (mass, residual) = self.charge(state);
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

    /// Mass and burnt fraction of everything above the second ring.
    fn charge(&self, state: &ThermoState) -> (f64, f64) {
        let own = state.cylinder;
        let held = self.ring.mass();
        if held <= 0.0 {
            return (own.mass, own.burned_fraction);
        }
        let mass = own.mass + held;
        let burned = own.mass * own.burned_fraction + self.ring.burned();
        (mass, (burned / mass).clamp(0.0, 1.0))
    }

    /// The cylinder at `end` after giving the crevice `given` of its gas, or
    /// taking it back where that is negative.
    #[allow(clippy::too_many_arguments)]
    fn chamber(
        &self,
        mixture: &GasMixture,
        mass: f64,
        burned: f64,
        energy: f64,
        given: f64,
        donor: (f64, f64),
    ) -> (Chamber, f64) {
        let (temperature, x_donor) = donor;
        let enthalpy = given * mixture.enthalpy(temperature, x_donor);
        let mass = mass - given;
        let x = ((burned - given * x_donor) / mass).clamp(0.0, 1.0);
        let chamber = Chamber {
            mass,
            temperature: mixture.temperature_from_u((energy - enthalpy) / mass, x),
            burned_fraction: x,
        };
        (chamber, enthalpy)
    }

    /// Whether no fresh charge has been let in by `theta` since this one was
    /// trapped: from intake valve close to the next opening.
    fn before_intake(&self, theta: f64) -> bool {
        let intake = &self.model.valves.intake;
        let from = intake.close_angle();
        wrap_cycle(theta - from) < wrap_cycle(intake.open_angle - from)
    }

    /// The state after `angle` radians and `time` seconds from `start`, with
    /// work, burn and wall heat all read at `at`.
    #[allow(clippy::too_many_arguments)]
    fn part(
        &self,
        (from, ring_from): (&ThermoState, &RingGas),
        start: &Holdings,
        (at, ring_at): (&ThermoState, &RingGas),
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
        let mut heat = burn.heat(&from.latch, self.model.fuel_lhv, burnt);
        let work = pressure * (geometry.safe_volume(end) - geometry.safe_volume(theta));
        let wall_heat = time * wall;

        let mass = start.mass + time * inflow.mass;
        let mut released = at.cylinder.mass * (1.0 - from.latch.dilution) * burnt;
        let crevice = self.rings != PistonRings::NONE;
        if crevice && burnt > 0.0 {
            // What the Wiebe burns of the charge still unburnt, `dw / (1 - w)`,
            // the flame burns of the unburnt gas that is in the chamber now.
            let here = at.cylinder.mass * (1.0 - at.cylinder.burned_fraction);
            let consumed = here * burnt / (1.0 - ring_at.flame).max(1e-6);
            let charge = from.latch.fuel_mass * (1.0 + burn.air_fuel_ratio());
            heat *= consumed / (charge * burnt);
            released = consumed;
        }
        let held = start.burned + time * inflow.burned + released;
        let energy = start.energy + time * inflow.energy + heat - wall_heat - work;
        if !crevice {
            let x = (held / mass).clamp(0.0, 1.0);
            return Part {
                state: CylinderState {
                    theta: end,
                    temperature: mixture.temperature_from_u(energy / mass, x),
                    mass,
                    burned_fraction: x,
                },
                ring: *ring_from,
                heat,
                wall_heat,
                work,
                blow_by: 0.0,
                blow_by_energy: 0.0,
                oxidised: 0.0,
                unburnt_exhausted: 0.0,
                unburnt_blown: 0.0,
                crevice_heat: 0.0,
            };
        }

        // --- crevices and rings -----------------------------------------------
        let bore = geometry.bore;
        let wall_temperature = self.model.heat.wall_temperature;
        let crankcase = Crankcase {
            pressure: self.env.pressure,
            temperature: self.env.temperature,
        };
        let mut ring = *ring_at;
        ring.temperature = wall_temperature;
        let passed = ring.passed(
            &self.rings,
            bore,
            mixture,
            pressure,
            at.cylinder.burned_fraction,
            crankcase,
            time,
        );
        let x_top = ring_at.top_fraction(at.cylinder.burned_fraction);
        // Into the crevice goes the cylinder's gas, out of it its own.
        let donor = |given: f64| {
            if given > 0.0 {
                (at.cylinder.temperature, at.cylinder.burned_fraction)
            } else {
                (wall_temperature, x_top)
            }
        };

        // What the chamber gives the top volume so as to leave it, at the end,
        // at the chamber's own pressure. Secant, from the slope of a gas at the
        // chamber's temperature.
        let fuelled = from.latch.fuel_mass > 0.0;
        // The flame takes the same share of the returned charge as of all the
        // unburnt gas in the chamber.
        let taken_by_flame = if burnt > 0.0 {
            (burnt / (1.0 - ring_at.flame).max(1e-6)).min(1.0)
        } else {
            0.0
        };
        let pooled = (ring_from.returned - ring_at.returned * taken_by_flame).max(0.0);
        let chamber_mass = at.cylinder.mass.max(1e-12);
        let oxidising = if fuelled && ring_at.flame > 0.0 && self.before_intake(theta + 0.5 * angle)
        {
            let oxygen = mixture.oxygen_fraction(at.cylinder.burned_fraction);
            time * oxidation::decay_rate(at.cylinder.temperature, pressure, oxygen)
        } else {
            0.0
        };
        // What a kilogram of the charge releases, as in the flame [J/kg].
        let heating = if fuelled {
            burn.heat(&from.latch, self.model.fuel_lhv, 1.0)
                / (from.latch.fuel_mass * (1.0 + burn.air_fuel_ratio()))
        } else {
            0.0
        };
        let pool_of = |given: f64| {
            let back = if fuelled && given < 0.0 {
                -given * (1.0 - donor(given).1)
            } else {
                0.0
            };
            let drain = Drain {
                oxidising,
                exhausting: time * inflow.out_exhaust / chamber_mass,
                elsewhere: (time * inflow.out_intake + given.max(0.0)) / chamber_mass,
            };
            Pool::after(pooled, back, drain)
        };
        let top_volume = self.rings.top_volume(bore);
        let end_volume = geometry.safe_volume(end);
        let through = passed.top.mass;
        let short = |given: f64| {
            let burning = pool_of(given).oxidised;
            let (chamber, enthalpy) = self.chamber(
                mixture,
                mass,
                held + burning,
                energy + burning * heating,
                given,
                donor(given),
            );
            let x = chamber.burned_fraction;
            let p = chamber.mass * mixture.r(x) * chamber.temperature / end_volume;
            let (_, x_donor) = donor(given);
            let burned = ring_from.top_burned + given * x_donor - passed.top.burned;
            let top = ring_from.top_mass + given - through;
            let fraction = if top > 0.0 {
                (burned / top).clamp(0.0, 1.0)
            } else {
                x
            };
            let wanted = p * top_volume / (mixture.r(fraction) * wall_temperature);
            (top - wanted, chamber, enthalpy)
        };
        let mut given = through;
        let (mut miss, mut chamber, mut enthalpy) = short(given);
        if top_volume > 0.0 {
            let gamma = mixture.gamma(at.cylinder.temperature, at.cylinder.burned_fraction);
            let mut slope = 1.0
                + gamma * top_volume * at.cylinder.temperature / (end_volume * wall_temperature);
            for _ in 0..CREVICE_TRIES {
                if miss.abs() <= CREVICE_TOLERANCE * mass {
                    break;
                }
                let next = given - miss / slope;
                let (next_miss, next_chamber, next_enthalpy) = short(next);
                let secant = (next_miss - miss) / (next - given);
                if secant > 0.5 {
                    slope = secant;
                }
                (given, miss, chamber, enthalpy) = (next, next_miss, next_chamber, next_enthalpy);
            }
        }

        let (_, x_donor) = donor(given);
        let mut next = *ring_from;
        next.temperature = wall_temperature;
        next.top_mass = (ring_from.top_mass + given - through).max(0.0);
        next.top_burned =
            (ring_from.top_burned + given * x_donor - passed.top.burned).clamp(0.0, next.top_mass);
        next.second_mass = ring_from.second_mass + through - passed.second.mass;
        next.second_burned = (ring_from.second_burned + passed.top.burned - passed.second.burned)
            .clamp(0.0, next.second_mass.max(0.0));
        next.flame = ring_from.flame + burnt;
        let pool = pool_of(given);
        next.returned = pool
            .left
            .min(chamber.mass * (1.0 - chamber.burned_fraction))
            .max(0.0);
        // The crevices' walls take whatever the gas in them does not keep of
        // what it was brought.
        let taken = enthalpy - passed.second.enthalpy;
        let kept = next.energy(mixture) - ring_from.energy(mixture);

        Part {
            state: CylinderState {
                theta: end,
                temperature: chamber.temperature,
                mass: chamber.mass,
                burned_fraction: chamber.burned_fraction,
            },
            ring: next,
            heat: heat + pool.oxidised * heating,
            wall_heat: wall_heat + taken - kept,
            work,
            blow_by: passed.second.mass,
            blow_by_energy: passed.second.enthalpy,
            oxidised: pool.oxidised,
            unburnt_exhausted: pool.exhausted,
            unburnt_blown: if fuelled {
                passed.second.mass - passed.second.burned
            } else {
                0.0
            },
            crevice_heat: taken - kept,
        }
    }

    /// One corner-free part by the midpoint rule.
    fn midpoint(&mut self, omega: f64, inflow: Inflow, angle: f64, time: f64) {
        let from = self.state;
        let burn = self.model.combustion_of(&from.latch);
        let start = Holdings::of(&from.cylinder, burn.mixture());
        let mut first = from;
        first.cylinder.theta = wrap_cycle(from.cylinder.theta + NUDGE);
        let ring = self.ring;
        let half = self.part(
            (&from, &ring),
            &start,
            (&first, &ring),
            &burn,
            omega,
            inflow,
            0.5 * angle,
            0.5 * time,
        );
        let mut middle = from;
        middle.cylinder = half.state;
        let full = self.part(
            (&from, &ring),
            &start,
            (&middle, &half.ring),
            &burn,
            omega,
            inflow,
            angle,
            time,
        );

        self.ring = full.ring;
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
        self.tally.blow_by += full.blow_by;
        self.tally.oxidised += full.oxidised;
        self.tally.unburnt_exhausted += full.unburnt_exhausted;
        self.tally.unburnt_blown += full.unburnt_blown;
        self.tally.crevice_heat += full.crevice_heat;
        self.totals.blow_by += full.blow_by;
        self.totals.blow_by_energy += full.blow_by_energy;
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
            self.model.heat_from_products(&mut self.state.latch);
            // The charge includes what the crevices hold at this moment.
            if self.state.latch.fuel_mass > 0.0 && self.rings != PistonRings::NONE {
                let (mass, x) = self.charge(&self.state);
                self.state.latch.fuel_mass = self.model.trapped_fuel_mass(mass, x);
            }
            self.ring.flame = 0.0;
            // What is still unburnt is part of the new charge.
            self.ring.returned = 0.0;
            self.state.knock_integral = 0.0;
            let mut done = self.tally;
            done.imep = done.work / self.model.geometry.displacement();
            self.last = Some(done);
            self.closed += 1;
            self.tally = self.open_tally(&self.state);
        }
    }
}

/// The model with its crevice volume taken out of the clearance volume, and the
/// rings it then has.
fn chamber_of(mut model: CylinderModel) -> (CylinderModel, PistonRings) {
    let geometry = &mut model.geometry;
    let rings = model
        .rings
        .unwrap_or_else(|| PistonRings::for_bore(geometry.bore));
    let top = rings.top_volume(geometry.bore);
    if top > 0.0 {
        let swept = geometry.displacement();
        let clearance = swept / (geometry.compression_ratio - 1.0);
        geometry.compression_ratio = 1.0 + swept / (clearance - top).max(0.5 * clearance);
    }
    (model, rings)
}

#[cfg(test)]
mod tests;
