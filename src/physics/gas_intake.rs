//! The intake of a whole engine as one
//! [`GasNetwork`](super::gas_junction::GasNetwork), with every cylinder its own
//! gas reservoir while its intake valve is open.
//!
//! [`build`] turns an [`IntakeSystem`](super::plumbing::IntakeSystem) into
//! ducts, chambers, plates, filters and valves. [`GasIntake`] turns the crank
//! and runs them: each cylinder starts at IVO from the state the cylinder
//! solver gives, its volume follows the slider-crank, its valve area the cam at
//! the exact crank angle, and it gains exactly what the network says came
//! through its valve. What the exhaust valve does meanwhile, and the heat the
//! walls take, are read from the block's ring. Gas pushed back up the runner
//! takes the cylinder's burnt fraction with it.
//!
//! The coupling is one way: nothing here reaches back into the block, so the
//! block's torque and fuelling still come from its own lumped plenum.

use std::collections::VecDeque;

use crate::physics::cylinder::{wrap_cycle, CylinderGeometry, CYCLE_ANGLE};
use crate::physics::engine_block::{EngineBlock, PHASE_CELLS};
use crate::physics::gas_duct::{DuctError, End, Gas, Wall};
use crate::physics::gas_outlet::OutletResampler;
use crate::physics::gas_valve::{ValveCylinder, ValveFlow};
use crate::physics::pipework::build::{Ambient, Grid};
use crate::physics::thermal::gas_film_coefficient;
use crate::physics::thermodynamics::ValveEvent;

pub mod build;
pub mod ducts;
pub mod layout;

pub use crate::physics::gas_exhaust::MouthGas;
use ducts::IntakeDucts;

#[cfg(test)]
mod tests;

/// Viscosity of the intake's air [Pa s].
const AIR_VISCOSITY: f64 = 1.85e-5;

/// What the cylinder solver hands the intake, once per physics frame.
#[derive(Debug, Clone, PartialEq)]
pub struct IntakeFrame {
    /// Every cylinder's gas as its intake valve cracks: pressure [Pa],
    /// temperature [K] and burnt fraction [-].
    pub opening: ValveCylinder,
    /// Exhaust port flow over the cycle by crank cell, positive into the
    /// cylinder [kg/s].
    pub exhaust_flow: Vec<f64>,
    /// Heat lost to the chamber walls over the cycle by crank cell [W].
    pub wall_loss: Vec<f64>,
    /// Temperature of the gas each cylinder's exhaust port holds [K].
    pub exhaust_temperature: Vec<f64>,
    /// Effective area of all the throttle plates together, idle valve included
    /// [m^2].
    pub throttle_area: f64,
    /// Compressor outlet pressure [Pa] and temperature [K], if boosted.
    pub supply: Option<(f64, f64)>,
    /// Mean intake mass flow of the whole engine [kg/s].
    pub mass_flow: f64,
}

impl IntakeFrame {
    /// A frame sized for `block` and read from it.
    pub fn new(block: &EngineBlock) -> Self {
        let mut frame = Self {
            opening: ValveCylinder {
                pressure: block.environment.pressure,
                temperature: block.environment.temperature,
                burned_fraction: 0.0,
            },
            exhaust_flow: vec![0.0; PHASE_CELLS],
            wall_loss: vec![0.0; PHASE_CELLS],
            exhaust_temperature: vec![block.environment.temperature; block.firing.len()],
            throttle_area: 0.0,
            supply: None,
            mass_flow: 0.0,
        };
        frame.update(block);
        frame
    }

    /// Reads the block again. Allocates nothing.
    pub fn update(&mut self, block: &EngineBlock) {
        let at_opening = block.ring.sample(block.model.valves.intake.open_angle);
        self.opening = ValveCylinder {
            pressure: at_opening.pressure,
            temperature: at_opening.temperature,
            burned_fraction: at_opening.burned_fraction.clamp(0.0, 1.0),
        };
        for (cell, sample) in block.ring.cells().iter().enumerate().take(PHASE_CELLS) {
            self.exhaust_flow[cell] = sample.exhaust_flow;
            self.wall_loss[cell] = sample.wall_loss;
        }
        let banks = block.exhaust_banks.len().max(1);
        for (t, cylinder) in self
            .exhaust_temperature
            .iter_mut()
            .zip(&block.firing.cylinders)
        {
            *t = block
                .exhaust_banks
                .get(cylinder.bank as usize % banks)
                .map_or(block.environment.temperature, |b| b.plenum.temperature);
        }
        self.throttle_area = block.intake.throttle.effective_area(block.throttle);
        // Several compressors feed one pipe: weighted by what each moves, as
        // the block does.
        let units = &block.forced_induction;
        let total: f64 = units.iter().map(|u| u.hardware.last_mass_flow()).sum();
        self.supply = (!units.is_empty()).then(|| {
            units.iter().fold((0.0, 0.0), |(p, t), u| {
                let weight = if total > 1e-9 {
                    u.hardware.last_mass_flow() / total
                } else {
                    1.0 / units.len() as f64
                };
                let state = u.hardware.upstream_port_state();
                (p + weight * state.pressure, t + weight * state.temperature)
            })
        });
        self.mass_flow =
            block.ring.cycle_mean(|s| s.intake_flow).max(0.0) * block.firing.len() as f64;
    }
}

/// One cylinder's gas while its intake valve is open.
#[derive(Debug, Clone, Copy, Default)]
struct Reservoir {
    /// Where its cycle starts in the master's [rad].
    offset: f64,
    open: bool,
    /// Held over from the last time the valve was open [kg, J, kg].
    mass: f64,
    energy: f64,
    burned: f64,
    /// Volume the state above belongs to [m^3].
    volume: f64,
    /// Mass at IVO and mass that has come through the valve since [kg].
    at_opening: f64,
    drawn: f64,
    cycle: Option<CycleRecord>,
}

/// What one intake event moved, for comparison with the cylinder solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleRecord {
    /// Mass in the cylinder at IVO [kg].
    pub at_opening: f64,
    /// Mass in the cylinder when the valve shut [kg].
    pub at_closing: f64,
    /// Net mass that came through the intake valve [kg].
    pub drawn: f64,
}

/// Plates, supply and walls, from the frame.
pub(crate) fn apply_frame(ducts: &mut IntakeDucts, frame: &IntakeFrame) {
    let plates = ducts.throttles.len().max(1) as f64;
    ducts.set_throttle(frame.throttle_area / plates);
    if let Some((pressure, temperature)) = frame.supply {
        ducts.set_supply(pressure, temperature);
    }
    for info in &ducts.ducts {
        let flow = frame.mass_flow * info.share;
        let d = info.diameter;
        let reynolds = 4.0 * flow / (std::f64::consts::PI * d * AIR_VISCOSITY);
        // Laminar below the transition, Blasius above it.
        let friction_factor = if reynolds < 2_300.0 {
            64.0 / reynolds.max(640.0)
        } else {
            0.316 * reynolds.powf(-0.25)
        };
        ducts.network.duct_mut(info.duct).set_wall(Wall {
            friction_factor,
            heat_transfer_coefficient: gas_film_coefficient(flow, d),
            temperature: info.wall_temperature,
        });
    }
}

/// The intake of one engine, run at audio rate.
#[derive(Debug, Clone)]
pub struct GasIntake {
    ducts: IntakeDucts,
    gas: Gas,
    geometry: CylinderGeometry,
    valve: ValveEvent,
    frame: IntakeFrame,
    cylinders: Vec<Reservoir>,
    /// Master crank angle [rad], cycle coordinates.
    crank: f64,
    /// Crank speed [rad/s].
    omega: f64,
    /// Last substep taken [s].
    last: f64,
    time: f64,
    /// Seconds between output samples, and where the last one asked for ends.
    period: f64,
    clock: f64,
    /// Mass in through the mouths, or from the supply, and into the cylinders
    /// since the start [kg].
    taken: f64,
    delivered: f64,
    outlets: Vec<OutletResampler>,
    queues: Vec<VecDeque<f64>>,
    /// The same for the volume each mouth passes, and the latest sample of it.
    volume_outlets: Vec<OutletResampler>,
    volume_queues: Vec<VecDeque<f64>>,
    volume: Vec<f64>,
}

impl GasIntake {
    /// The intake of `block`, at rest at ambient, with the master crank at
    /// zero.
    pub fn new(block: &EngineBlock, sample_rate: f64, grid: Grid) -> Self {
        let gas = Gas::from(block.model.gas.mixture);
        let ambient = Ambient {
            pressure: block.environment.pressure,
            temperature: block.environment.temperature,
        };
        let ducts = layout::build(
            &block.intake_system,
            &block.firing,
            block.bore_spacing,
            gas,
            ambient,
            grid,
            !block.forced_induction.is_empty(),
        )
        .expect("from_toml's check_pipes refuses an intake whose layout does not check");
        let cylinders = block
            .firing
            .cylinders
            .iter()
            .map(|c| Reservoir {
                offset: c.firing_offset,
                ..Reservoir::default()
            })
            .collect();
        let mouths = ducts.mouths.len();
        let outlets = vec![OutletResampler::new(sample_rate); mouths];
        let mut intake = Self {
            ducts,
            gas,
            geometry: block.model.geometry,
            valve: block.model.valves.intake,
            frame: IntakeFrame::new(block),
            cylinders,
            crank: 0.0,
            omega: 0.0,
            last: 0.0,
            time: 0.0,
            period: 1.0 / sample_rate,
            clock: 0.0,
            taken: 0.0,
            delivered: 0.0,
            volume_outlets: outlets.clone(),
            volume_queues: vec![VecDeque::with_capacity(64); mouths],
            volume: vec![0.0; mouths],
            queues: vec![VecDeque::with_capacity(64); mouths],
            outlets,
        };
        apply_frame(&mut intake.ducts, &intake.frame);
        intake
    }

    /// Takes the block's state as it now stands.
    pub fn update(&mut self, block: &EngineBlock) {
        // Where the cam now has it.
        self.valve = block.model.valves.intake;
        self.frame.update(block);
        apply_frame(&mut self.ducts, &self.frame);
    }

    /// Crank speed in four-stroke cycles per second.
    pub fn set_cycle_hz(&mut self, cycle_hz: f64) {
        self.omega = cycle_hz.max(0.0) * CYCLE_ANGLE;
    }

    /// Solves on `threads` threads; see
    /// [`GasNetwork::set_threads`](super::gas_junction::GasNetwork::set_threads).
    pub fn set_threads(&mut self, threads: usize) {
        self.ducts.network.set_threads(threads);
    }

    /// Number of mouths: see [`IntakeDucts::mouths`].
    pub fn mouths(&self) -> usize {
        self.ducts.mouths.len()
    }

    /// Area of a mouth [m^2].
    pub fn mouth_area(&self, mouth: usize) -> f64 {
        let duct = self.ducts.network.duct(self.ducts.mouths[mouth]);
        duct.cell_area(duct.cells() - 1)
    }

    /// The gas at a mouth's lip, as its load has it.
    pub fn mouth_gas(&self, mouth: usize) -> MouthGas {
        self.ducts
            .network
            .duct(self.ducts.mouths[mouth])
            .lip_gas(End::Right)
    }

    /// Pressure in the plenum, or in the airbox at the place nearest its inlet,
    /// if the runners have either [Pa].
    pub fn chamber_pressure(&self) -> Option<f64> {
        let chamber = self.ducts.chamber?;
        Some(self.ducts.network.junction_state(chamber).pressure)
    }

    /// Pressure in a cylinder's runner at its valve [Pa].
    pub fn port_pressure(&self, cylinder: usize) -> f64 {
        let duct = self.ducts.network.duct(self.ducts.runners[cylinder]);
        duct.cell(0).pressure
    }

    /// What the last intake event of a cylinder moved, once one has finished.
    pub fn cycle_record(&self, cylinder: usize) -> Option<CycleRecord> {
        self.cylinders[cylinder].cycle
    }

    /// Mass that has come in from outside and mass that has gone into the
    /// cylinders since the start [kg].
    pub fn tallies(&self) -> (f64, f64) {
        (self.taken, self.delivered)
    }

    /// Seconds of gas solved so far.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Volume each second through a mouth over the sample [`Self::next_sample`]
    /// last wrote [m^3/s], positive outward.
    pub fn volume_flow(&self, mouth: usize) -> f64 {
        self.volume[mouth]
    }

    /// Runs the gas until the next output sample is complete and writes each
    /// mouth's mass flow into `mass_flow` [kg/s], positive outward.
    pub fn next_sample(&mut self, mass_flow: &mut [f64]) -> Result<(), DuctError> {
        self.clock += self.period;
        if self.queues.is_empty() {
            while self.time < self.clock {
                self.substep()?;
            }
        }
        while self.queues.iter().any(VecDeque::is_empty) {
            self.substep()?;
        }
        for (out, queue) in mass_flow.iter_mut().zip(&mut self.queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
        for (out, queue) in self.volume.iter_mut().zip(&mut self.volume_queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
        Ok(())
    }

    /// Loads a cylinder whose valve has just opened.
    fn open(&mut self, i: usize) {
        let ivo = self.frame.opening;
        let y = ivo.burned_fraction;
        let volume = self.geometry.safe_volume(self.valve.open_angle);
        let mass = ivo.pressure * volume / (self.gas.r(y) * ivo.temperature);
        let c = &mut self.cylinders[i];
        c.open = true;
        c.mass = mass;
        c.energy = mass * self.gas.internal_energy(ivo.temperature, y);
        c.burned = mass * y;
        c.volume = volume;
        c.at_opening = mass;
        c.drawn = 0.0;
    }

    fn state(&self, c: &Reservoir) -> ValveCylinder {
        let y = (c.burned / c.mass).clamp(0.0, 1.0);
        let temperature = self.gas.temperature_from_u(c.energy / c.mass, y);
        ValveCylinder {
            pressure: c.mass * self.gas.r(y) * temperature / c.volume,
            temperature,
            burned_fraction: y,
        }
    }

    /// Cylinder `i` in the middle of a substep, `h` seconds on and at cycle
    /// angle `at`, moved there by `flow` through its valve. Left at the start
    /// of the substep it would lag the pipe by half of one, and an open valve
    /// would feed the waves instead of only passing them.
    fn halfway(&self, i: usize, flow: ValveFlow, h: f64, at: f64) -> ValveCylinder {
        let now = self.state(&self.cylinders[i]);
        let half = self.moved(i, &now, flow, h, at, at);
        let burned = (half.burned / half.mass).clamp(0.0, 1.0);
        if half.mass > 0.0 && half.energy > half.mass * self.gas.internal_energy(200.0, burned) {
            self.state(&half)
        } else {
            now
        }
    }

    /// One lockstep substep of the whole intake.
    fn substep(&mut self) -> Result<(), DuctError> {
        // The valves are set for the middle of the substep about to be taken,
        // its length guessed from the last one.
        let ahead = 0.5 * self.omega * self.last;
        for i in 0..self.cylinders.len() {
            let angle = wrap_cycle(self.crank - self.cylinders[i].offset);
            let area = self.valve.effective_area(angle + ahead);
            if area > 0.0 && !self.cylinders[i].open {
                self.open(i);
            } else if area <= 0.0 && self.cylinders[i].open {
                let c = &mut self.cylinders[i];
                c.open = false;
                c.cycle = Some(CycleRecord {
                    at_opening: c.at_opening,
                    at_closing: c.mass,
                    drawn: c.drawn,
                });
            }
            let valve = self.ducts.valves[i];
            if self.cylinders[i].open {
                // The duct's faces are half a substep on, and so must the
                // cylinder be, moved by what its valve last passed.
                let flow = self.ducts.network.valve_flow(valve);
                let ahead = wrap_cycle(angle + ahead);
                let state = self.halfway(i, flow, 0.5 * self.last, ahead);
                self.ducts.network.set_cylinder(valve, state);
            }
            self.ducts.network.set_valve_area(valve, area);
        }

        let h = self.ducts.network.advance(f64::INFINITY)?;
        self.last = h;
        self.time += h;
        self.crank = wrap_cycle(self.crank + self.omega * h);

        for i in 0..self.cylinders.len() {
            if self.cylinders[i].open {
                let flow = self.ducts.network.valve_flow(self.ducts.valves[i]);
                self.delivered -= flow.mass * h;
                self.exchange(i, flow, h);
            }
        }

        if let Some(supply) = self.ducts.supply {
            self.taken -= self.ducts.network.end_flux((supply, End::Right)).mass * h;
        }
        for (m, &duct) in self.ducts.mouths.iter().enumerate() {
            let mass = self.ducts.network.end_flux((duct, End::Right)).mass;
            self.taken -= mass * h;
            // By the face's own density, as at the exhaust's mouths.
            let face = self.ducts.network.duct(duct).end_state(End::Right);
            let volume = mass / face.density;
            let queue = &mut self.queues[m];
            self.outlets[m].push(h, mass, |x| queue.push_back(x));
            let queue = &mut self.volume_queues[m];
            self.volume_outlets[m].push(h, volume, |x| queue.push_back(x));
        }
        Ok(())
    }

    /// Cylinder `i` after `h` seconds: what its intake valve passed, what its
    /// exhaust valve did during the overlap, its walls and its piston, which
    /// ends at cycle angle `to`. The piston works against, and gas pushed back
    /// leaves as, `middle`: the state half way, which makes the step second
    /// order. The tables are read at `at`, the angle there.
    fn moved(
        &self,
        i: usize,
        middle: &ValveCylinder,
        intake: ValveFlow,
        h: f64,
        at: f64,
        to: f64,
    ) -> Reservoir {
        let c = self.cylinders[i];
        let cell = ((at / CYCLE_ANGLE * PHASE_CELLS as f64) as usize).min(PHASE_CELLS - 1);
        let exhaust = self.frame.exhaust_flow[cell] * h;
        let volume = self.geometry.safe_volume(to);

        // `ValveFlow` is positive out of the cylinder.
        let mass = c.mass - intake.mass * h + exhaust;
        let mut energy = c.energy
            - intake.energy * h
            - self.frame.wall_loss[cell] * h
            - middle.pressure * (volume - c.volume);
        let mut burned = c.burned - intake.burned * h;
        if exhaust >= 0.0 {
            energy += exhaust * self.gas.enthalpy(self.frame.exhaust_temperature[i], 1.0);
            burned += exhaust;
        } else {
            energy += exhaust
                * self
                    .gas
                    .enthalpy(middle.temperature, middle.burned_fraction);
            burned += exhaust * middle.burned_fraction;
        }
        Reservoir {
            mass,
            energy,
            burned,
            volume,
            drawn: c.drawn - intake.mass * h,
            ..c
        }
    }

    /// Takes an open cylinder through the substep just taken, with exactly
    /// what its valve passed in it.
    fn exchange(&mut self, i: usize, intake: ValveFlow, h: f64) {
        let angle = wrap_cycle(self.crank - self.cylinders[i].offset);
        let at = wrap_cycle(angle - 0.5 * self.omega * h);
        let middle = self.halfway(i, intake, 0.5 * h, at);
        let mut c = self.moved(i, &middle, intake, h, at, angle);
        // A cylinder cannot be emptied: these only guard the arithmetic.
        c.mass = c.mass.max(1e-9);
        c.burned = c.burned.clamp(0.0, c.mass);
        let least = c.mass * self.gas.internal_energy(200.0, c.burned / c.mass);
        c.energy = c.energy.max(least);
        self.cylinders[i] = c;
    }
}
