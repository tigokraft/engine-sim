//! The exhaust of a whole engine as one [`GasNetwork`](super::gas_junction::GasNetwork),
//! with every cylinder its own gas reservoir while its exhaust valve is open.
//!
//! [`build`] turns an [`ExhaustSystem`](super::plumbing::ExhaustSystem) into
//! ducts, joints, junctions and valves. [`GasExhaust`] turns the crank and
//! runs them: each cylinder starts at EVO from the state the cylinder solver
//! gives ([`frame`]), its volume follows the slider-crank, its valve area the
//! cam at the exact crank angle, and it loses exactly what the network says
//! crossed its valve. What leaves each mouth comes out at a fixed sample rate
//! whatever steps the gas needed.

use std::collections::VecDeque;

use crate::audio::filters::Noise;
use crate::physics::cylinder::{wrap_cycle, CylinderGeometry, CYCLE_ANGLE};
use crate::physics::engine_block::{EngineBlock, PHASE_CELLS};
use crate::physics::gas_duct::{DuctError, End, Gas, Wall};
use crate::physics::gas_outlet::OutletResampler;
use crate::physics::gas_valve::{ValveCylinder, ValveFlow};
use crate::physics::thermal::{gas_film_coefficient, EXHAUST_VISCOSITY};
use crate::physics::thermodynamics::ValveEvent;

pub mod build;
pub mod frame;

use build::{Ambient, ExhaustDucts, Grid, Station};
use frame::ExhaustFrame;

#[cfg(test)]
mod tests;

/// Widest cycle-to-cycle excursion of a blowdown, as a fraction of nominal [-].
const MAX_EXCURSION: f64 = 0.75;

/// One cylinder's gas while its exhaust valve is open.
#[derive(Debug, Clone, Copy, Default)]
struct Reservoir {
    /// Where its cycle starts in the master's [rad].
    offset: f64,
    open: bool,
    /// Held over from the last time the valve was open [kg, J, kg].
    mass: f64,
    energy: f64,
    burned: f64,
    /// Cycle angle and volume the state above belongs to [rad, m^3].
    angle: f64,
    volume: f64,
    /// Mass at EVO and mass that has left through the valve since [kg].
    at_opening: f64,
    out: f64,
    cycle: Option<CycleRecord>,
}

/// What one exhaust event moved, for comparison with the cylinder solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleRecord {
    /// Mass in the cylinder at EVO [kg].
    pub at_opening: f64,
    /// Mass in the cylinder when the valve shut [kg].
    pub at_closing: f64,
    /// Net mass that left through the exhaust valve [kg].
    pub expelled: f64,
}

/// The gas at a mouth, as the radiation from it needs it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MouthGas {
    /// [kg/m^3].
    pub density: f64,
    /// [m/s].
    pub sound_speed: f64,
}

/// The exhaust of one engine, run at audio rate.
#[derive(Debug, Clone)]
pub struct GasExhaust {
    ducts: ExhaustDucts,
    gas: Gas,
    geometry: CylinderGeometry,
    valve: ValveEvent,
    frame: ExhaustFrame,
    cylinders: Vec<Reservoir>,
    /// Master crank angle [rad], cycle coordinates.
    crank: f64,
    /// Crank speed [rad/s].
    omega: f64,
    /// Last substep taken [s].
    last: f64,
    time: f64,
    /// Cycle-to-cycle standard deviation of the blowdown [-].
    variation: f64,
    noise: Noise,
    outlets: Vec<OutletResampler>,
    queues: Vec<VecDeque<f64>>,
}

impl GasExhaust {
    /// The exhaust of `block`, at rest at ambient pressure and wall
    /// temperature, with the crank where the master's exhaust valve opens.
    pub fn new(block: &EngineBlock, sample_rate: f64, grid: Grid, open_cutout: bool) -> Self {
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
        let ducts = build::build(&block.exhaust, &banks, gas, ambient, grid, open_cutout);
        let crank = block.model.valves.exhaust.open_angle;
        let cylinders = block
            .firing
            .cylinders
            .iter()
            .map(|c| Reservoir {
                offset: c.firing_offset,
                ..Reservoir::default()
            })
            .collect();
        let outlets = vec![OutletResampler::new(sample_rate); ducts.tailpipes.len()];
        let queues = vec![VecDeque::with_capacity(64); ducts.tailpipes.len()];
        let mut exhaust = Self {
            ducts,
            gas,
            geometry: block.model.geometry,
            valve: block.model.valves.exhaust,
            frame: ExhaustFrame::new(block),
            cylinders,
            crank,
            omega: 0.0,
            last: 0.0,
            time: 0.0,
            variation: 0.0,
            noise: Noise::default(),
            outlets,
            queues,
        };
        exhaust.set_walls();
        exhaust
    }

    /// Takes the block's state as it now stands.
    pub fn update(&mut self, block: &EngineBlock) {
        self.frame.update(block);
        self.set_walls();
    }

    /// Takes a frame made elsewhere.
    pub fn set_frame(&mut self, frame: &ExhaustFrame) {
        self.frame.clone_from(frame);
        self.set_walls();
    }

    /// Crank speed in four-stroke cycles per second.
    pub fn set_cycle_hz(&mut self, cycle_hz: f64) {
        self.omega = cycle_hz.max(0.0) * CYCLE_ANGLE;
    }

    /// Standard deviation of the cycle-to-cycle scatter in blowdown pressure.
    pub fn set_variation(&mut self, sigma: f64) {
        self.variation = sigma.max(0.0);
    }

    /// Number of tailpipes.
    pub fn mouths(&self) -> usize {
        self.ducts.tailpipes.len()
    }

    /// Area of each mouth [m^2].
    pub fn mouth_area(&self, bank: usize) -> f64 {
        let duct = self.ducts.network.duct(self.ducts.tailpipes[bank]);
        duct.cell_area(duct.cells() - 1)
    }

    /// The gas on a mouth's face.
    pub fn mouth_gas(&self, bank: usize) -> MouthGas {
        let duct = self.ducts.network.duct(self.ducts.tailpipes[bank]);
        let w = duct.end_state(End::Right);
        MouthGas {
            density: w.density,
            sound_speed: self.gas.sound_speed(&w),
        }
    }

    /// What the last exhaust event of a cylinder moved, once one has finished.
    pub fn cycle_record(&self, cylinder: usize) -> Option<CycleRecord> {
        self.cylinders[cylinder].cycle
    }

    /// Seconds of gas solved so far.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Runs the gas until the next output sample is complete and writes each
    /// mouth's mass flow into `mass_flow` [kg/s], positive outward.
    pub fn next_sample(&mut self, mass_flow: &mut [f64]) -> Result<(), DuctError> {
        while self.queues.iter().any(VecDeque::is_empty) {
            self.substep()?;
        }
        for (out, queue) in mass_flow.iter_mut().zip(&mut self.queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
        Ok(())
    }

    fn set_walls(&mut self) {
        let flow = self.frame.mass_flow;
        let banks = self.ducts.tailpipes.len() as f64;
        let n = self.cylinders.len().max(1) as f64;
        let warm = self.frame.primary_wall.iter().sum::<f64>() / n;
        for info in &self.ducts.ducts {
            let (flow, temperature) = match info.station {
                Station::Primary(i) => (flow / n, self.frame.primary_wall[i]),
                Station::Collector => (flow / banks, 0.5 * (warm + self.frame.tail_wall)),
                Station::Tail => (flow / banks, self.frame.tail_wall),
            };
            let d = info.diameter;
            let reynolds = 4.0 * flow / (std::f64::consts::PI * d * EXHAUST_VISCOSITY);
            // Laminar below the transition, Blasius above it.
            let friction_factor = if reynolds < 2_300.0 {
                64.0 / reynolds.max(640.0)
            } else {
                0.316 * reynolds.powf(-0.25)
            };
            self.ducts.network.duct_mut(info.duct).set_wall(Wall {
                friction_factor,
                heat_transfer_coefficient: gas_film_coefficient(flow, d),
                temperature,
            });
        }
    }

    /// Loads a cylinder whose valve has just opened.
    fn open(&mut self, i: usize, angle: f64) {
        let evo = self.frame.evo[i];
        let mut pressure = evo.pressure;
        if self.variation > 0.0 {
            let draw = f64::from(self.noise.next_gaussian());
            let scale =
                (1.0 + self.variation * draw).clamp(1.0 - MAX_EXCURSION, 1.0 + MAX_EXCURSION);
            let manifold = self.frame.manifold_pressure[i];
            pressure = manifold + (pressure - manifold) * scale;
        }
        let y = evo.burned_fraction.clamp(0.0, 1.0);
        let at_evo = self.geometry.safe_volume(self.valve.open_angle);
        let mass = pressure * at_evo / (self.gas.r(y) * evo.temperature);
        let c = &mut self.cylinders[i];
        c.open = true;
        c.mass = mass;
        c.energy = mass * self.gas.internal_energy(evo.temperature, y);
        c.burned = mass * y;
        c.angle = angle;
        c.volume = at_evo;
        c.at_opening = mass;
        c.out = 0.0;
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

    /// One lockstep substep of the whole exhaust.
    fn substep(&mut self) -> Result<(), DuctError> {
        // The valves are set for the middle of the substep about to be taken,
        // its length guessed from the last one.
        let ahead = 0.5 * self.omega * self.last;
        for i in 0..self.cylinders.len() {
            let angle = wrap_cycle(self.crank - self.cylinders[i].offset);
            let area = self.valve.effective_area(angle + ahead);
            if area > 0.0 && !self.cylinders[i].open {
                self.open(i, angle);
            } else if area <= 0.0 && self.cylinders[i].open {
                let c = &mut self.cylinders[i];
                c.open = false;
                c.cycle = Some(CycleRecord {
                    at_opening: c.at_opening,
                    at_closing: c.mass,
                    expelled: c.out,
                });
            }
            let valve = self.ducts.valves[i];
            if self.cylinders[i].open {
                let state = self.state(&self.cylinders[i]);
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
                self.exchange(i, flow, h);
            }
        }

        for (bank, &tail) in self.ducts.tailpipes.iter().enumerate() {
            let mass = self.ducts.network.end_flux((tail, End::Right)).mass;
            let queue = &mut self.queues[bank];
            self.outlets[bank].push(h, mass, |x| queue.push_back(x));
        }
        Ok(())
    }

    /// Moves an open cylinder through `h` seconds: what its exhaust valve
    /// passed, what its intake valve did during the overlap, its walls and its
    /// piston.
    fn exchange(&mut self, i: usize, exhaust: ValveFlow, h: f64) {
        let c = self.cylinders[i];
        let state = self.state(&c);
        let angle = wrap_cycle(self.crank - c.offset);
        let cell = ((angle / CYCLE_ANGLE * PHASE_CELLS as f64) as usize).min(PHASE_CELLS - 1);
        let intake = self.frame.intake_flow[cell] * h;
        let volume = self.geometry.safe_volume(angle);

        let mut mass = c.mass - exhaust.mass * h + intake;
        let mut energy = c.energy
            - exhaust.energy * h
            - self.frame.wall_loss[cell] * h
            - state.pressure * (volume - c.volume);
        let mut burned = c.burned - exhaust.burned * h;
        if intake >= 0.0 {
            energy += intake * self.gas.enthalpy(self.frame.intake_temperature, 0.0);
        } else {
            energy += intake * self.gas.enthalpy(state.temperature, state.burned_fraction);
            burned += intake * state.burned_fraction;
        }
        // A cylinder cannot be emptied: these only guard the arithmetic.
        mass = mass.max(1e-9);
        burned = burned.clamp(0.0, mass);
        energy = energy.max(mass * self.gas.internal_energy(200.0, burned / mass));

        let c = &mut self.cylinders[i];
        c.mass = mass;
        c.energy = energy;
        c.burned = burned;
        c.angle = angle;
        c.volume = volume;
        c.out += exhaust.mass * h;
    }
}
