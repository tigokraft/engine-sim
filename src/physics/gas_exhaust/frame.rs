//! What the cylinder solver hands the exhaust, once per physics frame.
//!
//! The solver integrates one master cylinder, and a motored one while any
//! cylinder is disabled. Everything that reads them for the engine's cylinders is in [`ExhaustFrame::update`], so that solving every
//! cylinder replaces that function and nothing else.

use crate::physics::engine_block::{EngineBlock, PHASE_CELLS};

/// A cylinder's gas as its exhaust valve cracks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EvoState {
    /// Pressure [Pa].
    pub pressure: f64,
    /// Temperature [K].
    pub temperature: f64,
    /// Burnt-gas mass fraction [-].
    pub burned_fraction: f64,
}

/// One physics frame's worth of boundary conditions.
#[derive(Debug, Clone, PartialEq)]
pub struct ExhaustFrame {
    /// Each cylinder at its own next exhaust valve opening.
    pub evo: Vec<EvoState>,
    /// Manifold pressure each cylinder's scatter is measured from [Pa].
    pub manifold_pressure: Vec<f64>,
    /// Intake port flow over the cycle by crank cell, positive in [kg/s].
    pub intake_flow: Vec<f64>,
    /// Heat lost to the chamber walls over the cycle by crank cell [W].
    pub wall_loss: Vec<f64>,
    /// Which cylinders are disabled, and so follow the motored traces.
    pub disabled: Vec<bool>,
    /// The intake and wall-loss traces of a disabled cylinder.
    pub motored_intake_flow: Vec<f64>,
    pub motored_wall_loss: Vec<f64>,
    /// Temperature of the gas the intake valve passes [K].
    pub intake_temperature: f64,
    /// Wall temperature of each cylinder's primary [K].
    pub primary_wall: Vec<f64>,
    /// Wall temperature of the tailpipe [K].
    pub tail_wall: f64,
    /// Mean exhaust mass flow of the whole engine [kg/s].
    pub mass_flow: f64,
}

impl ExhaustFrame {
    /// A frame sized for `block` and read from it.
    pub fn new(block: &EngineBlock) -> Self {
        let n = block.firing.len();
        let mut frame = Self {
            evo: vec![
                EvoState {
                    pressure: block.environment.pressure,
                    temperature: block.environment.temperature,
                    burned_fraction: 0.0,
                };
                n
            ],
            manifold_pressure: vec![block.environment.pressure; n],
            intake_flow: vec![0.0; PHASE_CELLS],
            wall_loss: vec![0.0; PHASE_CELLS],
            disabled: vec![false; n],
            motored_intake_flow: vec![0.0; PHASE_CELLS],
            motored_wall_loss: vec![0.0; PHASE_CELLS],
            intake_temperature: block.environment.temperature,
            primary_wall: vec![850.0; n],
            tail_wall: 600.0,
            mass_flow: 0.0,
        };
        frame.update(block);
        frame
    }

    /// Reads the block again. Allocates nothing.
    pub fn update(&mut self, block: &EngineBlock) {
        // Each cylinder's cycle at its EVO, firing or motored, at the pressure
        // the block says that cylinder has: its scatter and any override.
        let open = block.model.valves.exhaust.open_angle;
        let banks = block.exhaust_banks.len().max(1);
        for (i, evo) in self.evo.iter_mut().enumerate() {
            let at_evo = block.ring_of(i).sample(open);
            self.disabled[i] = !block.is_cylinder_live(i);
            if self.disabled[i] {
                for (cell, sample) in block.ring_of(i).cells().iter().enumerate() {
                    self.motored_intake_flow[cell] = sample.intake_flow;
                    self.motored_wall_loss[cell] = sample.wall_loss;
                }
            }
            *evo = EvoState {
                pressure: block.cylinder_evo_pressure(i),
                temperature: at_evo.temperature,
                burned_fraction: at_evo.burned_fraction,
            };
        }
        for (i, (pressure, cylinder)) in self
            .manifold_pressure
            .iter_mut()
            .zip(&block.firing.cylinders)
            .enumerate()
        {
            *pressure = block
                .exhaust_banks
                .get(cylinder.bank as usize % banks)
                .map_or(block.environment.pressure, |b| b.port_pressure());
            if let Some(section) = block.thermal.exhaust.primaries.get(i) {
                self.primary_wall[i] = section.wall.temperature;
            }
        }
        for (cell, sample) in block.ring.cells().iter().enumerate().take(PHASE_CELLS) {
            self.intake_flow[cell] = sample.intake_flow;
            self.wall_loss[cell] = sample.wall_loss;
        }
        self.intake_temperature = block.intake.temperature;
        self.tail_wall = block.thermal.exhaust.tailpipe.wall.temperature;
        self.mass_flow = block
            .cylinder_mean(|ring| ring.cycle_mean(|s| -s.exhaust_flow))
            .max(0.0)
            * block.firing.len() as f64;
    }
}
