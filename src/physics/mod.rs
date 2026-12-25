//! Zero-dimensional engine physics.
//!
//! - [`crank`] — the speed of a crank that turns itself.
//! - [`cylinder`] — slider-crank kinematics and the `[theta, T, m, x_b]` state.
//! - [`gas_mixture`] — temperature-dependent properties of charge and products.
//! - [`intake`] — the throttle body orifice and the 0D intake plenum whose
//!   pressure is the cylinders' intake boundary condition.
//! - [`thermodynamics`] — Wiebe/Woschni/valve derivatives and the RK4 solver.
//! - [`engine_block`] — the 720-cell phase ring, firing order, friction and
//!   manifolds that turn one cylinder into a whole engine.
//! - [`gas_crew`] — the threads a gas network's substeps are shared among.
//! - [`gas_duct`] — one-dimensional compressible flow in a variable-area duct;
//!   not yet wired into the engine.
//! - [`gas_elements`] — what silencing hardware does inside those ducts.
//! - [`gas_junction`] — ducts connected to each other and stepped together.
//! - [`gas_valve`] — a valve orifice between a cylinder and a duct end.
//! - [`gas_outlet`] — fixed-rate samples from a network's uneven substeps.
//! - [`thermal`] — the lumped masses that give the block and every pipe section
//!   a temperature of their own, so the engine can be cold.
//! - [`vehicle`] — the gearbox, road load, and clutch that give the flywheel
//!   something to pull against besides its own drag curve.

pub mod burn;
pub mod cam;
pub mod compressor;
pub mod control;
pub mod crank;
pub mod cylinder;
pub mod engine_block;
pub mod gas_crew;
pub mod gas_duct;
pub mod gas_elements;
pub mod gas_engine;
pub mod gas_exhaust;
pub mod gas_intake;
pub mod gas_junction;
pub mod gas_mixture;
pub mod gas_outlet;
pub mod gas_valve;
pub mod intake;
pub mod pipework;
pub mod plumbing;
pub mod rotor;
pub mod scatter;
#[cfg(test)]
mod straight_pipe_tests;
pub mod thermal;
pub mod thermodynamics;
pub mod turbine;
pub mod vehicle;

pub use control::*;
pub use plumbing::*;
