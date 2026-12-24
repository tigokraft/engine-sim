//! The exhaust of a whole engine as one [`GasNetwork`](super::gas_junction::GasNetwork).
//!
//! [`build`] turns an [`ExhaustSystem`](super::plumbing::ExhaustSystem) into
//! ducts, joints, junctions and valves.

pub mod build;

#[cfg(test)]
mod tests;
