//! The intake of a whole engine as one
//! [`GasNetwork`](super::gas_junction::GasNetwork).
//!
//! [`build`] turns an [`IntakeSystem`](super::plumbing::IntakeSystem) into
//! ducts, chambers, plates, filters and valves.

pub mod build;

#[cfg(test)]
mod tests;
