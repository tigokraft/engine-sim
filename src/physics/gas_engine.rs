//! The coupled engine: every cylinder its own gas state, both valves on the
//! solved intake and exhaust, one crank clock.
//!
//! Only the cylinder is here so far, with its valve flows given from outside.
//! It has **no caller yet**: stepping it together with the gas networks is the
//! next slice.

pub mod cylinder;
