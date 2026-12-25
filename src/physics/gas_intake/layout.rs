//! An [`IntakeSystem`] written out as a [`Layout`], and the built layout as the
//! [`IntakeDucts`] the rest of the intake uses.
//!
//! It must build the very network [`build::build`](super::build::build)
//! builds, so it follows that function step by step, with a layout where it has
//! a network; what is fitted where is described there. The old habits below
//! belong here, none in [`pipework`](crate::physics::pipework).
//!
//! # From the old calls to the layout
//!
//! See [`pipework::build`](crate::physics::pipework::build) for the order a
//! layout is built in.
//!
//! - `duct(length, area, ..)` is a pipe, in the order the ducts are made, and
//!   always a [`Profile::Taper`] with both areas `area`: the old intake reads a
//!   section's `length`, `area` and wall temperature and ignores its shape. Its
//!   fill is `{ temperature: ambient.temperature, burnt: 0.0 }`. Its wall is
//!   `None`: the old builder reads no section's wall, and [`Built`] does not
//!   carry it.
//! - A duct's left end is its `a`, towards the valves.
//! - `join(a, b)` is a join in the same order, `a` first: a filter box's and
//!   inlet's own joins come before the join of what leads to them.
//! - `add_junction(volume, ports)` is a chamber with as many ports, port `k`
//!   joined to the `k`th end; chambers are added in the order the junctions are
//!   made, so an airbox's from the far end to the inlet.
//! - `add_restriction(a, b)` is a restriction with `a` on its `a`, added in the
//!   order made: the runners' plates, then the filter. A plate is
//!   [`Control::Throttle`] with no resistance, its area `pi bore^2 / 4` of the
//!   throttle's bore, not the runner's: each individual body's too. A filter is `Fixed(1.0)` at its box's
//!   area with resistance `FILTER_MEDIUM_RAYLS / (FILTER_PLEAT_RATIO * area)`;
//!   the box is the filter box where it and its tube are fitted, else the
//!   airbox. A restriction the old code never sets has resistance 0.
//! - `open(duct, flanged)` is a radiating mouth on the right end, flanged as
//!   `trumpet_flanged`, entry loss [`FLARED_ENTRY_LOSS`] if flanged else
//!   [`PLAIN_ENTRY_LOSS`].
//! - A compressor's boundary is a [`Kind::Supply`] at the ambient pressure and
//!   temperature, on the right end.
//! - The left end of the airbox duct at the closed end, where one is built,
//!   gets a [`Kind::Closed`].
//! - Valve parts are one per cylinder in the order of `firing.cylinders`: side
//!   intake, port 0, share 1, its `cylinder` the place in `firing.sequence` of
//!   the number `i + 1`.
//! - No runners stated: every cylinder has `from_diameter(0.30, 0.042, 310)`.
//!   `warm` is the wall temperature of the airbox, else the snorkel, else the
//!   ambient temperature.
//! - A plenum chamber's volume is `intake.plenum_volume.max(1e-5)`.
//!
//! # The table
//!
//! Every pipe has its share and wall temperature, as the old `duct` calls pass
//! them: runners and their stubs `1 / cylinders`; the airbox duct at the closed
//! end 0; an airbox duct between places the share of cylinders whose place is
//! farther from the inlet; every other duct 1. A pipe's wall temperature is its
//! section's (the filter box's for both halves of it), or `warm`.
//!
//! - `throttles`: the plates, which `ducts` leaves as the network first has
//!   them, `set_restriction(id, f64::INFINITY, resistance)`; the filter is left
//!   the same way.
//! - `places`: the airbox's chambers from the inlet end, the reverse of the
//!   order made. `chamber`: the first of `places`, else the one plenum chamber;
//!   a chamber that joins an airbox to its inlet behind a single body is not
//!   recorded.
//! - `box_ducts`: the ducts along the airbox, in the order made.

#[allow(unused_imports)] // for the links above
use crate::physics::engine_block::FiringOrder;
use crate::physics::gas_exhaust::build::{Ambient, Grid};
use crate::physics::gas_intake::build::IntakeDucts;
#[allow(unused_imports)]
use crate::physics::gas_intake::build::{FLARED_ENTRY_LOSS, PLAIN_ENTRY_LOSS};
#[allow(unused_imports)]
use crate::physics::pipework::{build::Built, Control, Kind, Layout, Profile};
use crate::physics::plumbing::IntakeSystem;

/// What a part is to [`IntakeDucts`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Role {
    /// Nothing named: trumpet stubs, inlet ducts, valves, ends and the rest.
    #[default]
    Other,
    /// The pipe with this cylinder's valve.
    Runner(usize),
    BoxDuct,
    /// A chamber along the airbox.
    Place,
    /// The one chamber everything opens into.
    Plenum,
}

/// What [`IntakeDucts`] holds about one part that [`Built`] does not.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Row {
    pub role: Role,
    /// Share of the engine's air that passes a pipe [-], else 0.
    pub share: f64,
    /// A pipe's [K], else 0.
    pub wall_temperature: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    /// One for each of [`Layout::parts`], in their order.
    pub rows: Vec<Row>,
    /// Cylinder `i`'s place in the firing order, from 0.
    pub positions: Vec<usize>,
}

/// The layout of `intake`, with the arguments of the old builder.
pub fn layout(
    intake: &IntakeSystem,
    firing: &FiringOrder,
    bore_spacing: f64,
    ambient: Ambient,
    grid: Grid,
    forced: bool,
) -> (Layout, Table) {
    let _ = (intake, firing, bore_spacing, ambient, grid, forced);
    todo!("piece: intake-layout")
}

/// The built layout as [`IntakeDucts`]. Cylinder `i`'s valve is the one whose
/// `cylinder` is `table.positions[i]`; mouths, throttles and ducts are in the
/// order of the parts, and `supply` is the supply's duct.
pub fn ducts(built: Built, table: &Table) -> IntakeDucts {
    let _ = (built, table);
    todo!("piece: intake-layout")
}

#[cfg(test)]
mod tests;
