//! An [`ExhaustSystem`] written out as a [`Layout`], and the built layout as
//! the [`ExhaustDucts`] the rest of the exhaust uses.
//!
//! It must build the very network [`build::build`](super::build::build)
//! builds, so it follows that function and `build/muffler.rs` step by step,
//! with a layout where they have a network. The old habits below belong here,
//! none in [`pipework`](crate::physics::pipework).
//!
//! # From the old calls to the layout
//!
//! See [`pipework::build`](crate::physics::pipework::build) for the order a
//! layout is built in.
//!
//! - A new duct is a new pipe, so pipes are added in the order the old ducts
//!   are made. A stub, neck, cavity or link duct is made before the lead pipe a
//!   tee may need after it.
//! - `duct(length, from, to, _, t)` is a [`Profile::Taper`], even where
//!   `from == to`. `shaped(section, _, t)` is [`Pipe::new`] of the section.
//!   Both are filled with `{ temperature: t, burnt: 1.0 }`, and `t` is the
//!   pipe's wall temperature too. Its wall is its shell's. A muffler's tubes
//!   have no shell and get no wall: the old builder gives them none, and
//!   [`Built`] does not carry it.
//! - `join(a, b)` is a join of the two pipe ends, in the same order, `a` first.
//! - `add_junction(volume, ports)` is a chamber with as many ports, port `k`
//!   joined to the `k`th end; chambers are added in the order the junctions are
//!   made. A tee's chamber is made when the duct after it is connected: port 1
//!   the run coming in, 2 the branch, 3 the run going on.
//! - `add_valve` is a valve part per cylinder, in the order of `banks`: side
//!   exhaust, port 0, share 1, its `cylinder` the cylinder's `positions` entry.
//! - A duct end left unconnected (stub and cavity) gets a [`Kind::Closed`].
//! - A tailpipe's right end gets a mouth: flanged as `tailpipe_flanged`, entry
//!   loss 0, radiating. Mouths are in the order of the ways out.
//! - `add_bend` comes from the section's shape, `add_lining` from
//!   `packing_depth` (set only where the depth is above 0), `add_monolith` from
//!   `channel_diameter`, which is
//!   [`channel_diameter`](crate::physics::gas_elements::channel_diameter)`(cells_per_square_inch,
//!   open_area_ratio)` with the ratio as written, not clamped.
//!
//! # Sizes
//!
//! `bore(a) = 2 sqrt(a / pi)`, `outlet = collector.outlet_area`,
//! `cell = grid.cell_length`, `warm` = the first primary's wall temperature or
//! 850, `cool` = the tailpipe's.
//!
//! - No primaries stated: every cylinder has `from_diameter(0.45, 0.040, 850)`.
//!   Else cylinder `i` has `primaries[i % len]`.
//! - Banks are `0..=max(banks)`; one with no cylinder has no chain.
//! - Collector of `n` primaries: `area` = sum of their `outlet_area()`, chamber
//!   `area * bore(area / n)`, taper from `area` (from `outlet` where `n == 1`,
//!   and then a plain join, no chamber) to `outlet` over
//!   `max(taper_length, cell)`.
//! - Tee: chamber `run * bore(run)`; where the chain already ends in more than
//!   one end, first a pipe of length `bore(run)` and area `run`.
//! - Crossover position, where above 0: a pipe of length `position` and area
//!   `outlet` on every chain, ahead of the link, even where nothing is linked.
//! - A link or a 180 degree chamber joins banks 0 and 1 only, and needs both.
//! - H-pipe: link of `BALANCE_PIPE_LENGTH`. X-pipe: of area `window_area` or
//!   `outlet`, length `max(window_length(area), 2 * cell)`. Each bank then has
//!   a pipe of `bore(outlet)` beyond its tee.
//! - 180 degrees: two ducts of `bore(outlet)` length and `outlet` area, one
//!   chamber of `2 * outlet * bore(outlet)` over the two chains and both.
//! - Turbine: `2 * cell` long, area `outlet * throat_area_ratio()`.
//! - Catalyst: cones of `max(|bore(face) - bore(outlet)| / (2 * 0.268), cell)`
//!   round a substrate of area `face * clamp(open_area_ratio, 0.1, 1)`.
//! - Expansion chamber: `max(stages, 1)` times a pipe of
//!   `outlet * max(area_ratio, 1)` and one of length `bore(outlet)`.
//! - Helmholtz: neck as stated; `side = cbrt(chamber_volume)`, cavity of length
//!   `side` and area `chamber_volume / side`.
//! - Muffler: `volume = chamber_volume(muffler, chains)`; a tube's area is
//!   `FRAC_PI_4 * d * d`; the chamber duct is `muffler.length` long with area
//!   `volume * (1 - 2 * 0.15) / length`, between two chambers of
//!   `0.15 * volume`: (the inlet tubes, then the duct) and (the duct, then the
//!   outlet tubes). `max(outlets, 1)` ways leave it. A
//!   second `SharedMuffler` is silently ignored, as the old builder does.
//! - `Straight` adds nothing. A cut-out (`open_cutout && cutout_fitted`) drops
//!   every silencer. `after_silencers` is at most the number before the muffler.
//! - A silencer's pipes are filled at `cool`, a stated `Silencer::Pipe`'s too;
//!   a secondary at its own wall temperature; the turbine and a crossover ahead
//!   of the silencers at `warm`, one behind them at `cool`.
//!
//! # The table
//!
//! [`Row::station`] is what the old call passed; the catalyst's substrate has
//! none, being left out of [`ExhaustDucts::ducts`].
//!
//! [`Row::share`] is `1 / (max(banks) + 1)` unless said here: muffler inlet
//! tubes `1 / chains`, its chamber duct 1, its outlet tubes `1 / outlets`, and
//! every pipe on a way out, silencers after the muffler and tailpipe,
//! `1 / mouths`.
//!
//! [`Row::entry`]: the muffler's inlet tubes at their right end, its outlet
//! tubes at their left, every tailpipe at its right.
//!
//! [`Row::shell`], none only for the muffler's tubes. Its wall is
//! [`Wall::standard`] where none is stated; `metal` is `shells.collector`:
//!
//! | pipes | part | wall |
//! |---|---|---|
//! | primaries | `Header` | the primary's |
//! | collector taper, turbine | `Collector` | `metal` |
//! | crossover, with its tees' pipes | `Pipe` | `metal` |
//! | secondaries, `Silencer::Pipe` | `Pipe` | the section's |
//! | catalyst, cones too | `Catalyst` | `shells.silencers[i]` |
//! | other silencer `i`, muffler chamber | `Silencer(i)` | `shells.silencers[i]` |
//! | tailpipe | `Tail` | the tailpipe's |
//!
//! `i` is the place in the whole list of silencers.
//!
//! - `branch`: the bank for primaries and collectors, then the chain's place in
//!   the list of banks (an empty bank still counts) up to the muffler; 0 for a
//!   link duct and the muffler chamber; 0 and 1 for the link's tee pipes and the
//!   180 degree ducts; after that the way's place among the ways out, empty
//!   banks no longer counted.
//! - `diameter`: the duct's bore (`None`), except packing adds `2 * depth` and
//!   the substrate's can is `bore(face)`.
//! - `from`: the old `Builder.at`, which only some calls set. It is 0 for the
//!   primaries. `append` and `run` set it to where the chain has got to (at
//!   first the longest primary) and move the chain on by the length. Stubs,
//!   necks, cavities and link ducts are made by `duct` alone and keep the last
//!   value set, stale as it is. The 180 degree ducts and the muffler chamber set
//!   it to the farther of the chains; the outlet tubes keep the chamber's, and
//!   their ways start at `at + muffler.length + tube.length`.

use crate::materials::Wall;
use crate::physics::gas_duct::End;
use crate::physics::gas_exhaust::build::{ExhaustDucts, Grid, Station};
use crate::physics::gas_exhaust::walls;
#[allow(unused_imports)] // for the links above
use crate::physics::pipework::{build::Built, Kind, Layout, Pipe, Profile};
use crate::physics::plumbing::ExhaustSystem;

/// The shell round a pipe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shell {
    pub part: walls::Part,
    pub branch: usize,
    pub wall: Wall,
    /// Inside the shell [m]; `None` for the duct's bore.
    pub diameter: Option<f64>,
    /// Of the pipe's start, along the exhaust from the port [m].
    pub from: f64,
}

/// What [`ExhaustDucts`] holds about one part that [`Built`] does not.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Row {
    /// For a pipe listed in [`ExhaustDucts::ducts`].
    pub station: Option<Station>,
    /// Share of the engine's mean flow [-]; 0 for a part that is no pipe.
    pub share: f64,
    pub shell: Option<Shell>,
    /// The end of the pipe that is one of [`ExhaustDucts::entries`].
    pub entry: Option<End>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Table {
    /// One for each of [`Layout::parts`], in their order.
    pub rows: Vec<Row>,
    /// Cylinder `i`'s place in the firing order, from 0.
    pub positions: Vec<usize>,
}

/// The layout of `exhaust` for an engine whose cylinder `i` exhausts into bank
/// `banks[i]` and fires `positions[i]`th. `open_cutout` bypasses the silencers
/// of a system that has a cutout fitted.
pub fn layout(
    exhaust: &ExhaustSystem,
    banks: &[usize],
    positions: &[usize],
    grid: Grid,
    open_cutout: bool,
) -> (Layout, Table) {
    let _ = (exhaust, banks, positions, grid, open_cutout);
    todo!("piece: exhaust-layout")
}

/// The built layout as [`ExhaustDucts`]. Cylinder `i`'s valve is the one whose
/// `cylinder` is `table.positions[i]`, and its primary the duct of station
/// `Primary(i)`. Tailpipes are the mouths' ducts. Ducts, shells and entries are
/// in the order of the ducts.
pub fn ducts(built: Built, table: &Table) -> ExhaustDucts {
    let _ = (built, table);
    todo!("piece: exhaust-layout")
}

#[cfg(test)]
mod tests;
