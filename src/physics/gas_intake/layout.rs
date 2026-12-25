//! From [`IntakeSystem`] geometry to ducts: the system written out as a
//! [`Layout`], and the built layout as the [`IntakeDucts`] the rest of the
//! intake uses.
//!
//! One runner per cylinder runs from a valve to an open trumpet, a plenum or an
//! airbox. Every duct lies with its left end towards the valves, so
//! flow positive along a duct is flow towards the atmosphere.
//!
//! - **Individual bodies**: a plate near the outer end of each runner,
//!   [`STUB_CELLS`] of pipe short of it. With no airbox each runner is its own
//!   trumpet on open air; a snorkel without an airbox has nothing to feed and is
//!   not built. The plenum volume belongs to a single body and is not built.
//! - **Individual bodies behind an airbox**: the box is a duct of its own area
//!   and length, closed at the far end, with a small chamber where each
//!   cylinder's place along its bank lies and the inlet at the other end. A
//!   place is the cylinder's rank by number on its bank, the first nearest the
//!   inlet; the places are [`bore_spacing`](build) apart and centred in the box,
//!   and the banks share them, the block recording no stagger between them. A
//!   chamber is the slice of box one runner bore long, so that with the duct
//!   between them the volume stays the box's. A duct at either end of the box
//!   shorter than [`MERGE_CELLS`] is not built: its volume goes to the chamber
//!   beside it, the duct being too short to carry a wave and its small cells
//!   setting the substep of the whole network.
//! - **Single body**: the runners open into the plenum, the plate follows it,
//!   then the airbox and its inlet duct, whichever are fitted. With neither the
//!   plate is the inlet, on a short pipe of its own bore.
//! - **Filter box and tube**: the two go together. From the mouth the air then
//!   passes the inlet duct, the box, the tube and the airbox, which is the
//!   plenum: the duct along the banks behind individual bodies, the volume
//!   upstream of a single one. Without an inlet duct the box's outer half is
//!   the duct to the open air.
//! - **Airbox without an inlet duct**: a box open over its whole section is a
//!   pipe, so behind individual bodies its inlet end opens on the air, and
//!   behind a single body it is built as the duct to the open air.
//! - **Filter**: fitted with an airbox, the resistive sheet of
//!   [`intake_voice`](crate::audio::intake_voice) at the box's section, on the
//!   inlet side of the box. With a filter box it is at that box's section,
//!   between two ducts of half its length each. All the engine's air passes it.
//! - **Plenums**: a boosted engine's, and a single body's, have a volume and no
//!   length, so each is one chamber that everything opens into.
//! - **Forced induction**: nothing ahead of the compressor is built. The plate
//!   draws from a boundary held at the compressor's outlet pressure and
//!   temperature, so there is no mouth, and the airbox, filter box, tube and
//!   inlet duct are all left out.
//! - **Open end**: a mouth in the open air is as long as the pipe, looks into
//!   the ambient pressure through its radiation load, which stands for the end
//!   correction, and what comes in loses [`ENTRY_LOSS`] dynamic heads, or
//!   [`FLARED_ENTRY_LOSS`] at a trumpet. A mouth inside a box is a plain join,
//!   with neither.
//!
//! # The layout
//!
//! See [`pipework::build`](crate::physics::pipework::build) for the order a
//! layout is built in; the order parts and joins are written in here is part of
//! what is built.
//!
//! - Every duct is a [`Profile::Taper`] with both areas its section's `area`:
//!   of a section only its `length`, `area` and wall temperature are read, its
//!   shape is ignored. It starts filled with fresh gas at the ambient
//!   temperature, and has no wall, which [`Built`] does not carry.
//! - A duct's left end is its `a`, towards the valves.
//! - A filter box's and inlet's own joins come before the join of what leads to
//!   them.
//! - An airbox's chambers are added from the far end to the inlet.
//! - Restrictions are added runners' plates first, then the filter. A plate is
//!   [`Control::Throttle`] with no resistance, its area `pi bore^2 / 4` of the
//!   throttle's bore, not the runner's: each individual body's too. A filter is
//!   `Fixed(1.0)` at its box's area with resistance
//!   `FILTER_MEDIUM_RAYLS / (FILTER_PLEAT_RATIO * area)`; the box is the filter
//!   box where it and its tube are fitted, else the airbox.
//! - A radiating mouth is flanged as `trumpet_flanged`, entry loss
//!   [`FLARED_ENTRY_LOSS`] if flanged else [`ENTRY_LOSS`].
//! - A compressor's boundary is a [`Kind::Supply`] at the ambient pressure and
//!   temperature, on the right end.
//! - The left end of the airbox duct at the closed end, where one is built,
//!   gets a [`Kind::Closed`].
//! - Valve parts are one per cylinder in the order of `firing.cylinders`: side
//!   intake, port 0, share 1, its `cylinder` the cylinder's entry in
//!   `firing.positions()`.
//! - No runners stated: every cylinder has `from_diameter(0.30, 0.042, 310)`.
//!   `warm` is the wall temperature of the airbox, else the snorkel, else the
//!   ambient temperature.
//! - A plenum chamber's volume is `intake.plenum_volume.max(1e-5)`.
//!
//! # The table
//!
//! Every pipe has its share and wall temperature: runners and their stubs `1 / cylinders`; the airbox duct at the closed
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

use std::f64::consts::PI;

use crate::audio::intake_voice::{FILTER_MEDIUM_RAYLS, FILTER_PLEAT_RATIO};
use crate::physics::engine_block::FiringOrder;
use crate::physics::gas_duct::Gas;
use crate::physics::gas_elements::separation::ENTRY_LOSS;
use crate::physics::gas_intake::ducts::{DuctInfo, IntakeDucts};
use crate::physics::pipework::build::{bore, Ambient, Built, Grid};
use crate::physics::pipework::{
    self, Control, Fill, Kind, Layout, Mouth, Pipe, Restriction, Side, Supply, Valve,
};
use crate::physics::plumbing::{IntakeSystem, PipeSection, ThrottleLayout};

/// Cells between a plate, or a filter, and what lies beyond it.
pub const STUB_CELLS: usize = 2;

/// A duct at an end of an airbox shorter than this many cells is part of the
/// chamber beside it.
pub const MERGE_CELLS: f64 = 2.0;

/// [`ENTRY_LOSS`] for a flanged or bellmouth end [-], Idelchik.
pub const FLARED_ENTRY_LOSS: f64 = 0.05;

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

/// A filter: its box's area, and its resistance there.
#[derive(Debug, Clone, Copy)]
struct Filter {
    area: f64,
    resistance: f64,
}

impl Filter {
    fn of(section: PipeSection) -> Self {
        Self {
            area: section.area,
            resistance: FILTER_MEDIUM_RAYLS as f64 / (FILTER_PLEAT_RATIO as f64 * section.area),
        }
    }
}

/// The full opening of a throttle plate of this bore [m^2].
fn plate_area(bore: f64) -> f64 {
    PI * bore * bore / 4.0
}

fn volume_of(section: PipeSection) -> f64 {
    section.area * section.length
}

/// The layout as it is written, part by part, with each part's row.
struct Parts {
    layout: Layout,
    rows: Vec<Row>,
    ambient: Ambient,
    grid: Grid,
}

impl Parts {
    fn add(&mut self, kind: &str, part: Kind, row: Row) -> String {
        let name = format!("{kind}{}", self.layout.parts.len());
        self.layout.add(&name, part);
        self.rows.push(row);
        name
    }

    /// A part with one port `a`, joined to `end`.
    fn end_part(&mut self, kind: &str, part: Kind, end: &str) {
        let name = self.add(kind, part, Row::default());
        self.layout.join(end, &format!("{name}.a"));
    }

    fn duct(&mut self, length: f64, area: f64, share: f64, wall: f64, role: Role) -> String {
        let fill = Fill {
            temperature: self.ambient.temperature,
            burnt: 0.0,
        };
        let pipe = Pipe::taper(length, area, area, wall, fill);
        let row = Row {
            role,
            share,
            wall_temperature: wall,
        };
        self.add("duct", Kind::Pipe(pipe), row)
    }

    fn stub_length(&self, length: f64) -> f64 {
        (STUB_CELLS as f64 * self.grid.cell_length).min(0.5 * length)
    }

    fn restriction(&mut self, ends: [String; 2], area: f64, resistance: f64, control: Control) {
        let part = Kind::Restriction(Restriction {
            area,
            resistance,
            control,
        });
        let name = self.add("restriction", part, Row::default());
        self.layout.join(&ends[0], &format!("{name}.a"));
        self.layout.join(&ends[1], &format!("{name}.b"));
    }

    fn filter(&mut self, ends: [String; 2], filter: Filter) {
        self.restriction(ends, filter.area, filter.resistance, Control::Fixed(1.0));
    }

    fn chamber(&mut self, volume: f64, ends: &[String], role: Role) {
        let part = Kind::Chamber {
            volume,
            ports: ends.len(),
        };
        let name = self.add(
            "chamber",
            part,
            Row {
                role,
                ..Row::default()
            },
        );
        for (k, end) in ends.iter().enumerate() {
            self.layout.join(end, &format!("{name}.{}", k + 1));
        }
    }

    fn valve(&mut self, end: &str, cylinder: usize) {
        let part = Kind::Valve(Valve {
            cylinder,
            side: Side::Intake,
            port: 0,
            share: 1.0,
        });
        self.end_part("valve", part, end);
    }

    fn mouth(&mut self, end: &str, flanged: bool) {
        let entry_loss = if flanged {
            FLARED_ENTRY_LOSS
        } else {
            ENTRY_LOSS
        };
        let part = Kind::Mouth(Mouth {
            flanged,
            entry_loss,
            radiates: true,
        });
        self.end_part("mouth", part, end);
    }

    fn supply(&mut self, end: &str) {
        let part = Kind::Supply(Supply {
            pressure: self.ambient.pressure,
            temperature: self.ambient.temperature,
        });
        self.end_part("supply", part, end);
    }

    /// A duct to the open air, with the filter one stub along it if there is
    /// one. Returns the end still to be joined.
    fn inlet(&mut self, section: PipeSection, flanged: bool, filter: Option<Filter>) -> String {
        let length = section.length;
        let wall = section.wall_temperature;
        match filter {
            Some(filter) => {
                let near = self.stub_length(length);
                let lead = self.duct(near, section.area, 1.0, wall, Role::Other);
                let mouth = self.duct(length - near, section.area, 1.0, wall, Role::Other);
                self.filter([format!("{lead}.b"), format!("{mouth}.a")], filter);
                self.mouth(&format!("{mouth}.b"), flanged);
                format!("{lead}.a")
            }
            None => {
                let mouth = self.duct(length, section.area, 1.0, wall, Role::Other);
                self.mouth(&format!("{mouth}.b"), flanged);
                format!("{mouth}.a")
            }
        }
    }

    /// The filter box and tube with the inlet duct, if any, ahead of them, or
    /// the inlet alone. `None` if neither is fitted. Returns the end still to
    /// be joined.
    fn tract(&mut self, intake: &IntakeSystem, filter: Option<Filter>) -> Option<String> {
        let flanged = intake.trumpet_flanged;
        let Some((filter_box, tube)) = intake.filter_box.zip(intake.tube) else {
            return intake
                .snorkel
                .map(|snorkel| self.inlet(snorkel, flanged, filter));
        };
        let half = PipeSection::new(
            0.5 * filter_box.length,
            filter_box.area,
            filter_box.wall_temperature,
        );
        let tube_duct = self.duct(
            tube.length,
            tube.area,
            1.0,
            tube.wall_temperature,
            Role::Other,
        );
        let near = self.duct(
            half.length,
            half.area,
            1.0,
            half.wall_temperature,
            Role::Other,
        );
        self.layout
            .join(&format!("{tube_duct}.b"), &format!("{near}.a"));
        let port = match intake.snorkel {
            Some(snorkel) => {
                let far = self.duct(
                    half.length,
                    half.area,
                    1.0,
                    half.wall_temperature,
                    Role::Other,
                );
                let port = self.inlet(snorkel, flanged, None);
                self.layout.join(&format!("{far}.b"), &port);
                format!("{far}.a")
            }
            None => self.inlet(half, flanged, None),
        };
        self.filter([format!("{near}.b"), port], Filter::of(filter_box));
        Some(format!("{tube_duct}.a"))
    }
}

/// The layout of `intake` for the cylinders of `firing`, their runners taken
/// from the geometry in cylinder order and their places along a bank
/// `bore_spacing` metres apart. With `forced` the engine is boosted.
pub fn layout(
    intake: &IntakeSystem,
    firing: &FiringOrder,
    bore_spacing: f64,
    ambient: Ambient,
    grid: Grid,
    forced: bool,
) -> (Layout, Table) {
    let n = firing.len().max(1);
    let positions = firing.positions();
    let mut p = Parts {
        layout: Layout::default(),
        rows: Vec::new(),
        ambient,
        grid,
    };
    let individual = matches!(intake.throttle, ThrottleLayout::IndividualBodies { .. });
    let open_trumpets = individual && intake.airbox.is_none() && !forced;
    let share = 1.0 / n as f64;
    let throttle_bore = match intake.throttle {
        ThrottleLayout::Single { bore } | ThrottleLayout::IndividualBodies { bore } => bore,
    };
    let plate = plate_area(throttle_bore);
    let warm = intake
        .airbox
        .or(intake.snorkel)
        .map_or(ambient.temperature, |s| s.wall_temperature);
    let plenum_volume = intake.plenum_volume.max(1e-5);
    // The airbox's own, where no filter box is fitted: `tract` makes that one's.
    let filter = intake.airbox.map(Filter::of);
    let fitted = intake.filter_box.zip(intake.tube).is_some() || intake.snorkel.is_some();
    let flanged = intake.trumpet_flanged;

    let mut ends = Vec::with_capacity(n);
    let mut runner_area = 0.0;
    for (i, &position) in positions.iter().enumerate() {
        let spec = if intake.runners.is_empty() {
            PipeSection::from_diameter(0.30, 0.042, 310.0)
        } else {
            intake.runners[i % intake.runners.len()]
        };
        runner_area += spec.area;
        let wall = spec.wall_temperature;
        let stub = if individual {
            p.stub_length(spec.length)
        } else {
            0.0
        };
        let runner = p.duct(spec.length - stub, spec.area, share, wall, Role::Runner(i));
        p.valve(&format!("{runner}.a"), position);
        let end = if individual {
            let body = p.duct(stub, spec.area, share, wall, Role::Other);
            p.restriction(
                [format!("{runner}.b"), format!("{body}.a")],
                plate,
                0.0,
                Control::Throttle,
            );
            if open_trumpets {
                p.mouth(&format!("{body}.b"), flanged);
            }
            body
        } else {
            runner
        };
        ends.push(format!("{end}.b"));
    }

    match intake.throttle {
        ThrottleLayout::Single { .. } => {
            let stub = STUB_CELLS as f64 * grid.cell_length;
            let inner = p.duct(stub, plate, 1.0, warm, Role::Other);
            ends.push(format!("{inner}.a"));
            p.chamber(plenum_volume, &ends, Role::Plenum);
            let outer = p.duct(stub, plate, 1.0, warm, Role::Other);
            p.restriction(
                [format!("{inner}.b"), format!("{outer}.a")],
                plate,
                0.0,
                Control::Throttle,
            );
            let from = format!("{outer}.b");
            if forced {
                p.supply(&from);
            } else {
                let tract = p.tract(intake, filter);
                match (intake.airbox, tract) {
                    (Some(airbox), Some(port)) => {
                        p.chamber(volume_of(airbox), &[from, port], Role::Other);
                    }
                    (None, Some(port)) => p.layout.join(&from, &port),
                    (Some(airbox), None) => {
                        let port = p.inlet(airbox, flanged, filter);
                        p.layout.join(&from, &port);
                    }
                    (None, None) => p.mouth(&from, flanged),
                }
            }
        }
        ThrottleLayout::IndividualBodies { .. } if open_trumpets => {}
        ThrottleLayout::IndividualBodies { .. } => match intake.airbox {
            Some(airbox) if !forced => {
                // Each cylinder's rank by number on its bank.
                let mut rank = vec![0; n];
                let mut row = 1;
                for bank in 0..firing.bank_count() {
                    for (k, i) in firing.cylinders_on_bank(bank as u8).into_iter().enumerate() {
                        rank[i] = k;
                        row = row.max(k + 1);
                    }
                }
                let (area, wall) = (airbox.area, airbox.wall_temperature);
                // A row longer than the box, half a spacing to spare at each
                // end, is spread over the box's length instead.
                let pitch = bore_spacing.min(airbox.length / row as f64);
                let slice = bore(runner_area / n as f64).min(0.5 * pitch);
                // Distance of a place from the inlet end.
                let at =
                    |k: usize| 0.5 * airbox.length + (k as f64 - 0.5 * (row - 1) as f64) * pitch;
                // The share of the air that passes on beyond a place.
                let beyond = |k: usize| rank.iter().filter(|&&r| r > k).count() as f64 / n as f64;

                // From the closed far end towards the inlet.
                let shortest = MERGE_CELLS * grid.cell_length;
                let far = airbox.length - at(row - 1) - 0.5 * slice;
                // Length of box a chamber holds besides its own slice.
                let mut merged = 0.0;
                let mut upstream: Option<String> = None;
                if far < shortest {
                    merged = far;
                } else {
                    let duct = p.duct(far, area, 0.0, wall, Role::BoxDuct);
                    p.end_part("closed", Kind::Closed, &format!("{duct}.a"));
                    upstream = Some(duct);
                }
                for k in (0..row).rev() {
                    let mut ports: Vec<String> =
                        upstream.iter().map(|d| format!("{d}.b")).collect();
                    ports.extend((0..n).filter(|&i| rank[i] == k).map(|i| ends[i].clone()));
                    if k > 0 {
                        let duct = p.duct(pitch - slice, area, beyond(k - 1), wall, Role::BoxDuct);
                        ports.push(format!("{duct}.a"));
                        upstream = Some(duct);
                    } else {
                        let near = at(0) - 0.5 * slice;
                        if fitted {
                            let last = if near >= shortest {
                                Some(p.duct(near, area, 1.0, wall, Role::BoxDuct))
                            } else {
                                None
                            };
                            let port = p
                                .tract(intake, filter)
                                .expect("a filter box, a snorkel or both are fitted");
                            match last {
                                Some(last) => {
                                    p.layout.join(&format!("{last}.b"), &port);
                                    ports.push(format!("{last}.a"));
                                }
                                None => {
                                    merged += near;
                                    ports.push(port);
                                }
                            }
                        } else {
                            let open = PipeSection::new(near, area, wall);
                            ports.push(p.inlet(open, flanged, filter));
                        }
                    }
                    p.chamber(area * (slice + merged), &ports, Role::Place);
                    merged = 0.0;
                }
            }
            // Behind a compressor.
            _ => {
                let supply = p.duct(
                    STUB_CELLS as f64 * grid.cell_length,
                    runner_area,
                    1.0,
                    warm,
                    Role::Other,
                );
                ends.push(format!("{supply}.a"));
                p.chamber(plenum_volume, &ends, Role::Plenum);
                p.supply(&format!("{supply}.b"));
            }
        },
    }

    (
        p.layout,
        Table {
            rows: p.rows,
            positions,
        },
    )
}

/// The network of `intake`, with the arguments of [`layout`] and the gas:
/// [`layout`], built and read back by [`ducts`].
pub fn build(
    intake: &IntakeSystem,
    firing: &FiringOrder,
    bore_spacing: f64,
    gas: impl Into<Gas>,
    ambient: Ambient,
    grid: Grid,
    forced: bool,
) -> Result<IntakeDucts, String> {
    let (layout, table) = layout(intake, firing, bore_spacing, ambient, grid, forced);
    let built = pipework::build::build(&layout, firing.len(), gas, ambient, grid)?;
    Ok(ducts(built, &table))
}

/// The built layout as [`IntakeDucts`]. Cylinder `i`'s valve is the one whose
/// `cylinder` is `table.positions[i]`; mouths, throttles and ducts are in the
/// order of the parts, and `supply` is the supply's duct.
pub fn ducts(built: Built, table: &Table) -> IntakeDucts {
    let mut built = built;
    for r in &built.restrictions {
        built
            .network
            .set_restriction(r.id, f64::INFINITY, r.resistance);
    }
    let role = |part: usize| table.rows[part].role;
    let duct_of = |part: usize| built.duct_of(part).expect("a pipe is a duct");
    let valves = table
        .positions
        .iter()
        .map(|&place| {
            built
                .valves
                .iter()
                .find(|v| v.cylinder == place)
                .expect("a valve for each place")
                .id
        })
        .collect();
    let runners = (0..table.positions.len())
        .map(|cylinder| {
            let part = table
                .rows
                .iter()
                .position(|row| row.role == Role::Runner(cylinder))
                .expect("a runner for each cylinder");
            duct_of(part)
        })
        .collect();
    let throttles = built
        .restrictions
        .iter()
        .filter(|r| r.control == Control::Throttle)
        .map(|r| r.id)
        .collect();
    let places: Vec<usize> = built
        .chambers
        .iter()
        .rev()
        .filter(|c| role(c.part) == Role::Place)
        .map(|c| c.id)
        .collect();
    let chamber = places.first().copied().or_else(|| {
        built
            .chambers
            .iter()
            .find(|c| role(c.part) == Role::Plenum)
            .map(|c| c.id)
    });
    let box_ducts = built
        .ducts
        .iter()
        .filter(|d| role(d.part) == Role::BoxDuct)
        .map(|d| duct_of(d.part))
        .collect();
    let mouths = built.mouths.iter().map(|m| m.at.0).collect();
    let supply = built.supplies.first().map(|s| s.at.0);
    let ducts = built
        .ducts
        .iter()
        .enumerate()
        .map(|(duct, d)| {
            let row = table.rows[d.part];
            DuctInfo {
                duct,
                diameter: d.bore,
                share: row.share,
                wall_temperature: row.wall_temperature,
            }
        })
        .collect();
    IntakeDucts {
        network: built.network,
        valves,
        runners,
        throttles,
        chamber,
        places,
        box_ducts,
        mouths,
        supply,
        ducts,
    }
}

#[cfg(test)]
mod tests;
