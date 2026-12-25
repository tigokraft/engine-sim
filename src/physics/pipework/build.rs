//! Builds a [`Layout`] into a [`GasNetwork`].
//!
//! The order is fixed, so that a layout says what the network's indices are:
//! ducts in the order of the pipes, each fitted with its bends, packing or
//! channels as it is made; then chambers, valves and restrictions, each in the
//! order of the parts; then the joins of pipe to pipe, in the order of the
//! joins and with their ends as written. A pipe's `a` is its duct's left end. A
//! chamber takes its ends in the order of its ports, a restriction `a` then
//! `b`.
//!
//! Everything starts at rest at the ambient pressure. A duct has no friction or
//! heat exchange until its owner sets one from the flow and the pipe's wall.

use std::collections::HashMap;

use super::{Control, Kind, Layout, Mouth, Pipe, Profile, Restriction, Side, Supply, Valve};
use crate::physics::gas_duct::{Boundary, End, Gas, GasDuct, Primitive};
use crate::physics::gas_junction::{GasNetwork, Port as DuctEnd};
use crate::physics::plumbing::PipeSection;

/// How finely ducts are cut and stepped.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grid {
    /// Target cell length [m].
    pub cell_length: f64,
    /// Fraction of the CFL limit a substep may use.
    pub cfl: f64,
}

impl Default for Grid {
    fn default() -> Self {
        Self {
            cell_length: 0.020,
            cfl: 0.8,
        }
    }
}

/// The air round the pipes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ambient {
    /// Pressure [Pa].
    pub pressure: f64,
    /// Temperature [K].
    pub temperature: f64,
}

/// The duct made of a pipe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Duct {
    /// Its pipe's place in [`Layout::parts`].
    pub part: usize,
    /// Bore of its mean area [m].
    pub bore: f64,
    /// [m].
    pub length: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BuiltValve {
    pub part: usize,
    pub cylinder: usize,
    pub side: Side,
    pub port: usize,
    pub share: f64,
    /// The network's valve.
    pub id: usize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BuiltChamber {
    pub part: usize,
    /// The network's junction.
    pub id: usize,
}

/// A mouth or a supply, and the duct end it is on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BuiltEnd {
    pub part: usize,
    pub at: DuctEnd,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BuiltRestriction {
    pub part: usize,
    pub name: String,
    pub control: Control,
    /// Flow area fully open [m^2].
    pub area: f64,
    /// Pressure dropped per volume flow [Pa s/m^3].
    pub resistance: f64,
    /// The network's restriction.
    pub id: usize,
}

/// A built layout. Every list is in the order of the parts.
#[derive(Debug, Clone)]
pub struct Built {
    pub network: GasNetwork,
    /// By the network's duct index.
    pub ducts: Vec<Duct>,
    pub chambers: Vec<BuiltChamber>,
    pub valves: Vec<BuiltValve>,
    pub mouths: Vec<BuiltEnd>,
    pub supplies: Vec<BuiltEnd>,
    pub restrictions: Vec<BuiltRestriction>,
}

impl Built {
    /// The duct of the pipe at this place in [`Layout::parts`].
    pub fn duct_of(&self, part: usize) -> Option<usize> {
        self.ducts.iter().position(|d| d.part == part)
    }
}

struct Builder {
    built: Built,
    gas: Gas,
    ambient: Ambient,
    grid: Grid,
}

/// The diameter of a round pipe of `area` m^2 [m].
pub(crate) fn bore(area: f64) -> f64 {
    2.0 * (area / std::f64::consts::PI).sqrt()
}

/// Face areas and mean bore of a [`Profile::Taper`]: the areas run linearly
/// from `area_a` to `area_b` over `cells` cells, and the bore is that of their
/// mean. The area at face `i` is `area_a + (area_b - area_a) * i / cells`,
/// evaluated in that order.
fn taper_areas(area_a: f64, area_b: f64, cells: usize) -> (Vec<f64>, f64) {
    let areas = (0..=cells)
        .map(|i| area_a + (area_b - area_a) * i as f64 / cells as f64)
        .collect();
    (areas, bore(0.5 * (area_a + area_b)))
}

impl Builder {
    fn pipe(&mut self, part: usize, pipe: &Pipe) {
        let (Profile::Section { length, .. } | Profile::Taper { length, .. }) = pipe.profile;
        let cells = ((length / self.grid.cell_length).round() as usize).max(2);
        let (areas, bore, bends) = match pipe.profile {
            Profile::Section {
                length,
                area,
                shape,
            } => {
                let section = PipeSection {
                    shape,
                    ..PipeSection::new(length, area, pipe.wall_temperature)
                };
                (
                    section.face_areas(cells),
                    section.diameter(),
                    section.bends(),
                )
            }
            Profile::Taper { area_a, area_b, .. } => {
                let (areas, bore) = taper_areas(area_a, area_b, cells);
                (areas, bore, Vec::new())
            }
        };
        let mut duct = GasDuct::new(length, &areas, self.gas);
        duct.set_cfl(self.grid.cfl);
        duct.fill(Primitive {
            density: self.gas.density(
                self.ambient.pressure,
                pipe.fill.temperature,
                pipe.fill.burnt,
            ),
            velocity: 0.0,
            pressure: self.ambient.pressure,
            burned_fraction: pipe.fill.burnt,
        });
        let id = self.built.network.add_duct(duct);
        self.built.ducts.push(Duct { part, bore, length });
        if !bends.is_empty() || pipe.packing_depth.is_some() || pipe.channel_diameter.is_some() {
            self.fittings(id, pipe, &bends);
        }
    }

    /// Adds to duct `id` each of `bends`, the packing
    /// ([`GasNetwork::add_lining`]) and the channels
    /// ([`GasNetwork::add_monolith`]) its pipe has.
    fn fittings(&mut self, id: usize, pipe: &Pipe, bends: &[crate::physics::plumbing::BendSpan]) {
        for bend in bends {
            self.built.network.add_bend(id, *bend);
        }
        if let Some(depth) = pipe.packing_depth {
            self.built.network.add_lining(id, depth);
        }
        if let Some(diameter) = pipe.channel_diameter {
            self.built.network.add_monolith(id, diameter);
        }
    }

    /// A junction of `volume` over `ends`, noted in [`Built::chambers`].
    fn chamber(&mut self, part: usize, volume: f64, ends: &[DuctEnd]) {
        let id = self.built.network.add_junction(volume, ends);
        self.built.chambers.push(BuiltChamber { part, id });
    }

    fn valve(&mut self, part: usize, valve: Valve, end: DuctEnd) {
        let id = self.built.network.add_valve(end);
        let Valve {
            cylinder,
            side,
            port,
            share,
        } = valve;
        self.built.valves.push(BuiltValve {
            part,
            cylinder,
            side,
            port,
            share,
            id,
        });
    }

    /// A restriction between the ends joined to its `a` and `b`, noted in
    /// [`Built::restrictions`]. It starts with its `resistance` and a throat of
    /// `area * opening` where it is fixed, and of `area` where the throttle or
    /// a signal sets it, until the owner does.
    fn restriction(
        &mut self,
        part: usize,
        name: &str,
        restriction: &Restriction,
        ends: [DuctEnd; 2],
    ) {
        let id = self.built.network.add_restriction(ends[0], ends[1]);
        let throat = match &restriction.control {
            Control::Fixed(opening) => restriction.area * *opening,
            Control::Throttle | Control::Signal(_) => restriction.area,
        };
        self.built
            .network
            .set_restriction(id, throat, restriction.resistance);
        self.built.restrictions.push(BuiltRestriction {
            part,
            name: name.to_string(),
            control: restriction.control.clone(),
            area: restriction.area,
            resistance: restriction.resistance,
            id,
        });
    }

    /// An open end onto the ambient air, with its radiation load where it
    /// radiates, and its entry loss.
    fn mouth(&mut self, part: usize, mouth: Mouth, at: DuctEnd) {
        let (id, end) = at;
        let ambient = self.ambient;
        let duct = self.built.network.duct_mut(id);
        duct.set_boundary(
            end,
            Boundary::Open {
                pressure: ambient.pressure,
                temperature: ambient.temperature,
                burned_fraction: 0.0,
            },
        );
        if mouth.radiates {
            duct.set_radiation(end, mouth.flanged);
        }
        duct.set_inflow_loss(end, mouth.entry_loss);
        self.built.mouths.push(BuiltEnd { part, at });
    }

    /// An open end onto a reservoir of fresh gas at the supply's state, without
    /// radiation load or entry loss, noted in [`Built::supplies`].
    fn supply(&mut self, part: usize, supply: Supply, at: DuctEnd) {
        let (id, end) = at;
        self.built.network.duct_mut(id).set_boundary(
            end,
            Boundary::Open {
                pressure: supply.pressure,
                temperature: supply.temperature,
                burned_fraction: 0.0,
            },
        );
        self.built.supplies.push(BuiltEnd { part, at });
    }

    /// Joins two pipes' ends, `a` first.
    fn join(&mut self, a: DuctEnd, b: DuctEnd) {
        self.built.network.join(a, b);
    }
}

/// Builds `layout` for an engine of `cylinders` cylinders, at rest. Refuses
/// what [`Layout::check`] does.
pub fn build(
    layout: &Layout,
    cylinders: usize,
    gas: impl Into<Gas>,
    ambient: Ambient,
    grid: Grid,
) -> Result<Built, String> {
    layout.check(cylinders)?;
    let gas = gas.into();
    let mut b = Builder {
        built: Built {
            network: GasNetwork::new(gas),
            ducts: Vec::new(),
            chambers: Vec::new(),
            valves: Vec::new(),
            mouths: Vec::new(),
            supplies: Vec::new(),
            restrictions: Vec::new(),
        },
        gas,
        ambient,
        grid,
    };
    let mut index = HashMap::new();
    for (i, part) in layout.parts.iter().enumerate() {
        index.insert(part.name.as_str(), i);
        if let Kind::Pipe(pipe) = &part.kind {
            b.pipe(i, pipe);
        }
    }

    // The duct end of a pipe's port.
    let end_of = |part: usize, port: &str| {
        let duct = b.built.duct_of(part)?;
        Some((duct, if port == "a" { End::Left } else { End::Right }))
    };
    // The pipe end on each port of the other parts, and the pipe to pipe joins.
    let mut on = HashMap::new();
    let mut plain = Vec::new();
    for [x, y] in &layout.joins {
        let (i, j) = (index[x.part.as_str()], index[y.part.as_str()]);
        match (end_of(i, &x.port), end_of(j, &y.port)) {
            (Some(a), Some(c)) => plain.push((a, c)),
            (Some(a), None) => {
                on.insert((j, y.port.clone()), a);
            }
            (None, Some(c)) => {
                on.insert((i, x.port.clone()), c);
            }
            (None, None) => unreachable!("check refuses a join of two non-pipes"),
        }
    }

    for (i, part) in layout.parts.iter().enumerate() {
        if matches!(part.kind, Kind::Pipe(_)) {
            continue;
        }
        let ends: Vec<DuctEnd> = part.kind.ports().into_iter().map(|p| on[&(i, p)]).collect();
        match &part.kind {
            Kind::Pipe(_) => {}
            Kind::Chamber { volume, .. } => b.chamber(i, *volume, &ends),
            Kind::Valve(valve) => b.valve(i, *valve, ends[0]),
            Kind::Restriction(r) => b.restriction(i, &part.name, r, [ends[0], ends[1]]),
            Kind::Mouth(mouth) => b.mouth(i, *mouth, ends[0]),
            Kind::Supply(supply) => b.supply(i, *supply, ends[0]),
            // A new duct's end is already a rigid wall.
            Kind::Closed => {}
        }
    }
    for (x, y) in plain {
        b.join(x, y);
    }
    Ok(b.built)
}
