//! From [`ExhaustSystem`] geometry to ducts.
//!
//! Each bank runs from one valved primary per cylinder through its collector,
//! the run to the crossover, the turbine, any secondary pipes and the silencers
//! to a tailpipe of its own with an open end. The crossover may instead sit
//! behind the first few silencers, as one behind the catalysts does.
//!
//! What 1D gas dynamics does not have, and what stands in for it:
//!
//! - **Collector**: a chamber of the primaries' combined area times one primary
//!   bore, then a duct tapering from that area to the outlet over the taper
//!   length. A junction holds no momentum, so no pulse is carried past its
//!   neighbours; see [`gas_junction`](crate::physics::gas_junction).
//! - **H-pipe**: a tee on each bank and a balance duct of
//!   [`BALANCE_PIPE_LENGTH`] between them.
//! - **X-pipe**: the same two tees, joined by a duct of the window's area as
//!   long as the opening's inertia, [`window_length`], or two cells where that
//!   is longer. Each pipe runs straight on, so a pulse crosses the less the
//!   higher its frequency.
//! - **180-degree bundle**: one four-way chamber at the collector outlet, which
//!   mixes the banks completely. Banks beyond the first two have no partner in
//!   any crossover and run straight through.
//! - **Turbine**: two cells at the housing's throat area. It restricts and
//!   dumps the jet but takes no work out, and its scrolls are not told apart.
//! - **Expansion chamber**: ducts of the chamber's area between sudden steps,
//!   stages joined by one bore of pipe.
//! - **Helmholtz chamber**: a neck duct into a cavity duct as long as the cube
//!   root of its volume. `q` and `resonant_mix` are not used: the damping is
//!   whatever the gas does.
//! - **Absorptive silencer**: its core, exchanging gas with the packed annulus
//!   round it through a resistance; see
//!   [`gas_elements`](crate::physics::gas_elements). The Sabine absorption
//!   coefficient is the linear path's and is not used here.
//! - **Bend**: the pipe is as long as its centreline, and the bend's published
//!   loss is taken from the flow along its arc; see
//!   [`gas_elements`](crate::physics::gas_elements).
//! - **Catalyst**: two cones and a duct of the substrate's open area with the
//!   channels' resistance; see [`gas_elements`](crate::physics::gas_elements).
//! - **Shared muffler**: packed tubes into and out of one chamber; see
//!   [`muffler`](self).
//! - **Open end**: the tailpipe is lengthened by the end correction and ends on
//!   the ambient pressure, so it reflects everything. The loss to radiation is
//!   missing inside the pipe.

use crate::materials::Wall;
use crate::physics::gas_duct::{Boundary, End, Gas, GasDuct, Primitive};
use crate::physics::gas_elements::channel_diameter;
use crate::physics::gas_exhaust::walls::{Part, ShellRun};
use crate::physics::gas_junction::{GasNetwork, Port};
use crate::physics::plumbing::{Crossover, ExhaustSystem, PipeSection, Silencer};

mod muffler;

pub use muffler::chamber_volume;

/// Length of an H-pipe's balance tube [m].
pub const BALANCE_PIPE_LENGTH: f64 = 0.25;

/// End correction of each face of an opening in a wall, per radius [-].
const WINDOW_END_CORRECTION: f64 = 0.85;

/// The inertial length of an X-pipe's window of `area` m^2 [m]: an orifice of no
/// thickness, so its two end corrections and nothing between them.
pub fn window_length(area: f64) -> f64 {
    WINDOW_END_CORRECTION * bore(area)
}

/// Grid and layout choices that are not part of the exhaust's geometry.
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

/// The ambient the tailpipes open onto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ambient {
    /// Pressure [Pa].
    pub pressure: f64,
    /// Temperature [K].
    pub temperature: f64,
}

/// Which wall temperature and share of the flow a duct has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Station {
    /// The primary of this cylinder.
    Primary(usize),
    /// Between the collector and the silencers.
    Collector,
    /// The silencers and the tailpipe.
    Tail,
}

/// A duct and where it sits.
#[derive(Debug, Clone, Copy)]
pub struct DuctInfo {
    pub duct: usize,
    pub station: Station,
    /// Mean bore [m].
    pub diameter: f64,
    /// Share of the engine's mean flow it carries, past the primaries [-].
    pub share: f64,
}

/// A built exhaust.
#[derive(Debug, Clone)]
pub struct ExhaustDucts {
    pub network: GasNetwork,
    /// The network's valve for each cylinder.
    pub valves: Vec<usize>,
    /// Each cylinder's primary duct; the valve is on its left end.
    pub primaries: Vec<usize>,
    /// Each mouth's tailpipe duct, whose right end it is: one a bank, or one
    /// for each outlet of a shared muffler.
    pub tailpipes: Vec<usize>,
    pub ducts: Vec<DuctInfo>,
    /// The ducts with a shell of their own, in the order built.
    pub shells: Vec<ShellRun>,
    /// The tube ends that open into a space the flow separates on entering
    /// from: a muffler's chamber, or the open air at a mouth.
    pub entries: Vec<Port>,
}

/// What waits to be connected to the next duct of a bank.
#[derive(Debug, Clone)]
struct Pending {
    ports: Vec<Port>,
    /// How far along the exhaust from the port [m].
    at: f64,
    /// Chamber volume where more than two ends meet [m^3].
    volume: f64,
}

impl Pending {
    fn end(port: Port, at: f64) -> Self {
        Self {
            ports: vec![port],
            volume: 0.0,
            at,
        }
    }
}

struct Builder {
    network: GasNetwork,
    gas: Gas,
    grid: Grid,
    ambient: Ambient,
    ducts: Vec<DuctInfo>,
    banks: usize,
    entries: Vec<Port>,
    shells: Vec<ShellRun>,
    /// What the next ducts are inside, where they have a shell of their own,
    /// and on which branch.
    shell: Option<(Part, Wall)>,
    branch: usize,
    /// Where the next duct starts along the exhaust [m].
    at: f64,
}

fn bore(area: f64) -> f64 {
    2.0 * (area / std::f64::consts::PI).sqrt()
}

impl Builder {
    /// A duct whose area runs linearly from `from` to `to`, filled with burnt
    /// gas at rest at the ambient pressure and `temperature`.
    fn duct(
        &mut self,
        length: f64,
        from: f64,
        to: f64,
        station: Station,
        temperature: f64,
    ) -> usize {
        let cells = self.cells(length);
        let areas: Vec<f64> = (0..=cells)
            .map(|i| from + (to - from) * i as f64 / cells as f64)
            .collect();
        self.filled(
            length,
            &areas,
            bore(0.5 * (from + to)),
            station,
            temperature,
        )
    }

    fn cells(&self, length: f64) -> usize {
        ((length / self.grid.cell_length).round() as usize).max(2)
    }

    /// A duct of the shape of a pipe's sections, all of them in one.
    fn shaped(&mut self, pipe: &PipeSection, station: Station, temperature: f64) -> usize {
        let areas = pipe.face_areas(self.cells(pipe.length));
        let id = self.filled(pipe.length, &areas, pipe.diameter(), station, temperature);
        for bend in pipe.bends() {
            self.network.add_bend(id, bend);
        }
        id
    }

    fn filled(
        &mut self,
        length: f64,
        areas: &[f64],
        diameter: f64,
        station: Station,
        temperature: f64,
    ) -> usize {
        let mut duct = GasDuct::new(length, areas, self.gas);
        duct.set_cfl(self.grid.cfl);
        duct.fill(Primitive {
            density: self.gas.density(self.ambient.pressure, temperature, 1.0),
            velocity: 0.0,
            pressure: self.ambient.pressure,
            burned_fraction: 1.0,
        });
        let id = self.network.add_duct(duct);
        if let Some((part, wall)) = self.shell {
            self.shells.push(ShellRun {
                duct: id,
                part,
                branch: self.branch,
                wall,
                diameter,
                length,
                from: self.at,
            });
        }
        self.ducts.push(DuctInfo {
            duct: id,
            station,
            diameter,
            share: 1.0 / self.banks as f64,
        });
        id
    }

    /// Sets the share of the flow the last duct made carries.
    fn share_last(&mut self, share: f64) {
        if let Some(info) = self.ducts.last_mut() {
            info.share = share;
        }
    }

    /// Connects what is pending to a duct's left end.
    fn connect(&mut self, pending: &Pending, port: Port) {
        match pending.ports.as_slice() {
            [only] => self.network.join(*only, port),
            many => {
                let mut ports = many.to_vec();
                ports.push(port);
                self.network.add_junction(pending.volume, &ports);
            }
        }
    }

    /// Puts a duct after what is pending, and leaves its far end pending.
    fn append(
        &mut self,
        pending: &mut Pending,
        length: f64,
        from: f64,
        to: f64,
        station: Station,
        temperature: f64,
    ) -> usize {
        self.at = pending.at;
        let id = self.duct(length, from, to, station, temperature);
        self.connect(pending, (id, End::Left));
        *pending = Pending::end((id, End::Right), self.at + length);
        id
    }

    fn pipe(
        &mut self,
        pending: &mut Pending,
        length: f64,
        area: f64,
        station: Station,
        temperature: f64,
    ) -> usize {
        self.append(pending, length, area, area, station, temperature)
    }

    /// [`append`](Self::append) for a pipe given by its sections.
    fn run(
        &mut self,
        pending: &mut Pending,
        pipe: &PipeSection,
        station: Station,
        temperature: f64,
    ) -> usize {
        self.at = pending.at;
        let id = self.shaped(pipe, station, temperature);
        self.connect(pending, (id, End::Left));
        *pending = Pending::end((id, End::Right), self.at + pipe.length);
        id
    }

    /// Hangs a side branch off the chain: the next duct joins it in a chamber
    /// of one bore of the run.
    fn tee(&mut self, pending: &mut Pending, branch: Port, run_area: f64) {
        assert_eq!(pending.ports.len(), 1, "one branch at a time");
        pending.ports.push(branch);
        pending.volume = run_area * bore(run_area);
    }

    /// Joins two banks by a duct of `length` and `area` from a tee on each,
    /// and leaves one bore of pipe beyond each tee, so that what follows has a
    /// single end to start from.
    #[allow(clippy::too_many_arguments)]
    fn link(
        &mut self,
        banks: [&mut Pending; 2],
        length: f64,
        area: f64,
        run_area: f64,
        station: Station,
        temperature: f64,
    ) {
        self.branch = 0;
        let link = self.duct(length, area, area, station, temperature);
        for (branch, (pending, end)) in banks.into_iter().zip([End::Left, End::Right]).enumerate() {
            self.branch = branch;
            self.tee_after_run(pending, (link, end), run_area, station, temperature);
            self.pipe(pending, bore(run_area), run_area, station, temperature);
        }
    }

    /// The run to the crossover, and the crossover, at the end of each bank's
    /// chain so far.
    fn crossover(
        &mut self,
        chains: &mut [Option<Pending>],
        exhaust: &ExhaustSystem,
        station: Station,
        temperature: f64,
    ) {
        let outlet = exhaust.collector.outlet_area;
        let position = match exhaust.crossover {
            Crossover::None | Crossover::Balance180 => 0.0,
            Crossover::HPipe { position, .. } | Crossover::XPipe { position, .. } => position,
        };
        if position > 0.0 {
            for (branch, pending) in chains.iter_mut().enumerate() {
                if let Some(pending) = pending {
                    self.branch = branch;
                    self.pipe(pending, position, outlet, station, temperature);
                }
            }
        }
        let [Some(first), Some(second), ..] = chains else {
            return;
        };
        let pair = [first, second];
        match exhaust.crossover {
            Crossover::None => {}
            Crossover::HPipe { area, .. } => {
                let length = BALANCE_PIPE_LENGTH;
                self.link(pair, length, area, outlet, station, temperature);
            }
            Crossover::XPipe { window_area, .. } => {
                let area = window_area.unwrap_or(outlet);
                let length = window_length(area).max(2.0 * self.grid.cell_length);
                self.link(pair, length, area, outlet, station, temperature);
            }
            Crossover::Balance180 => {
                let lead = bore(outlet);
                let at = pair[0].at.max(pair[1].at);
                let out = [0, 1].map(|branch| {
                    (self.branch, self.at) = (branch, at);
                    self.duct(lead, outlet, outlet, station, temperature)
                });
                let mut ports = [pair[0].ports.as_slice(), pair[1].ports.as_slice()].concat();
                ports.extend(out.map(|d| (d, End::Left)));
                self.network
                    .add_junction(2.0 * outlet * bore(outlet), &ports);
                for (pending, d) in pair.into_iter().zip(out) {
                    *pending = Pending::end((d, End::Right), at + lead);
                }
            }
        }
    }

    /// Packing round a duct's perforated wall, where there is any.
    fn line(&mut self, duct: usize, depth: f64) {
        if depth > 0.0 {
            self.network.add_lining(duct, depth);
            // The shell is outside the packing.
            if let Some(shell) = self.shells.last_mut().filter(|run| run.duct == duct) {
                shell.diameter += 2.0 * depth;
            }
        }
    }

    fn silencer(
        &mut self,
        pending: &mut Pending,
        silencer: &Silencer,
        area: f64,
        temperature: f64,
    ) {
        let station = Station::Tail;
        match silencer {
            // Both banks end in it, so it is built once, by [`build`].
            Silencer::SharedMuffler(_) => {}
            Silencer::Straight => {}
            Silencer::Pipe(pipe) => {
                self.run(pending, pipe, station, temperature);
            }
            Silencer::Catalyst {
                length,
                area: face,
                cells_per_square_inch,
                open_area_ratio,
            } => {
                let open = face * open_area_ratio.clamp(0.1, 1.0);
                // Cones of 15 degrees half angle from the pipe to the can.
                let cone =
                    ((bore(*face) - bore(area)).abs() / (2.0 * 0.268)).max(self.grid.cell_length);
                self.append(pending, cone, area, *face, station, temperature);
                let substrate = self.pipe(pending, *length, open, station, temperature);
                // Its channels' laminar friction is the element's; the pipe
                // wall's own, and its cooling, do not apply.
                self.ducts.pop();
                // The can is round the whole face.
                if let Some(run) = self.shells.last_mut() {
                    run.diameter = bore(*face);
                }
                self.network.add_monolith(
                    substrate,
                    channel_diameter(*cells_per_square_inch, *open_area_ratio),
                );
                self.append(pending, cone, *face, area, station, temperature);
            }
            Silencer::ExpansionChamber {
                length,
                area_ratio,
                stages,
            } => {
                let chamber = area * area_ratio.max(1.0);
                for _ in 0..(*stages).max(1) {
                    self.pipe(pending, *length, chamber, station, temperature);
                    self.pipe(pending, bore(area), area, station, temperature);
                }
            }
            Silencer::Absorptive {
                length,
                area: core,
                packing_thickness,
                packing_absorption: _,
            } => {
                let id = self.pipe(pending, *length, *core, station, temperature);
                self.line(id, *packing_thickness);
            }
            Silencer::QuarterWaveStub {
                length,
                area: branch,
            } => {
                // Its far end stays the closed wall a new duct has.
                let stub = self.duct(*length, *branch, *branch, station, temperature);
                self.tee_after_run(pending, (stub, End::Left), area, station, temperature);
            }
            Silencer::Helmholtz(geometry) => {
                let neck = geometry.neck_area;
                let side = geometry.chamber_volume.cbrt();
                let across = geometry.chamber_volume / side;
                let n = self.duct(geometry.neck_length, neck, neck, station, temperature);
                let cavity = self.duct(side, across, across, station, temperature);
                self.network.join((n, End::Right), (cavity, End::Left));
                self.tee_after_run(pending, (n, End::Left), area, station, temperature);
            }
        }
    }

    /// A tee needs a run coming in; where the chain already ends in a chamber,
    /// one bore of pipe separates the two.
    fn tee_after_run(
        &mut self,
        pending: &mut Pending,
        branch: Port,
        area: f64,
        station: Station,
        temperature: f64,
    ) {
        if pending.ports.len() > 1 {
            self.pipe(pending, bore(area), area, station, temperature);
        }
        self.tee(pending, branch, area);
    }
}

/// Builds the network for an engine whose cylinder `i` exhausts into bank
/// `banks[i]`. `open_cutout` bypasses the silencers of a system that has a
/// cutout fitted.
pub fn build(
    exhaust: &ExhaustSystem,
    banks: &[usize],
    gas: impl Into<Gas>,
    ambient: Ambient,
    grid: Grid,
    open_cutout: bool,
) -> ExhaustDucts {
    let gas = gas.into();
    let bank_count = banks.iter().max().map_or(1, |b| b + 1);
    let mut b = Builder {
        network: GasNetwork::new(gas),
        gas,
        grid,
        ambient,
        ducts: Vec::new(),
        banks: bank_count,
        entries: Vec::new(),
        shells: Vec::new(),
        shell: None,
        branch: 0,
        at: 0.0,
    };
    let outlet = exhaust.collector.outlet_area;

    let mut valves = vec![0; banks.len()];
    let mut primaries = vec![0; banks.len()];
    let mut heads: Vec<Vec<(Port, PipeSection)>> = vec![Vec::new(); bank_count];
    for (cylinder, &bank) in banks.iter().enumerate() {
        let spec = if exhaust.primaries.is_empty() {
            PipeSection::from_diameter(0.45, 0.040, 850.0)
        } else {
            exhaust.primaries[cylinder % exhaust.primaries.len()]
        };
        b.shell = Some((Part::Header, spec.wall.unwrap_or_else(Wall::standard)));
        b.branch = bank;
        let id = b.shaped(&spec, Station::Primary(cylinder), spec.wall_temperature);
        valves[cylinder] = b.network.add_valve((id, End::Left));
        primaries[cylinder] = id;
        heads[bank].push(((id, End::Right), spec));
    }

    let warm = exhaust
        .primaries
        .first()
        .map_or(850.0, |p| p.wall_temperature);
    let cool = exhaust.tailpipe.wall_temperature;

    let collector = exhaust.shells.collector.unwrap_or_else(Wall::standard);
    // The crossover's own pipes are of the collector's metal.
    let crossing = Some((Part::Pipe, collector));
    // The shell round silencer `i` of the list.
    let shell_of = |i: usize, silencer: &Silencer| {
        let stated = exhaust.shells.silencers.get(i).copied().flatten();
        let (part, wall) = match silencer {
            Silencer::Pipe(pipe) => (Part::Pipe, pipe.wall),
            Silencer::Catalyst { .. } => (Part::Catalyst, stated),
            _ => (Part::Silencer(i), stated),
        };
        Some((part, wall.unwrap_or_else(Wall::standard)))
    };

    // Collectors.
    let mut chains: Vec<Option<Pending>> = heads
        .iter()
        .enumerate()
        .map(|(branch, head)| {
            if head.is_empty() {
                return None;
            }
            let area: f64 = head.iter().map(|(_, p)| p.outlet_area()).sum();
            let primary_bore = bore(area / head.len() as f64);
            let mut pending = Pending {
                ports: head.iter().map(|(port, _)| *port).collect(),
                volume: area * primary_bore,
                at: head.iter().map(|(_, p)| p.length).fold(0.0, f64::max),
            };
            let from = if head.len() > 1 { area } else { outlet };
            let taper = exhaust.collector.taper_length.max(grid.cell_length);
            (b.shell, b.branch) = (Some((Part::Collector, collector)), branch);
            b.append(&mut pending, taper, from, outlet, Station::Collector, warm);
            Some(pending)
        })
        .collect();

    // Turbine, secondaries and the silencers each bank has to itself, then a
    // shared muffler if there is one, and what follows it on each way out.
    let tail = exhaust.tailpipe;
    let bypass = open_cutout && exhaust.cutout_fitted;
    let silencers: &[Silencer] = if bypass { &[] } else { &exhaust.silencers };
    let shared = silencers
        .iter()
        .position(|s| matches!(s, Silencer::SharedMuffler(_)));
    let (before, after) = silencers.split_at(shared.unwrap_or(silencers.len()));
    // Behind a cut-out, or in an open system, there is no silencer to sit
    // behind, and the crossover's distance counts from what is left.
    let behind = match exhaust.crossover {
        Crossover::HPipe {
            after_silencers, ..
        }
        | Crossover::XPipe {
            after_silencers, ..
        } => after_silencers.min(before.len()),
        Crossover::None | Crossover::Balance180 => 0,
    };
    if behind == 0 {
        b.shell = crossing;
        b.crossover(&mut chains, exhaust, Station::Collector, warm);
    }
    for (branch, pending) in chains.iter_mut().enumerate() {
        let Some(pending) = pending else { continue };
        b.branch = branch;
        if let Some(turbine) = &exhaust.turbine {
            b.shell = Some((Part::Collector, collector));
            let throat = outlet * turbine.throat_area_ratio();
            b.pipe(
                pending,
                2.0 * grid.cell_length,
                throat,
                Station::Collector,
                warm,
            );
        }
        for section in &exhaust.secondary {
            b.shell = Some((Part::Pipe, section.wall.unwrap_or_else(Wall::standard)));
            b.run(
                pending,
                section,
                Station::Collector,
                section.wall_temperature,
            );
        }
        for (i, silencer) in before[..behind].iter().enumerate() {
            b.shell = shell_of(i, silencer);
            b.silencer(pending, silencer, outlet, cool);
        }
    }
    if behind > 0 {
        b.shell = crossing;
        b.crossover(&mut chains, exhaust, Station::Tail, cool);
    }
    for (branch, pending) in chains.iter_mut().enumerate() {
        let Some(pending) = pending else { continue };
        b.branch = branch;
        for (i, silencer) in before.iter().enumerate().skip(behind) {
            b.shell = shell_of(i, silencer);
            b.silencer(pending, silencer, outlet, cool);
        }
    }
    let mut chains: Vec<Pending> = chains.into_iter().flatten().collect();
    let mut after = after.iter();
    if let Some(silencer @ Silencer::SharedMuffler(muffler)) = after.next() {
        let shell = shell_of(before.len(), silencer);
        chains = b.muffler(chains, muffler, shell, cool);
    }
    let after = after.as_slice();
    let mouths = chains.len();
    let mut tailpipes = Vec::with_capacity(mouths);
    let first_after = silencers.len() - after.len();
    for (branch, pending) in chains.iter_mut().enumerate() {
        b.branch = branch;
        let first = b.ducts.len();
        for (i, silencer) in after.iter().enumerate() {
            b.shell = shell_of(first_after + i, silencer);
            b.silencer(pending, silencer, outlet, cool);
        }
        b.shell = Some((Part::Tail, tail.wall.unwrap_or_else(Wall::standard)));
        let id = b.run(pending, &tail, Station::Tail, cool);
        for info in &mut b.ducts[first..] {
            info.share = 1.0 / mouths as f64;
        }
        b.network.duct_mut(id).set_boundary(
            End::Right,
            Boundary::Open {
                pressure: ambient.pressure,
                temperature: ambient.temperature,
                burned_fraction: 0.0,
            },
        );
        // The air outside lengthens the pipe and takes the sound out of it.
        b.network
            .duct_mut(id)
            .set_radiation(End::Right, exhaust.tailpipe_flanged);
        b.entries.push((id, End::Right));
        tailpipes.push(id);
    }

    ExhaustDucts {
        network: b.network,
        valves,
        primaries,
        tailpipes,
        ducts: b.ducts,
        shells: b.shells,
        entries: b.entries,
    }
}
