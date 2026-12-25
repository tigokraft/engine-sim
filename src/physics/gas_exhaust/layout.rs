//! From [`ExhaustSystem`] geometry to ducts: the system written out as a
//! [`Layout`], and the built layout as the [`ExhaustDucts`] the rest of the
//! exhaust uses.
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
//!   The channels' laminar friction is the element's, so the substrate has no
//!   pipe wall friction or cooling of its own.
//! - **Shared muffler**, the one both banks end in: each bank's pipe runs into
//!   a perforated, packed tube inside the shell and empties into the common
//!   chamber; each outlet leaves the chamber through a packed tube of its own
//!   and ends in a tailpipe. The chamber is a duct along the box, so that waves
//!   cross it, between two junctions where the tubes open into it. What the
//!   tubes and their packing take up is taken off the volume.
//! - **Open end**: a radiating mouth on the ambient pressure: the air outside
//!   lengthens the pipe and takes the sound out of it.
//!
//! # The layout
//!
//! See [`pipework::build`](crate::physics::pipework::build) for the order a
//! layout is built in; the order parts and joins are written in here is part of
//! what is built.
//!
//! - Pipes are added along the way the gas goes. A stub, neck, cavity or link
//!   pipe comes before the lead pipe a tee may need after it.
//! - A plain pipe is a [`Profile::Taper`], even where both areas are the same.
//!   A pipe given by sections is [`Pipe::new`] of the section. Both start
//!   filled with burnt gas at one temperature, which is the pipe's wall
//!   temperature too. Its wall is its shell's. A muffler's tubes have no shell
//!   and get no wall, and [`Built`] does not carry it.
//! - Chambers are added as the pipes after them are connected. A tee's port 1
//!   is the run coming in, 2 the branch, 3 the run going on.
//! - A valve part per cylinder, in the order of `banks`: side exhaust, port 0,
//!   share 1, its `cylinder` the cylinder's `positions` entry.
//! - A duct end left unconnected (stub and cavity) gets a [`Kind::Closed`].
//! - A tailpipe's right end gets a mouth: flanged as `tailpipe_flanged`, entry
//!   loss 0, radiating. Mouths are in the order of the ways out.
//! - Bends come from the section's shape, lining from `packing_depth` (set only
//!   where the depth is above 0), the monolith from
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
//!   second `SharedMuffler` is silently ignored.
//! - `Straight` adds nothing. A cut-out (`open_cutout && cutout_fitted`) drops
//!   every silencer. `after_silencers` is at most the number before the muffler.
//! - A silencer's pipes are filled at `cool`, a stated `Silencer::Pipe`'s too;
//!   a secondary at its own wall temperature; the turbine and a crossover ahead
//!   of the silencers at `warm`, one behind them at `cool`.
//!
//! # The table
//!
//! [`Row::station`]: `Primary` for the primaries; `Collector` for the
//! collector, the turbine, the secondaries and a crossover ahead of the
//! silencers; `Tail` for the rest. The catalyst's substrate has none, being
//! left out of [`ExhaustDucts::ducts`].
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
//! - `from`: a running start that only some pipes set. It is 0 for the
//!   primaries. A pipe put on a chain sets it to where the chain has got to (at
//!   first the longest primary) and moves the chain on by its length. Stubs,
//!   necks, cavities and link ducts are on no chain and keep the last value
//!   set, stale as it is. The 180 degree ducts and the muffler chamber set
//!   it to the farther of the chains; the outlet tubes keep the chamber's, and
//!   their ways start at `at + muffler.length + tube.length`.

use crate::materials::Wall;
use crate::physics::gas_duct::{End, Gas};
use crate::physics::gas_elements::channel_diameter;
use crate::physics::gas_exhaust::ducts::{DuctInfo, ExhaustDucts, Station};
use crate::physics::gas_exhaust::walls::{self, ShellRun};
use crate::physics::pipework::{
    self,
    build::{bore, Ambient, Built, Grid},
    Fill, Kind, Layout, Mouth, Pipe, Profile, Side, Valve,
};
use crate::physics::plumbing::{
    Crossover, ExhaustSystem, Muffler, MufflerTube, PipeSection, Silencer,
};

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

/// Share of a muffler's chamber at each of its ends [-].
const END_SHARE: f64 = 0.15;
/// The least of the shell's volume left as open chamber [-].
const LEAST_CHAMBER: f64 = 0.2;

/// Length of an H-pipe's balance tube [m].
pub const BALANCE_PIPE_LENGTH: f64 = 0.25;

/// End correction of each face of an opening in a wall, per radius [-].
const WINDOW_END_CORRECTION: f64 = 0.85;

/// The inertial length of an X-pipe's window of `area` m^2 [m]: an orifice of no
/// thickness, so its two end corrections and nothing between them.
pub fn window_length(area: f64) -> f64 {
    WINDOW_END_CORRECTION * bore(area)
}

/// Volume a tube and its packing take out of the shell [m^3].
fn envelope(tube: &MufflerTube) -> f64 {
    let shell = tube.diameter + 2.0 * tube.packing_thickness;
    std::f64::consts::FRAC_PI_4 * shell * shell * tube.length
}

/// Gas volume of the open chamber of a muffler fed by `inlets` pipes [m^3].
pub fn chamber_volume(muffler: &Muffler, inlets: usize) -> f64 {
    let tubes = inlets as f64 * envelope(&muffler.inlet)
        + muffler.outlets.max(1) as f64 * envelope(&muffler.outlet);
    (muffler.volume - tubes).max(LEAST_CHAMBER * muffler.volume)
}

/// A port of the part at `part`, as [`Layout::join`] takes it.
fn port(part: usize, name: &str) -> String {
    format!("{part}.{name}")
}

/// What waits to be connected to the next pipe of a bank.
struct Pending {
    ports: Vec<String>,
    /// How far along the exhaust from the port [m].
    at: f64,
    /// Chamber volume where more than two ends meet [m^3].
    volume: f64,
}

impl Pending {
    fn end(port: String, at: f64) -> Self {
        Self {
            ports: vec![port],
            at,
            volume: 0.0,
        }
    }
}

/// The layout so far. Each part is named by its place in it.
struct Builder {
    layout: Layout,
    rows: Vec<Row>,
    cell: f64,
    /// Share of the flow a pipe has unless said otherwise.
    share: f64,
    shell: Option<(walls::Part, Wall)>,
    branch: usize,
    /// Where the next pipe starts along the exhaust [m].
    at: f64,
}

impl Builder {
    fn add(&mut self, kind: Kind, row: Row) -> usize {
        let part = self.rows.len();
        self.layout.add(&part.to_string(), kind);
        self.rows.push(row);
        part
    }

    fn chamber(&mut self, volume: f64, ends: &[String]) {
        let kind = Kind::Chamber {
            volume,
            ports: ends.len(),
        };
        let chamber = self.add(kind, Row::default());
        for (i, end) in ends.iter().enumerate() {
            self.layout.join(&port(chamber, &(i + 1).to_string()), end);
        }
    }

    /// A part with one port on a pipe's end.
    fn cap(&mut self, kind: Kind, end: &str) {
        let cap = self.add(kind, Row::default());
        self.layout.join(&port(cap, "a"), end);
    }

    /// A pipe inside the present shell, where there is one.
    fn lay(&mut self, mut pipe: Pipe, station: Station) -> usize {
        pipe.wall = self.shell.map(|(_, wall)| wall);
        let shell = self.shell.map(|(part, wall)| Shell {
            part,
            branch: self.branch,
            wall,
            diameter: None,
            from: self.at,
        });
        let row = Row {
            station: Some(station),
            share: self.share,
            shell,
            entry: None,
        };
        self.add(Kind::Pipe(pipe), row)
    }

    fn duct(&mut self, length: f64, from: f64, to: f64, station: Station, t: f64) -> usize {
        let fill = Fill {
            temperature: t,
            burnt: 1.0,
        };
        self.lay(Pipe::taper(length, from, to, t, fill), station)
    }

    fn shaped(&mut self, section: &PipeSection, station: Station, t: f64) -> usize {
        let fill = Fill {
            temperature: t,
            burnt: 1.0,
        };
        let pipe = Pipe {
            wall_temperature: t,
            ..Pipe::new(*section, fill)
        };
        self.lay(pipe, station)
    }

    fn connect(&mut self, pending: &Pending, end: String) {
        match pending.ports.as_slice() {
            [only] => self.layout.join(only, &end),
            many => {
                let mut ends = many.to_vec();
                ends.push(end);
                self.chamber(pending.volume, &ends);
            }
        }
    }

    /// Puts a pipe after what is pending, and leaves its far end pending.
    fn append(
        &mut self,
        pending: &mut Pending,
        length: f64,
        from: f64,
        to: f64,
        station: Station,
        t: f64,
    ) -> usize {
        self.at = pending.at;
        let id = self.duct(length, from, to, station, t);
        self.connect(pending, port(id, "a"));
        *pending = Pending::end(port(id, "b"), self.at + length);
        id
    }

    fn pipe(
        &mut self,
        pending: &mut Pending,
        length: f64,
        area: f64,
        station: Station,
        t: f64,
    ) -> usize {
        self.append(pending, length, area, area, station, t)
    }

    /// [`append`](Self::append) for a pipe given by its sections.
    fn run(
        &mut self,
        pending: &mut Pending,
        section: &PipeSection,
        station: Station,
        t: f64,
    ) -> usize {
        self.at = pending.at;
        let id = self.shaped(section, station, t);
        self.connect(pending, port(id, "a"));
        *pending = Pending::end(port(id, "b"), self.at + section.length);
        id
    }

    /// A tee needs a run coming in; where the chain already ends in a chamber,
    /// one bore of pipe separates the two.
    fn tee_after_run(
        &mut self,
        pending: &mut Pending,
        branch: String,
        area: f64,
        station: Station,
        t: f64,
    ) {
        if pending.ports.len() > 1 {
            self.pipe(pending, bore(area), area, station, t);
        }
        assert_eq!(pending.ports.len(), 1, "one branch at a time");
        pending.ports.push(branch);
        pending.volume = area * bore(area);
    }

    fn link(
        &mut self,
        banks: [&mut Pending; 2],
        length: f64,
        area: f64,
        run_area: f64,
        station: Station,
        t: f64,
    ) {
        self.branch = 0;
        let link = self.duct(length, area, area, station, t);
        for (branch, (pending, end)) in banks.into_iter().zip(["a", "b"]).enumerate() {
            self.branch = branch;
            self.tee_after_run(pending, port(link, end), run_area, station, t);
            self.pipe(pending, bore(run_area), run_area, station, t);
        }
    }

    fn crossover(
        &mut self,
        chains: &mut [Option<Pending>],
        exhaust: &ExhaustSystem,
        station: Station,
        t: f64,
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
                    self.pipe(pending, position, outlet, station, t);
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
                self.link(pair, BALANCE_PIPE_LENGTH, area, outlet, station, t);
            }
            Crossover::XPipe { window_area, .. } => {
                let area = window_area.unwrap_or(outlet);
                let length = window_length(area).max(2.0 * self.cell);
                self.link(pair, length, area, outlet, station, t);
            }
            Crossover::Balance180 => {
                let lead = bore(outlet);
                let at = pair[0].at.max(pair[1].at);
                let out = [0, 1].map(|branch| {
                    (self.branch, self.at) = (branch, at);
                    self.duct(lead, outlet, outlet, station, t)
                });
                let mut ends = [pair[0].ports.as_slice(), pair[1].ports.as_slice()].concat();
                ends.extend(out.map(|d| port(d, "a")));
                self.chamber(2.0 * outlet * bore(outlet), &ends);
                for (pending, d) in pair.into_iter().zip(out) {
                    *pending = Pending::end(port(d, "b"), at + lead);
                }
            }
        }
    }

    /// Packing round a pipe's perforated wall, where there is any.
    fn line(&mut self, part: usize, depth: f64) {
        if depth > 0.0 {
            if let Kind::Pipe(pipe) = &mut self.layout.parts[part].kind {
                pipe.packing_depth = Some(depth);
                // The shell is outside the packing.
                if let (Some(shell), Profile::Taper { area_a, area_b, .. }) =
                    (&mut self.rows[part].shell, pipe.profile)
                {
                    shell.diameter = Some(bore(0.5 * (area_a + area_b)) + 2.0 * depth);
                }
            }
        }
    }

    fn silencer(&mut self, pending: &mut Pending, silencer: &Silencer, area: f64, t: f64) {
        let station = Station::Tail;
        match silencer {
            // Both banks end in it, so it is built once, by [`layout`].
            Silencer::SharedMuffler(_) => {}
            Silencer::Straight => {}
            Silencer::Pipe(section) => {
                self.run(pending, section, station, t);
            }
            Silencer::Catalyst {
                length,
                area: face,
                cells_per_square_inch,
                open_area_ratio,
            } => {
                let open = face * open_area_ratio.clamp(0.1, 1.0);
                // Cones of 15 degrees half angle from the pipe to the can.
                let cone = ((bore(*face) - bore(area)).abs() / (2.0 * 0.268)).max(self.cell);
                self.append(pending, cone, area, *face, station, t);
                let substrate = self.pipe(pending, *length, open, station, t);
                self.rows[substrate].station = None;
                // The can is round the whole face.
                if let Some(shell) = &mut self.rows[substrate].shell {
                    shell.diameter = Some(bore(*face));
                }
                if let Kind::Pipe(pipe) = &mut self.layout.parts[substrate].kind {
                    pipe.channel_diameter =
                        Some(channel_diameter(*cells_per_square_inch, *open_area_ratio));
                }
                self.append(pending, cone, *face, area, station, t);
            }
            Silencer::ExpansionChamber {
                length,
                area_ratio,
                stages,
            } => {
                let chamber = area * area_ratio.max(1.0);
                for _ in 0..(*stages).max(1) {
                    self.pipe(pending, *length, chamber, station, t);
                    self.pipe(pending, bore(area), area, station, t);
                }
            }
            Silencer::Absorptive {
                length,
                area: core,
                packing_thickness,
                packing_absorption: _,
            } => {
                let id = self.pipe(pending, *length, *core, station, t);
                self.line(id, *packing_thickness);
            }
            Silencer::QuarterWaveStub {
                length,
                area: branch,
            } => {
                let stub = self.duct(*length, *branch, *branch, station, t);
                self.cap(Kind::Closed, &port(stub, "b"));
                self.tee_after_run(pending, port(stub, "a"), area, station, t);
            }
            Silencer::Helmholtz(geometry) => {
                let neck = geometry.neck_area;
                let side = geometry.chamber_volume.cbrt();
                let across = geometry.chamber_volume / side;
                let n = self.duct(geometry.neck_length, neck, neck, station, t);
                let cavity = self.duct(side, across, across, station, t);
                self.layout.join(&port(n, "b"), &port(cavity, "a"));
                self.cap(Kind::Closed, &port(cavity, "b"));
                self.tee_after_run(pending, port(n, "a"), area, station, t);
            }
        }
    }

    /// One of a muffler's tubes, lined, with its open end in the chamber or
    /// facing it marked.
    fn tube(&mut self, id: usize, tube: &MufflerTube, share: f64, entry: End) {
        self.rows[id].share = share;
        self.rows[id].entry = Some(entry);
        self.line(id, tube.packing_thickness);
    }

    /// Ends every bank's chain in the muffler and returns a chain for each of
    /// its outlets.
    fn muffler(
        &mut self,
        chains: Vec<Pending>,
        muffler: &Muffler,
        shell: Option<(walls::Part, Wall)>,
        t: f64,
    ) -> Vec<Pending> {
        let area_of =
            |tube: &MufflerTube| std::f64::consts::FRAC_PI_4 * tube.diameter * tube.diameter;
        let banks = chains.len();
        let outlets = muffler.outlets.max(1);
        let volume = chamber_volume(muffler, banks);
        let mut inlets = Vec::new();
        let at = chains.iter().map(|chain| chain.at).fold(0.0, f64::max);
        // The tubes are inside the shell: none of their own.
        self.shell = None;
        for mut pending in chains {
            let tube = &muffler.inlet;
            let id = self.pipe(&mut pending, tube.length, area_of(tube), Station::Tail, t);
            self.tube(id, tube, 1.0 / banks as f64, End::Right);
            inlets.extend(pending.ports);
        }
        let across = volume * (1.0 - 2.0 * END_SHARE) / muffler.length;
        (self.shell, self.branch, self.at) = (shell, 0, at);
        let chamber = self.duct(muffler.length, across, across, Station::Tail, t);
        self.shell = None;
        self.rows[chamber].share = 1.0;
        inlets.push(port(chamber, "a"));
        self.chamber(END_SHARE * volume, &inlets);

        let mut leaving = vec![port(chamber, "b")];
        let mut out = Vec::with_capacity(outlets);
        for _ in 0..outlets {
            let tube = &muffler.outlet;
            let area = area_of(tube);
            let id = self.duct(tube.length, area, area, Station::Tail, t);
            self.tube(id, tube, 1.0 / outlets as f64, End::Left);
            leaving.push(port(id, "a"));
            let leaves = at + muffler.length + tube.length;
            out.push(Pending::end(port(id, "b"), leaves));
        }
        self.chamber(END_SHARE * volume, &leaving);
        out
    }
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
    let bank_count = banks.iter().max().map_or(1, |b| b + 1);
    let mut b = Builder {
        layout: Layout::default(),
        rows: Vec::new(),
        cell: grid.cell_length,
        share: 1.0 / bank_count as f64,
        shell: None,
        branch: 0,
        at: 0.0,
    };
    let outlet = exhaust.collector.outlet_area;

    let mut heads: Vec<Vec<(String, PipeSection)>> = vec![Vec::new(); bank_count];
    for (cylinder, &bank) in banks.iter().enumerate() {
        let spec = if exhaust.primaries.is_empty() {
            PipeSection::from_diameter(0.45, 0.040, 850.0)
        } else {
            exhaust.primaries[cylinder % exhaust.primaries.len()]
        };
        b.shell = Some((
            walls::Part::Header,
            spec.wall.unwrap_or_else(Wall::standard),
        ));
        b.branch = bank;
        let id = b.shaped(&spec, Station::Primary(cylinder), spec.wall_temperature);
        let valve = Valve {
            cylinder: positions[cylinder],
            side: Side::Exhaust,
            port: 0,
            share: 1.0,
        };
        b.cap(Kind::Valve(valve), &port(id, "a"));
        heads[bank].push((port(id, "b"), spec));
    }

    let warm = exhaust
        .primaries
        .first()
        .map_or(850.0, |p| p.wall_temperature);
    let cool = exhaust.tailpipe.wall_temperature;

    let collector = exhaust.shells.collector.unwrap_or_else(Wall::standard);
    // The crossover's own pipes are of the collector's metal.
    let crossing = Some((walls::Part::Pipe, collector));
    // The shell round silencer `i` of the list.
    let shell_of = |i: usize, silencer: &Silencer| {
        let stated = exhaust.shells.silencers.get(i).copied().flatten();
        let (part, wall) = match silencer {
            Silencer::Pipe(pipe) => (walls::Part::Pipe, pipe.wall),
            Silencer::Catalyst { .. } => (walls::Part::Catalyst, stated),
            Silencer::Straight
            | Silencer::Helmholtz(_)
            | Silencer::ExpansionChamber { .. }
            | Silencer::Absorptive { .. }
            | Silencer::SharedMuffler(_)
            | Silencer::QuarterWaveStub { .. } => (walls::Part::Silencer(i), stated),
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
                ports: head.iter().map(|(end, _)| end.clone()).collect(),
                volume: area * primary_bore,
                at: head.iter().map(|(_, p)| p.length).fold(0.0, f64::max),
            };
            let from = if head.len() > 1 { area } else { outlet };
            let taper = exhaust.collector.taper_length.max(grid.cell_length);
            (b.shell, b.branch) = (Some((walls::Part::Collector, collector)), branch);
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
    // With no silencer to sit behind, the crossover's distance counts from
    // what is left.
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
            b.shell = Some((walls::Part::Collector, collector));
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
            b.shell = Some((
                walls::Part::Pipe,
                section.wall.unwrap_or_else(Wall::standard),
            ));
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
    let first_after = silencers.len() - after.len();
    for (branch, pending) in chains.iter_mut().enumerate() {
        b.branch = branch;
        let first = b.rows.len();
        for (i, silencer) in after.iter().enumerate() {
            b.shell = shell_of(first_after + i, silencer);
            b.silencer(pending, silencer, outlet, cool);
        }
        b.shell = Some((walls::Part::Tail, tail.wall.unwrap_or_else(Wall::standard)));
        let id = b.run(pending, &tail, Station::Tail, cool);
        for (row, part) in b.rows[first..].iter_mut().zip(&b.layout.parts[first..]) {
            if matches!(part.kind, Kind::Pipe(_)) {
                row.share = 1.0 / mouths as f64;
            }
        }
        b.rows[id].entry = Some(End::Right);
        let mouth = Mouth {
            flanged: exhaust.tailpipe_flanged,
            entry_loss: 0.0,
            radiates: true,
        };
        b.cap(Kind::Mouth(mouth), &port(id, "b"));
    }

    let table = Table {
        rows: b.rows,
        positions: positions.to_vec(),
    };
    (b.layout, table)
}

/// The network of `exhaust` for an engine whose cylinder `i` exhausts into
/// bank `banks[i]` and fires `positions[i]`th: [`layout`], built and read
/// back by [`ducts`].
pub fn build(
    exhaust: &ExhaustSystem,
    banks: &[usize],
    positions: &[usize],
    gas: impl Into<Gas>,
    ambient: Ambient,
    grid: Grid,
    open_cutout: bool,
) -> Result<ExhaustDucts, String> {
    let (layout, table) = layout(exhaust, banks, positions, grid, open_cutout);
    let built = pipework::build::build(&layout, banks.len(), gas, ambient, grid)?;
    Ok(ducts(built, &table))
}

/// The built layout as [`ExhaustDucts`]. Cylinder `i`'s valve is the one whose
/// `cylinder` is `table.positions[i]`, and its primary the duct of station
/// `Primary(i)`. Tailpipes are the mouths' ducts. Ducts, shells and entries are
/// in the order of the ducts.
pub fn ducts(built: Built, table: &Table) -> ExhaustDucts {
    let cylinders = table.positions.len();
    let mut primaries = vec![0; cylinders];
    let mut infos = Vec::new();
    let mut shells = Vec::new();
    let mut entries = Vec::new();
    for (id, duct) in built.ducts.iter().enumerate() {
        let row = &table.rows[duct.part];
        if let Some(station) = row.station {
            if let Station::Primary(cylinder) = station {
                primaries[cylinder] = id;
            }
            infos.push(DuctInfo {
                duct: id,
                station,
                diameter: duct.bore,
                share: row.share,
            });
        }
        if let Some(shell) = row.shell {
            shells.push(ShellRun {
                duct: id,
                part: shell.part,
                branch: shell.branch,
                wall: shell.wall,
                diameter: shell.diameter.unwrap_or(duct.bore),
                length: duct.length,
                from: shell.from,
            });
        }
        if let Some(end) = row.entry {
            entries.push((id, end));
        }
    }
    let mut valves = vec![0; cylinders];
    for (valve, &position) in valves.iter_mut().zip(&table.positions) {
        let built_valve = built.valves.iter().find(|v| v.cylinder == position);
        *valve = built_valve.expect("a valve for every cylinder").id;
    }
    ExhaustDucts {
        network: built.network,
        valves,
        primaries,
        tailpipes: built.mouths.iter().map(|mouth| mouth.at.0).collect(),
        ducts: infos,
        shells,
        entries,
    }
}

#[cfg(test)]
mod tests;
