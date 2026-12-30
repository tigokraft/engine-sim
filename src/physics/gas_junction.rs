//! Ducts connected to each other and stepped together.
//!
//! Like [`gas_duct`](super::gas_duct), **not yet wired into the engine**.
//!
//! A [`GasNetwork`] owns its ducts and advances them in lockstep: every duct
//! takes the same substep, and whatever joins two ends is solved afresh inside
//! it from the half-step face states of both sides. All gas in a network has
//! the same properties.
//!
//! # Two-duct joints
//!
//! Ducts of equal end area share one HLLC face, and each limits its slope
//! against the other's end cell, so the joint is the same arithmetic as the
//! inside of one long duct.
//!
//! An area step is a node with no volume. Its stagnation state is whatever
//! makes the mass arriving equal the mass leaving, with each duct seeing it as
//! an open end sees its reservoir: gas arriving at the node takes on the node's
//! static pressure and loses its velocity head, gas leaving expands from rest
//! without loss. So a contraction is nearly lossless and an expansion dumps the
//! jet, and mass, total enthalpy and burnt gas cross exactly. Momentum is not
//! balanced: the step's wall takes the difference.
//!
//! # Junctions
//!
//! An N-way junction is the same node given a volume: a well-stirred chamber
//! holding mass, internal energy and burnt gas, which every leg sees as a still
//! reservoir. **It holds no momentum.** A stream entering it is stopped, so its
//! whole velocity head is lost whatever the angle between the pipes, and gas
//! leaves it along each leg from rest with no memory of where it came from: a
//! straight run through a junction loses a head that a real collector would
//! partly keep, and no pulse is steered towards one branch over another.
//! Acoustically, at low frequency, the legs meet at one pressure; the volume
//! adds the compliance `V / (rho c^2)` across them.
//!
//! The chamber is advanced explicitly, so it limits the substep to about
//! `V / sum(A c)`: a very small volume makes the whole network slow. It is
//! advanced at the midpoint in time, as the ducts are: the legs are solved
//! against it, it is taken half a substep on by what they carry, and solved
//! against that they give the fluxes of the whole substep. Forward Euler, with
//! the legs seeing it as the substep starts, would make a chamber and a pipe
//! gain amplitude by `sqrt(1 + (w h)^2)` every substep and ring up by itself.

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

use super::gas_crew::{relax, Crew, Shares};
use super::gas_duct::{
    departing, hllc, mirrored_state, physical_flux, DuctError, End, Flux, Gas, GasDuct, Primitive,
    Settle, State, Still, DEFAULT_CFL, MAX_REJECTIONS, MAX_SUBSTEPS,
};
use super::gas_elements::Elements;
use super::gas_valve::{valve_end_near, ValveCylinder, ValveFlow};
use super::plumbing::BendSpan;

mod restriction;

use restriction::Restriction;

/// One valved duct end.
#[derive(Debug, Clone)]
struct Valve {
    leg: Leg,
    cylinder: ValveCylinder,
    effective_area: f64,
    /// The face pressure last solved and the slope there.
    pressure: f64,
    slope: f64,
    /// Over the last step or advance.
    mean: ValveFlow,
    crossed: ValveFlow,
}

impl Valve {
    /// What crossed in the substep just solved.
    fn substep_flow(&self) -> ValveFlow {
        ValveFlow {
            mass: -self.leg.outward * self.leg.flux.mass,
            energy: -self.leg.outward * self.leg.flux.energy,
            burned: -self.leg.outward * self.leg.flux.burned,
        }
    }
}

/// One end of one duct, named by the duct's index in its network.
pub type Port = (usize, End);

/// One duct end at a node, and what the node last solved for it.
#[derive(Debug, Clone, Copy)]
struct Leg {
    port: Port,
    area: f64,
    outward: f64,
    inside: State,
    face: Primitive,
    /// Positive along the leg's own duct.
    flux: Flux,
    /// Speed its gas would leave at, at the node pressure last tried.
    out: f64,
}

impl Leg {
    /// Solves the leg against a reservoir it would leave into at `out`.
    fn solve(&mut self, gas: &Gas, reservoir: &Still, out: f64) {
        let last = -self.outward * self.face.velocity;
        self.face = reservoir.open_end(&self.inside, self.outward, last, out);
        self.flux = physical_flux(gas, &self.face, self.area);
    }

    /// Mass flow from the duct into the node [kg/s].
    fn arriving(&self) -> f64 {
        self.outward * self.flux.mass
    }
}

#[derive(Debug, Clone)]
struct Joint {
    legs: [Leg; 2],
    equal_areas: bool,
    /// The pressure last solved for an area step, and how the mass balance
    /// changed with it there: where the next search starts.
    pressure: f64,
    slope: f64,
}

/// What a junction's chamber holds.
#[derive(Debug, Clone, Copy, Default)]
struct Charge {
    mass: f64,
    /// Internal energy [J].
    energy: f64,
    burned: f64,
}

impl Charge {
    /// Gas still, if its energy is that of some positive temperature.
    fn holds_gas(&self, gas: &Gas) -> bool {
        // Fresh air carries a burnt mass of rounding, of either sign.
        let slack = 1e-12 * self.mass;
        self.mass > 0.0
            && (-slack..=self.mass + slack).contains(&self.burned)
            && self.energy > self.mass * gas.internal_energy(1.0, self.burned / self.mass)
    }

    /// Adds what `leg` brings in over `h` seconds.
    fn take(&mut self, leg: &Leg, h: f64) {
        self.mass += h * leg.arriving();
        self.energy += h * leg.outward * leg.flux.energy;
        self.burned += h * leg.outward * leg.flux.burned;
    }
}

#[derive(Debug, Clone)]
struct Junction {
    legs: Vec<Leg>,
    volume: f64,
    charge: Charge,
    candidate: Charge,
}

impl Junction {
    /// The chamber as the still reservoir its legs see.
    fn reservoir(&self, gas: &Gas) -> Primitive {
        self.reservoir_of(gas, self.charge)
    }

    /// The same were it holding `charge`.
    fn reservoir_of(&self, gas: &Gas, charge: Charge) -> Primitive {
        let burned_fraction = charge.burned / charge.mass;
        let temperature = gas.temperature_from_u(charge.energy / charge.mass, burned_fraction);
        let density = charge.mass / self.volume;
        Primitive {
            density,
            velocity: 0.0,
            pressure: density * gas.r(burned_fraction) * temperature,
            burned_fraction,
        }
    }

    fn set(&mut self, gas: &Gas, state: JunctionState) {
        let y = state.burned_fraction;
        let mass = gas.density(state.pressure, state.temperature, y) * self.volume;
        self.charge = Charge {
            mass,
            energy: mass * gas.internal_energy(state.temperature, y),
            burned: mass * y,
        };
    }
}

/// Gas in a junction's chamber.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JunctionState {
    /// Pressure [Pa].
    pub pressure: f64,
    /// Temperature [K].
    pub temperature: f64,
    /// Burnt-gas mass fraction [-].
    pub burned_fraction: f64,
}

/// Ducts, what connects them, and the lockstep that advances them all.
#[derive(Debug, Clone)]
pub struct GasNetwork {
    gas: Gas,
    ducts: Vec<GasDuct>,
    joints: Vec<Joint>,
    junctions: Vec<Junction>,
    valves: Vec<Valve>,
    restrictions: Vec<Restriction>,
    elements: Elements,
    /// Flux integrated through each duct's ends over the running step.
    crossed: Vec<[Flux; 2]>,
    rejections: u64,
    team: Team,
}

/// Something that joins duct ends.
#[derive(Debug, Clone, Copy)]
enum Coupler {
    Joint(usize),
    Junction(usize),
    Valve(usize),
    Restriction(usize),
}

/// The leg whose flux a duct's coupled end takes.
#[derive(Debug, Clone, Copy)]
struct Source {
    coupler: usize,
    leg: usize,
}

/// How the work of a substep is shared out. Each duct has one thread, which
/// keeps its cells in that core's cache; couplers are taken by whichever thread
/// is free, since a valve costs much only while it is open. No two threads ever
/// write the same thing, so the answer is the same bit for bit however many
/// there are.
#[derive(Debug, Default)]
struct Team {
    threads: usize,
    crew: Option<Crew>,
    /// Each thread's ducts.
    ducts: Vec<Vec<usize>>,
    /// Dearest first.
    couplers: Vec<Coupler>,
    /// For each duct end, where its coupled flux comes from.
    ends: Vec<[Option<Source>; 2]>,
    /// Stamped with the pass in which a duct's face states, or a coupler's
    /// fluxes, were last made.
    faces: Vec<AtomicU64>,
    solved: Vec<AtomicU64>,
    pass: u64,
    /// The above no longer describes the network.
    stale: bool,
}

/// A copy of a network steps on one thread until told otherwise: helpers are
/// not shared.
impl Clone for Team {
    fn clone(&self) -> Self {
        Self {
            stale: true,
            ..Self::default()
        }
    }
}

/// Deals `costs` out to `parts` hands, dearest first to the emptiest hand.
fn deal(costs: &[usize], parts: usize) -> Vec<Vec<usize>> {
    let mut order: Vec<usize> = (0..costs.len()).collect();
    order.sort_by_key(|&i| (std::cmp::Reverse(costs[i]), i));
    let mut hands = vec![(0, Vec::new()); parts];
    for i in order {
        let hand = hands
            .iter_mut()
            .min_by_key(|(load, _)| *load)
            .expect("a part to deal to");
        hand.0 += costs[i];
        hand.1.push(i);
    }
    hands.into_iter().map(|(_, hand)| hand).collect()
}

/// Runs `job` for every part, on the crew if there is one.
fn each_part(crew: &mut Option<Crew>, job: &(dyn Fn(usize) + Sync)) {
    match crew {
        Some(crew) => crew.run(job),
        None => job(0),
    }
}

impl GasNetwork {
    /// An empty network of `gas`, usually a
    /// [`GasMixture`](super::gas_mixture::GasMixture): every duct, chamber and
    /// cylinder in it has that fuel and equivalence ratio.
    pub fn new(gas: impl Into<Gas>) -> Self {
        Self {
            gas: gas.into(),
            ducts: Vec::new(),
            joints: Vec::new(),
            junctions: Vec::new(),
            valves: Vec::new(),
            restrictions: Vec::new(),
            elements: Elements::default(),
            crossed: Vec::new(),
            rejections: 0,
            team: Team {
                threads: 1,
                stale: true,
                ..Team::default()
            },
        }
    }

    /// Takes a duct into the network and returns its index.
    ///
    /// # Panics
    ///
    /// If the duct holds a different gas.
    pub fn add_duct(&mut self, duct: GasDuct) -> usize {
        assert_eq!(duct.gas(), self.gas, "one gas per network");
        self.team.stale = true;
        self.ducts.push(duct);
        self.crossed.push([Flux::default(); 2]);
        self.ducts.len() - 1
    }

    /// A duct, for its state.
    pub fn duct(&self, id: usize) -> &GasDuct {
        &self.ducts[id]
    }

    /// The pressure against the shell at a duct's cell: the outer ring of its
    /// packing where it is lined, else the bore's [Pa].
    pub fn wall_pressure(&self, duct: usize, cell: usize) -> f64 {
        self.elements
            .outer_pressure(duct, cell)
            .unwrap_or_else(|| self.ducts[duct].cell(cell).pressure)
    }

    /// Sound speed [m/s] and density [kg/m^3] of the gas in a duct's cell.
    pub fn cell_gas(&self, duct: usize, cell: usize) -> (f64, f64) {
        let duct = &self.ducts[duct];
        let w = duct.cell(cell);
        (duct.gas().sound_speed(&w), w.density)
    }

    /// A duct, to set its cells, wall and unconnected ends. Stepping it on its
    /// own panics once it is connected.
    pub fn duct_mut(&mut self, id: usize) -> &mut GasDuct {
        &mut self.ducts[id]
    }

    /// Connects two duct ends.
    ///
    /// # Panics
    ///
    /// If either end is already connected, or both are the same end.
    pub fn join(&mut self, a: Port, b: Port) {
        let legs = [self.claim(a), self.claim(b)];
        let equal_areas = (legs[0].area - legs[1].area).abs() <= 1e-12 * legs[0].area;
        self.joints.push(Joint {
            legs,
            equal_areas,
            pressure: 0.0,
            slope: 0.0,
        });
    }

    /// Connects any number of duct ends through a chamber of `volume` m^3 and
    /// returns the junction's index. The chamber starts at the mean state of
    /// the cells around it.
    ///
    /// # Panics
    ///
    /// If the volume is not positive, fewer than two ends are given, or one is
    /// already connected.
    pub fn add_junction(&mut self, volume: f64, ports: &[Port]) -> usize {
        assert!(volume > 0.0, "a junction needs a volume");
        assert!(ports.len() >= 2, "a junction joins at least two ends");
        let legs: Vec<Leg> = ports.iter().map(|&port| self.claim(port)).collect();
        let mut mean = [0.0; 3];
        for &(id, end) in ports {
            let duct = &self.ducts[id];
            let w = duct.cell(match end {
                End::Left => 0,
                End::Right => duct.cells() - 1,
            });
            mean[0] += w.pressure;
            mean[1] += self
                .gas
                .temperature(w.pressure, w.density, w.burned_fraction);
            mean[2] += w.burned_fraction;
        }
        let [pressure, temperature, burned_fraction] = mean.map(|v| v / ports.len() as f64);
        let mut junction = Junction {
            legs,
            volume,
            charge: Charge::default(),
            candidate: Charge::default(),
        };
        junction.set(
            &self.gas,
            JunctionState {
                pressure,
                temperature,
                burned_fraction,
            },
        );
        self.junctions.push(junction);
        self.junctions.len() - 1
    }

    /// Makes a duct a monolith of channels `channel_diameter` metres wide;
    /// see [`gas_elements`](super::gas_elements).
    pub fn add_monolith(&mut self, duct: usize, channel_diameter: f64) {
        self.elements
            .add_monolith(duct, &self.ducts[duct], channel_diameter);
    }

    /// Puts a bend's pressure loss on a duct; see
    /// [`gas_elements`](super::gas_elements).
    pub fn add_bend(&mut self, duct: usize, bend: BendSpan) {
        self.elements.add_bend(duct, &self.ducts[duct], bend);
    }

    /// Wraps a duct's perforated wall in `depth` metres of packing; see
    /// [`gas_elements`](super::gas_elements). Fill the duct first.
    pub fn add_lining(&mut self, duct: usize, depth: f64) {
        self.elements.add_lining(duct, &self.ducts[duct], depth);
    }

    /// Makes the flow entering a duct at an end separate there and sound, its
    /// noise made at `sample_rate`; see
    /// [`separation`](super::gas_elements::separation).
    pub fn add_entry_noise(&mut self, port: Port, sample_rate: f64, seed: u32) {
        let (duct, end) = port;
        self.elements
            .add_entry_noise(duct, &self.ducts[duct], end, sample_rate, seed);
    }

    /// Turns the entries' noise off or on; it is on from the start.
    pub fn set_flow_noise(&mut self, on: bool) {
        self.elements.set_flow_noise(on);
    }

    pub fn set_junction_state(&mut self, id: usize, state: JunctionState) {
        self.junctions[id].set(&self.gas, state);
    }

    pub fn junction_state(&self, id: usize) -> JunctionState {
        let w = self.junctions[id].reservoir(&self.gas);
        JunctionState {
            pressure: w.pressure,
            temperature: self
                .gas
                .temperature(w.pressure, w.density, w.burned_fraction),
            burned_fraction: w.burned_fraction,
        }
    }

    /// Volume of a junction's chamber [m^3].
    pub fn junction_volume(&self, id: usize) -> f64 {
        self.junctions[id].volume
    }

    /// Puts a valve on a duct end and returns its index. It starts shut, with
    /// a cylinder at 101325 Pa and 300 K.
    ///
    /// # Panics
    ///
    /// If the end is already connected.
    pub fn add_valve(&mut self, port: Port) -> usize {
        let leg = self.claim(port);
        self.valves.push(Valve {
            leg,
            cylinder: ValveCylinder {
                pressure: 101_325.0,
                temperature: 300.0,
                burned_fraction: 0.0,
            },
            effective_area: 0.0,
            pressure: 0.0,
            slope: 0.0,
            mean: ValveFlow::default(),
            crossed: ValveFlow::default(),
        });
        self.valves.len() - 1
    }

    /// Puts a restriction between two duct ends and returns its index. It
    /// starts as wide as the pipes, losing nothing.
    ///
    /// # Panics
    ///
    /// If either end is already connected, or both are the same end.
    pub fn add_restriction(&mut self, a: Port, b: Port) -> usize {
        let legs = [self.claim(a), self.claim(b)];
        self.restrictions.push(Restriction::new(legs));
        self.restrictions.len() - 1
    }

    /// Effective area of a restriction's throat [m^2], zero for shut, and the
    /// pressure its element drops per volume flow [Pa s/m^3].
    pub fn set_restriction(&mut self, id: usize, throat: f64, resistance: f64) {
        let restriction = &mut self.restrictions[id];
        restriction.throat = throat;
        restriction.resistance = resistance;
    }

    /// The cylinder state the valve sees, until it is next set.
    pub fn set_cylinder(&mut self, id: usize, cylinder: ValveCylinder) {
        self.valves[id].cylinder = cylinder;
    }

    /// Effective flow area of a valve, discharge coefficient included [m^2].
    pub fn set_valve_area(&mut self, id: usize, effective_area: f64) {
        self.valves[id].effective_area = effective_area;
    }

    /// What crossed a valve, averaged over the last [`step`](Self::step) or
    /// [`advance`](Self::advance).
    pub fn valve_flow(&self, id: usize) -> ValveFlow {
        self.valves[id].mean
    }

    /// Solves substeps on `threads` threads, this one among them, from the
    /// next one on. It changes how long they take and nothing else. The
    /// helpers busy-wait while the network is being stepped, so ask for no more
    /// than the machine has cores to spare.
    pub fn set_threads(&mut self, threads: usize) {
        self.team.threads = threads.max(1);
        self.team.crew = None;
        self.team.stale = true;
    }

    /// Exchanges helpers with `other`, which is to have been asked for as many
    /// threads: networks stepped in turn can then share one crew.
    pub(super) fn swap_crew(&mut self, other: &mut Self) {
        std::mem::swap(&mut self.team.crew, &mut other.team.crew);
    }

    /// The helpers running for this network: none until its first substep
    /// starts them, and then as many as the system gave.
    pub fn helpers(&self) -> usize {
        self.team.crew.as_ref().map_or(0, |crew| crew.threads() - 1)
    }

    /// Shares the network out among the threads.
    fn muster(&mut self) {
        let threads = self.team.threads.max(1);
        if threads > 1 && self.team.crew.is_none() {
            self.team.crew = Some(Crew::new(threads));
        }
        let parts = self.team.crew.as_ref().map_or(1, Crew::threads);
        let cells: Vec<usize> = self.ducts.iter().map(GasDuct::cells).collect();
        self.team.ducts = deal(&cells, parts);

        self.team.couplers = (0..self.junctions.len())
            .map(Coupler::Junction)
            .chain((0..self.valves.len()).map(Coupler::Valve))
            .chain((0..self.restrictions.len()).map(Coupler::Restriction))
            .chain((0..self.joints.len()).map(Coupler::Joint))
            .collect();

        let mut ends = vec![[None; 2]; self.ducts.len()];
        for (c, coupler) in self.team.couplers.iter().enumerate() {
            let legs: &[Leg] = match *coupler {
                Coupler::Joint(i) => &self.joints[i].legs,
                Coupler::Junction(i) => &self.junctions[i].legs,
                Coupler::Valve(i) => std::slice::from_ref(&self.valves[i].leg),
                Coupler::Restriction(i) => &self.restrictions[i].legs,
            };
            for (
                leg,
                &Leg {
                    port: (id, end), ..
                },
            ) in legs.iter().enumerate()
            {
                ends[id][end as usize] = Some(Source { coupler: c, leg });
            }
        }
        self.team.ends = ends;
        self.team.faces = self.ducts.iter().map(|_| AtomicU64::new(0)).collect();
        self.team.solved = self
            .team
            .couplers
            .iter()
            .map(|_| AtomicU64::new(0))
            .collect();
        self.team.stale = false;
    }

    fn claim(&mut self, port: Port) -> Leg {
        self.team.stale = true;
        let (id, end) = port;
        let duct = &mut self.ducts[id];
        assert!(!duct.is_coupled(end), "duct end is already connected");
        duct.couple(end);
        Leg {
            port,
            area: duct.face_area(end),
            outward: end.outward(),
            inside: State::default(),
            face: Primitive::default(),
            flux: Flux::default(),
            out: 0.0,
        }
    }

    /// Flux through a duct's end, averaged over the last [`step`](Self::step)
    /// or [`advance`](Self::advance), positive along that duct.
    pub fn end_flux(&self, port: Port) -> Flux {
        self.ducts[port.0].end_flux(port.1)
    }

    /// Cells in all its ducts together.
    pub fn cells(&self) -> usize {
        self.ducts.iter().map(GasDuct::cells).sum()
    }

    /// Gas mass in the network [kg].
    pub fn total_mass(&self) -> f64 {
        let held: f64 = self.junctions.iter().map(|j| j.charge.mass).sum();
        self.ducts.iter().map(GasDuct::total_mass).sum::<f64>() + held + self.elements.held()[0]
    }

    /// Sensible internal plus kinetic energy in the network [J]; see
    /// [`GasDuct::total_energy`].
    pub fn total_energy(&self) -> f64 {
        let held: f64 = self.junctions.iter().map(|j| j.charge.energy).sum();
        self.ducts.iter().map(GasDuct::total_energy).sum::<f64>() + held + self.elements.held()[1]
    }

    /// Burnt-gas mass in the network [kg].
    pub fn total_burned_mass(&self) -> f64 {
        let held: f64 = self.junctions.iter().map(|j| j.charge.burned).sum();
        self.ducts
            .iter()
            .map(GasDuct::total_burned_mass)
            .sum::<f64>()
            + held
            + self.elements.held()[2]
    }

    /// Substeps thrown away and retried at half length, since construction.
    pub fn rejected_substeps(&self) -> u64 {
        self.rejections
    }

    /// Longest substep every member allows in the present state [s].
    pub fn stable_dt(&self) -> f64 {
        let mut dt = self.elements.stable_dt();
        for duct in &self.ducts {
            dt = dt.min(duct.stable_dt());
        }
        for joint in self.joints.iter().filter(|j| !j.equal_areas) {
            for leg in &joint.legs {
                dt = dt.min(self.ducts[leg.port.0].end_stable_dt(leg.port.1));
            }
        }
        for junction in &self.junctions {
            let w = junction.reservoir(&self.gas);
            let sound = self.gas.sound_speed(&w);
            let mut sweep = 0.0;
            for leg in &junction.legs {
                let duct = &self.ducts[leg.port.0];
                sweep += leg.area * (sound + duct.end_state(leg.port.1).velocity.abs());
                dt = dt.min(duct.end_stable_dt(leg.port.1));
            }
            dt = dt.min(DEFAULT_CFL * junction.volume / sweep);
        }
        for valve in self.valves.iter().filter(|v| v.effective_area > 0.0) {
            let (id, end) = valve.leg.port;
            let duct = &self.ducts[id];
            let (t, y) = (valve.cylinder.temperature, valve.cylinder.burned_fraction);
            let cylinder = self.gas.gamma(t, y) * self.gas.r(y) * t;
            dt = dt
                .min(duct.end_stable_dt(end))
                .min(DEFAULT_CFL * duct.dx() / cylinder.sqrt());
        }
        dt
    }

    /// Takes one lockstep substep of at most `limit` seconds and returns its
    /// length, for a caller that changes a boundary between substeps.
    pub fn advance(&mut self, limit: f64) -> Result<f64, DuctError> {
        let mut h = limit.min(self.stable_dt());
        for _ in 0..=MAX_REJECTIONS {
            if self.try_substep(h) {
                self.elements.apply(&mut self.ducts, h);
                for valve in &mut self.valves {
                    valve.mean = valve.substep_flow();
                }
                for duct in &mut self.ducts {
                    for end in [End::Left, End::Right] {
                        duct.set_end_flux(end, duct.substep_flux(end));
                    }
                }
                return Ok(h);
            }
            self.rejections += 1;
            h *= 0.5;
        }
        Err(DuctError::Positivity)
    }

    /// Advances the network by `dt` seconds and returns the substeps used, at
    /// most 10000.
    pub fn step(&mut self, dt: f64) -> Result<usize, DuctError> {
        self.crossed.fill([Flux::default(); 2]);
        for valve in &mut self.valves {
            valve.crossed = ValveFlow::default();
        }
        let mut remaining = dt;
        let mut used = 0;
        let mut result = Ok(());
        while remaining > 0.0 {
            let needed = (remaining / self.stable_dt()).ceil().max(1.0);
            if needed > (MAX_SUBSTEPS - used) as f64 {
                result = Err(DuctError::TooManySubsteps);
                break;
            }
            let h = remaining / needed;
            let taken = match self.advance(h) {
                Ok(taken) => taken,
                Err(error) => {
                    result = Err(error);
                    break;
                }
            };
            for (sum, duct) in self.crossed.iter_mut().zip(&self.ducts) {
                for (sum, end) in sum.iter_mut().zip([End::Left, End::Right]) {
                    accumulate(sum, duct.substep_flux(end), taken);
                }
            }
            for valve in &mut self.valves {
                let flow = valve.substep_flow();
                accumulate_flow(&mut valve.crossed, flow, taken);
            }
            used += 1;
            remaining = if needed <= 1.0 && taken == h {
                0.0
            } else {
                remaining - taken
            };
        }
        if dt > 0.0 {
            for valve in &mut self.valves {
                valve.mean = ValveFlow::default();
                accumulate_flow(&mut valve.mean, valve.crossed, 1.0 / dt);
            }
            for (sum, duct) in self.crossed.iter().zip(&mut self.ducts) {
                for (sum, end) in sum.iter().zip([End::Left, End::Right]) {
                    let mut mean = Flux::default();
                    accumulate(&mut mean, *sum, 1.0 / dt);
                    duct.set_end_flux(end, mean);
                }
            }
        }
        result.map(|()| used)
    }

    /// One substep in two passes over the threads. In the first every duct
    /// makes its face states, the couplers are solved as soon as the ducts
    /// around them have, and each duct tries its update as soon as its ends
    /// are solved. The second accepts it, once every duct has passed.
    fn try_substep(&mut self, h: f64) -> bool {
        if self.team.stale {
            self.muster();
        }
        for duct in &mut self.ducts {
            duct.begin();
        }
        self.set_ghosts();
        let mut outcome = self.pass(h, true);
        // A cell that dropped to first order changes the faces around it, so
        // everything joined is solved and tried again.
        while outcome == Settle::Dropped {
            self.spread_fallbacks();
            outcome = self.pass(h, false);
        }
        if outcome == Settle::Stuck {
            return false;
        }
        {
            let ducts = Shares::new(&mut self.ducts);
            let shares = &self.team.ducts;
            each_part(&mut self.team.crew, &|p| {
                for &i in &shares[p] {
                    // SAFETY: a duct is in one share only.
                    unsafe { ducts.get(i) }.commit(h);
                }
            });
        }
        for junction in &mut self.junctions {
            junction.charge = junction.candidate;
        }
        true
    }

    /// Solves what joins the ducts and tries their update, after their face
    /// states if `reconstruct`. [`Settle::Stuck`] if the substep has to be
    /// shortened.
    fn pass(&mut self, h: f64, reconstruct: bool) -> Settle {
        self.team.pass += 1;
        let gas = self.gas;
        let team = &mut self.team;
        let (pass, faces, solved) = (team.pass, &team.faces, &team.solved);
        let (shares, couplers, ends) = (&team.ducts, &team.couplers, &team.ends);
        let next = AtomicUsize::new(0);
        let (dropped, stuck, broken) = (
            AtomicBool::new(false),
            AtomicBool::new(false),
            AtomicBool::new(false),
        );
        let ducts = Shares::new(&mut self.ducts);
        let joints = Shares::new(&mut self.joints);
        let junctions = Shares::new(&mut self.junctions);
        let valves = Shares::new(&mut self.valves);
        let restrictions = Shares::new(&mut self.restrictions);
        // Waits for another thread's stamp.
        let await_stamp = |stamp: &AtomicU64| {
            let mut spins = 0;
            while stamp.load(Ordering::Acquire) != pass {
                assert!(!broken.load(Ordering::Relaxed), "a gas thread died");
                relax(&mut spins);
            }
        };
        each_part(&mut team.crew, &|p| {
            let _guard = Broken(&broken);
            for &i in &shares[p] {
                if reconstruct {
                    // SAFETY: a duct is in one share only, and nothing reads
                    // it before its stamp.
                    unsafe { ducts.get(i) }.reconstruct(h);
                }
                faces[i].store(pass, Ordering::Release);
            }
            loop {
                let c = next.fetch_add(1, Ordering::Relaxed);
                let Some(&coupler) = couplers.get(c) else {
                    break;
                };
                // The ducts at this coupler's ends, to be read once stamped.
                // SAFETY (all three): each duct read is past its stamp and is
                // not written again until this coupler's own stamp; each
                // coupler is taken by one thread.
                let read = |leg: &Leg| {
                    await_stamp(&faces[leg.port.0]);
                    unsafe { ducts.read(leg.port.0) }.end_inside(leg.port.1)
                };
                match coupler {
                    Coupler::Joint(i) => {
                        let joint = unsafe { joints.get(i) };
                        for leg in &mut joint.legs {
                            leg.inside = read(leg);
                        }
                        solve_joint(&gas, joint);
                    }
                    Coupler::Junction(i) => {
                        let junction = unsafe { junctions.get(i) };
                        for leg in &mut junction.legs {
                            leg.inside = read(leg);
                        }
                        if !solve_junction(&gas, junction, h) {
                            stuck.store(true, Ordering::Relaxed);
                        }
                    }
                    Coupler::Valve(i) => {
                        let valve = unsafe { valves.get(i) };
                        valve.leg.inside = read(&valve.leg);
                        solve_valve(&gas, valve);
                    }
                    Coupler::Restriction(i) => {
                        let restriction = unsafe { restrictions.get(i) };
                        for leg in &mut restriction.legs {
                            leg.inside = read(leg);
                        }
                        restriction::solve(&gas, restriction);
                    }
                }
                solved[c].store(pass, Ordering::Release);
            }
            for &i in &shares[p] {
                for source in ends[i].iter().flatten() {
                    await_stamp(&solved[source.coupler]);
                }
                // SAFETY: its couplers are done reading it, and it is in one
                // share only.
                let duct = unsafe { ducts.get(i) };
                for (end, source) in [End::Left, End::Right].into_iter().zip(ends[i]) {
                    let Some(Source { coupler, leg }) = source else {
                        continue;
                    };
                    // Whether the face's waves must fit the substep.
                    // SAFETY: a solved coupler is not written again.
                    let (leg, checked) = unsafe {
                        match couplers[coupler] {
                            Coupler::Joint(j) => {
                                let joint = joints.read(j);
                                (&joint.legs[leg], !joint.equal_areas)
                            }
                            Coupler::Junction(j) => (&junctions.read(j).legs[leg], true),
                            Coupler::Valve(v) => {
                                let valve = valves.read(v);
                                (&valve.leg, valve.effective_area > 0.0)
                            }
                            Coupler::Restriction(r) => (&restrictions.read(r).legs[leg], true),
                        }
                    };
                    duct.set_coupled_flux(end, leg.flux, leg.face);
                    if checked && h > duct.end_wave_dt(end) {
                        stuck.store(true, Ordering::Relaxed);
                    }
                }
                match duct.settle(h) {
                    Settle::Clean => {}
                    Settle::Dropped => dropped.store(true, Ordering::Relaxed),
                    Settle::Stuck => stuck.store(true, Ordering::Relaxed),
                }
            }
        });
        if stuck.into_inner() {
            Settle::Stuck
        } else if dropped.into_inner() {
            Settle::Dropped
        } else {
            Settle::Clean
        }
    }

    /// First order on one side of a coupling means first order on all of it,
    /// since the fault may lie in what the other side sent.
    fn spread_fallbacks(&mut self) {
        for joint in &self.joints {
            let ducts = &mut self.ducts;
            if joint
                .legs
                .iter()
                .any(|l| ducts[l.port.0].end_dropped(l.port.1))
            {
                for leg in &joint.legs {
                    ducts[leg.port.0].drop_end(leg.port.1);
                }
            }
        }
        for restriction in &self.restrictions {
            let ducts = &mut self.ducts;
            if restriction
                .ports()
                .iter()
                .any(|&(id, end)| ducts[id].end_dropped(end))
            {
                for (id, end) in restriction.ports() {
                    ducts[id].drop_end(end);
                }
            }
        }
        for junction in &self.junctions {
            let ducts = &mut self.ducts;
            let legs = &junction.legs;
            if legs.iter().any(|l| ducts[l.port.0].end_dropped(l.port.1)) {
                for leg in legs {
                    ducts[leg.port.0].drop_end(leg.port.1);
                }
            }
        }
    }

    /// Tells every coupled end what its limiter is to see beyond it.
    fn set_ghosts(&mut self) {
        let gas = self.gas;
        let mirrored = |duct: &GasDuct, end: End| {
            mirrored_state(&gas, &duct.end_state(end), &duct.end_centre(end))
        };
        for joint in &self.joints {
            for (leg, other) in [(0, 1), (1, 0)] {
                let (id, end) = joint.legs[leg].port;
                let (other_id, other_end) = joint.legs[other].port;
                let ghost = if joint.equal_areas {
                    let here = self.ducts[id].end_centre(end);
                    let mut there = self.ducts[other_id].end_centre(other_end);
                    if end == other_end {
                        there.w.velocity = -there.w.velocity;
                    }
                    let (dx, other_dx) = (self.ducts[id].dx(), self.ducts[other_id].dx());
                    if (dx - other_dx).abs() <= 1e-9 * dx {
                        there
                    } else {
                        // The neighbour's centre is not one cell away.
                        let reach = 2.0 * dx / (dx + other_dx);
                        let toward = |a: f64, b: f64| a + reach * (b - a);
                        State {
                            w: Primitive {
                                burned_fraction: there.w.burned_fraction,
                                ..Primitive::zip(&here.w, &there.w, toward)
                            },
                            energy: toward(here.energy, there.energy),
                            gamma: there.gamma,
                        }
                    }
                } else {
                    mirrored(&self.ducts[id], end)
                };
                let same = joint.equal_areas
                    && (self.ducts[id].dx() - self.ducts[other_id].dx()).abs()
                        <= 1e-9 * self.ducts[id].dx();
                let beyond = same.then(|| {
                    let turned = if end == other_end { -1.0 } else { 1.0 };
                    self.ducts[other_id]
                        .end_pair(other_end)
                        .map(|[p, u]| [p, turned * u])
                });
                self.ducts[id].set_beyond(end, beyond);
                self.ducts[id].set_ghost(end, ghost);
            }
        }
        for junction in &self.junctions {
            for leg in &junction.legs {
                let (id, end) = leg.port;
                let ghost = mirrored(&self.ducts[id], end);
                self.ducts[id].set_ghost(end, ghost);
            }
        }
        for restriction in &self.restrictions {
            for (id, end) in restriction.ports() {
                let ghost = mirrored(&self.ducts[id], end);
                self.ducts[id].set_ghost(end, ghost);
            }
        }
        for valve in &self.valves {
            let (id, end) = valve.leg.port;
            let shut = (valve.effective_area <= 0.0)
                .then(|| self.ducts[id].end_pair(end).map(|[p, u]| [p, -u]));
            self.ducts[id].set_beyond(end, shut);
            let ghost = if valve.effective_area > 0.0 {
                mirrored(&self.ducts[id], end)
            } else {
                let mut cell = self.ducts[id].end_centre(end);
                cell.w.velocity = -cell.w.velocity;
                cell
            };
            self.ducts[id].set_ghost(end, ghost);
        }
    }
}

/// Tells the threads waiting on this one's stamps if it dies.
struct Broken<'a>(&'a AtomicBool);

impl Drop for Broken<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            self.0.store(true, Ordering::Relaxed);
        }
    }
}

/// A joint's flux, from the face states its legs hold.
fn solve_joint(gas: &Gas, joint: &mut Joint) {
    if joint.equal_areas {
        shared_face(&mut joint.legs);
    } else {
        solve_node(gas, &mut joint.legs, &mut joint.pressure, &mut joint.slope);
    }
}

/// False if the chamber would not be left holding gas, half way through the
/// substep or at its end.
fn solve_junction(gas: &Gas, junction: &mut Junction, h: f64) -> bool {
    let start = junction.charge;
    let reservoir = junction.reservoir(gas);
    let half = solve_legs(gas, &mut junction.legs, reservoir, start, 0.5 * h);
    if !half.holds_gas(gas) {
        return false;
    }
    let reservoir = junction.reservoir_of(gas, half);
    junction.candidate = solve_legs(gas, &mut junction.legs, reservoir, start, h);
    junction.candidate.holds_gas(gas)
}

/// Solves every leg against `reservoir` and returns `charge` with what they
/// bring in over `h` seconds.
fn solve_legs(
    gas: &Gas,
    legs: &mut [Leg],
    reservoir: Primitive,
    mut charge: Charge,
    h: f64,
) -> Charge {
    let still = Still::new(gas, reservoir);
    for leg in legs {
        let out = departing(gas, &leg.inside, reservoir.pressure, leg.outward);
        leg.solve(gas, &still, out);
        charge.take(leg, h);
    }
    charge
}

fn solve_valve(gas: &Gas, valve: &mut Valve) {
    let leg = &mut valve.leg;
    (leg.flux, leg.face) = valve_end_near(
        gas,
        &leg.inside,
        &valve.cylinder,
        valve.effective_area,
        leg.area,
        leg.outward,
        (&mut valve.pressure, &mut valve.slope),
    );
}

fn accumulate_flow(sum: &mut ValveFlow, flow: ValveFlow, weight: f64) {
    sum.mass += flow.mass * weight;
    sum.energy += flow.energy * weight;
    sum.burned += flow.burned * weight;
}

fn accumulate(sum: &mut Flux, flux: Flux, weight: f64) {
    sum.mass += flux.mass * weight;
    sum.momentum += flux.momentum * weight;
    sum.energy += flux.energy * weight;
    sum.burned += flux.burned * weight;
}

/// One HLLC face between two ends of equal area.
fn shared_face(legs: &mut [Leg; 2]) {
    let [a, b] = legs;
    let same_side = a.port.1 == b.port.1;
    let mut far = b.inside;
    if same_side {
        far.w.velocity = -far.w.velocity;
    }
    let flux = match a.port.1 {
        End::Right => hllc(&a.inside, &far, a.area),
        End::Left => hllc(&far, &a.inside, a.area),
    };
    a.flux = flux;
    b.flux = flux;
    if same_side {
        b.flux.mass = -flux.mass;
        b.flux.energy = -flux.energy;
        b.flux.burned = -flux.burned;
    }
    a.face = a.inside.w;
    b.face = b.inside.w;
}

/// Finds the stagnation state of a node without volume, leaving each leg's face
/// and flux solved against it. `last` and `slope` carry the answer from one
/// substep to the next.
fn solve_node(gas: &Gas, legs: &mut [Leg], last: &mut f64, slope: &mut f64) {
    let mut temperature = 0.0;
    let mut scale = 0.0;
    for leg in legs.iter() {
        let w = &leg.inside.w;
        temperature += gas.temperature(w.pressure, w.density, w.burned_fraction);
        scale += leg.area * w.density * (leg.inside.gamma * w.pressure / w.density).sqrt();
    }
    temperature /= legs.len() as f64;

    // The stagnation enthalpy, burnt fraction and temperature of what arrives.
    let mut mix = (gas.enthalpy(temperature, 0.0), 0.0, temperature);
    let mut balance = |legs: &mut [Leg], pressure: f64| {
        let mut reservoir = Primitive {
            density: gas.density(pressure, temperature, 0.0),
            velocity: 0.0,
            pressure,
            burned_fraction: 0.0,
        };
        let (mut mass, mut energy, mut burned) = (0.0, 0.0, 0.0);
        let still = Still::new(gas, reservoir);
        for leg in legs.iter_mut() {
            leg.out = departing(gas, &leg.inside, pressure, leg.outward);
            if leg.out > 0.0 {
                leg.solve(gas, &still, leg.out);
                mass += leg.arriving();
                energy += leg.outward * leg.flux.energy;
                burned += leg.outward * leg.flux.burned;
            }
        }
        if mass > 0.0 {
            let (total, fraction) = (energy / mass, burned / mass);
            mix = (
                total,
                fraction,
                gas.temperature_from_h(total, fraction, mix.2),
            );
        }
        reservoir.density = gas.density(pressure, mix.2, mix.1);
        reservoir.burned_fraction = mix.1;
        let mut net = 0.0;
        let still = Still::new(gas, reservoir);
        for leg in legs.iter_mut() {
            if leg.out <= 0.0 {
                leg.solve(gas, &still, leg.out);
            }
            net += leg.arriving();
        }
        net
    };

    // As a fraction of what the legs could pass at the speed of sound. The
    // rescaling below conserves whatever is left of the root.
    let tolerance = 1e-10 * scale;
    match secant(*last, slope, tolerance, |p| balance(legs, p)) {
        Some(pressure) => *last = pressure,
        None => {
            // The first substep, or a jump too large to follow: search the whole
            // range, from every leg arriving to every leg leaving.
            let (mut low, mut high) = (f64::INFINITY, 0.0f64);
            for leg in legs.iter() {
                let State { w, gamma, .. } = &leg.inside;
                let p = gas.wall_pressure(w, *gamma, leg.outward * w.velocity);
                low = low.min(p);
                high = high.max(p);
            }
            *last = bracketed_root(low, high, tolerance, |p| balance(legs, p));
            balance(legs, *last);
        }
    }

    // Close the last round-off of the root, so that what leaves is exactly what
    // arrived.
    let arrived: f64 = legs.iter().map(Leg::arriving).filter(|m| *m > 0.0).sum();
    let left: f64 = -legs
        .iter()
        .map(Leg::arriving)
        .filter(|m| *m <= 0.0)
        .sum::<f64>();
    let factor = if left > 0.0 { arrived / left } else { 0.0 };
    for leg in legs.iter_mut() {
        if leg.arriving() <= 0.0 {
            leg.flux.mass *= factor;
            leg.flux.energy = leg.flux.mass * mix.0;
            leg.flux.burned = leg.flux.mass * mix.1;
        }
    }
}

/// Root near `guess` of a falling function, by the secant method, starting from
/// the slope last seen there. Leaves the function last evaluated at the root it
/// returns. Gives up, for the caller to search properly, if the guess is no
/// good or the root has not come in a few steps.
pub(super) fn secant(
    guess: f64,
    slope: &mut f64,
    tolerance: f64,
    mut f: impl FnMut(f64) -> f64,
) -> Option<f64> {
    // A broken state falls through to the search.
    if guess.is_nan() || guess <= 0.0 {
        return None;
    }
    let (mut x, mut value) = (guess, f(guess));
    for _ in 0..8 {
        if value.abs() <= tolerance {
            return Some(x);
        }
        if slope.is_nan() || *slope >= 0.0 {
            // No slope to go by: measure one.
            let probe = x * (1.0 + 1e-7);
            *slope = (f(probe) - value) / (probe - x);
            if slope.is_nan() || *slope >= 0.0 {
                return None;
            }
        }
        let next = x - value / *slope;
        if !(next > 0.0 && next < 4.0 * x) {
            break;
        }
        let after = f(next);
        let seen = (after - value) / (next - x);
        if seen < 0.0 {
            *slope = seen;
        }
        (x, value) = (next, after);
    }
    *slope = 0.0;
    None
}

/// Root of a function that is positive at `low` and falls through zero, by
/// regula falsi with the Illinois correction. `high` is doubled until it lies
/// beyond the root.
pub(super) fn bracketed_root(
    mut low: f64,
    mut high: f64,
    tolerance: f64,
    mut f: impl FnMut(f64) -> f64,
) -> f64 {
    let mut at_low = f(low);
    if at_low <= tolerance {
        return low;
    }
    let mut at_high = f(high);
    for _ in 0..60 {
        if at_high <= tolerance {
            break;
        }
        (low, at_low) = (high, at_high);
        high *= 2.0;
        at_high = f(high);
    }
    let mut side = 0;
    let mut root = high;
    for _ in 0..100 {
        if at_high.abs() <= tolerance || high - low <= 1e-15 * high {
            break;
        }
        root = (low * at_high - high * at_low) / (at_high - at_low);
        let value = f(root);
        if value.abs() <= tolerance {
            break;
        }
        if value > 0.0 {
            (low, at_low) = (root, value);
            if side < 0 {
                at_high *= 0.5;
            }
            side = -1;
        } else {
            (high, at_high) = (root, value);
            if side > 0 {
                at_low *= 0.5;
            }
            side = 1;
        }
    }
    root
}

#[cfg(test)]
mod tests;
