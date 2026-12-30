//! Quasi-one-dimensional unsteady compressible flow in one variable-area duct.
//!
//! The first slice of a coupled exhaust solver. **It is not wired into the
//! engine yet**: junctions, valve coupling and the replacement of the linear
//! waveguide are later slices.
//!
//! The conserved state of each cell is `[rho A, rho u A, rho E A, rho Y A]`,
//! with `Y` one advected burnt-gas fraction, and the equations are
//!
//! ```text
//! d(U)/dt + d(F A)/dx = [0, p dA/dx, 0, 0] + wall sources
//! ```
//!
//! solved by finite volumes on a uniform grid with the area given at the faces:
//! MUSCL-Hancock with a monotonised-central limiter on the primitive variables,
//! the two acoustic waves then taken at fifth order (see `Isa::sharpen`), and
//! HLLC fluxes. The gas is the cylinder's mixture (see [`Gas`]). `x` points
//! from the left end to the right end, and every flux and velocity in this
//! module is positive along `x`.

mod gas;
mod isa;
mod kernel;
pub mod mouth_load;
pub(crate) mod porous;
mod source;

use std::cell::OnceCell;
use std::fmt;

pub use gas::Gas;
#[cfg(test)]
pub(super) use gas::Ideal;
use isa::Isa;
#[cfg(test)]
use kernel::monotonised_central;
use kernel::{Factors, Quad, Side, WallTerms};
use mouth_load::{LipGas, MouthLoad, Radiator};

use super::gas_junction::{bracketed_root, secant};

/// Default fraction of the CFL limit a substep may use.
pub(super) const DEFAULT_CFL: f64 = 0.8;
/// Substeps one [`GasDuct::step`] may spend before giving up.
pub(super) const MAX_SUBSTEPS: usize = 10_000;
/// Halvings of the substep one [`GasDuct::step`] may spend before giving up.
pub(super) const MAX_REJECTIONS: usize = 40;
/// Round-off allowed outside `0..=1` before a burnt fraction counts as broken.
const FRACTION_SLACK: f64 = 1e-12;

/// Primitive state of the gas at a cell or an end.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Primitive {
    /// Density [kg/m^3].
    pub density: f64,
    /// Velocity along the duct axis [m/s].
    pub velocity: f64,
    /// Static pressure [Pa].
    pub pressure: f64,
    /// Burnt-gas mass fraction [-].
    pub burned_fraction: f64,
}

impl Primitive {
    pub(super) fn zip(a: &Self, b: &Self, f: impl Fn(f64, f64) -> f64) -> Self {
        Self {
            density: f(a.density, b.density),
            velocity: f(a.velocity, b.velocity),
            pressure: f(a.pressure, b.pressure),
            burned_fraction: f(a.burned_fraction, b.burned_fraction),
        }
    }
}

/// Total flux through a face, area included, positive along the duct axis.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Flux {
    /// Mass flow rate [kg/s].
    pub mass: f64,
    /// Momentum flux plus pressure force, `(rho u^2 + p) A` [N].
    pub momentum: f64,
    /// Total enthalpy flow rate [W].
    pub energy: f64,
    /// Burnt-gas mass flow rate [kg/s].
    pub burned: f64,
}

impl Flux {
    fn as_array(&self) -> [f64; 4] {
        [self.mass, self.momentum, self.energy, self.burned]
    }

    fn from_array([mass, momentum, energy, burned]: [f64; 4]) -> Self {
        Self {
            mass,
            momentum,
            energy,
            burned,
        }
    }
}

/// A state and what a flux needs to know of its gas: `rho e / p` and `gamma`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(super) struct State {
    pub w: Primitive,
    pub energy: f64,
    pub gamma: f64,
}

impl State {
    fn side(&self) -> Side {
        let w = &self.w;
        Side {
            w: [w.density, w.velocity, w.pressure, w.burned_fraction],
            energy: self.energy,
            gamma: self.gamma,
        }
    }
}

/// Which end of the duct.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum End {
    /// `x = 0`.
    Left,
    /// `x = length`.
    Right,
}

impl End {
    /// Sign of the outward normal along the duct axis.
    pub(super) fn outward(self) -> f64 {
        match self {
            End::Left => -1.0,
            End::Right => 1.0,
        }
    }
}

/// Condition imposed at one end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Boundary {
    /// A rigid wall.
    Closed,
    /// An open end onto a still reservoir. By itself the reservoir pressure is
    /// imposed on the end face, an ideal pressure release;
    /// [`GasDuct::set_radiation`] adds to it the reaction of the air outside,
    /// which is what gives a mouth its end correction and takes the radiated
    /// sound out of the pipe. Outflow keeps the duct's entropy and
    /// chokes at Mach 1; inflow expands isentropically from the reservoir.
    Open {
        /// Reservoir pressure [Pa].
        pressure: f64,
        /// Reservoir temperature [K].
        temperature: f64,
        /// Reservoir burnt-gas mass fraction [-].
        burned_fraction: f64,
    },
    /// Whatever a valve or a junction says crosses the face, positive along
    /// `x` like every other flux here. The caller keeps it consistent: a burnt
    /// flow between zero and the mass flow, and no more than the gas can give.
    Flux(Flux),
}

/// Wall exchange, applied to every cell after each accepted substep, on a
/// circular section of the cell's area. Zero coefficients switch a term off.
/// Friction turns motion into heat in the gas and leaves its total energy
/// alone; only heat transfer moves energy through the wall.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Wall {
    /// Darcy friction factor [-].
    pub friction_factor: f64,
    /// Convective heat transfer coefficient [W/(m^2 K)].
    pub heat_transfer_coefficient: f64,
    /// Temperature of the wall [K].
    pub temperature: f64,
}

/// Why a step could not be completed. The state is left at the last substep
/// that was accepted, with mass and energy still accounted for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DuctError {
    /// No substep short enough kept density and pressure positive and the
    /// burnt fraction in range.
    Positivity,
    /// The stable substep is so small that the step is not worth finishing.
    TooManySubsteps,
    /// Whoever wanted the step has let go of it.
    Stopped,
}

impl fmt::Display for DuctError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DuctError::Positivity => write!(f, "gas duct lost positivity"),
            DuctError::TooManySubsteps => write!(f, "gas duct needs too many substeps"),
            DuctError::Stopped => write!(f, "gas duct was stopped"),
        }
    }
}

impl std::error::Error for DuctError {}

/// What became of an attempted update.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Settle {
    Clean,
    /// Some cells went to first order: coupled fluxes must be recomputed.
    Dropped,
    /// A first-order cell is still unphysical: the substep must be shortened.
    Stuck,
}

/// One duct and all the scratch memory its solver needs.
#[derive(Debug, Clone)]
pub struct GasDuct {
    gas: Gas,
    isa: Isa,
    dx: f64,
    cfl: f64,
    face_area: Vec<f64>,
    cell_area: Vec<f64>,
    inverse_area: Vec<f64>,
    inverse_diameter: Vec<f64>,
    /// Area change from each cell's left face to its right.
    area_change: Vec<f64>,
    /// The same over the cell's mean area.
    flare: Vec<f64>,
    /// Conserved state per unit length, `[rho A, rho u A, rho E A, rho Y A]`.
    state: Quad,
    candidate: Quad,
    /// The state of every cell as a primitive one, with a ghost beyond each
    /// end: cell `i` is at `i + 1`.
    centre: Quad,
    /// The primitive form of `candidate`.
    next: Quad,
    /// Half-step states on the left and right face of each cell.
    left_face: Quad,
    right_face: Quad,
    flux: Quad,
    /// Temperature of every cell, where the next solve for it starts, and the
    /// same for the substep being tried.
    temperature: Vec<f64>,
    next_temperature: Vec<f64>,
    /// Gas factors of `centre`, of `next`, and of the face states' energy.
    centre_factors: Factors,
    next_factors: Factors,
    left_energy: Vec<f64>,
    right_energy: Vec<f64>,
    /// Scratch: specific internal energy and `cv` of the update.
    internal: Vec<f64>,
    cv: Vec<f64>,
    /// Scratch: limited slopes, and wave speed bounds at the inside faces.
    slope: Quad,
    energy_slope: Vec<f64>,
    /// Scratch: pressure and velocity with two cells beyond each end.
    line: [Vec<f64>; 2],
    /// The two cells beyond each coupled end, where they are more of the same
    /// pipe.
    beyond: [Option<[[f64; 2]; 2]>; 2],
    slow: Vec<f64>,
    fast: Vec<f64>,
    first_order: Vec<bool>,
    /// Largest `|u| + c` in the duct, or nothing once a cell has been set.
    fastest: Option<f64>,
    boundary: [Boundary; 2],
    /// Loss coefficient of what flows in at each open end [-].
    inflow_loss: [f64; 2],
    end_state: [Primitive; 2],
    /// End face states of the substep being tried.
    trial_end_state: [Primitive; 2],
    end_flux: [Flux; 2],
    /// The load of the outside air on an open end that radiates.
    radiation: [Option<Radiator>; 2],
    /// Length of the substep being tried [s].
    substep: f64,
    wall: Wall,
    /// Ends whose flux is supplied by a network.
    coupled: [bool; 2],
    fallbacks: u64,
    sharpened_fallbacks: u64,
    rejections: u64,
}

impl GasDuct {
    /// Builds a duct of `length` metres whose `face_areas.len() - 1` equal
    /// cells have the given areas at their faces [m^2]. The gas starts at rest
    /// at 101325 Pa and 300 K, and both ends start closed. `gas` is usually a
    /// [`GasMixture`](super::gas_mixture::GasMixture).
    ///
    /// # Panics
    ///
    /// If there are fewer than two cells or a length, area or gas property is
    /// not physical.
    pub fn new(length: f64, face_areas: &[f64], gas: impl Into<Gas>) -> Self {
        let gas = gas.into();
        assert!(face_areas.len() >= 3, "a duct needs at least two cells");
        assert!(length > 0.0, "duct length must be positive");
        assert!(
            face_areas.iter().all(|a| *a > 0.0),
            "duct areas must be positive"
        );
        let n = face_areas.len() - 1;
        let cell_area: Vec<f64> = face_areas.windows(2).map(|a| 0.5 * (a[0] + a[1])).collect();
        let area_change: Vec<f64> = face_areas.windows(2).map(|a| a[1] - a[0]).collect();
        let flare = area_change
            .iter()
            .zip(&cell_area)
            .map(|(change, area)| change / area)
            .collect();
        let mut duct = Self {
            gas,
            isa: Isa::detect(),
            dx: length / n as f64,
            cfl: DEFAULT_CFL,
            face_area: face_areas.to_vec(),
            inverse_area: cell_area.iter().map(|a| 1.0 / a).collect(),
            inverse_diameter: cell_area
                .iter()
                .map(|a| 0.5 * (std::f64::consts::PI / a).sqrt())
                .collect(),
            cell_area,
            area_change,
            flare,
            state: Quad::new(n),
            candidate: Quad::new(n),
            centre: Quad::new(n + 2),
            next: Quad::new(n),
            left_face: Quad::new(n),
            right_face: Quad::new(n),
            flux: Quad::new(n + 1),
            temperature: vec![0.0; n],
            next_temperature: vec![0.0; n],
            centre_factors: Factors::new(n + 2),
            next_factors: Factors::new(n),
            left_energy: vec![0.0; n],
            right_energy: vec![0.0; n],
            internal: vec![0.0; n],
            cv: vec![0.0; n],
            slope: Quad::new(n),
            energy_slope: vec![0.0; n],
            line: [vec![0.0; n + 4], vec![0.0; n + 4]],
            beyond: [None; 2],
            slow: vec![0.0; n - 1],
            fast: vec![0.0; n - 1],
            first_order: vec![false; n],
            fastest: None,
            boundary: [Boundary::Closed; 2],
            inflow_loss: [0.0; 2],
            end_state: [Primitive::default(); 2],
            trial_end_state: [Primitive::default(); 2],
            end_flux: [Flux::default(); 2],
            radiation: [None; 2],
            substep: 0.0,
            wall: Wall::default(),
            coupled: [false; 2],
            fallbacks: 0,
            sharpened_fallbacks: 0,
            rejections: 0,
        };
        duct.fill(Primitive {
            density: gas.density(101_325.0, 300.0, 0.0),
            velocity: 0.0,
            pressure: 101_325.0,
            burned_fraction: 0.0,
        });
        duct
    }

    /// Runs this duct's cell loops as a processor without AVX2 would.
    #[cfg(test)]
    pub(super) fn use_portable(&mut self) {
        self.isa = Isa::portable();
    }

    /// Sets the fraction of the CFL limit a substep may use, in `(0, 1]`.
    pub fn set_cfl(&mut self, cfl: f64) {
        assert!(cfl > 0.0 && cfl <= 1.0, "CFL number must be in (0, 1]");
        self.cfl = cfl;
    }

    pub fn set_boundary(&mut self, end: End, boundary: Boundary) {
        self.boundary[end as usize] = boundary;
        self.end_state[end as usize] = self.cell(self.end_cell(end));
    }

    /// Makes an open end a mouth in the open air: the pressure outside its
    /// face is the reservoir's plus the reaction of the [`MouthLoad`], on a
    /// circle of the face's area. The load starts at rest.
    ///
    /// # Panics
    ///
    /// If the end has no [`Boundary::Open`].
    pub fn set_radiation(&mut self, end: End, flanged: bool) {
        let Boundary::Open {
            pressure,
            temperature,
            burned_fraction: y,
        } = self.boundary[end as usize]
        else {
            panic!("only an open end radiates");
        };
        let radius = (self.face_area(end) / std::f64::consts::PI).sqrt();
        self.radiation[end as usize] = Some(Radiator::new(
            MouthLoad::of(flanged),
            radius,
            LipGas {
                density: self.gas.density(pressure, temperature, y),
                sound_speed: (self.gas.gamma(temperature, y) * self.gas.r(y) * temperature).sqrt(),
                excess: 0.0,
            },
        ));
    }

    /// Gives an open end an entry loss: gas coming in through it loses `k`
    /// dynamic heads, `k rho v^2 / 2`, of total pressure. What leaves is not
    /// touched, and an end coupled to a network has none.
    pub fn set_inflow_loss(&mut self, end: End, k: f64) {
        assert!(k >= 0.0, "a loss coefficient cannot be negative");
        self.inflow_loss[end as usize] = k;
    }

    /// The gas the load of a radiating end is set from, which is what the sound
    /// it radiates must use. An end that does not radiate has its face's gas,
    /// as no hotter than outside.
    pub fn lip_gas(&self, end: End) -> LipGas {
        match &self.radiation[end as usize] {
            Some(radiator) => radiator.gas,
            None => {
                let w = self.end_state(end);
                LipGas {
                    density: w.density,
                    sound_speed: self.gas.sound_speed(&w),
                    excess: 0.0,
                }
            }
        }
    }

    pub fn set_wall(&mut self, wall: Wall) {
        self.wall = wall;
    }

    /// Puts the same state in every cell.
    pub fn fill(&mut self, w: Primitive) {
        for i in 0..self.cells() {
            self.set_cell(i, w);
        }
    }

    pub fn set_cell(&mut self, i: usize, w: Primitive) {
        let area = self.cell_area[i];
        let mass = w.density * area;
        let y = w.burned_fraction;
        let temperature = self.gas.temperature(w.pressure, w.density, y);
        self.state.set(
            i,
            [
                mass,
                mass * w.velocity,
                mass * (self.gas.internal_energy(temperature, y) + 0.5 * w.velocity * w.velocity),
                mass * y,
            ],
        );
        // What the conserved state gives back, round-off and all.
        let [mass, momentum, _, burned] = self.state.get(i);
        let density = mass * self.inverse_area[i];
        let held = Primitive {
            density,
            velocity: momentum / mass,
            pressure: density * self.gas.r(burned / mass) * temperature,
            burned_fraction: burned / mass,
        };
        self.centre.set_state(i + 1, held);
        let (energy, gamma) = self.gas.factors(&held);
        self.centre_factors.energy[i + 1] = energy;
        self.centre_factors.gamma[i + 1] = gamma;
        self.temperature[i] = temperature;
        self.fastest = None;
        if i == 0 {
            self.end_state[0] = w;
        }
        if i == self.cells() - 1 {
            self.end_state[1] = w;
        }
    }

    pub fn cell(&self, i: usize) -> Primitive {
        assert!(i < self.cells(), "no such cell");
        self.centre.state(i + 1)
    }

    pub fn cells(&self) -> usize {
        self.state.len()
    }

    /// Cell length [m].
    pub fn dx(&self) -> f64 {
        self.dx
    }

    /// Mean area of cell `i` [m^2].
    pub fn cell_area(&self, i: usize) -> f64 {
        self.cell_area[i]
    }

    pub fn gas(&self) -> Gas {
        self.gas
    }

    /// Gas mass in the duct [kg].
    pub fn total_mass(&self) -> f64 {
        self.total(0)
    }

    /// Sensible internal plus kinetic energy in the duct [J]: zero enthalpy at
    /// 298.15 K, so gas colder than that can make it negative.
    pub fn total_energy(&self) -> f64 {
        self.total(2)
    }

    /// Burnt-gas mass in the duct [kg].
    pub fn total_burned_mass(&self) -> f64 {
        self.total(3)
    }

    fn total(&self, k: usize) -> f64 {
        self.state.0[k].iter().sum::<f64>() * self.dx
    }

    /// Flux through an end, averaged over the last [`step`](Self::step), so
    /// that `mass * dt` is exactly the mass that crossed.
    pub fn end_flux(&self, end: End) -> Flux {
        self.end_flux[end as usize]
    }

    /// Gas state on the end face during the last substep.
    pub fn end_state(&self, end: End) -> Primitive {
        self.end_state[end as usize]
    }

    /// Cells dropped to first order to stay physical, since construction.
    pub fn first_order_fallbacks(&self) -> u64 {
        self.fallbacks
    }

    /// Cells whose fifth-order face values were unphysical and left at second
    /// order, since construction.
    pub fn sharpening_fallbacks(&self) -> u64 {
        self.sharpened_fallbacks
    }

    /// Substeps thrown away and retried at half length, since construction.
    pub fn rejected_substeps(&self) -> u64 {
        self.rejections
    }

    /// Longest substep the CFL limit allows in the present state [s].
    pub fn stable_dt(&self) -> f64 {
        let mut speed = self.fastest.unwrap_or_else(|| {
            self.isa
                .fastest_wave(&self.centre, &self.centre_factors.gamma, 1, self.cells())
        });
        for boundary in self.boundary {
            if let Boundary::Open {
                temperature,
                burned_fraction: y,
                ..
            } = boundary
            {
                let reservoir = self.gas.gamma(temperature, y) * self.gas.r(y) * temperature;
                speed = speed.max(reservoir.sqrt());
            }
        }
        self.cfl * self.dx / speed
    }

    /// Advances the duct by `dt` seconds, in as many equal substeps as the CFL
    /// limit asks for, and returns how many were used. One call may spend at
    /// most 10000 substeps: advance long stretches of time in several calls.
    pub fn step(&mut self, dt: f64) -> Result<usize, DuctError> {
        let mut crossed = [[0.0; 4]; 2];
        let mut remaining = dt;
        let mut used = 0;
        let mut rejected = 0;
        let mut shrink = 1.0;
        let mut result = Ok(());
        assert!(
            self.coupled == [false; 2],
            "a connected duct is stepped by its network"
        );
        while remaining > 0.0 {
            let needed = (remaining / (self.stable_dt() * shrink)).ceil().max(1.0);
            if needed > (MAX_SUBSTEPS - used) as f64 {
                // Halving a substep that keeps failing ends up here too.
                result = Err(if rejected > 0 {
                    DuctError::Positivity
                } else {
                    DuctError::TooManySubsteps
                });
                break;
            }
            let h = remaining / needed;
            if !self.try_substep(h) {
                self.rejections += 1;
                rejected += 1;
                if rejected > MAX_REJECTIONS {
                    result = Err(DuctError::Positivity);
                    break;
                }
                shrink *= 0.5;
                continue;
            }
            for (end, face) in [(0, 0), (1, self.cells())] {
                for (sum, f) in crossed[end].iter_mut().zip(self.flux.get(face)) {
                    *sum += f * h;
                }
            }
            used += 1;
            remaining = if needed <= 1.0 { 0.0 } else { remaining - h };
        }
        if dt > 0.0 {
            for (flux, sum) in self.end_flux.iter_mut().zip(crossed) {
                *flux = Flux {
                    mass: sum[0] / dt,
                    momentum: sum[1] / dt,
                    energy: sum[2] / dt,
                    burned: sum[3] / dt,
                };
            }
        }
        result.map(|()| used)
    }

    fn end_cell(&self, end: End) -> usize {
        match end {
            End::Left => 0,
            End::Right => self.cells() - 1,
        }
    }

    /// One step of length `h`, committed only if every cell comes out
    /// physical.
    fn try_substep(&mut self, h: f64) -> bool {
        self.begin();
        self.reconstruct(h);
        loop {
            match self.settle(h) {
                Settle::Clean => break,
                Settle::Dropped => {}
                Settle::Stuck => return false,
            }
        }
        self.commit(h);
        true
    }

    // A substep in stages, so that a network can put its coupled fluxes in
    // between them: begin, set_ghost, reconstruct, set_coupled_flux, settle
    // (both repeated while anything drops to first order), commit.

    pub(super) fn begin(&mut self) {
        self.first_order.fill(false);
    }

    /// Half-step face states, and the fluxes through every face that is not
    /// coupled to something outside the duct.
    pub(super) fn reconstruct(&mut self, h: f64) {
        self.substep = h;
        for end in [End::Left, End::Right] {
            if !self.is_coupled(end) {
                let ghost = self.ghost(end);
                self.set_ghost(end, ghost);
            }
        }
        let n = self.cells();
        for (w, slope) in self.centre.0.iter().zip(&mut self.slope.0) {
            self.isa.slopes(w, &mut slope[..n]);
        }
        self.isa
            .slopes(&self.centre_factors.energy, &mut self.energy_slope[..n]);
        self.fallbacks += self.isa.predict(
            h / self.dx,
            &self.flare,
            &self.centre,
            &self.centre_factors,
            &self.slope,
            &self.energy_slope,
            &mut self.left_face,
            &mut self.right_face,
            &mut self.left_energy,
            &mut self.right_energy,
        );
        let (first, last) = self.line_up();
        self.sharpened_fallbacks += self.isa.sharpen(
            h / self.dx,
            &self.flare,
            &self.centre,
            &self.centre_factors,
            &self.line,
            first,
            last,
            &mut self.left_face,
            &mut self.right_face,
        );
        self.isa.interior_fluxes(
            &self.face_area,
            &self.left_face,
            &self.right_face,
            &self.left_energy,
            &self.right_energy,
            &self.centre_factors,
            &mut self.slow,
            &mut self.fast,
            &mut self.flux,
        );
        for end in [End::Left, End::Right] {
            if !self.is_coupled(end) {
                self.apply_boundary(end);
            }
        }
    }

    /// Lays out in `line` the pressure and velocity of every cell and of two
    /// beyond each end, and returns the cells [`Isa::sharpen`] may take.
    ///
    /// Behind a wall the two are the cells' images, and across a joint of equal
    /// areas and cells they are the neighbour's, so every cell is taken. Past
    /// any other end only the ghost is known, and the end cell is left out.
    fn line_up(&mut self) -> (usize, usize) {
        let n = self.cells();
        let [pressure, velocity] = &mut self.line;
        pressure[2..n + 2].copy_from_slice(&self.centre.0[2][1..n + 1]);
        velocity[2..n + 2].copy_from_slice(&self.centre.0[1][1..n + 1]);
        let (mut first, mut last) = (0, n);
        for end in [End::Left, End::Right] {
            let wall = !self.coupled[end as usize]
                && matches!(self.boundary[end as usize], Boundary::Closed);
            let beyond = if wall {
                Some(self.end_pair(end).map(|[p, u]| [p, -u]))
            } else {
                self.beyond[end as usize]
            };
            // Where the two go, nearest first, and the ghost in `centre`.
            let (at, ghost) = match end {
                End::Left => ([1, 0], 0),
                End::Right => ([n + 2, n + 3], n + 1),
            };
            let [pressure, velocity] = &mut self.line;
            match beyond {
                Some(beyond) => {
                    for (j, [p, u]) in at.into_iter().zip(beyond) {
                        pressure[j] = p;
                        velocity[j] = u;
                    }
                }
                None => {
                    pressure[at[0]] = self.centre.0[2][ghost];
                    velocity[at[0]] = self.centre.0[1][ghost];
                    match end {
                        End::Left => first = 1,
                        End::Right => last = n - 1,
                    }
                }
            }
        }
        (first, last)
    }

    /// The two cells beyond a coupled end as pressure and velocity, nearest
    /// first, where they are a continuation of this duct.
    pub(super) fn set_beyond(&mut self, end: End, beyond: Option<[[f64; 2]; 2]>) {
        self.beyond[end as usize] = beyond;
    }

    /// The pressure and velocity of the two cells at an end, nearest first, as
    /// loaded for this substep.
    pub(super) fn end_pair(&self, end: End) -> [[f64; 2]; 2] {
        let n = self.cells();
        let at = match end {
            End::Left => [1, 2],
            End::Right => [n, n - 1],
        };
        at.map(|i| [self.centre.0[2][i], self.centre.0[1][i]])
    }

    /// Tries the update. A cell that comes out unphysical has both its faces
    /// recomputed at first order. The fluxes stay shared between neighbours, so
    /// this is as conservative as the scheme it replaces; it can unsettle a
    /// neighbour, hence the repeat.
    pub(super) fn settle(&mut self, h: f64) -> Settle {
        let n = self.cells();
        if self.first_order.contains(&true) {
            for i in 0..n {
                if self.first_order[i] {
                    // The neighbours' sides of these two faces drop too.
                    self.first_order_face(i);
                    self.first_order_face(i + 1);
                }
            }
        }
        self.next_temperature.copy_from_slice(&self.temperature);
        self.isa.update(
            h / self.dx,
            &self.inverse_area,
            &self.area_change,
            &self.state,
            &self.flux,
            &self.left_face,
            &self.right_face,
            &mut self.candidate,
            &mut self.next,
            &mut self.internal,
        );
        let bad = kernel::thermal(
            self.isa,
            &self.gas,
            &self.internal,
            &mut self.next,
            &mut self.next_temperature,
            &mut self.cv,
            &self.centre_factors,
            &mut self.next_factors,
        );
        if bad == 0 {
            return Settle::Clean;
        }
        for i in 0..n {
            if kernel::acceptable(self.next.get(i)) {
                continue;
            }
            if self.first_order[i] {
                return Settle::Stuck;
            }
            self.drop_to_first_order(i);
        }
        Settle::Dropped
    }

    fn drop_to_first_order(&mut self, i: usize) {
        self.first_order[i] = true;
        let centre = self.centre.get(i + 1);
        self.left_face.set(i, centre);
        self.right_face.set(i, centre);
        let energy = self.centre_factors.energy[i + 1];
        self.left_energy[i] = energy;
        self.right_energy[i] = energy;
        self.fallbacks += 1;
    }

    /// Whether the cell at an end has gone to first order in this substep.
    pub(super) fn end_dropped(&self, end: End) -> bool {
        self.first_order[self.end_cell(end)]
    }

    /// Takes the cell at an end to first order along with whatever it is
    /// coupled to.
    pub(super) fn drop_end(&mut self, end: End) {
        if !self.end_dropped(end) {
            self.drop_to_first_order(self.end_cell(end));
        }
    }

    /// Accepts the update last tried by [`settle`](Self::settle).
    pub(super) fn commit(&mut self, h: f64) {
        self.end_state = self.trial_end_state;
        for end in [End::Left, End::Right] {
            // The gas in the last cell, not on the face: the face's jumps from
            // the duct's to the reservoir's with the sign of the velocity, so
            // a pipe at rest would settle its load by rounding noise.
            let cell = self.cell(self.end_cell(end));
            let u = end.outward() * self.end_state[end as usize].velocity;
            if let (
                Boundary::Open {
                    temperature: outside,
                    ..
                },
                Some(radiator),
            ) = (
                self.boundary[end as usize],
                &mut self.radiation[end as usize],
            ) {
                let temperature =
                    self.gas
                        .temperature(cell.pressure, cell.density, cell.burned_fraction);
                let lip = LipGas {
                    density: cell.density,
                    sound_speed: self.gas.sound_speed(&cell),
                    excess: temperature - outside,
                };
                radiator.advance(h, u, lip);
            }
        }
        let Wall {
            friction_factor,
            heat_transfer_coefficient,
            temperature,
        } = self.wall;
        if friction_factor > 0.0 || heat_transfer_coefficient > 0.0 {
            let terms = WallTerms {
                gas: self.gas,
                friction: 0.5 * friction_factor.max(0.0) * h,
                heat: 4.0 * heat_transfer_coefficient.max(0.0) * h,
                wall_temperature: temperature,
                inverse_area: &self.inverse_area,
                inverse_diameter: &self.inverse_diameter,
            };
            self.isa.exchange_with_wall(
                &terms,
                &mut self.candidate,
                &mut self.next,
                &mut self.next_temperature,
                &self.cv,
                &mut self.next_factors,
            );
        }
        std::mem::swap(&mut self.state, &mut self.candidate);
        let n = self.cells();
        for (centre, next) in self.centre.0.iter_mut().zip(&self.next.0) {
            centre[1..=n].copy_from_slice(next);
        }
        std::mem::swap(&mut self.temperature, &mut self.next_temperature);
        self.centre_factors.energy[1..=n].copy_from_slice(&self.next_factors.energy);
        self.centre_factors.gamma[1..=n].copy_from_slice(&self.next_factors.gamma);
        self.fastest = Some(
            self.isa
                .fastest_wave(&self.next, &self.next_factors.gamma, 0, n),
        );
    }

    /// Hands an end over to whatever it is connected to.
    pub(super) fn couple(&mut self, end: End) {
        self.coupled[end as usize] = true;
    }

    pub(super) fn is_coupled(&self, end: End) -> bool {
        self.coupled[end as usize]
    }

    /// State of the cell at an end, as loaded for this substep.
    pub(super) fn end_centre(&self, end: End) -> State {
        let at = self.end_cell(end) + 1;
        State {
            w: self.centre.state(at),
            energy: self.centre_factors.energy[at],
            gamma: self.centre_factors.gamma[at],
        }
    }

    /// Half-step state on an end face, seen from inside.
    pub(super) fn end_inside(&self, end: End) -> State {
        let i = self.end_cell(end);
        let (w, energy) = match end {
            End::Left => (self.left_face.state(i), self.left_energy[i]),
            End::Right => (self.right_face.state(i), self.right_energy[i]),
        };
        State {
            w,
            energy,
            gamma: self.centre_factors.gamma[i + 1],
        }
    }

    /// The state the limiter is to see beyond a coupled end.
    pub(super) fn set_ghost(&mut self, end: End, ghost: State) {
        let at = match end {
            End::Left => 0,
            End::Right => self.cells() + 1,
        };
        self.centre.set_state(at, ghost.w);
        self.centre_factors.energy[at] = ghost.energy;
        self.centre_factors.gamma[at] = ghost.gamma;
    }

    /// Imposes the flux through a coupled end for the substep being tried.
    pub(super) fn set_coupled_flux(&mut self, end: End, flux: Flux, state: Primitive) {
        let face = self.end_face_index(end);
        self.flux.set(face, flux.as_array());
        self.trial_end_state[end as usize] = state;
    }

    /// Flux through an end face in the substep last tried.
    pub(super) fn substep_flux(&self, end: End) -> Flux {
        Flux::from_array(self.flux.get(self.end_face_index(end)))
    }

    pub(super) fn set_end_flux(&mut self, end: End, flux: Flux) {
        self.end_flux[end as usize] = flux;
    }

    /// Longest substep the waves on an end face allow in a cell, at the CFL
    /// limit itself [s].
    pub(super) fn end_wave_dt(&self, end: End) -> f64 {
        let w = self.trial_end_state[end as usize];
        self.dx / (w.velocity.abs() + self.gas.sound_speed(&w))
    }

    /// The same for the last accepted face state, with the CFL margin.
    pub(super) fn end_stable_dt(&self, end: End) -> f64 {
        let w = self.end_state[end as usize];
        self.cfl * self.dx / (w.velocity.abs() + self.gas.sound_speed(&w))
    }

    pub(super) fn face_area(&self, end: End) -> f64 {
        self.face_area[self.end_face_index(end)]
    }

    fn end_face_index(&self, end: End) -> usize {
        match end {
            End::Left => 0,
            End::Right => self.cells(),
        }
    }

    /// The cell beyond a free end, as far as the limiter is concerned.
    fn ghost(&self, end: End) -> State {
        let cell = self.end_centre(end);
        match self.boundary[end as usize] {
            Boundary::Closed => {
                let mut ghost = cell;
                ghost.w.velocity = -ghost.w.velocity;
                ghost
            }
            Boundary::Open { .. } => {
                mirrored_state(&self.gas, &self.end_state[end as usize], &cell)
            }
            // Nothing is known beyond an imposed flux: no slope.
            Boundary::Flux(_) => cell,
        }
    }

    /// The cell with index `i` and its gas factors.
    fn cell_side(&self, i: usize) -> Side {
        State {
            w: self.centre.state(i + 1),
            energy: self.centre_factors.energy[i + 1],
            gamma: self.centre_factors.gamma[i + 1],
        }
        .side()
    }

    /// An inside face at first order; an end face that is not coupled is solved
    /// again against the flat profile.
    fn first_order_face(&mut self, face: usize) {
        if face == 0 || face == self.cells() {
            let end = if face == 0 { End::Left } else { End::Right };
            if !self.is_coupled(end) {
                self.apply_boundary(end);
            }
        } else {
            let through = kernel::hllc(
                self.cell_side(face - 1),
                self.cell_side(face),
                self.face_area[face],
            );
            self.flux.set(face, through);
        }
    }

    /// Solves the boundary condition at a free end.
    fn apply_boundary(&mut self, end: End) {
        let inside = self.end_inside(end);
        let area = self.face_area(end);
        let (flux, state) = match self.boundary[end as usize] {
            Boundary::Closed => closed_end(&self.gas, &inside, end.outward(), area),
            Boundary::Open {
                pressure,
                temperature,
                burned_fraction,
            } => {
                let face = self.open_face(&inside, end, pressure, temperature, burned_fraction);
                (physical_flux(&self.gas, &face, area), face)
            }
            Boundary::Flux(flux) => (flux, inside.w),
        };
        let face = self.end_face_index(end);
        self.flux.set(face, flux.as_array());
        self.trial_end_state[end as usize] = state;
    }

    /// The face state of an open end. Behind a radiating mouth the outside
    /// pressure depends on the velocity it gives, `q = p + rest + resistance
    /// u(q)`, and the two are solved together: `u` falls as `q` rises, so there
    /// is one root.
    fn open_face(
        &self,
        inside: &State,
        end: End,
        pressure: f64,
        temperature: f64,
        burned_fraction: f64,
    ) -> Primitive {
        let gas = &self.gas;
        let outward = end.outward();
        let last = -outward * self.end_state[end as usize].velocity;
        let against = |pressure: f64| {
            let reservoir = Primitive {
                density: gas.density(pressure, temperature, burned_fraction),
                velocity: 0.0,
                pressure,
                burned_fraction,
            };
            let out = departing(gas, inside, pressure, outward);
            let loss = self.inflow_loss[end as usize];
            Still::new(gas, reservoir).lossy_end(inside, outward, last, out, loss)
        };
        let Some(radiator) = &self.radiation[end as usize] else {
            return against(pressure);
        };
        let (resistance, rest) = radiator.over(self.substep);
        // A mouth cannot pull the air outside down to nothing.
        let floor = 0.1 * pressure;
        let mismatch = |q: f64| {
            let u = outward * against(q.max(floor)).velocity;
            pressure + rest - q + resistance * u
        };
        let impedance = (inside.gamma * inside.w.pressure * inside.w.density).sqrt();
        let guess = (pressure + rest - resistance * last).max(floor);
        let mut slope = -1.0 - resistance / impedance;
        let tolerance = 1e-9 * pressure;
        let q = secant(guess, &mut slope, tolerance, mismatch).unwrap_or_else(|| {
            bracketed_root(
                floor,
                2.0 * pressure.max(inside.w.pressure),
                tolerance,
                mismatch,
            )
        });
        against(q.max(floor))
    }
}

/// Flux through a closed end of `area` and the gas state on it.
pub(super) fn closed_end(gas: &Gas, inside: &State, outward: f64, area: f64) -> (Flux, Primitive) {
    let &State {
        w: ref inside,
        gamma,
        ..
    } = inside;
    let pressure = gas.wall_pressure(inside, gamma, outward * inside.velocity);
    let flux = Flux {
        momentum: pressure * area,
        ..Flux::default()
    };
    let face = Primitive {
        density: gas.density_behind_wave(inside, gamma, pressure),
        velocity: 0.0,
        pressure,
        burned_fraction: inside.burned_fraction,
    };
    (flux, face)
}

/// The speed at which gas at `inside` would leave through an end facing a
/// still reservoir at `pressure`: positive if it leaves at all.
pub(super) fn departing(gas: &Gas, inside: &State, pressure: f64, outward: f64) -> f64 {
    let (inside, g) = (&inside.w, inside.gamma);
    let leaving = outward * inside.velocity;
    if deaf(inside, g, pressure, leaving) {
        leaving
    } else {
        leaving - gas.wave_velocity_jump(inside, g, pressure)
    }
}

/// Supersonic outflow hears nothing from outside, unless the reservoir is high
/// enough to drive a shock back up the duct.
fn deaf(inside: &Primitive, g: f64, pressure: f64, leaving: f64) -> bool {
    let c = (g * inside.pressure / inside.density).sqrt();
    let strength = || (g + 1.0) / (2.0 * g) * pressure / inside.pressure + (g - 1.0) / (2.0 * g);
    leaving >= c && (pressure <= inside.pressure || leaving >= c * strength().sqrt())
}

/// What a limiter is to see beyond an end whose face state is known. That state
/// is half a cell out, so mirroring the cell through it gives a second-order
/// slope right up to the end. The burnt fraction takes the face value itself:
/// mirrored, it could carry the reconstruction outside `0..=1`.
pub(super) fn mirrored_through_face(face: &Primitive, cell: &Primitive) -> Primitive {
    Primitive {
        burned_fraction: face.burned_fraction,
        ..Primitive::zip(face, cell, |face, a| 2.0 * face - a)
    }
}

/// A still reservoir facing one or more open ends. What inflow needs of it
/// alone is worked out once, and only if something flows in.
pub(super) struct Still<'a> {
    gas: &'a Gas,
    pub w: Primitive,
    source: OnceCell<Source>,
    /// The speed of sound gas drawn from here would reach at a throat.
    throat: OnceCell<f64>,
}

#[derive(Clone, Copy)]
struct Source {
    r: f64,
    temperature: f64,
    cp: f64,
    enthalpy: f64,
    entropy: f64,
}

impl<'a> Still<'a> {
    pub fn new(gas: &'a Gas, w: Primitive) -> Self {
        Self {
            gas,
            w,
            source: OnceCell::new(),
            throat: OnceCell::new(),
        }
    }

    fn source(&self) -> Source {
        *self.source.get_or_init(|| {
            let (gas, y) = (self.gas, self.w.burned_fraction);
            let temperature = gas.temperature(self.w.pressure, self.w.density, y);
            let (r, cp, enthalpy) = gas.properties(temperature, y);
            Source {
                r,
                temperature,
                cp,
                enthalpy,
                entropy: gas.entropy(temperature, y),
            }
        })
    }

    fn sonic_speed(&self) -> f64 {
        *self.throat.get_or_init(|| {
            let (gas, y) = (self.gas, self.w.burned_fraction);
            let Source { r, temperature, .. } = self.source();
            let t = gas.sonic_temperature(temperature, y);
            (gas.gamma(t, y) * r * t).sqrt()
        })
    }

    /// Gas state on an open end face that looks into this reservoir, given the
    /// state just `inside` it, the sign of the outward normal and the speed the
    /// gas would leave at, from [`departing`].
    ///
    /// `guess` is the speed the gas last came in at, or zero.
    ///
    /// Pressure and velocity are joined to the inside state across one acoustic
    /// wave, so the entropy on the far side is free to be the reservoir's: hot
    /// gas inside does not stop cold gas being drawn in.
    pub fn open_end(&self, inside: &State, outward: f64, guess: f64, out: f64) -> Primitive {
        self.lossy_end(inside, outward, guess, out, 0.0)
    }

    /// [`Self::open_end`] with inflow losing `k` dynamic heads of the
    /// reservoir's total pressure on the way in. Total enthalpy is kept, as
    /// through any throttling.
    fn lossy_end(&self, inside: &State, outward: f64, guess: f64, out: f64, k: f64) -> Primitive {
        let gas = self.gas;
        let reservoir = &self.w;
        let (inside, g) = (&inside.w, inside.gamma);
        let c = (g * inside.pressure / inside.density).sqrt();
        // Velocity out of the duct.
        let leaving = outward * inside.velocity;
        let state = |density, speed: f64, pressure, burned_fraction| Primitive {
            density,
            velocity: outward * speed,
            pressure,
            burned_fraction,
        };

        if out > 0.0 {
            if deaf(inside, g, reservoir.pressure, leaving) {
                return *inside;
            }
            let density = gas.density_behind_wave(inside, g, reservoir.pressure);
            if out <= (g * reservoir.pressure / density).sqrt() {
                return state(density, out, reservoir.pressure, inside.burned_fraction);
            }
            if reservoir.pressure < inside.pressure {
                // Choked: the exit sits at the sonic point of the fan.
                let sonic = (2.0 * c + (g - 1.0) * leaving) / (g + 1.0);
                let pressure = inside.pressure * (sonic / c).powf(2.0 * g / (g - 1.0));
                let density = inside.density * (sonic / c).powf(2.0 / (g - 1.0));
                return state(density, sonic, pressure, inside.burned_fraction);
            }
            return state(density, out, reservoir.pressure, inside.burned_fraction);
        }

        // Inflow at speed `w`, expanded isentropically from rest: Newton's method
        // on the velocity the two sides must share, held inside a bracket. The
        // mismatch increases with `w` and is negative at rest.
        let y = reservoir.burned_fraction;
        let Source {
            r,
            temperature: rest,
            cp,
            enthalpy: total,
            entropy,
        } = self.source();
        // The speed of sound the gas would reach at the throat. Finding it takes a
        // solve, so it is found only if the inflow gets near the constant
        // `gamma` figure.
        let held = cp / (cp - r);
        let mut choked = (held * r * rest * 2.0 / (held + 1.0)).sqrt();
        let mut exact = false;
        let (mut low, mut high, mut bounded) = (0.0, choked, false);
        let mut w = guess.clamp(0.0, choked);
        let (mut p, mut t) = (reservoir.pressure, rest);
        for _ in 0..60 {
            if !exact && w > 0.9 * choked {
                choked = self.sonic_speed();
                (exact, w) = (true, w.min(choked));
            }
            t = gas.temperature_from_h(total - 0.5 * w * w, y, t);
            p = reservoir.pressure * ((gas.entropy(t, y) - entropy) / r).exp();
            // The total pressure drawn from is `p0 - k rho w^2 / 2`, `rho` being
            // that on the face, so the face pressure solves itself.
            p /= 1.0 + 0.5 * k * p * w * w / (r * t * reservoir.pressure);
            let (jump, slope) = gas.wave_jump_and_slope(inside, g, c, p);
            let mismatch = leaving - jump + w;
            if mismatch.abs() <= 1e-12 * c || (w >= choked && mismatch <= 0.0) {
                break;
            }
            if mismatch > 0.0 {
                (high, bounded) = (w, true);
            } else {
                low = w;
            }
            // Along the isentrope the pressure falls as `dp/dw = -rho w`.
            // The loss steepens it: near enough `-(1 + k) rho w` at low speed.
            let next = w - mismatch / (1.0 + slope * p * w * (1.0 + k) / (r * t));
            w = if next > low && next < high {
                next
            } else if next >= high && !bounded {
                // Short of the exact figure, the next pass will correct it.
                choked
            } else {
                0.5 * (low + high)
            };
        }
        state(p / (r * t), -w, p, y)
    }
}

/// [`Still::open_end`] from scratch, as the tests call it.
#[cfg(test)]
pub(super) fn open_end(
    gas: &Gas,
    inside: &State,
    reservoir: &Primitive,
    outward: f64,
    guess: f64,
) -> Primitive {
    let out = departing(gas, inside, reservoir.pressure, outward);
    Still::new(gas, *reservoir).open_end(inside, outward, guess, out)
}

/// [`mirrored_through_face`] with the gas factors the limiter also wants.
pub(super) fn mirrored_state(gas: &Gas, face: &Primitive, cell: &State) -> State {
    let (energy, gamma) = gas.factors(face);
    State {
        w: mirrored_through_face(face, &cell.w),
        energy: 2.0 * energy - cell.energy,
        gamma,
    }
}

/// Flux of one state through a face of `area`.
pub(super) fn physical_flux(gas: &Gas, w: &Primitive, area: f64) -> Flux {
    let mass = w.density * w.velocity * area;
    Flux {
        mass,
        momentum: (w.density * w.velocity * w.velocity + w.pressure) * area,
        energy: mass * gas.total_enthalpy(w),
        burned: mass * w.burned_fraction,
    }
}

/// The kernel's Riemann solver, for the one face between two ducts.
pub(super) fn hllc(l: &State, r: &State, area: f64) -> Flux {
    Flux::from_array(kernel::hllc(l.side(), r.side(), area))
}

#[cfg(test)]
mod tests;
