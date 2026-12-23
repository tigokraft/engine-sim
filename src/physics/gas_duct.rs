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
//! MUSCL-Hancock with a monotonised-central limiter on the primitive variables
//! and HLLC fluxes. `x` points from the left end to the right end, and every
//! flux and velocity in this module is positive along `x`.

mod kernel;

use std::fmt;

#[cfg(test)]
use kernel::monotonised_central;
use kernel::{Fluid, Quad, WallTerms};

/// Default fraction of the CFL limit a substep may use.
pub(super) const DEFAULT_CFL: f64 = 0.8;
/// Substeps one [`GasDuct::step`] may spend before giving up.
pub(super) const MAX_SUBSTEPS: usize = 10_000;
/// Halvings of the substep one [`GasDuct::step`] may spend before giving up.
pub(super) const MAX_REJECTIONS: usize = 40;
/// Round-off allowed outside `0..=1` before a burnt fraction counts as broken.
const FRACTION_SLACK: f64 = 1e-12;

/// The equation of state: a perfect gas with constant properties.
///
/// Every thermodynamic relation the solver uses is a method here, so that
/// variable properties have one place to arrive.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gas {
    /// Ratio of specific heats [-].
    pub gamma: f64,
    /// Specific gas constant [J/(kg K)].
    pub gas_constant: f64,
}

impl Gas {
    /// Internal energy per unit volume [J/m^3].
    pub(super) fn internal_energy_density(&self, pressure: f64) -> f64 {
        pressure / (self.gamma - 1.0)
    }

    /// Speed of sound [m/s].
    pub fn sound_speed(&self, pressure: f64, density: f64) -> f64 {
        (self.gamma * pressure / density).sqrt()
    }

    /// Temperature [K].
    pub fn temperature(&self, pressure: f64, density: f64) -> f64 {
        pressure / (density * self.gas_constant)
    }

    /// Density [kg/m^3].
    pub fn density(&self, pressure: f64, temperature: f64) -> f64 {
        pressure / (self.gas_constant * temperature)
    }

    /// Specific enthalpy plus kinetic energy, per unit volume [J/m^3].
    pub(super) fn total_enthalpy_density(&self, w: &Primitive) -> f64 {
        self.internal_energy_density(w.pressure)
            + w.pressure
            + 0.5 * w.density * w.velocity * w.velocity
    }

    /// Velocity change across one acoustic wave that takes `state` to
    /// `pressure`: Toro's pressure function, a shock if the pressure rises and
    /// an isentropic fan if it falls.
    pub(super) fn wave_velocity_jump(&self, state: &Primitive, pressure: f64) -> f64 {
        let g = self.gamma;
        if pressure > state.pressure {
            let a = 2.0 / ((g + 1.0) * state.density);
            let b = (g - 1.0) / (g + 1.0) * state.pressure;
            (pressure - state.pressure) * (a / (pressure + b)).sqrt()
        } else {
            let c = self.sound_speed(state.pressure, state.density);
            2.0 * c / (g - 1.0) * ((pressure / state.pressure).powf((g - 1.0) / (2.0 * g)) - 1.0)
        }
    }

    /// [`wave_velocity_jump`](Self::wave_velocity_jump) and its derivative in
    /// `pressure`, with the state's sound speed `c` already known.
    pub(super) fn wave_jump_and_slope(
        &self,
        state: &Primitive,
        c: f64,
        pressure: f64,
    ) -> (f64, f64) {
        let g = self.gamma;
        if pressure > state.pressure {
            let a = 2.0 / ((g + 1.0) * state.density);
            let b = (g - 1.0) / (g + 1.0) * state.pressure;
            let root = (a / (pressure + b)).sqrt();
            let rise = pressure - state.pressure;
            (rise * root, root * (1.0 - 0.5 * rise / (pressure + b)))
        } else {
            let z = (pressure / state.pressure).powf((g - 1.0) / (2.0 * g));
            (2.0 * c / (g - 1.0) * (z - 1.0), c * z / (g * pressure))
        }
    }

    /// Density behind the acoustic wave that takes `state` to `pressure`.
    pub(super) fn density_behind_wave(&self, state: &Primitive, pressure: f64) -> f64 {
        let ratio = pressure / state.pressure;
        if ratio > 1.0 {
            let m = (self.gamma - 1.0) / (self.gamma + 1.0);
            state.density * (ratio + m) / (m * ratio + 1.0)
        } else {
            state.density * ratio.powf(1.0 / self.gamma)
        }
    }

    /// Pressure on a wall that `state` approaches at `speed` (negative when
    /// receding): the exact solution of the mirrored Riemann problem.
    pub(super) fn wall_pressure(&self, state: &Primitive, speed: f64) -> f64 {
        let g = self.gamma;
        if speed > 0.0 {
            let a = 2.0 / ((g + 1.0) * state.density);
            let b = (g - 1.0) / (g + 1.0) * state.pressure;
            let s2 = speed * speed;
            let rise = (s2 + (s2 * s2 + 4.0 * a * s2 * (state.pressure + b)).sqrt()) / (2.0 * a);
            state.pressure + rise
        } else {
            let c = self.sound_speed(state.pressure, state.density);
            let base = (1.0 + 0.5 * (g - 1.0) * speed / c).max(0.0);
            state.pressure * base.powf(2.0 * g / (g - 1.0))
        }
    }
}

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
    /// An ideal open end onto a still reservoir. The reservoir pressure is
    /// imposed on the end face itself, so there is no end correction: a caller
    /// wanting one lengthens the duct. Outflow keeps the duct's entropy and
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
}

impl fmt::Display for DuctError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DuctError::Positivity => write!(f, "gas duct lost positivity"),
            DuctError::TooManySubsteps => write!(f, "gas duct needs too many substeps"),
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
    /// Scratch: limited slopes, and wave speed bounds at the inside faces.
    slope: Quad,
    slow: Vec<f64>,
    fast: Vec<f64>,
    first_order: Vec<bool>,
    /// Largest `|u| + c` in the duct, or nothing once a cell has been set.
    fastest: Option<f64>,
    boundary: [Boundary; 2],
    end_state: [Primitive; 2],
    /// End face states of the substep being tried.
    trial_end_state: [Primitive; 2],
    end_flux: [Flux; 2],
    wall: Wall,
    /// Ends whose flux is supplied by a network.
    coupled: [bool; 2],
    fallbacks: u64,
    rejections: u64,
}

impl GasDuct {
    /// Builds a duct of `length` metres whose `face_areas.len() - 1` equal
    /// cells have the given areas at their faces [m^2]. The gas starts at rest
    /// at 101325 Pa and 300 K, and both ends start closed.
    ///
    /// # Panics
    ///
    /// If there are fewer than two cells or a length, area or gas property is
    /// not physical.
    pub fn new(length: f64, face_areas: &[f64], gas: Gas) -> Self {
        assert!(face_areas.len() >= 3, "a duct needs at least two cells");
        assert!(length > 0.0, "duct length must be positive");
        assert!(
            face_areas.iter().all(|a| *a > 0.0),
            "duct areas must be positive"
        );
        assert!(
            gas.gamma > 1.0 && gas.gas_constant > 0.0,
            "gas properties must be physical"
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
            slope: Quad::new(n),
            slow: vec![0.0; n - 1],
            fast: vec![0.0; n - 1],
            first_order: vec![false; n],
            fastest: None,
            boundary: [Boundary::Closed; 2],
            end_state: [Primitive::default(); 2],
            trial_end_state: [Primitive::default(); 2],
            end_flux: [Flux::default(); 2],
            wall: Wall::default(),
            coupled: [false; 2],
            fallbacks: 0,
            rejections: 0,
        };
        duct.fill(Primitive {
            density: gas.density(101_325.0, 300.0),
            velocity: 0.0,
            pressure: 101_325.0,
            burned_fraction: 0.0,
        });
        duct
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
        self.state.set(
            i,
            [
                mass,
                mass * w.velocity,
                (self.gas.internal_energy_density(w.pressure)
                    + 0.5 * w.density * w.velocity * w.velocity)
                    * area,
                mass * w.burned_fraction,
            ],
        );
        let held = kernel::primitive(
            Fluid::of(&self.gas),
            self.state.get(i),
            self.inverse_area[i],
        );
        self.centre.set(i + 1, held);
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

    /// Internal plus kinetic energy in the duct [J].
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

    /// Substeps thrown away and retried at half length, since construction.
    pub fn rejected_substeps(&self) -> u64 {
        self.rejections
    }

    /// Longest substep the CFL limit allows in the present state [s].
    pub fn stable_dt(&self) -> f64 {
        let mut speed = self
            .fastest
            .unwrap_or_else(|| kernel::fastest_wave(&self.gas, &self.centre, 1, self.cells()));
        for boundary in self.boundary {
            if let Boundary::Open { temperature, .. } = boundary {
                let reservoir = self.gas.gamma * self.gas.gas_constant * temperature;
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

    /// One MUSCL-Hancock step of length `h`, committed only if every cell comes
    /// out physical.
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
        for end in [End::Left, End::Right] {
            if !self.is_coupled(end) {
                let ghost = self.ghost(end);
                self.set_ghost(end, ghost);
            }
        }
        self.fallbacks += kernel::predict(
            &self.gas,
            h / self.dx,
            &self.flare,
            &self.centre,
            &mut self.slope,
            &mut self.left_face,
            &mut self.right_face,
        );
        kernel::interior_fluxes(
            &self.gas,
            &self.face_area,
            &self.left_face,
            &self.right_face,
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
        let bad = kernel::update(
            &self.gas,
            h / self.dx,
            &self.inverse_area,
            &self.area_change,
            &self.state,
            &self.flux,
            &self.left_face,
            &self.right_face,
            &mut self.candidate,
            &mut self.next,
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
        let Wall {
            friction_factor,
            heat_transfer_coefficient,
            temperature,
        } = self.wall;
        if friction_factor > 0.0 || heat_transfer_coefficient > 0.0 {
            let cv = self.gas.gas_constant / (self.gas.gamma - 1.0);
            let terms = WallTerms {
                gas: self.gas,
                friction: 0.5 * friction_factor.max(0.0) * h,
                heat: 4.0 * heat_transfer_coefficient.max(0.0) * h / cv,
                wall_temperature: temperature,
                inverse_area: &self.inverse_area,
                inverse_diameter: &self.inverse_diameter,
            };
            kernel::exchange_with_wall(&terms, &mut self.candidate, &mut self.next);
        }
        std::mem::swap(&mut self.state, &mut self.candidate);
        let n = self.cells();
        for (centre, next) in self.centre.0.iter_mut().zip(&self.next.0) {
            centre[1..=n].copy_from_slice(next);
        }
        self.fastest = Some(kernel::fastest_wave(&self.gas, &self.next, 0, n));
    }

    /// Hands an end over to whatever it is connected to.
    pub(super) fn couple(&mut self, end: End) {
        self.coupled[end as usize] = true;
    }

    pub(super) fn is_coupled(&self, end: End) -> bool {
        self.coupled[end as usize]
    }

    /// State of the cell at an end, as loaded for this substep.
    pub(super) fn end_centre(&self, end: End) -> Primitive {
        self.centre.state(self.end_cell(end) + 1)
    }

    /// Half-step state on an end face, seen from inside.
    pub(super) fn end_inside(&self, end: End) -> Primitive {
        match end {
            End::Left => self.left_face.state(0),
            End::Right => self.right_face.state(self.cells() - 1),
        }
    }

    /// The state the limiter is to see beyond a coupled end.
    pub(super) fn set_ghost(&mut self, end: End, ghost: Primitive) {
        let at = match end {
            End::Left => 0,
            End::Right => self.cells() + 1,
        };
        self.centre.set_state(at, ghost);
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
        self.dx / (w.velocity.abs() + self.gas.sound_speed(w.pressure, w.density))
    }

    /// The same for the last accepted face state, with the CFL margin.
    pub(super) fn end_stable_dt(&self, end: End) -> f64 {
        let w = self.end_state[end as usize];
        self.cfl * self.dx / (w.velocity.abs() + self.gas.sound_speed(w.pressure, w.density))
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
    fn ghost(&self, end: End) -> Primitive {
        let w = self.end_centre(end);
        match self.boundary[end as usize] {
            Boundary::Closed => Primitive {
                velocity: -w.velocity,
                ..w
            },
            Boundary::Open { .. } => mirrored_through_face(&self.end_state[end as usize], &w),
            // Nothing is known beyond an imposed flux: no slope.
            Boundary::Flux(_) => w,
        }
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
                Fluid::of(&self.gas),
                self.centre.get(face),
                self.centre.get(face + 1),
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
                let reservoir = Primitive {
                    density: self.gas.density(pressure, temperature),
                    velocity: 0.0,
                    pressure,
                    burned_fraction,
                };
                let last = -end.outward() * self.end_state[end as usize].velocity;
                let face = open_end(&self.gas, &inside, &reservoir, end.outward(), last);
                (physical_flux(&self.gas, &face, area), face)
            }
            Boundary::Flux(flux) => (flux, inside),
        };
        let face = self.end_face_index(end);
        self.flux.set(face, flux.as_array());
        self.trial_end_state[end as usize] = state;
    }
}

/// Flux through a closed end of `area` and the gas state on it.
pub(super) fn closed_end(
    gas: &Gas,
    inside: &Primitive,
    outward: f64,
    area: f64,
) -> (Flux, Primitive) {
    let pressure = gas.wall_pressure(inside, outward * inside.velocity);
    let flux = Flux {
        momentum: pressure * area,
        ..Flux::default()
    };
    let face = Primitive {
        density: gas.density_behind_wave(inside, pressure),
        velocity: 0.0,
        pressure,
        burned_fraction: inside.burned_fraction,
    };
    (flux, face)
}

/// Gas state on an open end face, given the state just `inside` it, the still
/// `reservoir` outside and the sign of the outward normal.
///
/// `guess` is the speed the gas last came in at, or zero.
///
/// Pressure and velocity are joined to the inside state across one acoustic
/// wave, so the entropy on the far side is free to be the reservoir's: hot gas
/// inside does not stop cold gas being drawn in.
pub(super) fn open_end(
    gas: &Gas,
    inside: &Primitive,
    reservoir: &Primitive,
    outward: f64,
    guess: f64,
) -> Primitive {
    let g = gas.gamma;
    let c = gas.sound_speed(inside.pressure, inside.density);
    // Velocity out of the duct.
    let leaving = outward * inside.velocity;
    let state = |density, speed: f64, pressure, burned_fraction| Primitive {
        density,
        velocity: outward * speed,
        pressure,
        burned_fraction,
    };

    if deaf(gas, inside, reservoir.pressure, leaving) {
        return *inside;
    }

    let out = leaving - gas.wave_velocity_jump(inside, reservoir.pressure);
    if out > 0.0 {
        let density = gas.density_behind_wave(inside, reservoir.pressure);
        if out <= gas.sound_speed(reservoir.pressure, density) {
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
    let c0 = gas.sound_speed(reservoir.pressure, reservoir.density);
    let choked = c0 * (2.0 / (g + 1.0)).sqrt();
    let (mut low, mut high, mut bounded) = (0.0, choked, false);
    let mut w = guess.clamp(0.0, choked);
    let (mut p, mut square) = (reservoir.pressure, c0 * c0);
    for _ in 0..60 {
        square = c0 * c0 - 0.5 * (g - 1.0) * w * w;
        p = reservoir.pressure * (square / (c0 * c0)).powf(g / (g - 1.0));
        let (jump, slope) = gas.wave_jump_and_slope(inside, c, p);
        let mismatch = leaving - jump + w;
        if mismatch.abs() <= 1e-12 * c0 || (w >= choked && mismatch <= 0.0) {
            break;
        }
        if mismatch > 0.0 {
            (high, bounded) = (w, true);
        } else {
            low = w;
        }
        // The pressure falls as `dp/dw = -gamma p w / c^2`.
        let next = w - mismatch / (1.0 + slope * g * p * w / square);
        w = if next > low && next < high {
            next
        } else if next >= high && !bounded {
            choked
        } else {
            0.5 * (low + high)
        };
    }
    state(g * p / square, -w, p, reservoir.burned_fraction)
}

/// Whether gas at `inside` would leave through an end facing a still reservoir
/// at `pressure`, without solving for how fast.
pub(super) fn leaves(gas: &Gas, inside: &Primitive, pressure: f64, outward: f64) -> bool {
    let leaving = outward * inside.velocity;
    deaf(gas, inside, pressure, leaving) || leaving > gas.wave_velocity_jump(inside, pressure)
}

/// Supersonic outflow hears nothing from outside, unless the reservoir is high
/// enough to drive a shock back up the duct.
fn deaf(gas: &Gas, inside: &Primitive, pressure: f64, leaving: f64) -> bool {
    let g = gas.gamma;
    let c = gas.sound_speed(inside.pressure, inside.density);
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

/// Flux of one state through a face of `area`.
pub(super) fn physical_flux(gas: &Gas, w: &Primitive, area: f64) -> Flux {
    let mass = w.density * w.velocity * area;
    Flux {
        mass,
        momentum: (w.density * w.velocity * w.velocity + w.pressure) * area,
        energy: w.velocity * gas.total_enthalpy_density(w) * area,
        burned: mass * w.burned_fraction,
    }
}

/// The kernel's Riemann solver, for the one face between two ducts.
pub(super) fn hllc(gas: &Gas, l: &Primitive, r: &Primitive, area: f64) -> Flux {
    let states = |w: &Primitive| [w.density, w.velocity, w.pressure, w.burned_fraction];
    Flux::from_array(kernel::hllc(Fluid::of(gas), states(l), states(r), area))
}

#[cfg(test)]
mod tests;
