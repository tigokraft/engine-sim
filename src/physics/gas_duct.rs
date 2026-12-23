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

use std::fmt;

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

    /// Pressure from the internal energy per unit volume [Pa].
    fn pressure_from_energy(&self, internal_energy_density: f64) -> f64 {
        (self.gamma - 1.0) * internal_energy_density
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

    pub(super) fn is_physical(&self) -> bool {
        self.density > 0.0 && self.pressure > 0.0 && self.velocity.is_finite()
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
    /// Conserved state per unit length, `[rho A, rho u A, rho E A, rho Y A]`.
    state: Vec<[f64; 4]>,
    candidate: Vec<[f64; 4]>,
    centre: Vec<Primitive>,
    /// Half-step states on the left and right face of each cell.
    left_face: Vec<Primitive>,
    right_face: Vec<Primitive>,
    flux: Vec<Flux>,
    first_order: Vec<bool>,
    boundary: [Boundary; 2],
    end_state: [Primitive; 2],
    /// End face states of the substep being tried.
    trial_end_state: [Primitive; 2],
    end_flux: [Flux; 2],
    wall: Wall,
    /// Ends whose flux is supplied by a network, and what lies beyond them.
    coupled: [bool; 2],
    coupled_ghost: [Primitive; 2],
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
        let cell_area = face_areas.windows(2).map(|a| 0.5 * (a[0] + a[1])).collect();
        let mut duct = Self {
            gas,
            dx: length / n as f64,
            cfl: DEFAULT_CFL,
            face_area: face_areas.to_vec(),
            cell_area,
            state: vec![[0.0; 4]; n],
            candidate: vec![[0.0; 4]; n],
            centre: vec![Primitive::default(); n],
            left_face: vec![Primitive::default(); n],
            right_face: vec![Primitive::default(); n],
            flux: vec![Flux::default(); n + 1],
            first_order: vec![false; n],
            boundary: [Boundary::Closed; 2],
            end_state: [Primitive::default(); 2],
            trial_end_state: [Primitive::default(); 2],
            end_flux: [Flux::default(); 2],
            wall: Wall::default(),
            coupled: [false; 2],
            coupled_ghost: [Primitive::default(); 2],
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
        self.state[i] = [
            mass,
            mass * w.velocity,
            (self.gas.internal_energy_density(w.pressure)
                + 0.5 * w.density * w.velocity * w.velocity)
                * area,
            mass * w.burned_fraction,
        ];
        if i == 0 {
            self.end_state[0] = w;
        }
        if i == self.cells() - 1 {
            self.end_state[1] = w;
        }
    }

    pub fn cell(&self, i: usize) -> Primitive {
        primitive(&self.gas, &self.state[i], self.cell_area[i])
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
        self.state.iter().map(|u| u[k]).sum::<f64>() * self.dx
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
        let mut speed: f64 = 0.0;
        for i in 0..self.cells() {
            let w = self.cell(i);
            speed = speed.max(w.velocity.abs() + self.gas.sound_speed(w.pressure, w.density));
        }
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
                for (sum, f) in crossed[end].iter_mut().zip(self.flux[face].as_array()) {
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
        self.load_centres();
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
    // between them: load_centres, set_ghost, reconstruct, set_coupled_flux,
    // settle (both repeated while anything drops to first order), commit.

    pub(super) fn load_centres(&mut self) {
        for i in 0..self.cells() {
            self.centre[i] = self.cell(i);
            self.first_order[i] = false;
        }
    }

    /// Half-step face states, and the fluxes through every face that is not
    /// coupled to something outside the duct.
    pub(super) fn reconstruct(&mut self, h: f64) {
        for i in 0..self.cells() {
            self.predict(i, h);
        }
        for face in 0..=self.cells() {
            self.flux[face] = self.face_flux(face);
        }
    }

    /// Tries the update. A cell that comes out unphysical has both its faces
    /// recomputed at first order. The fluxes stay shared between neighbours, so
    /// this is as conservative as the scheme it replaces; it can unsettle a
    /// neighbour, hence the repeat.
    pub(super) fn settle(&mut self, h: f64) -> Settle {
        let n = self.cells();
        for i in 0..n {
            if self.first_order[i] {
                // The neighbours' sides of these two faces drop too.
                self.flux[i] = self.first_order_face_flux(i);
                self.flux[i + 1] = self.first_order_face_flux(i + 1);
            }
        }
        let mut outcome = Settle::Clean;
        for i in 0..n {
            self.candidate[i] = self.updated_cell(i, h);
            if self.is_physical(i) {
                continue;
            }
            if self.first_order[i] {
                return Settle::Stuck;
            }
            self.drop_to_first_order(i);
            outcome = Settle::Dropped;
        }
        outcome
    }

    fn drop_to_first_order(&mut self, i: usize) {
        self.first_order[i] = true;
        self.left_face[i] = self.centre[i];
        self.right_face[i] = self.centre[i];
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
        self.state.copy_from_slice(&self.candidate);
        self.exchange_with_wall(h);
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
        self.centre[self.end_cell(end)]
    }

    /// Half-step state on an end face, seen from inside.
    pub(super) fn end_inside(&self, end: End) -> Primitive {
        match end {
            End::Left => self.left_face[0],
            End::Right => self.right_face[self.cells() - 1],
        }
    }

    /// The state the limiter is to see beyond a coupled end.
    pub(super) fn set_ghost(&mut self, end: End, ghost: Primitive) {
        self.coupled_ghost[end as usize] = ghost;
    }

    /// Imposes the flux through a coupled end for the substep being tried.
    pub(super) fn set_coupled_flux(&mut self, end: End, flux: Flux, state: Primitive) {
        let face = self.end_face_index(end);
        self.flux[face] = flux;
        self.trial_end_state[end as usize] = state;
    }

    /// Flux through an end face in the substep last tried.
    pub(super) fn substep_flux(&self, end: End) -> Flux {
        self.flux[self.end_face_index(end)]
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

    /// Friction and heat transfer over `h`, each solved exactly with the other
    /// terms frozen, so that no coefficient is too stiff for the step.
    fn exchange_with_wall(&mut self, h: f64) {
        let Wall {
            friction_factor,
            heat_transfer_coefficient,
            temperature,
        } = self.wall;
        if friction_factor <= 0.0 && heat_transfer_coefficient <= 0.0 {
            return;
        }
        let gas = self.gas;
        for (u, &area) in self.state.iter_mut().zip(&self.cell_area) {
            let diameter = 2.0 * (area / std::f64::consts::PI).sqrt();
            if friction_factor > 0.0 {
                // du/dt = -f u |u| / (2 D)
                let speed = (u[1] / u[0]).abs();
                u[1] /= 1.0 + 0.5 * friction_factor * speed * h / diameter;
            }
            if heat_transfer_coefficient > 0.0 {
                // rho cv dT/dt = 4 h_w (T_wall - T) / D
                let w = primitive(&gas, u, area);
                let cv = gas.gas_constant / (gas.gamma - 1.0);
                let rate = 4.0 * heat_transfer_coefficient / (diameter * w.density * cv);
                let now = gas.temperature(w.pressure, w.density);
                u[2] += u[0] * cv * (temperature - now) * -(-rate * h).exp_m1();
            }
        }
    }

    fn updated_cell(&self, i: usize, h: f64) -> [f64; 4] {
        let ratio = h / self.dx;
        let into = self.flux[i].as_array();
        let out = self.flux[i + 1].as_array();
        let mut u = self.state[i];
        for k in 0..4 {
            u[k] += ratio * (into[k] - out[k]);
        }
        // The wall of a tapered duct pushes on the gas. Using the same
        // pressure as the faces do at rest is what makes the scheme balance.
        let p = 0.5 * (self.left_face[i].pressure + self.right_face[i].pressure);
        u[1] += ratio * p * (self.face_area[i + 1] - self.face_area[i]);
        u
    }

    fn is_physical(&self, i: usize) -> bool {
        let u = &self.candidate[i];
        let w = primitive(&self.gas, u, self.cell_area[i]);
        w.is_physical()
            && w.burned_fraction >= -FRACTION_SLACK
            && w.burned_fraction <= 1.0 + FRACTION_SLACK
    }

    /// The cell beyond an end, as far as the limiter is concerned.
    fn ghost(&self, end: End) -> Primitive {
        let w = self.centre[self.end_cell(end)];
        if self.coupled[end as usize] {
            return self.coupled_ghost[end as usize];
        }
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

    /// Limited slopes and the half-step evolution of one cell's face values.
    fn predict(&mut self, i: usize, h: f64) {
        let w = self.centre[i];
        let before = if i == 0 {
            self.ghost(End::Left)
        } else {
            self.centre[i - 1]
        };
        let after = if i + 1 == self.cells() {
            self.ghost(End::Right)
        } else {
            self.centre[i + 1]
        };
        let down = Primitive::zip(&w, &before, |a, b| a - b);
        let up = Primitive::zip(&after, &w, |a, b| a - b);
        let slope = Primitive::zip(&down, &up, monotonised_central);

        // Primitive form of the equations, with the area's share of the
        // divergence.
        let g = self.gas.gamma;
        let flare = (self.face_area[i + 1] - self.face_area[i]) / self.cell_area[i];
        let k = -0.5 * h / self.dx;
        let change = Primitive {
            density: k
                * (w.velocity * slope.density
                    + w.density * slope.velocity
                    + w.density * w.velocity * flare),
            velocity: k * (w.velocity * slope.velocity + slope.pressure / w.density),
            pressure: k
                * (w.velocity * slope.pressure
                    + g * w.pressure * slope.velocity
                    + g * w.pressure * w.velocity * flare),
            burned_fraction: k * w.velocity * slope.burned_fraction,
        };
        let evolved = Primitive::zip(&w, &change, |a, b| a + b);
        let left = Primitive::zip(&evolved, &slope, |a, s| a - 0.5 * s);
        let right = Primitive::zip(&evolved, &slope, |a, s| a + 0.5 * s);
        if left.is_physical() && right.is_physical() {
            self.left_face[i] = left;
            self.right_face[i] = right;
        } else {
            self.left_face[i] = w;
            self.right_face[i] = w;
            self.fallbacks += 1;
        }
    }

    fn face_flux(&mut self, face: usize) -> Flux {
        if face == 0 || face == self.cells() {
            let end = if face == 0 { End::Left } else { End::Right };
            if self.coupled[end as usize] {
                return self.flux[face];
            }
            let (flux, state) = self.boundary_face(end);
            self.trial_end_state[end as usize] = state;
            flux
        } else {
            hllc(
                &self.gas,
                &self.right_face[face - 1],
                &self.left_face[face],
                self.face_area[face],
            )
        }
    }

    fn first_order_face_flux(&mut self, face: usize) -> Flux {
        if face == 0 || face == self.cells() {
            self.face_flux(face)
        } else {
            hllc(
                &self.gas,
                &self.centre[face - 1],
                &self.centre[face],
                self.face_area[face],
            )
        }
    }

    /// Flux through an end face and the gas state on it.
    fn boundary_face(&self, end: End) -> (Flux, Primitive) {
        let (inside, area) = match end {
            End::Left => (self.left_face[0], self.face_area[0]),
            End::Right => (
                self.right_face[self.cells() - 1],
                self.face_area[self.cells()],
            ),
        };
        match self.boundary[end as usize] {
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
                let face = open_end(&self.gas, &inside, &reservoir, end.outward());
                (physical_flux(&self.gas, &face, area), face)
            }
            Boundary::Flux(flux) => (flux, inside),
        }
    }
}

fn primitive(gas: &Gas, u: &[f64; 4], area: f64) -> Primitive {
    let density = u[0] / area;
    let velocity = u[1] / u[0];
    Primitive {
        density,
        velocity,
        pressure: gas.pressure_from_energy(u[2] / area - 0.5 * density * velocity * velocity),
        burned_fraction: u[3] / u[0],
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
/// Pressure and velocity are joined to the inside state across one acoustic
/// wave, so the entropy on the far side is free to be the reservoir's: hot gas
/// inside does not stop cold gas being drawn in.
pub(super) fn open_end(
    gas: &Gas,
    inside: &Primitive,
    reservoir: &Primitive,
    outward: f64,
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

    if leaving >= c {
        // Supersonic outflow hears nothing from outside, unless the reservoir
        // is high enough to drive a shock back up the duct.
        let strength =
            (g + 1.0) / (2.0 * g) * reservoir.pressure / inside.pressure + (g - 1.0) / (2.0 * g);
        if reservoir.pressure <= inside.pressure || leaving >= c * strength.sqrt() {
            return *inside;
        }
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

    // Inflow at speed `w`, expanded isentropically from rest.
    let c0 = gas.sound_speed(reservoir.pressure, reservoir.density);
    let sound = |w: f64| (c0 * c0 - 0.5 * (g - 1.0) * w * w).sqrt();
    let pressure = |w: f64| reservoir.pressure * (sound(w) / c0).powf(2.0 * g / (g - 1.0));
    // Increasing in `w`, and zero where the two sides agree.
    let mismatch = |w: f64| leaving - gas.wave_velocity_jump(inside, pressure(w)) + w;

    let choked = c0 * (2.0 / (g + 1.0)).sqrt();
    let (mut low, mut at_low) = (0.0, out);
    let (mut high, mut at_high) = (choked, mismatch(choked));
    let mut w = choked;
    if at_high > 0.0 {
        // Regula falsi with the Illinois correction.
        let mut side = 0;
        for _ in 0..60 {
            w = (low * at_high - high * at_low) / (at_high - at_low);
            let value = mismatch(w);
            if value.abs() <= 1e-12 * c0 {
                break;
            }
            if value > 0.0 {
                (high, at_high) = (w, value);
                if side > 0 {
                    at_low *= 0.5;
                }
                side = 1;
            } else {
                (low, at_low) = (w, value);
                if side < 0 {
                    at_high *= 0.5;
                }
                side = -1;
            }
        }
    }
    let p = pressure(w);
    state(g * p / sound(w).powi(2), -w, p, reservoir.burned_fraction)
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

/// Monotonised-central limiter: the central difference unless that would make a
/// new extremum.
fn monotonised_central(down: f64, up: f64) -> f64 {
    if down * up <= 0.0 {
        0.0
    } else {
        let size = (2.0 * down.abs())
            .min(2.0 * up.abs())
            .min(0.5 * (down + up).abs());
        size.copysign(down)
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

/// HLLC approximate Riemann solver with Einfeldt's wave speed bounds.
pub(super) fn hllc(gas: &Gas, l: &Primitive, r: &Primitive, area: f64) -> Flux {
    let cl = gas.sound_speed(l.pressure, l.density);
    let cr = gas.sound_speed(r.pressure, r.density);
    let (wl, wr) = (l.density.sqrt(), r.density.sqrt());
    let roe_u = (wl * l.velocity + wr * r.velocity) / (wl + wr);
    let enthalpy = |w: &Primitive| gas.total_enthalpy_density(w) / w.density;
    let roe_h = (wl * enthalpy(l) + wr * enthalpy(r)) / (wl + wr);
    let roe_c = ((gas.gamma - 1.0) * (roe_h - 0.5 * roe_u * roe_u))
        .max(0.0)
        .sqrt();
    let sl = (l.velocity - cl).min(roe_u - roe_c);
    let sr = (r.velocity + cr).max(roe_u + roe_c);
    if sl >= 0.0 {
        return physical_flux(gas, l, area);
    }
    if sr <= 0.0 {
        return physical_flux(gas, r, area);
    }
    let ml = l.density * (sl - l.velocity);
    let mr = r.density * (sr - r.velocity);
    let contact = (r.pressure - l.pressure + ml * l.velocity - mr * r.velocity) / (ml - mr);
    let (w, s, m) = if contact >= 0.0 {
        (l, sl, ml)
    } else {
        (r, sr, mr)
    };
    let outer = physical_flux(gas, w, area);
    let density = m / (s - contact);
    let energy = (gas.internal_energy_density(w.pressure)
        + 0.5 * w.density * w.velocity * w.velocity)
        / w.density
        + (contact - w.velocity) * (contact + w.pressure / m);
    let jump = s * area;
    let mass = outer.mass + jump * (density - w.density);
    Flux {
        mass,
        momentum: outer.momentum + jump * (density * contact - w.density * w.velocity),
        energy: outer.energy
            + jump
                * (density * energy
                    - gas.internal_energy_density(w.pressure)
                    - 0.5 * w.density * w.velocity * w.velocity),
        // Written from the mass flux so a uniform fraction stays uniform.
        burned: mass * w.burned_fraction,
    }
}

#[cfg(test)]
mod tests;
