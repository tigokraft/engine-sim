//! What silencing hardware does to the gas inside a duct of a
//! [`GasNetwork`](super::gas_junction::GasNetwork), beyond the duct's own
//! geometry. Each element acts on the duct's cells after every substep.
//!
//! # Monolith
//!
//! A catalyst substrate is thousands of parallel channels about a millimetre
//! wide. The duct that stands for it has the open area of them all, and the
//! gas in it is held back as in one: fully developed laminar flow, whose Darcy
//! friction factor times Reynolds number is 56.91 in a square channel (Shah and
//! London, *Laminar Flow Forced Convection in Ducts*, 1978; 64 in a round one),
//! so that `dp/dx = -sigma u` with `sigma = 56.91 mu / (2 d^2)`.
//!
//! That is the low-frequency limit of sound in a narrow channel. It holds while
//! the shear number `(d/2) sqrt(omega / nu)` is below about 2, some hundreds of
//! hertz in hot gas; above, the real channel resists somewhat more than this
//! (Dokumaci, J. Sound Vib. 182, 1995). The substrate's heat exchange and the
//! heat its catalysis releases are not modelled.
//!
//! # Lining
//!
//! An absorption silencer is a perforated core through a shell full of wool.
//! The wool is a porous medium with a rigid skeleton, gridded as the core is
//! along the pipe and in rings across the depth, so sound travels in it both
//! ways (a bulk-reacting liner: Peat, J. Sound Vib. 146, 1991; Selamet, Xu,
//! Lee and Huff, J. Sound Vib. 2004). With `u` the volume flow per unit area,
//!
//! ```text
//! (rho / phi) du/dt = -grad p - sigma u
//! phi drho/dt + div(rho u) = 0
//! ```
//!
//! and the fibres, a thousand times the gas's heat capacity, hold it at their
//! temperature, so sound in the wool is isothermal. These are the
//! low-frequency limit of the measured fibre laws (Delany and Bazley, Applied
//! Acoustics 3, 1970; Miki, J. Acoust. Soc. Jpn. 11, 1990), from which they
//! part at high frequency by the fibres' own inertia, which is left out.
//!
//! The core and the innermost ring exchange gas through the holes:
//!
//! - The sheet adds the air in the holes, `rho (w + 0.85 d) / phi_h` for a
//!   sheet `w` thick with holes of bore `d` and open share `phi_h` (Ingard,
//!   J. Acoust. Soc. Am. 25, 1953), and at high amplitude the jet each throws
//!   off, `rho u^2 (1 - phi_h^2) / (2 Cd^2)` at the hole velocity
//!   `u = v / phi_h`.
//! - The half of the end correction on the wool's side is full of fibre and
//!   resists as it does (Kirby and Cummings, J. Sound Vib. 217, 1998).
//!
//! The core is one-dimensional, so the sound in it cannot beam past the wool
//! above about `c / bore`, where a real bore loses less than this one; nor do
//! the holes feel the grazing flow. The shell's heat loss is not modelled.
//!
//! # Flow noise
//!
//! Turbulence a one-dimensional flow does not make, pushing back and forth on
//! the pipe where the flow separates from it; see [`separation`].

use super::gas_duct::porous::{Holes, Row, Thermal};
use super::gas_duct::{End, GasDuct};
use super::plumbing::BendSpan;
use super::thermal::EXHAUST_VISCOSITY;

mod bend;
pub mod separation;

use bend::Bends;
use separation::Separation;

/// Darcy friction factor times Reynolds number of laminar flow in a square
/// channel [-].
pub const SQUARE_CHANNEL: f64 = 56.91;

/// Hydraulic diameter of the square channels of a substrate with
/// `cells_per_square_inch` and `open_area_ratio` of its face open [m].
pub fn channel_diameter(cells_per_square_inch: f64, open_area_ratio: f64) -> f64 {
    0.0254 / cells_per_square_inch.sqrt() * open_area_ratio.sqrt()
}

/// Flow resistance per unit length of a monolith's channels [Pa s/m^2].
pub fn monolith_resistivity(channel_diameter: f64) -> f64 {
    SQUARE_CHANNEL * EXHAUST_VISCOSITY / (2.0 * channel_diameter * channel_diameter)
}

/// Flow resistivity of a silencer's basalt or steel wool in still air at 20 C
/// [Pa s/m^2]. **An estimate**: fibre packings at 100 to 150 g/l are quoted from
/// about 5 000 to 30 000.
pub const PACKING_RESISTIVITY: f64 = 1.0e4;
/// Dynamic viscosity of air at 20 C, at which that is quoted [Pa s].
const COLD_VISCOSITY: f64 = 1.81e-5;
/// Share of the packing's volume that is gas [-].
pub const PACKING_POROSITY: f64 = 0.95;
/// Perforated sheet: thickness and hole bore [m], open share and the holes'
/// discharge coefficient [-]. **Estimates** of a usual silencer core.
pub const SHEET_THICKNESS: f64 = 1.0e-3;
pub const HOLE_BORE: f64 = 3.5e-3;
pub const OPEN_SHARE: f64 = 0.3;
const HOLE_DISCHARGE: f64 = 0.8;
/// Deepest ring of the packing's grid [m].
const RING: f64 = 0.02;
/// Heat capacity of the fibre in a unit volume of packing [J/(m^3 K)]: 120
/// kg/m^3 of glass or basalt at 840 J/(kg K). **An estimate**.
const FIBRE_HEAT: f64 = 120.0 * 840.0;
/// Ratio of specific heats of exhaust gas, for the time step only [-].
const GAMMA: f64 = 1.35;
/// How often the packing's longest substep is worked out again [s].
const REFRESH: f64 = 1.0e-3;

/// Effective length of the gas in the holes, per unit of core wall [m].
pub fn hole_length() -> f64 {
    (SHEET_THICKNESS + 0.85 * HOLE_BORE) / OPEN_SHARE
}

/// Flow resistivity of the packing in exhaust gas [Pa s/m^2].
pub fn hot_resistivity() -> f64 {
    PACKING_RESISTIVITY * EXHAUST_VISCOSITY / COLD_VISCOSITY
}

/// The packing round one duct: `rings` to a core cell. Every array holds a row
/// of rings along the duct after another, the innermost first.
#[derive(Debug, Clone)]
struct Lining {
    duct: usize,
    rings: usize,
    /// Core cells.
    cells: usize,
    /// Ring depth and cell length [m].
    dr: f64,
    dx: f64,
    /// [kg, J, kg]. The energy is the gas's and, from the temperature the
    /// packing started at, the fibre's.
    mass: Vec<f64>,
    energy: Vec<f64>,
    burned: Vec<f64>,
    /// [Pa], at the start of the substep.
    pressure: Vec<f64>,
    /// As the last substep left them: temperature [K], pressure per unit of
    /// mass [Pa/kg], specific enthalpy [J/kg] and burnt fraction.
    temperature: Vec<f64>,
    stiffness: Vec<f64>,
    enthalpy: Vec<f64>,
    fraction: Vec<f64>,
    /// Gas volume and its inverse [m^3, 1/m^3], [J/K] of fibre and the
    /// temperature it started at [K].
    volume: Vec<f64>,
    inverse_volume: Vec<f64>,
    fibre: Vec<f64>,
    start: Vec<f64>,
    /// Area of each ring's inner face, and of the face on to the next cell's
    /// ring [m^2].
    inner: Vec<f64>,
    end: Vec<f64>,
    /// Volume flow per unit area out through the inner face and on towards the
    /// next cell's ring [m/s].
    radial: Vec<f64>,
    axial: Vec<f64>,
    /// What the core gains in a substep, and the fluxes along a row.
    gain: [Vec<f64>; 4],
    flux: [Vec<f64>; 3],
    /// Seconds since the longest substep was worked out, and what it was [s].
    age: f64,
    stable_dt: f64,
}

/// Row `$k` of a lining's gas.
macro_rules! row {
    ($lining:ident, $k:expr, $mass:expr, $energy:expr, $burned:expr) => {{
        let at = $k * $lining.cells..($k + 1) * $lining.cells;
        Row {
            mass: $mass,
            energy: $energy,
            burned: $burned,
            pressure: &$lining.pressure[at.clone()],
            enthalpy: &$lining.enthalpy[at.clone()],
            fraction: &$lining.fraction[at.clone()],
            inverse_volume: &$lining.inverse_volume[at],
        }
    }};
}

impl Lining {
    /// Solves each ring's temperature for what it now holds.
    fn warm(&mut self, duct: &GasDuct) {
        duct.porous_thermal(
            GAMMA,
            Thermal {
                mass: &self.mass,
                energy: &self.energy,
                burned: &self.burned,
                inverse_volume: &self.inverse_volume,
                fibre: &self.fibre,
                start: &self.start,
                temperature: &mut self.temperature,
                stiffness: &mut self.stiffness,
                enthalpy: &mut self.enthalpy,
                fraction: &mut self.fraction,
            },
        );
    }

    /// Longest substep the gas and the holes allow [s].
    fn longest_step(&self) -> f64 {
        let grid = self.dr.powi(-2) + self.dx.powi(-2);
        let length = hole_length() + 0.5 * self.dr / PACKING_POROSITY;
        let mut dt = f64::INFINITY;
        for i in 0..self.mass.len() {
            let square = self.stiffness[i] * self.volume[i];
            // The gas in the wall on the spring of the core and the ring.
            let wall = if i < self.cells {
                let bore = 0.5 * self.inner[i] / (std::f64::consts::PI * self.dx);
                let core = std::f64::consts::PI * bore * bore * self.dx;
                square * self.inner[i] * (GAMMA / core + self.inverse_volume[i]) / length
            } else {
                0.0
            };
            dt = dt.min(1.0 / (square * grid).max(wall).sqrt());
        }
        dt
    }

    /// The flow through the perforated wall, then through the wool: out from
    /// row to row, and along each.
    fn exchange(&mut self, duct: &mut GasDuct, h: f64) {
        let pressures = self.pressure.iter_mut().zip(&self.mass);
        for ((pressure, mass), stiffness) in pressures.zip(&self.stiffness) {
            *pressure = mass * stiffness;
        }
        let n = self.cells;
        let sigma = hot_resistivity();
        let holes = Holes {
            resistance: sigma * (0.425 * HOLE_BORE / OPEN_SHARE + 0.5 * self.dr),
            jet: (1.0 - OPEN_SHARE * OPEN_SHARE) / (2.0 * (HOLE_DISCHARGE * OPEN_SHARE).powi(2)),
            length: hole_length() + 0.5 * self.dr / PACKING_POROSITY,
        };
        let ring = row!(
            self,
            0,
            &mut self.mass[..n],
            &mut self.energy[..n],
            &mut self.burned[..n]
        );
        duct.porous_holes(
            h,
            holes,
            &self.inner[..n],
            &mut self.radial[..n],
            ring,
            &mut self.gain,
        );
        let [mass, momentum, energy, burned] = &self.gain;
        duct.add_to_cells([mass, momentum, energy, burned]);

        for k in 0..self.rings {
            let at = k * n..(k + 1) * n;
            if k > 0 {
                let (inner_mass, mass) = self.mass[(k - 1) * n..at.end].split_at_mut(n);
                let (inner_energy, energy) = self.energy[(k - 1) * n..at.end].split_at_mut(n);
                let (inner_burned, burned) = self.burned[(k - 1) * n..at.end].split_at_mut(n);
                duct.porous_radial(
                    h,
                    self.dr,
                    sigma,
                    PACKING_POROSITY,
                    &self.inner[at.clone()],
                    &mut self.radial[at.clone()],
                    row!(self, k - 1, inner_mass, inner_energy, inner_burned),
                    row!(self, k, mass, energy, burned),
                );
            }
            let row = row!(
                self,
                k,
                &mut self.mass[at.clone()],
                &mut self.energy[at.clone()],
                &mut self.burned[at.clone()]
            );
            duct.porous_axial(
                h,
                sigma,
                PACKING_POROSITY,
                &self.end[at.clone()],
                &mut self.axial[at],
                row,
                &mut self.flux,
            );
        }
        self.warm(duct);
        self.age += h;
        if self.age >= REFRESH {
            self.age = 0.0;
            self.stable_dt = self.longest_step();
        }
    }
}

#[derive(Debug, Clone)]
struct Monolith {
    duct: usize,
    resistivity: f64,
    /// Momentum taken from each cell in a substep, and nothing of the rest
    /// [kg m/s].
    momentum: Vec<f64>,
    none: Vec<f64>,
}

/// The elements fitted to a network's ducts.
#[derive(Debug, Clone, Default)]
pub(crate) struct Elements {
    monoliths: Vec<Monolith>,
    bends: Vec<Bends>,
    linings: Vec<Lining>,
    separations: Vec<Separation>,
    /// Keeps the separations' noise from the gas.
    quiet: bool,
    /// Seconds of substeps applied [s].
    time: f64,
}

impl Elements {
    pub(crate) fn add_monolith(&mut self, id: usize, duct: &GasDuct, channel_diameter: f64) {
        self.monoliths.push(Monolith {
            duct: id,
            resistivity: monolith_resistivity(channel_diameter),
            momentum: vec![0.0; duct.cells()],
            none: vec![0.0; duct.cells()],
        });
    }

    /// Puts a bend's loss on duct `id`.
    pub(crate) fn add_bend(&mut self, id: usize, duct: &GasDuct, bend: BendSpan) {
        let at = match self.bends.iter().position(|b| b.duct() == id) {
            Some(at) => at,
            None => {
                self.bends.push(Bends::new(id, duct));
                self.bends.len() - 1
            }
        };
        self.bends[at].add(duct, bend);
    }

    /// Packs `depth` metres around a duct. The rings start at the state of
    /// the cells beside them.
    pub(crate) fn add_lining(&mut self, id: usize, duct: &GasDuct, depth: f64) {
        let gas = duct.gas();
        let rings = (depth / RING - 1e-9).ceil().max(1.0) as usize;
        let dr = depth / rings as f64;
        let (cells, dx) = (duct.cells(), duct.dx());
        let n = rings * cells;
        let zeros = vec![0.0; n];
        let mut lining = Lining {
            duct: id,
            rings,
            cells,
            dr,
            dx,
            mass: zeros.clone(),
            energy: zeros.clone(),
            burned: zeros.clone(),
            pressure: zeros.clone(),
            temperature: zeros.clone(),
            stiffness: zeros.clone(),
            enthalpy: zeros.clone(),
            fraction: zeros.clone(),
            volume: zeros.clone(),
            inverse_volume: zeros.clone(),
            fibre: zeros.clone(),
            start: zeros.clone(),
            inner: zeros.clone(),
            end: zeros.clone(),
            radial: zeros.clone(),
            axial: zeros,
            gain: std::array::from_fn(|_| vec![0.0; cells]),
            flux: std::array::from_fn(|_| vec![0.0; cells]),
            age: 0.0,
            stable_dt: f64::INFINITY,
        };
        let face = |i: usize, k: usize| {
            let bore = (duct.cell_area(i) / std::f64::consts::PI).sqrt();
            let inner = bore + k as f64 * dr;
            let end = std::f64::consts::PI * ((inner + dr).powi(2) - inner * inner);
            (inner, end)
        };
        for k in 0..rings {
            for i in 0..cells {
                let at = k * cells + i;
                let w = duct.cell(i);
                let temperature = duct.temperature(i);
                let (inner, end) = face(i, k);
                let volume = PACKING_POROSITY * end * dx;
                let mass = w.density * volume;
                lining.volume[at] = volume;
                lining.inverse_volume[at] = 1.0 / volume;
                lining.mass[at] = mass;
                lining.energy[at] = mass * gas.internal_energy(temperature, w.burned_fraction);
                lining.burned[at] = mass * w.burned_fraction;
                lining.temperature[at] = temperature;
                lining.start[at] = temperature;
                lining.fibre[at] = FIBRE_HEAT * end * dx;
                lining.inner[at] = 2.0 * std::f64::consts::PI * inner * dx;
                if i + 1 < cells {
                    lining.end[at] = 0.5 * (end + face(i + 1, k).1);
                }
            }
        }
        lining.warm(duct);
        lining.stable_dt = lining.longest_step();
        self.linings.push(lining);
    }

    /// Makes the flow entering duct `id` at `end` separate there, its noise
    /// made at `sample_rate`.
    pub(crate) fn add_entry_noise(
        &mut self,
        id: usize,
        duct: &GasDuct,
        end: End,
        sample_rate: f64,
        seed: u32,
    ) {
        self.separations
            .push(Separation::entry(id, duct, end, sample_rate, seed));
    }

    /// Gives every bend's flow its noise at `sample_rate`, each from its own
    /// seed, counted up from `seed`.
    pub(crate) fn add_bend_noise(&mut self, sample_rate: f64, seed: u32) {
        let sites = self.bends.iter().flat_map(|bends| {
            let duct = bends.duct();
            bends.middles().iter().map(move |&site| (duct, site))
        });
        for (i, (duct, (cell, loss))) in sites.enumerate() {
            let seed = seed ^ (i as u32 + 1).wrapping_mul(0x9E37_79B9);
            self.separations
                .push(Separation::bend(duct, cell, loss, sample_rate, seed));
        }
    }

    pub(crate) fn set_flow_noise(&mut self, on: bool) {
        self.quiet = !on;
    }

    /// Longest substep the linings' gas and holes allow [s].
    pub(crate) fn stable_dt(&self) -> f64 {
        self.linings
            .iter()
            .fold(f64::INFINITY, |dt, lining| dt.min(lining.stable_dt))
    }

    /// `[mass, energy, burnt mass]` held beside the ducts [kg, J, kg].
    pub(crate) fn held(&self) -> [f64; 3] {
        let mut held = [0.0; 3];
        for lining in &self.linings {
            held[0] += lining.mass.iter().sum::<f64>();
            held[1] += lining.energy.iter().sum::<f64>();
            held[2] += lining.burned.iter().sum::<f64>();
        }
        held
    }

    /// Everything the elements did to the gas over a substep of `h` seconds.
    pub(crate) fn apply(&mut self, ducts: &mut [GasDuct], h: f64) {
        self.time += h;
        if !self.quiet {
            for separation in &mut self.separations {
                separation.apply(&mut ducts[separation.duct()], self.time, h);
            }
        }
        for bends in &mut self.bends {
            bends.apply(&mut ducts[bends.duct()], h);
        }
        for lining in &mut self.linings {
            lining.exchange(&mut ducts[lining.duct], h);
        }
        for monolith in &mut self.monoliths {
            let duct = &mut ducts[monolith.duct];
            let w = duct.sources_view();
            let volume = duct.dx();
            for (i, taken) in monolith.momentum.iter_mut().enumerate() {
                let mass = w.density[i] * duct.cell_area(i) * volume;
                // The kinetic energy taken becomes heat in the same cell.
                let lost = (-monolith.resistivity * h / w.density[i]).exp_m1();
                *taken = mass * w.velocity[i] * lost;
            }
            let none = &monolith.none;
            duct.add_to_cells([none, &monolith.momentum, none, none]);
        }
    }
}

#[cfg(test)]
mod tests;
