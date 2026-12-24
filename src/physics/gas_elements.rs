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

use super::gas_duct::{End, Gas, GasDuct};
use super::thermal::EXHAUST_VISCOSITY;

pub mod separation;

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

/// Effective length of the gas in the holes, per unit of core wall [m].
pub fn hole_length() -> f64 {
    (SHEET_THICKNESS + 0.85 * HOLE_BORE) / OPEN_SHARE
}

/// Flow resistivity of the packing in exhaust gas [Pa s/m^2].
pub fn hot_resistivity() -> f64 {
    PACKING_RESISTIVITY * EXHAUST_VISCOSITY / COLD_VISCOSITY
}

/// One ring of the packing beside one core cell.
#[derive(Debug, Clone, Copy)]
struct Ring {
    /// Gas volume [m^3].
    volume: f64,
    /// [kg, J, kg]. The energy is the gas's and, from the temperature the
    /// packing started at, the fibre's.
    mass: f64,
    energy: f64,
    burned: f64,
    /// [K], and [J/K] of fibre.
    temperature: f64,
    start: f64,
    fibre: f64,
    /// [Pa], at the start of the substep.
    pressure: f64,
    /// Area of the ring's inner face, and of its end [m^2].
    inner: f64,
    end: f64,
    /// Volume flow per unit area out through the inner face and on towards the
    /// next cell's ring [m/s].
    radial: f64,
    axial: f64,
}

/// The packing round one duct: `rings` to a core cell, the innermost first.
#[derive(Debug, Clone)]
struct Lining {
    duct: usize,
    rings: usize,
    /// Ring depth and cell length [m].
    dr: f64,
    dx: f64,
    cells: Vec<Ring>,
}

/// Gas about to cross a face: what it carries, from the side it leaves.
struct Crossing {
    mass: f64,
    enthalpy: f64,
    burned: f64,
}

/// The velocity after `h` seconds of `inertia dv/dt = drive - damping v`,
/// staggered half a step from the pressures, the resistance taken at the middle
/// of the step: second order in `h`.
fn accelerate(v: f64, drive: f64, damping: f64, inertia: f64, h: f64) -> f64 {
    let half = 0.5 * h * damping / inertia;
    (v * (1.0 - half) + h * drive / inertia) / (1.0 + half)
}

impl Lining {
    fn exchange(&mut self, duct: &mut GasDuct, h: f64) {
        let gas = duct.gas();
        for ring in &mut self.cells {
            let burned = ring.burned / ring.mass;
            ring.pressure = ring.mass / ring.volume * gas.r(burned) * ring.temperature;
        }
        self.holes(duct, h);
        self.wool(&gas, h);
        for ring in &mut self.cells {
            let burned = ring.burned / ring.mass;
            let held = ring.mass * gas.internal_energy(ring.temperature, burned)
                + ring.fibre * (ring.temperature - ring.start);
            let capacity = ring.mass * gas.r(burned) / (GAMMA - 1.0) + ring.fibre;
            ring.temperature += (ring.energy - held) / capacity;
        }
    }

    /// The flow through the perforated wall.
    fn holes(&mut self, duct: &mut GasDuct, h: f64) {
        let gas = duct.gas();
        let jet = (1.0 - OPEN_SHARE * OPEN_SHARE) / (2.0 * (HOLE_DISCHARGE * OPEN_SHARE).powi(2));
        let length = hole_length() + 0.5 * self.dr / PACKING_POROSITY;
        let resistance = hot_resistivity() * (0.425 * HOLE_BORE / OPEN_SHARE + 0.5 * self.dr);
        for (i, ring) in self.cells.iter_mut().step_by(self.rings).enumerate() {
            let w = duct.cell(i);
            let density = ring.mass / ring.volume;
            let damping = resistance + jet * density * ring.radial.abs();
            ring.radial = accelerate(
                ring.radial,
                w.pressure - ring.pressure,
                damping,
                density * length,
                h,
            );

            let outward = ring.radial > 0.0;
            let (upstream, held) = if outward {
                (w.density, w.density * duct.cell_area(i) * duct.dx())
            } else {
                (density, ring.mass)
            };
            // Never more than a quarter of what the side it leaves holds.
            let crossing =
                (upstream * ring.radial * ring.inner * h).clamp(-0.25 * held, 0.25 * held);
            let (enthalpy, fraction, momentum) = if outward {
                (
                    gas.enthalpy(duct.temperature(i), w.burned_fraction)
                        + 0.5 * w.velocity * w.velocity,
                    w.burned_fraction,
                    w.velocity,
                )
            } else {
                // It enters the core with no motion along it.
                let burned = ring.burned / ring.mass;
                (gas.enthalpy(ring.temperature, burned), burned, 0.0)
            };
            ring.mass += crossing;
            ring.energy += crossing * enthalpy;
            ring.burned += crossing * fraction;
            duct.add_to_cell(
                i,
                [
                    -crossing,
                    -crossing * momentum,
                    -crossing * enthalpy,
                    -crossing * fraction,
                ],
            );
        }
    }

    /// The flow through the wool: out from ring to ring, and along them.
    fn wool(&mut self, gas: &Gas, h: f64) {
        let (rings, dr, dx) = (self.rings, self.dr, self.dx);
        let sigma = hot_resistivity();
        for i in 0..self.cells.len() {
            // Out through the inner face, from the ring inside.
            if i % rings != 0 {
                let (from, to) = (self.cells[i - 1], self.cells[i]);
                let density = 0.5 * (from.mass / from.volume + to.mass / to.volume);
                let v = accelerate(
                    to.radial,
                    (from.pressure - to.pressure) / dr,
                    sigma,
                    density / PACKING_POROSITY,
                    h,
                );
                self.cells[i].radial = v;
                self.cross(gas, i - 1, i, v * to.inner * h);
            }
            // On to the ring of the next cell; the shell's ends are closed.
            if i + rings < self.cells.len() {
                let (from, to) = (self.cells[i], self.cells[i + rings]);
                let density = 0.5 * (from.mass / from.volume + to.mass / to.volume);
                let v = accelerate(
                    from.axial,
                    (from.pressure - to.pressure) / dx,
                    sigma,
                    density / PACKING_POROSITY,
                    h,
                );
                self.cells[i].axial = v;
                self.cross(gas, i, i + rings, v * 0.5 * (from.end + to.end) * h);
            }
        }
    }

    /// Moves a volume of gas between two rings, at the density it leaves with.
    fn cross(&mut self, gas: &Gas, from: usize, to: usize, volume: f64) {
        let source = self.cells[if volume > 0.0 { from } else { to }];
        let burned = source.burned / source.mass;
        let mass =
            (source.mass / source.volume * volume).clamp(-0.25 * source.mass, 0.25 * source.mass);
        let crossing = Crossing {
            mass,
            enthalpy: mass * gas.enthalpy(source.temperature, burned),
            burned: mass * burned,
        };
        for (i, sign) in [(from, -1.0), (to, 1.0)] {
            self.cells[i].mass += sign * crossing.mass;
            self.cells[i].energy += sign * crossing.enthalpy;
            self.cells[i].burned += sign * crossing.burned;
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

    /// Packs `depth` metres around a duct. The rings start at the state of
    /// the cells beside them.
    pub(crate) fn add_lining(&mut self, id: usize, duct: &GasDuct, depth: f64) {
        let gas = duct.gas();
        let rings = (depth / RING - 1e-9).ceil().max(1.0) as usize;
        let dr = depth / rings as f64;
        let mut cells = Vec::with_capacity(duct.cells() * rings);
        for i in 0..duct.cells() {
            let w = duct.cell(i);
            let temperature = duct.temperature(i);
            let bore = (duct.cell_area(i) / std::f64::consts::PI).sqrt();
            for k in 0..rings {
                let inner = bore + k as f64 * dr;
                let end = std::f64::consts::PI * ((inner + dr).powi(2) - inner * inner);
                let volume = PACKING_POROSITY * end * duct.dx();
                let mass = w.density * volume;
                cells.push(Ring {
                    volume,
                    mass,
                    energy: mass * gas.internal_energy(temperature, w.burned_fraction),
                    burned: mass * w.burned_fraction,
                    temperature,
                    start: temperature,
                    fibre: FIBRE_HEAT * end * duct.dx(),
                    pressure: w.pressure,
                    inner: 2.0 * std::f64::consts::PI * inner * duct.dx(),
                    end,
                    radial: 0.0,
                    axial: 0.0,
                });
            }
        }
        self.linings.push(Lining {
            duct: id,
            rings,
            dr,
            dx: duct.dx(),
            cells,
        });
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

    pub(crate) fn set_flow_noise(&mut self, on: bool) {
        self.quiet = !on;
    }

    /// Longest substep the linings' gas and holes allow [s].
    pub(crate) fn stable_dt(&self) -> f64 {
        let mut dt = f64::INFINITY;
        for lining in &self.linings {
            let grid = lining.dr.powi(-2) + lining.dx.powi(-2);
            let length = hole_length() + 0.5 * lining.dr / PACKING_POROSITY;
            for (i, ring) in lining.cells.iter().enumerate() {
                let square = ring.pressure * ring.volume / ring.mass;
                // The gas in the wall on the spring of the core and the ring.
                let wall = if i % lining.rings == 0 {
                    let bore = 0.5 * ring.inner / (std::f64::consts::PI * lining.dx);
                    let core = std::f64::consts::PI * bore * bore * lining.dx;
                    square * ring.inner * (GAMMA / core + 1.0 / ring.volume) / length
                } else {
                    0.0
                };
                dt = dt.min(1.0 / (square * grid).max(wall).sqrt());
            }
        }
        dt
    }

    /// `[mass, energy, burnt mass]` held beside the ducts [kg, J, kg].
    pub(crate) fn held(&self) -> [f64; 3] {
        let mut held = [0.0; 3];
        for ring in self.linings.iter().flat_map(|l| &l.cells) {
            held[0] += ring.mass;
            held[1] += ring.energy;
            held[2] += ring.burned;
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
