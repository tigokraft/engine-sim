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
//! Here every core cell has a closed annulus of gas beside it, and the two
//! exchange gas through the holes and the fibre, whose velocity `v` over the
//! core's wall obeys
//!
//! ```text
//! M dv/dt = p_core - p_annulus - (R + R_holes |v|) v
//! ```
//!
//! - `R = sigma t / 3` and the fibre's share `rho t / 3` of `M` are the first
//!   terms of a rigid-backed porous layer of flow resistivity `sigma` and depth
//!   `t` at low frequency, `Z = rho c^2 / (j omega t) + sigma t / 3 + ...`;
//!   the annulus supplies the compliance. It is good while the wavelength is
//!   long against the depth, and it lets no wave travel along the packing.
//! - The holes add the air in them, `rho (w + 0.85 d) / phi` for a sheet `w`
//!   thick with holes of bore `d` and open share `phi` (Ingard, J. Acoust. Soc.
//!   Am. 25, 1953), and at high amplitude the jet each throws off,
//!   `rho u^2 (1 - phi^2) / (2 Cd^2)` at the hole velocity `u = v / phi`.
//!
//! Gas crosses with its own total enthalpy and burnt share, so mass and energy
//! only move between core and annulus. Grazing flow's effect on the holes and
//! the shell's heat loss are not modelled.
//!
//! # Flow noise
//!
//! Turbulence a one-dimensional flow does not make, pushing back and forth on
//! the pipe where the flow separates from it; see [`separation`].

use super::gas_duct::{End, GasDuct};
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
/// Fastest sound a lining's time step is chosen for [m/s].
const FASTEST_SOUND: f64 = 900.0;

/// Effective length of the gas in the holes, per unit of core wall [m].
pub fn hole_length() -> f64 {
    (SHEET_THICKNESS + 0.85 * HOLE_BORE) / OPEN_SHARE
}

/// Flow resistivity of the packing in exhaust gas [Pa s/m^2].
pub fn hot_resistivity() -> f64 {
    PACKING_RESISTIVITY * EXHAUST_VISCOSITY / COLD_VISCOSITY
}

/// The annulus beside one core cell.
#[derive(Debug, Clone, Copy)]
struct Annulus {
    /// Gas volume [m^3], that of the core cell, and the core wall between
    /// them [m^2].
    volume: f64,
    core: f64,
    wall: f64,
    /// [kg, J, kg].
    mass: f64,
    energy: f64,
    burned: f64,
    /// Velocity into the packing over the core wall [m/s].
    velocity: f64,
}

#[derive(Debug, Clone)]
struct Lining {
    duct: usize,
    depth: f64,
    cells: Vec<Annulus>,
}

impl Lining {
    fn exchange(&mut self, duct: &mut GasDuct, h: f64) {
        let gas = duct.gas();
        let resistance = hot_resistivity() * self.depth / 3.0;
        let jet = (1.0 - OPEN_SHARE * OPEN_SHARE) / (2.0 * (HOLE_DISCHARGE * OPEN_SHARE).powi(2));
        for (i, annulus) in self.cells.iter_mut().enumerate() {
            let w = duct.cell(i);
            let burned = annulus.burned / annulus.mass;
            let temperature = gas.temperature_from_u(annulus.energy / annulus.mass, burned);
            let density = annulus.mass / annulus.volume;
            let pressure = density * gas.r(burned) * temperature;

            let inertia = density * (hole_length() + self.depth / 3.0);
            let damping = resistance + jet * density * annulus.velocity.abs();
            // Staggered half a step from the pressures, the resistance taken
            // at the middle of the step: second order in `h`.
            let half = 0.5 * h * damping / inertia;
            annulus.velocity = (annulus.velocity * (1.0 - half)
                + h * (w.pressure - pressure) / inertia)
                / (1.0 + half);

            let core = w.density * duct.cell_area(i) * duct.dx();
            let outward = annulus.velocity > 0.0;
            let (upstream, held) = if outward {
                (w.density, core)
            } else {
                (density, annulus.mass)
            };
            // Never more than a quarter of what the side it leaves holds.
            let crossing =
                (upstream * annulus.velocity * annulus.wall * h).clamp(-0.25 * held, 0.25 * held);
            let (enthalpy, fraction, momentum) = if outward {
                (
                    gas.enthalpy(duct.temperature(i), w.burned_fraction)
                        + 0.5 * w.velocity * w.velocity,
                    w.burned_fraction,
                    w.velocity,
                )
            } else {
                // It enters the core with no motion along it.
                (gas.enthalpy(temperature, burned), burned, 0.0)
            };
            annulus.mass += crossing;
            annulus.energy += crossing * enthalpy;
            annulus.burned += crossing * fraction;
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
}

#[derive(Debug, Clone)]
struct Monolith {
    duct: usize,
    resistivity: f64,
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
    pub(crate) fn add_monolith(&mut self, duct: usize, channel_diameter: f64) {
        self.monoliths.push(Monolith {
            duct,
            resistivity: monolith_resistivity(channel_diameter),
        });
    }

    /// Packs `depth` metres around a duct. The annuli start at the state of
    /// the cells beside them.
    pub(crate) fn add_lining(&mut self, id: usize, duct: &GasDuct, depth: f64) {
        let gas = duct.gas();
        let cells = (0..duct.cells())
            .map(|i| {
                let w = duct.cell(i);
                let bore = 2.0 * (duct.cell_area(i) / std::f64::consts::PI).sqrt();
                let shell = bore + 2.0 * depth;
                let volume = PACKING_POROSITY
                    * std::f64::consts::FRAC_PI_4
                    * (shell * shell - bore * bore)
                    * duct.dx();
                let mass = w.density * volume;
                Annulus {
                    volume,
                    core: duct.cell_area(i) * duct.dx(),
                    wall: std::f64::consts::PI * bore * duct.dx(),
                    mass,
                    energy: mass * gas.internal_energy(duct.temperature(i), w.burned_fraction),
                    burned: mass * w.burned_fraction,
                    velocity: 0.0,
                }
            })
            .collect();
        self.linings.push(Lining {
            duct: id,
            depth,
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
            for annulus in &lining.cells {
                // The gas in the wall on the spring of the two volumes.
                let spring = annulus.wall * (1.0 / annulus.core + 1.0 / annulus.volume);
                let square =
                    FASTEST_SOUND * FASTEST_SOUND * spring / (hole_length() + lining.depth / 3.0);
                dt = dt.min(1.0 / square.sqrt());
            }
        }
        dt
    }

    /// `[mass, energy, burnt mass]` held beside the ducts [kg, J, kg].
    pub(crate) fn held(&self) -> [f64; 3] {
        let mut held = [0.0; 3];
        for annulus in self.linings.iter().flat_map(|l| &l.cells) {
            held[0] += annulus.mass;
            held[1] += annulus.energy;
            held[2] += annulus.burned;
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
        for monolith in &self.monoliths {
            let duct = &mut ducts[monolith.duct];
            for i in 0..duct.cells() {
                let w = duct.cell(i);
                let mass = w.density * duct.cell_area(i) * duct.dx();
                // The kinetic energy taken becomes heat in the same cell.
                let lost = (-monolith.resistivity * h / w.density).exp_m1();
                duct.add_to_cell(i, [0.0, mass * w.velocity * lost, 0.0, 0.0]);
            }
        }
    }
}

#[cfg(test)]
mod tests;
