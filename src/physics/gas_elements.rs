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

use super::gas_duct::GasDuct;
use super::thermal::EXHAUST_VISCOSITY;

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

#[derive(Debug, Clone)]
struct Monolith {
    duct: usize,
    resistivity: f64,
}

/// The elements fitted to a network's ducts.
#[derive(Debug, Clone, Default)]
pub(crate) struct Elements {
    monoliths: Vec<Monolith>,
}

impl Elements {
    pub(crate) fn add_monolith(&mut self, duct: usize, channel_diameter: f64) {
        self.monoliths.push(Monolith {
            duct,
            resistivity: monolith_resistivity(channel_diameter),
        });
    }

    /// Everything the elements did to the gas over a substep of `h` seconds.
    pub(crate) fn apply(&mut self, ducts: &mut [GasDuct], h: f64) {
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
