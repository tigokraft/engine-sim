//! The pressure a bend costs.
//!
//! The loss coefficient `K` of [`bend_loss`](crate::physics::plumbing::bend_loss)
//! is a force against the flow of `K` times the dynamic head on the pipe's
//! area, spread evenly along the bend's arc. In a cell of length `dx` holding a
//! share `k` of it,
//!
//! ```text
//! dv/dt = -k v |v| / (2 dx)
//! ```
//!
//! which over a substep `h` is solved exactly by
//! `v -> v / (1 + k |v| h / (2 dx))`, so no substep is long enough to turn the
//! flow round. The wall of a bend does no work, so only momentum is taken: the
//! total energy of the cell stays and the motion lost is heat.

use crate::physics::gas_duct::GasDuct;
use crate::physics::plumbing::BendSpan;

/// The bends of one duct.
#[derive(Debug, Clone)]
pub(crate) struct Bends {
    duct: usize,
    /// The cell at the middle of each bend, and its loss coefficient.
    middles: Vec<(usize, f64)>,
    /// `k / (2 dx)` of each cell [1/m].
    drag: Vec<f64>,
    /// Momentum taken from each cell in a substep, and nothing of the rest
    /// [kg m/s].
    momentum: Vec<f64>,
    none: Vec<f64>,
}

impl Bends {
    pub(crate) fn new(id: usize, duct: &GasDuct) -> Self {
        let zeros = vec![0.0; duct.cells()];
        Self {
            duct: id,
            middles: Vec::new(),
            drag: zeros.clone(),
            momentum: zeros.clone(),
            none: zeros,
        }
    }

    /// Spreads a bend's loss over the cells it lies in.
    pub(crate) fn add(&mut self, duct: &GasDuct, bend: BendSpan) {
        let dx = duct.dx();
        let middle = (0.5 * (bend.from + bend.to) / dx) as usize;
        self.middles.push((middle.min(duct.cells() - 1), bend.loss));
        for (i, drag) in self.drag.iter_mut().enumerate() {
            let from = (i as f64 * dx).max(bend.from);
            let to = ((i + 1) as f64 * dx).min(bend.to);
            let share = (to - from).max(0.0) / (bend.to - bend.from);
            *drag += bend.loss * share / (2.0 * dx);
        }
    }

    pub(crate) fn duct(&self) -> usize {
        self.duct
    }

    /// The cell at the middle of each bend, and its loss coefficient.
    pub(crate) fn middles(&self) -> &[(usize, f64)] {
        &self.middles
    }

    /// Takes a substep of `h` seconds' momentum from the gas.
    pub(crate) fn apply(&mut self, duct: &mut GasDuct, h: f64) {
        let w = duct.sources_view();
        let dx = duct.dx();
        for (i, taken) in self.momentum.iter_mut().enumerate() {
            let slowed = self.drag[i] * w.velocity[i].abs() * h;
            let mass = w.density[i] * duct.cell_area(i) * dx;
            *taken = -mass * w.velocity[i] * slowed / (1.0 + slowed);
        }
        let none = &self.none;
        duct.add_to_cells([none, &self.momentum, none, none]);
    }
}
