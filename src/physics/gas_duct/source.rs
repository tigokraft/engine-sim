//! Exchange between one cell and something outside the duct.
//!
//! What is attached to a duct (a porous wall, a monolith's channels, the force
//! of a turbulent flow on an obstruction) acts between the duct's substeps on
//! the conserved quantities of single cells, so that whatever it takes from the
//! gas it can account for exactly.

use super::{kernel, GasDuct};

impl GasDuct {
    /// Temperature of cell `i` [K].
    pub(crate) fn temperature(&self, i: usize) -> f64 {
        self.temperature[i]
    }

    /// Adds `[mass, momentum, total energy, burnt mass]` to cell `i`
    /// [kg, kg m/s, J, kg]. The caller takes no more than the cell holds.
    pub(crate) fn add_to_cell(&mut self, i: usize, amount: [f64; 4]) {
        let mut held = self.state.get(i);
        for (held, amount) in held.iter_mut().zip(amount) {
            *held += amount / self.dx;
        }
        let [mass, momentum, energy, burned] = held;
        let burned = burned.clamp(0.0, mass);
        self.state.set(i, [mass, momentum, energy, burned]);
        let density = mass * self.inverse_area[i];
        let velocity = momentum / mass;
        let y = burned / mass;
        let temperature = self
            .gas
            .temperature_from_u(energy / mass - 0.5 * velocity * velocity, y);
        let w = super::Primitive {
            density,
            velocity,
            pressure: density * self.gas.r(y) * temperature,
            burned_fraction: y,
        };
        self.centre.set_state(i + 1, w);
        let (factor, gamma) = self.gas.factors(&w);
        self.centre_factors.energy[i + 1] = factor;
        self.centre_factors.gamma[i + 1] = gamma;
        self.temperature[i] = temperature;
        let wave = velocity.abs() + (gamma * w.pressure / density).sqrt();
        self.fastest = self.fastest.map(|fastest| fastest.max(wave));
    }

    /// Every cell's state, as slices over the cells.
    pub(crate) fn sources_view(&self) -> CellView<'_> {
        let n = self.cells();
        let [density, velocity, ..] = &self.centre.0;
        CellView {
            density: &density[1..=n],
            velocity: &velocity[1..=n],
        }
    }

    /// [`add_to_cell`](Self::add_to_cell) for every cell at once, the
    /// temperatures solved together in the substep's vectorised loops.
    /// `amount` is `[mass, momentum, total energy, burnt mass]`, one value a
    /// cell [kg, kg m/s, J, kg].
    pub(crate) fn add_to_cells(&mut self, amount: [&[f64]; 4]) {
        let n = self.cells();
        let per_length = 1.0 / self.dx;
        for (held, amount) in self.state.0.iter_mut().zip(amount) {
            for (held, amount) in held[..n].iter_mut().zip(&amount[..n]) {
                *held += amount * per_length;
            }
        }
        for i in 0..n {
            let [mass, momentum, energy, burned] = self.state.get(i);
            let burned = burned.clamp(0.0, mass);
            self.state.0[3][i] = burned;
            let inverse_mass = 1.0 / mass;
            let velocity = momentum * inverse_mass;
            self.next.0[0][i] = mass * self.inverse_area[i];
            self.next.0[1][i] = velocity;
            self.next.0[3][i] = burned * inverse_mass;
            self.internal[i] = energy * inverse_mass - 0.5 * velocity * velocity;
        }
        self.next_temperature.copy_from_slice(&self.temperature);
        // The caller takes no more than a cell holds, so none is unphysical.
        kernel::thermal(
            self.isa,
            &self.gas,
            &self.internal,
            &mut self.next,
            &mut self.next_temperature,
            &mut self.cv,
            &self.centre_factors,
            &mut self.next_factors,
        );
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
}

/// The state of every cell of a duct.
pub(crate) struct CellView<'a> {
    pub density: &'a [f64],
    pub velocity: &'a [f64],
}
