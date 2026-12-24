//! Exchange between one cell and something outside the duct.
//!
//! What is attached to a duct (a porous wall, a monolith's channels, the force
//! of a turbulent flow on an obstruction) acts between the duct's substeps on
//! the conserved quantities of single cells, so that whatever it takes from the
//! gas it can account for exactly.

use super::GasDuct;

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
}
