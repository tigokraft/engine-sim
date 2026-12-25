//! A built intake: its network, and what the rest of the intake needs to know
//! about its ducts.

use crate::physics::gas_duct::{Boundary, End};
use crate::physics::gas_junction::GasNetwork;

/// A duct and what its wall is like.
#[derive(Debug, Clone, Copy)]
pub struct DuctInfo {
    pub duct: usize,
    /// Mean bore [m].
    pub diameter: f64,
    /// Share of the engine's air that passes it [-].
    pub share: f64,
    /// Wall temperature [K].
    pub wall_temperature: f64,
}

/// A built intake.
#[derive(Debug, Clone)]
pub struct IntakeDucts {
    pub network: GasNetwork,
    /// The network's valve for each cylinder.
    pub valves: Vec<usize>,
    /// Each cylinder's runner duct; the valve is on its left end.
    pub runners: Vec<usize>,
    /// The restriction of each throttle plate.
    pub throttles: Vec<usize>,
    /// The plenum's chamber, or the airbox's nearest its inlet.
    pub chamber: Option<usize>,
    /// An airbox's chambers along its length, from the inlet end, and the
    /// ducts between and beyond them.
    pub places: Vec<usize>,
    pub box_ducts: Vec<usize>,
    /// The ducts whose right ends are open to the air: one a cylinder for open
    /// trumpets, else one inlet, and none behind a compressor.
    pub mouths: Vec<usize>,
    /// The duct whose right end the compressor holds.
    pub supply: Option<usize>,
    pub ducts: Vec<DuctInfo>,
}

impl IntakeDucts {
    /// Sets every plate to an effective area of `area` [m^2].
    pub fn set_throttle(&mut self, area: f64) {
        for &id in &self.throttles {
            self.network.set_restriction(id, area, 0.0);
        }
    }

    /// Holds the supply of a boosted engine at this state.
    pub fn set_supply(&mut self, pressure: f64, temperature: f64) {
        if let Some(id) = self.supply {
            self.network.duct_mut(id).set_boundary(
                End::Right,
                Boundary::Open {
                    pressure,
                    temperature,
                    burned_fraction: 0.0,
                },
            );
        }
    }
}
