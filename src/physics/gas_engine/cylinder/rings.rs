//! The piston's crevices and ring pack of the coupled engine's cylinder.
//!
//! Gas is squeezed into the thin gaps beside the piston, where it takes the
//! wall's temperature and so holds several times the mass the same volume of
//! hot gas would: the top land and the space behind the top ring, open to the
//! chamber, and the second land between the two rings. Through the rings' end
//! gaps some of it goes on to the crankcase and is lost.
//!
//! The rings sit still in their grooves: no lift, no flutter, no collapse, and
//! no leak round their back or past the liner. The oil ring holds nothing back.

use serde::{Deserialize, Serialize};

use crate::physics::gas_mixture::GasMixture;
use crate::physics::thermodynamics::flow_function;

/// The dimensions of one piston and its two compression rings, warm.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PistonRings {
    /// Piston crown to the top ring [m].
    pub top_land_height: f64,
    /// Radial clearance between piston land and liner, both lands [m].
    pub land_clearance: f64,
    /// End gap of the top ring [m].
    pub top_gap: f64,
    /// End gap of the second ring [m].
    pub second_gap: f64,
    /// Top ring to second ring [m].
    pub second_land_height: f64,
    /// Space behind and beside the top ring in its groove [m^3].
    pub groove_volume: f64,
    /// Discharge coefficient of an end gap, its area taken as the gap times the
    /// land clearance [-].
    pub gap_discharge_coefficient: f64,
}

impl PistonRings {
    /// A piston with no crevice and rings that seal: nothing is held or lost.
    pub const NONE: Self = Self {
        top_land_height: 0.0,
        land_clearance: 0.0,
        top_gap: 0.0,
        second_gap: 0.0,
        second_land_height: 0.0,
        groove_volume: 0.0,
        gap_discharge_coefficient: 0.0,
    };

    /// What an engine that states none is given. Lands, clearances, ring gaps
    /// and grooves of production pistons grow about in proportion to the bore,
    /// the clearances and gaps because thermal growth does. Estimates: at a
    /// bore of 92 mm, lands of 5 and 4 mm, 0.25 mm of clearance, gaps of 0.3
    /// and 0.5 mm and 200 mm^3 in the groove, 850 mm^3 in all.
    pub fn for_bore(bore: f64) -> Self {
        Self {
            top_land_height: 0.055 * bore,
            land_clearance: 0.0027 * bore,
            top_gap: 0.0033 * bore,
            second_gap: 0.0055 * bore,
            second_land_height: 0.044 * bore,
            groove_volume: 2.36e-5 * bore * bore,
            gap_discharge_coefficient: 0.65,
        }
    }

    /// Volume of the land of `height` around a piston of `bore` [m^3].
    fn land_volume(&self, bore: f64, height: f64) -> f64 {
        std::f64::consts::PI * bore * height * self.land_clearance
    }

    /// Volume open to the chamber: top land and groove [m^3].
    pub fn top_volume(&self, bore: f64) -> f64 {
        self.land_volume(bore, self.top_land_height) + self.groove_volume
    }

    /// Volume between the two compression rings [m^3].
    pub fn second_volume(&self, bore: f64) -> f64 {
        self.land_volume(bore, self.second_land_height)
    }

    /// Effective flow area of an end gap [m^2].
    pub fn gap_area(&self, gap: f64) -> f64 {
        self.gap_discharge_coefficient * gap * self.land_clearance
    }
}

/// Mass flow [kg/s] through an effective `area` from the gas at `upstream` into
/// a space at a lower pressure, by the isentropic orifice law, choked or not.
pub fn orifice_flow(area: f64, upstream: &Upstream, downstream_pressure: f64) -> f64 {
    let Upstream {
        pressure,
        temperature,
        gas_constant,
        gamma,
    } = *upstream;
    if pressure <= 0.0 {
        return 0.0;
    }
    area * pressure / (gas_constant * temperature).sqrt()
        * flow_function(downstream_pressure / pressure, gamma)
}

/// The gas on the high side of an orifice.
#[derive(Debug, Clone, Copy)]
pub struct Upstream {
    /// [Pa].
    pub pressure: f64,
    /// [K].
    pub temperature: f64,
    /// [J/(kg K)].
    pub gas_constant: f64,
    /// [-].
    pub gamma: f64,
}

/// The gas held in the crevices of one cylinder, at the wall temperature.
///
/// The top volume is at the cylinder's pressure at every instant. The second
/// land has its own, fed through the top ring's gap and drained through the
/// second's into the crankcase.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RingGas {
    /// Gas in the top land and groove [kg], and the burnt part of it [kg].
    pub top_mass: f64,
    pub top_burned: f64,
    /// Gas on the second land [kg], and the burnt part of it [kg].
    pub second_mass: f64,
    pub second_burned: f64,
    /// Temperature it is held at [K].
    pub temperature: f64,
    /// Fraction of the charge the flame has gone through since intake valve
    /// close, the Wiebe's own [-].
    pub flame: f64,
    /// Unburnt charge in the chamber that came back out of the crevices and
    /// the flame has not taken [kg]. A label on part of the chamber's gas, not
    /// gas of its own.
    pub returned: f64,
}

/// The crankcase behind the second ring: its pressure and temperature.
#[derive(Debug, Clone, Copy)]
pub struct Crankcase {
    /// [Pa].
    pub pressure: f64,
    /// [K].
    pub temperature: f64,
}

/// What passed the two rings over a part of a step.
#[derive(Debug, Clone, Copy, Default)]
pub struct Passed {
    /// Top ring gap, positive down: mass [kg], burnt mass [kg] and enthalpy [J].
    pub top: Stream,
    /// Second ring gap, positive into the crankcase.
    pub second: Stream,
}

/// Mass, the burnt part of it, and its enthalpy.
#[derive(Debug, Clone, Copy, Default)]
pub struct Stream {
    pub mass: f64,
    pub burned: f64,
    pub enthalpy: f64,
}

fn share(part: f64, whole: f64, otherwise: f64) -> f64 {
    if whole > 0.0 {
        (part / whole).clamp(0.0, 1.0)
    } else {
        otherwise
    }
}

impl RingGas {
    /// Crevices at `temperature`, the top one at the cylinder's `pressure` and
    /// the second land at the crankcase's, all of burnt fraction `x`.
    pub fn filled(
        rings: &PistonRings,
        bore: f64,
        mixture: &GasMixture,
        pressure: f64,
        x: f64,
        temperature: f64,
        crankcase_pressure: f64,
    ) -> Self {
        let density = 1.0 / (mixture.r(x) * temperature);
        let top_mass = pressure * rings.top_volume(bore) * density;
        let second_mass = crankcase_pressure * rings.second_volume(bore) * density;
        Self {
            top_mass,
            top_burned: x * top_mass,
            second_mass,
            second_burned: x * second_mass,
            temperature,
            flame: 0.0,
            returned: 0.0,
        }
    }

    pub fn mass(&self) -> f64 {
        self.top_mass + self.second_mass
    }

    pub fn burned(&self) -> f64 {
        self.top_burned + self.second_burned
    }

    /// Burnt fraction of the top volume, `otherwise` when it has none.
    pub fn top_fraction(&self, otherwise: f64) -> f64 {
        share(self.top_burned, self.top_mass, otherwise)
    }

    /// Internal energy of all of it [J].
    pub fn energy(&self, mixture: &GasMixture) -> f64 {
        let held = |mass: f64, burned: f64| {
            mass * mixture.internal_energy(self.temperature, share(burned, mass, 0.0))
        };
        held(self.top_mass, self.top_burned) + held(self.second_mass, self.second_burned)
    }

    /// Flows of both ring gaps over `time`, with the cylinder at `pressure` and
    /// its gas of burnt fraction `x`.
    #[allow(clippy::too_many_arguments)]
    pub fn passed(
        &self,
        rings: &PistonRings,
        bore: f64,
        mixture: &GasMixture,
        pressure: f64,
        x: f64,
        crankcase: Crankcase,
        time: f64,
    ) -> Passed {
        let volume = rings.second_volume(bore);
        if volume <= 0.0 {
            return Passed::default();
        }
        let wall = self.temperature;
        let top = self.top_fraction(x);
        let second = share(self.second_burned, self.second_mass, x);
        let between = self.second_mass * mixture.r(second) * wall / volume;

        // Positive from the first side to the second.
        let through = |gap: f64, a: (f64, f64, f64), b: (f64, f64, f64)| {
            let (sign, from, to) = if a.0 >= b.0 {
                (1.0, a, b)
            } else {
                (-1.0, b, a)
            };
            let (pressure, temperature, burned) = from;
            let upstream = Upstream {
                pressure,
                temperature,
                gas_constant: mixture.r(burned),
                gamma: mixture.gamma(temperature, burned),
            };
            let mass = sign * time * orifice_flow(rings.gap_area(gap), &upstream, to.0);
            Stream {
                mass,
                burned: mass * burned,
                enthalpy: mass * mixture.enthalpy(temperature, burned),
            }
        };
        Passed {
            top: through(
                rings.top_gap,
                (pressure, wall, top),
                (between, wall, second),
            ),
            second: through(
                rings.second_gap,
                (between, wall, second),
                (crankcase.pressure, crankcase.temperature, 0.0),
            ),
        }
    }
}
