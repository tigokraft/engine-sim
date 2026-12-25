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
