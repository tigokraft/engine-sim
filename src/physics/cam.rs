//! Variable cam timing: how far each camshaft can be turned in its drive, how
//! fast, and where the control unit wants it at each speed and load.
//!
//! A phaser turns a whole camshaft, so both events of a side move together with
//! their lobe centre and keep their duration and lift. The centres are quoted
//! as a cam card quotes them: the intake's in crank degrees after gas-exchange
//! top dead centre, the exhaust's in degrees before it.
//!
//! Valve-to-piston clearance is not modelled: nothing here stops a timing that
//! would put a valve into the piston, so the ranges are all that guards it.

use serde::{Deserialize, Serialize};

use crate::physics::cylinder::{wrap_cycle, CYCLE_ANGLE};
use crate::physics::thermodynamics::{ValveEvent, ValveTrain};

/// How near an event the crank counts as on it [rad].
const ON_EVENT: f64 = 1e-6;

/// The phasers of an engine's two cams and the map that commands them,
/// `[cylinder.cam_phasing]`. Every position in the map is inside its range.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Data", into = "Data")]
pub struct CamPhasing(Data);

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Data {
    /// Intake lobe centre, least and most [deg after TDC].
    intake_range_deg: [f64; 2],
    /// Exhaust lobe centre, least and most [deg before TDC].
    exhaust_range_deg: [f64; 2],
    /// Fastest a phaser turns its cam, in crank degrees per second.
    slew_deg_per_s: f64,
    /// Speeds of the map, rising [rev/min].
    rpm: Vec<f64>,
    /// Loads of the map, rising: the charge trapped over what the displacement
    /// holds at ambient, the control unit's load [-].
    load: Vec<f64>,
    /// Intake lobe centre: a row for each load, a value in it for each speed.
    intake_deg: Vec<Vec<f64>>,
    /// Exhaust lobe centre, laid out as the intake's.
    exhaust_deg: Vec<Vec<f64>>,
}

impl TryFrom<Data> for CamPhasing {
    type Error = String;

    fn try_from(data: Data) -> Result<Self, String> {
        let rising = |v: &[f64]| {
            !v.is_empty() && v.iter().all(|x| x.is_finite()) && v.windows(2).all(|p| p[0] < p[1])
        };
        if !rising(&data.rpm) || !rising(&data.load) {
            return Err("cam_phasing: rpm and load must be rising".into());
        }
        if !(data.slew_deg_per_s > 0.0 && data.slew_deg_per_s.is_finite()) {
            return Err("cam_phasing: slew_deg_per_s must be positive".into());
        }
        for (side, range, map) in [
            ("intake", data.intake_range_deg, &data.intake_deg),
            ("exhaust", data.exhaust_range_deg, &data.exhaust_deg),
        ] {
            if map.len() != data.load.len() || map.iter().any(|row| row.len() != data.rpm.len()) {
                return Err(format!(
                    "cam_phasing: {side}_deg needs a row for each load and a value for each rpm"
                ));
            }
            let inside = |x: &f64| (range[0]..=range[1]).contains(x);
            if let Some(x) = map.iter().flatten().find(|x| !inside(x)) {
                return Err(format!(
                    "cam_phasing: {side} position {x} deg is outside {range:?}"
                ));
            }
        }
        Ok(Self(data))
    }
}

impl From<CamPhasing> for Data {
    fn from(phasing: CamPhasing) -> Data {
        phasing.0
    }
}

/// Where `x` falls among rising `points`: the two it lies between and how far
/// from the first, held at the ends.
fn between(points: &[f64], x: f64) -> (usize, usize, f64) {
    let last = points.len() - 1;
    let above = points.iter().position(|&p| p > x).unwrap_or(points.len());
    if above == 0 {
        (0, 0, 0.0)
    } else if above > last {
        (last, last, 0.0)
    } else {
        let below = above - 1;
        let share = (x - points[below]) / (points[above] - points[below]);
        (below, above, share)
    }
}

impl CamPhasing {
    /// The intake and exhaust lobe centres the map commands [rad; after and
    /// before gas-exchange TDC], straight lines between its points and held
    /// past its edges.
    pub fn centres(&self, rpm: f64, load: f64) -> [f64; 2] {
        let d = &self.0;
        let (i, j, s) = between(&d.rpm, rpm);
        let (k, l, t) = between(&d.load, load);
        [&d.intake_deg, &d.exhaust_deg].map(|map| {
            let row = |k: usize| map[k][i] + s * (map[k][j] - map[k][i]);
            (row(k) + t * (row(l) - row(k))).to_radians()
        })
    }

    /// Least and most of the intake and exhaust lobe centres [rad].
    pub fn ranges(&self) -> [[f64; 2]; 2] {
        [self.0.intake_range_deg, self.0.exhaust_range_deg].map(|r| r.map(f64::to_radians))
    }

    /// Fastest a phaser turns its cam, in crank angle [rad/s].
    pub fn slew(&self) -> f64 {
        self.0.slew_deg_per_s.to_radians()
    }
}

/// Turns each cam of `valves` towards its lobe centre in `target` [rad; intake
/// after, exhaust before gas-exchange TDC] by no more than `most` radians of
/// crank angle. Both events of a side shift by the same angle, so its lift at a
/// fixed crank angle changes by no more than the flank's slope times `most`.
///
/// `theta` is the crank angle of the cylinder these valves belong to. A cam
/// waits, for this one call, where turning it would carry across the crank the
/// event the solver acts on: the intake's closing, which traps the charge, and
/// the exhaust's opening. Carried across, that event would be missed or happen
/// twice. The crank is much the faster, so it has passed by the next call.
pub fn turn(valves: &mut ValveTrain, target: [f64; 2], most: f64, theta: f64) {
    let towards = |from: f64, to: f64| {
        let short = (to - from + 0.5 * CYCLE_ANGLE).rem_euclid(CYCLE_ANGLE) - 0.5 * CYCLE_ANGLE;
        short.clamp(-most, most)
    };
    let intake = towards(valves.intake_centreline(), target[0]);
    let closing = valves.intake.close_angle();
    shift(&mut valves.intake, intake, closing, theta);
    // The exhaust's centre is counted backwards from TDC.
    let exhaust = -towards(valves.exhaust_centreline(), target[1]);
    let opening = valves.exhaust.open_angle;
    shift(&mut valves.exhaust, exhaust, opening, theta);
}

/// Moves `event` later by `by` radians, unless that takes `edge` across `theta`.
fn shift(event: &mut ValveEvent, by: f64, edge: f64, theta: f64) {
    // Less than the rounding of a lobe centre is no movement at all.
    if by.abs() < 1e-12 {
        return;
    }
    let ahead = if by > 0.0 { theta - edge } else { edge - theta };
    if wrap_cycle(ahead + ON_EVENT) <= by.abs() + 2.0 * ON_EVENT {
        return;
    }
    event.open_angle = wrap_cycle(event.open_angle + by);
}

#[cfg(test)]
mod tests;
