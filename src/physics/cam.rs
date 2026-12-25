//! Variable cam timing: how far each camshaft can be turned in its drive, how
//! fast, and where the control unit wants it at each speed and load. And cam
//! switching: a second, high-speed lobe beside each of the first.
//!
//! A phaser turns a whole camshaft, so both events of a side move together with
//! their lobe centre and keep their duration and lift. The centres are quoted
//! as a cam card quotes them: the intake's in crank degrees after gas-exchange
//! top dead centre, the exhaust's in degrees before it.
//!
//! Valve-to-piston clearance is not modelled: nothing here stops a timing that
//! would put a valve into the piston, so the ranges are all that guards it.

use serde::{Deserialize, Serialize};

use crate::physics::cylinder::{deg, wrap_cycle, CYCLE_ANGLE};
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

/// The shortest way round the cycle from `from` to `to` [rad].
fn short(from: f64, to: f64) -> f64 {
    (to - from + 0.5 * CYCLE_ANGLE).rem_euclid(CYCLE_ANGLE) - 0.5 * CYCLE_ANGLE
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
    let towards = |from: f64, to: f64| short(from, to).clamp(-most, most);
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

/// Two-profile cam switching, `[cylinder.cam_switch]`: the speeds that command
/// it and the high-speed lobes beside the engine's own.
///
/// The command is the high lobe above `engage_rpm` and the low one below
/// `release_rpm`, unchanged between. It follows speed alone: the delay while
/// oil pressure moves the locking pins, and the load, temperature and oil
/// pressure conditions a control unit also asks for, are left out.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "SwitchData", into = "SwitchData")]
pub struct CamSwitch(SwitchData);

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct SwitchData {
    /// Speed above which the high lobes are commanded [rev/min].
    engage_rpm: f64,
    /// Speed below which the low lobes are commanded again [rev/min].
    release_rpm: f64,
    /// The intake's high lobe; left out, the intake has one lobe.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    intake_high: Option<HighLobe>,
    /// The exhaust's high lobe, as the intake's.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    exhaust_high: Option<HighLobe>,
}

/// A high-speed lobe. Head diameter, valve count, discharge coefficient and
/// flanks are those of the low lobe, whose valves it lifts.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct HighLobe {
    /// Where it opens with the cams parked where the engine's opening angles
    /// put them [deg, cycle coordinates].
    open_deg: f64,
    /// Opening to closing [crank deg].
    duration_deg: f64,
    /// Peak lift [m].
    lift: f64,
}

impl TryFrom<SwitchData> for CamSwitch {
    type Error = String;

    fn try_from(data: SwitchData) -> Result<Self, String> {
        let positive = |x: f64| x > 0.0 && x.is_finite();
        if !positive(data.engage_rpm) || !positive(data.release_rpm) {
            return Err("cam_switch: engage_rpm and release_rpm must be positive".into());
        }
        if data.release_rpm >= data.engage_rpm {
            return Err("cam_switch: release_rpm must be below engage_rpm".into());
        }
        if data.intake_high.is_none() && data.exhaust_high.is_none() {
            return Err("cam_switch: needs intake_high, exhaust_high or both".into());
        }
        for (side, lobe) in [
            ("intake_high", data.intake_high),
            ("exhaust_high", data.exhaust_high),
        ] {
            let Some(lobe) = lobe else { continue };
            if !lobe.open_deg.is_finite() {
                return Err(format!("cam_switch: {side} open_deg must be finite"));
            }
            if !(positive(lobe.duration_deg) && lobe.duration_deg < 720.0) {
                return Err(format!(
                    "cam_switch: {side} duration_deg must be inside (0, 720)"
                ));
            }
            if !positive(lobe.lift) {
                return Err(format!("cam_switch: {side} lift must be positive"));
            }
        }
        Ok(Self(data))
    }
}

impl From<CamSwitch> for SwitchData {
    fn from(switch: CamSwitch) -> SwitchData {
        switch.0
    }
}

impl CamSwitch {
    /// The high lobes beside the parked `low` ones. A side without a high lobe
    /// has its low one in both places.
    fn high(&self, low: ValveTrain) -> ValveTrain {
        let ground = |low: ValveEvent, lobe: Option<HighLobe>| match lobe {
            Some(lobe) => ValveEvent {
                open_angle: wrap_cycle(deg(lobe.open_deg)),
                duration: deg(lobe.duration_deg),
                max_lift: lobe.lift,
                ..low
            },
            None => low,
        };
        ValveTrain {
            intake: ground(low.intake, self.0.intake_high),
            exhaust: ground(low.exhaust, self.0.exhaust_high),
        }
    }

    /// Refuses a pair of lobes with no crank angle at which both have the valve
    /// shut: its pin could never slide. Nor a pair that never overlap, with the
    /// high lobe wholly in the gap between the low one's closing and opening:
    /// a change of lobe there would give the cylinder a second closing, or
    /// opening, in one cycle. `low` is the parked cams; turning them turns both
    /// lobes and changes nothing here.
    pub fn check(&self, low: ValveTrain) -> Result<(), String> {
        let high = self.high(low);
        for (side, fitted, a, b) in [
            ("intake", self.0.intake_high, low.intake, high.intake),
            ("exhaust", self.0.exhaust_high, low.exhaust, high.exhaust),
        ] {
            // The longer of the stretches neither covers, going round from
            // where the low lobe opens. Two lobes that are apart leave two.
            let start = wrap_cycle(b.open_angle - a.open_angle);
            let end = start + b.duration;
            let shut = if start > a.duration {
                (start - a.duration.max(end - CYCLE_ANGLE)).max(CYCLE_ANGLE - end)
            } else {
                CYCLE_ANGLE - a.duration.max(end)
            };
            if fitted.is_some() && shut <= 2.0 * ON_EVENT {
                return Err(format!(
                    "cam_switch: the {side} lobes share no shut crank angle"
                ));
            }
            if fitted.is_some() && start > a.duration && end < CYCLE_ANGLE {
                return Err(format!("cam_switch: the {side} lobes never overlap"));
            }
        }
        Ok(())
    }
}

/// A [`CamSwitch`] fitted to an engine's camshafts: both sets of lobes as
/// parked, the command, and the lobes the engine's own valves stand on. A new
/// one stands on the low lobes.
///
/// A pin locks the followers of the two lobes together, and it can only slide
/// while they are unloaded, with both lobes on the base circle. So a side of a
/// cylinder changes lobe only at a crank angle where its present lobe and its
/// other one both have the valve shut, each cylinder and side at its own
/// moment, and an open valve's lift never jumps. The closing just past is then
/// behind both lobes and the next event ahead of both, which keeps one of each
/// a cycle for the solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Switching {
    engage_rpm: f64,
    release_rpm: f64,
    low: ValveTrain,
    high: ValveTrain,
    /// Whether the high lobes are commanded.
    pub commanded: bool,
    /// Whether the intake and exhaust stand on their high lobes.
    pub on_high: [bool; 2],
}

impl Switching {
    /// `switch` fitted beside the lobes of `parked`, the cams before any phaser
    /// has turned them.
    pub fn new(switch: &CamSwitch, parked: ValveTrain) -> Self {
        Self {
            engage_rpm: switch.0.engage_rpm,
            release_rpm: switch.0.release_rpm,
            low: parked,
            high: switch.high(parked),
            commanded: false,
            on_high: [false; 2],
        }
    }

    /// Takes the command for this speed [rev/min].
    pub fn command(&mut self, rpm: f64) {
        if rpm > self.engage_rpm {
            self.commanded = true;
        } else if rpm < self.release_rpm {
            self.commanded = false;
        }
    }

    /// Moves each side of `valves`, standing on the lobes of `on_high`, to the
    /// commanded one if the crank angle `theta` of their cylinder lets the pin
    /// slide. The new lobe keeps its ground-in angle to the old one, wherever
    /// a phaser has turned the camshaft.
    pub fn change(&self, valves: &mut ValveTrain, on_high: &mut [bool; 2], theta: f64) {
        let [intake, exhaust] = on_high;
        for (event, on, low, high) in [
            (
                &mut valves.intake,
                intake,
                self.low.intake,
                self.high.intake,
            ),
            (
                &mut valves.exhaust,
                exhaust,
                self.low.exhaust,
                self.high.exhaust,
            ),
        ] {
            if *on == self.commanded {
                continue;
            }
            let (from, to) = if *on { (high, low) } else { (low, high) };
            let other = ValveEvent {
                open_angle: wrap_cycle(event.open_angle + (to.open_angle - from.open_angle)),
                duration: to.duration,
                max_lift: to.max_lift,
                ..*event
            };
            // Clear of either lobe's events by the solver's rounding.
            let shut = |e: &ValveEvent| {
                [-ON_EVENT, 0.0, ON_EVENT]
                    .iter()
                    .all(|d| !e.is_open(theta + d))
            };
            if shut(event) && shut(&other) {
                *event = other;
                *on = self.commanded;
            }
        }
    }

    /// How far the intake's and exhaust's lobe centres stand from the low
    /// lobes' on the lobes of `on_high` [rad], each counted the way its centre
    /// is.
    pub fn offsets(&self, on_high: [bool; 2]) -> [f64; 2] {
        let offset = |on: bool, low: f64, high: f64| if on { short(low, high) } else { 0.0 };
        [
            offset(
                on_high[0],
                self.low.intake_centreline(),
                self.high.intake_centreline(),
            ),
            offset(
                on_high[1],
                self.low.exhaust_centreline(),
                self.high.exhaust_centreline(),
            ),
        ]
    }
}

#[cfg(test)]
mod tests;
