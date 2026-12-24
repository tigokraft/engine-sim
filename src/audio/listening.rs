//! Where the listener stands, and what stands around them.
//!
//! The two choices are independent: a [`ListeningPosition`] is a point given
//! relative to the car and its radiating apertures, and an
//! [`AcousticEnvironment`] is the set of surfaces the sound meets on the way
//! there. A recording made in a known place can then be compared with a render
//! made in the same one. Pairs that cannot exist, such as a listener outside
//! the walls of the dyno cell, are rejected by [`Listening::listener`] when the
//! synth is built.

use std::fmt;
use std::str::FromStr;

use serde::{Deserialize, Serialize};

use crate::audio::propagation::{distance, AperturePositions, Listener, MAX_PROPAGATION_DISTANCE};
use crate::audio::room::Room;

/// Distance behind the tailpipes of the near listening position [m].
pub const TAILPIPE_DISTANCE: f32 = 1.0;

/// Distance behind the tailpipes of the chase position [m].
pub const CHASE_DISTANCE: f32 = 5.0;

/// Microphone distance to the side of the vehicle centreline, ISO 362-1 [m].
pub const TRACKSIDE_DISTANCE: f32 = 7.5;

/// Microphone height above the road, ISO 362-1 [m].
///
/// Also the ear height of the chase position.
pub const TRACKSIDE_HEIGHT: f32 = 1.2;

/// Height above the engine block of the engine bay position, bonnet open [m].
pub const ENGINE_BAY_DISTANCE: f32 = 0.5;

/// The driver's head in a left-hand-drive car [m].
///
/// An estimate of a typical seating position, not a property of any one car:
/// left of the centreline, a little behind the vehicle centre, at seated ear
/// height.
pub const DRIVER_EAR_POSITION: [f32; 3] = [-0.37, -0.3, 1.15];

/// Closest an ear may come to a radiating aperture [m].
const MIN_APERTURE_CLEARANCE: f32 = 0.1;

/// A listening position, resolved against the car's apertures.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(try_from = "PositionSpec", into = "PositionSpec")]
pub enum ListeningPosition {
    /// [`Listener::default`]: 1 m off the right side of the car, 0.5 m behind the vehicle centre.
    #[default]
    Beside,
    /// [`TAILPIPE_DISTANCE`] behind the middle of the tailpipes, at their height.
    Tailpipe,
    /// [`CHASE_DISTANCE`] behind the tailpipes, on the centreline.
    Chase,
    /// The ISO 362-1 pass-by microphone, abreast of the car on its right.
    Trackside,
    /// [`ENGINE_BAY_DISTANCE`] above the engine block.
    EngineBay,
    /// [`DRIVER_EAR_POSITION`].
    Driver,
    /// Any point in vehicle coordinates [m] (X right, Y forward, Z up).
    Custom([f32; 3]),
}

impl ListeningPosition {
    /// Every named position.
    pub const NAMED: [Self; 6] = [
        Self::Beside,
        Self::Tailpipe,
        Self::Chase,
        Self::Trackside,
        Self::EngineBay,
        Self::Driver,
    ];

    fn name(self) -> Option<&'static str> {
        match self {
            Self::Beside => Some("beside"),
            Self::Tailpipe => Some("tailpipe"),
            Self::Chase => Some("chase"),
            Self::Trackside => Some("trackside"),
            Self::EngineBay => Some("engine-bay"),
            Self::Driver => Some("driver"),
            Self::Custom(_) => None,
        }
    }

    /// The head centre in vehicle coordinates for a car with these apertures [m].
    pub fn point(self, apertures: &AperturePositions) -> [f32; 3] {
        let narrow = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        // The synth falls back to the same layout for a car with no tailpipes.
        let fallback = AperturePositions::front_engine_single();
        let pipes = if apertures.tailpipes.is_empty() {
            &fallback.tailpipes
        } else {
            &apertures.tailpipes
        };
        let mut tail = [0.0f32; 3];
        for &pipe in pipes {
            for (sum, x) in tail.iter_mut().zip(narrow(pipe)) {
                *sum += x / pipes.len() as f32;
            }
        }
        let block = narrow(apertures.block);
        match self {
            Self::Beside => Listener::default().position,
            Self::Tailpipe => [tail[0], tail[1] - TAILPIPE_DISTANCE, tail[2]],
            Self::Chase => [0.0, tail[1] - CHASE_DISTANCE, TRACKSIDE_HEIGHT],
            Self::Trackside => [TRACKSIDE_DISTANCE, 0.0, TRACKSIDE_HEIGHT],
            Self::EngineBay => [block[0], block[1], block[2] + ENGINE_BAY_DISTANCE],
            Self::Driver => DRIVER_EAR_POSITION,
            Self::Custom(p) => p,
        }
    }
}

impl fmt::Display for ListeningPosition {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match (self.name(), self) {
            (Some(name), _) => f.write_str(name),
            (None, Self::Custom([x, y, z])) => write!(f, "{x},{y},{z}"),
            (None, _) => Ok(()),
        }
    }
}

impl FromStr for ListeningPosition {
    type Err = ListeningError;

    /// A position name, or `x,y,z` in metres.
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        if let Some(named) = Self::NAMED.iter().find(|p| p.name() == Some(s)) {
            return Ok(*named);
        }
        let unknown = || ListeningError::UnknownPosition(s.to_string());
        let xyz = s
            .split(',')
            .map(|v| v.trim().parse::<f32>())
            .collect::<Result<Vec<_>, _>>()
            .map_err(|_| unknown())?;
        match xyz[..] {
            [x, y, z] => Ok(Self::Custom([x, y, z])),
            _ => Err(unknown()),
        }
    }
}

/// How a position is written in TOML: a name or a triple.
#[derive(Serialize, Deserialize)]
#[serde(untagged)]
enum PositionSpec {
    Name(String),
    Xyz([f32; 3]),
}

impl TryFrom<PositionSpec> for ListeningPosition {
    type Error = ListeningError;

    fn try_from(spec: PositionSpec) -> Result<Self, Self::Error> {
        match spec {
            PositionSpec::Name(name) => name.parse(),
            PositionSpec::Xyz(p) => Ok(Self::Custom(p)),
        }
    }
}

impl From<ListeningPosition> for PositionSpec {
    fn from(position: ListeningPosition) -> Self {
        match position {
            ListeningPosition::Custom(p) => Self::Xyz(p),
            named => Self::Name(named.to_string()),
        }
    }
}

/// The surroundings. Dimensions and surfaces are in [`crate::audio::room`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum AcousticEnvironment {
    /// Open air over asphalt.
    #[default]
    Asphalt,
    /// Open air over grass.
    Grass,
    /// Underground car park.
    Garage,
    /// Chassis dynamometer cell with absorbent lining.
    Dyno,
    /// A street between two parallel rows of buildings.
    Street,
    /// Inside the car with the windows closed.
    Cabin,
}

impl AcousticEnvironment {
    /// Every environment.
    pub const ALL: [Self; 6] = [
        Self::Asphalt,
        Self::Grass,
        Self::Garage,
        Self::Dyno,
        Self::Street,
        Self::Cabin,
    ];

    fn name(self) -> &'static str {
        match self {
            Self::Asphalt => "asphalt",
            Self::Grass => "grass",
            Self::Garage => "garage",
            Self::Dyno => "dyno",
            Self::Street => "street",
            Self::Cabin => "cabin",
        }
    }

    /// The walls, or `None` in the open air.
    pub fn room(self) -> Option<Room> {
        match self {
            Self::Asphalt | Self::Grass => None,
            Self::Garage => Some(Room::garage()),
            Self::Dyno => Some(Room::dyno_cell()),
            Self::Street => Some(Room::street()),
            Self::Cabin => Some(Room::cabin()),
        }
    }
}

impl fmt::Display for AcousticEnvironment {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

impl FromStr for AcousticEnvironment {
    type Err = ListeningError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|e| e.name() == s)
            .ok_or_else(|| ListeningError::UnknownEnvironment(s.to_string()))
    }
}

/// A position in an environment.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Listening {
    pub position: ListeningPosition,
    pub environment: AcousticEnvironment,
}

impl Listening {
    /// Whether the car's outline stands between its sources and this listener.
    /// With the bonnet open there is nothing over the engine to hear it
    /// through, and inside the car the cabin's own panels are the body.
    pub fn behind_body(&self) -> bool {
        !matches!(
            self.position,
            ListeningPosition::EngineBay | ListeningPosition::Driver
        ) && self.environment != AcousticEnvironment::Cabin
    }

    /// The listener this pair puts in the world, or why it cannot exist.
    pub fn listener(&self, apertures: &AperturePositions) -> Result<Listener, ListeningError> {
        let listener = Listener::new(self.position.point(apertures));
        let reject = |reason: &'static str| {
            Err(ListeningError::Impossible {
                listening: *self,
                point: listener.position,
                reason,
            })
        };
        if !listener.position.iter().all(|v| v.is_finite()) {
            return reject("the position is not a finite point");
        }

        // The cabin's doors are shut: only the seats inside it can be occupied,
        // whatever coordinates an outside position happens to work out to.
        let in_cabin = self.environment == AcousticEnvironment::Cabin;
        if in_cabin
            && !matches!(
                self.position,
                ListeningPosition::Driver | ListeningPosition::Custom(_)
            )
        {
            return reject("this position is outside the car; use driver or a point inside it");
        }

        let (left, right) = listener.ears();
        for ear in [left, right] {
            if ear[2] <= 0.0 {
                return reject("an ear is at or below the ground");
            }
            if let Some(room) = self.environment.room() {
                if !room.contains(ear) {
                    return reject("an ear is outside the walls");
                }
            }
        }

        let narrow = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let sources = apertures
            .tailpipes
            .iter()
            .chain([&apertures.intake, &apertures.block]);
        for &source in sources {
            for ear in [left, right] {
                let r = distance(narrow(source), ear);
                if r < MIN_APERTURE_CLEARANCE {
                    return reject("an ear is inside a radiating aperture");
                }
                if r > MAX_PROPAGATION_DISTANCE {
                    return reject("farther than the 40 m the delay lines hold");
                }
            }
        }
        Ok(listener)
    }
}

/// Why a listening choice was refused.
#[derive(Debug, Clone, PartialEq)]
pub enum ListeningError {
    UnknownPosition(String),
    UnknownEnvironment(String),
    Impossible {
        listening: Listening,
        point: [f32; 3],
        reason: &'static str,
    },
}

impl fmt::Display for ListeningError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownPosition(s) => write!(
                f,
                "unknown listening position '{s}': use beside, tailpipe, chase, trackside, \
                 engine-bay, driver or x,y,z"
            ),
            Self::UnknownEnvironment(s) => write!(
                f,
                "unknown environment '{s}': use asphalt, grass, garage, dyno, street or cabin"
            ),
            Self::Impossible {
                listening,
                point: [x, y, z],
                reason,
            } => write!(
                f,
                "cannot listen at {} ({x:.2}, {y:.2}, {z:.2}) m in {}: {reason}",
                listening.position, listening.environment
            ),
        }
    }
}

impl std::error::Error for ListeningError {}

#[cfg(test)]
mod tests;
