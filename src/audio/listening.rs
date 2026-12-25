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
use std::fs;
use std::str::FromStr;
use std::sync::{Arc, OnceLock};

use serde::{Deserialize, Serialize};

use crate::audio::propagation::{distance, AperturePositions, Listener, MAX_PROPAGATION_DISTANCE};
use crate::audio::room::{
    list_data_names, load_surface, mix_surfaces, resolve_data_file, Body, Room, Spectrum,
};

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

/// Ground reflection model for an open-air environment.
#[derive(Debug, Clone, PartialEq)]
pub enum GroundSpec {
    /// Rigid ground (e.g. asphalt), handled directly by each propagation path.
    Rigid,
    /// Porous ground (e.g. grass) with effective flow resistivity [Pa s/m^2].
    Porous { flow_resistivity: f64 },
}

/// Geometry and surface model of a loaded environment file.
#[derive(Debug, Clone, PartialEq)]
pub enum EnvironmentKind {
    /// Open air over a ground plane.
    Open { ground: GroundSpec },
    /// Box-shaped room with optional cabin mass-law barrier panels.
    Box {
        room: Box<Room>,
        cabin: Option<Body>,
    },
}

/// Loaded definition of an acoustic environment.
#[derive(Debug, Clone, PartialEq)]
pub struct EnvironmentSpec {
    pub kind: EnvironmentKind,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase", deny_unknown_fields)]
enum EnvironmentFile {
    Open {
        ground: GroundFile,
    },
    Box {
        lo: [f32; 3],
        hi: [f32; 3],
        faces: Box<FacesFile>,
        cabin: Option<CabinFile>,
    },
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct GroundFile {
    #[serde(rename = "type")]
    kind: String,
    flow_resistivity: Option<f64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FacesFile {
    neg_x: FaceFile,
    pos_x: FaceFile,
    neg_y: FaceFile,
    pos_y: FaceFile,
    floor: FaceFile,
    ceiling: FaceFile,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum FaceFile {
    Name(String),
    Mix(Vec<SurfaceShare>),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SurfaceShare {
    surface: String,
    share: f32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CabinFile {
    leak: f32,
    faces: CabinFacesFile,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CabinFacesFile {
    neg_x: [[f32; 2]; 2],
    pos_x: [[f32; 2]; 2],
    neg_y: [[f32; 2]; 2],
    pos_y: [[f32; 2]; 2],
    floor: [[f32; 2]; 2],
    ceiling: [[f32; 2]; 2],
}

fn load_face(
    env_name: &str,
    at: &dyn fmt::Display,
    field: &str,
    face: FaceFile,
) -> Result<Option<Spectrum>, ListeningError> {
    let err = |msg: String| {
        ListeningError::InvalidEnvironment(format!(
            "environment '{env_name}' ({at}): {field}: {msg}"
        ))
    };
    match face {
        FaceFile::Name(s) if s == "open" => Ok(None),
        FaceFile::Name(s) => load_surface(&s).map(Some).map_err(&err),
        FaceFile::Mix(parts) => {
            if parts.is_empty() {
                return Err(err("surface mix cannot be empty".to_string()));
            }
            let mut sum = 0.0f32;
            let mut loaded = Vec::with_capacity(parts.len());
            for part in parts {
                if !part.share.is_finite() || part.share < 0.0 {
                    return Err(err(format!(
                        "share for '{}' is {}, must be finite and >= 0",
                        part.surface, part.share
                    )));
                }
                sum += part.share;
                let spec = load_surface(&part.surface).map_err(err)?;
                loaded.push((part.share, spec));
            }
            if (sum - 1.0).abs() > 1.0e-4 {
                return Err(err(format!("surface shares sum to {sum}, expected 1.0")));
            }
            Ok(Some(mix_surfaces(&loaded)))
        }
    }
}

fn build_cabin_body(
    env_name: &str,
    at: &dyn fmt::Display,
    cabin: CabinFile,
) -> Result<Body, ListeningError> {
    let err = |field: &str, msg: String| {
        ListeningError::InvalidEnvironment(format!(
            "environment '{env_name}' ({at}): {field}: {msg}"
        ))
    };
    if !cabin.leak.is_finite() || !(0.0..=1.0).contains(&cabin.leak) {
        return Err(err(
            "cabin.leak",
            format!("{} is outside 0 to 1", cabin.leak),
        ));
    }
    let raw = [
        ("cabin.faces.neg_x", cabin.faces.neg_x),
        ("cabin.faces.pos_x", cabin.faces.pos_x),
        ("cabin.faces.neg_y", cabin.faces.neg_y),
        ("cabin.faces.pos_y", cabin.faces.pos_y),
        ("cabin.faces.floor", cabin.faces.floor),
        ("cabin.faces.ceiling", cabin.faces.ceiling),
    ];
    let mut faces = [[(0.0f32, 0.0f32); 2]; 6];
    for (i, (field, panels)) in raw.into_iter().enumerate() {
        let mut sum = 0.0f32;
        for (j, [share, mass]) in panels.into_iter().enumerate() {
            if !share.is_finite() || share < 0.0 {
                return Err(err(
                    field,
                    format!("panel {j} share {share} must be finite and >= 0"),
                ));
            }
            if !mass.is_finite() || mass <= 0.0 {
                return Err(err(
                    field,
                    format!("panel {j} surface mass {mass} must be finite and > 0"),
                ));
            }
            sum += share;
            faces[i][j] = (share, mass);
        }
        if (sum - 1.0).abs() > 1.0e-4 {
            return Err(err(
                field,
                format!("panel shares sum to {sum}, expected 1.0"),
            ));
        }
    }
    Ok(Body {
        faces,
        leak: cabin.leak,
    })
}

/// Surroundings loaded from `environments/<name>.toml` or a direct `.toml` path.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct AcousticEnvironment {
    name: String,
    spec: Arc<EnvironmentSpec>,
}

impl Default for AcousticEnvironment {
    /// Asphalt. A local `environments/asphalt.toml` that cannot be loaded is
    /// reported and passed over here, because the default is built even where
    /// another environment is then chosen; asking for asphalt by name is still
    /// an error.
    fn default() -> Self {
        static ASPHALT: OnceLock<Arc<EnvironmentSpec>> = OnceLock::new();
        let spec = ASPHALT
            .get_or_init(|| {
                Self::load("asphalt")
                    .unwrap_or_else(|err| {
                        eprintln!("{err}; the shipped asphalt stands in as the default");
                        let shipped = include_str!("../../environments/asphalt.toml");
                        Self::parse("asphalt", &"shipped", shipped)
                            .expect("the shipped asphalt parses")
                    })
                    .spec
            })
            .clone();
        Self {
            name: "asphalt".to_string(),
            spec,
        }
    }
}

impl AcousticEnvironment {
    /// Names of shipped and local environment files under `environments/*.toml`.
    pub fn available() -> Vec<String> {
        list_data_names("environments")
    }

    /// Loads an environment by shipped name or direct `.toml` file path.
    pub fn load(name: &str) -> Result<Self, ListeningError> {
        let path = resolve_data_file("environments", name);
        let at = path.display();
        let text = fs::read_to_string(&path).map_err(|why| {
            ListeningError::InvalidEnvironment(format!(
                "environment '{name}': cannot read {at}: {why}"
            ))
        })?;
        Self::parse(name, &at, &text)
    }

    /// The environment `text` describes, naming `name` and `at` in errors.
    fn parse(name: &str, at: &dyn fmt::Display, text: &str) -> Result<Self, ListeningError> {
        let file: EnvironmentFile = toml::from_str(text).map_err(|why| {
            ListeningError::InvalidEnvironment(format!("environment '{name}' ({at}): {why}"))
        })?;
        let kind = match file {
            EnvironmentFile::Open { ground } => match ground.kind.as_str() {
                "rigid" => {
                    if ground.flow_resistivity.is_some() {
                        return Err(ListeningError::InvalidEnvironment(format!(
                            "environment '{name}' ({at}): ground.flow_resistivity is not valid \
                             for rigid ground"
                        )));
                    }
                    EnvironmentKind::Open {
                        ground: GroundSpec::Rigid,
                    }
                }
                "porous" => {
                    let Some(flow_resistivity) = ground.flow_resistivity else {
                        return Err(ListeningError::InvalidEnvironment(format!(
                            "environment '{name}' ({at}): ground.flow_resistivity is required \
                             for porous ground"
                        )));
                    };
                    if !flow_resistivity.is_finite() || flow_resistivity <= 0.0 {
                        return Err(ListeningError::InvalidEnvironment(format!(
                            "environment '{name}' ({at}): ground.flow_resistivity is \
                             {flow_resistivity}, must be finite and > 0"
                        )));
                    }
                    EnvironmentKind::Open {
                        ground: GroundSpec::Porous { flow_resistivity },
                    }
                }
                other => {
                    return Err(ListeningError::InvalidEnvironment(format!(
                        "environment '{name}' ({at}): ground.type '{other}' is unknown \
                         (expected 'rigid' or 'porous')"
                    )));
                }
            },
            EnvironmentFile::Box {
                lo,
                hi,
                faces,
                cabin,
            } => {
                for axis in 0..3 {
                    if lo[axis].is_nan() || hi[axis].is_nan() || lo[axis] >= hi[axis] {
                        return Err(ListeningError::InvalidEnvironment(format!(
                            "environment '{name}' ({at}): lo/hi axis {axis} invalid \
                             ({} >= {})",
                            lo[axis], hi[axis]
                        )));
                    }
                }
                let face_names = [
                    "faces.neg_x",
                    "faces.pos_x",
                    "faces.neg_y",
                    "faces.pos_y",
                    "faces.floor",
                    "faces.ceiling",
                ];
                let raw_faces = [
                    (face_names[0], faces.neg_x),
                    (face_names[1], faces.pos_x),
                    (face_names[2], faces.neg_y),
                    (face_names[3], faces.pos_y),
                    (face_names[4], faces.floor),
                    (face_names[5], faces.ceiling),
                ];
                let mut loaded_faces = [None; 6];
                for (i, (field, face)) in raw_faces.into_iter().enumerate() {
                    let spec = load_face(name, at, field, face)?;
                    let axis = i / 2;
                    let bound = if i.is_multiple_of(2) {
                        lo[axis]
                    } else {
                        hi[axis]
                    };
                    if spec.is_some() && !bound.is_finite() {
                        return Err(ListeningError::InvalidEnvironment(format!(
                            "environment '{name}' ({at}): {field}: non-open face has infinite bound"
                        )));
                    }
                    loaded_faces[i] = spec;
                }
                if cabin.is_some() {
                    for axis in 0..3 {
                        if !lo[axis].is_finite() || !hi[axis].is_finite() {
                            return Err(ListeningError::InvalidEnvironment(format!(
                                "environment '{name}' ({at}): cabin box requires finite lo/hi on axis {axis}"
                            )));
                        }
                    }
                    for (i, spec) in loaded_faces.iter().enumerate() {
                        if spec.is_none() {
                            return Err(ListeningError::InvalidEnvironment(format!(
                                "environment '{name}' ({at}): {}: cabin box cannot have an open face",
                                face_names[i]
                            )));
                        }
                    }
                }
                let cabin_body = match cabin {
                    Some(c) => Some(build_cabin_body(name, at, c)?),
                    None => None,
                };
                EnvironmentKind::Box {
                    room: Box::new(Room {
                        lo,
                        hi,
                        faces: loaded_faces,
                    }),
                    cabin: cabin_body,
                }
            }
        };
        Ok(Self {
            name: name.to_string(),
            spec: Arc::new(EnvironmentSpec { kind }),
        })
    }

    /// Name or path string this environment was loaded from.
    pub fn as_str(&self) -> &str {
        &self.name
    }

    /// The loaded environment definition.
    pub fn spec(&self) -> &EnvironmentSpec {
        &self.spec
    }

    /// The box room, if this environment is a box.
    pub fn room(&self) -> Option<&Room> {
        match &self.spec.kind {
            EnvironmentKind::Box { room, .. } => Some(room),
            EnvironmentKind::Open { .. } => None,
        }
    }

    /// The cabin barrier body, if this environment defines `[cabin]`.
    pub fn cabin_body(&self) -> Option<&Body> {
        match &self.spec.kind {
            EnvironmentKind::Box { cabin, .. } => cabin.as_ref(),
            EnvironmentKind::Open { .. } => None,
        }
    }

    /// Whether this environment is an enclosed car cabin.
    pub fn is_cabin(&self) -> bool {
        self.cabin_body().is_some()
    }

    /// The ground model, if this environment is open air.
    pub fn ground(&self) -> Option<&GroundSpec> {
        match &self.spec.kind {
            EnvironmentKind::Open { ground } => Some(ground),
            EnvironmentKind::Box { .. } => None,
        }
    }
}

impl fmt::Display for AcousticEnvironment {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.name)
    }
}

impl FromStr for AcousticEnvironment {
    type Err = ListeningError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::load(s)
    }
}

impl TryFrom<String> for AcousticEnvironment {
    type Error = ListeningError;

    fn try_from(value: String) -> Result<Self, Self::Error> {
        Self::load(&value)
    }
}

impl From<AcousticEnvironment> for String {
    fn from(value: AcousticEnvironment) -> Self {
        value.name
    }
}

/// A position in an environment.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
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
        ) && !self.environment.is_cabin()
    }

    /// The listener this pair puts in the world, or why it cannot exist.
    pub fn listener(&self, apertures: &AperturePositions) -> Result<Listener, ListeningError> {
        let listener = Listener::new(self.position.point(apertures));
        let reject = |reason: &'static str| {
            Err(ListeningError::Impossible {
                listening: self.clone(),
                point: listener.position,
                reason,
            })
        };
        if !listener.position.iter().all(|v| v.is_finite()) {
            return reject("the position is not a finite point");
        }

        // The cabin's doors are shut: only the seats inside it can be occupied,
        // whatever coordinates an outside position happens to work out to.
        let in_cabin = self.environment.is_cabin();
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
            let point = narrow(source);
            if !in_cabin {
                if let Some(room) = self.environment.room() {
                    if !room.contains(point) {
                        return reject("the car does not fit inside the room");
                    }
                }
            }
            for ear in [left, right] {
                let r = distance(point, ear);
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
    InvalidEnvironment(String),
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
            Self::InvalidEnvironment(message) => f.write_str(message),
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
