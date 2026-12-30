//! Serialisable engine configuration for standalone TOML files.
//!
//! Every engine in the catalogue can be represented as an independent, human-editable
//! TOML file in `engines/<name>.toml`. This decouples the engine specifications from
//! Rust code and allows sound designers and enthusiasts to tweak displacements,
//! valve events, pipe lengths, silencer configurations, rev limiter strategies,
//! and acoustic aperture positions without recompiling.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::audio::car_body::CarBody;
use crate::audio::listening::Listening;
use crate::audio::{
    AperturePositions, BlowOffVoicing, CentrifugalVoicing, ImpulsiveSpec, Induction,
    MechanicalSpec, RootsVoicing, SourceOverride, SourceRate, TurboVoicing, WastegateVoicing,
};
use crate::bench::path::Path as KeyPath;
use crate::bench::EnginePreset;
use crate::environment::Environment;
use crate::materials::Wall;
use crate::physics::cam::{CamPhasing, CamSwitch};
use crate::physics::compressor::FrameSize;
use crate::physics::control::{IdleGovernor, LimiterCut, LimiterMode, IDLE_ACTUATOR_LAG};
use crate::physics::cylinder::{
    default_float_rpm, default_reciprocating_mass, deg, CylinderGeometry,
};
use crate::physics::engine_block::{CylinderIndex, FiringOrder};
use crate::physics::gas_engine::cylinder::rings::PistonRings;
use crate::physics::gas_exhaust;
use crate::physics::gas_exhaust::walls::Part;
use crate::physics::gas_intake;
use crate::physics::intake::{
    BlowOffFitment, BlowOffSpec, BoostControllerSpec, ForcedInductionSpec, WastegateSpec,
};
use crate::physics::pipework::build::{Ambient, Grid};
use crate::physics::plumbing::{
    Collector, Crossover, ExhaustSystem, IntakeSystem, Muffler, MufflerGeometry, MufflerTube,
    PipeSection, Section, Shape, Shells, Silencer, ThrottleLayout, TurbineGeometry, TurbineScrolls,
};
use crate::physics::thermodynamics::{
    CylinderModel, DieselCombustion, HeatRelease, ValveEvent, ValveTrain, WiebeProfile, DIESEL_LHV,
    FASTEST_RAMP,
};
use crate::physics::turbine::{BearingType, WastegateFitment};
use crate::physics::vehicle::{Clutch, Gearbox, RoadLoad};

/// Root engine configuration matching the structure of `engines/*.toml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EngineConfig {
    pub identity: IdentityConfig,
    pub block: BlockConfig,
    pub cylinder: CylinderConfig,
    /// Crevices and ring pack, `[piston_rings]`. Left out, they are scaled
    /// from the bore.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub piston_rings: Option<PistonRings>,
    pub combustion: CombustionConfig,
    pub firing: FiringConfig,
    pub exhaust: ExhaustConfig,
    pub intake: IntakeConfig,
    pub induction: InductionConfig,
    #[serde(default)]
    pub mechanical: MechanicalConfig,
    pub acoustics: AperturesConfig,
    /// The car's outline, `[body]`: what stands between the sources and the
    /// listener. Left out, it is a typical car's for where the engine sits.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<CarBody>,
    #[serde(default)]
    pub driveline: DrivelineConfig,
    /// Where the engine is heard from, `[listening]`. Left out, it is the
    /// listener beside the car on open asphalt.
    #[serde(default, skip_serializing_if = "is_default")]
    pub listening: Listening,
    /// Optional per-source geometry overrides, `[sources.<name>]`.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub sources: BTreeMap<String, SourceOverride>,
}

fn is_default<T: Default + PartialEq>(value: &T) -> bool {
    *value == T::default()
}

/// Default gearbox, road load and clutch this engine is driven against.
///
/// Not per-engine tuned — see [`Gearbox::generic_six_speed`] and
/// [`RoadLoad::generic_road_car`]. `#[serde(default)]` on its home field in
/// [`EngineConfig`] means a hand-edited TOML from before Stage M1 still parses.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DrivelineConfig {
    pub gearbox: Gearbox,
    pub road_load: RoadLoad,
    pub clutch: Clutch,
}

impl Default for DrivelineConfig {
    fn default() -> Self {
        Self {
            gearbox: Gearbox::generic_six_speed(),
            road_load: RoadLoad::generic_road_car(),
            clutch: Clutch::generic_road_car(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IdentityConfig {
    pub name: String,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BlockConfig {
    pub mass: f64,
    pub bore_spacing: f64,
    pub inertia: f64,
    pub redline: f64,
    pub idle: f64,
    pub load: [f64; 3],
    #[serde(default)]
    pub anti_lag: bool,
    #[serde(default = "default_limiter_mode")]
    pub limiter_mode: LimiterMode,
    #[serde(default = "default_limiter_cut")]
    pub limiter_cut: LimiterCut,
    /// A Wankel, mapped onto cylinders: see
    /// [`EnginePreset::rotary`](crate::bench::EnginePreset::rotary).
    #[serde(default)]
    pub rotary: bool,
    /// Valve float threshold speed override [rev/min]; absent lets it default
    /// from redline via [`default_float_rpm`].
    #[serde(default)]
    pub float_rpm: Option<f64>,
    /// The idle valve's lag and travel limit. Its gains are not named: they are
    /// worked out from the engine, see [`IdleGovernor::for_engine`].
    #[serde(default)]
    pub governor: IdleGovernorConfig,
}

fn default_limiter_mode() -> LimiterMode {
    LimiterMode::RotatingStutter
}

fn default_limiter_cut() -> LimiterCut {
    LimiterCut::Spark
}

/// The idle valve of an [`IdleGovernor`]: its lag and travel limit, without the
/// gains or the runtime state.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct IdleGovernorConfig {
    #[serde(default = "default_governor_actuator_lag")]
    pub actuator_lag: f64,
    #[serde(default = "default_governor_authority")]
    pub authority: f64,
}

impl Default for IdleGovernorConfig {
    fn default() -> Self {
        Self {
            actuator_lag: default_governor_actuator_lag(),
            authority: default_governor_authority(),
        }
    }
}

fn default_governor_actuator_lag() -> f64 {
    IDLE_ACTUATOR_LAG
}

fn default_governor_authority() -> f64 {
    1.0
}

impl IdleGovernorConfig {
    fn to_governor(self) -> IdleGovernor {
        IdleGovernor::with_valve(self.actuator_lag, self.authority)
    }

    fn from_governor(governor: &IdleGovernor) -> Self {
        Self {
            actuator_lag: governor.actuator_lag,
            authority: governor.authority,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CylinderConfig {
    pub bore: f64,
    pub stroke: f64,
    pub rod_length: f64,
    pub compression_ratio: f64,
    pub intake_open_deg: f64,
    pub intake_duration_deg: f64,
    pub intake_lift: f64,
    pub intake_diameter: f64,
    /// Intake valves per cylinder, each of `intake_diameter`.
    #[serde(default = "one_valve", skip_serializing_if = "is_one_valve")]
    pub intake_valves: u32,
    #[serde(default = "default_intake_discharge")]
    pub intake_discharge_coeff: f64,
    pub exhaust_open_deg: f64,
    pub exhaust_duration_deg: f64,
    pub exhaust_lift: f64,
    pub exhaust_diameter: f64,
    /// Exhaust valves per cylinder, each of `exhaust_diameter`.
    #[serde(default = "one_valve", skip_serializing_if = "is_one_valve")]
    pub exhaust_valves: u32,
    #[serde(default = "default_exhaust_discharge")]
    pub exhaust_discharge_coeff: f64,
    /// Reciprocating mass override [kg]; absent lets [`CylinderGeometry::new`]
    /// default it from `bore`, which is why no existing engine file has to
    /// name one.
    #[serde(default)]
    pub reciprocating_mass: Option<f64>,
    /// Valve float threshold speed override [rev/min]; absent lets it default
    /// from redline via [`default_float_rpm`].
    #[serde(default)]
    pub float_rpm: Option<f64>,
    /// How aggressively the cam lobes ramp, `0` a stock hydraulic profile and
    /// `1` the fastest flank a valvetrain survives [-].
    ///
    /// Absent is `0`, the raised cosine every existing engine file was written
    /// against, so none of them has to name one. See
    /// [`ValveTrain::with_aggressiveness`].
    #[serde(default)]
    pub cam_aggressiveness: f64,
    /// Raw ramp fraction override, past what [`Self::cam_aggressiveness`] can
    /// express [-].
    ///
    /// `cam_aggressiveness` is normalised against the valvetrain survival
    /// limit `FASTEST_RAMP`, because every poppet cam in the catalogue is
    /// bound by it. A rotary port is not a poppet cam and has no spring to
    /// survive, so [`crate::physics::rotor`]'s named port profiles can ramp
    /// past that limit — and a value `cam_aggressiveness` cannot represent
    /// would otherwise round-trip through a TOML file rounded up to it. This
    /// is the escape hatch: present only when the ramp fraction the preset
    /// was built with is out of `cam_aggressiveness`'s range, absent for
    /// every ordinary poppet-valved engine.
    #[serde(default)]
    pub port_ramp_fraction: Option<f64>,
    /// Variable cam timing, `[cylinder.cam_phasing]`: see [`CamPhasing`]. Left
    /// out, the cams stay where the opening angles above put them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cam_phasing: Option<CamPhasing>,
    /// Two-profile cam switching, `[cylinder.cam_switch]`: see [`CamSwitch`].
    /// The lobes described above are its low ones.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cam_switch: Option<CamSwitch>,
}

fn one_valve() -> u32 {
    1
}

fn is_one_valve(count: &u32) -> bool {
    *count == 1
}

fn default_intake_discharge() -> f64 {
    0.65
}

fn default_exhaust_discharge() -> f64 {
    0.60
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum CombustionConfig {
    Spark {
        spark_angle_deg: f64,
        duration_deg: f64,
        efficiency_parameter: f64,
        form_factor: f64,
        combustion_efficiency: f64,
        #[serde(default = "default_fuel_lhv")]
        fuel_lhv: f64,
        #[serde(default = "default_gasoline_afr")]
        air_fuel_ratio: f64,
    },
    Compression {
        injection_angle_deg: f64,
        injection_duration_deg: f64,
        premixed_duration_deg: f64,
        diffusion_duration_deg: f64,
        premixed_form_factor: f64,
        diffusion_form_factor: f64,
        efficiency_parameter: f64,
        combustion_efficiency: f64,
        #[serde(default = "default_diesel_lhv")]
        fuel_lhv: f64,
        #[serde(default = "default_diesel_afr")]
        air_fuel_ratio: f64,
    },
    TwoPlug {
        leading_spark_angle_deg: f64,
        leading_duration_deg: f64,
        leading_efficiency_parameter: f64,
        leading_form_factor: f64,
        leading_combustion_efficiency: f64,
        trailing_delay_deg: f64,
        trailing_duration_deg: f64,
        trailing_efficiency_parameter: f64,
        trailing_form_factor: f64,
        trailing_combustion_efficiency: f64,
        trailing_share: f64,
        #[serde(default = "default_fuel_lhv")]
        fuel_lhv: f64,
        #[serde(default = "default_gasoline_afr")]
        air_fuel_ratio: f64,
    },
}

fn default_fuel_lhv() -> f64 {
    44.0e6
}

fn default_gasoline_afr() -> f64 {
    14.7
}

fn default_diesel_lhv() -> f64 {
    DIESEL_LHV
}

fn default_diesel_afr() -> f64 {
    22.0
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FiringConfig {
    pub sequence: Vec<u8>,
    pub banks: Vec<u8>,
}

/// A pipe: `length` and `diameter` for one straight tube, or `sections`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PipeConfig {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub length: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diameter: Option<f64>,
    pub temperature: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<SectionConfig>,
    /// The wall [m]; see [`Wall`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_thickness: Option<f64>,
    /// The wall's metal, by the name of its material file.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_material: Option<String>,
}

/// One stretch of a pipe; see [`Section`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", deny_unknown_fields)]
pub enum SectionConfig {
    Straight {
        length: f64,
        diameter: f64,
    },
    Cone {
        length: f64,
        diameter_in: f64,
        diameter_out: f64,
    },
    Bend {
        diameter: f64,
        /// Of the centreline [m].
        radius: f64,
        angle_deg: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        plane_deg: Option<f64>,
    },
}

impl SectionConfig {
    fn from_section(section: &Section) -> Self {
        match *section {
            Section::Straight { length, diameter } => Self::Straight { length, diameter },
            Section::Cone {
                length,
                inlet,
                outlet,
            } => Self::Cone {
                length,
                diameter_in: inlet,
                diameter_out: outlet,
            },
            Section::Bend {
                diameter,
                radius,
                angle_deg,
                plane_deg,
            } => Self::Bend {
                diameter,
                radius,
                angle_deg,
                plane_deg,
            },
        }
    }

    fn to_section(self) -> Section {
        match self {
            Self::Straight { length, diameter } => Section::Straight { length, diameter },
            Self::Cone {
                length,
                diameter_in,
                diameter_out,
            } => Section::Cone {
                length,
                inlet: diameter_in,
                outlet: diameter_out,
            },
            Self::Bend {
                diameter,
                radius,
                angle_deg,
                plane_deg,
            } => Section::Bend {
                diameter,
                radius,
                angle_deg,
                plane_deg,
            },
        }
    }
}

impl PipeConfig {
    pub fn from_section(p: &PipeSection) -> Self {
        let (length, diameter, sections) = match p.shape {
            Shape::Straight => (Some(p.length), Some(p.diameter()), Vec::new()),
            Shape::Sections(list) => (
                None,
                None,
                list.iter().map(SectionConfig::from_section).collect(),
            ),
        };
        Self {
            length,
            diameter,
            temperature: p.wall_temperature,
            sections,
            wall_thickness: p.wall.map(|wall| wall.thickness),
            wall_material: p.wall.map(|wall| wall.metal.name.to_string()),
        }
    }

    /// The pipe, or what is wrong with it.
    pub fn try_section(&self) -> Result<PipeSection, String> {
        let wall = Wall::from_file_fields(self.wall_thickness, self.wall_material.as_deref())?;
        let pipe: Result<PipeSection, String> =
            match (self.length, self.diameter, self.sections.is_empty()) {
                (Some(length), Some(diameter), true) => {
                    for (name, value) in [("length", length), ("diameter", diameter)] {
                        if !(value > 0.0 && value.is_finite()) {
                            return Err(format!("{name} must be above zero, not {value}"));
                        }
                    }
                    Ok(PipeSection::from_diameter(
                        length,
                        diameter,
                        self.temperature,
                    ))
                }
                (None, None, false) => PipeSection::from_sections(
                    self.sections.iter().map(|s| s.to_section()).collect(),
                    self.temperature,
                ),
                _ => Err("give either length and diameter, or sections".to_string()),
            };
        pipe.map(|pipe| PipeSection { wall, ..pipe })
    }

    /// The pipe of a config that [`EngineConfig::from_toml`] has checked.
    ///
    /// # Panics
    ///
    /// If it is not a pipe.
    pub fn to_section(&self) -> PipeSection {
        self.try_section()
            .unwrap_or_else(|why| panic!("invalid pipe: {why}"))
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CollectorConfig {
    pub inlets: usize,
    pub outlet_diameter: f64,
    pub taper_length: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_thickness: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_material: Option<String>,
}

fn is_zero(n: &usize) -> bool {
    *n == 0
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum CrossoverConfig {
    None,
    XPipe {
        position: f64,
        /// Area of the opening between the two pipes [m^2]; see
        /// [`Crossover::XPipe`].
        #[serde(default, skip_serializing_if = "Option::is_none")]
        window_area: Option<f64>,
        /// Silencers of the list the crossover sits behind.
        #[serde(default, skip_serializing_if = "is_zero")]
        after_silencers: usize,
    },
    HPipe {
        position: f64,
        diameter: f64,
        #[serde(default, skip_serializing_if = "is_zero")]
        after_silencers: usize,
    },
    Balance180,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum SilencerConfig {
    Straight,
    /// A plain run of pipe, given by its sections.
    Pipe {
        sections: Vec<SectionConfig>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_thickness: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_material: Option<String>,
    },
    Helmholtz {
        chamber_volume: f64,
        neck_diameter: f64,
        neck_length: f64,
        q: f64,
        resonant_mix: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_thickness: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_material: Option<String>,
    },
    ExpansionChamber {
        length: f64,
        area_ratio: f64,
        stages: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_thickness: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_material: Option<String>,
    },
    Absorptive {
        length: f64,
        diameter: f64,
        packing_thickness: f64,
        packing_absorption: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_thickness: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_material: Option<String>,
    },
    QuarterWaveStub {
        length: f64,
        diameter: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_thickness: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_material: Option<String>,
    },
    Catalyst {
        length: f64,
        diameter: f64,
        cells_per_square_inch: f64,
        open_area_ratio: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_thickness: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_material: Option<String>,
    },
    SharedMuffler {
        volume: f64,
        length: f64,
        outlets: usize,
        inlet: MufflerTubeConfig,
        outlet: MufflerTubeConfig,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_thickness: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        wall_material: Option<String>,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MufflerTubeConfig {
    pub length: f64,
    pub diameter: f64,
    #[serde(default)]
    pub packing_thickness: f64,
}

impl MufflerTubeConfig {
    fn from_tube(tube: &MufflerTube) -> Self {
        Self {
            length: tube.length,
            diameter: tube.diameter,
            packing_thickness: tube.packing_thickness,
        }
    }

    fn to_tube(&self) -> MufflerTube {
        MufflerTube {
            length: self.length,
            diameter: self.diameter,
            packing_thickness: self.packing_thickness,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExhaustConfig {
    pub primaries: Vec<PipeConfig>,
    pub collector: CollectorConfig,
    /// Pipes between each bank's collector and its silencers.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub secondary: Vec<PipeConfig>,
    pub crossover: CrossoverConfig,
    pub silencers: Vec<SilencerConfig>,
    pub tailpipe: PipeConfig,
    #[serde(default)]
    pub tailpipe_flanged: bool,
    /// On-disk key stays `cutout`: every `engines/*.toml` file already has
    /// one, and it means fitment there exactly as it does on the Rust side.
    #[serde(default, rename = "cutout")]
    pub cutout_fitted: bool,
    /// Optional mode override: `"muffled"`, `"straight_pipe"`, or `"open_headers"`.
    #[serde(default)]
    pub mode: Option<String>,
    /// Turbine housing, absent on every naturally aspirated engine and on
    /// every turbo preset until it is given one.
    #[serde(default)]
    pub turbine: Option<TurbineConfig>,
}

impl SilencerConfig {
    /// The `wall_thickness` and `wall_material` the file gives it.
    fn wall_fields(&self) -> (Option<f64>, Option<&str>) {
        match self {
            Self::Straight => (None, None),
            Self::Pipe {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::Helmholtz {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::ExpansionChamber {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::Absorptive {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::QuarterWaveStub {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::Catalyst {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::SharedMuffler {
                wall_thickness,
                wall_material,
                ..
            } => (*wall_thickness, wall_material.as_deref()),
        }
    }

    /// Gives it the fields of `wall`, to be written out.
    fn set_wall(&mut self, wall: Option<Wall>) {
        match self {
            Self::Straight => {}
            Self::Pipe {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::Helmholtz {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::ExpansionChamber {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::Absorptive {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::QuarterWaveStub {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::Catalyst {
                wall_thickness,
                wall_material,
                ..
            }
            | Self::SharedMuffler {
                wall_thickness,
                wall_material,
                ..
            } => {
                *wall_thickness = wall.map(|wall| wall.thickness);
                *wall_material = wall.map(|wall| wall.metal.name.to_string());
            }
        }
    }

    /// The pipe of a plain run; `None` of anything else.
    fn pipe(&self, temperature: f64) -> Option<Result<PipeSection, String>> {
        let Self::Pipe { sections, .. } = self else {
            return None;
        };
        let (thickness, material) = self.wall_fields();
        Some(
            Wall::from_file_fields(thickness, material).and_then(|wall| {
                let pipe = PipeSection::from_sections(
                    sections.iter().map(|s| s.to_section()).collect(),
                    temperature,
                )?;
                Ok(PipeSection { wall, ..pipe })
            }),
        )
    }
}

impl ExhaustConfig {
    /// What the file's types cannot rule out.
    fn check(&self) -> Result<(), ConfigError> {
        let exhaust = KeyPath::root().key("exhaust");
        let primaries = self.primaries.iter().enumerate().map(|(i, p)| {
            let name = format!("exhaust.primaries[{}]", i + 1);
            (name, exhaust.key("primaries").index(i), p)
        });
        let secondary = self.secondary.iter().enumerate().map(|(i, p)| {
            let name = format!("exhaust.secondary[{}]", i + 1);
            (name, exhaust.key("secondary").index(i), p)
        });
        let tail = std::iter::once((
            "exhaust.tailpipe".to_string(),
            exhaust.key("tailpipe"),
            &self.tailpipe,
        ));
        for (name, at, pipe) in primaries.chain(secondary).chain(tail) {
            pipe.try_section()
                .map_err(|why| ConfigError::at(at, format!("{name}: {why}")))?;
        }
        for (i, silencer) in self.silencers.iter().enumerate() {
            let at = exhaust.key("silencers").index(i);
            let words = |why: String| format!("exhaust.silencers[{}]: {why}", i + 1);
            let name = |why| ConfigError::at(at.clone(), words(why));
            let (thickness, material) = silencer.wall_fields();
            Wall::from_file_fields(thickness, material).map_err(name)?;
            if let SilencerConfig::Catalyst {
                open_area_ratio: open,
                ..
            } = *silencer
            {
                if !(open > 0.0 && open <= 1.0) {
                    return Err(ConfigError::at(
                        at.key("open_area_ratio"),
                        words(format!(
                            "open_area_ratio must be above 0 and at most 1, not {open}"
                        )),
                    ));
                }
            }
            if let Some(pipe) = silencer.pipe(self.tailpipe.temperature) {
                pipe.map_err(name)?;
            }
        }
        Wall::from_file_fields(
            self.collector.wall_thickness,
            self.collector.wall_material.as_deref(),
        )
        .map_err(|why| {
            ConfigError::at(
                exhaust.key("collector"),
                format!("exhaust.collector: {why}"),
            )
        })?;
        let after = match self.crossover {
            CrossoverConfig::XPipe {
                after_silencers, ..
            }
            | CrossoverConfig::HPipe {
                after_silencers, ..
            } => after_silencers,
            CrossoverConfig::None | CrossoverConfig::Balance180 => 0,
        };
        let after_at = exhaust.key("crossover").key("after_silencers");
        let Some(ahead) = self.silencers.get(..after) else {
            return Err(ConfigError::at(
                after_at,
                format!(
                    "crossover after_silencers is {after}, but the exhaust has {} silencers",
                    self.silencers.len()
                ),
            ));
        };
        if ahead
            .iter()
            .any(|s| matches!(s, SilencerConfig::SharedMuffler { .. }))
        {
            return Err(ConfigError::at(
                after_at,
                format!(
                    "crossover after_silencers is {after}, which puts it behind the \
                     SharedMuffler, where the banks have already met"
                ),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TurbineConfig {
    pub housing_ar: f64,
    pub blade_count: u32,
    /// Whether the housing casts two volutes instead of one — see
    /// `docs/TURBO_PLAN.md`'s TB5. Absent on every preset predating it.
    #[serde(default)]
    pub twin_scroll: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum ThrottleConfig {
    Single { bore: f64 },
    IndividualBodies { bore: f64 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IntakeConfig {
    pub runners: Vec<PipeConfig>,
    pub plenum_volume: f64,
    pub throttle: ThrottleConfig,
    pub airbox: Option<PipeConfig>,
    pub snorkel: Option<PipeConfig>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filter_box: Option<PipeConfig>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tube: Option<PipeConfig>,
    #[serde(default)]
    pub trumpet_flanged: bool,
}

impl IntakeConfig {
    /// Intake pipes are one straight tube each.
    fn check(&self) -> Result<(), ConfigError> {
        let intake = KeyPath::root().key("intake");
        let runners = self.runners.iter().enumerate().map(|(i, p)| {
            let name = format!("intake.runners[{}]", i + 1);
            (name, intake.key("runners").index(i), p)
        });
        let others = [
            ("airbox", &self.airbox),
            ("snorkel", &self.snorkel),
            ("filter_box", &self.filter_box),
            ("tube", &self.tube),
        ]
        .into_iter()
        .filter_map(|(field, p)| Some((format!("intake.{field}"), intake.key(field), p.as_ref()?)));
        for (name, at, pipe) in runners.chain(others) {
            if !pipe.sections.is_empty() || pipe.length.is_none() || pipe.diameter.is_none() {
                return Err(ConfigError::at(
                    at,
                    "every intake pipe takes a length and a diameter, not sections".to_string(),
                ));
            }
            pipe.try_section()
                .map_err(|why| ConfigError::at(at, format!("{name}: {why}")))?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum InductionConfig {
    NaturallyAspirated,
    Turbocharged {
        level: f64,
        #[serde(default)]
        blow_off: Option<BlowOffConfig>,
        #[serde(default)]
        wastegate: Option<WastegateConfig>,
        /// Real turbocharger hardware. Shaft speed, blade count, compressor
        /// work, surge state, blow-off flow and wastegate movement all come
        /// from this each frame — see `docs/TURBO_PLAN.md`'s TB6 — so `None`
        /// here is a silent turbo: fitted in name, nothing driving the sound.
        #[serde(default)]
        hardware: Option<Box<ForcedInductionHardwareConfig>>,
    },
    RootsSupercharged {
        belt_ratio: f64,
        lobes: usize,
        level: f64,
    },
    CentrifugalSupercharged {
        gear_ratio: f64,
        order: f64,
        level: f64,
        #[serde(default)]
        blow_off: Option<BlowOffConfig>,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BlowOffConfig {
    pub center_hz: f32,
    pub level: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WastegateConfig {
    pub flutter_hz: f32,
    pub rattle_hz: f32,
    pub level: f32,
}

/// Real turbocharger hardware fitted to the block, alongside the audio-only
/// proxy the [`InductionConfig::Turbocharged`] block above still voices from
/// until `docs/TURBO_PLAN.md`'s TB6 finishes rewiring it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ForcedInductionHardwareConfig {
    /// Stock compressor and turbine map frame: `"Small"`, `"Medium"`, or `"Large"`.
    pub frame: String,
    pub inertia: f64,
    pub mechanical_efficiency: f64,
    /// `"Journal"` or `"BallBearing"`.
    pub bearing: String,
    pub charge_pipe_volume: f64,
    /// Fits an identical second unit to bank 1, for a twin layout with one
    /// turbo per bank — see `docs/TURBO_PLAN.md`'s TB5. `false` fits a single
    /// unit to bank 0.
    #[serde(default)]
    pub second_bank: bool,
    #[serde(default)]
    pub wastegate: Option<WastegateHardwareConfig>,
    #[serde(default)]
    pub blow_off: Option<BlowOffHardwareConfig>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WastegateHardwareConfig {
    /// `"Internal"` or `"External"`.
    pub fitment: String,
    pub max_flow_area: f64,
    pub spring_preload: f64,
    pub opening_span: f64,
    #[serde(default)]
    pub boost_controller: Option<BoostControllerConfig>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoostControllerConfig {
    pub target_pressure_ratio: f64,
    pub gain: f64,
    pub authority: f64,
    pub actuator_lag: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BlowOffHardwareConfig {
    /// `"Atmospheric"` or `"Recirculating"`.
    pub fitment: String,
    pub max_flow_area: f64,
    pub spring_preload: f64,
    pub opening_span: f64,
}

fn parse_bearing(s: &str) -> Result<BearingType, String> {
    match s {
        "BallBearing" => Ok(BearingType::BallBearing),
        "Journal" => Ok(BearingType::Journal),
        other => Err(format!("unknown bearing type: {other}")),
    }
}

fn bearing_name(bearing: BearingType) -> &'static str {
    match bearing {
        BearingType::BallBearing => "BallBearing",
        BearingType::Journal => "Journal",
    }
}

fn parse_wastegate_fitment(s: &str) -> Result<WastegateFitment, String> {
    match s {
        "Internal" => Ok(WastegateFitment::Internal),
        "External" => Ok(WastegateFitment::External),
        other => Err(format!("unknown wastegate fitment: {other}")),
    }
}

fn wastegate_fitment_name(fitment: WastegateFitment) -> &'static str {
    match fitment {
        WastegateFitment::Internal => "Internal",
        WastegateFitment::External => "External",
    }
}

fn parse_blow_off_fitment(s: &str) -> Result<BlowOffFitment, String> {
    match s {
        "Atmospheric" => Ok(BlowOffFitment::Atmospheric),
        "Recirculating" => Ok(BlowOffFitment::Recirculating),
        other => Err(format!("unknown blow-off fitment: {other}")),
    }
}

fn blow_off_fitment_name(fitment: BlowOffFitment) -> &'static str {
    match fitment {
        BlowOffFitment::Atmospheric => "Atmospheric",
        BlowOffFitment::Recirculating => "Recirculating",
    }
}

fn parse_frame(s: &str) -> Result<FrameSize, String> {
    match s {
        "Small" => Ok(FrameSize::Small),
        "Medium" => Ok(FrameSize::Medium),
        "Large" => Ok(FrameSize::Large),
        other => Err(format!("unknown turbo frame size: {other}")),
    }
}

fn frame_name(frame: FrameSize) -> &'static str {
    match frame {
        FrameSize::Small => "Small",
        FrameSize::Medium => "Medium",
        FrameSize::Large => "Large",
    }
}

impl ForcedInductionHardwareConfig {
    fn from_spec(spec: &ForcedInductionSpec, second_bank: bool) -> Self {
        Self {
            frame: frame_name(spec.frame).to_string(),
            inertia: spec.inertia,
            mechanical_efficiency: spec.mechanical_efficiency,
            bearing: bearing_name(spec.bearing).to_string(),
            charge_pipe_volume: spec.charge_pipe_volume,
            second_bank,
            wastegate: spec.wastegate.as_ref().map(|wg| WastegateHardwareConfig {
                fitment: wastegate_fitment_name(wg.fitment).to_string(),
                max_flow_area: wg.max_flow_area,
                spring_preload: wg.spring_preload,
                opening_span: wg.opening_span,
                boost_controller: wg.boost_controller.map(|bc| BoostControllerConfig {
                    target_pressure_ratio: bc.target_pressure_ratio,
                    gain: bc.gain,
                    authority: bc.authority,
                    actuator_lag: bc.actuator_lag,
                }),
            }),
            blow_off: spec.blow_off.as_ref().map(|bov| BlowOffHardwareConfig {
                fitment: blow_off_fitment_name(bov.fitment).to_string(),
                max_flow_area: bov.max_flow_area,
                spring_preload: bov.spring_preload,
                opening_span: bov.opening_span,
            }),
        }
    }

    /// The hardware spec, and whether it fits to a second bank as well, or
    /// which of the file's words is not one it knows.
    fn to_spec(&self) -> Result<(ForcedInductionSpec, bool), ConfigError> {
        let hardware = KeyPath::root().key("induction").key("hardware");
        let wastegate = self.wastegate.as_ref().map(|wg| {
            Ok::<_, ConfigError>(WastegateSpec {
                fitment: parse_wastegate_fitment(&wg.fitment).map_err(|why| {
                    ConfigError::at(hardware.key("wastegate").key("fitment"), why)
                })?,
                max_flow_area: wg.max_flow_area,
                spring_preload: wg.spring_preload,
                opening_span: wg.opening_span,
                boost_controller: wg.boost_controller.as_ref().map(|bc| BoostControllerSpec {
                    target_pressure_ratio: bc.target_pressure_ratio,
                    gain: bc.gain,
                    authority: bc.authority,
                    actuator_lag: bc.actuator_lag,
                }),
            })
        });
        let blow_off = self.blow_off.as_ref().map(|bov| {
            Ok::<_, ConfigError>(BlowOffSpec {
                fitment: parse_blow_off_fitment(&bov.fitment)
                    .map_err(|why| ConfigError::at(hardware.key("blow_off").key("fitment"), why))?,
                max_flow_area: bov.max_flow_area,
                spring_preload: bov.spring_preload,
                opening_span: bov.opening_span,
            })
        });
        let spec = ForcedInductionSpec {
            frame: parse_frame(&self.frame)
                .map_err(|why| ConfigError::at(hardware.key("frame"), why))?,
            inertia: self.inertia,
            mechanical_efficiency: self.mechanical_efficiency,
            bearing: parse_bearing(&self.bearing)
                .map_err(|why| ConfigError::at(hardware.key("bearing"), why))?,
            charge_pipe_volume: self.charge_pipe_volume,
            wastegate: wastegate.transpose()?,
            blow_off: blow_off.transpose()?,
        };
        Ok((spec, self.second_bank))
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct MechanicalConfig {
    #[serde(default)]
    pub float_rpm: Option<f64>,
    #[serde(default)]
    pub intake_valve: Option<ValveVoiceConfig>,
    #[serde(default)]
    pub exhaust_valve: Option<ValveVoiceConfig>,
    #[serde(default)]
    pub piston_slap: Option<ImpulsiveConfig>,
    #[serde(default)]
    pub injector: Option<ImpulsiveConfig>,
    #[serde(default)]
    pub timing_chain: Option<ImpulsiveConfig>,
    #[serde(default)]
    pub gear_whine: Option<ImpulsiveConfig>,
    #[serde(default)]
    pub accessory: Option<ImpulsiveConfig>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ImpulsiveConfig {
    pub timing: String, // "per_cylinder" or "crank_order"
    pub order: f32,
    pub level: f32,
}

impl ImpulsiveConfig {
    pub fn from_spec(spec: &ImpulsiveSpec) -> Self {
        let (timing, order) = match spec.rate {
            SourceRate::PerCylinder => ("per_cylinder".to_string(), 0.0),
            SourceRate::Order(o) => ("crank_order".to_string(), o),
        };
        Self {
            timing,
            order,
            level: spec.level,
        }
    }

    pub fn to_spec(&self) -> ImpulsiveSpec {
        let rate = match self.timing.as_str() {
            "crank_order" => SourceRate::Order(self.order),
            _ => SourceRate::PerCylinder,
        };
        ImpulsiveSpec {
            rate,
            level: self.level,
        }
    }
}

/// A side's valves. How hard they seat comes from the cam, so there is no
/// level to write.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ValveVoiceConfig {
    pub timing: String, // "per_cylinder" or "crank_order"
    pub order: f32,
}

impl ValveVoiceConfig {
    pub fn from_spec(spec: &ImpulsiveSpec) -> Self {
        let ImpulsiveConfig { timing, order, .. } = ImpulsiveConfig::from_spec(spec);
        Self { timing, order }
    }

    pub fn to_spec(&self) -> ImpulsiveSpec {
        ImpulsiveConfig {
            timing: self.timing.clone(),
            order: self.order,
            level: 1.0,
        }
        .to_spec()
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AperturesConfig {
    pub tailpipes: Vec<[f64; 3]>,
    pub intake: [f64; 3],
    pub block: [f64; 3],
}

impl EngineConfig {
    /// Converts a compiled [`EnginePreset`] into an [`EngineConfig`].
    pub fn from_preset(preset: &EnginePreset) -> Self {
        let identity = IdentityConfig {
            name: preset.name.to_string(),
            note: preset.note.to_string(),
        };

        let block = BlockConfig {
            mass: preset.block_mass,
            bore_spacing: preset.bore_spacing,
            inertia: preset.inertia,
            redline: preset.redline,
            idle: preset.idle,
            load: [preset.load.0, preset.load.1, preset.load.2],
            anti_lag: preset.anti_lag,
            limiter_mode: preset.limiter_mode,
            limiter_cut: preset.limiter_cut,
            rotary: preset.rotary,
            float_rpm: None,
            governor: IdleGovernorConfig::from_governor(&preset.idle_governor),
        };

        let cyl_geom = &preset.model.geometry;
        let valves = &preset.model.valves;
        let cylinder = CylinderConfig {
            bore: cyl_geom.bore,
            stroke: cyl_geom.stroke,
            rod_length: cyl_geom.rod_length,
            compression_ratio: cyl_geom.compression_ratio,
            intake_open_deg: valves.intake.open_angle.to_degrees(),
            intake_duration_deg: valves.intake.duration.to_degrees(),
            intake_lift: valves.intake.max_lift,
            intake_diameter: valves.intake.diameter,
            intake_valves: valves.intake.count,
            intake_discharge_coeff: valves.intake.discharge_coefficient,
            exhaust_open_deg: valves.exhaust.open_angle.to_degrees(),
            exhaust_duration_deg: valves.exhaust.duration.to_degrees(),
            exhaust_lift: valves.exhaust.max_lift,
            exhaust_diameter: valves.exhaust.diameter,
            exhaust_valves: valves.exhaust.count,
            exhaust_discharge_coeff: valves.exhaust.discharge_coefficient,
            cam_aggressiveness: valves.aggressiveness(),
            // Only present when the ramp is past what `cam_aggressiveness`
            // can express at all — see the field's own doc comment. Intake
            // and exhaust are built to the same ramp fraction by every named
            // port profile, so the mean recovers it exactly; nothing in the
            // catalogue's poppet-valved engines ever reaches this branch.
            cam_phasing: preset.cam_phasing.clone(),
            cam_switch: preset.cam_switch.clone(),
            port_ramp_fraction: {
                let mean_ramp = 0.5 * (valves.intake.ramp_fraction + valves.exhaust.ramp_fraction);
                (mean_ramp < FASTEST_RAMP).then_some(mean_ramp)
            },
            // Only named when it differs meaningfully from what `bore` alone
            // would give, so round-tripping a preset that never set one does
            // not clutter its file with a value that was always implicit. A
            // relative tolerance rather than exact equality, because a bore
            // that reached this geometry through a compile-time constant and
            // one recomputed here at runtime can round `powi(3)` to different
            // last bits of the same number.
            reciprocating_mass: {
                let default_mass = default_reciprocating_mass(cyl_geom.bore);
                let differs = (cyl_geom.reciprocating_mass - default_mass).abs()
                    > 1e-9 * default_mass.max(1e-12);
                differs.then_some(cyl_geom.reciprocating_mass)
            },
            float_rpm: {
                let default_float = default_float_rpm(preset.redline);
                let differs =
                    (preset.float_rpm - default_float).abs() > 1e-9 * default_float.max(1e-12);
                differs.then_some(preset.float_rpm)
            },
        };

        let combustion = match &preset.model.combustion {
            HeatRelease::Spark(w) => CombustionConfig::Spark {
                spark_angle_deg: w.spark_angle.to_degrees(),
                duration_deg: w.duration.to_degrees(),
                efficiency_parameter: w.efficiency_parameter,
                form_factor: w.form_factor,
                combustion_efficiency: w.combustion_efficiency,
                fuel_lhv: preset.model.fuel_lhv,
                air_fuel_ratio: preset.model.air_fuel_ratio,
            },
            HeatRelease::Compression(d) => CombustionConfig::Compression {
                injection_angle_deg: d.injection_angle.to_degrees(),
                injection_duration_deg: d.injection_duration.to_degrees(),
                premixed_duration_deg: d.premixed_duration.to_degrees(),
                diffusion_duration_deg: d.diffusion_duration.to_degrees(),
                premixed_form_factor: d.premixed_form_factor,
                diffusion_form_factor: d.diffusion_form_factor,
                efficiency_parameter: d.efficiency_parameter,
                combustion_efficiency: d.combustion_efficiency,
                fuel_lhv: preset.model.fuel_lhv,
                air_fuel_ratio: preset.model.air_fuel_ratio,
            },
            HeatRelease::TwoPlug(t) => CombustionConfig::TwoPlug {
                leading_spark_angle_deg: t.leading.spark_angle.to_degrees(),
                leading_duration_deg: t.leading.duration.to_degrees(),
                leading_efficiency_parameter: t.leading.efficiency_parameter,
                leading_form_factor: t.leading.form_factor,
                leading_combustion_efficiency: t.leading.combustion_efficiency,
                trailing_delay_deg: t.trailing_delay().to_degrees(),
                trailing_duration_deg: t.trailing.duration.to_degrees(),
                trailing_efficiency_parameter: t.trailing.efficiency_parameter,
                trailing_form_factor: t.trailing.form_factor,
                trailing_combustion_efficiency: t.trailing.combustion_efficiency,
                trailing_share: t.trailing_share,
                fuel_lhv: preset.model.fuel_lhv,
                air_fuel_ratio: preset.model.air_fuel_ratio,
            },
        };

        let firing = FiringConfig {
            sequence: preset.firing.sequence.clone(),
            banks: preset
                .firing
                .sequence
                .iter()
                .map(|&num| {
                    preset
                        .firing
                        .cylinders
                        .iter()
                        .find(|c| c.number == num)
                        .map_or(0, |c| c.bank)
                })
                .collect(),
        };

        let primaries = preset
            .exhaust
            .primaries
            .iter()
            .map(PipeConfig::from_section)
            .collect();
        let collector = CollectorConfig {
            inlets: preset.exhaust.collector.inlets,
            outlet_diameter: preset.exhaust.collector.outlet_diameter(),
            taper_length: preset.exhaust.collector.taper_length,
            wall_thickness: preset.exhaust.shells.collector.map(|wall| wall.thickness),
            wall_material: preset
                .exhaust
                .shells
                .collector
                .map(|wall| wall.metal.name.to_string()),
        };
        let crossover = match &preset.exhaust.crossover {
            Crossover::None => CrossoverConfig::None,
            Crossover::XPipe {
                position,
                window_area,
                after_silencers,
            } => CrossoverConfig::XPipe {
                position: *position,
                window_area: *window_area,
                after_silencers: *after_silencers,
            },
            Crossover::HPipe {
                position,
                area,
                after_silencers,
            } => CrossoverConfig::HPipe {
                position: *position,
                diameter: (4.0 * area / PI).sqrt(),
                after_silencers: *after_silencers,
            },
            Crossover::Balance180 => CrossoverConfig::Balance180,
        };
        let silencers = preset
            .exhaust
            .silencers
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let shells = &preset.exhaust.shells.silencers;
                let wall = match s {
                    Silencer::Pipe(pipe) => pipe.wall,
                    _ => shells.get(i).copied().flatten(),
                };
                let mut config = match s {
                    Silencer::Straight => SilencerConfig::Straight,
                    Silencer::Pipe(pipe) => SilencerConfig::Pipe {
                        sections: pipe
                            .sections()
                            .iter()
                            .map(SectionConfig::from_section)
                            .collect(),
                        wall_thickness: None,
                        wall_material: None,
                    },
                    Silencer::SharedMuffler(muffler) => SilencerConfig::SharedMuffler {
                        wall_thickness: None,
                        wall_material: None,
                        volume: muffler.volume,
                        length: muffler.length,
                        outlets: muffler.outlets,
                        inlet: MufflerTubeConfig::from_tube(&muffler.inlet),
                        outlet: MufflerTubeConfig::from_tube(&muffler.outlet),
                    },
                    Silencer::Catalyst {
                        length,
                        area,
                        cells_per_square_inch,
                        open_area_ratio,
                    } => SilencerConfig::Catalyst {
                        wall_thickness: None,
                        wall_material: None,
                        length: *length,
                        diameter: (4.0 * area / PI).sqrt(),
                        cells_per_square_inch: *cells_per_square_inch,
                        open_area_ratio: *open_area_ratio,
                    },
                    Silencer::Helmholtz(geom) => SilencerConfig::Helmholtz {
                        wall_thickness: None,
                        wall_material: None,
                        chamber_volume: geom.chamber_volume,
                        neck_diameter: (4.0 * geom.neck_area / PI).sqrt(),
                        neck_length: geom.neck_length,
                        q: geom.q,
                        resonant_mix: geom.resonant_mix,
                    },
                    Silencer::ExpansionChamber {
                        length,
                        area_ratio,
                        stages,
                    } => SilencerConfig::ExpansionChamber {
                        wall_thickness: None,
                        wall_material: None,
                        length: *length,
                        area_ratio: *area_ratio,
                        stages: *stages,
                    },
                    Silencer::Absorptive {
                        length,
                        area,
                        packing_thickness,
                        packing_absorption,
                    } => SilencerConfig::Absorptive {
                        wall_thickness: None,
                        wall_material: None,
                        length: *length,
                        diameter: (4.0 * area / PI).sqrt(),
                        packing_thickness: *packing_thickness,
                        packing_absorption: *packing_absorption,
                    },
                    Silencer::QuarterWaveStub { length, area } => SilencerConfig::QuarterWaveStub {
                        wall_thickness: None,
                        wall_material: None,
                        length: *length,
                        diameter: (4.0 * area / PI).sqrt(),
                    },
                };
                config.set_wall(wall);
                config
            })
            .collect();
        let tailpipe = PipeConfig::from_section(&preset.exhaust.tailpipe);
        let mode = if preset.exhaust.is_open_headers() {
            Some("open_headers".to_string())
        } else if preset.exhaust.is_straight_pipe() {
            Some("straight_pipe".to_string())
        } else {
            None
        };

        let turbine = preset.exhaust.turbine.map(|t| TurbineConfig {
            housing_ar: t.housing_ar,
            blade_count: t.blade_count,
            twin_scroll: t.scrolls == TurbineScrolls::Twin,
        });

        let exhaust = ExhaustConfig {
            primaries,
            collector,
            secondary: preset
                .exhaust
                .secondary
                .iter()
                .map(PipeConfig::from_section)
                .collect(),
            crossover,
            silencers,
            tailpipe,
            tailpipe_flanged: preset.exhaust.tailpipe_flanged,
            cutout_fitted: preset.exhaust.cutout_fitted,
            mode,
            turbine,
        };

        let runners = preset
            .intake
            .runners
            .iter()
            .map(PipeConfig::from_section)
            .collect();
        let throttle = match preset.intake.throttle {
            ThrottleLayout::Single { bore } => ThrottleConfig::Single { bore },
            ThrottleLayout::IndividualBodies { bore } => ThrottleConfig::IndividualBodies { bore },
        };
        let airbox = preset.intake.airbox.as_ref().map(PipeConfig::from_section);
        let snorkel = preset.intake.snorkel.as_ref().map(PipeConfig::from_section);
        let filter_box = preset
            .intake
            .filter_box
            .as_ref()
            .map(PipeConfig::from_section);
        let tube = preset.intake.tube.as_ref().map(PipeConfig::from_section);

        let intake = IntakeConfig {
            runners,
            plenum_volume: preset.intake.plenum_volume,
            throttle,
            airbox,
            snorkel,
            filter_box,
            tube,
            trumpet_flanged: preset.intake.trumpet_flanged,
        };

        let induction = match preset.induction {
            Induction::NaturallyAspirated => InductionConfig::NaturallyAspirated,
            Induction::Turbocharged {
                voice,
                blow_off,
                wastegate,
            } => InductionConfig::Turbocharged {
                level: voice.level,
                blow_off: blow_off.map(|b| BlowOffConfig {
                    center_hz: b.center_hz,
                    level: b.level,
                }),
                wastegate: wastegate.map(|w| WastegateConfig {
                    flutter_hz: w.flutter_hz,
                    rattle_hz: w.rattle_hz,
                    level: w.level,
                }),
                hardware: preset
                    .forced_induction
                    .first()
                    .map(|(spec, banks, twin_scroll)| {
                        debug_assert!(
                            !*twin_scroll,
                            "twin-scroll fitment is not yet expressible in the engine TOML"
                        );
                        debug_assert!(
                            matches!(banks.as_slice(), [0] | [1]),
                            "only a single-bank turbo fitment is expressible in the engine TOML"
                        );
                        Box::new(ForcedInductionHardwareConfig::from_spec(
                            spec,
                            preset.forced_induction.len() > 1,
                        ))
                    }),
            },
            Induction::RootsSupercharged { voice } => InductionConfig::RootsSupercharged {
                belt_ratio: voice.belt_ratio,
                lobes: voice.lobes,
                level: voice.level,
            },
            Induction::CentrifugalSupercharged { voice, blow_off } => {
                InductionConfig::CentrifugalSupercharged {
                    gear_ratio: voice.gear_ratio,
                    order: voice.order,
                    level: voice.level,
                    blow_off: blow_off.map(|b| BlowOffConfig {
                        center_hz: b.center_hz,
                        level: b.level,
                    }),
                }
            }
        };

        let mechanical = MechanicalConfig {
            float_rpm: None,
            intake_valve: preset
                .mechanical
                .intake_valve
                .as_ref()
                .map(ValveVoiceConfig::from_spec),
            exhaust_valve: preset
                .mechanical
                .exhaust_valve
                .as_ref()
                .map(ValveVoiceConfig::from_spec),
            piston_slap: preset
                .mechanical
                .piston_slap
                .as_ref()
                .map(ImpulsiveConfig::from_spec),
            injector: preset
                .mechanical
                .injector
                .as_ref()
                .map(ImpulsiveConfig::from_spec),
            timing_chain: preset
                .mechanical
                .timing_chain
                .as_ref()
                .map(ImpulsiveConfig::from_spec),
            gear_whine: preset
                .mechanical
                .gear_whine
                .as_ref()
                .map(ImpulsiveConfig::from_spec),
            accessory: preset
                .mechanical
                .accessory
                .as_ref()
                .map(ImpulsiveConfig::from_spec),
        };

        let acoustics = AperturesConfig {
            tailpipes: preset.aperture_positions.tailpipes.clone(),
            intake: preset.aperture_positions.intake,
            block: preset.aperture_positions.block,
        };

        let driveline = DrivelineConfig {
            gearbox: preset.gearbox.clone(),
            road_load: preset.road_load,
            clutch: preset.clutch,
        };

        Self {
            identity,
            block,
            cylinder,
            piston_rings: preset.model.rings,
            combustion,
            firing,
            exhaust,
            intake,
            induction,
            mechanical,
            acoustics,
            body: preset.aperture_positions.body,
            driveline,
            listening: preset.listening.clone(),
            sources: preset.sources.clone(),
        }
    }

    /// Converts this [`EngineConfig`] into a runnable [`EnginePreset`].
    pub fn to_preset(&self) -> EnginePreset {
        let name: &'static str = Box::leak(self.identity.name.clone().into_boxed_str());
        let note: &'static str = Box::leak(self.identity.note.clone().into_boxed_str());

        let mut geometry = CylinderGeometry::new(
            self.cylinder.bore,
            self.cylinder.stroke,
            self.cylinder.rod_length,
            self.cylinder.compression_ratio,
        );
        if let Some(mass) = self.cylinder.reciprocating_mass {
            geometry = geometry.with_reciprocating_mass(mass);
        }

        let valves = ValveTrain {
            intake: ValveEvent::new(
                deg(self.cylinder.intake_open_deg),
                deg(self.cylinder.intake_duration_deg),
                self.cylinder.intake_lift,
                self.cylinder.intake_diameter,
                self.cylinder.intake_discharge_coeff,
            )
            .with_count(self.cylinder.intake_valves),
            exhaust: ValveEvent::new(
                deg(self.cylinder.exhaust_open_deg),
                deg(self.cylinder.exhaust_duration_deg),
                self.cylinder.exhaust_lift,
                self.cylinder.exhaust_diameter,
                self.cylinder.exhaust_discharge_coeff,
            )
            .with_count(self.cylinder.exhaust_valves),
        }
        .with_aggressiveness(self.cylinder.cam_aggressiveness);
        let valves = match self.cylinder.port_ramp_fraction {
            Some(ramp) => ValveTrain {
                intake: valves.intake.with_port_ramp_fraction(ramp),
                exhaust: valves.exhaust.with_port_ramp_fraction(ramp),
            },
            None => valves,
        };

        let (combustion, fuel_lhv, air_fuel_ratio) = match &self.combustion {
            CombustionConfig::Spark {
                spark_angle_deg,
                duration_deg,
                efficiency_parameter,
                form_factor,
                combustion_efficiency,
                fuel_lhv,
                air_fuel_ratio,
            } => (
                HeatRelease::Spark(WiebeProfile::new(
                    deg(*spark_angle_deg),
                    deg(*duration_deg),
                    *efficiency_parameter,
                    *form_factor,
                    *combustion_efficiency,
                )),
                *fuel_lhv,
                *air_fuel_ratio,
            ),
            CombustionConfig::Compression {
                injection_angle_deg,
                injection_duration_deg,
                premixed_duration_deg,
                diffusion_duration_deg,
                premixed_form_factor,
                diffusion_form_factor,
                efficiency_parameter,
                combustion_efficiency,
                fuel_lhv,
                air_fuel_ratio,
            } => (
                HeatRelease::Compression(DieselCombustion {
                    injection_angle: deg(*injection_angle_deg),
                    injection_duration: deg(*injection_duration_deg),
                    premixed_duration: deg(*premixed_duration_deg),
                    diffusion_duration: deg(*diffusion_duration_deg),
                    premixed_form_factor: *premixed_form_factor,
                    diffusion_form_factor: *diffusion_form_factor,
                    efficiency_parameter: *efficiency_parameter,
                    combustion_efficiency: *combustion_efficiency,
                    delay: crate::physics::thermodynamics::IgnitionDelay::default(),
                }),
                *fuel_lhv,
                *air_fuel_ratio,
            ),
            CombustionConfig::TwoPlug {
                leading_spark_angle_deg,
                leading_duration_deg,
                leading_efficiency_parameter,
                leading_form_factor,
                leading_combustion_efficiency,
                trailing_delay_deg,
                trailing_duration_deg,
                trailing_efficiency_parameter,
                trailing_form_factor,
                trailing_combustion_efficiency,
                trailing_share,
                fuel_lhv,
                air_fuel_ratio,
            } => {
                let leading = WiebeProfile::new(
                    deg(*leading_spark_angle_deg),
                    deg(*leading_duration_deg),
                    *leading_efficiency_parameter,
                    *leading_form_factor,
                    *leading_combustion_efficiency,
                );
                let mut two_plug = crate::physics::thermodynamics::TwoPlugCombustion::new(
                    leading,
                    deg(*trailing_delay_deg),
                    *trailing_share,
                );
                two_plug.trailing.duration = deg(*trailing_duration_deg);
                two_plug.trailing.efficiency_parameter = *trailing_efficiency_parameter;
                two_plug.trailing.form_factor = *trailing_form_factor;
                two_plug.trailing.combustion_efficiency = *trailing_combustion_efficiency;
                (HeatRelease::TwoPlug(two_plug), *fuel_lhv, *air_fuel_ratio)
            }
        };

        let model = CylinderModel {
            geometry,
            valves,
            combustion,
            fuel_lhv,
            air_fuel_ratio,
            rings: self.piston_rings,
            ..CylinderModel::default()
        };

        // Firing order reconstruction
        let n = self.firing.sequence.len().max(1);
        let interval = crate::physics::cylinder::CYCLE_ANGLE / n as f64;
        let banks_map = &self.firing.banks;
        let mut cylinders: Vec<CylinderIndex> = self
            .firing
            .sequence
            .iter()
            .enumerate()
            .map(|(slot, &number)| {
                let bank = if slot < banks_map.len() {
                    banks_map[slot]
                } else {
                    0
                };
                CylinderIndex {
                    number,
                    bank,
                    firing_offset: interval * slot as f64,
                }
            })
            .collect();
        cylinders.sort_by_key(|c| c.number);
        let firing = FiringOrder {
            cylinders,
            interval,
            sequence: self.firing.sequence.clone(),
        };

        let primaries: Vec<PipeSection> = self
            .exhaust
            .primaries
            .iter()
            .map(PipeConfig::to_section)
            .collect();
        let collector = Collector::from_diameter(
            self.exhaust.collector.inlets,
            self.exhaust.collector.outlet_diameter,
            self.exhaust.collector.taper_length,
        );
        let crossover = match &self.exhaust.crossover {
            CrossoverConfig::None => Crossover::None,
            CrossoverConfig::XPipe {
                position,
                window_area,
                after_silencers,
            } => Crossover::XPipe {
                position: *position,
                window_area: *window_area,
                after_silencers: *after_silencers,
            },
            CrossoverConfig::HPipe {
                position,
                diameter,
                after_silencers,
            } => Crossover::HPipe {
                position: *position,
                area: PI * (diameter * 0.5).powi(2),
                after_silencers: *after_silencers,
            },
            CrossoverConfig::Balance180 => Crossover::Balance180,
        };
        let silencers: Vec<Silencer> = self
            .exhaust
            .silencers
            .iter()
            .map(|s| match s {
                SilencerConfig::Straight => Silencer::Straight,
                // Checked by `ExhaustConfig::check`.
                SilencerConfig::Pipe { .. } => Silencer::Pipe(
                    s.pipe(self.exhaust.tailpipe.temperature)
                        .expect("a pipe")
                        .unwrap_or_else(|why| panic!("invalid pipe: {why}")),
                ),
                SilencerConfig::SharedMuffler {
                    volume,
                    length,
                    outlets,
                    inlet,
                    outlet,
                    ..
                } => Silencer::SharedMuffler(Muffler {
                    volume: *volume,
                    length: *length,
                    outlets: *outlets,
                    inlet: inlet.to_tube(),
                    outlet: outlet.to_tube(),
                }),
                SilencerConfig::Catalyst {
                    length,
                    diameter,
                    cells_per_square_inch,
                    open_area_ratio,
                    ..
                } => Silencer::Catalyst {
                    length: *length,
                    area: PI * (diameter * 0.5).powi(2),
                    cells_per_square_inch: *cells_per_square_inch,
                    open_area_ratio: *open_area_ratio,
                },
                SilencerConfig::Helmholtz {
                    chamber_volume,
                    neck_diameter,
                    neck_length,
                    q,
                    resonant_mix,
                    ..
                } => Silencer::Helmholtz(MufflerGeometry {
                    chamber_volume: *chamber_volume,
                    neck_area: PI * (neck_diameter * 0.5).powi(2),
                    neck_length: *neck_length,
                    q: *q,
                    resonant_mix: *resonant_mix,
                }),
                SilencerConfig::ExpansionChamber {
                    length,
                    area_ratio,
                    stages,
                    ..
                } => Silencer::ExpansionChamber {
                    length: *length,
                    area_ratio: *area_ratio,
                    stages: *stages,
                },
                SilencerConfig::Absorptive {
                    length,
                    diameter,
                    packing_thickness,
                    packing_absorption,
                    ..
                } => Silencer::Absorptive {
                    length: *length,
                    area: PI * (diameter * 0.5).powi(2),
                    packing_thickness: *packing_thickness,
                    packing_absorption: *packing_absorption,
                },
                SilencerConfig::QuarterWaveStub {
                    length, diameter, ..
                } => Silencer::QuarterWaveStub {
                    length: *length,
                    area: PI * (diameter * 0.5).powi(2),
                },
            })
            .collect();

        let tailpipe = self.exhaust.tailpipe.to_section();

        let turbine = self.exhaust.turbine.as_ref().map(|t| TurbineGeometry {
            housing_ar: t.housing_ar,
            blade_count: t.blade_count,
            scrolls: if t.twin_scroll {
                TurbineScrolls::Twin
            } else {
                TurbineScrolls::Single
            },
        });

        // Checked by `ExhaustConfig::check`.
        let wall = |thickness, material| {
            Wall::from_file_fields(thickness, material).unwrap_or_else(|why| panic!("{why}"))
        };
        let shells = Shells {
            collector: wall(
                self.exhaust.collector.wall_thickness,
                self.exhaust.collector.wall_material.as_deref(),
            ),
            silencers: self
                .exhaust
                .silencers
                .iter()
                .map(|s| {
                    let (thickness, material) = s.wall_fields();
                    wall(thickness, material)
                })
                .collect(),
        };

        let mut exhaust = ExhaustSystem {
            shells,
            primaries,
            collector,
            secondary: self
                .exhaust
                .secondary
                .iter()
                .map(PipeConfig::to_section)
                .collect(),
            crossover,
            silencers,
            tailpipe,
            tailpipe_flanged: self.exhaust.tailpipe_flanged,
            cutout_fitted: self.exhaust.cutout_fitted,
            turbine,
        };

        if let Some(mode) = &self.exhaust.mode {
            match mode.as_str() {
                "open_headers" => exhaust = exhaust.into_open_headers(),
                "straight_pipe" => exhaust = exhaust.into_straight_pipe(),
                _ => {}
            }
        }

        let runners: Vec<PipeSection> = self
            .intake
            .runners
            .iter()
            .map(PipeConfig::to_section)
            .collect();
        let throttle = match self.intake.throttle {
            ThrottleConfig::Single { bore } => ThrottleLayout::Single { bore },
            ThrottleConfig::IndividualBodies { bore } => ThrottleLayout::IndividualBodies { bore },
        };
        let airbox = self.intake.airbox.as_ref().map(PipeConfig::to_section);
        let snorkel = self.intake.snorkel.as_ref().map(PipeConfig::to_section);
        let filter_box = self.intake.filter_box.as_ref().map(PipeConfig::to_section);
        let tube = self.intake.tube.as_ref().map(PipeConfig::to_section);

        let intake = IntakeSystem {
            runners,
            plenum_volume: self.intake.plenum_volume,
            throttle,
            airbox,
            snorkel,
            filter_box,
            tube,
            trumpet_flanged: self.intake.trumpet_flanged,
        };

        let (induction, forced_induction) = match &self.induction {
            InductionConfig::NaturallyAspirated => (Induction::NaturallyAspirated, Vec::new()),
            InductionConfig::Turbocharged {
                level,
                blow_off,
                wastegate,
                hardware,
                ..
            } => {
                let induction = Induction::Turbocharged {
                    voice: TurboVoicing { level: *level },
                    blow_off: blow_off.as_ref().map(|b| BlowOffVoicing {
                        center_hz: b.center_hz,
                        level: b.level,
                    }),
                    wastegate: wastegate.as_ref().map(|w| WastegateVoicing {
                        flutter_hz: w.flutter_hz,
                        rattle_hz: w.rattle_hz,
                        level: w.level,
                    }),
                };
                let forced_induction = match hardware {
                    Some(hardware) => {
                        // `from_toml` has refused an unknown word already.
                        let (spec, second_bank) =
                            hardware.to_spec().unwrap_or_else(|why| panic!("{why}"));
                        if second_bank {
                            vec![(spec, vec![0], false), (spec, vec![1], false)]
                        } else {
                            vec![(spec, vec![0], false)]
                        }
                    }
                    None => Vec::new(),
                };
                (induction, forced_induction)
            }
            InductionConfig::RootsSupercharged {
                belt_ratio,
                lobes,
                level,
            } => (
                Induction::RootsSupercharged {
                    voice: RootsVoicing {
                        belt_ratio: *belt_ratio,
                        lobes: *lobes,
                        level: *level,
                    },
                },
                Vec::new(),
            ),
            InductionConfig::CentrifugalSupercharged {
                gear_ratio,
                order,
                level,
                blow_off,
            } => (
                Induction::CentrifugalSupercharged {
                    voice: CentrifugalVoicing {
                        gear_ratio: *gear_ratio,
                        order: *order,
                        level: *level,
                    },
                    blow_off: blow_off.as_ref().map(|b| BlowOffVoicing {
                        center_hz: b.center_hz,
                        level: b.level,
                    }),
                },
                Vec::new(),
            ),
        };

        let mechanical = MechanicalSpec {
            intake_valve: self
                .mechanical
                .intake_valve
                .as_ref()
                .map(ValveVoiceConfig::to_spec),
            exhaust_valve: self
                .mechanical
                .exhaust_valve
                .as_ref()
                .map(ValveVoiceConfig::to_spec),
            piston_slap: self
                .mechanical
                .piston_slap
                .as_ref()
                .map(ImpulsiveConfig::to_spec),
            injector: self
                .mechanical
                .injector
                .as_ref()
                .map(ImpulsiveConfig::to_spec),
            timing_chain: self
                .mechanical
                .timing_chain
                .as_ref()
                .map(ImpulsiveConfig::to_spec),
            gear_whine: self
                .mechanical
                .gear_whine
                .as_ref()
                .map(ImpulsiveConfig::to_spec),
            accessory: self
                .mechanical
                .accessory
                .as_ref()
                .map(ImpulsiveConfig::to_spec),
            float_rpm: None,
        };

        let aperture_positions = AperturePositions {
            tailpipes: self.acoustics.tailpipes.clone(),
            intake: self.acoustics.intake,
            block: self.acoustics.block,
            body: self.body,
        };

        EnginePreset {
            name,
            note,
            model,
            firing,
            induction,
            forced_induction,
            mechanical,
            exhaust,
            intake,
            block_mass: self.block.mass,
            bore_spacing: self.block.bore_spacing,
            redline: self.block.redline,
            float_rpm: self
                .cylinder
                .float_rpm
                .or(self.block.float_rpm)
                .or(self.mechanical.float_rpm)
                .unwrap_or_else(|| default_float_rpm(self.block.redline)),
            idle: self.block.idle,
            idle_governor: self.block.governor.to_governor(),
            cam_phasing: self.cylinder.cam_phasing.clone(),
            cam_switch: self.cylinder.cam_switch.clone(),
            inertia: self.block.inertia,
            load: (self.block.load[0], self.block.load[1], self.block.load[2]),
            aperture_positions,
            listening: self.listening.clone(),
            sources: self.sources.clone(),
            anti_lag: self.block.anti_lag,
            limiter_mode: self.block.limiter_mode,
            limiter_cut: self.block.limiter_cut,
            rotary: self.block.rotary,
            gearbox: self.driveline.gearbox.clone(),
            road_load: self.driveline.road_load,
            clutch: self.driveline.clutch,
        }
    }
}

/// Refuses a file whose pipes cannot be built: makes the layouts of its intake
/// and of its exhaust, and checks them, at the default air and grid. The
/// exhaust with its cutout open only lacks silencers, so it is not made.
fn check_pipes(preset: &EnginePreset) -> Result<(), ConfigError> {
    let firing = &preset.firing;
    let banks = firing.banks();
    let positions = firing.positions();
    let grid = Grid::default();
    let (layout, table) =
        gas_exhaust::layout::layout(&preset.exhaust, &banks, &positions, grid, false);
    layout
        .check(firing.len())
        .map_err(|why| exhaust_refusal(&why, &table))?;
    let air = Environment::default();
    let ambient = Ambient {
        pressure: air.pressure,
        temperature: air.temperature,
    };
    let (layout, _) = gas_intake::layout::layout(
        &preset.intake,
        firing,
        preset.bore_spacing,
        ambient,
        grid,
        !preset.forced_induction.is_empty(),
    );
    layout
        .check(firing.len())
        .map_err(|why| ConfigError::at(KeyPath::root().key("intake"), format!("intake {why}")))
}

/// The exhaust's layout numbers its parts; this says which piece of the file
/// the refused one is in.
fn exhaust_refusal(why: &str, table: &gas_exhaust::layout::Table) -> ConfigError {
    let shell = why
        .split_once(':')
        .and_then(|(part, _)| table.rows.get(part.parse::<usize>().ok()?)?.shell);
    let exhaust = KeyPath::root().key("exhaust");
    let (piece, at) = match shell.map(|shell| shell.part) {
        Some(Part::Header) => ("exhaust.primaries".to_string(), exhaust.key("primaries")),
        // The collector's taper and the turbine's throat both narrow to what
        // the file gives as the outlet.
        Some(Part::Collector) if why.contains("area at b") => (
            "exhaust.collector.outlet_diameter".to_string(),
            exhaust.key("collector").key("outlet_diameter"),
        ),
        Some(Part::Collector) => ("exhaust.collector".to_string(), exhaust.key("collector")),
        // The layout has lost which of the file's pipes and cans these are.
        Some(Part::Pipe) => ("exhaust pipe".to_string(), exhaust),
        Some(Part::Catalyst) => ("exhaust catalyst".to_string(), exhaust),
        Some(Part::Silencer(i)) => (
            format!("exhaust.silencers[{}]", i + 1),
            exhaust.key("silencers").index(i),
        ),
        Some(Part::Tail) => ("exhaust.tailpipe".to_string(), exhaust.key("tailpipe")),
        None => ("exhaust".to_string(), exhaust),
    };
    ConfigError::at(at, format!("{piece}: part {why}"))
}

/// Why a file was refused, and where in it, when that is known.
#[derive(Debug, Clone, PartialEq)]
pub struct ConfigError {
    pub path: Option<KeyPath>,
    pub message: String,
}

impl std::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for ConfigError {}

impl ConfigError {
    fn at(path: KeyPath, message: String) -> Self {
        Self {
            path: Some(path),
            message,
        }
    }
}

/// The cam table a refusal from reading the file is about, which its words
/// name: the cam types check themselves as they are read.
fn cam_table(why: &str) -> Option<KeyPath> {
    ["cam_phasing", "cam_switch"]
        .into_iter()
        .find(|table| why.contains(&format!("{table}:")))
        .map(|table| KeyPath::root().key("cylinder").key(table))
}

/// A refusal before it is put as either of the two public errors.
enum Refusal {
    /// From reading the TOML itself, passed on as it came.
    Toml(toml::de::Error),
    /// From a check of what was read.
    Checked(ConfigError),
}

impl From<toml::de::Error> for Refusal {
    fn from(why: toml::de::Error) -> Self {
        Self::Toml(why)
    }
}

impl From<ConfigError> for Refusal {
    fn from(why: ConfigError) -> Self {
        Self::Checked(why)
    }
}

impl EnginePreset {
    /// [`Self::from_toml`], saying where the file was refused.
    pub fn from_toml_checked(s: &str) -> Result<Self, ConfigError> {
        Self::read_toml(s).map_err(|refusal| match refusal {
            Refusal::Toml(why) => ConfigError {
                path: cam_table(why.message()),
                message: why.to_string(),
            },
            Refusal::Checked(why) => why,
        })
    }

    /// Deserializes an [`EnginePreset`] from a TOML string.
    pub fn from_toml(s: &str) -> Result<Self, toml::de::Error> {
        Self::read_toml(s).map_err(|refusal| match refusal {
            Refusal::Toml(why) => why,
            Refusal::Checked(why) => serde::de::Error::custom(why.message),
        })
    }

    fn read_toml(s: &str) -> Result<Self, Refusal> {
        let config: EngineConfig = toml::from_str(s)?;
        config.exhaust.check()?;
        config.intake.check()?;
        for (name, ov) in &config.sources {
            ov.validate(name)
                .map_err(|why| ConfigError::at(KeyPath::root().key("sources").key(name), why))?;
        }
        if config.intake.filter_box.is_some() != config.intake.tube.is_some() {
            return Err(ConfigError::at(
                KeyPath::root().key("intake"),
                "[intake.filter_box] and [intake.tube] go together: fit both or neither"
                    .to_string(),
            )
            .into());
        }
        if let InductionConfig::Turbocharged {
            hardware: Some(hardware),
            ..
        } = &config.induction
        {
            hardware.to_spec()?;
        }
        let preset = config.to_preset();
        if preset.firing.is_empty() {
            return Err(ConfigError::at(
                KeyPath::root().key("firing").key("sequence"),
                "firing.sequence is empty".to_string(),
            )
            .into());
        }
        check_pipes(&preset)?;
        if let Some(cam) = &preset.cam_phasing {
            let valves = preset.model.valves;
            let centres = [valves.intake_centreline(), valves.exhaust_centreline()];
            // Room for the rounding of the file's degrees through radians.
            let outside = |x: f64, [low, high]: [f64; 2]| x < low - 1e-8 || x > high + 1e-8;
            if centres
                .iter()
                .zip(cam.ranges())
                .any(|(&x, r)| outside(x, r))
            {
                return Err(ConfigError::at(
                    KeyPath::root().key("cylinder").key("cam_phasing"),
                    "cam_phasing: the opening angles put a cam outside its range".to_string(),
                )
                .into());
            }
        }
        if let Some(switch) = &preset.cam_switch {
            switch.check(preset.model.valves).map_err(|why| {
                ConfigError::at(KeyPath::root().key("cylinder").key("cam_switch"), why)
            })?;
        }
        Ok(preset)
    }

    /// Serializes this [`EnginePreset`] into a formatted TOML string.
    pub fn to_toml(&self) -> Result<String, toml::ser::Error> {
        let config = EngineConfig::from_preset(self);
        toml::to_string_pretty(&config)
    }

    /// Reads and parses an engine preset from a TOML file.
    ///
    /// A `[sources.<name>]` the engine does not have is an error.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, Box<dyn std::error::Error>> {
        let path = path.as_ref();
        let preset = Self::read_file(path)?;
        preset
            .check_source_names()
            .map_err(|why| format!("{}: {why}", path.display()))?;
        Ok(preset)
    }

    /// [`Self::from_file`] without the check of the source names, for the
    /// catalogue: it would answer a wrong name with the built-in engine, so
    /// live play checks the names itself.
    pub(crate) fn read_file(path: impl AsRef<Path>) -> Result<Self, Box<dyn std::error::Error>> {
        let path_ref = path.as_ref();
        let content = match fs::read_to_string(path_ref) {
            Ok(c) => c,
            Err(e) => {
                if path_ref.is_relative() {
                    if let Ok(manifest) = std::env::var("CARGO_MANIFEST_DIR") {
                        let full = Path::new(&manifest).join(path_ref);
                        // A file that is there but unreadable is not reported
                        // as missing because the other place lacks it.
                        fs::read_to_string(full).map_err(|other| {
                            if other.kind() == std::io::ErrorKind::NotFound {
                                e
                            } else {
                                other
                            }
                        })?
                    } else {
                        return Err(Box::new(e));
                    }
                } else {
                    return Err(Box::new(e));
                }
            }
        };
        Ok(Self::from_toml(&content)?)
    }

    /// Saves this engine preset to a TOML file.
    pub fn to_file(&self, path: impl AsRef<Path>) -> Result<(), Box<dyn std::error::Error>> {
        let s = self.to_toml()?;
        fs::write(path, s)?;
        Ok(())
    }
}

#[cfg(test)]
mod refusal_tests;
#[cfg(test)]
mod tests;
