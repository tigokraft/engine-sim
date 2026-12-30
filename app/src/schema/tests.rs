//! The field table against the simulator's types. A new field or variant of
//! an engine file stops this compiling, or fails it, until the table has it.

use std::collections::{BTreeMap, BTreeSet};

use rust_engine_sim::audio::car_body::CarBody;
use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
use rust_engine_sim::audio::SourceOverride;
use rust_engine_sim::bench::config::*;
use rust_engine_sim::bench::path::Seg;
use rust_engine_sim::physics::cam::{CamPhasing, CamSwitch};
use rust_engine_sim::physics::control::{LimiterCut, LimiterMode};
use rust_engine_sim::physics::gas_engine::cylinder::rings::PistonRings;
use rust_engine_sim::physics::vehicle::{Clutch, Gear, Gearbox, RoadLoad};
use toml::Value;

use super::*;

const PHASING: &str = "intake_range_deg = [70.0, 130.0]
exhaust_range_deg = [80.0, 130.0]
slew_deg_per_s = 200.0
rpm = [1000.0, 2000.0]
load = [0.5, 0.7]
intake_deg = [[100.0, 100.0], [100.0, 100.0]]
exhaust_deg = [[100.0, 100.0], [100.0, 100.0]]
";

const SWITCH: &str = "engage_rpm = 6000.0
release_rpm = 5500.0
[intake_high]
open_deg = 700.0
duration_deg = 280.0
lift = 0.012
[exhaust_high]
open_deg = 470.0
duration_deg = 270.0
lift = 0.011
";

fn pipe() -> PipeConfig {
    PipeConfig {
        length: Some(0.5),
        diameter: Some(0.05),
        temperature: 800.0,
        sections: vec![
            SectionConfig::Straight {
                length: 0.1,
                diameter: 0.05,
            },
            SectionConfig::Cone {
                length: 0.1,
                diameter_in: 0.05,
                diameter_out: 0.06,
            },
            SectionConfig::Bend {
                diameter: 0.05,
                radius: 0.07,
                angle_deg: 90.0,
                plane_deg: Some(0.0),
            },
        ],
        wall_thickness: Some(0.0015),
        wall_material: Some("mild_steel".to_string()),
    }
}

fn tube() -> MufflerTubeConfig {
    MufflerTubeConfig {
        length: 0.3,
        diameter: 0.05,
        packing_thickness: 0.02,
    }
}

fn silencers() -> Vec<SilencerConfig> {
    let wall = || (Some(0.0015), Some("mild_steel".to_string()));
    let (t, m) = wall();
    let mut all = vec![
        SilencerConfig::Straight,
        SilencerConfig::Pipe {
            sections: pipe().sections,
            wall_thickness: t,
            wall_material: m,
        },
    ];
    let (t, m) = wall();
    all.push(SilencerConfig::Helmholtz {
        chamber_volume: 0.005,
        neck_diameter: 0.05,
        neck_length: 0.1,
        q: 3.0,
        resonant_mix: 0.5,
        wall_thickness: t,
        wall_material: m,
    });
    let (t, m) = wall();
    all.push(SilencerConfig::ExpansionChamber {
        length: 0.4,
        area_ratio: 4.0,
        stages: 2,
        wall_thickness: t,
        wall_material: m,
    });
    let (t, m) = wall();
    all.push(SilencerConfig::Absorptive {
        length: 0.4,
        diameter: 0.06,
        packing_thickness: 0.05,
        packing_absorption: 0.6,
        wall_thickness: t,
        wall_material: m,
    });
    let (t, m) = wall();
    all.push(SilencerConfig::QuarterWaveStub {
        length: 0.3,
        diameter: 0.05,
        wall_thickness: t,
        wall_material: m,
    });
    let (t, m) = wall();
    all.push(SilencerConfig::Catalyst {
        length: 0.1,
        diameter: 0.1,
        cells_per_square_inch: 400.0,
        open_area_ratio: 0.8,
        wall_thickness: t,
        wall_material: m,
    });
    let (t, m) = wall();
    all.push(SilencerConfig::SharedMuffler {
        volume: 0.03,
        length: 0.6,
        outlets: 2,
        inlet: tube(),
        outlet: tube(),
        wall_thickness: t,
        wall_material: m,
    });
    // A new kind of silencer stops this compiling: add it above.
    for one in &all {
        match one {
            SilencerConfig::Straight
            | SilencerConfig::Pipe { .. }
            | SilencerConfig::Helmholtz { .. }
            | SilencerConfig::ExpansionChamber { .. }
            | SilencerConfig::Absorptive { .. }
            | SilencerConfig::QuarterWaveStub { .. }
            | SilencerConfig::Catalyst { .. }
            | SilencerConfig::SharedMuffler { .. } => {}
        }
    }
    all
}

fn hardware() -> ForcedInductionHardwareConfig {
    ForcedInductionHardwareConfig {
        frame: "Small".to_string(),
        inertia: 3e-5,
        mechanical_efficiency: 0.97,
        bearing: "BallBearing".to_string(),
        charge_pipe_volume: 0.0015,
        second_bank: true,
        wastegate: Some(WastegateHardwareConfig {
            fitment: "Internal".to_string(),
            max_flow_area: 3.5e-4,
            spring_preload: 5e4,
            opening_span: 1.8e4,
            boost_controller: Some(BoostControllerConfig {
                target_pressure_ratio: 1.6,
                gain: 2e4,
                authority: 3.5e4,
                actuator_lag: 0.15,
            }),
        }),
        blow_off: Some(BlowOffHardwareConfig {
            fitment: "Atmospheric".to_string(),
            max_flow_area: 3e-4,
            spring_preload: 8e3,
            opening_span: 1.5e4,
        }),
    }
}

fn inductions() -> Vec<InductionConfig> {
    let blow_off = || {
        Some(BlowOffConfig {
            center_hz: 2800.0,
            level: 0.05,
        })
    };
    let all = vec![
        InductionConfig::NaturallyAspirated,
        InductionConfig::Turbocharged {
            level: 0.03,
            blow_off: blow_off(),
            wastegate: Some(WastegateConfig {
                flutter_hz: 30.0,
                rattle_hz: 900.0,
                level: 0.1,
            }),
            hardware: Some(Box::new(hardware())),
        },
        InductionConfig::RootsSupercharged {
            belt_ratio: 2.0,
            lobes: 4,
            level: 0.1,
        },
        InductionConfig::CentrifugalSupercharged {
            gear_ratio: 9.0,
            order: 12.0,
            level: 0.1,
            blow_off: blow_off(),
        },
    ];
    for one in &all {
        match one {
            InductionConfig::NaturallyAspirated
            | InductionConfig::Turbocharged { .. }
            | InductionConfig::RootsSupercharged { .. }
            | InductionConfig::CentrifugalSupercharged { .. } => {}
        }
    }
    all
}

fn combustions() -> Vec<CombustionConfig> {
    let all = vec![
        CombustionConfig::Spark {
            spark_angle_deg: 340.0,
            duration_deg: 50.0,
            efficiency_parameter: 5.0,
            form_factor: 2.0,
            combustion_efficiency: 0.97,
            fuel_lhv: 4.4e7,
            air_fuel_ratio: 14.7,
        },
        CombustionConfig::Compression {
            injection_angle_deg: 350.0,
            injection_duration_deg: 20.0,
            premixed_duration_deg: 7.0,
            diffusion_duration_deg: 60.0,
            premixed_form_factor: 3.0,
            diffusion_form_factor: 1.0,
            efficiency_parameter: 5.0,
            combustion_efficiency: 0.98,
            fuel_lhv: 4.2e7,
            air_fuel_ratio: 22.0,
        },
        CombustionConfig::TwoPlug {
            leading_spark_angle_deg: 340.0,
            leading_duration_deg: 50.0,
            leading_efficiency_parameter: 5.0,
            leading_form_factor: 2.0,
            leading_combustion_efficiency: 0.9,
            trailing_delay_deg: 10.0,
            trailing_duration_deg: 50.0,
            trailing_efficiency_parameter: 5.0,
            trailing_form_factor: 2.0,
            trailing_combustion_efficiency: 0.9,
            trailing_share: 0.3,
            fuel_lhv: 4.4e7,
            air_fuel_ratio: 14.7,
        },
    ];
    for one in &all {
        match one {
            CombustionConfig::Spark { .. }
            | CombustionConfig::Compression { .. }
            | CombustionConfig::TwoPlug { .. } => {}
        }
    }
    all
}

fn crossovers() -> Vec<CrossoverConfig> {
    let all = vec![
        CrossoverConfig::XPipe {
            position: 0.5,
            window_area: Some(0.002),
            after_silencers: 1,
        },
        CrossoverConfig::None,
        CrossoverConfig::HPipe {
            position: 0.5,
            diameter: 0.05,
            after_silencers: 1,
        },
        CrossoverConfig::Balance180,
    ];
    for one in &all {
        match one {
            CrossoverConfig::None
            | CrossoverConfig::XPipe { .. }
            | CrossoverConfig::HPipe { .. }
            | CrossoverConfig::Balance180 => {}
        }
    }
    all
}

fn throttles() -> Vec<ThrottleConfig> {
    let all = vec![
        ThrottleConfig::Single { bore: 0.07 },
        ThrottleConfig::IndividualBodies { bore: 0.047 },
    ];
    for one in &all {
        match one {
            ThrottleConfig::Single { .. } | ThrottleConfig::IndividualBodies { .. } => {}
        }
    }
    all
}

/// A file with everything an engine may have. No `..` here, so that a new
/// field stops this compiling.
fn everything() -> EngineConfig {
    let impulsive = || {
        Some(ImpulsiveConfig {
            timing: "crank_order".to_string(),
            order: 19.0,
            level: 0.3,
        })
    };
    let voice = || {
        Some(ValveVoiceConfig {
            timing: "per_cylinder".to_string(),
            order: 1.0,
        })
    };
    EngineConfig {
        identity: IdentityConfig {
            name: "All".to_string(),
            note: "all of it".to_string(),
        },
        block: BlockConfig {
            mass: 200.0,
            bore_spacing: 0.1,
            inertia: 0.3,
            redline: 8000.0,
            idle: 800.0,
            load: [5.0, 0.01, 0.0001],
            anti_lag: true,
            limiter_mode: LimiterMode::SoftCut,
            limiter_cut: LimiterCut::Fuel,
            rotary: true,
            float_rpm: Some(9000.0),
            governor: IdleGovernorConfig {
                actuator_lag: 0.2,
                authority: 0.9,
            },
        },
        cylinder: CylinderConfig {
            bore: 0.09,
            stroke: 0.08,
            rod_length: 0.14,
            compression_ratio: 11.0,
            intake_open_deg: 700.0,
            intake_duration_deg: 260.0,
            intake_lift: 0.011,
            intake_diameter: 0.035,
            intake_valves: 2,
            intake_discharge_coeff: 0.65,
            exhaust_open_deg: 480.0,
            exhaust_duration_deg: 260.0,
            exhaust_lift: 0.011,
            exhaust_diameter: 0.03,
            exhaust_valves: 2,
            exhaust_discharge_coeff: 0.6,
            reciprocating_mass: Some(0.6),
            float_rpm: Some(9000.0),
            cam_aggressiveness: 0.4,
            port_ramp_fraction: Some(0.3),
            cam_phasing: Some(toml::from_str::<CamPhasing>(PHASING).expect("phasing")),
            cam_switch: Some(toml::from_str::<CamSwitch>(SWITCH).expect("a switch")),
        },
        piston_rings: Some(PistonRings {
            top_land_height: 0.005,
            land_clearance: 0.00025,
            top_gap: 0.0003,
            second_gap: 0.0005,
            second_land_height: 0.004,
            groove_volume: 2e-7,
            gap_discharge_coefficient: 0.65,
        }),
        combustion: combustions().remove(0),
        firing: FiringConfig {
            sequence: vec![1, 2],
            banks: vec![0, 1],
        },
        exhaust: ExhaustConfig {
            primaries: vec![pipe()],
            collector: CollectorConfig {
                inlets: 4,
                outlet_diameter: 0.06,
                taper_length: 0.1,
                wall_thickness: Some(0.0015),
                wall_material: Some("mild_steel".to_string()),
            },
            secondary: vec![pipe()],
            crossover: crossovers().remove(0),
            silencers: silencers(),
            tailpipe: pipe(),
            tailpipe_flanged: true,
            cutout_fitted: true,
            mode: Some("muffled".to_string()),
            turbine: Some(TurbineConfig {
                housing_ar: 0.8,
                blade_count: 11,
                twin_scroll: true,
            }),
        },
        intake: IntakeConfig {
            runners: vec![pipe()],
            plenum_volume: 0.005,
            throttle: throttles().remove(0),
            airbox: Some(pipe()),
            snorkel: Some(pipe()),
            filter_box: Some(pipe()),
            tube: Some(pipe()),
            trumpet_flanged: true,
        },
        induction: inductions().remove(1),
        mechanical: MechanicalConfig {
            float_rpm: Some(9000.0),
            intake_valve: voice(),
            exhaust_valve: voice(),
            piston_slap: impulsive(),
            injector: impulsive(),
            timing_chain: impulsive(),
            gear_whine: impulsive(),
            accessory: impulsive(),
        },
        acoustics: AperturesConfig {
            tailpipes: vec![[0.4, -2.3, 0.35]],
            intake: [0.0, 1.9, 0.65],
            block: [0.0, 1.45, 0.45],
        },
        body: Some(CarBody::default()),
        driveline: DrivelineConfig {
            gearbox: Gearbox {
                ratios: vec![3.0, 2.0],
                final_drive: 3.5,
                gear: Gear::Engaged(1),
            },
            road_load: RoadLoad::generic_road_car(),
            clutch: Clutch::generic_road_car(),
        },
        listening: Listening {
            position: ListeningPosition::Chase,
            environment: AcousticEnvironment::load("garage").expect("a garage"),
        },
        sources: BTreeMap::from([(
            "block".to_string(),
            SourceOverride {
                position: Some([0.0; 3]),
                facing: Some([1.0, 0.0, 0.0]),
                area: Some(0.01),
            },
        )]),
    }
}

/// One file for every variant of every choice.
fn files() -> Vec<EngineConfig> {
    let mut files = vec![everything()];
    let mut with = |change: &dyn Fn(&mut EngineConfig)| {
        let mut file = everything();
        change(&mut file);
        files.push(file);
    };
    for c in combustions() {
        with(&|f| f.combustion = c.clone());
    }
    for c in inductions() {
        with(&|f| f.induction = c.clone());
    }
    for c in crossovers() {
        with(&|f| f.exhaust.crossover = c.clone());
    }
    for c in throttles() {
        with(&|f| f.intake.throttle = c.clone());
    }
    files
}

fn excepted(pattern: &str) -> bool {
    EXCEPTIONS
        .iter()
        .any(|e| pattern == *e || pattern.starts_with(&format!("{e}.")))
}

/// Notes every value and list under `value`, and fails on one with no entry.
fn walk(value: &Value, path: &Path, sibling: Option<&toml::Table>, seen: &mut BTreeSet<String>) {
    let pattern = path.pattern();
    if excepted(&pattern) {
        return;
    }
    if let Value::Table(table) = value {
        for (key, inner) in table {
            walk(inner, &path.key(key), Some(table), seen);
        }
        return;
    }
    let found = field(path, |key| sibling?.get(key)?.as_str().map(str::to_string));
    assert!(found.is_some(), "no entry for {pattern} at {path}");
    seen.insert(pattern);
    if let Value::Array(list) = value {
        for (i, inner) in list.iter().enumerate() {
            walk(inner, &path.index(i), sibling, seen);
        }
    }
}

#[test]
#[ignore = "piece: fields"]
fn the_table_and_the_files_types_name_the_same_keys() {
    // The environment's loaded file has optional parts of its own.
    let mut filled = everything();
    filled.listening = Listening::default();
    let debug = format!("{filled:?}");
    assert!(
        !debug.contains(": None") && !debug.contains(": []"),
        "an optional part is empty: {debug}"
    );
    let mut seen = BTreeSet::new();
    for file in files() {
        let value = Value::try_from(&file).expect("it serializes");
        walk(&value, &Path::root(), None, &mut seen);
    }
    for entry in FIELDS {
        assert!(
            entry.kind == Kind::Table || seen.contains(entry.pattern),
            "{} is in no engine file",
            entry.pattern
        );
    }
}

/// The keys a type that refuses unknown ones says it knows.
fn known_keys(error: &str) -> Vec<String> {
    let listed = &error[error.find("expected").expect("a list of keys")..];
    listed
        .split('`')
        .skip(1)
        .step_by(2)
        .map(str::to_string)
        .collect()
}

#[test]
#[ignore = "piece: fields"]
fn every_key_the_cam_tables_accept_has_an_entry() {
    let refusal = |text: &str, switch: bool| {
        if switch {
            toml::from_str::<CamSwitch>(text)
                .expect_err("bogus")
                .to_string()
        } else {
            toml::from_str::<CamPhasing>(text)
                .expect_err("bogus")
                .to_string()
        }
    };
    let lobe = format!(
        "{}bogus = 1\n",
        SWITCH.split("[exhaust_high]").next().expect("a lobe")
    );
    for (table, keys, count) in [
        (
            "cylinder.cam_phasing",
            known_keys(&refusal("bogus = 1", false)),
            7,
        ),
        (
            "cylinder.cam_switch",
            known_keys(&refusal("bogus = 1", true)),
            4,
        ),
        (
            "cylinder.cam_switch.intake_high",
            known_keys(&refusal(&lobe, true)),
            3,
        ),
    ] {
        assert_eq!(keys.len(), count, "{table}: {keys:?}");
        for key in keys {
            let pattern = format!("{table}.{key}");
            assert!(
                excepted(&pattern) || FIELDS.iter().any(|f| f.pattern == pattern),
                "no entry for {pattern}"
            );
        }
    }
}

fn entry(pattern: &str) -> &'static Field {
    FIELDS
        .iter()
        .find(|f| f.pattern == pattern)
        .unwrap_or_else(|| panic!("no {pattern}"))
}

#[test]
#[ignore = "piece: fields"]
fn sizes_are_shown_in_the_units_a_drawing_uses() {
    for (pattern, label, places) in [
        ("cylinder.bore", "mm", 3),
        ("exhaust.primaries[].sections[].length", "mm", 3),
        ("intake.plenum_volume", "cc", 6),
        ("induction.hardware.wastegate.max_flow_area", "mm2", 6),
        ("block.redline", "rpm", 0),
        ("cylinder.intake_open_deg", "deg", 0),
        ("driveline.road_load.drag_area", "m2", 0),
    ] {
        let unit = entry(pattern).unit;
        assert_eq!((unit.label(), unit.places()), (label, places), "{pattern}");
    }
    // And every key by its ending, a list and its elements alike. A car's own
    // places and size stay in metres.
    for field in FIELDS {
        let number = matches!(field.kind, Kind::Float | Kind::Integer | Kind::List(_));
        if !number || field.pattern.starts_with("acoustics.") || field.pattern.starts_with("body.")
        {
            continue;
        }
        let key = last_key(field.pattern);
        let ends = |words: &[&str]| words.iter().any(|word| key.ends_with(word));
        let label = if ends(&[
            "length",
            "diameter",
            "diameter_in",
            "diameter_out",
            "bore",
            "stroke",
            "lift",
            "radius",
            "thickness",
        ]) {
            "mm"
        } else if ends(&["_deg"]) {
            "deg"
        } else if ends(&["rpm"]) {
            "rpm"
        } else if ends(&["volume"]) {
            "cc"
        } else {
            continue;
        };
        assert_eq!(field.unit.label(), label, "{}", field.pattern);
    }
}

/// The key a pattern ends in, a list's elements counted as the list.
fn last_key(pattern: &str) -> &str {
    let pattern = pattern.trim_end_matches("[]");
    pattern.rsplit('.').next().unwrap_or(pattern)
}

#[test]
#[ignore = "piece: fields"]
fn every_size_is_bounded() {
    for field in FIELDS {
        let size = matches!(
            field.unit,
            Unit::Millimetre | Unit::SquareMillimetre | Unit::CubicCentimetre
        );
        let place = field.pattern.starts_with("acoustics.");
        if size && !place && field.kind == Kind::Float {
            assert_ne!(field.range, Range::Any, "{}", field.pattern);
        }
        // A cone's end diameters set a delay line's length too.
        if ["length", "diameter", "diameter_in", "diameter_out"]
            .iter()
            .any(|end| field.pattern.ends_with(end))
        {
            assert!(
                matches!(field.range, Range::UpTo(max) if max <= 100.0) || place,
                "{} can allocate without end",
                field.pattern
            );
        }
    }
    // What else sets how much the solver allocates, by name. A cap of 100 is
    // far above any of these: metres of radius or position, a count, or a
    // volume or area that sets a pipe's length.
    let mut named = BTreeMap::new();
    for field in FIELDS {
        let key = last_key(field.pattern);
        let bounded = match key {
            "radius" | "stages" | "outlets" | "chamber_volume" | "window_area" => {
                matches!(field.range, Range::UpTo(max) if max <= 100.0)
            }
            // Nothing from the start of the pipe is a place too.
            "position" => matches!(field.range, Range::ZeroUpTo(max) if max <= 100.0),
            _ => continue,
        };
        assert!(bounded, "{}: {:?}", field.pattern, field.range);
        *named.entry(key).or_insert(0) += 1;
    }
    assert_eq!(
        named.keys().copied().collect::<Vec<_>>(),
        [
            "chamber_volume",
            "outlets",
            "position",
            "radius",
            "stages",
            "window_area"
        ]
    );
}

/// `value` without what is at `path`.
fn remove(value: &mut Value, path: &[Seg]) {
    match (path, value) {
        ([Seg::Key(key)], Value::Table(table)) => {
            table.remove(key);
        }
        ([Seg::Key(key), rest @ ..], Value::Table(table)) => {
            remove(table.get_mut(key).expect("a key"), rest);
        }
        ([Seg::Index(i), rest @ ..], Value::Array(list)) => remove(&mut list[*i], rest),
        _ => panic!("no such place"),
    }
}

fn loads(file: &Value) -> Result<(), toml::de::Error> {
    let text = toml::to_string(file).expect("it serializes");
    toml::from_str::<EngineConfig>(&text).map(drop)
}

/// Takes each key under `value` out of `file` once for its entry, and holds
/// `required` against whether the file then still loads.
fn leave_out(file: &Value, value: &Value, path: &Path, seen: &mut BTreeSet<usize>) {
    if excepted(&path.pattern()) {
        return;
    }
    match value {
        Value::Table(table) => {
            // The file loads, so a key the table calls required is in it.
            let pattern = path.pattern();
            let prefix = match pattern.as_str() {
                "" => String::new(),
                table => format!("{table}."),
            };
            for entry in FIELDS {
                let Some(key) = entry.pattern.strip_prefix(&prefix) else {
                    continue;
                };
                let admitted = entry.when.is_none_or(|(tag, values)| {
                    let tag = table.get(tag).and_then(Value::as_str);
                    tag.is_some_and(|tag| values.contains(&tag))
                });
                if entry.required && !key.contains(['.', '[']) && admitted {
                    assert!(
                        table.contains_key(key),
                        "{path} has no {key}, so it is not required"
                    );
                }
            }
            for (key, inner) in table {
                let path = path.key(key);
                if !excepted(&path.pattern()) {
                    let entry = field(&path, |key| table.get(key)?.as_str().map(str::to_string))
                        .unwrap_or_else(|| panic!("no entry for {path}"));
                    let index = FIELDS
                        .iter()
                        .position(|f| f == entry)
                        .expect("in the table");
                    if seen.insert(index) {
                        let mut without = file.clone();
                        remove(&mut without, path.segments());
                        let loaded = loads(&without);
                        assert_eq!(
                            loaded.is_err(),
                            entry.required,
                            "{path} left out: {loaded:?}"
                        );
                    }
                }
                leave_out(file, inner, &path, seen);
            }
        }
        Value::Array(list) => {
            for (i, inner) in list.iter().enumerate() {
                leave_out(file, inner, &path.index(i), seen);
            }
        }
        _ => {}
    }
}

#[test]
#[ignore = "piece: fields"]
fn a_key_is_required_exactly_when_the_simulator_will_not_load_without_it() {
    let mut seen = BTreeSet::new();
    for file in files() {
        let value = Value::try_from(&file).expect("it serializes");
        loads(&value).expect("the whole file loads");
        leave_out(&value, &value, &Path::root(), &mut seen);
    }
    for (i, entry) in FIELDS.iter().enumerate() {
        assert!(
            entry.pattern.ends_with("[]") || seen.contains(&i),
            "{} was never left out",
            entry.pattern
        );
    }
}
