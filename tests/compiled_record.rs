//! The compile settings and the recorder of compiled engines.

use std::fs;

use rust_engine_sim::analysis::render::{PHYSICS_HZ, PRIME_STEPS};
use rust_engine_sim::audio::gas_path::EnginePath;
use rust_engine_sim::bench::{Driveline, EnginePreset};
use rust_engine_sim::compiled::format::{
    decode, encode, Compiled, Point, Rate, SampleType, Samples,
};
use rust_engine_sim::compiled::record::{
    compile, compile_file, header, payload_bytes, write_atomic, Capture, CaptureError,
    CompileError, Progress, SAMPLE_RATE,
};
use rust_engine_sim::compiled::settings::{presets, Settings, SettingsError};
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::engine_block::EngineBlock;
use rust_engine_sim::physics::gas_exhaust::walls::WallGroup;
use rust_engine_sim::physics::pipework::build::Grid;

const PRESET_FILE: &str = include_str!("../compile.toml");

#[test]
fn a_loop_lasts_its_seconds_and_at_least_its_cycles() {
    let settings = Settings {
        cell_length: 0.01,
        cfl: 0.8,
        settle_cycles: 20,
        settle_seconds: 0.0,
        min_cycles: 64,
        seconds: 2.0,
    };
    assert_eq!(settings.cycles(1000.0), 64);
    assert_eq!(settings.cycles(4100.0), 69);
    assert_eq!(settings.cycles(8400.0), 140);
}

#[test]
fn settling_lasts_its_seconds_and_at_least_its_cycles() {
    let settings = Settings {
        settle_cycles: 20,
        settle_seconds: 2.0,
        ..COARSE
    };
    assert_eq!(settings.settling(1000.0), 20);
    // 68.2 cycles: the last is run whole.
    assert_eq!(settings.settling(4090.0), 69);
    assert_eq!(settings.settling(8400.0), 140);
}

#[test]
fn the_presets_load_and_a_wrong_file_is_refused() {
    let all = presets(PRESET_FILE).unwrap();
    let cells: Vec<_> = all
        .iter()
        .map(|(name, s)| (name.as_str(), s.cell_length))
        .collect();
    assert_eq!(
        cells,
        [
            ("draft", 0.020),
            ("high", 0.005),
            ("reference", 0.0025),
            ("standard", 0.010),
        ]
    );
    for s in all.values() {
        assert_eq!((s.cfl, s.settle_cycles, s.settle_seconds), (0.8, 20, 2.0));
        assert_eq!((s.min_cycles, s.seconds), (64, 2.0));
    }

    let good = "[draft]\ncell_length = 0.02\ncfl = 0.8\nsettle_cycles = 20\n\
                settle_seconds = 2.0\nmin_cycles = 64\nseconds = 2.0\n";
    assert!(presets(good).is_ok());
    let refused = |from: &str, to: &str| presets(&good.replace(from, to)).unwrap_err();
    assert!(matches!(
        refused("cfl = 0.8", "cfl = 0.8\ncells = 3"),
        SettingsError::Toml(_)
    ));
    assert!(matches!(refused("cfl = 0.8\n", ""), SettingsError::Toml(_)));
    assert!(matches!(
        refused("settle_seconds = 2.0\n", ""),
        SettingsError::Toml(_)
    ));
    assert!(presets(&good.replace("settle_seconds = 2.0", "settle_seconds = 0.0")).is_ok());
    assert!(matches!(
        refused("[draft]", "[quick]"),
        SettingsError::Preset(_)
    ));
    for (from, to) in [
        ("cell_length = 0.02", "cell_length = 0.0"),
        ("cell_length = 0.02", "cell_length = -0.02"),
        ("cell_length = 0.02", "cell_length = inf"),
        ("cfl = 0.8", "cfl = 0.0"),
        ("cfl = 0.8", "cfl = 1.1"),
        ("cfl = 0.8", "cfl = nan"),
        ("min_cycles = 64", "min_cycles = 0"),
        ("\nseconds = 2.0", "\nseconds = -1.0"),
        ("\nseconds = 2.0", "\nseconds = nan"),
        ("settle_seconds = 2.0", "settle_seconds = -1.0"),
        ("settle_seconds = 2.0", "settle_seconds = nan"),
        ("settle_seconds = 2.0", "settle_seconds = inf"),
    ] {
        assert!(
            matches!(refused(from, to), SettingsError::Value(_)),
            "{to} was not refused"
        );
    }
    assert!(matches!(
        refused("settle_cycles = 20", "settle_cycles = -1"),
        SettingsError::Toml(_)
    ));
}

fn fixture(name: &str) -> EnginePreset {
    EnginePreset::from_file(format!("tests/fixtures/solver/{name}.toml")).unwrap()
}

/// Settings and a grid far too coarse to be heard, for what does not depend on
/// them.
const COARSE: Settings = Settings {
    cell_length: 0.08,
    cfl: 0.8,
    settle_cycles: 2,
    settle_seconds: 0.0,
    min_cycles: 4,
    seconds: 0.0,
};
const GRID: Grid = Grid {
    cell_length: 0.08,
    cfl: 0.8,
};

fn coarse_s65() -> Compiled {
    let preset = fixture("bmw_s65");
    compile(
        &preset,
        Environment::default(),
        &COARSE,
        4100.0,
        1.0,
        1,
        |_| {},
    )
    .unwrap()
}

/// The preset's block at `rpm` and `throttle`, primed as a render primes it.
fn primed_block(name: &str, rpm: f64, throttle: f64) -> EngineBlock {
    let preset = fixture(name);
    let dt = 1.0 / PHYSICS_HZ;
    let mut block = preset.block(Environment::default());
    block.throttle = throttle;
    let mut driveline = Driveline::new(&preset);
    driveline.rpm = rpm;
    driveline.throttle = throttle;
    for _ in 0..PRIME_STEPS {
        driveline.govern_idle(&mut block, dt);
        block.update(dt, rpm);
    }
    block
}

/// [`primed_block`] and a path on it, primed.
fn primed(name: &str, rpm: f64, throttle: f64) -> (EngineBlock, EnginePath) {
    let block = primed_block(name, rpm, throttle);
    let mut path = EnginePath::new(&block, SAMPLE_RATE as f32, GRID).unwrap();
    path.prime(rpm);
    (block, path)
}

/// Steps `path` once with the block held as it is.
fn step(path: &mut EnginePath, turned: f64) {
    let (intakes, exhausts) = path.mouths();
    path.step(turned, &mut vec![0.0; exhausts], &mut vec![0.0; intakes]);
    assert_eq!(path.failure(), None);
}

fn channel<'a>(compiled: &'a Compiled, name: &str) -> &'a Samples {
    let at = compiled.header.channels.iter().position(|c| c.name == name);
    &compiled.points[0].channels[at.unwrap_or_else(|| panic!("no channel {name}"))]
}

#[test]
fn a_coarse_s65_point_holds_the_channels_of_the_table() {
    let compiled = coarse_s65();
    let header = &compiled.header;
    let point = &compiled.points[0];

    let mut expected = Vec::new();
    let mut add = |name: String, sample: SampleType, rate: Rate| {
        expected.push((name, sample, rate));
    };
    use Rate::{Angle, Cycle, Fixed64};
    use SampleType::{F32, I16};
    for (side, mouths) in [
        ("exhaust", header.exhaust_mouths.len()),
        ("intake", header.intake_mouths.len()),
    ] {
        assert!(mouths > 0);
        for i in 0..mouths {
            add(format!("{side}{i}.volume_flow"), F32, Angle);
            for what in ["density", "sound_speed", "excess"] {
                add(format!("{side}{i}.{what}"), F32, Fixed64);
            }
        }
    }
    assert_eq!(header.cylinders, 8);
    for i in 0..8 {
        add(format!("cylinder{i}.pressure"), I16, Angle);
    }
    assert!(!header.walls.is_empty());
    for j in 0..header.walls.len() {
        add(format!("wall{j}.pressure"), F32, Angle);
        add(format!("wall{j}.sound_speed"), F32, Fixed64);
        add(format!("wall{j}.density"), F32, Fixed64);
    }
    for name in ["rpm", "throttle", "intake_chamber_pressure"] {
        add(name.to_owned(), F32, Cycle);
    }
    for i in 0..8 {
        for what in ["work", "air", "fuel", "residual", "peak_pressure", "spark"] {
            add(format!("cylinder{i}.{what}"), F32, Cycle);
        }
    }
    let found: Vec<_> = header
        .channels
        .iter()
        .map(|c| (c.name.clone(), c.sample, c.rate))
        .collect();
    assert_eq!(found, expected);

    assert_eq!(point.n, [1405; 5]);
    let samples: usize = point.n.iter().map(|&n| n as usize).sum();
    for (channel, values) in header.channels.iter().zip(&point.channels) {
        let length = match channel.rate {
            Angle => samples,
            Fixed64 => 320,
            Cycle => 5,
        };
        assert_eq!(values.len(), length, "{}", channel.name);
    }
    for j in 0..5 {
        let rpm = channel(&compiled, "rpm").value(j);
        assert!((rpm / 4100.0 - 1.0).abs() < 1e-3, "rpm {rpm}");
        assert_eq!(channel(&compiled, "throttle").value(j), 1.0);
    }
    assert_eq!((point.rpm, point.throttle), (4100.0, 1.0));

    let bytes = encode(&compiled, 1).unwrap();
    let read = decode(&bytes, |_| 1).unwrap();
    assert_eq!(read.points, compiled.points);
}

#[test]
fn a_point_is_the_recorded_samples_at_their_angles() {
    let (block, mut path) = primed("bmw_s65", 4100.0, 1.0);
    let mut capture = Capture::new(&path).unwrap();
    let start = path.crank_phase();
    let mut angle = start;
    let mut angles = Vec::new();
    let mut kept: [Vec<f64>; 3] = Default::default();
    while capture.cycles() < 3 {
        let turned = if angles.len() < 1000 {
            (1.0 - start) / 1000.0
        } else {
            1.0 / 1024.0
        };
        step(&mut path, turned);
        capture.push(&path, turned, block.throttle);
        angle += turned;
        angles.push(angle);
        let engine = path.engine().unwrap();
        kept[0].push(path.cylinder_pressures()[0]);
        kept[1].push(engine.exhaust_mouth(0).volume_flow);
        let wall = engine.wall_groups()[0]
            .taps
            .iter()
            .zip(engine.wall_pressures())
            .map(|(tap, p)| tap.weight * p)
            .sum();
        kept[2].push(wall);
    }
    let origin = capture.origin().unwrap();
    assert_eq!(origin, 1.0);
    assert_eq!(capture.angle(), angle);

    let point = capture.point(3, 4100.0, 1.0).unwrap();
    assert_eq!(point.n, [1024; 3]);
    let head = header("s65", &Environment::default(), &COARSE, SAMPLE_RATE, &path).unwrap();
    let compiled = Compiled {
        header: head,
        points: vec![point],
    };
    let names = [
        "cylinder0.pressure",
        "exhaust0.volume_flow",
        "wall0.pressure",
    ];
    for (name, kept) in names.into_iter().zip(&kept) {
        let values = channel(&compiled, name);
        let peak = kept.iter().fold(0.0_f64, |m, x| m.max(x.abs()));
        assert!(peak > 0.0, "{name} is silent");
        let within = match values {
            Samples::I16 { scale, .. } => 0.5 * scale * (1.0 + 1e-9),
            Samples::F32(_) => 1e-6 * peak,
        };
        for k in 0..values.len() {
            let target = origin + k as f64 / 1024.0;
            let at = angles.partition_point(|&a| a < target - 1e-6);
            assert!((angles[at] - target).abs() < 1e-6);
            let off = (values.value(k) - kept[at]).abs();
            assert!(off <= within, "{name} at {k}: {off} over {within}");
        }
    }
}

#[test]
fn a_knock_is_stored_in_its_cylinder_cycle_and_sample() {
    // Recorded from the start: once settled, this engine no longer knocks
    // here.
    let block = primed_block("ls7_big_cam", 2000.0, 1.0);
    let mut path = EnginePath::new(&block, SAMPLE_RATE as f32, GRID).unwrap();
    let mut capture = Capture::new(&path).unwrap();
    let turned = 2000.0 / 120.0 / f64::from(SAMPLE_RATE);
    let mut counted = path.knocks();
    let mut angle = path.crank_phase();
    let mut rises = Vec::new();
    while capture.cycles() < 6 {
        step(&mut path, turned);
        capture.push(&path, turned, block.throttle);
        angle += turned;
        let now = path.knocks();
        for (cylinder, (&was, &is)) in counted.iter().zip(&now).enumerate() {
            if is > was {
                rises.push((angle, cylinder as u32));
            }
        }
        counted = now;
    }
    let point = capture.point(6, 2000.0, 1.0).unwrap();
    let origin = capture.origin().unwrap();
    let expected: Vec<_> = rises
        .into_iter()
        .filter(|&(angle, _)| angle >= origin && angle < origin + 6.0)
        .collect();
    println!("{} knocks in 6 cycles", expected.len());
    assert!(!expected.is_empty(), "the engine did not knock");
    assert_eq!(point.knocks.len(), expected.len());
    for (knock, (angle, cylinder)) in point.knocks.iter().zip(expected) {
        let after = angle - origin;
        let cycle = after.floor();
        assert_eq!(
            (knock.cycle, knock.cylinder),
            (cycle as u32, cylinder),
            "{knock:?}"
        );
        let sample = (after - cycle) * f64::from(point.n[cycle as usize]);
        assert!((f64::from(knock.sample) - sample).abs() <= 1.0, "{knock:?}");
        assert!(knock.intensity >= 0.0);
    }
}

#[test]
fn the_intake_chamber_is_absolute_and_falls_with_the_throttle_shut() {
    let ambient = Environment::default().pressure;
    let chamber = |throttle| {
        let (_, path) = primed("ls7_big_cam", 900.0, throttle);
        path.engine().unwrap().intake_chamber_pressure().unwrap()
    };
    let (shut, open) = (chamber(0.0), chamber(1.0));
    println!("chamber: shut {shut:.0} Pa, open {open:.0} Pa, ambient {ambient:.0} Pa");
    // Upstream of the plate at most 53 L/s passes: some 40 Pa of dynamic head,
    // so only a place behind it can be further than this from ambient.
    const AT_AMBIENT: f64 = 5_000.0;
    assert!(
        (open - ambient).abs() <= AT_AMBIENT,
        "open {open}, ambient {ambient}"
    );
    assert!(
        ambient - shut > AT_AMBIENT,
        "shut {shut}, ambient {ambient}"
    );
}

#[test]
fn a_turned_or_a_cycle_that_cannot_be_is_an_error() {
    let (_, mut path) = primed("bmw_s65", 4100.0, 1.0);
    step(&mut path, 0.001);
    for turned in [0.0, -0.001, f64::NAN, f64::INFINITY] {
        let mut capture = Capture::new(&path).unwrap();
        capture.push(&path, turned, 1.0);
        assert!(
            matches!(capture.point(1, 4100.0, 1.0), Err(CaptureError::Turned(_))),
            "{turned}"
        );
    }
    let mut capture = Capture::new(&path).unwrap();
    capture.push(&path, 2.0, 1.0);
    assert!(matches!(
        capture.point(1, 4100.0, 1.0),
        Err(CaptureError::SamplesPerCycle(_))
    ));
    // Ten samples in a cycle, fewer than the format holds.
    let mut capture = Capture::new(&path).unwrap();
    while capture.cycles() < 1 {
        capture.push(&path, 0.1, 1.0);
    }
    assert!(matches!(
        capture.point(1, 4100.0, 1.0),
        Err(CaptureError::SamplesPerCycle(n)) if n == 10.0
    ));
    assert!(matches!(
        capture.point(2, 4100.0, 1.0),
        Err(CaptureError::Short { have: 1, want: 2 })
    ));
}

#[test]
fn an_atomic_write_replaces_a_file_and_leaves_nothing_behind() {
    let directory = std::env::temp_dir().join(format!("engc-write-{}", std::process::id()));
    fs::create_dir_all(&directory).unwrap();
    let file = directory.join("engine.engc");
    fs::write(&file, b"old").unwrap();
    write_atomic(&file, b"new").unwrap();
    assert_eq!(fs::read(&file).unwrap(), b"new");

    let target = directory.join("taken");
    fs::create_dir(&target).unwrap();
    assert!(write_atomic(&target, b"new").is_err());
    let mut left: Vec<_> = fs::read_dir(&directory)
        .unwrap()
        .map(|entry| entry.unwrap().file_name())
        .collect();
    left.sort();
    assert_eq!(left, ["engine.engc", "taken"]);
    fs::remove_dir_all(&directory).unwrap();
}

#[test]
fn the_payload_estimate_is_the_encoded_length() {
    let compiled = coarse_s65();
    let read = decode(&encode(&compiled, 1).unwrap(), |_| 1).unwrap();
    let point = &read.points[0];
    let entry = &read.header.points[0];
    assert_eq!(
        payload_bytes(&read.header, point.n.len() as u32, 4100.0),
        entry.length - 16 * point.knocks.len() as u64
    );
}

#[test]
#[ignore = "slow: cargo test --release --test compiled_record -- --ignored"]
fn the_stored_exhaust_flow_holds_the_mass_the_cylinders_expelled() {
    const CYCLES: usize = 80;
    let rpm = 4100.0;
    let block = primed_block("bmw_s65", rpm, 1.0);
    let grid = Grid {
        cell_length: 0.020,
        cfl: 0.8,
    };
    let mut path = EnginePath::new(&block, SAMPLE_RATE as f32, grid).unwrap();
    path.prime(rpm);
    let mut capture = Capture::new(&path).unwrap();
    let turned = rpm / 120.0 / f64::from(SAMPLE_RATE);
    let mut expelled = 0.0;
    let mut tallied = 0;
    while capture.cycles() < CYCLES as u32 {
        step(&mut path, turned);
        capture.push(&path, turned, block.throttle);
        let Some(origin) = capture.origin() else {
            continue;
        };
        if tallied < CYCLES && capture.angle() >= origin + (tallied + 1) as f64 {
            tallied += 1;
            for cylinder in path.engine().unwrap().cylinders() {
                expelled += cylinder.last_cycle().unwrap().expelled;
            }
        }
    }
    assert_eq!(tallied, CYCLES);

    let point = capture.point(CYCLES as u32, rpm, 1.0).unwrap();
    let head = header("s65", &Environment::default(), &COARSE, SAMPLE_RATE, &path).unwrap();
    let compiled = Compiled {
        header: head,
        points: vec![point],
    };
    let n = &compiled.points[0].n;
    let mut stored = 0.0;
    for mouth in 0..compiled.header.exhaust_mouths.len() {
        let flow = channel(&compiled, &format!("exhaust{mouth}.volume_flow"));
        let density = channel(&compiled, &format!("exhaust{mouth}.density"));
        let mut first = 0;
        for (j, &n) in n.iter().enumerate() {
            let seconds = 120.0 / channel(&compiled, "rpm").value(j) / f64::from(n);
            for i in 0..n {
                let at = 64.0 * (j as f64 + f64::from(i) / f64::from(n));
                let k = (at as usize).min(density.len() - 2);
                let rho =
                    density.value(k) + (at - k as f64) * (density.value(k + 1) - density.value(k));
                stored += rho * flow.value(first + i as usize) * seconds;
            }
            first += n as usize;
        }
    }
    let off = stored / expelled - 1.0;
    println!(
        "stored {stored:.6} kg, expelled {expelled:.6} kg, off by {:.3} %",
        100.0 * off
    );
    assert!(off.abs() <= 0.005, "off by {:.3} %", 100.0 * off);
}

/// What tells one stretch of wall from another.
fn stretches(groups: &[WallGroup]) -> Vec<String> {
    groups
        .iter()
        .map(|g| {
            format!(
                "{:?} {} {} {} {} {} {} {}",
                g.part,
                g.branch,
                g.wall.metal.name,
                g.wall.thickness,
                g.diameter,
                g.length,
                g.area,
                g.along
            )
        })
        .collect()
}

/// The head `header` writes and the compiled path it is played under keep the
/// solver's walls in the solver's order, and channel `wall{j}` sounds wall `j`.
#[test]
fn a_compiled_path_keeps_each_wall_in_its_place() {
    let preset = fixture("bmw_s65");
    let (block, solved) = primed("bmw_s65", 4_100.0, 1.0);
    let expected = stretches(solved.walls().groups());
    for (i, one) in expected.iter().enumerate() {
        assert!(!expected[..i].contains(one), "two walls alike: {one}");
    }
    let environment = Environment::default();
    let settings = Settings {
        cell_length: 0.08,
        cfl: Grid::default().cfl,
        settle_cycles: 0,
        settle_seconds: 0.0,
        min_cycles: 1,
        seconds: 0.0,
    };
    let head = header(preset.name, &environment, &settings, SAMPLE_RATE, &solved).unwrap();

    let n = [1405_u32; 2];
    for wall in 0..expected.len() {
        // Still gas everywhere, and a tone behind one wall alone.
        let channels = head
            .channels
            .iter()
            .map(|channel| {
                let count: usize = match channel.rate {
                    Rate::Angle => n.iter().map(|&n| n as usize).sum(),
                    Rate::Fixed64 => 64 * n.len(),
                    Rate::Cycle => n.len(),
                };
                let value = |i: usize| match channel.name.rsplit('.').next().unwrap() {
                    "density" => 0.5,
                    "sound_speed" => 500.0,
                    "pressure" if channel.name == format!("wall{wall}.pressure") => {
                        1_000.0 * (i as f64 / 20.0).sin()
                    }
                    _ => 0.0,
                };
                let values: Vec<f64> = (0..count).map(value).collect();
                match channel.sample {
                    SampleType::F32 => Samples::F32(values.iter().map(|&v| v as f32).collect()),
                    SampleType::I16 => Samples::quantise(&values).unwrap(),
                }
            })
            .collect();
        let file = Compiled {
            header: head.clone(),
            points: vec![Point {
                rpm: 4_100.0,
                throttle: 1.0,
                n: n.to_vec(),
                knocks: Vec::new(),
                channels,
            }],
        };
        let mut path = EnginePath::compiled(&block, SAMPLE_RATE as f32, &file, 0).unwrap();
        assert_eq!(stretches(path.walls().groups()), expected);
        let mut loudest = vec![0.0_f32; expected.len()];
        for _ in 0..500 {
            step(&mut path, 1.0 / 1405.0);
            for (most, &p) in loudest.iter_mut().zip(path.walls().pressures()) {
                *most = most.max(p.abs());
            }
        }
        let sounding: Vec<usize> = (0..loudest.len()).filter(|&i| loudest[i] > 0.0).collect();
        assert_eq!(sounding, [wall], "the signal of wall {wall}");
    }
}

/// Settling leaves out the first cycles: a point settled for `SETTLE` is, cycle
/// for cycle, what an unsettled one holds `SETTLE` cycles later. Here the
/// seconds ask for more cycles than `settle_cycles` does.
#[test]
fn a_point_is_recorded_after_its_settling_cycles() {
    const SETTLE: u32 = 4;
    let preset = fixture("turbo_inline_4");
    // And the cycles the estimate said were left.
    let cycles = |settle_cycles: u32, settle_seconds: f64, min_cycles: u32| -> (Vec<f64>, u32) {
        let settings = Settings {
            cell_length: 0.08,
            cfl: Grid::default().cfl,
            settle_cycles,
            settle_seconds,
            min_cycles,
            seconds: 0.0,
        };
        let mut left = 0;
        let file = compile(
            &preset,
            Environment::default(),
            &settings,
            4_100.0,
            1.0,
            1,
            |progress| {
                if let Progress::Time { cycles_left, .. } = progress {
                    left = cycles_left;
                }
            },
        )
        .unwrap();
        let samples = channel(&file, "cylinder0.work");
        let work = (0..file.points[0].n.len())
            .map(|i| samples.value(i))
            .collect();
        (work, left)
    };
    // 0.11 s at 4100 rev/min is 3.76 cycles.
    let (settled, left) = cycles(1, 0.11, 2);
    let (from_the_start, _) = cycles(0, 0.0, SETTLE + 2);
    assert_eq!(left, SETTLE + settled.len() as u32);
    let at = SETTLE as usize;
    assert_eq!(from_the_start.len(), at + settled.len());
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-5 * a.abs();
    for (i, &work) in settled.iter().enumerate() {
        assert!(
            near(work, from_the_start[at + i]),
            "cycle {i}: {work} against {}",
            from_the_start[at + i]
        );
    }
    // Or the cycles could not be told apart and the above would say nothing.
    assert!(!near(settled[0], from_the_start[0]), "{from_the_start:?}");
}

#[test]
fn a_folder_that_is_not_there_is_refused_before_anything_is_solved() {
    let folder = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("no such folder");
    let mut solving = false;
    let refused = compile_file(
        &fixture("bmw_s65"),
        Environment::default(),
        &COARSE,
        4_100.0,
        1.0,
        1,
        &folder.join("s65.engc"),
        |_| solving = true,
    )
    .unwrap_err();
    assert!(refused.to_string().contains("no such folder"), "{refused}");
    assert!(!solving, "the engine was solved first");
}

/// Channel `wall{j}` is what the solver had behind its wall `j`, for every
/// wall, and no two walls had the same.
#[test]
fn each_wall_is_recorded_under_its_own_name() {
    let (block, mut path) = primed("bmw_s65", 4100.0, 1.0);
    let mut capture = Capture::new(&path).unwrap();
    let start = path.crank_phase();
    let walls = path.engine().unwrap().wall_groups().len();
    // Pressure, sound speed and density behind each wall.
    let mut kept = vec![[Vec::new(), Vec::new(), Vec::new()]; walls];
    let mut steps = 0;
    while capture.cycles() < 2 {
        // To the next whole angle first, so that samples fall on the file's.
        let turned = if steps < 1000 {
            (1.0 - start) / 1000.0
        } else {
            1.0 / 1024.0
        };
        steps += 1;
        step(&mut path, turned);
        capture.push(&path, turned, block.throttle);
        let engine = path.engine().unwrap();
        let mut pressures = engine.wall_pressures().iter();
        for (group, kept) in engine.wall_groups().iter().zip(&mut kept) {
            let taps = group.taps.len() as f64;
            let (mut pressure, mut sound_speed, mut density) = (0.0, 0.0, 0.0);
            for (tap, &p) in group.taps.iter().zip(&mut pressures) {
                pressure += tap.weight * p;
                let (c, rho) = engine.wall_gas(tap);
                sound_speed += c / taps;
                density += rho / taps;
            }
            for (kept, value) in kept.iter_mut().zip([pressure, sound_speed, density]) {
                kept.push(value);
            }
        }
    }
    let point = capture.point(2, 4100.0, 1.0).unwrap();
    let head = header("s65", &Environment::default(), &COARSE, SAMPLE_RATE, &path).unwrap();
    let compiled = Compiled {
        header: head,
        points: vec![point],
    };
    for (j, wall) in kept.iter().enumerate() {
        assert!(
            !kept[..j].iter().any(|other| other[0] == wall[0]),
            "wall {j} has the pressure of one before it"
        );
        // Samples of a channel to a cycle; the first is at solver sample 999.
        for (signal, (name, per_cycle)) in
            [("pressure", 1024), ("sound_speed", 64), ("density", 64)]
                .into_iter()
                .enumerate()
        {
            let values = channel(&compiled, &format!("wall{j}.{name}"));
            for k in 0..values.len() {
                let expected = wall[signal][999 + k * (1024 / per_cycle)];
                let off = (values.value(k) - expected).abs();
                assert!(
                    off <= 1e-5 * expected.abs() + 1e-3,
                    "wall{j}.{name} at {k}: {} for {expected}",
                    values.value(k)
                );
            }
        }
    }
}

#[test]
fn any_number_of_threads_writes_the_same_file() {
    let preset = fixture("bmw_s65");
    let written = |threads: usize| {
        let out = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("threads-{}-{threads}.engc", std::process::id()));
        let mut said = 0;
        compile_file(
            &preset,
            Environment::default(),
            &COARSE,
            4_100.0,
            1.0,
            threads,
            &out,
            |progress| {
                if let Progress::Time { threads, .. } = progress {
                    said = threads;
                }
            },
        )
        .unwrap();
        let bytes = fs::read(&out).unwrap();
        fs::remove_file(&out).unwrap();
        (bytes, said)
    };
    let (one, said_one) = written(1);
    let (three, said_three) = written(3);
    assert_eq!((said_one, said_three), (1, 3));
    assert!(one == three, "the files differ");
}

#[test]
fn no_threads_is_refused_before_anything_is_solved() {
    let mut solving = false;
    let refused = compile(
        &fixture("bmw_s65"),
        Environment::default(),
        &COARSE,
        4_100.0,
        1.0,
        0,
        |_| solving = true,
    )
    .unwrap_err();
    assert!(matches!(refused, CompileError::Argument(_)), "{refused}");
    assert!(!solving);
}
