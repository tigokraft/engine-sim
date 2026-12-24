use super::build::*;
use super::GasIntake;
use crate::bench::EnginePreset;
use crate::environment::Environment;
use crate::physics::engine_block::{EngineBlock, FiringOrder};
use crate::physics::gas_duct::{Ideal, Primitive};
use crate::physics::gas_exhaust::build::{Ambient, Grid};
use crate::physics::plumbing::{IntakeSystem, PipeSection, ThrottleLayout};

const AIR: Ideal = Ideal {
    gamma: 1.4,
    gas_constant: 287.0,
};

const AMBIENT: Ambient = Ambient {
    pressure: 101_325.0,
    temperature: 300.0,
};

fn sound_speed() -> f64 {
    (AIR.gamma * AIR.gas_constant * AMBIENT.temperature).sqrt()
}

fn system(throttle: ThrottleLayout) -> IntakeSystem {
    IntakeSystem {
        runners: vec![PipeSection::from_diameter(0.30, 0.048, 300.0); 4],
        plenum_volume: 4.0e-3,
        throttle,
        airbox: Some(PipeSection::from_diameter(0.50, 0.143, 300.0)),
        snorkel: Some(PipeSection::from_diameter(0.40, 0.065, 300.0)),
        trumpet_flanged: false,
    }
}

/// An inline row of `n` cylinders.
fn row(n: u8) -> FiringOrder {
    FiringOrder::new(&(1..=n).collect::<Vec<_>>(), &|_| 0)
}

/// Bore spacing of the rows built here [m].
const SPACING: f64 = 0.098;

/// Lets the network ring for `seconds` and returns the frequency of the
/// strongest line of what `probe` reads, between `low` and `high` hertz.
fn ring(
    ducts: &mut IntakeDucts,
    seconds: f64,
    low: f64,
    high: f64,
    probe: impl Fn(&IntakeDucts) -> f64,
) -> f64 {
    let mut record = Vec::new();
    let mut time = 0.0;
    while time < seconds {
        time += ducts.network.advance(f64::INFINITY).unwrap();
        record.push((time, probe(ducts) - AMBIENT.pressure));
    }
    let power = |hz: f64| {
        let (mut re, mut im, mut last) = (0.0, 0.0, 0.0);
        for &(t, p) in &record {
            let window = 0.5 - 0.5 * (std::f64::consts::TAU * t / seconds).cos();
            let weight = p * window * (t - last);
            last = t;
            re += weight * (std::f64::consts::TAU * hz * t).cos();
            im += weight * (std::f64::consts::TAU * hz * t).sin();
        }
        re * re + im * im
    };
    let steps = 600;
    (0..=steps)
        .map(|i| low + (high - low) * f64::from(i) / f64::from(steps))
        .max_by(|&a, &b| power(a).total_cmp(&power(b)))
        .unwrap()
}

fn raised(pressure: f64) -> Primitive {
    Primitive {
        density: AIR.density(pressure, AMBIENT.temperature),
        velocity: 0.0,
        pressure,
        burned_fraction: 0.0,
    }
}

#[test]
fn a_trumpet_on_a_shut_valve_rings_at_a_quarter_wave() {
    let mut geometry = system(ThrottleLayout::IndividualBodies { bore: 0.048 });
    geometry.airbox = None;
    let mut ducts = build(
        &geometry,
        &row(4),
        SPACING,
        AIR,
        AMBIENT,
        Grid::default(),
        false,
    );
    assert_eq!(ducts.mouths.len(), 4);
    let runner = ducts.runners[0];
    for i in 0..ducts.network.duct(runner).cells() {
        ducts
            .network
            .duct_mut(runner)
            .set_cell(i, raised(1.001 * AMBIENT.pressure));
    }
    let spec = geometry.runners[0];
    let length = spec.length + 0.6133 * 0.5 * spec.diameter();
    let expected = sound_speed() / (4.0 * length);
    let found = ring(&mut ducts, 0.2, 0.5 * expected, 1.5 * expected, |d| {
        d.network.duct(runner).cell(0).pressure
    });
    assert!(
        (found / expected - 1.0).abs() < 0.03,
        "{found} Hz against {expected}"
    );
}

#[test]
fn an_airbox_and_its_inlet_are_a_helmholtz_resonator() {
    let mut geometry = system(ThrottleLayout::IndividualBodies { bore: 0.048 });
    // Little gas in the runners and the duct beside the box's, so that the
    // lumped figure is the one to meet.
    geometry.runners = vec![PipeSection::from_diameter(0.08, 0.020, 300.0)];
    let inlet = PipeSection::from_diameter(0.40, 0.050, 300.0);
    geometry.snorkel = Some(inlet);
    let mut ducts = build(
        &geometry,
        &row(1),
        SPACING,
        AIR,
        AMBIENT,
        Grid::default(),
        false,
    );
    let chamber = ducts.chamber.expect("an airbox");
    let mut state = ducts.network.junction_state(chamber);
    state.pressure = 1.001 * AMBIENT.pressure;
    ducts.network.set_junction_state(chamber, state);

    let airbox = geometry.airbox.expect("an airbox");
    let runner = geometry.runners[0];
    let volume = airbox.area * airbox.length + runner.area * runner.length;
    let length = inlet.length + 0.6133 * 0.5 * inlet.diameter();
    let expected = sound_speed() / std::f64::consts::TAU * (inlet.area / (volume * length)).sqrt();
    let found = ring(&mut ducts, 0.5, 0.5 * expected, 2.0 * expected, |d| {
        d.network.junction_state(chamber).pressure
    });
    assert!(
        (found / expected - 1.0).abs() < 0.05,
        "{found} Hz against {expected}"
    );
}

#[test]
fn every_layout_builds() {
    let single = ThrottleLayout::Single { bore: 0.070 };
    let bodies = ThrottleLayout::IndividualBodies { bore: 0.048 };
    for throttle in [single, bodies] {
        for airbox in [true, false] {
            for snorkel in [true, false] {
                for forced in [true, false] {
                    let mut geometry = system(throttle);
                    if !airbox {
                        geometry.airbox = None;
                    }
                    if !snorkel {
                        geometry.snorkel = None;
                    }
                    let mut ducts = build(
                        &geometry,
                        &row(4),
                        SPACING,
                        AIR,
                        AMBIENT,
                        Grid::default(),
                        forced,
                    );
                    ducts.set_throttle(1.0e-3);
                    for _ in 0..50 {
                        ducts.network.advance(f64::INFINITY).unwrap();
                    }
                    let mouths = match throttle {
                        _ if forced => 0,
                        ThrottleLayout::IndividualBodies { .. } if !airbox => 4,
                        _ => 1,
                    };
                    assert_eq!(ducts.mouths.len(), mouths);
                    assert_eq!(ducts.supply.is_some(), forced);
                    // At rest it stays at rest.
                    let w = ducts.network.duct(ducts.runners[0]).cell(0);
                    assert!((w.pressure - AMBIENT.pressure).abs() < 1.0, "{w:?}");
                }
            }
        }
    }
}

const RATE: f64 = 48_000.0;

fn s65() -> EnginePreset {
    EnginePreset::from_file("engines/bmw_s65.toml").unwrap()
}

/// The block at a held speed, and its intake run alongside for `cycles`.
fn settled(
    preset: &EnginePreset,
    rpm: f64,
    throttle: f64,
    cycles: f64,
) -> (EngineBlock, GasIntake) {
    let mut block = preset.block(Environment::default());
    block.throttle = throttle;
    for _ in 0..600 {
        block.update(1.0 / 240.0, rpm);
    }
    let mut intake = GasIntake::new(&block, RATE, Grid::default());
    intake.set_cycle_hz(rpm / 120.0);
    run(&mut block, &mut intake, rpm, cycles * 120.0 / rpm);
    (block, intake)
}

/// Runs both for `seconds` more.
fn run(block: &mut EngineBlock, intake: &mut GasIntake, rpm: f64, seconds: f64) {
    let mut flow = vec![0.0; intake.mouths()];
    let end = intake.time() + seconds;
    let mut sample = 0;
    while intake.time() < end {
        if sample % 200 == 0 {
            block.update(1.0 / 240.0, rpm);
            intake.update(block);
        }
        intake.next_sample(&mut flow).unwrap();
        sample += 1;
    }
}

#[test]
fn what_comes_in_the_mouth_goes_through_the_valves() {
    let preset = s65();
    for rpm in [3000.0, 5000.0, 7000.0] {
        let (mut block, mut intake) = settled(&preset, rpm, 1.0, 12.0);
        let (taken, delivered) = intake.tallies();
        run(&mut block, &mut intake, rpm, 30.0 * 120.0 / rpm);
        let (taken, delivered) = (intake.tallies().0 - taken, intake.tallies().1 - delivered);
        println!("{rpm} rpm: mouth {taken:.5} kg, valves {delivered:.5} kg");
        assert!(delivered > 0.0);
        assert!(
            (taken / delivered - 1.0).abs() < 0.01,
            "{rpm} rpm: mouth {taken} against valves {delivered}"
        );
    }
}

#[test]
fn the_filling_at_3000_rpm_matches_the_blocks() {
    let preset = s65();
    for rpm in [3000.0, 5000.0, 7000.0] {
        let (block, intake) = settled(&preset, rpm, 1.0, 20.0);
        let n = block.firing.len();
        let trapped: f64 = (0..n)
            .map(|i| intake.cycle_record(i).unwrap().at_closing)
            .collect::<Vec<_>>()
            .iter()
            .sum::<f64>()
            / n as f64;
        let theirs = block
            .ring
            .sample(block.model.valves.intake.close_angle())
            .mass;
        println!("{rpm} rpm: trapped {trapped:.6} kg, block {theirs:.6} kg");
        if rpm == 3000.0 {
            for i in 0..n {
                let ours = intake.cycle_record(i).unwrap().at_closing;
                assert!(
                    (ours / theirs - 1.0).abs() < 0.10,
                    "cylinder {i}: {ours} against {theirs}"
                );
            }
        }
    }
}

#[test]
fn a_shut_throttle_pulls_a_vacuum() {
    for name in ["bmw_s65", "cross_plane_v8"] {
        let preset = EnginePreset::from_file(format!("engines/{name}.toml")).unwrap();
        let (mut block, mut intake) = settled(&preset, 3000.0, 0.0, 30.0);
        // The mean over a cycle at the valve: what a manifold gauge would read.
        let (mut sum, mut low, mut high, mut count) = (0.0, f64::INFINITY, 0.0f64, 0);
        for _ in 0..(RATE * 120.0 / 3000.0) as usize {
            run(&mut block, &mut intake, 3000.0, 0.5 / RATE);
            let p = intake.port_pressure(0);
            sum += p;
            low = low.min(p);
            high = high.max(p);
            count += 1;
        }
        let port = sum / f64::from(count);
        println!(
            "{name}: port mean {port:.0} Pa ({low:.0} to {high:.0}), block plenum {:.0} Pa",
            block.intake.pressure()
        );
        assert!(port < 0.6 * block.environment.pressure, "{name}: {port} Pa");
    }
}

#[test]
fn every_preset_runs_a_second() {
    for preset in EnginePreset::catalogue()
        .into_iter()
        .chain(EnginePreset::gt3_cup_collection())
    {
        let mut block = preset.block(Environment::default());
        block.throttle = 1.0;
        for _ in 0..600 {
            block.update(1.0 / 240.0, 3000.0);
        }
        let mut intake = GasIntake::new(&block, RATE, Grid::default());
        intake.set_cycle_hz(3000.0 / 120.0);
        let mut flow = vec![0.0; intake.mouths()];
        let started = std::time::Instant::now();
        for sample in 0..48_000 {
            if sample % 200 == 0 {
                block.update(1.0 / 240.0, 3000.0);
                intake.update(&block);
            }
            if let Err(error) = intake.next_sample(&mut flow) {
                panic!("{}: {error} at sample {sample}", preset.name);
            }
        }
        println!("{}: {:.1} s", preset.name, started.elapsed().as_secs_f64());
    }
}
