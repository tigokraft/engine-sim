use super::ducts::IntakeDucts;
use super::layout::{MERGE_CELLS, STUB_CELLS};
use super::GasIntake;
use crate::bench::EnginePreset;
use crate::environment::Environment;
use crate::physics::engine_block::{EngineBlock, FiringOrder};
use crate::physics::gas_duct::mouth_load::MouthLoad;
use crate::physics::gas_duct::{End, Ideal, Primitive};
use crate::physics::gas_valve::ValveCylinder;
use crate::physics::pipework::build::{Ambient, Grid};
use crate::physics::plumbing::{IntakeSystem, PipeSection, ThrottleLayout};

const AIR: Ideal = Ideal {
    gamma: 1.4,
    gas_constant: 287.0,
};

const AMBIENT: Ambient = Ambient {
    pressure: 101_325.0,
    temperature: 300.0,
};

/// The intake, which these tests only build from layouts that check out.
fn build(
    intake: &IntakeSystem,
    firing: &FiringOrder,
    bore_spacing: f64,
    gas: Ideal,
    ambient: Ambient,
    grid: Grid,
    forced: bool,
) -> IntakeDucts {
    super::layout::build(intake, firing, bore_spacing, gas, ambient, grid, forced)
        .expect("an intake")
}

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
        filter_box: None,
        tube: None,
        trumpet_flanged: false,
    }
}

/// Fits a filter box and the tube from it.
fn fit_parts(geometry: &mut IntakeSystem) {
    geometry.filter_box = Some(PipeSection::from_diameter(0.30, 0.206, 300.0));
    geometry.tube = Some(PipeSection::from_diameter(0.35, 0.090, 300.0));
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
        for (airbox, parts) in [(true, false), (true, true), (false, false), (false, true)] {
            for snorkel in [true, false] {
                for forced in [true, false] {
                    let mut geometry = system(throttle);
                    if parts {
                        fit_parts(&mut geometry);
                    }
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

#[test]
fn an_airbox_duct_holds_the_boxs_volume() {
    let geometry = system(ThrottleLayout::IndividualBodies { bore: 0.048 });
    let airbox = geometry.airbox.expect("an airbox");
    let vee = FiringOrder::new(&[1, 5, 4, 8, 7, 2, 6, 3], &|c| u8::from(c > 4));
    // A row that fits the box, and one spread over it for want of length.
    for spacing in [SPACING, 0.3] {
        let ducts = build(
            &geometry,
            &vee,
            spacing,
            AIR,
            AMBIENT,
            Grid::default(),
            false,
        );
        // The banks share the places along the box.
        assert_eq!(ducts.places.len(), 4);
        let pipes: f64 = ducts
            .box_ducts
            .iter()
            .map(|&id| {
                let duct = ducts.network.duct(id);
                duct.cells() as f64 * duct.dx() * duct.cell_area(0)
            })
            .sum();
        let chambers: f64 = ducts
            .places
            .iter()
            .map(|&id| ducts.network.junction_volume(id))
            .sum();
        let found = pipes + chambers;
        assert!(
            (found / (airbox.area * airbox.length) - 1.0).abs() < 1e-9,
            "{found} m^3 at {spacing} m"
        );
    }
}

#[test]
fn a_runners_pulse_reaches_the_near_runner_first() {
    let spacing = 0.4;
    let mut geometry = system(ThrottleLayout::IndividualBodies { bore: 0.048 });
    geometry.airbox = Some(PipeSection::from_diameter(2.0, 0.143, 300.0));
    let mut ducts = build(
        &geometry,
        &row(4),
        spacing,
        AIR,
        AMBIENT,
        Grid::default(),
        false,
    );
    for i in 0..4 {
        ducts
            .network
            .duct_mut(ducts.runners[0])
            .set_cell(i, raised(1.01 * AMBIENT.pressure));
    }
    // At each of the other runners' valves, the time the wave is half way up
    // its first crest.
    let mut records = [Vec::new(), Vec::new()];
    let mut time = 0.0;
    while time < 0.008 {
        time += ducts.network.advance(f64::INFINITY).unwrap();
        for (record, runner) in records.iter_mut().zip([1, 3]) {
            let p = ducts.network.duct(ducts.runners[runner]).cell(0).pressure;
            record.push((time, p - AMBIENT.pressure));
        }
    }
    let [near, far] = records.map(|record: Vec<(f64, f64)>| {
        let mut crest = 0.0;
        for &(_, p) in &record {
            if p > crest {
                crest = p;
            } else if crest > 20.0 && p < 0.8 * crest {
                break;
            }
        }
        record.iter().find(|(_, p)| *p >= 0.5 * crest).unwrap().0
    });
    let expected = 2.0 * spacing / sound_speed();
    let found = far - near;
    println!("near {near} s, far {far} s, {expected} s apart expected");
    assert!(
        (found / expected - 1.0).abs() < 0.10,
        "{found} s against {expected}"
    );
}

/// Amplitude of the mouth's volume flow at each harmonic of the engine cycle up
/// to the second firing order.
fn mouth_harmonics(block: &mut EngineBlock, rpm: f64) -> Vec<f64> {
    let mut intake = GasIntake::new(block, RATE, Grid::default());
    intake.set_cycle_hz(rpm / 120.0);
    run(block, &mut intake, rpm, 20.0 * 120.0 / rpm);
    let samples = (8.0 * 120.0 / rpm * RATE).round() as usize;
    let mut flow = vec![0.0; intake.mouths()];
    let mut record = Vec::with_capacity(samples);
    for _ in 0..samples {
        intake.next_sample(&mut flow).unwrap();
        record.push(intake.volume_flow(0));
    }
    (1..=16)
        .map(|k| {
            let step = std::f64::consts::TAU * f64::from(k) * rpm / 120.0 / RATE;
            let (mut re, mut im) = (0.0, 0.0);
            for (i, q) in record.iter().enumerate() {
                re += q * (step * i as f64).cos();
                im += q * (step * i as f64).sin();
            }
            re.hypot(im) / samples as f64
        })
        .collect()
}

/// At 5800 rpm, where the mouth passes the firing order strongly. Near
/// 6000 rpm it all but cancels there, and a ratio to it reads substep jitter:
/// anywhere from 0.03 to 0.3 at a point, by the grid and the history.
#[test]
fn runners_at_their_places_put_half_orders_in_the_mouth() {
    let preset = s65();
    let mut block = preset.block(Environment::default());
    block.throttle = 1.0;
    for _ in 0..600 {
        block.update(1.0 / 240.0, 5800.0);
    }
    // The odd harmonics of the cycle are the half orders of the crank, and the
    // eighth is the firing order.
    let half = |h: &[f64]| h.iter().step_by(2).map(|a| a * a).sum::<f64>().sqrt() / h[7];
    let placed = half(&mouth_harmonics(&mut block, 5800.0));
    // A bank to each cylinder puts every runner at the one place.
    for (i, cylinder) in block.firing.cylinders.iter_mut().enumerate() {
        cylinder.bank = i as u8;
    }
    let point = half(&mouth_harmonics(&mut block, 5800.0));
    println!("half orders over the firing order: placed {placed:.5}, at a point {point:.5}");
    // What is left at a point is the valves' timing falling on substeps.
    assert!(point < 0.1, "at a point {point}");
    assert!(placed > 10.0 * point, "{placed} against {point}");
}

#[test]
fn a_short_end_of_the_box_is_part_of_the_chamber_beside_it() {
    let mut geometry = system(ThrottleLayout::IndividualBodies { bore: 0.048 });
    let airbox = PipeSection::from_diameter(0.20, 0.143, 300.0);
    geometry.airbox = Some(airbox);
    // A row longer than the box: its ends are a quarter of a place apart.
    let ducts = build(
        &geometry,
        &row(4),
        0.3,
        AIR,
        AMBIENT,
        Grid::default(),
        false,
    );
    let shortest = MERGE_CELLS * Grid::default().cell_length;
    let mut pipes = 0.0;
    for &id in &ducts.box_ducts {
        let duct = ducts.network.duct(id);
        let length = duct.cells() as f64 * duct.dx();
        // Only what lies between two places may be this short.
        assert!(length < shortest, "{length}");
        pipes += length * duct.cell_area(0);
    }
    assert_eq!(ducts.box_ducts.len(), 3);
    let chambers: f64 = ducts
        .places
        .iter()
        .map(|&id| ducts.network.junction_volume(id))
        .sum();
    let found = pipes + chambers;
    assert!(
        (found / (airbox.area * airbox.length) - 1.0).abs() < 1e-9,
        "{found}"
    );
}

/// Volume of every duct but the runners and what lies between them and the
/// plates, and of the chambers [m^3].
fn tract_volume(ducts: &IntakeDucts, runners: usize) -> f64 {
    let pipes: f64 = ducts
        .ducts
        .iter()
        .skip(runners)
        .map(|info| {
            let duct = ducts.network.duct(info.duct);
            duct.cells() as f64 * duct.dx() * duct.cell_area(0)
        })
        .sum();
    let chambers: f64 = ducts
        .places
        .iter()
        .map(|&id| ducts.network.junction_volume(id))
        .sum();
    pipes + chambers
}

#[test]
fn a_filter_box_and_tube_keep_their_volume() {
    let mut geometry = system(ThrottleLayout::IndividualBodies { bore: 0.048 });
    fit_parts(&mut geometry);
    // A box short enough that both its ends are part of their chambers.
    for length in [0.50, 0.20] {
        geometry.airbox = Some(PipeSection::from_diameter(length, 0.2019, 300.0));
        let ducts = build(
            &geometry,
            &row(4),
            SPACING,
            AIR,
            AMBIENT,
            Grid::default(),
            false,
        );
        let inlet = geometry.snorkel.unwrap();
        let sections = [
            geometry.airbox,
            geometry.filter_box,
            geometry.tube,
            Some(inlet),
        ];
        let expected: f64 = sections
            .into_iter()
            .flatten()
            .map(|s| s.area * s.length)
            .sum();
        // A runner is two ducts, one each side of its plate.
        let found = tract_volume(&ducts, 8);
        assert!(
            (found / expected - 1.0).abs() < 1e-9,
            "{found} m^3 against {expected}"
        );
    }
}

/// A complex number as `[re, im]`.
type Complex = [f64; 2];

fn times(a: Complex, b: Complex) -> Complex {
    [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]
}

/// A 2x2 matrix from a section's downstream pressure and volume flow to its
/// upstream ones.
type Acoustic = [[Complex; 2]; 2];

fn cascade(a: Acoustic, b: Acoustic) -> Acoustic {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let (p, q) = (times(a[i][0], b[0][j]), times(a[i][1], b[1][j]));
            [p[0] + q[0], p[1] + q[1]]
        })
    })
}

/// How fast both records are faded out [1/s], and the plane waves solved at the
/// same complex frequency. The box rings for tens of seconds: a record cut off
/// while it does is 5 dB out in the dips. Faded, the two are the same
/// transform of the same system however long it rings, and what is left after
/// `RECORD` seconds is below `e^-15`.
const FADE: f64 = 6.0;
const RECORD: f64 = 2.5;

/// Mouth over valve volume flow by plane waves, for one cylinder halfway along
/// the airbox of `geometry`: runner, the closed and open halves of the box, the
/// chamber's volume, then whatever leads to the open end.
fn predicted(geometry: &IntakeSystem, grid: Grid, hz: f64) -> f64 {
    use crate::audio::intake_voice::{FILTER_MEDIUM_RAYLS, FILTER_PLEAT_RATIO};
    let c = sound_speed();
    let rho = AIR.density(AMBIENT.pressure, AMBIENT.temperature);
    let s = [FADE, std::f64::consts::TAU * hz];
    let (one, none) = ([1.0, 0.0], [0.0, 0.0]);
    // cosh and sinh of `s length / c`.
    let waves = |length: f64| {
        let [a, b] = [s[0] * length / c, s[1] * length / c];
        (
            [a.cosh() * b.cos(), a.sinh() * b.sin()],
            [a.sinh() * b.cos(), a.cosh() * b.sin()],
        )
    };
    let pipe = |length: f64, area: f64| {
        let (cosh, sinh) = waves(length);
        let z = rho * c / area;
        [[cosh, sinh.map(|v| v * z)], [sinh.map(|v| v / z), cosh]]
    };
    let shunt = |admittance: Complex| [[one, none], [admittance, one]];
    let series = |r: f64| [[one, [r, 0.0]], [none, one]];
    let filter =
        |area: f64| series(f64::from(FILTER_MEDIUM_RAYLS) / (f64::from(FILTER_PLEAT_RATIO) * area));

    let runner = geometry.runners[0];
    let airbox = geometry.airbox.unwrap();
    let slice = 2.0 * (runner.area / std::f64::consts::PI).sqrt();
    let end = 0.5 * (airbox.length - slice);
    let inlet = geometry.snorkel.unwrap();
    let open = inlet.length;
    let stub = STUB_CELLS as f64 * grid.cell_length;
    // The box beyond the chamber is closed: admittance `tanh(s l / c) / Z`.
    let closed = {
        let (cosh, sinh) = waves(end);
        let norm = cosh[0] * cosh[0] + cosh[1] * cosh[1];
        times(sinh, [cosh[0], -cosh[1]]).map(|v| v * airbox.area / (rho * c * norm))
    };

    let mut chain = vec![
        pipe(runner.length, runner.area),
        shunt(closed),
        shunt(s.map(|v| v * airbox.area * slice / (rho * c * c))),
        pipe(end, airbox.area),
    ];
    match geometry.filter_box.zip(geometry.tube) {
        Some((filter_box, tube)) => chain.extend([
            pipe(tube.length, tube.area),
            pipe(0.5 * filter_box.length, filter_box.area),
            filter(filter_box.area),
            pipe(0.5 * filter_box.length, filter_box.area),
            pipe(open, inlet.area),
        ]),
        None => chain.extend([
            pipe(stub, inlet.area),
            filter(airbox.area),
            pipe(open - stub, inlet.area),
        ]),
    }
    let whole = chain.into_iter().reduce(cascade).unwrap();
    // The open end looks into its radiation load, `p = z q`.
    let ka = std::f64::consts::TAU * hz * 0.5 * inlet.diameter() / c;
    let (re, im) = MouthLoad::of(geometry.trumpet_flanged).impedance(ka);
    let z = [re, im].map(|v| v * rho * c / inlet.area);
    let [cz, d] = [times(whole[1][0], z), whole[1][1]];
    1.0 / (cz[0] + d[0]).hypot(cz[1] + d[1])
}

/// The same from the network: a short pulse through the valve, and the ratio of
/// the spectra of what passes the mouth and the valve. The pulse is 20 Pa: the
/// box amplifies its resonances near twenty times, and from 2 kPa their jets
/// and steepening took 3.4 dB off the plane waves beside them.
fn transmitted(geometry: &IntakeSystem, grid: Grid, frequencies: &[f64]) -> Vec<f64> {
    let mut ducts = build(geometry, &row(1), SPACING, AIR, AMBIENT, grid, false);
    let (valve, mouth) = (ducts.valves[0], ducts.mouths[0]);
    ducts.network.set_cylinder(
        valve,
        ValveCylinder {
            pressure: AMBIENT.pressure + 20.0,
            temperature: AMBIENT.temperature,
            burned_fraction: 0.0,
        },
    );
    let open = 0.5e-3;
    let mut record = Vec::new();
    let mut time = 0.0;
    while time < RECORD {
        let pulse = if time < open {
            (std::f64::consts::PI * time / open).sin().powi(2)
        } else {
            0.0
        };
        ducts.network.set_valve_area(valve, 2.0e-4 * pulse);
        let dt = ducts.network.advance(2.0e-5).unwrap();
        time += dt;
        let middle = time - 0.5 * dt;
        let weight = dt * (-FADE * middle).exp();
        record.push((
            middle,
            weight * ducts.network.valve_flow(valve).mass,
            weight * ducts.network.end_flux((mouth, End::Right)).mass,
        ));
    }
    frequencies
        .iter()
        .map(|&hz| {
            let mut sums = [0.0; 4];
            for &(t, taken, out) in &record {
                let (sin, cos) = (std::f64::consts::TAU * hz * t).sin_cos();
                for (sum, x) in
                    sums.iter_mut()
                        .zip([taken * cos, taken * sin, out * cos, out * sin])
                {
                    *sum += x;
                }
            }
            sums[2].hypot(sums[3]) / sums[0].hypot(sums[1])
        })
        .collect()
}

/// Checks the network's transmission from 200 to 1000 Hz against plane waves
/// and returns it.
///
/// The second-order scheme misplaces a frequency by about `(k dx)^2 / 6`, which
/// at 1 kHz on the 20 mm grid is 2 %. It is compared where the plane waves
/// move under 3 dB in 3 %, so away from resonances, where that error is worth
/// at most 2 dB.
fn as_plane_waves(geometry: &IntakeSystem) -> Vec<f64> {
    let grid = Grid::default();
    let frequencies: Vec<f64> = (200..=1000).step_by(5).map(f64::from).collect();
    let found = transmitted(geometry, grid, &frequencies);
    let mut compared = 0;
    let mut worst: (f64, f64) = (0.0, 0.0);
    for (&hz, &h) in frequencies.iter().zip(&found) {
        let p = predicted(geometry, grid, hz);
        let flat = [0.97, 1.03]
            .iter()
            .all(|k| (20.0 * (predicted(geometry, grid, k * hz) / p).log10()).abs() < 3.0);
        if flat {
            compared += 1;
            let db = 20.0 * (h / p).log10();
            if db.abs() > worst.0.abs() {
                worst = (db, hz);
            }
        }
    }
    println!(
        "worst {:+.2} dB at {} Hz of {compared} frequencies compared",
        worst.0, worst.1
    );
    assert!(compared > frequencies.len() / 4, "{compared}");
    assert!(worst.0.abs() < 2.0, "{} dB at {} Hz", worst.0, worst.1);
    found
}

/// The S65's airbox and inlet duct alone, without its filter box and tube.
fn s65_one_chamber() -> IntakeSystem {
    let mut geometry = s65().intake;
    geometry.filter_box = None;
    geometry.tube = None;
    geometry
}

#[test]
fn an_airbox_transmits_as_plane_waves_say() {
    as_plane_waves(&s65_one_chamber());
}

#[test]
fn a_second_chamber_cuts_what_reaches_the_mouth_as_plane_waves_say() {
    let power = |h: Vec<f64>| h.iter().map(|h| h * h).sum::<f64>();
    let one = power(as_plane_waves(&s65_one_chamber()));
    let two = power(as_plane_waves(&s65().intake));
    println!(
        "two chambers {:+.1} dB against one",
        10.0 * (two / one).log10()
    );
    assert!(two < one, "{two} against {one}");
}

/// The valve and its cylinder, on their own: one cylinder, its valve held open
/// on a pipe closed at the far end, no walls and no second valve.
mod coupling {
    use super::super::ducts::IntakeDucts;
    use super::super::*;
    use crate::bench::EnginePreset;
    use crate::environment::Environment;
    use crate::physics::gas_duct::{GasDuct, Primitive};
    use crate::physics::gas_junction::GasNetwork;

    const PRESSURE: f64 = 101_325.0;
    const TEMPERATURE: f64 = 300.0;

    /// A pipe `length` long in `cells` cells behind a valve of effective area
    /// `area`, the cylinder full of the pipe's gas at `crank`, turning at
    /// `omega`.
    fn rig(
        length: f64,
        cells: usize,
        area: f64,
        geometry: CylinderGeometry,
        crank: f64,
        omega: f64,
    ) -> GasIntake {
        let block = EnginePreset::cross_plane_v8().block(Environment::default());
        let coarse = Grid {
            cell_length: 0.04,
            cfl: 0.8,
        };
        let mut rig = GasIntake::new(&block, 48_000.0, coarse);
        let pipe = std::f64::consts::PI * 0.02 * 0.02;
        let mut network = GasNetwork::new(rig.gas);
        let duct = network.add_duct(GasDuct::new(length, &vec![pipe; cells + 1], rig.gas));
        let valve = network.add_valve((duct, End::Left));
        rig.ducts = IntakeDucts {
            network,
            valves: vec![valve],
            runners: vec![duct],
            throttles: Vec::new(),
            chamber: None,
            places: Vec::new(),
            box_ducts: Vec::new(),
            mouths: Vec::new(),
            supply: None,
            ducts: Vec::new(),
        };
        // Seat-limited, so the area is the same all the time it is open.
        rig.valve.open_angle = 0.1;
        rig.valve.duration = CYCLE_ANGLE - 0.2;
        rig.valve.max_lift = 100.0;
        rig.valve.diameter = (4.0 * area / std::f64::consts::PI).sqrt();
        rig.valve.count = 1;
        rig.valve.discharge_coefficient = 1.0;
        rig.geometry = geometry;
        rig.frame.exhaust_flow.fill(0.0);
        rig.frame.wall_loss.fill(0.0);
        rig.crank = crank;
        rig.omega = omega;
        let volume = geometry.safe_volume(crank);
        let mass = PRESSURE * volume / (rig.gas.r(0.0) * TEMPERATURE);
        rig.cylinders = vec![Reservoir {
            open: true,
            mass,
            energy: mass * rig.gas.internal_energy(TEMPERATURE, 0.0),
            volume,
            ..Reservoir::default()
        }];
        rig
    }

    /// With the piston still, no wave can gain: the cylinder and pipe are a
    /// closed box. The acoustic energy is quadratic in disturbances of 200 Pa
    /// on 101 kPa, so what that form leaves out is of order 0.2 %, and the
    /// half substep between the pressure and velocity samples is smaller; 1 %
    /// covers both. The lag made it grow severalfold in the half second.
    #[test]
    fn a_held_open_valve_does_not_feed_the_waves() {
        const PULSE: f64 = 200.0;
        for volume in [0.06e-3, 0.35e-3, 0.65e-3] {
            for area in [2.0e-4, 4.0e-4, 8.0e-4] {
                // At bottom dead centre with a compression ratio of 2, the
                // cylinder holds its bore times its stroke, taken twice.
                let side = (volume * 2.0 / std::f64::consts::PI).cbrt();
                let geometry = CylinderGeometry::new(side, side, 2.0 * side, 2.0);
                // Half a metre of pipe in the 20 mm cells the engines run.
                let (length, cells) = (0.5, 25);
                let mut rig = rig(length, cells, area, geometry, std::f64::consts::PI, 0.0);
                let volume = geometry.safe_volume(std::f64::consts::PI);
                let duct = rig.ducts.runners[0];
                let gas = rig.gas;
                let gamma = gas.gamma(TEMPERATURE, 0.0);
                let density = gas.density(PRESSURE, TEMPERATURE, 0.0);
                for i in 0..cells {
                    let x = (i as f64 + 0.5) / cells as f64;
                    let p = PRESSURE + PULSE * (0.5 * std::f64::consts::PI * x).sin().powi(2);
                    rig.ducts.network.duct_mut(duct).set_cell(
                        i,
                        Primitive {
                            density: density * (p / PRESSURE).powf(1.0 / gamma),
                            velocity: 0.0,
                            pressure: p,
                            burned_fraction: 0.0,
                        },
                    );
                }
                let stiffness = gamma * PRESSURE;
                let energy = |rig: &GasIntake| {
                    let pipe = rig.ducts.network.duct(duct);
                    let waves: f64 = (0..cells)
                        .map(|i| {
                            let w = pipe.cell(i);
                            let p = w.pressure - PRESSURE;
                            pipe.cell_area(i)
                                * pipe.dx()
                                * (0.5 * p * p / stiffness
                                    + 0.5 * density * w.velocity * w.velocity)
                        })
                        .sum();
                    let p = rig.state(&rig.cylinders[0]).pressure - PRESSURE;
                    waves + 0.5 * p * p * volume / stiffness
                };
                let totals = |rig: &GasIntake| {
                    let c = rig.cylinders[0];
                    [
                        c.mass + rig.ducts.network.total_mass(),
                        c.energy + rig.ducts.network.total_energy(),
                    ]
                };
                let (start, held) = (energy(&rig), totals(&rig));
                let mut most: f64 = 0.0;
                while rig.time < 0.5 {
                    rig.substep().unwrap();
                    most = most.max(energy(&rig));
                }
                println!(
                    "{:.2} L, {:.0} cm2: at most {:.3}, at the end {:.3}",
                    volume * 1e3,
                    area * 1e4,
                    most / start,
                    energy(&rig) / start
                );
                assert!(
                    most < 1.01 * start,
                    "{volume:e} m3, {area:e} m2: {}",
                    most / start
                );
                for (now, was) in totals(&rig).iter().zip(held) {
                    assert!((now / was - 1.0).abs() < 1e-9, "{now} from {was}");
                }
            }
        }
    }

    /// The pressure of the cylinder at `times`, the piston going once round
    /// from bottom dead centre, its pipe in `cells` cells.
    fn turned(rpm: f64, cells: usize, times: &[f64]) -> Vec<f64> {
        let geometry = CylinderGeometry::new(0.092, 0.0752, 0.141, 12.0);
        let omega = rpm / 60.0 * std::f64::consts::TAU;
        let mut rig = rig(0.1, cells, 8.0e-4, geometry, std::f64::consts::PI, omega);
        let mut record = vec![(0.0, PRESSURE)];
        while rig.time < times[times.len() - 1] || record.len() < 4 {
            rig.substep().unwrap();
            record.push((rig.time, rig.state(&rig.cylinders[0]).pressure));
        }
        // Cubic between substeps, far finer than what is being compared.
        times
            .iter()
            .map(|&t| {
                let after = record.partition_point(|r| r.0 < t);
                let first = after.saturating_sub(2).min(record.len() - 4);
                let four = &record[first..first + 4];
                four.iter()
                    .enumerate()
                    .map(|(i, &(ti, p))| {
                        four.iter()
                            .enumerate()
                            .filter(|&(j, _)| j != i)
                            .fold(p, |p, (_, &(tj, _))| p * (t - tj) / (ti - tj))
                    })
                    .sum()
            })
            .collect()
    }

    /// The substep follows the cells, so halving both quarters the error of a
    /// second-order solve and only halves that of one with a lag. Halving the
    /// substep on fixed cells would not do: the pipe scheme's own error then
    /// falls at first order, however the valve is coupled. Three is between
    /// two and four, below four by what the orifice's kink where the flow
    /// turns can cost.
    #[test]
    fn a_moving_piston_is_followed_at_second_order() {
        for rpm in [3_000.0, 7_000.0] {
            let turn = 60.0 / rpm;
            let times: Vec<f64> = (1..=200).map(|i| turn * f64::from(i) / 200.0).collect();
            let [full, half, quarter] = [10, 20, 40].map(|cells| turned(rpm, cells, &times));
            let apart = |a: &[f64], b: &[f64]| {
                a.iter()
                    .zip(b)
                    .map(|(a, b)| (a - b).powi(2))
                    .sum::<f64>()
                    .sqrt()
            };
            let (coarse, fine) = (apart(&full, &half), apart(&half, &quarter));
            println!(
                "{rpm} rpm: ratio {:.2}, {coarse:.3e} to {fine:.3e}",
                coarse / fine
            );
            assert!(coarse / fine > 3.0, "{rpm} rpm: ratio {}", coarse / fine);
        }
    }
}

/// Held 1000 Pa above the still air in it, the supply sends a wave of that
/// height into its duct. The gas at that end moves at u = 1000 / (rho c)
/// = 1000 / (1.177 * 347) = 2.4 m/s, and its static pressure is the
/// reservoir's less rho u^2 / 2 = 3.5 Pa: 996.5 Pa above the air.
#[test]
fn a_held_supply_sends_its_pressure_into_its_duct() {
    let mut ducts = build(
        &system(ThrottleLayout::Single { bore: 0.070 }),
        &row(4),
        SPACING,
        AIR,
        AMBIENT,
        Grid::default(),
        true,
    );
    let id = ducts.supply.expect("a supply");
    ducts.set_supply(AMBIENT.pressure + 1000.0, AMBIENT.temperature);
    // One substep, before anything comes back from the other end.
    ducts.network.advance(1.0e-7).unwrap();
    let rise = ducts.network.duct(id).end_state(End::Right).pressure - AMBIENT.pressure;
    assert!((rise - 996.5).abs() < 5.0, "{rise} Pa");
}
