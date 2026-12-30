//! Whole engines. Each tolerance is argued where it is set.

use std::f64::consts::PI;

use super::cylinder::rings::PistonRings;
use super::*;
use crate::bench::EnginePreset;
use crate::environment::Environment;
use crate::physics::cylinder::{deg, CylinderGeometry};
use crate::physics::engine_block::FiringOrder;
use crate::physics::gas_duct::Wall;
use crate::physics::plumbing::{
    Collector, ExhaustSystem, IntakeSystem, PipeSection, ThrottleLayout,
};
use crate::physics::thermodynamics::{CylinderModel, ValveEvent};

const RATE: f64 = 48_000.0;

/// A preset's block after its control unit has run at `rpm`, full throttle.
fn warmed(preset: &EnginePreset, rpm: f64) -> EngineBlock {
    let mut block = preset.block(Environment::default());
    for _ in 0..600 {
        block.update(1.0 / 240.0, rpm);
    }
    block
}

fn s65() -> EnginePreset {
    EnginePreset::from_file("engines/bmw_s65.toml").unwrap()
}

fn engine(block: &EngineBlock, rate: f64, rpm: f64) -> GasEngine {
    let mut engine = GasEngine::new(block, rate, Grid::default()).unwrap();
    engine.set_rpm(rpm);
    engine
}

/// Runs until `cycles` engine cycles have been completed.
fn run(engine: &mut GasEngine, cycles: u64) {
    let (intake, exhaust) = engine.mouths();
    let (mut intake, mut exhaust) = (vec![0.0; intake], vec![0.0; exhaust]);
    while engine.cycles() < cycles {
        engine.next_sample(&mut intake, &mut exhaust).unwrap();
    }
}

fn trapped(engine: &GasEngine) -> Vec<f64> {
    let last = |c: &GasCylinder| c.last_cycle().unwrap().trapped_mass;
    engine.cylinders().iter().map(last).collect()
}

/// An engine of one bank a cylinder, so that nothing is shared: each has an
/// open trumpet of its own length, a primary and a tailpipe.
fn separate(model: CylinderModel, sequence: &[u8], runners: &[(f64, f64)]) -> EngineBlock {
    let firing = FiringOrder::new(sequence, &|number| number - 1);
    let mut block = EngineBlock::new(model, firing, Environment::default());
    let widest = runners.iter().fold(0.0_f64, |d, r| d.max(r.1));
    block.intake_system = IntakeSystem {
        runners: runners
            .iter()
            .map(|&(length, d)| PipeSection::from_diameter(length, d, 300.0))
            .collect(),
        plenum_volume: 0.0,
        throttle: ThrottleLayout::IndividualBodies { bore: 1.2 * widest },
        airbox: None,
        snorkel: None,
        filter_box: None,
        tube: None,
        trumpet_flanged: true,
    };
    let primary = PipeSection::from_diameter(0.4, 0.040, 700.0);
    let mut exhaust = ExhaustSystem::open_headers(
        vec![primary; sequence.len()],
        Collector::from_diameter(1, 0.040, 0.05),
    );
    exhaust.tailpipe = PipeSection::from_diameter(0.3, 0.040, 600.0);
    block.exhaust = exhaust;
    block.rebuild_exhaust_banks();
    block.rebuild_intake_throttle();
    block
}

fn motored() -> CylinderModel {
    CylinderModel {
        fuel_cut: true,
        ..CylinderModel::default()
    }
}

#[test]
fn the_whole_engine_keeps_its_books() {
    // The silencers' packing soaks up heat that the network does not report,
    // and so do the pipe walls: both are left out, the rest of the S65 stays.
    let mut preset = s65();
    preset.exhaust.silencers.clear();
    let block = warmed(&preset, 4000.0);
    let mut engine = engine(&block, RATE, 4000.0);
    let adiabatic = Wall {
        friction_factor: 0.02,
        heat_transfer_coefficient: 0.0,
        temperature: 300.0,
    };
    for info in &engine.intake.ducts {
        engine
            .intake
            .network
            .duct_mut(info.duct)
            .set_wall(adiabatic);
    }
    for info in &engine.exhaust.ducts {
        engine
            .exhaust
            .network
            .duct_mut(info.duct)
            .set_wall(adiabatic);
    }
    let start = engine.balance();
    run(&mut engine, 10);
    let end = engine.balance();

    let mass_in = end.mass_in - start.mass_in;
    let heat = end.heat - start.heat;
    let gained = end.energy - start.energy;
    let expected = (end.energy_in - start.energy_in) + heat
        - (end.wall_heat - start.wall_heat)
        - (end.work - start.work);
    let mass_error = end.mass - start.mass - mass_in;
    let energy_error = gained - expected;
    println!(
        "mass in {mass_in:.6e} kg, error {mass_error:.2e}; heat {heat:.6e} J, \
         gained {gained:.6e} J, error {energy_error:.2e}"
    );
    // What went through the engine: each cylinder's last charge, ten times.
    // The net through the mouths is only what the pipes and cylinders hold
    // more or less than at the start.
    let through = 10.0 * trapped(&engine).iter().sum::<f64>();
    // Ten cycles draw some 40 g and release some 100 kJ, in about 1e5 steps of
    // which each leaves a few times 1e-16 of what it holds behind: 1e-9 of the
    // throughput is far above that and far below any term left out.
    assert!(through > 0.02 && heat > 5e4, "the engine did not run");
    assert!(mass_error.abs() < 1e-9 * through, "mass");
    assert!(energy_error.abs() < 1e-9 * heat, "energy");
    assert_eq!(engine.clamped(), 0);
}

#[test]
fn a_motored_engine_settles_and_its_cylinders_follow_their_plumbing() {
    let sequence = [1, 3, 4, 2];
    let alike = separate(motored(), &sequence, &[(0.3, 0.042); 4]);
    let lengths = [(0.2, 0.042), (0.3, 0.042), (0.4, 0.042), (0.5, 0.042)];
    let unlike = separate(motored(), &sequence, &lengths);
    let spread = |m: &[f64]| {
        let high = m.iter().copied().fold(f64::MIN, f64::max);
        let low = m.iter().copied().fold(f64::MAX, f64::min);
        (high - low) / low
    };
    for (block, symmetric) in [(alike, true), (unlike, false)] {
        let mut engine = engine(&block, RATE, 3000.0);
        run(&mut engine, 14);
        let before = trapped(&engine);
        run(&mut engine, 15);
        let after = trapped(&engine);
        println!(
            "symmetric {symmetric}: {after:?}, spread {:.2e}",
            spread(&after)
        );
        // Waves die in a few cycles; 2e-3 is what a pipe still ringing from
        // the start would have to fall below.
        for (a, b) in after.iter().zip(&before) {
            assert!((a / b - 1.0).abs() < 2e-3, "not periodic: {b} then {a}");
        }
        // The crank gets the cylinders' own p dV, pumping loop and all, and
        // nothing besides: over a settled cycle the two counts agree. The
        // cylinders' cycles start at their own valve closings, which the
        // periodicity above makes worth less than a percent.
        let swept = engine.cylinders()[0].model().geometry.displacement();
        let cylinders: f64 = engine
            .cylinders()
            .iter()
            .map(|c| c.last_cycle().unwrap().imep * swept)
            .sum();
        let crank = engine.mean_torque() * 4.0 * PI;
        println!("work: cylinders {cylinders:.3} J, crank {crank:.3} J");
        assert!((crank / cylinders - 1.0).abs() < 0.01);
        // Alike cylinders meet the same pipes, only at steps that fall
        // differently in their cycles: an error of second order in a step of
        // a fifth of a degree, far under 2e-3. A runner 0.1 m longer moves the
        // wave that arrives at valve closing by some 10 degrees.
        if symmetric {
            assert!(spread(&after) < 2e-3);
        } else {
            assert!(spread(&after) > 2e-2);
        }
        assert_eq!(engine.clamped(), 0);
    }
}

#[test]
fn the_coupling_is_second_order_in_time() {
    let block = separate(CylinderModel::default(), &[1], &[(0.3, 0.042)]);
    // On a fixed grid the pipes' own error moves with their Courant number, to
    // first order in the step, and hides the coupling's. So the pipes are held
    // at a step of some 2 us by a tiny CFL number and only the step at which
    // cylinder and pipes exchange is halved.
    let grid = Grid {
        cell_length: 0.08,
        cfl: 0.02,
    };
    let at = |h: f64| {
        let mut engine = GasEngine::new(&block, RATE, grid).unwrap();
        engine.set_rpm(3000.0);
        while engine.cycles() < 3 {
            engine.couple(h).unwrap();
        }
        let last = *engine.cylinders()[0].last_cycle().unwrap();
        [last.imep, last.trapped_mass]
    };
    // The order is the least-squares slope of the change between successive
    // halvings, so that where the valve events happen to fall in one step or
    // another does not decide it.
    let steps = [128e-6, 64e-6, 32e-6, 16e-6, 8e-6];
    let runs = steps.map(at);
    for (k, name) in ["imep", "trapped mass"].iter().enumerate() {
        let changes: Vec<(f64, f64)> = runs
            .windows(2)
            .zip(steps)
            .map(|(pair, h)| {
                let change = (pair[0][k] - pair[1][k]).abs() / runs[4][k];
                (h.log2(), change.log2())
            })
            .collect();
        let n = changes.len() as f64;
        let x = changes.iter().map(|c| c.0).sum::<f64>() / n;
        let y = changes.iter().map(|c| c.1).sum::<f64>() / n;
        let order = changes.iter().map(|c| (c.0 - x) * (c.1 - y)).sum::<f64>()
            / changes.iter().map(|c| (c.0 - x).powi(2)).sum::<f64>();
        println!("{name}: changes (log2) {changes:.2?}, order {order:.2}");
        // Two is the design; a lag anywhere in the exchange would give one. The
        // margin is for the pipes' remaining microseconds.
        assert!(order > 1.6, "{name}: order {order:.2}");
    }
}

#[test]
fn a_slow_engine_with_short_wide_pipes_fills_to_the_ideal() {
    let mut model = motored();
    model.heat.scaling = 0.0;
    // Intake 0 to 200 degrees, exhaust 520 to 700: no overlap, and the intake
    // shuts 20 degrees past bottom dead centre.
    model.valves.intake = ValveEvent::new(deg(0.0), deg(200.0), 0.011, 0.035, 0.65).with_count(2);
    model.valves.exhaust =
        ValveEvent::new(deg(520.0), deg(180.0), 0.011, 0.030, 0.65).with_count(2);
    let mut block = separate(model, &[1], &[(0.08, 0.070)]);
    block.exhaust.primaries = vec![PipeSection::from_diameter(0.08, 0.060, 300.0)];
    block.exhaust.tailpipe = PipeSection::from_diameter(0.05, 0.060, 300.0);
    block.exhaust.collector = Collector::from_diameter(1, 0.060, 0.02);
    let mut engine = engine(&block, RATE, 1000.0);
    run(&mut engine, 6);
    let geometry: CylinderGeometry = block.model.geometry;
    let env = block.environment;
    let r = block.model.gas.mixture.r(0.0);
    let ideal = env.pressure * geometry.safe_volume(deg(200.0)) / (r * env.temperature);
    let got = trapped(&engine)[0];
    println!(
        "trapped {got:.6e} kg, ideal {ideal:.6e} kg, ratio {:.4}",
        got / ideal
    );
    // While the valve shuts the rising piston has to push gas back through an
    // area going to nothing, which holds the cylinder a few kPa over the
    // manifold, and the walls of the pipes and the compression of the residual
    // warm the charge by a few kelvin: 4 percent covers both.
    assert!((got / ideal - 1.0).abs() < 0.04);
}

#[test]
fn a_long_runner_fills_best_where_engelman_puts_it() {
    let mut model = motored();
    model.valves.intake = ValveEvent::new(deg(710.0), deg(230.0), 0.011, 0.035, 0.65).with_count(2);
    model.valves.exhaust =
        ValveEvent::new(deg(500.0), deg(230.0), 0.010, 0.030, 0.65).with_count(2);
    let (length, d) = (0.6, 0.042);
    let block = separate(model, &[1], &[(length, d)]);
    let geometry = block.model.geometry;

    // Engelman: the runner and half the swept volume plus the clearance are a
    // Helmholtz resonator, and filling peaks where it rings 2 to 2.5 times a
    // crank revolution.
    let area = PI * d * d / 4.0;
    let swept = geometry.displacement();
    let volume = 0.5 * swept + swept / (geometry.compression_ratio - 1.0);
    let env = block.environment;
    let sound = (1.4 * 287.0 * env.temperature).sqrt();
    // The flanged mouth adds 0.85 radii.
    let long = length + 0.85 * 0.5 * d;
    let hertz = sound / (2.0 * PI) * (area / (long * volume)).sqrt();
    let (low, high) = (60.0 * hertz / 2.5, 60.0 * hertz / 2.0);

    let speeds: Vec<f64> = (0..=14)
        .map(|i| 0.6 * low + i as f64 * (1.3 * high - 0.6 * low) / 14.0)
        .collect();
    let filling: Vec<f64> = speeds
        .iter()
        .map(|&rpm| {
            let mut engine = engine(&block, RATE, rpm);
            run(&mut engine, 8);
            trapped(&engine)[0]
        })
        .collect();
    let best = (0..speeds.len())
        .max_by(|&a, &b| filling[a].total_cmp(&filling[b]))
        .unwrap();
    for (rpm, mass) in speeds.iter().zip(&filling) {
        println!("{rpm:.0} rpm: {:.1} mg", 1e6 * mass);
    }
    println!(
        "peak {:.0} rpm, Engelman {low:.0} to {high:.0}",
        speeds[best]
    );
    // The rule itself is good to some 10 percent, and the sweep steps by
    // about 6 percent.
    assert!(
        best > 0 && best + 1 < speeds.len(),
        "no peak inside the sweep"
    );
    assert!(speeds[best] > 0.9 * low && speeds[best] < 1.1 * high);
}

#[test]
fn a_fired_s65_settles_at_full_load() {
    for rpm in [3000.0, 7000.0] {
        let block = warmed(&s65(), rpm);
        let mut engine = engine(&block, RATE, rpm);
        run(&mut engine, 14);
        let imep = |e: &GasEngine| -> Vec<f64> {
            e.cylinders()
                .iter()
                .map(|c| c.last_cycle().unwrap().imep)
                .collect()
        };
        let mut before = imep(&engine);
        // Several cycles in a row, so that an engine alternating or wandering
        // does not pass by chance.
        for cycle in 15..=18 {
            run(&mut engine, cycle);
            let after = imep(&engine);
            println!("{rpm} rpm, cycle {cycle}: IMEP {after:.0?}");
            for (a, b) in after.iter().zip(&before) {
                assert!((a / b - 1.0).abs() < 0.005, "{rpm} rpm: {b} then {a}");
            }
            before = after;
        }
        for cylinder in engine.cylinders() {
            let last = cylinder.last_cycle().unwrap();
            assert!(last.heat > 0.0 && last.imep > 5e5, "{rpm} rpm: no fire");
        }
        assert!(engine.mean_torque() > 0.0);
        assert_eq!(engine.clamped(), 0);
    }
}

/// One settled cycle of the check engine: net indicated efficiency, its top
/// crevice volume [m^3], and what of the fuel's energy the crevices cost.
#[derive(Debug, Clone, Copy)]
struct TopLand {
    efficiency: f64,
    volume: f64,
    /// Fuel leaving unburnt by the crevices, and the heat their walls take, as
    /// shares of the trapped fuel and its energy.
    unburnt: f64,
    wall: f64,
    /// Blow-by as a share of the trapped charge.
    blow_by: f64,
}

/// One cylinder of 87.5 by 77 mm at 11:1, port fuelled and stoichiometric
/// (14.7), at full throttle and 1500 rev/min, its top land of `height` and its
/// ring gaps open or `sealed`.
fn check_engine(height: f64, sealed: bool) -> TopLand {
    let mut rings = PistonRings::for_bore(0.0875);
    rings.top_land_height = height;
    if sealed {
        (rings.top_gap, rings.second_gap) = (0.0, 0.0);
    }
    let model = CylinderModel {
        geometry: CylinderGeometry::new(0.0875, 0.077, 0.14, 11.0),
        rings: Some(rings),
        ..CylinderModel::default()
    };
    let block = separate(model, &[1], &[(0.3, 0.042)]);
    let mut engine = engine(&block, RATE, 1500.0);
    run(&mut engine, 12);
    let last = *engine.cylinders()[0].last_cycle().unwrap();
    let energy = last.trapped_fuel * model.fuel_lhv;
    TopLand {
        efficiency: last.work / energy,
        volume: rings.top_volume(0.0875),
        unburnt: last.crevice_unburnt_share(model.air_fuel_ratio),
        wall: last.crevice_heat / energy,
        blow_by: last.blow_by / last.trapped_mass,
    }
}

/// SAE 2014-01-2602 measures 0.10 points of net indicated efficiency lost per
/// 100 mm^3 of hot top-land crevice at 1500 rev/min, up to 0.13 by speed. The
/// band is wider, for an engine that is not theirs.
#[test]
fn a_bigger_top_land_costs_the_published_efficiency() {
    let mut loss = 0.0;
    for sealed in [false, true] {
        let (small, big) = (check_engine(0.003, sealed), check_engine(0.007, sealed));
        let per = 100e-9 / (big.volume - small.volume);
        let points = |a: f64, b: f64| 100.0 * per * (a - b);
        let found = points(small.efficiency, big.efficiency);
        println!(
            "gaps {}: efficiency {:.3} % at {:.0} mm^3, {:.3} % at {:.0} mm^3: {found:.3} \
             points per 100 mm^3; per 100 mm^3, of the fuel: unburnt {:.3} points, crevice \
             wall heat {:.3}; blow-by {:.3} points of the charge; unburnt {:.2} to {:.2} %",
            if sealed { "sealed" } else { "open" },
            100.0 * small.efficiency,
            1e9 * small.volume,
            100.0 * big.efficiency,
            1e9 * big.volume,
            points(big.unburnt, small.unburnt),
            points(big.wall, small.wall),
            points(big.blow_by, small.blow_by),
            100.0 * small.unburnt,
            100.0 * big.unburnt,
        );
        if !sealed {
            loss = found;
        }
    }
    assert!(loss > 0.05 && loss < 0.20, "{loss}");
}

#[test]
fn a_rotary_is_refused_by_its_preset_flag_and_nothing_else() {
    let catalogue = EnginePreset::catalogue()
        .into_iter()
        .chain(EnginePreset::gt3_cup_collection());
    for preset in catalogue {
        let block = preset.block(Environment::default());
        let built = GasEngine::new(&block, RATE, Grid::default());
        assert_eq!(
            block.rotary,
            preset.name == "2-Rotor Wankel",
            "{}",
            preset.name
        );
        assert_eq!(built.err(), block.rotary.then_some(GasEngineError::Rotary));
    }
    // The hardcoded preset says the same as the file.
    assert!(EnginePreset::two_rotor_wankel().rotary);
}

/// Two cylinders apart, on a coarse grid, run for `cycles` after ten to
/// settle: each cycle's IMEP [Pa] and heat released [J], cylinder by cylinder.
fn cycles_of(scatter: bool, rpm: f64, throttle: f64, cycles: u64) -> Vec<Vec<(f64, f64)>> {
    let mut block = separate(CylinderModel::default(), &[1, 2], &[(0.3, 0.042); 2]);
    block.throttle = throttle;
    let grid = Grid {
        cell_length: 0.08,
        cfl: 0.8,
    };
    let mut engine = GasEngine::new(&block, 8_000.0, grid).unwrap();
    engine.set_rpm(rpm);
    engine.set_scatter(scatter);
    run(&mut engine, 10);
    let mut seen = vec![Vec::new(); 2];
    let mut closed: Vec<u64> = engine.cylinders().iter().map(GasCylinder::closed).collect();
    let (mut intake, mut exhaust) = ([0.0; 2], [0.0; 2]);
    while seen.iter().any(|s| (s.len() as u64) < cycles) {
        engine.next_sample(&mut intake, &mut exhaust).unwrap();
        for (i, cylinder) in engine.cylinders().iter().enumerate() {
            if cylinder.closed() != closed[i] {
                closed[i] = cylinder.closed();
                let last = cylinder.last_cycle().unwrap();
                let fuel = last.trapped_fuel * cylinder.model().fuel_lhv;
                assert!(last.heat <= fuel, "{} J out of {fuel} J", last.heat);
                seen[i].push((last.imep, last.heat));
            }
        }
    }
    assert_eq!(engine.clamped(), 0);
    for s in &mut seen {
        s.truncate(cycles as usize);
    }
    seen
}

/// Mean and standard deviation.
fn spread_of(values: &[f64]) -> (f64, f64) {
    let n = values.len() as f64;
    let mean = values.iter().sum::<f64>() / n;
    let square = values.iter().map(|v| (v - mean).powi(2)).sum::<f64>();
    (mean, (square / (n - 1.0)).sqrt())
}

#[test]
fn scattered_cycles_vary_the_work_and_release_the_same_heat() {
    const CYCLES: u64 = 250;
    for (rpm, throttle) in [(4000.0, 1.0), (1500.0, 0.1)] {
        let even = cycles_of(false, rpm, throttle, 20);
        let uneven = cycles_of(true, rpm, throttle, CYCLES);
        assert_eq!(
            uneven,
            cycles_of(true, rpm, throttle, CYCLES),
            "the draws do not repeat"
        );
        assert!(uneven[0] != uneven[1], "the cylinders draw alike");

        let of = |runs: &[Vec<(f64, f64)>], pick: fn(&(f64, f64)) -> f64| -> Vec<f64> {
            runs.iter().flatten().map(pick).collect()
        };
        let n = 2.0 * CYCLES as f64;
        let (still, flat) = spread_of(&of(&even, |c| c.0));
        let (mean, sd) = spread_of(&of(&uneven, |c| c.0));
        let (still_heat, _) = spread_of(&of(&even, |c| c.1));
        let (heat, heat_sd) = spread_of(&of(&uneven, |c| c.1));
        println!(
            "{rpm} rpm, throttle {throttle}: IMEP {still:.0} even, {mean:.0} Pa scattered, \
             CoV {:.4}; heat {still_heat:.2} even, {heat:.2} J scattered",
            sd / mean
        );
        // Three standard errors of the mean, and two parts in a thousand for
        // what the phasing does to the residual and the crevice gas the next
        // charge and the oxidation get.
        assert!((heat - still_heat).abs() < 3.0 * heat_sd / n.sqrt() + 0.002 * still_heat);
        // The work does spread, far past what the even engine's does.
        assert!(sd / mean > 10.0 * flat / still);
    }
}

#[test]
fn the_noise_is_heard_only_when_asked_for_and_threads_change_nothing() {
    let block = warmed(&s65(), 6000.0);
    let grid = Grid {
        cell_length: 0.08,
        cfl: 0.8,
    };
    let mouths = |noise: bool, threads: usize| {
        let mut engine = GasEngine::new(&block, RATE, grid).unwrap();
        engine.set_rpm(6000.0);
        engine.set_noise(noise);
        engine.set_threads(threads);
        let (intake, exhaust) = engine.mouths();
        let (mut intake, mut exhaust) = (vec![0.0; intake], vec![0.0; exhaust]);
        let mut heard = Vec::new();
        for _ in 0..1500 {
            engine.next_sample(&mut intake, &mut exhaust).unwrap();
            heard.extend_from_slice(&exhaust);
            let mouth = engine.exhaust_mouth(0);
            heard.push(mouth.volume_flow);
            assert!(mouth.area > 0.0 && mouth.gas.density > 0.0);
        }
        assert_eq!(engine.clamped(), 0);
        heard
    };
    let quiet = mouths(false, 1);
    assert!(quiet.iter().any(|x| x.abs() > 1e-3), "nothing came out");
    // The same sums in the same order on any number of threads.
    assert!(quiet == mouths(false, 3));
    assert!(quiet != mouths(true, 1));
}

/// The two networks have one set of helpers between them.
#[test]
fn an_engine_runs_on_the_threads_asked_for_in_all() {
    let block = warmed(&s65(), 6000.0);
    let grid = Grid {
        cell_length: 0.08,
        cfl: 0.8,
    };
    let running = |threads: usize| {
        let mut engine = GasEngine::new(&block, RATE, grid).unwrap();
        engine.set_rpm(6000.0);
        engine.set_threads(threads);
        let (intake, exhaust) = engine.mouths();
        let (mut intake, mut exhaust) = (vec![0.0; intake], vec![0.0; exhaust]);
        engine.next_sample(&mut intake, &mut exhaust).unwrap();
        engine.threads()
    };
    assert_eq!(running(3), 3);
    assert_eq!(running(1), 1);
}

/// Left with the exhaust, the crew would never be given the intake's shares,
/// and the next step would wait for them for ever.
#[test]
fn the_helpers_return_to_the_intake_when_the_exhaust_fails() {
    let block = warmed(&s65(), 6000.0);
    let grid = Grid {
        cell_length: 0.08,
        cfl: 0.8,
    };
    let mut engine = GasEngine::new(&block, RATE, grid).unwrap();
    engine.set_rpm(6000.0);
    engine.set_threads(3);
    let (intake, exhaust) = engine.mouths();
    let (mut intake, mut exhaust) = (vec![0.0; intake], vec![0.0; exhaust]);
    engine.next_sample(&mut intake, &mut exhaust).unwrap();
    let helpers = |engine: &GasEngine| {
        (
            engine.intake.network.helpers(),
            engine.exhaust.network.helpers(),
        )
    };
    assert_eq!(helpers(&engine), (2, 0));

    // Gas so fast that a microsecond takes more substeps than are allowed.
    let mut gas = engine.exhaust.network.duct(0).cell(0);
    gas.velocity = 1.0e12;
    engine.exhaust.network.duct_mut(0).set_cell(0, gas);
    assert_eq!(engine.couple(1.0e-6), Err(DuctError::TooManySubsteps));
    assert_eq!(helpers(&engine), (2, 0));
}

/// A sine given over uneven steps comes out as itself, late by the delay the
/// mouth flows have.
#[test]
fn a_cylinder_pressure_arrives_whole_and_as_late_as_the_mouth_flows() {
    const AMPLITUDE: f64 = 1.0e5;
    let delay = OutletResampler::new(RATE).delay();
    for hz in [100.0, 1_000.0, 8_000.0] {
        let mut indicators = Indicators::new(2, RATE);
        let (mut time, mut steps, mut heard) = (0.0, 0u64, 0u64);
        let mut worst = 0.0_f64;
        while heard < 4_800 {
            // Steps of 1.5 to 5 us, as uneven as the pipes' stable ones.
            steps += 1;
            let h = 1.5e-6 + 3.5e-6 * (steps as f64 * 0.618_034).fract();
            time += h;
            let p = AMPLITUDE * (2.0 * PI * hz * time).sin();
            indicators.push(h, [0.0, p]);
            while !indicators.waiting() {
                indicators.pop();
                let at = heard as f64 / RATE - delay;
                // The first milliseconds still have the start in the filter.
                if heard > 200 {
                    let want = AMPLITUDE * (2.0 * PI * hz * at).sin();
                    worst = worst.max((indicators.sample[1] - want).abs());
                }
                assert_eq!(indicators.sample[0], 0.0);
                heard += 1;
            }
        }
        println!("{hz} Hz: worst {:.2e} of the amplitude", worst / AMPLITUDE);
        // Averaging a step's two ends costs (2 pi f h)^2 / 12, half a percent
        // at 8 kHz; a sample's error in the delay would be far over 1 percent.
        assert!(worst < 0.01 * AMPLITUDE, "{hz} Hz: {worst}");
    }
}

/// Peak pressure of each of `cycles` cycles of a lone cylinder that has
/// settled, at 3000 rpm.
fn peaks(scatter: bool, cycles: usize) -> Vec<f64> {
    let block = separate(CylinderModel::default(), &[1], &[(0.3, 0.042)]);
    let mut engine = engine(&block, RATE, 3000.0);
    engine.set_scatter(scatter);
    run(&mut engine, 10);
    let (mut intake, mut exhaust) = (vec![0.0; 1], vec![0.0; 1]);
    // 720 degrees at 3000 rpm are 1920 samples.
    (0..cycles)
        .map(|_| {
            (0..1920).fold(0.0_f64, |peak, _| {
                engine.next_sample(&mut intake, &mut exhaust).unwrap();
                peak.max(engine.cylinder_pressures()[0])
            })
        })
        .collect()
}

#[test]
fn pressure_pulses_differ_only_with_scatter_on() {
    let spread = |p: &[f64]| {
        let high = p.iter().copied().fold(f64::MIN, f64::max);
        let low = p.iter().copied().fold(f64::MAX, f64::min);
        (high - low) / low
    };
    let (alike, unlike) = (peaks(false, 12), peaks(true, 12));
    println!("off {:.2e}, on {:.2e}", spread(&alike), spread(&unlike));
    // Settled cycles differ only in where the steps fall; a drawn burn moves
    // the peak by several percent.
    assert!(alike[0] > 1.0e6, "the cylinder did not fire: {}", alike[0]);
    assert!(spread(&alike) < 5e-3);
    assert!(spread(&unlike) > 2e-2);
}

#[test]
fn cam_phasing_held_where_the_cams_are_changes_nothing() {
    let held: crate::physics::cam::CamPhasing = toml::from_str(
        "intake_range_deg = [72.0, 130.0]\n\
         exhaust_range_deg = [81.0, 129.0]\n\
         slew_deg_per_s = 200.0\n\
         rpm = [3000.0]\n\
         load = [0.5]\n\
         intake_deg = [[115.0]]\n\
         exhaust_deg = [[115.0]]\n",
    )
    .unwrap();
    let run_with = |cam: Option<crate::physics::cam::CamPhasing>| {
        let mut preset = s65();
        preset.cam_phasing = cam;
        let mut block = preset.block(Environment::default());
        for _ in 0..240 {
            block.update(1.0 / 240.0, 3000.0);
        }
        let mut engine = engine(&block, RATE, 3000.0);
        run(&mut engine, 2);
        (engine.torque_trace().to_vec(), trapped(&engine))
    };
    assert_eq!(run_with(Some(held)), run_with(None));
}

/// The coupled engine's cams follow the block's a step at a time, and every
/// cylinder still traps one charge a cycle while they turn.
#[test]
fn the_coupled_engine_turns_its_cams_to_the_blocks() {
    let mut preset = s65();
    preset.cam_phasing = Some(
        toml::from_str(
            "intake_range_deg = [72.0, 130.0]\n\
             exhaust_range_deg = [81.0, 129.0]\n\
             slew_deg_per_s = 200.0\n\
             rpm = [3000.0]\n\
             load = [0.5]\n\
             intake_deg = [[90.0]]\n\
             exhaust_deg = [[100.0]]\n",
        )
        .unwrap(),
    );
    let mut block = preset.block(Environment::default());
    let mut engine = engine(&block, RATE, 3000.0);
    for _ in 0..240 {
        block.update(1.0 / 240.0, 3000.0);
    }
    engine.update(&block);
    let at = |engine: &GasEngine| {
        let valves = engine.cylinders()[0].model().valves;
        [valves.intake_centreline(), valves.exhaust_centreline()]
    };
    let start = at(&engine);
    // Two cycles are 80 ms, in which 200 deg/s turns 16 degrees of the 25.
    let closed: Vec<u64> = engine.cylinders().iter().map(|c| c.closed()).collect();
    run(&mut engine, 2);
    let turned = (start[0] - at(&engine)[0]).to_degrees();
    let expected = 200.0 * engine.time();
    assert!(
        (turned - expected).abs() < 0.1,
        "{turned} against {expected}"
    );
    for (cylinder, before) in engine.cylinders().iter().zip(closed) {
        let done = cylinder.closed() - before;
        assert!((1..=3).contains(&done), "{done} closings in two cycles");
    }
    run(&mut engine, 5);
    let [intake, exhaust] = at(&engine).map(f64::to_degrees);
    assert!((intake - 90.0).abs() < 1e-6 && (exhaust - 100.0).abs() < 1e-6);
}

/// Shutting the intake valve earlier keeps the charge a slow engine would push
/// back out, and loses the charge a fast one is still ramming in.
#[test]
fn an_earlier_intake_closing_fills_a_slow_s65_more_and_a_fast_one_less() {
    let at = |rpm: f64, centre: f64| {
        let mut preset = s65();
        preset.cam_phasing = None;
        let valves = preset.model.valves;
        let (intake, exhaust) = (deg(centre), valves.exhaust_centreline());
        preset.model.valves =
            valves.with_cam_timing(0.5 * (intake + exhaust), 0.5 * (exhaust - intake));
        let mut block = preset.block(Environment::default());
        for _ in 0..600 {
            block.update(1.0 / 240.0, rpm);
        }
        let mut engine = engine(&block, RATE, rpm);
        run(&mut engine, 12);
        let filled = trapped(&engine);
        filled.iter().sum::<f64>() / filled.len() as f64
    };
    for (rpm, sign) in [(2000.0, 1.0), (8300.0, -1.0)] {
        let (early, late) = (at(rpm, 95.0), at(rpm, 125.0));
        println!("{rpm}: early {early:.6e} kg, late {late:.6e} kg");
        assert!(sign * (early / late - 1.0) > 0.01, "{rpm}");
    }
}

/// The S65 with a cam switch of these high lobes, each `open_deg`,
/// `duration_deg`, `lift`.
fn switched(mut preset: EnginePreset, engage: f64, lobes: [[f64; 3]; 2]) -> EnginePreset {
    let [intake, exhaust] = lobes.map(|[open, duration, lift]| {
        format!("{{ open_deg = {open}, duration_deg = {duration}, lift = {lift} }}")
    });
    preset.cam_switch = Some(
        toml::from_str(&format!(
            "engage_rpm = {engage}\nrelease_rpm = {}\n\
             intake_high = {intake}\nexhaust_high = {exhaust}\n",
            engage - 400.0
        ))
        .unwrap(),
    );
    preset
}

/// High lobes that are the S65's own lobes again are the same engine to the
/// last bit, through the change of lobe itself.
#[test]
fn a_switch_between_equal_lobes_changes_nothing() {
    let same = [[707.0, 256.0, 0.0113], [477.0, 256.0, 0.011]];
    for phased in [false, true] {
        let run_with = |fitted: bool| {
            let mut preset = s65();
            if !phased {
                preset.cam_phasing = None;
            }
            if fitted {
                preset = switched(preset, 2500.0, same);
            }
            // Built before the control unit has run, so on the low lobes.
            let mut block = preset.block(Environment::default());
            let mut engine = engine(&block, RATE, 3000.0);
            for _ in 0..240 {
                block.update(1.0 / 240.0, 3000.0);
            }
            engine.update(&block);
            run(&mut engine, 3);
            for cylinder in engine.cylinders() {
                assert_eq!(cylinder.on_high(), [fitted; 2]);
            }
            (engine.torque_trace().to_vec(), trapped(&engine))
        };
        let (with, without) = (run_with(true), run_with(false));
        let torque = |t: &[f64]| t.iter().sum::<f64>() / t.len() as f64;
        println!(
            "phasing {phased}: {} and {} Nm, {:?} and {:?} kg",
            torque(&with.0),
            torque(&without.0),
            with.1,
            without.1
        );
        assert_eq!(with, without);
    }
}

/// Over the switch and back, with and without phasers turning the cams at the
/// same time: every cylinder closes one charge a cycle, stands on the commanded
/// lobes within a cycle, and keeps each high lobe at its ground-in angle to
/// where the low one is wanted.
#[test]
fn the_coupled_engine_switches_lobes_and_keeps_one_charge_a_cycle() {
    // Seven degrees later than the low intake's centre, ten further before TDC
    // than the low exhaust's.
    let high = [[697.0, 290.0, 0.012], [455.0, 280.0, 0.012]];
    let offsets = [7.0, 10.0];
    for phased in [false, true] {
        let mut preset = switched(s65(), 6000.0, high);
        preset.cam_phasing = phased.then(|| {
            toml::from_str(
                "intake_range_deg = [72.0, 130.0]\n\
                 exhaust_range_deg = [81.0, 129.0]\n\
                 slew_deg_per_s = 200.0\n\
                 rpm = [5000.0, 6500.0]\n\
                 load = [0.5]\n\
                 intake_deg = [[95.0, 105.0]]\n\
                 exhaust_deg = [[105.0, 100.0]]\n",
            )
            .unwrap()
        });
        let mut block = warmed(&preset, 5000.0);
        let mut engine = engine(&block, RATE, 5000.0);
        run(&mut engine, 2);
        let (intake, exhaust) = engine.mouths();
        let (mut intake, mut exhaust) = (vec![0.0; intake], vec![0.0; exhaust]);
        let mut closed: Vec<u64> = engine.cylinders().iter().map(|c| c.closed()).collect();
        let mut last = vec![None; closed.len()];
        let mut turned = 0.0;
        // Up, a step along the map with it, then down.
        for (rpm, on_high) in [(6500.0, true), (5000.0, false)] {
            for _ in 0..600 {
                block.update(1.0 / 240.0, rpm);
            }
            assert_eq!(block.switching.unwrap().on_high, [on_high; 2]);
            engine.set_rpm(rpm);
            engine.update(&block);
            let (from, start) = (engine.cycles(), turned);
            while engine.cycles() < from + 6 {
                engine.next_sample(&mut intake, &mut exhaust).unwrap();
                turned += rpm * 6.0 / RATE;
                for (i, cylinder) in engine.cylinders().iter().enumerate() {
                    if turned - start > 720.0 {
                        assert_eq!(cylinder.on_high(), [on_high; 2], "cylinder {i}");
                    }
                    let done = cylinder.closed() - closed[i];
                    if done == 0 {
                        continue;
                    }
                    closed[i] += done;
                    assert_eq!(done, 1);
                    if let Some(at) = last[i] {
                        // The high lobe closes 24 degrees after the low one,
                        // and the phaser turns less than that a cycle.
                        let apart: f64 = turned - at;
                        assert!((apart - 720.0).abs() < 60.0, "cylinder {i}: {apart} deg");
                    }
                    last[i] = Some(turned);
                }
            }
            // A cylinder that has stopped closing has no gap to show it.
            for (i, at) in last.iter().enumerate() {
                assert!(turned - at.unwrap() < 780.0, "cylinder {i}");
            }
            let low = match (phased, on_high) {
                (false, _) => [115.0, 115.0],
                (true, true) => [105.0, 100.0],
                (true, false) => [95.0, 105.0],
            };
            for cylinder in engine.cylinders() {
                let valves = cylinder.model().valves;
                let at = [valves.intake_centreline(), valves.exhaust_centreline()];
                for side in 0..2 {
                    let ground = if on_high { offsets[side] } else { 0.0 };
                    let off = at[side] - deg(low[side]) - deg(ground);
                    assert!(off.abs() < 1e-9, "side {side}: {off} rad");
                }
                // High: 290 and 280 degrees at 0.012 m. Low: the S65's own
                // 256 degrees at 0.0113 m intake and 0.011 m exhaust.
                let (duration, lift) = if on_high {
                    ([290.0, 280.0], [0.012, 0.012])
                } else {
                    ([256.0, 256.0], [0.0113, 0.011])
                };
                for (side, event) in [valves.intake, valves.exhaust].into_iter().enumerate() {
                    assert!(
                        (event.duration - deg(duration[side])).abs() < 1e-12,
                        "side {side}"
                    );
                    assert!((event.max_lift - lift[side]).abs() < 1e-12, "side {side}");
                }
            }
            // An engine built now stands on the block's lobes.
            let built = GasEngine::new(&block, RATE, Grid::default()).unwrap();
            for cylinder in built.cylinders() {
                assert_eq!(cylinder.on_high(), [on_high; 2]);
                assert_eq!(cylinder.model().valves, block.model.valves);
            }
        }
    }
}

/// Short, low lobes fill a slow engine better and long, tall ones a fast one:
/// the reason to carry both.
#[test]
fn the_low_lobe_fills_a_slow_s65_more_and_the_high_lobe_a_fast_one() {
    // Both pairs on 115 degrees either side of TDC.
    let high = [[690.0, 290.0, 0.012], [460.0, 290.0, 0.012]];
    let at = |rpm: f64, on_high: bool| {
        let mut preset = s65();
        preset.cam_phasing = None;
        for (event, open) in [
            (&mut preset.model.valves.intake, 5.0),
            (&mut preset.model.valves.exhaust, 495.0),
        ] {
            event.open_angle = deg(open);
            event.duration = deg(220.0);
            event.max_lift = 0.008;
        }
        // Engaged below the speed run at, or above it.
        let engage = if on_high { 1000.0 } else { 20_000.0 };
        let block = warmed(&switched(preset, engage, high), rpm);
        let mut engine = engine(&block, RATE, rpm);
        run(&mut engine, 12);
        for cylinder in engine.cylinders() {
            assert_eq!(cylinder.on_high(), [on_high; 2]);
        }
        let filled = trapped(&engine);
        filled.iter().sum::<f64>() / filled.len() as f64
    };
    let both = [2000.0, 8000.0].map(|rpm| {
        let (low, high) = (at(rpm, false), at(rpm, true));
        println!("{rpm}: low lobe {low:.6e} kg, high lobe {high:.6e} kg");
        (low, high)
    });
    assert!(both[0].0 / both[0].1 - 1.0 > 0.01, "2000: {both:?}");
    assert!(both[1].1 / both[1].0 - 1.0 > 0.01, "8000: {both:?}");
}

/// The work of the gas on the crank since `engine` was built, from the
/// cylinders' own books and their volumes now [J].
fn crank_work(block: &EngineBlock, engine: &GasEngine) -> f64 {
    let volumes: f64 = engine
        .cylinders()
        .iter()
        .map(|c| c.model().geometry.safe_volume(c.state().cylinder.theta))
        .sum();
    engine.balance().work - block.crankcase_pressure * volumes
}

#[test]
fn a_free_crank_keeps_its_books() {
    let block = warmed(&s65(), 4000.0);
    let mut engine = engine(&block, RATE, 4000.0);
    engine.set_free(0.35);
    engine.set_resisting_torque(300.0);
    let (angle, work) = (engine.angle(), crank_work(&block, &engine));
    let kinetic = |engine: &GasEngine| 0.5 * 0.35 * (engine.rpm() * PI / 30.0).powi(2);
    let start = kinetic(&engine);
    run(&mut engine, 20);
    let totals = engine.crank_totals();
    let gas = crank_work(&block, &engine) - work;
    let resisted = 300.0 * (engine.angle() - angle);
    let gained = kinetic(&engine) - start;
    println!(
        "gas {gas:.6e} J, resisted {resisted:.6e} J, gained {gained:.6e} J, {} rpm",
        engine.rpm()
    );
    // Full load makes some 400 Nm, so the crank has gained speed.
    assert!(gas > 5e4 && gained > 1e3, "the crank did not turn itself");
    assert!((gas - resisted - gained).abs() < 1e-6 * gas);
    assert!((totals.gas_work - gas).abs() < 1e-6 * gas);
    assert!((totals.resisted_work - resisted).abs() < 1e-6 * gas);
    assert!((totals.kinetic_energy - kinetic(&engine)).abs() < 1e-6 * gas);
}

#[test]
fn a_free_crank_with_no_work_coasts_down() {
    let mut engine = engine(&warmed(&s65(), 4000.0), RATE, 100.0 * 30.0 / PI);
    engine.set_free(0.35);
    engine.set_resisting_torque(35.0);
    for _ in 0..100 {
        engine.drive(0.1, 0.0);
    }
    // w^2 = 100^2 - 2 * 35 Nm * 10 rad / 0.35 = 8000.
    assert!((engine.rpm() * PI / 30.0 - 8000.0_f64.sqrt()).abs() < 1e-9);
}

#[test]
fn a_very_heavy_free_crank_runs_as_a_held_one() {
    let block = warmed(&s65(), 2000.0);
    let mut held = engine(&block, RATE, 2000.0);
    let mut free = engine(&block, RATE, 2000.0);
    free.set_free(1e9);
    free.set_resisting_torque(100.0);
    run(&mut held, 5);
    run(&mut free, 5);
    // A few kJ against 2e13 J of kinetic energy: 1e-10 of the speed.
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-6 * b.abs().max(1.0);
    assert!(near(free.rpm(), 2000.0) && near(free.time(), held.time()));
    assert!(free
        .torque_trace()
        .iter()
        .zip(held.torque_trace())
        .all(|(&a, &b)| near(a, b)));
    assert!(trapped(&free)
        .into_iter()
        .zip(trapped(&held))
        .all(|(a, b)| near(a, b)));
}

/// An S65 on fuel of 40 octane knocks in every cylinder every cycle, its
/// integral past one for many steps of each: over two engine cycles that is two
/// counts a cylinder. A diesel's integral passes one too, and counts nothing.
#[test]
fn a_cylinder_counts_one_knock_a_cycle_and_a_diesel_none() {
    let diesel = EnginePreset::from_file("engines/turbodiesel_i4.toml").unwrap();
    for (preset, rpm, each) in [(s65(), 4000.0, 2), (diesel, 2000.0, 0)] {
        let mut block = warmed(&preset, rpm);
        block.model.knock.octane_number = 40.0;
        let mut engine = engine(&block, 8_000.0, rpm);
        let counts = |engine: &GasEngine| -> Vec<u64> {
            engine.cylinders().iter().map(|c| c.knocks()).collect()
        };
        run(&mut engine, 2);
        let before = counts(&engine);
        run(&mut engine, 4);
        for (cylinder, before) in engine.cylinders().iter().zip(before) {
            assert_eq!(cylinder.knocks() - before, each, "{}", preset.name);
            assert_eq!(cylinder.knock_intensity() > 0.0, each > 0);
        }
    }
}

#[test]
fn a_crank_leaves_rest_only_under_a_forward_torque() {
    // 35 Nm / 0.35 kg m^2 = 100 rad/s^2, for 0.01 s.
    assert!((speed_from_rest(35.0, 0.35, 0.01) - 1.0).abs() < 1e-12);
    assert_eq!(speed_from_rest(-1.0, 0.35, 0.01), 0.0);
}
