use super::build::*;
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
    let mut ducts = build(&geometry, 4, AIR, AMBIENT, Grid::default(), false);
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
    let mut ducts = build(&geometry, 1, AIR, AMBIENT, Grid::default(), false);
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
                    let mut ducts = build(&geometry, 4, AIR, AMBIENT, Grid::default(), forced);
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
