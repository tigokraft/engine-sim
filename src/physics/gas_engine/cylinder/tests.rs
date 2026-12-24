//! Against exact answers. Each tolerance is argued where it is set.

use std::f64::consts::PI;

use super::*;
use crate::physics::cylinder::{deg, CylinderGeometry};
use crate::physics::gas_duct::{Boundary, End, GasDuct, Primitive};
use crate::physics::gas_junction::GasNetwork;
use crate::physics::thermodynamics::{HeatRelease, PortConditions, Rk4Solver};

const OMEGA: f64 = 300.0;

fn model() -> CylinderModel {
    CylinderModel::default()
}

/// No wall heat and no fuel.
fn bare() -> CylinderModel {
    let mut model = model();
    model.heat.scaling = 0.0;
    model.fuel_cut = true;
    model
}

/// A volume of 50 cc that the piston does not measurably change.
fn rigid(mut model: CylinderModel) -> CylinderModel {
    let mut geometry: CylinderGeometry = model.geometry;
    geometry.compression_ratio = 1.0 + 1e-12;
    geometry.stroke = 5e-5 * 1e-12 / geometry.piston_area();
    model.geometry = geometry;
    model
}

/// A cylinder holding the given gas at `theta`, latched there.
fn trapped(model: CylinderModel, theta: f64, p: f64, t: f64, x: f64) -> GasCylinder {
    let mut cylinder = GasCylinder::new(model, Environment::default(), 0.0);
    let mut state = *cylinder.state();
    state.cylinder = CylinderState {
        theta,
        temperature: t,
        mass: p * model.geometry.safe_volume(theta) / (model.gas.mixture.r(x) * t),
        burned_fraction: x,
    };
    state.latch = model.latch(&state.cylinder, OMEGA);
    cylinder.set_state(state);
    cylinder
}

fn energy(cylinder: &GasCylinder) -> f64 {
    let state = cylinder.state().cylinder;
    let mixture = cylinder.model().gas.mixture;
    state.mass * mixture.internal_energy(state.temperature, state.burned_fraction)
}

/// The temperature holding `u`, by bisection.
fn temperature_of(cylinder: &GasCylinder, u: f64, x: f64) -> f64 {
    let mixture = cylinder.model().gas.mixture;
    let (mut low, mut high) = (50.0, 7000.0);
    for _ in 0..100 {
        let middle = 0.5 * (low + high);
        if mixture.internal_energy(middle, x) > u {
            high = middle;
        } else {
            low = middle;
        }
    }
    low
}

fn close(value: f64, expected: f64, tolerance: f64, what: &str) {
    let error = (value - expected).abs() / expected.abs();
    assert!(
        error <= tolerance,
        "{what}: {value} against {expected}, off by {error:.2e}"
    );
}

/// The isentrope `dT/dtheta = -(R / cv(T)) T V' / V` of the model's gas over
/// one step, by RK4 in far finer steps than the cylinder's.
fn isentrope(model: &CylinderModel, mut t: f64, from: f64, angle: f64) -> f64 {
    let (geometry, mixture) = (model.geometry, model.gas.mixture);
    let slope = |theta: f64, t: f64| {
        -mixture.r(0.0) / mixture.cv(t, 0.0) * t * geometry.dvolume_dtheta(theta)
            / geometry.safe_volume(theta)
    };
    let d = angle / 16.0;
    for i in 0..16 {
        let theta = from + f64::from(i) * d;
        let k1 = slope(theta, t);
        let k2 = slope(theta + 0.5 * d, t + 0.5 * d * k1);
        let k3 = slope(theta + 0.5 * d, t + 0.5 * d * k2);
        let k4 = slope(theta + d, t + d * k3);
        t += d / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    }
    t
}

/// One motored revolution from bottom dead centre: the largest relative error
/// in temperature on the way, and the error on return.
fn motored(steps: u32) -> (f64, f64) {
    let model = bare();
    let none = ValveFlow::default();
    let mut cylinder = trapped(model, PI, 1e5, 350.0, 0.0);
    let mass = cylinder.state().cylinder.mass;
    let angle = 2.0 * PI / f64::from(steps);
    let (mut reference, mut worst) = (350.0, 0.0f64);
    for i in 0..steps {
        cylinder.advance(angle / OMEGA, OMEGA, none, none);
        reference = isentrope(&model, reference, PI + f64::from(i) * angle, angle);
        let t = cylinder.state().cylinder.temperature;
        worst = worst.max((t / reference - 1.0).abs());
    }
    assert_eq!(cylinder.state().cylinder.mass, mass);
    assert_eq!(cylinder.clamped(), 0);
    (
        worst,
        (cylinder.state().cylinder.temperature / 350.0 - 1.0).abs(),
    )
}

#[test]
fn motored_follows_the_isentrope_at_second_order() {
    // The midpoint rule's relative error is of order `dtheta^2`, with a factor
    // of about one for a volume that changes by its own size in a radian: at
    // half a degree 7.6e-5, so 1e-4.
    let (coarse, _) = motored(360);
    let (fine, back) = motored(720);
    println!("isentrope error: {coarse:.3e} at 1 deg, {fine:.3e} at 0.5 deg, back {back:.3e}");
    assert!(fine < 1e-4, "{fine:e}");
    assert!(back < 1e-4, "{back:e}");
    // Second order: a quarter, give or take the next term.
    assert!((3.5..4.5).contains(&(coarse / fine)), "{}", coarse / fine);
}

#[test]
fn heat_at_constant_volume_raises_the_temperature_by_the_energy_balance() {
    let mut model = rigid(model());
    model.heat.scaling = 0.0;
    let none = ValveFlow::default();
    let x0 = 0.1;
    let mut cylinder = trapped(model, deg(300.0), 1.5e6, 700.0, x0);
    let start = energy(&cylinder);
    let fuel = cylinder.state().latch.fuel_mass;
    for _ in 0..360 {
        cylinder.advance(deg(0.5) / OMEGA, OMEGA, none, none);
    }

    let HeatRelease::Spark(wiebe) = model.combustion else {
        panic!("the default is a spark engine");
    };
    let burnt = 1.0 - (-wiebe.diluted(x0).efficiency_parameter).exp();
    let heat = fuel * model.fuel_lhv * wiebe.combustion_efficiency * burnt;
    let x1 = x0 + (1.0 - x0) * burnt;
    let mass = cylinder.state().cylinder.mass;
    let expected = temperature_of(&cylinder, (start + heat) / mass, x1);
    // Nothing here is discretised: the burn is taken from the analytic profile
    // and no work is done, so only rounding and the temperature solve are left.
    close(cylinder.state().cylinder.burned_fraction, x1, 1e-9, "burnt");
    close(cylinder.tally().heat, heat, 1e-9, "heat");
    close(cylinder.state().cylinder.temperature, expected, 1e-9, "T");
    println!("constant volume: {expected:.3} K from 700 K");
}

#[test]
fn filling_an_empty_tank_heats_the_gas_by_gamma() {
    let model = rigid(bare());
    let mixture = model.gas.mixture;
    let t0 = 300.0;
    let mut cylinder = trapped(model, deg(300.0), 100.0, t0, 0.0);
    let m0 = cylinder.state().cylinder.mass;
    let u0 = energy(&cylinder);
    let added = 999.0 * m0;
    let (steps, h) = (1000, 1e-5);
    let rate = added / (f64::from(steps) * h);
    let intake = ValveFlow {
        mass: -rate,
        energy: -rate * mixture.enthalpy(t0, 0.0),
        burned: 0.0,
    };
    for _ in 0..steps {
        cylinder.advance(h, OMEGA, intake, ValveFlow::default());
    }
    let m1 = m0 + added;
    let expected = temperature_of(
        &cylinder,
        (u0 + added * mixture.enthalpy(t0, 0.0)) / m1,
        0.0,
    );
    let t1 = cylinder.state().cylinder.temperature;
    close(cylinder.state().cylinder.mass, m1, 1e-12, "mass");
    close(t1, expected, 1e-9, "T");
    // With constant properties this is `gamma T0`, short by the 0.1 % that was
    // there to start with. The specific heat rises by about 1 % over the
    // rise, which is a quarter of `gamma T0`, so within 1 %.
    let textbook = mixture.gamma(t0, 0.0) * t0;
    close(t1, textbook, 0.01, "gamma T0");
    println!("filling: {t1:.3} K, gamma T0 {textbook:.3} K");
}

#[test]
fn a_fired_cycle_with_given_flows_closes() {
    let model = model();
    let mixture = model.gas.mixture;
    let ivc = model.valves.intake.close_angle();
    let mut cylinder = trapped(model, ivc, 1e5, 350.0, 0.08);
    let (mass0, energy0) = (cylinder.state().cylinder.mass, energy(&cylinder));
    let fuel = cylinder.state().latch.fuel_mass;
    let h = deg(0.5) / OMEGA;
    let (mut drawn, mut expelled, mut enthalpy) = (0.0, 0.0, 0.0);
    for _ in 0..1440 {
        let (inlet, outlet) = cylinder.valve_areas(h, OMEGA);
        let flow = |mass: f64, t: f64, x: f64| ValveFlow {
            mass,
            energy: mass * mixture.enthalpy(t, x),
            burned: mass * x,
        };
        let intake = if inlet > 0.0 {
            flow(-0.035, 320.0, 0.02)
        } else {
            ValveFlow::default()
        };
        let exhaust = if outlet > 0.0 {
            flow(0.035, 1100.0, 0.95)
        } else {
            ValveFlow::default()
        };
        cylinder.advance(h, OMEGA, intake, exhaust);
        drawn -= intake.mass * h;
        expelled += exhaust.mass * h;
        enthalpy -= (intake.energy + exhaust.energy) * h;
    }
    let tally = *cylinder
        .last_cycle()
        .expect("came back to intake valve close");
    assert_eq!(cylinder.clamped(), 0);
    assert_eq!(cylinder.watchdog().resets, 0);
    assert_eq!(cylinder.state().cylinder.theta, ivc);

    // Sums of the same terms in another order: rounding, over 1440 steps.
    let mass = mass0 + drawn - expelled;
    close(cylinder.state().cylinder.mass, mass, 1e-12, "mass");
    close(tally.drawn, drawn, 1e-12, "drawn");
    close(tally.expelled, expelled, 1e-12, "expelled");
    close(tally.enthalpy_in, enthalpy, 1e-10, "enthalpy");
    let balance = energy0 + enthalpy + tally.heat - tally.wall_heat - tally.work;
    let residue = energy(&cylinder) - balance;
    // Against the heat released, the largest term.
    assert!(residue.abs() < 1e-10 * tally.heat, "{residue:e} J");
    close(tally.trapped_fuel, fuel, 1e-15, "fuel");
    close(
        tally.imep,
        tally.work / model.geometry.displacement(),
        1e-15,
        "imep",
    );
    println!(
        "cycle: residue {residue:.2e} J of {:.1} J heat, work {:.1} J, wall {:.1} J",
        tally.heat, tally.work, tally.wall_heat
    );
}

#[test]
fn a_fired_closed_cycle_agrees_with_the_fine_runge_kutta_one() {
    let model = model();
    let ivc = model.valves.intake.close_angle();
    let span = model.valves.exhaust.open_angle - ivc;
    let none = ValveFlow::default();
    let mut cylinder = trapped(model, ivc, 1e5, 350.0, 0.08);

    let solver = Rk4Solver::default();
    let ports = PortConditions::from_environment(&Environment::default(), &model.gas);
    let mut reference = *cylinder.state();
    let steps = (span / deg(0.05)).round() as u32;
    let mut peak = 0.0f64;
    for _ in 0..steps {
        let angle = span / f64::from(steps);
        reference = solver.substep(&model, &reference, OMEGA, angle, &ports);
        peak = peak.max(model.pressure(&reference));
    }

    let steps = (span / deg(0.5)).round() as u32;
    for _ in 0..steps {
        cylinder.advance(span / f64::from(steps) / OMEGA, OMEGA, none, none);
    }
    let tally = cylinder.tally();
    let evo = tally
        .exhaust_opening
        .expect("reached exhaust valve opening");
    // Second order at half a degree: `dtheta^2` is 7.6e-5 radian^2, and the
    // burn and the compression both change on a scale of about a radian.
    close(tally.peak_pressure, peak, 2e-4, "peak pressure");
    close(evo.pressure, model.pressure(&reference), 2e-4, "EVO p");
    close(
        evo.temperature,
        reference.cylinder.temperature,
        2e-4,
        "EVO T",
    );
    close(
        evo.burned_fraction,
        reference.cylinder.burned_fraction,
        1e-9,
        "EVO x",
    );
    println!(
        "closed: peak {:.0} / {peak:.0} Pa, EVO {:.3} / {:.3} K",
        tally.peak_pressure, evo.temperature, reference.cylinder.temperature
    );
}

#[test]
fn the_charge_is_latched_at_the_angle_the_intake_valve_closes() {
    let model = model();
    let ivc = model.valves.intake.close_angle();
    let angle = deg(2.0);
    let mut cylinder = trapped(model, ivc - deg(0.5), 1e5, 350.0, 0.0);
    let m0 = cylinder.state().cylinder.mass;
    let h = angle / OMEGA;
    let intake = ValveFlow {
        mass: -0.05,
        energy: -0.05 * model.gas.mixture.enthalpy(300.0, 0.0),
        burned: 0.0,
    };
    cylinder.advance(h, OMEGA, intake, ValveFlow::default());
    let at_ivc = m0 + 0.05 * h * 0.25;
    let tally = cylinder.tally();
    // The flow is constant and the angle exact: rounding.
    close(tally.trapped_mass, at_ivc, 1e-9, "trapped");
    close(
        cylinder.state().latch.fuel_mass,
        model.trapped_fuel_mass(at_ivc, 0.0),
        1e-9,
        "fuel",
    );
    assert!(cylinder.last_cycle().is_some());
}

/// A cylinder, its valve held open, on a metre of pipe shut at the far end.
#[test]
fn an_oscillation_against_a_long_pipe_does_not_grow() {
    const P0: f64 = 101_325.0;
    let mut model = bare();
    model.heat.scaling = 0.0;
    let mixture = model.gas.mixture;
    let mut network = GasNetwork::new(mixture);
    let pipe = network.add_duct(GasDuct::new(1.0, &[1.134e-3; 101], mixture));
    network
        .duct_mut(pipe)
        .set_boundary(End::Right, Boundary::Closed);
    let gas = network.duct(pipe).gas();
    network.duct_mut(pipe).fill(Primitive {
        density: gas.density(P0, 300.0, 0.0),
        velocity: 0.0,
        pressure: P0,
        burned_fraction: 0.0,
    });
    let valve = network.add_valve((pipe, End::Left));
    network.set_valve_area(valve, 3e-4);
    let mut cylinder = trapped(model, deg(90.0), 1.02 * P0, 301.7, 0.0);

    let totals = |network: &GasNetwork, cylinder: &GasCylinder| {
        let mass = cylinder.state().cylinder.mass;
        [
            network.total_mass() + mass,
            network.total_energy() + energy(cylinder),
        ]
    };
    let start = totals(&network, &cylinder);
    let none = ValveFlow::default();
    let mut flow = none;
    let mut trace = Vec::new();
    let mut time = 0.0;
    let mut steps = 0u32;
    while time < 1.0 {
        let h = network.stable_dt();
        network.set_cylinder(valve, cylinder.predict(h, 0.0, none, flow));
        let taken = network.advance(h).expect("the network solves");
        flow = network.valve_flow(valve);
        cylinder.advance(taken, 0.0, none, flow);
        time += taken;
        steps += 1;
        trace.push((time, cylinder.gas().pressure));
    }
    let swing = |from: f64, to: f64| {
        let window = trace.iter().filter(|(t, _)| *t >= from && *t < to);
        let (low, high) = window.fold((f64::MAX, f64::MIN), |(l, h), (_, p)| {
            (l.min(*p), h.max(*p))
        });
        high - low
    };
    let (first, middle, last) = (swing(0.0, 0.05), swing(0.45, 0.5), swing(0.95, 1.0));
    println!("oscillation: {first:.1}, {middle:.2}, {last:.3} Pa in {steps} steps");
    assert!(first > 500.0, "it did oscillate: {first}");
    assert!(middle <= first && last <= middle, "{first} {middle} {last}");
    for (now, then) in totals(&network, &cylinder).iter().zip(start) {
        close(*now, then, 1e-9, "network and cylinder together");
    }
}
