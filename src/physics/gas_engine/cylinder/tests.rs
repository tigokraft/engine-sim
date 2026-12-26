//! Against exact answers. Each tolerance is argued where it is set.

use std::f64::consts::PI;

use super::rings::{Crankcase, RingGas};
use super::*;
use crate::physics::cylinder::{deg, CylinderGeometry};
use crate::physics::gas_duct::{Boundary, End, GasDuct, Primitive};
use crate::physics::gas_junction::GasNetwork;
use crate::physics::gas_mixture::{GasMixture, GASOLINE};
use crate::physics::scatter::CombustionScatter;
use crate::physics::thermodynamics::{HeatRelease, PortConditions, Rk4Solver};

const OMEGA: f64 = 300.0;

/// No crevices and sealing rings: the exact answers here are for the gas in the
/// chamber alone. The tests of the crevices fit their own.
fn model() -> CylinderModel {
    CylinderModel {
        rings: Some(PistonRings::NONE),
        ..CylinderModel::default()
    }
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
    let burnt = 1.0 - (-wiebe.efficiency_parameter).exp();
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

/// The stock piston of a 92 mm bore with its rings sealing: crevice volume and
/// no blow-by.
fn sealed() -> PistonRings {
    PistonRings {
        top_gap: 0.0,
        second_gap: 0.0,
        ..PistonRings::for_bore(0.092)
    }
}

#[test]
fn a_closed_compression_shares_its_charge_with_the_crevice_as_the_gas_law_says() {
    let mut bare = bare();
    bare.rings = Some(sealed());
    let (bore, stated) = (bare.geometry.bore, bare.geometry);
    let crevice = sealed().top_volume(bore);
    let wall = bare.heat.wall_temperature;
    let mut cylinder = GasCylinder::new(bare, Environment::default(), 0.0);
    let chamber = cylinder.model().geometry;
    // Chamber and crevice together are the volume the compression ratio states.
    close(
        chamber.safe_volume(0.0) + crevice,
        stated.safe_volume(0.0),
        1e-12,
        "clearance volume",
    );

    let mixture = bare.gas.mixture;
    let mut state = *cylinder.state();
    state.cylinder = CylinderState {
        theta: PI,
        temperature: 350.0,
        mass: 1e5 * chamber.safe_volume(PI) / (mixture.r(0.0) * 350.0),
        burned_fraction: 0.0,
    };
    state.latch = cylinder.model().latch(&state.cylinder, OMEGA);
    cylinder.set_state(state);
    let held = |c: &GasCylinder| c.state().cylinder.mass + c.ring_gas().top_mass;
    let total = |c: &GasCylinder| energy(c) + c.ring_gas().energy(&mixture);
    let (mass, start) = (held(&cylinder), total(&cylinder));

    let none = ValveFlow::default();
    for _ in 0..360 {
        cylinder.advance(deg(0.5) / OMEGA, OMEGA, none, none);
    }
    let end = cylinder.state().cylinder;
    let volume = chamber.safe_volume(end.theta);
    let exact = (crevice / wall) / (crevice / wall + volume / end.temperature);
    let share = cylinder.ring_gas().top_mass / held(&cylinder);
    println!(
        "TDC: {share:.6} of the charge in the crevice, exact {exact:.6}; T {:.1} K",
        end.temperature
    );
    // The crevice is held to 1e-12 of the cylinder's mass at every part, and
    // its share is some 1e-1 of that mass or less.
    close(share, exact, 1e-9, "share");
    close(held(&cylinder), mass, 1e-13, "mass");
    // The totals: the tally starts afresh at intake valve close on the way.
    let tally = cylinder.totals();
    let residue = total(&cylinder) - (start - tally.work - tally.wall_heat);
    // Rounding, over 360 steps, against the work of compression.
    assert!(residue.abs() < 1e-10 * tally.work.abs(), "{residue:e} J");
    assert!(
        share > 0.01,
        "a crevice this size holds a percent or more at TDC"
    );
}

#[test]
fn a_piston_of_no_crevice_and_no_gap_is_the_cylinder_without_them() {
    // Zero in every dimension but not `NONE`, so the crevices' own path is run.
    let empty = PistonRings {
        gap_discharge_coefficient: 1.0,
        ..PistonRings::NONE
    };
    let ivc = model().valves.intake.close_angle();
    let run = |rings: PistonRings| {
        let mut model = model();
        model.rings = Some(rings);
        let mut cylinder = trapped(model, ivc, 1e5, 350.0, 0.08);
        let none = ValveFlow::default();
        for _ in 0..600 {
            cylinder.advance(deg(0.5) / OMEGA, OMEGA, none, none);
        }
        cylinder
    };
    let (without, with) = (run(PistonRings::NONE), run(empty));
    let (a, b) = (without.state().cylinder, with.state().cylinder);
    // The same sums written two ways: rounding.
    close(b.temperature, a.temperature, 1e-11, "T");
    close(b.mass, a.mass, 1e-15, "mass");
    close(b.burned_fraction, a.burned_fraction, 1e-11, "x");
    close(with.tally().work, without.tally().work, 1e-11, "work");
    close(with.tally().heat, without.tally().heat, 1e-11, "heat");
    assert_eq!(with.ring_gas().mass(), 0.0);
    assert_eq!(with.ring_gas().returned, 0.0);
    assert_eq!(with.tally().oxidised, 0.0);
    assert_eq!(with.tally().blow_by, 0.0);
}

#[test]
fn ring_gaps_pass_what_the_choked_orifice_formula_gives() {
    let rings = PistonRings::for_bore(0.092);
    let mixture = model().gas.mixture;
    let (wall, pressure, time) = (450.0, 60e5, 1e-5);
    let crankcase = Crankcase {
        pressure: 1e5,
        temperature: 300.0,
    };
    let (r, gamma) = (mixture.r(0.0), mixture.gamma(wall, 0.0));
    // `m = A p sqrt(gamma / (R T)) (2 / (gamma + 1))^((gamma + 1) / (2 (gamma - 1)))`
    let choked = |gap: f64, p: f64| {
        let area = 0.65 * gap * rings.land_clearance;
        area * p
            * (gamma / (r * wall)).sqrt()
            * (2.0 / (gamma + 1.0)).powf((gamma + 1.0) / (2.0 * (gamma - 1.0)))
    };
    // A second land at 20 bar: both gaps choked.
    let between = 20e5;
    let gas = RingGas {
        second_mass: between * rings.second_volume(0.092) / (r * wall),
        temperature: wall,
        ..RingGas::default()
    };
    let passed = gas.passed(&rings, 0.092, &mixture, pressure, 0.0, crankcase, time);
    let top = time * choked(rings.top_gap, pressure);
    let second = time * choked(rings.second_gap, between);
    println!(
        "top gap {:.3} g/s, second {:.3} g/s",
        1e3 * passed.top.mass / time,
        1e3 * passed.second.mass / time
    );
    close(passed.top.mass, top, 1e-12, "top gap");
    close(passed.second.mass, second, 1e-12, "second gap");
    // With the cylinder blown down, the second land's gas comes back up.
    let back = gas.passed(&rings, 0.092, &mixture, 1.2e5, 0.0, crankcase, time);
    assert!(back.top.mass < 0.0);
}

#[test]
fn a_fired_cylinder_with_crevices_converges_at_second_order() {
    let ivc = model().valves.intake.close_angle();
    let span = model().valves.exhaust.open_angle - ivc;
    let at = |steps: u32| {
        let mut model = model();
        model.rings = Some(PistonRings::for_bore(0.092));
        let mut cylinder = trapped(model, ivc, 1e5, 350.0, 0.08);
        let none = ValveFlow::default();
        for _ in 0..steps {
            cylinder.advance(span / f64::from(steps) / OMEGA, OMEGA, none, none);
        }
        cylinder.state().cylinder.temperature
    };
    let fine = at(8192);
    // Over three halvings: between any one pair the error moves with where the
    // corners fall among the steps, and the order with it from 1.7 to 2.9.
    let (coarse, eighth) = ((at(256) - fine).abs(), (at(2048) - fine).abs());
    let order = (coarse / eighth).log2() / 3.0;
    println!("crevices: {coarse:.2e} then {eighth:.2e} K, order {order:.2}");
    // Two is the design; a lag between cylinder and crevice would give one.
    assert!(order > 1.8, "order {order:.2}");
}

#[test]
fn the_oxidation_rate_is_lavoies_in_these_units() {
    // By hand at 1500 K, 10 bar and 1 % O2: p/(RT) = 1e6 / (8.314463 * 1500)
    // = 80.1816 mol/m^3 = 8.01816e-5 mol/cm^3; exp(-12.49) = 3.76411e-6;
    // 6.7e15 * 3.76411e-6 * 0.01 * 8.01816e-5 = 20221 /s.
    let rate = oxidation::decay_rate(1500.0, 10e5, 0.01);
    // Five figures by hand.
    close(rate, 20_221.0, 1e-4, "rate");
}

#[test]
fn returned_charge_goes_within_a_millisecond_hot_and_stays_cold() {
    let left = |t: f64| (-1e-3 * oxidation::decay_rate(t, 40e5, 0.01)).exp();
    let (hot, cold) = (left(1800.0), left(900.0));
    println!("left after 1 ms: {hot:.1e} at 1800 K, {cold:.3} at 900 K");
    assert!(hot < 1e-3);
    assert!(cold > 0.9);
}

#[test]
fn only_lean_products_and_fresh_charge_hold_oxygen() {
    let mixture = GasMixture::new(&GASOLINE, 1.0);
    // Air is 20.946 % O2, and a mole of octane vapour to 59.67 of it makes
    // that 0.20946 * 59.67 / 60.67 = 0.20601.
    close(mixture.oxygen_fraction(0.0), 0.206_01, 1e-4, "fresh");
    assert_eq!(mixture.oxygen_fraction(1.0), 0.0);
    assert_eq!(GasMixture::new(&GASOLINE, 1.2).oxygen_fraction(1.0), 0.0);
    assert!(GasMixture::new(&GASOLINE, 0.8).oxygen_fraction(1.0) > 0.03);
}

#[test]
fn oxidation_neither_makes_nor_loses_mass_or_energy() {
    let mut model = model();
    model.rings = Some(sealed());
    let ivc = model.valves.intake.close_angle();
    let mut cylinder = trapped(model, ivc, 1e5, 350.0, 0.08);
    let mixture = model.gas.mixture;
    let books = |c: &GasCylinder| {
        let (gas, ring) = (c.state().cylinder, c.ring_gas());
        (
            gas.mass + ring.mass(),
            gas.mass * gas.burned_fraction + ring.burned(),
            energy(c) + ring.energy(&mixture),
        )
    };
    let start = books(&cylinder);
    let none = ValveFlow::default();
    for _ in 0..900 {
        cylinder.advance(deg(0.5) / OMEGA, OMEGA, none, none);
    }
    let (end, totals, tally) = (books(&cylinder), *cylinder.totals(), *cylinder.tally());
    println!(
        "{:.3} mg of {:.3} mg oxidised",
        1e6 * tally.oxidised,
        1e6 * start.0
    );
    assert!(tally.oxidised > 0.002 * start.0, "nothing was oxidised");
    // Rounding over 900 steps.
    close(end.0, start.0, 1e-13, "mass");
    let residue = end.2 - (start.2 + totals.heat - totals.wall_heat - totals.work);
    assert!(residue.abs() < 1e-10 * totals.heat, "{residue:e} J");
    // Every kilogram turned to products, by the flame or after it, released
    // the same heat; the products hold the elements the charge held.
    let each =
        model.fuel_lhv * model.combustion.combustion_efficiency() / (1.0 + model.air_fuel_ratio);
    close(totals.heat, (end.1 - start.1) * each, 1e-9, "heat");
}

#[test]
fn a_scattered_burn_neither_makes_nor_loses_fuel_energy() {
    // Lean, so that what burns releases the whole of its heating value bar the
    // combustion efficiency.
    let mut model = model();
    model.air_fuel_ratio = 16.0;
    let efficiency = model.combustion.combustion_efficiency();
    let ivc = model.valves.intake.close_angle();
    let h = deg(0.5) / OMEGA;
    // Idle: little charge, much residual and a ragged burn. Full load: the
    // opposite.
    for (load, p, t, x, cov) in [
        ("idle", 0.45e5, 380.0, 0.25, 0.20),
        ("full load", 1.2e5, 350.0, 0.05, 0.012),
    ] {
        let mut draws = CombustionScatter::default();
        for cycle in 0..100 {
            let mut cylinder = trapped(model, ivc, p, t, x);
            let mass = cylinder.state().cylinder.mass;
            let fuel = mass * (1.0 - x) / 17.0;
            draws.draw(0, cov);
            cylinder.scatter_burn(
                draws.burn_shift(0),
                draws.burn_scale(0),
                draws.deviation(0),
                OMEGA,
            );
            // Shut valves, to just short of the next intake valve close.
            for _ in 0..1438 {
                cylinder.advance(h, OMEGA, ValveFlow::default(), ValveFlow::default());
            }
            assert_eq!(cylinder.clamped(), 0);
            let heat = cylinder.totals().heat;
            let burned = heat / (model.fuel_lhv * efficiency);
            let unburnt = mass * (1.0 - cylinder.state().cylinder.burned_fraction) / 17.0;
            assert!(heat > 0.0, "{load}, cycle {cycle}: no fire");
            assert!(
                heat <= fuel * model.fuel_lhv,
                "{load}, cycle {cycle}: {heat} J from {fuel} kg"
            );
            // Sums of the same terms: rounding, over 1438 steps.
            close(
                burned + unburnt,
                fuel,
                1e-12,
                &format!("{load}, cycle {cycle}"),
            );
        }
    }
}

#[test]
fn both_solvers_burn_the_same_fraction_by_the_exhaust_opening() {
    // Spark 340, duration 60, a = 5, n = 2 and the valve opening at 370:
    // `0.4 + 0.6 * (1 - exp(-5 / 8)) = 0.67884` burnt, rings off. The two
    // work the same heat by different specific heats, so only the fraction.
    let mut model = model();
    model.valves.intake.duration = 0.0;
    model.valves.exhaust.duration = 0.0;
    model.valves.exhaust.open_angle = deg(370.0);
    let mut cylinder = trapped(model, deg(300.0), 1.0e5, 600.0, 0.4);
    let mut state = *cylinder.state();
    let ports = PortConditions::from_environment(&Environment::default(), &model.gas);
    let solver = Rk4Solver::default();
    for _ in 0..150 {
        cylinder.advance(
            deg(1.0) / OMEGA,
            OMEGA,
            ValveFlow::default(),
            ValveFlow::default(),
        );
        state = solver.substep(&model, &state, OMEGA, deg(1.0), &ports);
    }
    let expected = 0.4 + 0.6 * (1.0 - (-5.0_f64 / 8.0).exp());
    close(
        cylinder.state().cylinder.burned_fraction,
        expected,
        1e-9,
        "coupled",
    );
    close(state.cylinder.burned_fraction, expected, 1e-5, "one-way");
}

#[test]
fn a_scattered_burn_where_heat_barely_works_stays_within_its_fuel() {
    // A volume the piston does not move: the work hardly answers to the heat,
    // which is where sizing the heat for a work ran away.
    let mut model = rigid(model());
    model.heat.scaling = 0.0;
    let mut draws = CombustionScatter::default();
    for cycle in 0..100 {
        let mut cylinder = trapped(model, deg(300.0), 1.0e6, 700.0, 0.1);
        let fuel = cylinder.state().latch.fuel_mass * model.fuel_lhv;
        draws.draw(0, 0.3);
        cylinder.scatter_burn(
            draws.burn_shift(0),
            draws.burn_scale(0),
            draws.deviation(0),
            OMEGA,
        );
        for _ in 0..360 {
            cylinder.advance(
                deg(0.5) / OMEGA,
                OMEGA,
                ValveFlow::default(),
                ValveFlow::default(),
            );
        }
        let heat = cylinder.totals().heat;
        assert!(
            heat > 0.0 && heat <= fuel,
            "cycle {cycle}: {heat} of {fuel} J"
        );
    }
}

/// McKenzie's factor belongs to the residual the charge trapped, 0.4 here, not
/// to the burnt fraction that runs on to 0.68 as the flame goes: the one-way
/// solver reads it off the latch, and the coupled one has to agree.
#[test]
fn both_solvers_delay_a_diluted_charges_knock_alike() {
    let mut model = model();
    model.valves.intake.duration = 0.0;
    model.valves.exhaust.duration = 0.0;
    model.valves.exhaust.open_angle = deg(370.0);
    let mut cylinder = trapped(model, deg(300.0), 3.0e5, 650.0, 0.4);
    let mut state = *cylinder.state();
    let ports = PortConditions::from_environment(&Environment::default(), &model.gas);
    let solver = Rk4Solver::default();
    for _ in 0..138 {
        cylinder.advance(
            deg(0.5) / OMEGA,
            OMEGA,
            ValveFlow::default(),
            ValveFlow::default(),
        );
        state = solver.substep(&model, &state, OMEGA, deg(0.5), &ports);
    }
    assert!(state.knock_integral > 0.0);
    // The rate goes as `p^1.7 exp(-3800 K / T_u)` with `T_u` on the isentrope
    // of `p`, about three times the relative error in `p`, which the closed
    // cycle above holds to 2e-4: 6e-4. The coupled solver's midpoint rule
    // against RK4, `(h / L)^2 / 24` for half a degree on the ten over which the
    // rate changes by `e`, adds 1e-4. So 1e-3.
    close(
        cylinder.state().knock_integral,
        state.knock_integral,
        1e-3,
        "knock integral",
    );
    println!("knock integral {}", state.knock_integral);
}
