use super::*;
use crate::physics::gas_duct::{Boundary, End, GasDuct};
use crate::physics::gas_junction::GasNetwork;

const GAS: Gas = Gas {
    gamma: 1.35,
    gas_constant: 287.0,
};
const P0: f64 = 101_325.0;
/// A 38 mm pipe [m^2].
const PIPE: f64 = 1.134e-3;

fn still(pressure: f64, temperature: f64) -> Primitive {
    Primitive {
        density: GAS.density(pressure, temperature),
        velocity: 0.0,
        pressure,
        burned_fraction: 0.0,
    }
}

fn assert_close(actual: f64, expected: f64, relative: f64, what: &str) {
    let error = (actual - expected).abs() / expected.abs();
    assert!(
        error <= relative,
        "{what}: {actual} against {expected}, relative error {error:e}"
    );
}

/// The textbook isentropic orifice, from stagnation state down to `back`.
fn orifice(area: f64, pressure: f64, temperature: f64, back: f64) -> (f64, bool) {
    let g = GAS.gamma;
    let critical = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
    let ratio = back / pressure;
    let flow = if ratio <= critical {
        g.sqrt() * (2.0 / (g + 1.0)).powf((g + 1.0) / (2.0 * (g - 1.0)))
    } else {
        (2.0 * g / (g - 1.0) * (ratio.powf(2.0 / g) - ratio.powf((g + 1.0) / g))).sqrt()
    };
    let mass = area * pressure / (GAS.gas_constant * temperature).sqrt() * flow;
    (mass, ratio <= critical)
}

fn cylinder(pressure: f64, temperature: f64) -> ValveCylinder {
    ValveCylinder {
        pressure,
        temperature,
        burned_fraction: 1.0,
    }
}

#[test]
fn flow_into_the_duct_is_the_isentropic_orifice() {
    let inside = still(P0, 600.0);
    let area = 0.15 * PIPE;
    for (pressure, choked) in [(1.2 * P0, false), (6.0 * P0, true)] {
        for outward in [-1.0, 1.0] {
            let (flux, face) = valve_end(
                &GAS,
                &inside,
                &cylinder(pressure, 1900.0),
                area,
                PIPE,
                outward,
            );
            let (mass, is_choked) = orifice(area, pressure, 1900.0, face.pressure);
            assert_eq!(is_choked, choked);
            assert_close(-outward * flux.mass, mass, 1e-10, "mass flow");
            // Adiabatic: the cylinder's enthalpy arrives with its mass.
            let cp = GAS.gamma * GAS.gas_constant / (GAS.gamma - 1.0);
            assert_close(flux.energy, flux.mass * cp * 1900.0, 1e-12, "enthalpy");
            assert_eq!(flux.burned, flux.mass);
            // And the duct's own wave is satisfied.
            let speed = GAS.wave_velocity_jump(&inside, face.pressure);
            assert_close(-outward * face.velocity, speed, 1e-12, "wave");
        }
    }
}

#[test]
fn flow_into_the_cylinder_is_the_isentropic_orifice() {
    let area = 0.15 * PIPE;
    let cp = GAS.gamma * GAS.gas_constant / (GAS.gamma - 1.0);
    for (upstream, choked) in [(1.2, false), (6.0, true)] {
        for outward in [-1.0, 1.0] {
            let inside = still(upstream * P0, 700.0);
            let (flux, face) = valve_end(&GAS, &inside, &cylinder(P0, 1900.0), area, PIPE, outward);
            let temperature = GAS.temperature(face.pressure, face.density);
            let total = temperature + 0.5 * face.velocity.powi(2) / cp;
            let stagnation =
                face.pressure * (total / temperature).powf(GAS.gamma / (GAS.gamma - 1.0));
            let (mass, is_choked) = orifice(area, stagnation, total, P0);
            assert_eq!(is_choked, choked);
            assert_close(outward * flux.mass, mass, 1e-10, "mass flow");
            assert_close(flux.energy, flux.mass * cp * total, 1e-12, "enthalpy");
            // The duct's gas goes, not the cylinder's.
            assert_eq!(flux.burned, 0.0);
        }
    }
}

#[test]
fn a_valve_as_wide_as_the_duct_chokes_the_duct_entry() {
    let inside = still(P0, 600.0);
    let (_, face) = valve_end(
        &GAS,
        &inside,
        &cylinder(30.0 * P0, 1900.0),
        PIPE,
        PIPE,
        -1.0,
    );
    let sound = GAS.sound_speed(face.pressure, face.density);
    assert_close(face.velocity, sound, 1e-12, "sonic entry");
}

#[test]
fn a_shut_valve_is_exactly_a_closed_end() {
    let start = |duct: &mut GasDuct| {
        for i in 0..duct.cells() {
            let x = i as f64 / duct.cells() as f64;
            let mut w = still(P0 * (1.5 + (7.0 * x).sin()), 700.0);
            w.velocity = 90.0 * (5.0 * x).cos();
            duct.set_cell(i, w);
        }
    };
    let mut alone = GasDuct::new(0.45, &[PIPE; 46], GAS);
    start(&mut alone);
    let mut network = GasNetwork::new(GAS);
    let id = network.add_duct(GasDuct::new(0.45, &[PIPE; 46], GAS));
    start(network.duct_mut(id));
    let valve = network.add_valve((id, End::Left));
    network.set_cylinder(valve, cylinder(6.0 * P0, 1900.0));
    for _ in 0..500 {
        alone.step(2e-5).unwrap();
        network.step(2e-5).unwrap();
    }
    for i in 0..alone.cells() {
        assert_eq!(network.duct(id).cell(i), alone.cell(i));
    }
    assert_eq!(network.valve_flow(valve), ValveFlow::default());
}
