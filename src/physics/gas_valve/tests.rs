use super::*;
use crate::physics::gas_duct::{Boundary, End, GasDuct, Ideal};
use crate::physics::gas_junction::GasNetwork;

const GAS: Ideal = Ideal {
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

/// A cylinder of fixed volume blowing down through an opening valve.
struct Blowdown {
    /// Height and time of the first pressure peak at 0.42 m [Pa, s].
    peak: (f64, f64),
    /// Cylinder pressure at the end [Pa].
    left: f64,
}

fn blowdown(cells: usize) -> Blowdown {
    const VOLUME: f64 = 0.5e-3;
    const PROBE: f64 = 0.42;
    let cv = GAS.gas_constant / (GAS.gamma - 1.0);
    let mut network = GasNetwork::new(GAS);
    let pipe = network.add_duct(GasDuct::new(0.45, &vec![PIPE; cells + 1], GAS));
    network.duct_mut(pipe).fill(still(P0, 700.0));
    network.duct_mut(pipe).set_boundary(
        End::Right,
        Boundary::Open {
            pressure: P0,
            temperature: 300.0,
            burned_fraction: 0.0,
        },
    );
    let valve = network.add_valve((pipe, End::Left));

    // Mass, internal energy and burnt mass in the cylinder.
    let mass = 6.0 * P0 * VOLUME / (GAS.gas_constant * 1900.0);
    let mut held = [mass, mass * cv * 1900.0, mass];
    let totals = |network: &GasNetwork, held: [f64; 3], gone: [f64; 3]| {
        [
            network.total_mass() + held[0] + gone[0],
            network.total_energy() + held[1] + gone[1],
            network.total_burned_mass() + held[2] + gone[2],
        ]
    };
    let mut gone = [0.0; 3];
    let start = totals(&network, held, gone);

    let dx = 0.45 / cells as f64;
    let below = (PROBE / dx - 0.5) as usize;
    let weight = PROBE / dx - 0.5 - below as f64;
    let mut time = 0.0_f64;
    let mut peak = (P0, 0.0);
    let mut peaked = false;
    while time < 5e-3 {
        let temperature = held[1] / (held[0] * cv);
        let pressure = held[0] * GAS.gas_constant * temperature / VOLUME;
        network.set_cylinder(
            valve,
            ValveCylinder {
                pressure,
                temperature,
                burned_fraction: held[2] / held[0],
            },
        );
        let lift = (std::f64::consts::FRAC_PI_2 * (time / 3e-3).min(1.0)).sin();
        network.set_valve_area(valve, 5e-4 * lift * lift);
        let h = network.advance(5e-3 - time).unwrap();
        time += h;
        let flow = network.valve_flow(valve);
        let exit = network.end_flux((pipe, End::Right));
        for (k, (out, leaving)) in [
            (flow.mass, exit.mass),
            (flow.energy, exit.energy),
            (flow.burned, exit.burned),
        ]
        .into_iter()
        .enumerate()
        {
            held[k] -= out * h;
            gone[k] += leaving * h;
        }

        let duct = network.duct(pipe);
        let probe =
            (1.0 - weight) * duct.cell(below).pressure + weight * duct.cell(below + 1).pressure;
        if !peaked {
            if probe > peak.0 {
                peak = (probe, time);
            } else if probe - P0 < 0.9 * (peak.0 - P0) && peak.0 > 1.2 * P0 {
                peaked = true;
            }
        }
    }
    assert!(peaked, "no peak found: {peak:?}");
    for (now, then) in totals(&network, held, gone).iter().zip(start) {
        assert_close(*now, then, 1e-12, "cylinder, pipe and exhausted total");
    }
    Blowdown {
        peak,
        left: held[0] * GAS.gas_constant * held[1] / (held[0] * cv) / VOLUME,
    }
}

#[test]
fn blowdown_conserves_and_its_first_peak_converges_with_the_grid() {
    let runs: Vec<Blowdown> = [23, 45, 90, 180, 360].map(blowdown).into();
    for (cells, run) in [23, 45, 90, 180, 360].iter().zip(&runs) {
        println!(
            "blowdown, {cells} cells: first peak {:.1} Pa at {:.4} ms, cylinder ends at {:.1} Pa",
            run.peak.0,
            run.peak.1 * 1e3,
            run.left
        );
    }
    let change: Vec<f64> = runs
        .windows(2)
        .map(|r| (r[1].peak.0 - r[0].peak.0).abs() / r[1].peak.0)
        .collect();
    println!("relative change of the peak with each halving: {change:?}");
    assert!(change[change.len() - 1] < change[0], "{change:?}");
    assert!(change[change.len() - 1] < 0.01, "{change:?}");
}

#[test]
fn a_valve_all_but_shut_leaves_a_wall() {
    // The last substep before a cam closes can have an area of 1e-19 m^2, so
    // the flow through it is lost in the round-off of the wall pressure.
    for step in 0..400 {
        let speed = 0.01 * f64::from(step) - 2.0;
        for outward in [-1.0, 1.0] {
            let mut inside = still(99_579.0, 890.0);
            inside.velocity = speed;
            for pressure in [0.99 * inside.pressure, 1.01 * inside.pressure] {
                let (flux, face) = valve_end(
                    &GAS,
                    &inside,
                    &cylinder(pressure, 734.0),
                    2e-19,
                    PIPE,
                    outward,
                );
                assert!(
                    (face.pressure / inside.pressure - 1.0).abs() < 0.01,
                    "{speed} m/s: face at {} Pa",
                    face.pressure
                );
                assert!(flux.mass.abs() < 1e-12, "{speed} m/s: {}", flux.mass);
            }
        }
    }
}
