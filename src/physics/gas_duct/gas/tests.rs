//! The solver on the cylinder's mixture, against [`GasMixture`] itself.

use super::*;
use crate::physics::gas_duct::{open_end, physical_flux, Boundary, End, GasDuct, State};
use crate::physics::gas_junction::GasNetwork;
use crate::physics::gas_mixture::{Fuel, DIESEL, GASOLINE};
use crate::physics::gas_valve::{valve_end_near, ValveCylinder};

const P0: f64 = 101_325.0;
/// A 38 mm pipe [m^2].
const PIPE: f64 = 1.134e-3;

fn mixture() -> GasMixture {
    GasMixture::new(&GASOLINE, 1.0)
}

/// Gas at `pressure`, `temperature` and burnt fraction `y`, moving at `u`.
fn state(pressure: f64, temperature: f64, y: f64, u: f64) -> Primitive {
    Primitive {
        density: pressure / (mixture().r(y) * temperature),
        velocity: u,
        pressure,
        burned_fraction: y,
    }
}

fn assert_close(actual: f64, expected: f64, relative: f64, what: &str) {
    let error = (actual - expected).abs() / expected.abs();
    assert!(
        error <= relative,
        "{what}: {actual} against {expected}, relative error {error:e}"
    );
}

#[test]
fn the_solver_reads_the_mixtures_polynomials_to_round_off() {
    let fuels: [&Fuel; 2] = [&GASOLINE, &DIESEL];
    let mut worst: f64 = 0.0;
    for (fuel, phi) in fuels.into_iter().zip([0.67, 1.18]) {
        for phi in [phi, 1.0, 2.0] {
            let mixture = GasMixture::new(fuel, phi);
            let gas = Gas::from(&mixture);
            for y in [0.0, 0.3, 1.0] {
                for k in 0..=2000 {
                    let t = 150.0 + 3.0 * f64::from(k);
                    let cp = mixture.cp(t, y);
                    let off = [
                        (gas.r(y) - mixture.r(y)) / mixture.r(y),
                        (gas.cp(t, y) - cp) / cp,
                        // Enthalpy passes through zero: scaled by `cp T`.
                        (gas.enthalpy(t, y) - mixture.enthalpy(t, y)) / (cp * t),
                        (gas.internal_energy(t, y) - mixture.internal_energy(t, y)) / (cp * t),
                    ];
                    for off in off {
                        worst = worst.max(off.abs());
                    }
                }
            }
        }
    }
    println!("largest difference from GasMixture, 150 to 6150 K: {worst:e}");
    assert!(worst < 1e-12, "{worst:e}");
}

#[test]
fn a_churned_duct_holds_the_temperature_its_energy_says() {
    let mixture = mixture();
    let n = 100;
    let mut duct = GasDuct::new(1.0, &vec![PIPE; n + 1], mixture);
    for i in 0..n {
        let x = i as f64 / n as f64;
        duct.set_cell(
            i,
            state(
                P0 * (1.5 + (7.0 * x).sin()),
                900.0 + 600.0 * (3.0 * x).cos(),
                0.5 + 0.5 * (11.0 * x).sin(),
                60.0 * (5.0 * x).sin(),
            ),
        );
    }
    duct.set_wall(crate::physics::gas_duct::Wall {
        friction_factor: 0.02,
        heat_transfer_coefficient: 60.0,
        temperature: 600.0,
    });
    let mut worst: f64 = 0.0;
    for _ in 0..500 {
        duct.step(2e-5).unwrap();
        for i in 0..n {
            let [mass, momentum, energy, _] = duct.state.get(i);
            let w = duct.cell(i);
            let u = momentum / mass;
            let exact = mixture.temperature_from_u(energy / mass - 0.5 * u * u, w.burned_fraction);
            let held = w.pressure / (w.density * mixture.r(w.burned_fraction));
            worst = worst.max((held - exact).abs());
        }
    }
    println!("largest temperature error of the warm-started solve: {worst:e} K");
    // The wall exchange holds `cv` for one substep; the solve itself leaves
    // less than a microkelvin.
    assert!(worst < 1e-3, "{worst:e}");
}

#[test]
fn gas_at_rest_in_a_tapered_duct_stays_at_rest_on_the_mixture() {
    let areas: Vec<f64> = (0..=60)
        .map(|i| PIPE * (1.0 + 2.0 * f64::from(i) / 60.0))
        .collect();
    let mut duct = GasDuct::new(0.6, &areas, mixture());
    let w = state(2.0 * P0, 1100.0, 0.7, 0.0);
    duct.fill(w);
    for _ in 0..200 {
        duct.step(2e-5).unwrap();
    }
    for i in 0..duct.cells() {
        assert!(
            duct.cell(i).velocity.abs() < 1e-9,
            "{}",
            duct.cell(i).velocity
        );
        assert_close(duct.cell(i).pressure, w.pressure, 1e-12, "pressure at rest");
    }
}

/// Fundamental of a metre of closed-open pipe of still gas, measured at the
/// closed end.
fn quarter_wave(temperature: f64, y: f64) -> f64 {
    let mixture = mixture();
    let (n, length) = (100, 1.0);
    let mut duct = GasDuct::new(length, &vec![0.002; n + 1], mixture);
    let gamma = mixture.gamma(temperature, y);
    for i in 0..n {
        let x = (i as f64 + 0.5) / n as f64;
        let p = P0 * (1.0 + 1e-4 * (std::f64::consts::FRAC_PI_2 * x).cos());
        let mut w = state(P0, temperature, y, 0.0);
        w.density *= (p / P0).powf(1.0 / gamma);
        w.pressure = p;
        duct.set_cell(i, w);
    }
    duct.set_boundary(
        End::Right,
        Boundary::Open {
            pressure: P0,
            temperature,
            burned_fraction: y,
        },
    );
    let c = (gamma * mixture.r(y) * temperature).sqrt();
    let dt = 0.01 * length / c;
    let mut before = duct.cell(0).pressure - P0;
    let mut crossings = Vec::new();
    for k in 1..=4200 {
        duct.step(dt).unwrap();
        let now = duct.cell(0).pressure - P0;
        if now.signum() != before.signum() {
            crossings.push((f64::from(k) - now / (now - before)) * dt);
        }
        before = now;
    }
    assert!(crossings.len() > 10, "{}", crossings.len());
    0.5 * (crossings.len() - 1) as f64 / (crossings[crossings.len() - 1] - crossings[0])
}

#[test]
fn sound_speed_and_quarter_wave_are_the_mixtures_hot_and_cold() {
    let mixture = mixture();
    let gas = Gas::from(&mixture);
    for (temperature, y) in [(300.0, 0.0), (1200.0, 1.0), (900.0, 0.4)] {
        let c = (mixture.gamma(temperature, y) * mixture.r(y) * temperature).sqrt();
        let w = state(P0, temperature, y, 0.0);
        assert_close(gas.sound_speed(&w), c, 1e-12, "sound speed");
        let measured = quarter_wave(temperature, y);
        println!(
            "{temperature} K, burnt {y}: quarter wave {measured:.3} Hz, c/4L {:.3}",
            c / 4.0
        );
        assert_close(measured, c / 4.0, 0.005, "fundamental");
    }
}

/// The largest pressure, over the starting one, that stirring two states of
/// equal pressure together in any proportion can give. A cell that a contact
/// passes holds exactly such a mixture, so this is what the scheme's averaging
/// can do to the pressure there. It is nothing when the two temperatures are
/// equal, and nothing for a perfect gas of one `gamma`.
fn mixing_bound(a: (f64, f64), b: (f64, f64)) -> f64 {
    let mixture = mixture();
    let mut worst: f64 = 0.0;
    for k in 1..1000 {
        let share = f64::from(k) / 1000.0;
        let ma = share / (mixture.r(a.1) * a.0);
        let mb = (1.0 - share) / (mixture.r(b.1) * b.0);
        let mass = ma + mb;
        let y = (ma * a.1 + mb * b.1) / mass;
        let u = (ma * mixture.internal_energy(a.0, a.1) + mb * mixture.internal_energy(b.0, b.1))
            / mass;
        // Per unit volume and unit starting pressure.
        let over = mass * mixture.r(y) * mixture.temperature_from_u(u, y);
        worst = worst.max((over - 1.0).abs());
    }
    worst
}

/// Largest departures of pressure and velocity, relative and in m/s, while a
/// slug of gas `inside` rides round a ring of gas `outside` at 100 m/s.
fn carried(inside: (f64, f64), outside: (f64, f64), n: usize) -> (f64, f64) {
    let speed = 100.0;
    let mut network = GasNetwork::new(mixture());
    let ring = network.add_duct(GasDuct::new(1.0, &vec![PIPE; n + 1], mixture()));
    network.join((ring, End::Right), (ring, End::Left));
    for i in 0..n {
        let x = (i as f64 + 0.5) / n as f64;
        let (t, y) = if (0.2..0.5).contains(&x) {
            inside
        } else {
            outside
        };
        network.duct_mut(ring).set_cell(i, state(P0, t, y, speed));
    }
    let (mut pressure, mut velocity): (f64, f64) = (0.0, 0.0);
    for _ in 0..500 {
        network.step(2e-5).unwrap();
        for i in 0..n {
            let w = network.duct(ring).cell(i);
            pressure = pressure.max((w.pressure / P0 - 1.0).abs());
            velocity = velocity.max((w.velocity - speed).abs());
        }
    }
    (pressure, velocity)
}

#[test]
fn a_carried_contact_disturbs_pressure_no_more_than_mixing_it_would() {
    // Hot on cold burnt gas, fresh charge against burnt, and the two extremes.
    for (a, b) in [
        ((1200.0, 1.0), (600.0, 1.0)),
        ((350.0, 0.0), (1100.0, 1.0)),
        ((300.0, 0.0), (1800.0, 1.0)),
    ] {
        let bound = mixing_bound(a, b);
        // The slowest sound, so the largest velocity the bound allows.
        let impedance = (P0 / (mixture().r(0.0) * 300.0)) * 340.0 * 0.4;
        for n in [50, 100, 200] {
            let (pressure, velocity) = carried(a, b, n);
            println!(
                "{a:?} in {b:?}, {n} cells: pressure {pressure:.2e} (bound {bound:.2e}), velocity {velocity:.3} m/s"
            );
            assert!(pressure <= bound, "{pressure:e} against {bound:e}");
            assert!(velocity <= bound * P0 / impedance, "{velocity}");
        }
    }
}

#[test]
fn a_contact_at_one_temperature_is_carried_without_a_ripple() {
    // Mixing adds nothing here. What is left is that density and burnt
    // fraction are reconstructed apart, so a face's temperature is off by no
    // more than a quarter of the square of the jump in `R`.
    let mixture = mixture();
    let jump = (mixture.r(1.0) - mixture.r(0.0)) / mixture.r(0.0);
    let bound = 0.25 * jump * jump;
    assert!(mixing_bound((600.0, 0.0), (600.0, 1.0)) < 1e-10);
    let (pressure, velocity) = carried((600.0, 0.0), (600.0, 1.0), 100);
    println!("equal temperatures: pressure {pressure:.2e} (bound {bound:.2e}), velocity {velocity:.2e} m/s");
    assert!(pressure <= bound, "{pressure:e} against {bound:e}");
}

#[test]
fn a_closed_network_mixing_fresh_and_burnt_gas_conserves_everything() {
    let mut network = GasNetwork::new(mixture());
    let add = |network: &mut GasNetwork, cells: usize, area: f64, seed: f64| {
        let id = network.add_duct(GasDuct::new(
            0.01 * cells as f64,
            &vec![area; cells + 1],
            mixture(),
        ));
        for i in 0..cells {
            let x = seed + i as f64 / cells as f64;
            network.duct_mut(id).set_cell(
                i,
                state(
                    P0 * (1.5 + (7.0 * x).sin()),
                    900.0 + 600.0 * (3.0 * x).cos(),
                    0.5 + 0.5 * (11.0 * x).sin(),
                    60.0 * (5.0 * x).sin(),
                ),
            );
        }
        id
    };
    let a = add(&mut network, 40, PIPE, 0.1);
    let b = add(&mut network, 30, PIPE, 0.7);
    let c = add(&mut network, 30, 2.0 * PIPE, 1.3);
    let d = add(&mut network, 25, PIPE, 1.9);
    network.join((a, End::Right), (b, End::Left));
    network.join((b, End::Right), (c, End::Left));
    network.add_junction(2e-4, &[(c, End::Right), (d, End::Left), (d, End::Right)]);
    let totals = |n: &GasNetwork| [n.total_mass(), n.total_energy(), n.total_burned_mass()];
    let start = totals(&network);
    for _ in 0..1000 {
        network.step(2e-5).unwrap();
    }
    for (now, then) in totals(&network).iter().zip(start) {
        assert_close(*now, then, 1e-12, "network total");
    }
}

/// A closed cylinder volume and a closed pipe, joined by an open valve.
/// Returns the mass that left the cylinder and what came back.
fn exchange(cylinder: (f64, f64, f64), pipe: (f64, f64, f64)) -> (f64, f64) {
    const VOLUME: f64 = 0.5e-3;
    let mixture = mixture();
    let mut network = GasNetwork::new(mixture);
    let id = network.add_duct(GasDuct::new(0.45, &[PIPE; 46], mixture));
    network
        .duct_mut(id)
        .fill(state(pipe.0, pipe.1, pipe.2, 0.0));
    let valve = network.add_valve((id, End::Left));
    network.set_valve_area(valve, 3e-4);

    let (pressure, temperature, y) = cylinder;
    let mass = pressure * VOLUME / (mixture.r(y) * temperature);
    // Mass, internal energy and burnt mass, on the cylinder's own side.
    let mut held = [
        mass,
        mass * mixture.internal_energy(temperature, y),
        mass * y,
    ];
    let totals = |network: &GasNetwork, held: [f64; 3]| {
        [
            network.total_mass() + held[0],
            network.total_energy() + held[1],
            network.total_burned_mass() + held[2],
        ]
    };
    let start = totals(&network, held);
    // Energy that would cross if the pipe's gas moved: the size to hold to.
    let scale = [start[0], start[0] * 1e6, start[0]];
    let (mut out, mut back) = (0.0, 0.0);
    for _ in 0..2000 {
        let y = (held[2] / held[0]).clamp(0.0, 1.0);
        let temperature = mixture.temperature_from_u(held[1] / held[0], y);
        let pressure = held[0] * mixture.r(y) * temperature / VOLUME;
        network.set_cylinder(
            valve,
            ValveCylinder {
                pressure,
                temperature,
                burned_fraction: y,
            },
        );
        let h = network.advance(1e-5).unwrap();
        let flow = network.valve_flow(valve);
        if flow.mass > 0.0 {
            out += flow.mass * h;
            // What leaves takes the cylinder's total enthalpy, exactly.
            assert_close(
                flow.energy / flow.mass,
                mixture.enthalpy(temperature, y),
                1e-12,
                "enthalpy across the valve",
            );
        } else {
            back -= flow.mass * h;
        }
        for (held, flow) in held.iter_mut().zip([flow.mass, flow.energy, flow.burned]) {
            *held -= flow * h;
        }
    }
    for ((now, then), scale) in totals(&network, held).iter().zip(start).zip(scale) {
        assert!(
            (now - then).abs() <= 1e-12 * scale,
            "cylinder and pipe: {now} against {then}"
        );
    }
    (out, back)
}

#[test]
fn energy_crosses_a_valve_exactly_in_both_directions() {
    // Blowing down into cold charge, and a hot pipe filling a cold cylinder.
    let (out, _) = exchange((6.0 * P0, 1900.0, 1.0), (P0, 400.0, 0.0));
    assert!(out > 1e-5, "{out}");
    let (_, back) = exchange((0.4 * P0, 350.0, 0.0), (1.5 * P0, 1100.0, 1.0));
    assert!(back > 1e-5, "{back}");
}

/// Temperature after the isentrope from `(p0, t0)` to `p`, integrating
/// `dT / d ln p = R T / cp`.
fn integrated(y: f64, p0: f64, t0: f64, p: f64) -> f64 {
    let mixture = mixture();
    let slope = |t: f64| mixture.r(y) * t / mixture.cp(t, y);
    let steps = 2000;
    let h = (p / p0).ln() / f64::from(steps);
    (0..steps).fold(t0, |t, _| {
        let a = slope(t);
        let b = slope(t + 0.5 * h * a);
        let c = slope(t + 0.5 * h * b);
        let d = slope(t + h * c);
        t + h / 6.0 * (a + 2.0 * b + 2.0 * c + d)
    })
}

/// Mass flux of the variable-property nozzle down to `back`, choked where it
/// is largest, and whether it is choked there.
fn reference_nozzle(y: f64, p0: f64, t0: f64, back: f64) -> (f64, bool) {
    let mixture = mixture();
    let flux = |p: f64| {
        let t = integrated(y, p0, t0, p);
        let v = (2.0 * (mixture.enthalpy(t0, y) - mixture.enthalpy(t, y))).max(0.0);
        p / (mixture.r(y) * t) * v.sqrt()
    };
    // Golden section for the throat.
    let (mut low, mut high) = (0.2 * p0, 0.9 * p0);
    let golden = 0.5 * (5f64.sqrt() - 1.0);
    for _ in 0..60 {
        let a = high - golden * (high - low);
        let b = low + golden * (high - low);
        if flux(a) < flux(b) {
            low = a;
        } else {
            high = b;
        }
    }
    let throat = 0.5 * (low + high);
    if back <= throat {
        (flux(throat), true)
    } else {
        (flux(back), false)
    }
}

#[test]
fn a_valve_passes_the_variable_property_nozzle_flow() {
    let mixture = mixture();
    let gas = Gas::from(&mixture);
    let area = 0.15 * PIPE;
    let through = |inside: Primitive, cylinder: ValveCylinder| {
        let (energy, gamma) = gas.factors(&inside);
        valve_end_near(
            &gas,
            &State {
                w: inside,
                energy,
                gamma,
            },
            &cylinder,
            area,
            PIPE,
            -1.0,
            (&mut 0.0, &mut 0.0),
        )
    };
    let cylinder = |pressure: f64, temperature: f64| ValveCylinder {
        pressure,
        temperature,
        burned_fraction: 1.0,
    };
    for (ratio, choked) in [(1.2, false), (6.0, true)] {
        // Cylinder to pipe.
        let (flux, face) = through(state(P0, 600.0, 1.0, 0.0), cylinder(ratio * P0, 1900.0));
        let (mass, is_choked) = reference_nozzle(1.0, ratio * P0, 1900.0, face.pressure);
        assert_eq!(is_choked, choked);
        assert_close(
            flux.mass,
            area * mass,
            1e-9,
            "mass flow out of the cylinder",
        );

        // Pipe to cylinder: the face gas brought to rest along its isentrope.
        let (flux, face) = through(state(ratio * P0, 700.0, 1.0, 0.0), cylinder(P0, 1900.0));
        let t = face.pressure / (face.density * mixture.r(1.0));
        let total = mixture.enthalpy(t, 1.0) + 0.5 * face.velocity * face.velocity;
        let rest = (0..20).fold(t, |t, _| {
            t - (mixture.enthalpy(t, 1.0) - total) / mixture.cp(t, 1.0)
        });
        // Up the isentrope from the face: `p0` by bisection on the integral.
        let (mut low, mut high) = (face.pressure, 2.0 * ratio * P0);
        for _ in 0..50 {
            let p = 0.5 * (low + high);
            if integrated(1.0, face.pressure, t, p) > rest {
                high = p;
            } else {
                low = p;
            }
        }
        let (mass, is_choked) = reference_nozzle(1.0, low, rest, P0);
        assert_eq!(is_choked, choked);
        assert_close(-flux.mass, area * mass, 1e-9, "mass flow into the cylinder");
        assert_close(flux.energy, flux.mass * total, 1e-12, "enthalpy");
    }
}

/// The exit of the expansion fan that takes burnt gas at `pressure`,
/// `temperature` and outward speed `speed` down to the sonic point or to `back`,
/// whichever comes first: `u + integral of dp / (rho c)` is carried through it,
/// along the isentrope. Returns pressure, temperature, speed and whether it
/// choked.
fn reference_fan(pressure: f64, temperature: f64, speed: f64, back: f64) -> (f64, f64, f64, bool) {
    let mixture = mixture();
    let sound = |t: f64| (mixture.gamma(t, 1.0) * mixture.r(1.0) * t).sqrt();
    // In `ln p`, `du = -R T / c`; Simpson's rule down to `p`.
    let fan = |p: f64| {
        let steps = 64;
        let h = (pressure / p).ln() / f64::from(steps);
        let mut t = temperature;
        let mut u = speed;
        let mut at = pressure;
        for _ in 0..steps {
            let next = at * (-h).exp();
            let middle = integrated(1.0, at, t, at * (-0.5 * h).exp());
            let end = integrated(1.0, at, t, next);
            let rate = |t: f64| mixture.r(1.0) * t / sound(t);
            u += h / 6.0 * (rate(t) + 4.0 * rate(middle) + rate(end));
            (t, at) = (end, next);
        }
        (t, u)
    };
    let (t, u) = fan(back);
    if u <= sound(t) {
        return (back, t, u, false);
    }
    let (mut low, mut high) = (back, pressure);
    for _ in 0..40 {
        let p = 0.5 * (low + high);
        let (t, u) = fan(p);
        if u > sound(t) {
            low = p;
        } else {
            high = p;
        }
    }
    let (t, u) = fan(low);
    (low, t, u, true)
}

/// Pressure and mass flux of the same fan in a perfect gas of `gamma`.
fn perfect_fan(gamma: f64, inside: &Primitive, back: f64) -> (f64, f64) {
    let c = (gamma * inside.pressure / inside.density).sqrt();
    let sonic = (2.0 * c + (gamma - 1.0) * inside.velocity) / (gamma + 1.0);
    let choke = inside.pressure * (sonic / c).powf(2.0 * gamma / (gamma - 1.0));
    let pressure = choke.max(back);
    let ratio = (pressure / inside.pressure).powf((gamma - 1.0) / (2.0 * gamma));
    let speed = inside.velocity + 2.0 * c / (gamma - 1.0) * (1.0 - ratio);
    let density = inside.density * (pressure / inside.pressure).powf(1.0 / gamma);
    (pressure, density * speed)
}

/// The open end holds `gamma` through its fan, at the value inside. The gas
/// cools through the fan and `gamma` rises, so the variable-property answer
/// lies between the perfect-gas fans of the two ends' `gamma`; the solver's is
/// the first of those.
#[test]
fn a_choked_open_end_differs_from_the_variable_property_fan_by_the_change_in_gamma() {
    let mixture = mixture();
    let gas = Gas::from(&mixture);
    for (ratio, temperature, speed, choked) in [
        (6.0, 1200.0, 100.0, true),
        (3.0, 1200.0, 100.0, true),
        (6.0, 700.0, 100.0, true),
        (1.3, 1200.0, 50.0, false),
    ] {
        let inside = state(ratio * P0, temperature, 1.0, speed);
        let (energy, gamma) = gas.factors(&inside);
        let face = open_end(
            &gas,
            &State {
                w: inside,
                energy,
                gamma,
            },
            &state(P0, 300.0, 0.0, 0.0),
            1.0,
            0.0,
        );
        let flux = physical_flux(&gas, &face, PIPE);
        let (p, t, u, is_choked) = reference_fan(ratio * P0, temperature, speed, P0);
        assert_eq!(is_choked, choked);
        let mass = p / (mixture.r(1.0) * t) * u * PIPE;
        let power = mass * (mixture.enthalpy(t, 1.0) + 0.5 * u * u);
        let off = |a: f64, b: f64| 100.0 * (a / b - 1.0);
        println!(
            "{ratio} bar ratio, {temperature} K: pressure {:+.3}%, mass {:+.3}%, energy {:+.3}%, speed {:+.3}%",
            off(face.pressure, p),
            off(flux.mass, mass),
            off(flux.energy, power),
            off(face.velocity, u)
        );
        let held = perfect_fan(gamma, &inside, P0);
        let cooled = perfect_fan(mixture.gamma(t, 1.0), &inside, P0);
        for (got, held, cooled, exact) in [
            (face.pressure, held.0, cooled.0, p),
            (flux.mass, held.1 * PIPE, cooled.1 * PIPE, mass),
        ] {
            assert_close(got, held, 1e-10, "the perfect-gas fan of the inside gamma");
            let slack = 1e-9 * exact;
            assert!(
                exact >= held.min(cooled) - slack && exact <= held.max(cooled) + slack,
                "{exact} outside {held} to {cooled}"
            );
        }
    }
}
