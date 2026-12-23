use super::*;

const AIR: Gas = Gas {
    gamma: 1.4,
    gas_constant: 287.0,
};
const P0: f64 = 101_325.0;

fn still(gas: Gas, pressure: f64, temperature: f64) -> Primitive {
    Primitive {
        density: gas.density(pressure, temperature),
        velocity: 0.0,
        pressure,
        burned_fraction: 0.0,
    }
}

/// Face areas of a duct of `n` cells whose area at `x / length` is `f`.
fn areas(n: usize, f: impl Fn(f64) -> f64) -> Vec<f64> {
    (0..=n).map(|i| f(i as f64 / n as f64)).collect()
}

fn advance(duct: &mut GasDuct, time: f64) {
    duct.step(time).expect("step failed");
}

fn assert_close(actual: f64, expected: f64, relative: f64, what: &str) {
    let error = (actual - expected).abs() / expected.abs();
    assert!(
        error <= relative,
        "{what}: {actual} against {expected}, relative error {error:e}"
    );
}

/// Exact solution of Sod's problem at `s = (x - x0) / t`, after Toro.
fn sod_density(s: f64) -> f64 {
    let g = AIR.gamma;
    let left = Primitive {
        density: 1.0,
        pressure: 1.0,
        ..Primitive::default()
    };
    let right = Primitive {
        density: 0.125,
        pressure: 0.1,
        ..Primitive::default()
    };
    let (mut low, mut high) = (right.pressure, left.pressure);
    for _ in 0..100 {
        let p = 0.5 * (low + high);
        if AIR.wave_velocity_jump(&left, p) + AIR.wave_velocity_jump(&right, p) > 0.0 {
            high = p;
        } else {
            low = p;
        }
    }
    let p = low;
    let u = -AIR.wave_velocity_jump(&left, p);
    let cl = AIR.sound_speed(left.pressure, left.density);
    let cr = AIR.sound_speed(right.pressure, right.density);
    if s < u {
        let star = AIR.density_behind_wave(&left, p);
        let tail = u - AIR.sound_speed(p, star);
        if s < -cl {
            left.density
        } else if s > tail {
            star
        } else {
            let c = 2.0 / (g + 1.0) * (cl - 0.5 * (g - 1.0) * s);
            left.density * (c / cl).powf(2.0 / (g - 1.0))
        }
    } else {
        let shock =
            cr * ((g + 1.0) / (2.0 * g) * p / right.pressure + (g - 1.0) / (2.0 * g)).sqrt();
        if s < shock {
            AIR.density_behind_wave(&right, p)
        } else {
            right.density
        }
    }
}

fn sod_error(n: usize) -> f64 {
    let mut duct = GasDuct::new(1.0, &areas(n, |_| 1.0), AIR);
    for i in 0..n {
        let x = (i as f64 + 0.5) / n as f64;
        duct.set_cell(
            i,
            Primitive {
                density: if x < 0.5 { 1.0 } else { 0.125 },
                pressure: if x < 0.5 { 1.0 } else { 0.1 },
                ..Primitive::default()
            },
        );
    }
    advance(&mut duct, 0.2);
    // Cell averages of the exact solution, by sampling.
    (0..n)
        .map(|i| {
            let exact = (0..20)
                .map(|k| {
                    let x = (i as f64 + (k as f64 + 0.5) / 20.0) / n as f64;
                    sod_density((x - 0.5) / 0.2)
                })
                .sum::<f64>()
                / 20.0;
            (duct.cell(i).density - exact).abs() / n as f64
        })
        .sum()
}

#[test]
fn sod_shock_tube_converges_on_the_exact_riemann_solution() {
    let errors = [100, 200, 400, 800].map(sod_error);
    println!("Sod L1 density error at 100/200/400/800 cells: {errors:?}");
    assert!(errors[0] < 0.01, "{errors:?}");
    for pair in errors.windows(2) {
        // Discontinuities hold any scheme to first order or below.
        assert!(pair[1] < 0.65 * pair[0], "{errors:?}");
    }
}

/// A small right-running pressure hump, and the gas it sits in.
fn pulse(n: usize, x0: f64) -> (GasDuct, f64) {
    let mut duct = GasDuct::new(2.0, &areas(n, |_| 0.002), AIR);
    let ambient = still(AIR, P0, 300.0);
    let c = AIR.sound_speed(P0, ambient.density);
    for i in 0..n {
        let x = (i as f64 + 0.5) * 2.0 / n as f64;
        let p = 1e-6 * P0 * hump(x - x0);
        duct.set_cell(
            i,
            Primitive {
                density: ambient.density + p / (c * c),
                velocity: p / (ambient.density * c),
                pressure: P0 + p,
                burned_fraction: 0.0,
            },
        );
    }
    (duct, c)
}

fn hump(x: f64) -> f64 {
    (-(x / 0.1).powi(2)).exp()
}

#[test]
fn acoustic_pulse_travels_at_the_speed_of_sound_and_converges_at_second_order() {
    let (x0, distance) = (0.5, 1.0);
    let mut errors = Vec::new();
    for n in [100, 200, 400, 800] {
        let (mut duct, c) = pulse(n, x0);
        let time = distance / c;
        advance(&mut duct, time);
        let dx = duct.dx();
        let mut moment = 0.0;
        let mut weight = 0.0;
        let mut error = 0.0;
        for i in 0..n {
            let x = (i as f64 + 0.5) * dx;
            let p = (duct.cell(i).pressure - P0) / (1e-6 * P0);
            moment += x * p * p;
            weight += p * p;
            error += (p - hump(x - x0 - distance)).abs() * dx;
        }
        let speed = (moment / weight - x0) / time;
        assert_close(speed, c, 0.005, "pulse speed");
        errors.push(error);
    }
    let orders: Vec<f64> = errors.windows(2).map(|e| (e[0] / e[1]).log2()).collect();
    println!("pulse L1 errors {errors:?}, observed orders {orders:?}");
    assert!(orders.iter().all(|o| *o > 1.7), "{orders:?}");
}

#[test]
fn gas_at_rest_in_a_tapered_duct_stays_at_rest() {
    let n = 40;
    let shape = areas(n, |x| 0.001 * (1.0 + 3.0 * x * x));
    let mut duct = GasDuct::new(0.8, &shape, AIR);
    // Uniform pressure but a temperature gradient: a contact at rest.
    for i in 0..n {
        duct.set_cell(i, still(AIR, P0, 300.0 + 10.0 * i as f64));
    }
    let density: Vec<f64> = (0..n).map(|i| duct.cell(i).density).collect();
    for _ in 0..2000 {
        duct.step(2e-5).unwrap();
    }
    for (i, before) in density.iter().enumerate() {
        let w = duct.cell(i);
        assert!(w.velocity.abs() < 1e-9, "cell {i} moves at {}", w.velocity);
        assert_close(w.pressure, P0, 1e-11, "pressure");
        assert_close(w.density, *before, 1e-11, "density");
    }
}

/// A violent, uneven start: everything in motion, shocks and contacts.
fn churning(n: usize, shape: impl Fn(f64) -> f64) -> GasDuct {
    let mut duct = GasDuct::new(1.0, &areas(n, shape), AIR);
    for i in 0..n {
        let x = (i as f64 + 0.5) / n as f64;
        let mut w = still(
            AIR,
            if x < 0.3 { 6.0 * P0 } else { P0 },
            if x < 0.6 { 900.0 } else { 300.0 },
        );
        w.velocity = 80.0 * (7.0 * x).sin();
        w.burned_fraction = if x < 0.4 { 1.0 } else { 0.0 };
        duct.set_cell(i, w);
    }
    duct
}

#[test]
fn closed_duct_conserves_mass_energy_and_burnt_gas() {
    let mut duct = churning(100, |x| 0.002 * (1.0 + (9.0 * x).sin().powi(2)));
    let start = [
        duct.total_mass(),
        duct.total_energy(),
        duct.total_burned_mass(),
    ];
    for _ in 0..1000 {
        duct.step(2e-5).unwrap();
        for end in [End::Left, End::Right] {
            assert_eq!(duct.end_flux(end).mass, 0.0);
            assert_eq!(duct.end_flux(end).energy, 0.0);
        }
    }
    assert_close(duct.total_mass(), start[0], 1e-12, "mass");
    assert_close(duct.total_energy(), start[1], 1e-12, "energy");
    assert_close(duct.total_burned_mass(), start[2], 1e-12, "burnt mass");
}

#[test]
fn burnt_fraction_stays_between_zero_and_one() {
    let mut duct = churning(100, |x| 0.002 * (1.0 + x));
    for _ in 0..1000 {
        duct.step(2e-5).unwrap();
        for i in 0..duct.cells() {
            let y = duct.cell(i).burned_fraction;
            assert!(
                (-FRACTION_SLACK..=1.0 + FRACTION_SLACK).contains(&y),
                "cell {i}: {y}"
            );
        }
    }
}

#[test]
fn step_subdivides_to_the_cfl_limit() {
    let mut duct = GasDuct::new(1.0, &areas(50, |_| 0.001), AIR);
    let limit = duct.stable_dt();
    let c = AIR.sound_speed(P0, still(AIR, P0, 300.0).density);
    assert_close(limit, DEFAULT_CFL * 0.02 / c, 1e-12, "stable dt");
    assert_eq!(duct.step(0.5 * limit), Ok(1));
    assert_eq!(duct.step(3.5 * limit), Ok(4));
}

#[test]
fn near_vacuum_falls_back_without_losing_mass_or_energy() {
    let n = 100;
    let mut duct = GasDuct::new(1.0, &areas(n, |_| 0.001), AIR);
    for i in 0..n {
        let mut w = still(AIR, P0, 300.0);
        w.velocity = if i < n / 2 { -2500.0 } else { 2500.0 };
        duct.set_cell(i, w);
    }
    let (mass, energy) = (duct.total_mass(), duct.total_energy());
    for _ in 0..50 {
        duct.step(2e-6).unwrap();
    }
    println!(
        "vacuum: {} first-order cells, {} rejected substeps",
        duct.first_order_fallbacks(),
        duct.rejected_substeps()
    );
    assert!(duct.first_order_fallbacks() > 0);
    assert_close(duct.total_mass(), mass, 1e-12, "mass");
    assert_close(duct.total_energy(), energy, 1e-12, "energy");
}
