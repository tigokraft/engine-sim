use super::*;
use crate::physics::gas_duct::Ideal;
use crate::physics::thermodynamics::flow_function;

mod loss;

const AIR: Ideal = Ideal {
    gamma: 1.4,
    gas_constant: 287.0,
};
const P0: f64 = 101_325.0;

fn still(gas: Ideal, pressure: f64, temperature: f64) -> Primitive {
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
    let calls = (time / 1e-3).ceil();
    for _ in 0..calls as usize {
        duct.step(time / calls).expect("step failed");
    }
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
    // Beyond 400 cells the error is the pulse's own steepening, 9e-7, which
    // the linear reference does not have.
    for n in [50, 100, 200, 400] {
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

fn open(pressure: f64, temperature: f64) -> Boundary {
    Boundary::Open {
        pressure,
        temperature,
        burned_fraction: 0.0,
    }
}

/// Fundamental of a closed-open pipe of still gas at `temperature`, measured at
/// the closed end.
fn quarter_wave_frequency(temperature: f64) -> f64 {
    let (n, length) = (100, 1.0);
    let mut duct = GasDuct::new(length, &areas(n, |_| 0.002), AIR);
    for i in 0..n {
        let x = (i as f64 + 0.5) / n as f64;
        let p = P0 * (1.0 + 1e-4 * (std::f64::consts::FRAC_PI_2 * x).cos());
        let mut w = still(AIR, P0, temperature);
        w.density *= (p / P0).powf(1.0 / AIR.gamma);
        w.pressure = p;
        duct.set_cell(i, w);
    }
    duct.set_boundary(End::Right, open(P0, temperature));
    let c = AIR.sound_speed(P0, still(AIR, P0, temperature).density);
    let dt = 0.01 * length / c;
    let mut before = duct.cell(0).pressure - P0;
    let mut crossings = Vec::new();
    for k in 1..=4200 {
        duct.step(dt).unwrap();
        let now = duct.cell(0).pressure - P0;
        if now.signum() != before.signum() {
            crossings.push((k as f64 - now / (now - before)) * dt);
        }
        before = now;
    }
    assert!(crossings.len() > 10, "{}", crossings.len());
    // Two crossings to a period.
    0.5 * (crossings.len() - 1) as f64 / (crossings[crossings.len() - 1] - crossings[0])
}

#[test]
fn closed_open_pipe_resonates_at_a_quarter_wave_and_rises_with_temperature() {
    let c = |t: f64| AIR.sound_speed(P0, still(AIR, P0, t).density);
    let cold = quarter_wave_frequency(300.0);
    let hot = quarter_wave_frequency(800.0);
    println!(
        "quarter wave: cold {cold:.3} Hz (c/4L {:.3}), hot {hot:.3} Hz (c/4L {:.3})",
        c(300.0) / 4.0,
        c(800.0) / 4.0
    );
    assert_close(cold, c(300.0) / 4.0, 0.005, "cold fundamental");
    assert_close(hot, c(800.0) / 4.0, 0.005, "hot fundamental");
    assert_close(hot / cold, (800.0f64 / 300.0).sqrt(), 0.002, "ratio");
}

#[test]
fn tapered_duct_open_to_its_own_pressure_stays_at_rest() {
    let mut duct = GasDuct::new(0.8, &areas(40, |x| 0.001 * (1.0 + 2.0 * x)), AIR);
    duct.fill(still(AIR, P0, 700.0));
    duct.set_boundary(End::Left, open(P0, 300.0));
    duct.set_boundary(End::Right, open(P0, 300.0));
    for _ in 0..2000 {
        duct.step(2e-5).unwrap();
    }
    for i in 0..duct.cells() {
        let w = duct.cell(i);
        assert!(w.velocity.abs() < 1e-9, "cell {i} moves at {}", w.velocity);
        assert_close(w.pressure, P0, 1e-11, "pressure");
    }
}

/// Mass, energy and burnt gas must change by exactly what crossed the ends.
fn assert_books_balance(duct: &mut GasDuct, steps: usize, dt: f64) {
    let totals = |d: &GasDuct| [d.total_mass(), d.total_energy(), d.total_burned_mass()];
    let start = totals(duct);
    let mut crossed = [0.0; 3];
    for _ in 0..steps {
        duct.step(dt).unwrap();
        let (l, r) = (duct.end_flux(End::Left), duct.end_flux(End::Right));
        crossed[0] += (l.mass - r.mass) * dt;
        crossed[1] += (l.energy - r.energy) * dt;
        crossed[2] += (l.burned - r.burned) * dt;
    }
    let end = totals(duct);
    for k in 0..3 {
        let error = (end[k] - start[k] - crossed[k]).abs() / end[k].abs().max(start[k].abs());
        assert!(error < 1e-12, "quantity {k} is out by {error:e}");
    }
}

#[test]
fn open_ends_account_for_every_kilogram() {
    let mut duct = churning(100, |x| 0.002 * (1.0 + x));
    duct.set_boundary(
        End::Left,
        Boundary::Open {
            pressure: 3.0 * P0,
            temperature: 600.0,
            burned_fraction: 1.0,
        },
    );
    duct.set_boundary(End::Right, open(P0, 300.0));
    assert_books_balance(&mut duct, 1000, 2e-5);
    assert!(duct.end_flux(End::Left).mass > 0.0);
    assert!(duct.end_flux(End::Right).mass > 0.0);
}

#[test]
fn imposed_flux_is_what_crosses_the_end() {
    let mut duct = GasDuct::new(1.0, &areas(50, |_| 0.001), AIR);
    let imposed = Flux {
        mass: 0.05,
        momentum: 110.0,
        energy: 40_000.0,
        burned: 0.05,
    };
    duct.set_boundary(End::Left, Boundary::Flux(imposed));
    duct.step(1e-4).unwrap();
    let seen = duct.end_flux(End::Left);
    assert_close(seen.mass, imposed.mass, 1e-14, "mass");
    assert_close(seen.momentum, imposed.momentum, 1e-14, "momentum");
    assert_close(seen.energy, imposed.energy, 1e-14, "energy");
    assert_close(seen.burned, imposed.burned, 1e-14, "burnt gas");
    assert_books_balance(&mut duct, 200, 2e-5);
}

#[test]
fn an_impossible_imposed_flux_is_reported_and_not_patched() {
    let mut duct = GasDuct::new(1.0, &areas(50, |_| 0.001), AIR);
    duct.set_boundary(
        End::Right,
        Boundary::Flux(Flux {
            mass: 50.0,
            momentum: 101.0,
            energy: 1e7,
            burned: 0.0,
        }),
    );
    let mut mass = duct.total_mass();
    let result = (0..100).find_map(|_| {
        let result = duct.step(1e-4);
        mass -= duct.end_flux(End::Right).mass * 1e-4;
        result.err()
    });
    assert_eq!(result, Some(DuctError::Positivity));
    assert!((duct.total_mass() - mass).abs() < 1e-12);
}

#[test]
fn cold_gas_is_drawn_into_a_hot_duct_by_a_small_pressure_deficit() {
    let mut duct = GasDuct::new(1.0, &areas(50, |_| 0.001), AIR);
    duct.fill(still(AIR, 0.98 * P0, 1100.0));
    duct.set_boundary(End::Right, open(P0, 290.0));
    duct.step(2e-5).unwrap();
    assert!(duct.end_flux(End::Right).mass < 0.0);
    let face = duct.end_state(End::Right);
    assert_close(
        AIR.temperature(face.pressure, face.density),
        290.0,
        0.01,
        "temperature drawn in",
    );
}

#[test]
fn choked_outflow_reaches_mach_one_at_the_exit() {
    let (stagnation, temperature, exit) = (3.0 * P0, 900.0, 0.001);
    let n = 50;
    let mut duct = GasDuct::new(0.5, &areas(n, |x| exit * (2.0 - x)), AIR);
    duct.set_boundary(End::Left, open(stagnation, temperature));
    duct.set_boundary(End::Right, open(P0, 300.0));
    advance(&mut duct, 0.15);
    let face = duct.end_state(End::Right);
    let mach = face.velocity / AIR.sound_speed(face.pressure, face.density);
    let flow = duct.end_flux(End::Right).mass;
    let ideal =
        exit * stagnation / (AIR.gas_constant * temperature).sqrt() * flow_function(0.0, AIR.gamma);
    println!("choked: exit Mach {mach:.6}, mass flow {flow:.6} against {ideal:.6} kg/s");
    assert_close(mach, 1.0, 1e-6, "exit Mach");
    assert_close(flow, ideal, 0.01, "choked mass flow");
}

/// Area over sonic area at a Mach number.
fn area_ratio(mach: f64) -> f64 {
    let g = AIR.gamma;
    let t = 2.0 / (g + 1.0) * (1.0 + 0.5 * (g - 1.0) * mach * mach);
    t.powf((g + 1.0) / (2.0 * (g - 1.0))) / mach
}

#[test]
fn subsonic_nozzle_follows_the_area_mach_relation() {
    let g = AIR.gamma;
    let n = 100;
    let shape = areas(n, |x| {
        0.002 * (1.0 - 0.4 * (std::f64::consts::PI * x).sin().powi(2))
    });
    let mut duct = GasDuct::new(0.5, &shape, AIR);
    let (stagnation, back) = (1.1 * P0, P0);
    duct.set_boundary(End::Left, open(stagnation, 300.0));
    duct.set_boundary(End::Right, open(back, 300.0));
    advance(&mut duct, 0.3);

    let exit_mach = (2.0 / (g - 1.0) * ((stagnation / back).powf((g - 1.0) / g) - 1.0)).sqrt();
    let sonic_area = shape[n] / area_ratio(exit_mach);
    let mut worst: f64 = 0.0;
    for i in 0..n {
        let target = duct.cell_area(i) / sonic_area;
        let (mut low, mut high) = (1e-6, 1.0);
        for _ in 0..60 {
            let mid = 0.5 * (low + high);
            if area_ratio(mid) > target {
                low = mid;
            } else {
                high = mid;
            }
        }
        let w = duct.cell(i);
        let mach = w.velocity / AIR.sound_speed(w.pressure, w.density);
        worst = worst.max((mach - low).abs() / low);
    }
    println!("nozzle: exit Mach {exit_mach:.4}, worst cell Mach error {worst:.5}");
    assert!(worst < 0.01, "{worst}");
}

#[test]
fn zero_wall_coefficients_change_nothing() {
    let mut bare = churning(60, |x| 0.002 * (1.0 + x));
    let mut walled = bare.clone();
    walled.set_wall(Wall {
        friction_factor: 0.0,
        heat_transfer_coefficient: 0.0,
        temperature: 1500.0,
    });
    for _ in 0..200 {
        bare.step(2e-5).unwrap();
        walled.step(2e-5).unwrap();
    }
    assert_eq!(bare.state, walled.state);
}

#[test]
fn friction_slows_a_stream_by_the_darcy_law_and_keeps_its_energy() {
    let (area, factor, speed, time) = (0.002, 0.03, 100.0, 5e-3);
    let mut duct = GasDuct::new(10.0, &areas(200, |_| area), AIR);
    let mut w = still(AIR, P0, 600.0);
    w.velocity = speed;
    duct.fill(w);
    duct.set_wall(Wall {
        friction_factor: factor,
        ..Wall::default()
    });
    let energy = duct.total_energy();
    advance(&mut duct, time);
    // The ends are walls, but their waves have not reached the middle.
    let middle = duct.cell(100);
    let diameter = 2.0 * (area / std::f64::consts::PI).sqrt();
    let expected = speed / (1.0 + 0.5 * factor * speed * time / diameter);
    assert_close(middle.velocity, expected, 1e-6, "velocity");
    let heated = w.pressure
        + (AIR.gamma - 1.0) * 0.5 * w.density * (speed.powi(2) - middle.velocity.powi(2));
    assert_close(middle.pressure, heated, 1e-6, "pressure");
    assert_close(duct.total_energy(), energy, 1e-12, "energy");
}

#[test]
fn wall_heat_transfer_relaxes_still_gas_to_the_wall_temperature() {
    let (area, coefficient, time) = (0.002, 150.0, 0.02);
    let mut duct = GasDuct::new(1.0, &areas(20, |_| area), AIR);
    let w = still(AIR, P0, 1000.0);
    duct.fill(w);
    duct.set_wall(Wall {
        heat_transfer_coefficient: coefficient,
        temperature: 400.0,
        ..Wall::default()
    });
    advance(&mut duct, time);
    let diameter = 2.0 * (area / std::f64::consts::PI).sqrt();
    let cv = AIR.gas_constant / (AIR.gamma - 1.0);
    let expected = 400.0 + 600.0 * (-4.0 * coefficient * time / (diameter * w.density * cv)).exp();
    let end = duct.cell(7);
    let temperature = AIR.temperature(end.pressure, end.density);
    assert_close(temperature, expected, 1e-10, "temperature");
    assert_close(end.density, w.density, 1e-12, "density");
}

/// Exhaust gas for the grid measurements.
const EXHAUST: Ideal = Ideal {
    gamma: 1.35,
    gas_constant: 287.0,
};

/// Fraction of a 10 Pa tone's amplitude left after it has run one metre at
/// 800 K, stepped `dt` at a time.
fn amplitude_after_a_metre(frequency: f64, dx: f64, dt: Option<f64>) -> f64 {
    let ambient = still(EXHAUST, P0, 800.0);
    let c = EXHAUST.sound_speed(P0, ambient.density);
    let wavelength = c / frequency;
    let k = std::f64::consts::TAU / wavelength;
    // A burst eight wavelengths long, flat over its middle six.
    let n = ((9.0 * wavelength + 2.0) / dx).round() as usize;
    let centre = 0.5 + 4.0 * wavelength;
    let mut duct = GasDuct::new(n as f64 * dx, &areas(n, |_| 0.002), EXHAUST);
    for i in 0..n {
        let x = (i as f64 + 0.5) * dx;
        let from_edge = 4.0 - (x - centre).abs() / wavelength;
        let envelope = (std::f64::consts::FRAC_PI_2 * from_edge.clamp(0.0, 1.0))
            .sin()
            .powi(2);
        let p = 10.0 * envelope * (k * (x - centre)).sin();
        duct.set_cell(
            i,
            Primitive {
                density: ambient.density + p / (c * c),
                velocity: p / (ambient.density * c),
                pressure: P0 + p,
                burned_fraction: 1.0,
            },
        );
    }
    // Least-squares tone over the two wavelengths around the burst's centre.
    let amplitude = |duct: &GasDuct, centre: f64| {
        let [mut ss, mut cc, mut sc, mut ps, mut pc] = [0.0; 5];
        for i in 0..n {
            let x = (i as f64 + 0.5) * dx - centre;
            if x.abs() <= wavelength {
                let (s, co) = (k * x).sin_cos();
                let p = duct.cell(i).pressure - P0;
                ss += s * s;
                cc += co * co;
                sc += s * co;
                ps += p * s;
                pc += p * co;
            }
        }
        let det = ss * cc - sc * sc;
        ((ps * cc - pc * sc) / det).hypot((pc * ss - ps * sc) / det)
    };
    let before = amplitude(&duct, centre);
    let time = 1.0 / c;
    let calls = dt.map_or(1.0, |dt| (time / dt).ceil());
    for _ in 0..calls as usize {
        duct.step(time / calls).unwrap();
    }
    amplitude(&duct, centre + 1.0) / before
}

/// Nanoseconds per cell per substep.
fn cost(mut duct: GasDuct) -> f64 {
    let cells = duct.cells();
    let dt = 0.99 * duct.stable_dt();
    let mut substeps = 0;
    let start = std::time::Instant::now();
    for _ in 0..5000 {
        substeps += duct.step(dt).unwrap();
    }
    start.elapsed().as_nanos() as f64 / (substeps * cells) as f64
}

#[test]
#[ignore = "a measurement, not a check: run with --ignored --nocapture"]
fn report_dissipation_and_cost() {
    for (label, dt) in [("CFL 0.8", None), ("48 kHz steps", Some(1.0 / 48_000.0))] {
        for frequency in [1000.0, 4000.0] {
            for dx in [0.02, 0.01, 0.005] {
                let left = amplitude_after_a_metre(frequency, dx, dt);
                println!(
                    "{label}, {frequency} Hz, {} mm: {:.2}% lost per metre ({:.3} dB/m)",
                    dx * 1e3,
                    100.0 * (1.0 - left),
                    -20.0 * left.log10()
                );
            }
        }
    }
    for cells in [50, 200] {
        let mut duct = churning(cells, |x| 0.002 * (1.0 + x));
        let closed = cost(duct.clone());
        duct.set_boundary(End::Left, open(P0, 900.0));
        duct.set_boundary(End::Right, open(P0, 300.0));
        duct.set_wall(Wall {
            friction_factor: 0.02,
            heat_transfer_coefficient: 50.0,
            temperature: 600.0,
        });
        println!(
            "{cells} cells: {closed:.1} ns per cell-step closed and bare, {:.1} with open ends and wall terms",
            cost(duct)
        );
    }
}

#[test]
fn the_ghost_beyond_a_face_cannot_carry_burnt_fraction_out_of_range() {
    let cell = Primitive {
        burned_fraction: 0.9,
        ..still(AIR, P0, 300.0)
    };
    let face = Primitive {
        burned_fraction: 1.0,
        ..still(AIR, 1.1 * P0, 300.0)
    };
    let ghost = mirrored_through_face(&face, &cell);
    assert_eq!(ghost.burned_fraction, 1.0);
    assert_close(ghost.pressure, 1.2 * P0, 1e-12, "mirrored pressure");
    // Whatever lies on the other side, the value reconstructed on this face
    // stays between the cell's and the face's.
    let slope = monotonised_central(0.9 - ghost.burned_fraction, 0.5 - 0.9);
    let reconstructed = 0.9 - 0.5 * slope;
    assert!((0.9..=1.0).contains(&reconstructed), "{reconstructed}");
}

/// A pulse sent along a pipe and back off its radiating end, against the same
/// off a wall in the same place, so that what the grid loses cancels: the
/// reflection has the load's size and its end correction.
#[test]
fn a_radiating_end_reflects_as_its_load() {
    assert_reflects_as_its_load(0.0);
}

/// The test above at 10 mm, for an end that also loses `loss` dynamic heads of
/// what comes in.
fn assert_reflects_as_its_load(loss: f64) {
    let radius = 0.053;
    let (length, dx) = (4.0, 0.01);
    let n = (length / dx) as usize;
    let rest = still(AIR, P0, 300.0);
    let c = AIR.sound_speed(P0, rest.density);
    let dt = 0.5 * dx / c;
    for flanged in [false, true] {
        let record = |radiates: bool| -> Vec<f64> {
            let area = std::f64::consts::PI * radius * radius;
            let mut duct = GasDuct::new(length, &areas(n, |_| area), AIR);
            for i in 0..n {
                let x = (i as f64 + 0.5) * dx;
                let p = 100.0 * (-((x - 1.0) / 0.04).powi(2)).exp();
                duct.set_cell(
                    i,
                    Primitive {
                        density: rest.density + p / (c * c),
                        velocity: p / (rest.density * c),
                        pressure: P0 + p,
                        burned_fraction: 0.0,
                    },
                );
            }
            if radiates {
                duct.set_boundary(End::Right, open(P0, 300.0));
                duct.set_radiation(End::Right, flanged);
                duct.set_inflow_loss(End::Right, loss);
            }
            // The echo alone passes 2.5 m: from 3 m of travel to 8 m.
            (0..(8.0 / c / dt) as usize)
                .map(|k| {
                    duct.step(dt).unwrap();
                    let echo = k as f64 * dt * c >= 3.0;
                    if echo {
                        duct.cell(250).pressure - P0
                    } else {
                        0.0
                    }
                })
                .collect()
        };
        let (open, closed) = (record(true), record(false));
        let load = mouth_load::MouthLoad::of(flanged);
        for ka in [0.1, 0.5, 1.0, 2.0] {
            let omega = ka * c / radius;
            let at = |x: &[f64]| {
                x.iter().enumerate().fold((0.0, 0.0), |sum, (k, p)| {
                    let (s, co) = (omega * k as f64 * dt).sin_cos();
                    (sum.0 + p * co, sum.1 - p * s)
                })
            };
            let (a, b) = (at(&open), at(&closed));
            // open / closed = (zeta - 1) / (zeta + 1).
            let square = b.0 * b.0 + b.1 * b.1;
            let got = (
                (a.0 * b.0 + a.1 * b.1) / square,
                (a.1 * b.0 - a.0 * b.1) / square,
            );
            let (re, im) = load.impedance(ka);
            let under = (re + 1.0).powi(2) + im * im;
            let theory = ((re * re + im * im - 1.0) / under, 2.0 * im / under);
            let size = got.0.hypot(got.1) - theory.0.hypot(theory.1);
            let turn =
                (got.1 * theory.0 - got.0 * theory.1).atan2(got.0 * theory.0 + got.1 * theory.1);
            let ends = turn / (2.0 * ka);
            println!("flanged {flanged}, ka {ka}: |R| off by {size:.4}, end by {ends:.4} a");
            assert!(size.abs() <= 0.02 && ends.abs() <= 0.05, "{size} {ends}");
        }
    }
}

/// A steady stream feels no load: it leaves at the outside pressure.
#[test]
fn a_steady_stream_leaves_a_radiating_end_at_the_outside_pressure() {
    let n = 50;
    let mut duct = GasDuct::new(1.0, &areas(n, |_| 0.008), AIR);
    duct.set_boundary(End::Left, open(1.3 * P0, 300.0));
    duct.set_boundary(End::Right, open(P0, 300.0));
    duct.set_radiation(End::Right, false);
    for _ in 0..5000 {
        duct.step(2e-5).unwrap();
    }
    assert!(duct.end_state(End::Right).velocity > 50.0);
    assert_close(
        duct.end_state(End::Right).pressure,
        P0,
        1e-4,
        "exit pressure",
    );
}

/// Draws through a pipe from the air at 101325 Pa into a lower pressure and
/// returns, at its mouth, the total pressure lost [Pa] and the dynamic head.
fn entry_loss(k: f64, radiates: bool) -> (f64, f64) {
    let gas = Ideal {
        gamma: 1.4,
        gas_constant: 287.0,
    };
    let mut duct = GasDuct::new(0.5, &[0.01; 26], gas);
    duct.set_boundary(End::Left, open(101_325.0, 300.0));
    duct.set_boundary(End::Right, open(97_000.0, 300.0));
    duct.set_inflow_loss(End::Left, k);
    if radiates {
        duct.set_radiation(End::Left, false);
    }
    // Long enough for the start-up wave to leave through the two ends.
    for _ in 0..100 {
        duct.step(2.0e-3).unwrap();
    }
    let w = duct.cell(0);
    let mach_squared = w.velocity * w.velocity * w.density / (1.4 * w.pressure);
    let total = w.pressure * (1.0 + 0.2 * mach_squared).powf(3.5);
    (101_325.0 - total, 0.5 * w.density * w.velocity * w.velocity)
}

#[test]
fn air_coming_in_an_open_end_loses_its_share_of_the_dynamic_head() {
    for k in [0.0, 0.05, 0.5] {
        let (lost, head) = entry_loss(k, false);
        println!("k {k}: lost {lost:.1} Pa of a {head:.1} Pa head");
        assert!(head > 1000.0, "{head}");
        assert!((lost / head - k).abs() < 0.03, "{lost} Pa at k {k}");
    }
}

/// A radiating mouth loses the same head to a steady inflow, and the loss is
/// too small on a small pulse to move what the load reflects.
#[test]
fn a_radiating_end_also_loses_its_entry_head() {
    for k in [0.05, 0.5] {
        let (lost, head) = entry_loss(k, true);
        assert!(head > 1000.0, "{head}");
        assert!((lost / head - k).abs() < 0.03, "{lost} Pa at k {k}");
    }
    assert_reflects_as_its_load(0.5);
}

/// A pulse in 700 K gas sent out of a radiating end into 300 K air: what the
/// pipe loses, one less the square of what comes back against a wall in the
/// same place, is what the mouth radiates from the flow through it into that
/// air. To .04 of the incident energy, the limit of the straight pipe's energy
/// benchmark: its two 0.02 on `|R|`.
#[test]
fn a_hot_mouth_radiates_the_energy_the_pipe_loses() {
    use crate::audio::gas_path::incident;
    use crate::audio::radiation::Mouth;

    let radius = 0.053;
    let area = std::f64::consts::PI * radius * radius;
    let (length, dx) = (4.0, 0.01);
    let n = (length / dx) as usize;
    let rest = still(AIR, P0, 700.0);
    let c = AIR.sound_speed(P0, rest.density);
    let dt = 0.5 * dx / c;
    let outside = still(AIR, P0, 300.0);
    let outside = outside.density * AIR.sound_speed(P0, outside.density);

    let mut duct = GasDuct::new(length, &areas(n, |_| area), AIR);
    for i in 0..n {
        duct.set_cell(i, rest);
    }
    let mut wall = duct.clone();
    duct.set_boundary(End::Right, open(P0, 300.0));
    duct.set_radiation(End::Right, false);
    // At rest until the load has taken the duct's gas.
    advance(&mut duct, 0.2);
    let lip = duct.lip_gas(End::Right);
    assert!((lip.excess - 400.0).abs() < 1.0, "{}", lip.excess);

    let mut mouth = Mouth::new((1.0 / dt) as f32, radius as f32, false, c as f32);
    mouth.heat(lip.excess);
    // The echo past 2.5 m, the pressure arriving at the wall and the radiated.
    let (mut back, mut back_wall) = (Vec::new(), Vec::new());
    let (mut arriving, mut radiated) = (Vec::new(), Vec::new());
    for duct in [&mut duct, &mut wall] {
        for i in 0..n {
            let x = (i as f64 + 0.5) * dx;
            let p = 100.0 * (-((x - 1.0) / 0.04).powi(2)).exp();
            duct.set_cell(
                i,
                Primitive {
                    density: rest.density + p / (c * c),
                    velocity: p / (rest.density * c),
                    pressure: P0 + p,
                    burned_fraction: 0.0,
                },
            );
        }
    }
    for k in 0..(8.0 / c / dt) as usize {
        duct.step(dt).unwrap();
        wall.step(dt).unwrap();
        let echo = |duct: &GasDuct| {
            if k as f64 * dt * c >= 3.0 {
                duct.cell(250).pressure - P0
            } else {
                0.0
            }
        };
        back.push(echo(&duct));
        back_wall.push(echo(&wall));
        arriving.push(0.5 * (wall.cell(n - 1).pressure - P0));
        let volume = duct.end_state(End::Right).velocity * area;
        let wave = incident(volume as f32, outside as f32, &lip, area as f32);
        radiated.push(f64::from(mouth.radiate_flow(wave)));
    }
    for ka in [0.25, 0.5, 1.0] {
        let omega = ka * c / radius;
        let energy = |x: &[f64]| {
            let (re, im) = x.iter().enumerate().fold((0.0, 0.0), |sum, (k, p)| {
                let (s, co) = (omega * k as f64 * dt).sin_cos();
                (sum.0 + p * co, sum.1 - p * s)
            });
            re * re + im * im
        };
        let lost = 1.0 - energy(&back) / energy(&back_wall);
        // Over a sphere of 1 m of the air outside, against the plane wave in
        // the pipe.
        let sphere = 4.0 * std::f64::consts::PI / outside;
        let share = sphere * energy(&radiated) / (area / (rest.density * c) * energy(&arriving));
        println!("ka {ka}: lost {lost:.4}, radiated {share:.4}");
        assert!((lost - share).abs() <= 0.04, "ka {ka}: {lost} {share}");
    }
}
