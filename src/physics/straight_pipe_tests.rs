//! A straight pipe, where exact answers exist: the gas solver, its open end and
//! the radiation from it against textbook results.
//!
//! Every tolerance here was set from the theory's own accuracy before the
//! solver's figure was looked at. A test the code fails is ignored as a known
//! gap and prints its figures; run with `--ignored --nocapture`.

use std::f64::consts::{PI, TAU};

use crate::audio::gas_path::radiate;
use crate::audio::propagation::{Aperture, Listener, PropagationModel};
use crate::audio::radiation::Mouth;
use crate::physics::gas_duct::{
    physical_flux, Boundary, End, Gas, GasDuct, Ideal, Primitive, Wall,
};
use crate::physics::gas_junction::GasNetwork;
use crate::physics::thermal::{gas_film_coefficient, EXHAUST_PRANDTL, EXHAUST_VISCOSITY};

const AIR: Ideal = Ideal {
    gamma: 1.4,
    gas_constant: 287.0,
};
const P0: f64 = 101_325.0;

/// Gas at rest or in uniform motion at `P0`, and its speed of sound.
fn uniform(temperature: f64, velocity: f64) -> (Primitive, f64) {
    let w = Primitive {
        density: AIR.density(P0, temperature),
        velocity,
        pressure: P0,
        burned_fraction: 0.0,
    };
    (w, AIR.sound_speed(P0, w.density))
}

/// A duct of constant `area` on cells of about `dx`.
fn pipe(length: f64, area: f64, dx: f64) -> GasDuct {
    let n = (length / dx).round() as usize;
    GasDuct::new(length, &vec![area; n + 1], AIR)
}

/// The linear wave of pressure `p` running right (`+1`) or left (`-1`) on top
/// of `w`.
fn with_wave(w: Primitive, c: f64, p: f64, direction: f64) -> Primitive {
    Primitive {
        density: w.density + p / (c * c),
        velocity: w.velocity + direction * p / (w.density * c),
        pressure: w.pressure + p,
        ..w
    }
}

/// `sum x(t) exp(-2 pi i f t) dt` of a record sampled every `dt`.
fn fourier(record: &[f64], dt: f64, f: f64) -> (f64, f64) {
    let mut sum = (0.0, 0.0);
    for (k, x) in record.iter().enumerate() {
        let (s, c) = (TAU * f * k as f64 * dt).sin_cos();
        sum.0 += x * c * dt;
        sum.1 -= x * s * dt;
    }
    sum
}

// ---------------------------------------------------------------------------
// Wave steepening
// ---------------------------------------------------------------------------

/// The tone's wavelength [m]: 199.5 Hz in this air, and a whole number of
/// cells on every grid tried.
const WAVELENGTH: f64 = 1.74;
/// Before the shock Fubini's series is exact for the velocity of a simple wave.
const FUBINI_TOLERANCE: f64 = 0.05;
/// The sawtooth is weak-shock theory's asymptote, some per cent off at three
/// shock distances.
const SAWTOOTH_TOLERANCE: f64 = 0.10;

/// Bessel function of the first kind, from Bessel's integral.
fn bessel_j(n: u32, x: f64) -> f64 {
    let steps = 2000;
    let f = |t: f64| (f64::from(n) * t - x * t.sin()).cos();
    let inner: f64 = (1..steps).map(|i| f(PI * i as f64 / steps as f64)).sum();
    (inner + 0.5 * (f(0.0) + f(PI))) / steps as f64
}

fn fubini(n: u32, s: f64) -> f64 {
    let x = f64::from(n) * s;
    2.0 * bessel_j(n, x) / x
}

/// Harmonics `1..=16` of the velocity, as fractions of the initial amplitude,
/// after each of `sigmas` shock distances.
///
/// A burst of right-running simple wave, `u = u0 sin kx` with `c = c0 + (g - 1)
/// u / 2`, is an exact solution until it shocks: its velocity is Fubini's
/// series with `s = (g + 1) / 2 k u0 t`. The wavelength about its middle is
/// read.
fn steepened(dx: f64, amplitude: f64, sigmas: &[f64]) -> Vec<[f64; 16]> {
    let (rest, c0) = uniform(300.0, 0.0);
    let g = AIR.gamma;
    let k = TAU / WAVELENGTH;
    let u0 = amplitude / (rest.density * c0);
    let shock_time = 1.0 / (0.5 * (g + 1.0) * k * u0);
    let centre = 4.0 * WAVELENGTH;
    let last = sigmas.last().copied().unwrap_or(0.0) * shock_time;
    let cells = ((centre + c0 * last + 4.0 * WAVELENGTH) / dx).ceil() as usize;
    let mut duct = GasDuct::new(cells as f64 * dx, &vec![0.002; cells + 1], AIR);
    for i in 0..cells {
        let x = (i as f64 + 0.5) * dx;
        // Flat over five wavelengths, eased out over one more at each end.
        let from_edge = 3.5 - (x - centre).abs() / WAVELENGTH;
        let envelope = (0.5 * PI * from_edge.clamp(0.0, 1.0)).sin().powi(2);
        let u = u0 * envelope * (k * (x - centre)).sin();
        let ratio = (c0 + 0.5 * (g - 1.0) * u) / c0;
        duct.set_cell(
            i,
            Primitive {
                density: rest.density * ratio.powf(2.0 / (g - 1.0)),
                velocity: u,
                pressure: P0 * ratio.powf(2.0 * g / (g - 1.0)),
                burned_fraction: 0.0,
            },
        );
    }
    let per_wave = (WAVELENGTH / dx).round() as usize;
    let mut time = 0.0;
    sigmas
        .iter()
        .map(|s| {
            let target = s * shock_time;
            let calls = ((target - time) / 1e-3).ceil().max(1.0);
            for _ in 0..calls as usize {
                duct.step((target - time) / calls).expect("step failed");
            }
            time = target;
            let first = ((centre + c0 * time - 0.5 * WAVELENGTH) / dx).round() as usize;
            std::array::from_fn(|n| {
                let n = (n + 1) as f64;
                let (mut re, mut im) = (0.0, 0.0);
                for i in first..first + per_wave {
                    let x = (i as f64 + 0.5) * dx;
                    let (s, c) = (n * k * x).sin_cos();
                    re += duct.cell(i).velocity * c;
                    im += duct.cell(i).velocity * s;
                }
                // A cell holds the average, which lowers a harmonic a little.
                let half = 0.5 * n * k * dx;
                2.0 * re.hypot(im) / per_wave as f64 / u0 * half / half.sin()
            })
        })
        .collect()
}

/// The worst relative error of harmonics 1 to 4 before the shock.
fn fubini_error(dx: f64) -> f64 {
    let sigmas = [0.3, 0.6, 0.9];
    let mut worst = 0.0f64;
    for amplitude in [5_000.0, 20_000.0] {
        for (s, got) in sigmas.iter().zip(steepened(dx, amplitude, &sigmas)) {
            for n in [1, 2, 3, 4, 8, 16] {
                let theory = fubini(n, *s);
                // Nothing worth a percentage in a harmonic 60 dB down.
                if theory.abs() < 1e-3 {
                    continue;
                }
                let error = got[n as usize - 1] / theory - 1.0;
                println!(
                    "{} mm, {} kPa, s {s}, n {n}: {:.5} against {theory:.5}, {:+.1} %",
                    dx * 1e3,
                    amplitude * 1e-3,
                    got[n as usize - 1],
                    100.0 * error
                );
                if n <= 4 {
                    worst = worst.max(error.abs());
                }
            }
        }
    }
    worst
}

/// Harmonic `n` of the weak-shock solution at `s > pi / 2` (Blackstock 1966).
fn blackstock(n: u32, s: f64) -> f64 {
    // The phase the shock has reached: `phi = s sin phi`.
    let mut phi = 2.0;
    for _ in 0..60 {
        phi -= (phi - s * f64::sin(phi)) / (1.0 - s * f64::cos(phi));
    }
    let n = f64::from(n);
    let steps = 4000;
    let h = (PI - phi) / steps as f64;
    let integral: f64 = (0..steps)
        .map(|i| {
            let p = phi + (i as f64 + 0.5) * h;
            (n * (p - s * p.sin())).cos() * h
        })
        .sum();
    2.0 / (n * PI) * phi.sin() + 2.0 / (n * PI * s) * integral
}

/// The worst relative error of harmonics 1 to 4 against the sawtooth at three
/// shock distances.
fn sawtooth_error(dx: f64) -> f64 {
    let mut worst = 0.0f64;
    for amplitude in [5_000.0, 20_000.0] {
        let got = steepened(dx, amplitude, &[3.0])[0];
        for n in [1, 2, 3, 4, 8, 16] {
            let theory = 2.0 / (f64::from(n) * 4.0);
            let error = got[n as usize - 1] / theory - 1.0;
            println!(
                "{} mm, {} kPa, s 3, n {n}: {:.5} against sawtooth {theory:.5} ({:+.1} %), Blackstock {:.5}",
                dx * 1e3,
                amplitude * 1e-3,
                got[n as usize - 1],
                100.0 * error,
                blackstock(n, 3.0)
            );
            if n <= 4 {
                worst = worst.max(error.abs());
            }
        }
    }
    worst
}

fn assert_within(worst: f64, tolerance: f64) {
    assert!(worst <= tolerance, "worst error {worst:.4}");
}

#[test]
fn a_finite_tone_steepens_as_fubini_predicts_on_a_20_mm_grid() {
    assert_within(fubini_error(0.020), FUBINI_TOLERANCE);
}

#[test]
fn a_finite_tone_steepens_as_fubini_predicts_on_a_10_mm_grid() {
    assert_within(fubini_error(0.010), FUBINI_TOLERANCE);
}

#[test]
fn a_finite_tone_steepens_as_fubini_predicts_on_a_5_mm_grid() {
    assert_within(fubini_error(0.005), FUBINI_TOLERANCE);
}

#[test]
fn a_shocked_tone_becomes_the_sawtooth_on_a_20_mm_grid() {
    assert_within(sawtooth_error(0.020), SAWTOOTH_TOLERANCE);
}

#[test]
fn a_shocked_tone_becomes_the_sawtooth_on_a_10_mm_grid() {
    assert_within(sawtooth_error(0.010), SAWTOOTH_TOLERANCE);
}

#[test]
fn a_shocked_tone_becomes_the_sawtooth_on_a_5_mm_grid() {
    assert_within(sawtooth_error(0.005), SAWTOOTH_TOLERANCE);
}

// ---------------------------------------------------------------------------
// The open end
// ---------------------------------------------------------------------------

/// Bore radius of the S65's tail [m].
const TAIL_RADIUS: f64 = 0.053;

/// `(ka, |R|, end correction / a)` of an unflanged circular pipe: H. Levine and
/// J. Schwinger, Phys. Rev. 73, 383 (1948), their two integrals evaluated by
/// quadrature. The long-wave limits are `exp(-(ka)^2 / 2)` and 0.6133.
const LEVINE_SCHWINGER: [(f64, f64, f64); 7] = [
    (0.05, 0.9988, 0.6123),
    (0.1, 0.9951, 0.6110),
    (0.25, 0.9707, 0.6032),
    (0.5, 0.8964, 0.5818),
    (1.0, 0.6951, 0.5274),
    (1.5, 0.5008, 0.4713),
    (2.0, 0.3462, 0.4169),
];
const REFLECTION_TOLERANCE: f64 = 0.02;
const END_CORRECTION_TOLERANCE: f64 = 0.05;

/// A small pulse sent into a pipe of `length`, and the pressure at 2.5 m until
/// it has gone by and come back.
fn echo(length: f64, open: bool, dx: f64) -> (Vec<f64>, Vec<f64>, f64) {
    let (rest, c) = uniform(300.0, 0.0);
    let mut duct = pipe(length, PI * TAIL_RADIUS * TAIL_RADIUS, dx);
    for i in 0..duct.cells() {
        let x = (i as f64 + 0.5) * duct.dx();
        let p = 100.0 * (-((x - 1.0) / 0.04).powi(2)).exp();
        duct.set_cell(i, with_wave(rest, c, p, 1.0));
    }
    if open {
        duct.set_boundary(
            End::Right,
            Boundary::Open {
                pressure: P0,
                temperature: 300.0,
                burned_fraction: 0.0,
            },
        );
        duct.set_radiation(End::Right, false);
    }
    // Read at 2.5 m exactly: two ducts of unequal length do not have their
    // cell centres in the same places.
    let at = 2.5 / duct.dx() - 0.5;
    let (probe, along) = (at as usize, at.fract());
    let dt = 0.5 * dx / c;
    // Gone by at 3 m of travel; the echo of the left wall arrives after 9 m.
    let (gate, end) = ((3.0 / c / dt) as usize, (8.0 / c / dt) as usize);
    let record: Vec<f64> = (0..end)
        .map(|_| {
            duct.step(dt).expect("step failed");
            (1.0 - along) * duct.cell(probe).pressure + along * duct.cell(probe + 1).pressure - P0
        })
        .collect();
    (record[..gate].to_vec(), record[gate..].to_vec(), dt)
}

/// `|R|` and the end correction over the radius of the open end as the exhaust
/// builds it, at each `ka`: the radiating load on the mouth, against a wall where
/// the mouth is, so that what the grid loses on the way cancels.
fn open_end_of_the_chain(dx: f64, kas: &[f64]) -> Vec<(f64, f64)> {
    let length = 4.0;
    let (_, open, dt) = echo(length, true, dx);
    let (_, closed, _) = echo(length, false, dx);
    let (_, c) = uniform(300.0, 0.0);
    kas.iter()
        .map(|ka| {
            let f = ka * c / (TAU * TAIL_RADIUS);
            let a = fourier(&open, dt, f);
            let b = fourier(&closed, dt, f);
            // open / closed = -|R| exp(-2 i k d)
            let re = -(a.0 * b.0 + a.1 * b.1) / (b.0 * b.0 + b.1 * b.1);
            let im = -(a.1 * b.0 - a.0 * b.1) / (b.0 * b.0 + b.1 * b.1);
            let k = TAU * f / c;
            (re.hypot(im), -im.atan2(re) / (2.0 * k) / TAIL_RADIUS)
        })
        .collect()
}

/// The reflection `radiation.rs` holds, which the gas exhaust never asks for.
fn mouth_filter_reflection(ka: f64) -> f64 {
    let (_, c) = uniform(300.0, 0.0);
    let rate = 48_000.0;
    let mut mouth = Mouth::new(rate as f32, TAIL_RADIUS as f32, false, c as f32);
    let response: Vec<f64> = (0..4800)
        .map(|i| f64::from(mouth.reflect(if i == 0 { 1.0 } else { 0.0 })))
        .collect();
    let r = fourier(&response, 1.0, ka * c / (TAU * TAIL_RADIUS) / rate);
    r.0.hypot(r.1)
}

/// Whether the chain matches the theory for every `ka` up to `limit` on each
/// of the `grids`.
fn open_end_error(limit: f64, grids: &[f64]) {
    let rows: Vec<_> = LEVINE_SCHWINGER.iter().filter(|r| r.0 <= limit).collect();
    let kas: Vec<f64> = rows.iter().map(|r| r.0).collect();
    let mut worst = (0.0f64, 0.0f64);
    for &dx in grids {
        for (row, got) in rows.iter().zip(open_end_of_the_chain(dx, &kas)) {
            println!(
                "{} mm, ka {}: |R| {:.4} against {:.4}, end correction {:.4} a against {:.4}; unused Mouth::reflect |R| {:.4}",
                dx * 1e3,
                row.0,
                got.0,
                row.1,
                got.1,
                row.2,
                mouth_filter_reflection(row.0)
            );
            worst.0 = worst.0.max((got.0 - row.1).abs());
            worst.1 = worst.1.max((got.1 - row.2).abs());
        }
    }
    assert!(
        worst.0 <= REFLECTION_TOLERANCE && worst.1 <= END_CORRECTION_TOLERANCE,
        "worst |R| error {:.4}, end correction {:.4} a",
        worst.0,
        worst.1
    );
}

#[test]
fn an_open_end_is_a_pressure_release_one_end_correction_out_at_long_waves() {
    open_end_error(0.1, &[0.020, 0.010]);
}

#[test]
fn an_open_end_follows_levine_and_schwinger_up_to_ka_of_two_on_a_10_mm_grid() {
    open_end_error(2.0, &[0.010]);
}

#[test]
#[ignore = "waiting for a finer grid: 20 mm keeps only 22 % of a 1.5 kHz pulse over this path"]
fn an_open_end_follows_levine_and_schwinger_up_to_ka_of_two_on_a_20_mm_grid() {
    open_end_error(2.0, &[0.020]);
}

/// Power a mouth radiates over the power arriving at it, through the gas
/// path's radiation.
fn radiated_share(ka: f64) -> f64 {
    let (rest, c) = uniform(300.0, 0.0);
    let rate = 192_000.0;
    let f = ka * c / (TAU * TAIL_RADIUS);
    let mut mouth = Mouth::new(rate as f32, TAIL_RADIUS as f32, false, c as f32);
    let n = 192_000;
    let mut square = 0.0;
    for i in 0..n {
        let incident = (TAU * f * i as f64 / rate).sin();
        let p = f64::from(radiate(&mut mouth, rate as f32, incident as f32));
        if i >= n / 2 {
            square += p * p / (n / 2) as f64;
        }
    }
    // Over a sphere of 1 m, against the plane wave's `p^2 A / (rho c)`.
    let radiated = 4.0 * PI * square / (rest.density * c);
    let arriving = 0.5 * PI * TAIL_RADIUS * TAIL_RADIUS / (rest.density * c);
    radiated / arriving
}

#[test]
fn what_a_mouth_radiates_is_taken_out_of_the_pipe() {
    let kas = [0.25, 0.5, 1.0, 1.5, 2.0];
    let mut worst = 0.0f64;
    for (ka, got) in kas.iter().zip(open_end_of_the_chain(0.010, &kas)) {
        let (removed, radiated) = (1.0 - got.0 * got.0, radiated_share(*ka));
        let theory = LEVINE_SCHWINGER.iter().find(|r| r.0 == *ka).unwrap().1;
        println!(
            "ka {ka}: taken out of the pipe {removed:.4}, radiated {radiated:.4}, Levine-Schwinger both {:.4}",
            1.0 - theory * theory
        );
        worst = worst.max((removed - radiated).abs());
    }
    assert!(worst <= 2.0 * REFLECTION_TOLERANCE, "{worst:.4}");
}

// ---------------------------------------------------------------------------
// The radiated pressure
// ---------------------------------------------------------------------------

/// The monopole is exact to `(ka)^2 / 2`, under 1 % here.
const MONOPOLE_TOLERANCE: f64 = 0.02;

/// Peak pressure at `distance` behind a mouth passing `Q = q sin wt`, through
/// the gas path's radiation and the propagation to the listener.
fn heard(f: f64, q: f64, distance: f32) -> f64 {
    let rate = 48_000.0f32;
    let (ambient, _) = uniform(300.0, 0.0);
    // Exhaust in the pipe, cold air outside.
    let c = 600.0;
    let area = PI * TAIL_RADIUS * TAIL_RADIUS;
    let mut mouth = Mouth::new(rate, TAIL_RADIUS as f32, false, c as f32);
    let outlet = [0.0, -2.3, 0.35];
    let aperture = |p| Aperture::new(p, area as f32, [0.0, -1.0, 0.0]);
    let mut path = PropagationModel::from_sources(
        Listener::new([outlet[0], outlet[1] - distance, outlet[2]]),
        vec![crate::audio::PropagationSource::new(
            "tailpipe_0",
            aperture(outlet),
            rate,
            true,
        )],
        rate,
    )
    .with_direct_monitoring(true);
    let mut peak = 0.0f32;
    for i in 0..48_000 {
        let volume = q * (TAU * f * f64::from(i) / f64::from(rate)).sin();
        // As the gas path turns a volume flow into the arriving wave.
        let incident = c * ambient.density * volume / (2.0 * area);
        let p = radiate(&mut mouth, rate, incident as f32);
        let (left, right) = path.step_sources(&[p], None);
        if i > 9_600 {
            peak = peak.max(0.5 * (left + right).abs());
        }
    }
    f64::from(peak)
}

#[test]
fn a_mouth_is_heard_as_a_monopole_of_its_volume_flow_at_one_metre() {
    let (ambient, _) = uniform(300.0, 0.0);
    for f in [30.0, 100.0, 200.0] {
        for distance in [1.0f32, 2.0] {
            let q = 0.05;
            let theory = ambient.density * TAU * f * q / (4.0 * PI * f64::from(distance));
            let got = heard(f, q, distance);
            println!(
                "{f} Hz at {distance} m: {got:.4} Pa against {theory:.4}, {:+.2} dB",
                20.0 * (got / theory).log10()
            );
            assert!((got / theory - 1.0).abs() <= MONOPOLE_TOLERANCE);
        }
    }
}

// ---------------------------------------------------------------------------
// Hot gas, mean flow, closed and open
// ---------------------------------------------------------------------------

const RESONANCE_TOLERANCE: f64 = 0.005;

/// The first three resonances of a 1 m pipe of 900 K gas at `mach`, its inlet
/// holding the velocity fixed and its outlet open.
fn resonances(mach: f64) -> [(f64, f64); 3] {
    let (length, area) = (1.0, 0.002);
    let (rest, c) = uniform(900.0, 0.0);
    let flow = mach * c;
    let gas: Gas = AIR.into();
    let g = AIR.gamma;
    let mut duct = pipe(length, area, 0.01);
    for i in 0..duct.cells() {
        let x = (i as f64 + 0.5) * duct.dx();
        let p = 20.0 * (-(x / 0.1).powi(2)).exp();
        let w = Primitive {
            density: rest.density + p / (c * c),
            velocity: flow,
            pressure: P0 + p,
            burned_fraction: 0.0,
        };
        duct.set_cell(i, w);
    }
    duct.set_boundary(
        End::Right,
        Boundary::Open {
            pressure: P0,
            temperature: 900.0,
            burned_fraction: 0.0,
        },
    );
    let dt = 0.6 * duct.dx() / (c * (1.0 + mach));
    let steps = (0.4 / dt) as usize;
    let mut record = Vec::with_capacity(steps);
    for k in 0..steps {
        // The invariant arriving at the inlet, carried out to its face.
        let invariant = |i| {
            let w = duct.cell(i);
            w.velocity - 2.0 * AIR.sound_speed(w.pressure, w.density) / (g - 1.0)
        };
        let arriving = 1.5 * invariant(0) - 0.5 * invariant(1);
        let ratio = 0.5 * (g - 1.0) * (flow - arriving) / c;
        let face = Primitive {
            density: rest.density * ratio.powf(2.0 / (g - 1.0)),
            velocity: flow,
            pressure: P0 * ratio.powf(2.0 * g / (g - 1.0)),
            burned_fraction: 0.0,
        };
        duct.set_boundary(End::Left, Boundary::Flux(physical_flux(&gas, &face, area)));
        duct.step(dt).expect("step failed");
        let hann = (PI * k as f64 / steps as f64).sin().powi(2);
        record.push((duct.cell(0).pressure - P0) * hann);
    }
    std::array::from_fn(|n| {
        let theory = (2 * n + 1) as f64 * c * (1.0 - mach * mach) / (4.0 * length);
        let level = |f| {
            let x = fourier(&record, dt, f);
            x.0.hypot(x.1)
        };
        let step = 0.5;
        let best = (-60..=60)
            .map(|i| theory + step * f64::from(i))
            .max_by(|a, b| level(*a).total_cmp(&level(*b)))
            .unwrap_or(theory);
        let (l, m, r) = (level(best - step), level(best), level(best + step));
        (best + step * 0.5 * (l - r) / (l - 2.0 * m + r), theory)
    })
}

#[test]
fn a_hot_pipe_with_mean_flow_resonates_at_c_times_one_less_mach_squared() {
    for mach in [0.1, 0.3] {
        for (got, theory) in resonances(mach) {
            println!("Mach {mach}: {got:.2} Hz against {theory:.2}");
            assert!((got / theory - 1.0).abs() <= RESONANCE_TOLERANCE);
        }
    }
}

/// Kirchhoff's formula for a wide tube is good to a few per cent.
const DAMPING_TOLERANCE: f64 = 0.10;

/// Bore of the pipe the damping is measured in [m].
const DAMPED_BORE: f64 = 0.063;

/// The wall the exhaust would give a pipe carrying gas at `mach` and 900 K.
fn exhaust_wall(mach: f64) -> Wall {
    let (rest, c) = uniform(900.0, 0.0);
    let d = DAMPED_BORE;
    let flow = rest.density * mach * c * 0.25 * PI * d * d;
    let reynolds = 4.0 * flow / (PI * d * EXHAUST_VISCOSITY);
    // As `GasExhaust::set_walls` has it.
    let friction_factor = if reynolds < 2_300.0 {
        64.0 / reynolds.max(640.0)
    } else {
        0.316 * reynolds.powf(-0.25)
    };
    Wall {
        friction_factor,
        heat_transfer_coefficient: gas_film_coefficient(flow, d),
        temperature: 900.0,
    }
}

/// The amplitude of a 10 Pa tone after it has run one metre downstream.
fn tone_after_a_metre(frequency: f64, mach: f64, dx: f64, wall: Wall) -> f64 {
    let (rest, c) = uniform(900.0, 0.0);
    let flowing = Primitive {
        velocity: mach * c,
        ..rest
    };
    let wavelength = (c + flowing.velocity) / frequency;
    // The wave's own wavelength: the flow stretches it in space.
    let spatial = c * (1.0 + mach) / frequency;
    let k = TAU / spatial;
    let n = ((6.0 * wavelength + 5.0) / dx).round() as usize;
    let centre = 2.0 + 3.0 * spatial;
    let area = 0.25 * PI * DAMPED_BORE * DAMPED_BORE;
    let run = |burst: f64| {
        let mut duct = GasDuct::new(n as f64 * dx, &vec![area; n + 1], AIR);
        for i in 0..n {
            let x = (i as f64 + 0.5) * dx;
            let from_edge = 3.0 - (x - centre).abs() / spatial;
            let envelope = (0.5 * PI * from_edge.clamp(0.0, 1.0)).sin().powi(2);
            let p = burst * envelope * (k * (x - centre)).sin();
            duct.set_cell(i, with_wave(flowing, c, p, 1.0));
        }
        duct.set_wall(wall);
        duct.step(1.0 / (c * (1.0 + mach))).expect("step failed");
        duct
    };
    // Against the same pipe with no burst, which takes the mean flow out.
    let (burst, base) = (run(10.0), run(0.0));
    let (mut ss, mut cc, mut sc, mut ps, mut pc) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for i in 0..n {
        let x = (i as f64 + 0.5) * dx - (centre + 1.0);
        if x.abs() <= spatial {
            let (s, co) = (k * x).sin_cos();
            let p = burst.cell(i).pressure - base.cell(i).pressure;
            ss += s * s;
            cc += co * co;
            sc += s * co;
            ps += p * s;
            pc += p * co;
        }
    }
    let det = ss * cc - sc * sc;
    ((ps * cc - pc * sc) / det).hypot((pc * ss - ps * sc) / det)
}

/// Attenuation the walls add [Np/m], beyond what the grid loses without them.
fn wall_attenuation(frequency: f64, mach: f64, dx: f64) -> f64 {
    let bare = tone_after_a_metre(frequency, mach, dx, Wall::default());
    let walled = tone_after_a_metre(frequency, mach, dx, exhaust_wall(mach));
    (bare / walled).ln()
}

/// Kirchhoff's boundary-layer attenuation of a plane wave in still gas [Np/m].
fn kirchhoff(frequency: f64) -> f64 {
    let (rest, c) = uniform(900.0, 0.0);
    let nu = EXHAUST_VISCOSITY / rest.density;
    (0.5 * nu * TAU * frequency).sqrt() / (0.5 * DAMPED_BORE * c)
        * (1.0 + (AIR.gamma - 1.0) / EXHAUST_PRANDTL.sqrt())
}

#[test]
#[ignore = "known gap: only steady friction and film heat transfer, no oscillating boundary layer"]
fn walls_damp_a_tone_as_kirchhoff_says() {
    let (_, c) = uniform(900.0, 0.0);
    let decibels = 20.0 / std::f64::consts::LN_10;
    let mut worst = 0.0f64;
    for frequency in [100.0, 500.0, 2000.0] {
        let theory = kirchhoff(frequency);
        let grid = |dx| {
            let left = tone_after_a_metre(frequency, 0.0, dx, Wall::default());
            -decibels * (left / 10.0).ln()
        };
        println!(
            "{frequency} Hz: Kirchhoff {:.4} dB/m; the grid alone loses {:.4} dB/m at 20 mm, {:.4} at 10 mm",
            decibels * theory,
            grid(0.020),
            grid(0.010)
        );
        // Levine and Schwinger's loss at the open end of a 1 m closed-open
        // pipe, per metre of travel; the chain has none.
        let ka = TAU * frequency / c * 0.5 * DAMPED_BORE;
        let radiation = 0.25 * ka * ka;
        for mach in [0.0, 0.1, 0.3] {
            let ours = wall_attenuation(frequency, mach, 0.010);
            let k = TAU * frequency / c;
            println!(
                "  Mach {mach}: walls {:.4} dB/m, {:.3} of Kirchhoff, {:.4} dB/m short; Q of a 1 m pipe {:.0} against {:.0}",
                decibels * ours,
                ours / theory,
                decibels * (theory - ours),
                k / (2.0 * ours),
                k / (2.0 * (theory + radiation))
            );
            if mach == 0.0 {
                worst = worst.max((ours / theory - 1.0).abs());
            }
        }
    }
    assert!(worst <= DAMPING_TOLERANCE, "{worst:.3}");
}

// ---------------------------------------------------------------------------
// A sudden expansion
// ---------------------------------------------------------------------------

const JUMP_TOLERANCE: f64 = 0.02;
/// Borda-Carnot's momentum balance against measured losses is good to about
/// ten per cent.
const LOSS_TOLERANCE: f64 = 0.10;
const NARROW: f64 = 0.002;
const WIDE: f64 = 0.008;

fn solve3(mut m: [[f64; 4]; 3]) -> [f64; 3] {
    for col in 0..3 {
        let pivot = (col..3)
            .max_by(|&a, &b| m[a][col].abs().total_cmp(&m[b][col].abs()))
            .unwrap_or(col);
        m.swap(col, pivot);
        let lead = m[col];
        for (i, row) in m.iter_mut().enumerate() {
            if i != col {
                let factor = row[col] / lead[col];
                for (value, lead) in row.iter_mut().zip(lead) {
                    *value -= factor * lead;
                }
            }
        }
    }
    std::array::from_fn(|i| m[i][3] / m[i][i])
}

/// Newton's method on three unknowns with a differenced Jacobian.
fn newton(mut x: [f64; 3], scale: [f64; 3], f: impl Fn([f64; 3]) -> [f64; 3]) -> [f64; 3] {
    for _ in 0..20 {
        let r = f(x);
        let mut m = [[0.0; 4]; 3];
        for j in 0..3 {
            let mut moved = x;
            moved[j] += 1e-6 * scale[j];
            let s = f(moved);
            for i in 0..3 {
                m[i][j] = (s[i] - r[i]) / (1e-6 * scale[j]);
            }
        }
        for i in 0..3 {
            m[i][3] = -r[i];
        }
        let step = solve3(m);
        for (x, step) in x.iter_mut().zip(step) {
            *x += step;
        }
    }
    x
}

/// Mass, momentum with the step's face at the upstream pressure, and total
/// enthalpy across a sudden expansion (Borda-Carnot).
fn jump(a: &Primitive, b: &Primitive) -> [f64; 3] {
    let h = |w: &Primitive| {
        AIR.gamma / (AIR.gamma - 1.0) * w.pressure / w.density + 0.5 * w.velocity * w.velocity
    };
    [
        a.density * a.velocity * NARROW - b.density * b.velocity * WIDE,
        a.pressure * WIDE + a.density * a.velocity * a.velocity * NARROW
            - (b.pressure + b.density * b.velocity * b.velocity) * WIDE,
        h(a) - h(b),
    ]
}

fn downstream(a: &Primitive) -> Primitive {
    let state = |x: [f64; 3]| Primitive {
        density: x[0],
        velocity: x[1],
        pressure: x[2],
        burned_fraction: 0.0,
    };
    let guess = [a.density, a.velocity * NARROW / WIDE, a.pressure];
    let scale = [a.density, 100.0, a.pressure];
    state(newton(guess, scale, |x| jump(a, &state(x))))
}

/// The linear reflection and transmission of pressure from the upstream side.
fn jump_acoustics(a: &Primitive, b: &Primitive) -> (f64, f64) {
    let c = |w: &Primitive| AIR.sound_speed(w.pressure, w.density);
    let (ca, cb) = (c(a), c(b));
    let x = newton([0.0; 3], [1.0; 3], |x| {
        let up = with_wave(with_wave(*a, ca, 1.0, 1.0), ca, x[0], -1.0);
        let mut down = with_wave(*b, cb, x[1], 1.0);
        // The entropy wave the jump sheds: density alone.
        down.density += x[2] / (cb * cb);
        jump(&up, &down)
    });
    (x[0], x[1])
}

fn total_pressure(w: &Primitive) -> f64 {
    let g = AIR.gamma;
    let c = AIR.sound_speed(w.pressure, w.density);
    w.pressure * (1.0 + 0.5 * (g - 1.0) * (w.velocity / c).powi(2)).powf(g / (g - 1.0))
}

/// What the area jump of the network does at about `mach` upstream.
struct Expansion {
    /// Upstream and downstream states beside the jump.
    states: (Primitive, Primitive),
    reflection: f64,
    transmission: f64,
}

fn expansion(mach: f64) -> Expansion {
    let (length, dx) = (15.0, 0.01);
    let (rest, c) = uniform(300.0, 0.0);
    let upstream = Primitive {
        velocity: mach * c,
        ..rest
    };
    let below = downstream(&upstream);
    let run = |pulse: f64| {
        let mut network = GasNetwork::new(AIR);
        let mut a = pipe(length, NARROW, dx);
        for i in 0..a.cells() {
            let x = (i as f64 + 0.5) * dx;
            let p = pulse * (-((x - (length - 5.0)) / 0.15).powi(2)).exp();
            a.set_cell(i, with_wave(upstream, c, p, 1.0));
        }
        let mut b = pipe(length, WIDE, dx);
        b.fill(below);
        let (a, b) = (network.add_duct(a), network.add_duct(b));
        network.join((a, End::Right), (b, End::Left));
        // 1 m before the jump and 1 m after, for 25 ms.
        let cells = network.duct(a).cells();
        let dt = 2e-5;
        let mut records = (Vec::new(), Vec::new());
        for _ in 0..1250 {
            network.step(dt).expect("step failed");
            records.0.push(network.duct(a).cell(cells - 100).pressure);
            records.1.push(network.duct(b).cell(100).pressure);
        }
        let beside = (network.duct(a).cell(cells - 20), network.duct(b).cell(20));
        (records, beside)
    };
    let ((with_up, with_down), _) = run(200.0);
    let ((base_up, base_down), states) = run(0.0);
    // A pulse's time integral is its amplitude, whatever the grid does to its
    // shape and whatever speed it runs at. The incident one is past the probe
    // before the echo starts.
    let integral = |a: &[f64], b: &[f64], from: f64, to: f64| {
        a.iter()
            .zip(b)
            .enumerate()
            .filter(|(k, _)| (from..to).contains(&(*k as f64 * 2e-5)))
            .map(|(_, (a, b))| a - b)
            .sum::<f64>()
    };
    let arrives = |distance: f64| distance / (c * (1.0 + mach));
    let turn = arrives(4.0) + 0.5 * (arrives(5.0) + 1.0 / (c * (1.0 - mach)) - arrives(4.0));
    let incident = integral(&with_up, &base_up, 0.0, turn);
    Expansion {
        states,
        reflection: integral(&with_up, &base_up, turn, 0.025) / incident,
        transmission: integral(&with_down, &base_down, 0.0, 0.025) / incident,
    }
}

/// Prints the jump's figures at `mach`; the worst errors of `R`, `T` and the
/// loss.
fn expansion_errors(mach: f64) -> (f64, f64, f64) {
    let got = expansion(mach);
    let (a, _) = got.states;
    let theory_down = downstream(&a);
    let (r, t) = jump_acoustics(&a, &theory_down);
    let upstream_mach = a.velocity / AIR.sound_speed(a.pressure, a.density);
    println!(
        "Mach {upstream_mach:.3}: R {:.4} against {r:.4}, T {:.4} against {t:.4}",
        got.reflection, got.transmission
    );
    let mut loss = 0.0;
    if mach > 0.0 {
        let head = total_pressure(&a) - a.pressure;
        let ours = (total_pressure(&a) - total_pressure(&got.states.1)) / head;
        let borda = (total_pressure(&a) - total_pressure(&theory_down)) / head;
        println!("  total pressure lost over the dynamic head: {ours:.4} against {borda:.4}");
        loss = (ours / borda - 1.0).abs();
    }
    (
        (got.reflection - r).abs(),
        (got.transmission - t).abs(),
        loss,
    )
}

#[test]
fn a_sudden_expansion_without_flow_reflects_the_area_ratio() {
    let (r, t, _) = expansion_errors(0.0);
    assert!(r <= JUMP_TOLERANCE && t <= JUMP_TOLERANCE, "{r} {t}");
}

#[test]
#[ignore = "known gap: an area step is a stagnation node, not a momentum balance"]
fn a_sudden_expansion_with_flow_reflects_as_the_quasi_steady_jump() {
    let (r, t, _) = expansion_errors(0.2);
    assert!(r <= JUMP_TOLERANCE && t <= JUMP_TOLERANCE, "{r} {t}");
}

#[test]
#[ignore = "known gap: an area step loses the whole dynamic head"]
fn a_sudden_expansion_loses_the_borda_carnot_total_pressure() {
    let (_, _, loss) = expansion_errors(0.2);
    assert!(loss <= LOSS_TOLERANCE, "{loss}");
}
