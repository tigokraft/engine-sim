use super::*;
use crate::physics::gas_duct::{Boundary, Ideal, Wall};
use crate::physics::gas_mixture::{GasMixture, GASOLINE};
use crate::physics::gas_outlet::OutletResampler;

const AIR: Ideal = Ideal {
    gamma: 1.4,
    gas_constant: 287.0,
};
const P0: f64 = 101_325.0;
const PIPE: f64 = 0.001;

fn still(pressure: f64, temperature: f64) -> Primitive {
    Primitive {
        density: AIR.density(pressure, temperature),
        velocity: 0.0,
        pressure,
        burned_fraction: 0.0,
    }
}

fn duct(length: f64, cells: usize, area: f64) -> GasDuct {
    GasDuct::new(length, &vec![area; cells + 1], AIR)
}

fn assert_close(actual: f64, expected: f64, relative: f64, what: &str) {
    let error = (actual - expected).abs() / expected.abs();
    assert!(
        error <= relative,
        "{what}: {actual} against {expected}, relative error {error:e}"
    );
}

/// Sets a violent, uneven start in duct `id`.
fn churn(network: &mut GasNetwork, id: usize, seed: f64) {
    let n = network.duct(id).cells();
    for i in 0..n {
        let x = seed + i as f64 / n as f64;
        let mut w = still(
            P0 * (1.5 + (7.0 * x).sin()),
            500.0 + 300.0 * (3.0 * x).cos(),
        );
        w.velocity = 60.0 * (5.0 * x).sin();
        w.burned_fraction = 0.5 + 0.5 * (11.0 * x).sin();
        network.duct_mut(id).set_cell(i, w);
    }
}

fn totals(network: &GasNetwork) -> [f64; 3] {
    [
        network.total_mass(),
        network.total_energy(),
        network.total_burned_mass(),
    ]
}

fn assert_conserves(network: &mut GasNetwork, steps: usize) {
    let start = totals(network);
    for _ in 0..steps {
        network.step(2e-5).unwrap();
    }
    for (now, then) in totals(network).iter().zip(start) {
        assert_close(*now, then, 1e-12, "network total");
    }
}

#[test]
fn equal_area_joints_are_the_inside_of_one_long_duct() {
    let n = 100;
    let mut whole = duct(1.0, n, PIPE);
    // The second half is built backwards, so that its right end meets the
    // first half's right end.
    for flipped in [false, true] {
        let mut network = GasNetwork::new(AIR);
        let a = network.add_duct(duct(0.5, n / 2, PIPE));
        let b = network.add_duct(duct(0.5, n / 2, PIPE));
        network.join(
            (a, End::Right),
            (b, if flipped { End::Right } else { End::Left }),
        );
        for i in 0..n {
            let x = i as f64 / n as f64;
            let mut w = still(if x < 0.3 { 3.0 * P0 } else { P0 }, 600.0);
            w.velocity = 40.0 * (9.0 * x).sin();
            whole.set_cell(i, w);
            if i < n / 2 {
                network.duct_mut(a).set_cell(i, w);
            } else if flipped {
                w.velocity = -w.velocity;
                network.duct_mut(b).set_cell(n - 1 - i, w);
            } else {
                network.duct_mut(b).set_cell(i - n / 2, w);
            }
        }
        for _ in 0..200 {
            network.step(1e-5).unwrap();
            whole.step(1e-5).unwrap();
        }
        for i in 0..n {
            let part = if i < n / 2 {
                network.duct(a).cell(i)
            } else if flipped {
                network.duct(b).cell(n - 1 - i)
            } else {
                network.duct(b).cell(i - n / 2)
            };
            assert_close(part.pressure, whole.cell(i).pressure, 1e-12, "pressure");
        }
        whole = duct(1.0, n, PIPE);
    }
}

/// What a burst of `frequency` meets at the far end of an incident pipe.
struct Junction {
    /// Areas of the pipes leading on from it [m^2].
    onward: &'static [f64],
    /// Volume of the node [m^3]; `None` joins two ducts directly.
    volume: Option<f64>,
}

/// Magnitude of the pressure reflection coefficient, for a right-running burst
/// in a pipe of area `PIPE` on a grid of `dx`, the onward pipes on `onward_dx`.
///
/// The reflected wave is what differs from the same run in an endless pipe. It
/// is compared with the incident wave the same distance further on, so that the
/// scheme's own damping cancels.
fn reflection(junction: &Junction, frequency: f64, dx: f64, onward_dx: f64) -> f64 {
    let ambient = still(P0, 300.0);
    let c = AIR.sound_speed(P0, ambient.density);
    let wavelength = c / frequency;
    let k = std::f64::consts::TAU / wavelength;
    let cycles = 6.0;
    let (gap, back) = (0.5 * wavelength, 0.25 * wavelength);
    let incident = ((cycles + 2.0) * wavelength / dx).round() as usize;
    let length = incident as f64 * dx;
    // The burst ends `gap` short of the joint.
    let head = length - gap;
    let burst = |x: f64| {
        let along = (head - x) / (cycles * wavelength);
        if !(0.0..=1.0).contains(&along) {
            return 0.0;
        }
        (std::f64::consts::PI * along).sin().powi(2) * (k * (x - head)).sin()
    };
    let set_burst = |duct: &mut GasDuct| {
        for i in 0..duct.cells() {
            let p = 10.0 * burst((i as f64 + 0.5) * duct.dx());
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
    };

    let mut case = GasNetwork::new(AIR);
    let first = case.add_duct(duct(length, incident, PIPE));
    set_burst(case.duct_mut(first));
    let onward_cells = (length / onward_dx).round() as usize;
    let mut legs = vec![(first, End::Right)];
    for &area in junction.onward {
        let id = case.add_duct(duct(onward_cells as f64 * onward_dx, onward_cells, area));
        legs.push((id, End::Left));
    }
    match junction.volume {
        None => case.join(legs[0], legs[1]),
        Some(volume) => {
            case.add_junction(volume, &legs);
        }
    }

    let mut endless = duct(2.0 * length, 2 * incident, PIPE);
    set_burst(&mut endless);

    let before = ((length - back) / dx) as usize;
    // The cell as far past the joint as `before` is short of it.
    let beyond = 2 * incident - 1 - before;
    let time = (gap + cycles * wavelength + 2.0 * back + 0.5 * wavelength) / c;
    let limit = 0.6 * dx.min(onward_dx) / c;
    let omega = std::f64::consts::TAU * frequency;
    let (mut reflected, mut passing) = ([0.0, 0.0], [0.0, 0.0]);
    let mut now = 0.0;
    while now < time {
        // The reference takes the very substeps the network does: the scheme's
        // damping depends on the CFL number, and a small chamber lowers it.
        let h = case.advance(limit).unwrap();
        assert_eq!(endless.step(h), Ok(1));
        now += h;
        let (sin, cos) = (omega * now).sin_cos();
        let echo = case.duct(first).cell(before).pressure - endless.cell(before).pressure;
        let wave = endless.cell(beyond).pressure - P0;
        reflected = [reflected[0] + h * echo * cos, reflected[1] + h * echo * sin];
        passing = [passing[0] + h * wave * cos, passing[1] + h * wave * sin];
    }
    reflected[0].hypot(reflected[1]) / passing[0].hypot(passing[1])
}

#[test]
fn equal_area_joint_is_silent_at_4_khz_on_a_10_mm_grid() {
    let joint = Junction {
        onward: &[PIPE],
        volume: None,
    };
    let same = reflection(&joint, 4000.0, 0.01, 0.01);
    let finer = reflection(&joint, 4000.0, 0.01, 0.008);
    println!("equal joint at 4 kHz: {same:.2e} on one grid, {finer:.2e} into 8 mm cells");
    assert!(same < 0.01, "{same}");
}

/// Low-frequency reflection of a pipe of area `PIPE` into `onward`.
fn area_reflection(onward: &[f64]) -> f64 {
    let sum: f64 = onward.iter().sum();
    ((PIPE - sum) / (PIPE + sum)).abs()
}

const WIDER: &[f64] = &[3.0 * PIPE];
const NARROWER: &[f64] = &[0.4 * PIPE];

#[test]
fn area_step_reflects_by_the_area_ratio() {
    for onward in [WIDER, NARROWER] {
        let joint = Junction {
            onward,
            volume: None,
        };
        let measured = reflection(&joint, 250.0, 0.01, 0.01);
        assert_close(measured, area_reflection(onward), 0.01, "reflection");
    }
}

#[test]
fn closed_network_of_joined_ducts_conserves_everything() {
    let mut network = GasNetwork::new(AIR);
    let a = network.add_duct(duct(0.4, 40, PIPE));
    let b = network.add_duct(duct(0.3, 37, PIPE));
    let c = network.add_duct(duct(0.5, 30, 3.0 * PIPE));
    network.join((a, End::Right), (b, End::Right));
    network.join((b, End::Left), (c, End::Left));
    // And back round: a ring, area step and all.
    network.join((c, End::Right), (a, End::Left));
    for (id, seed) in [(a, 0.0), (b, 0.4), (c, 0.7)] {
        churn(&mut network, id, seed);
    }
    assert_conserves(&mut network, 500);
}

#[test]
fn joined_ducts_at_rest_stay_at_rest() {
    let mut network = GasNetwork::new(AIR);
    let a = network.add_duct(duct(0.4, 40, PIPE));
    let b = network.add_duct(duct(0.4, 20, 4.0 * PIPE));
    network.join((a, End::Right), (b, End::Left));
    network.duct_mut(a).fill(still(P0, 900.0));
    for _ in 0..500 {
        network.step(2e-5).unwrap();
    }
    for id in [a, b] {
        for i in 0..network.duct(id).cells() {
            let w = network.duct(id).cell(i);
            assert!(w.velocity.abs() < 1e-9, "{}", w.velocity);
            assert_close(w.pressure, P0, 1e-11, "pressure");
        }
    }
}

/// Reflection from a junction by linear acoustics: the legs share one pressure,
/// and the chamber's compliance `V / (rho c^2)` shunts them.
fn chamber_reflection(onward: &[f64], volume: f64, frequency: f64) -> f64 {
    let c = AIR.sound_speed(P0, still(P0, 300.0).density);
    let sum: f64 = onward.iter().sum();
    let shunt = std::f64::consts::TAU * frequency * volume / c;
    (PIPE - sum).hypot(shunt) / (PIPE + sum).hypot(shunt)
}

const TWO: &[f64] = &[PIPE, PIPE];
const FOUR: &[f64] = &[PIPE, PIPE, PIPE, PIPE];

#[test]
fn junction_reflects_by_the_area_balance_at_low_frequency() {
    for onward in [TWO, FOUR] {
        for volume in [1e-5, 1e-4, 5e-4] {
            let joint = Junction {
                onward,
                volume: Some(volume),
            };
            let measured = reflection(&joint, 250.0, 0.01, 0.01);
            let lumped = chamber_reflection(onward, volume, 250.0);
            assert_close(measured, lumped, 0.01, "reflection");
            if volume == 1e-5 {
                assert_close(measured, area_reflection(onward), 0.01, "area balance");
            }
        }
    }
}

#[test]
#[ignore = "a measurement, not a check: run with --ignored --nocapture"]
fn report_reflection_against_frequency_and_volume() {
    let cases = [(WIDER, None), (NARROWER, None)].into_iter().chain(
        [TWO, FOUR]
            .into_iter()
            .flat_map(|o| [1e-5, 1e-4, 5e-4].map(|v| (o, Some(v)))),
    );
    for (onward, volume) in cases {
        for frequency in [250.0, 1000.0, 2000.0, 4000.0] {
            let joint = Junction { onward, volume };
            println!(
                "onward areas {onward:?}, volume {volume:?} m^3, {frequency} Hz: {:.4} on 10 mm, {:.4} on 2.5 mm, lumped {:.4}",
                reflection(&joint, frequency, 0.01, 0.01),
                reflection(&joint, frequency, 0.0025, 0.0025),
                chamber_reflection(onward, volume.unwrap_or(0.0), frequency)
            );
        }
    }
}

/// Four ducts meeting at a chamber, with both orientations among them.
fn star() -> (GasNetwork, [usize; 4]) {
    let mut network = GasNetwork::new(AIR);
    let a = network.add_duct(duct(0.4, 40, PIPE));
    let b = network.add_duct(duct(0.3, 37, PIPE));
    let c = network.add_duct(duct(0.5, 30, 3.0 * PIPE));
    let d = network.add_duct(duct(0.2, 20, 0.5 * PIPE));
    network.add_junction(
        1e-4,
        &[
            (a, End::Right),
            (b, End::Right),
            (c, End::Left),
            (d, End::Left),
        ],
    );
    (network, [a, b, c, d])
}

#[test]
fn closed_network_with_a_junction_conserves_everything() {
    let (mut network, ids) = star();
    for (id, seed) in ids.into_iter().zip([0.0, 0.4, 0.7, 0.9]) {
        churn(&mut network, id, seed);
    }
    assert_conserves(&mut network, 500);
    let state = network.junction_state(0);
    assert!((0.0..=1.0).contains(&state.burned_fraction), "{state:?}");
}

#[test]
fn junction_at_rest_stays_at_rest() {
    let (mut network, ids) = star();
    for _ in 0..500 {
        network.step(2e-5).unwrap();
    }
    for id in ids {
        for i in 0..network.duct(id).cells() {
            let w = network.duct(id).cell(i);
            assert!(w.velocity.abs() < 1e-9, "{}", w.velocity);
            assert_close(w.pressure, P0, 1e-11, "pressure");
        }
    }
}

/// The cylinder's mixture for stoichiometric petrol.
fn petrol() -> Gas {
    Gas::from(GasMixture::new(&GASOLINE, 1.0))
}

/// The constant-property exhaust gas the first reference traces were made on.
fn perfect_exhaust() -> Gas {
    Gas::from(Ideal {
        gamma: 1.35,
        gas_constant: 287.0,
    })
}

/// A four-into-one exhaust: four 0.45 m primaries, a 0.3 m collector and a 2 m
/// tailpipe on a grid of `dx`. Returns it with its valves and cell count.
fn manifold(dx: f64, gas: Gas) -> (GasNetwork, Vec<usize>, usize) {
    let mut network = GasNetwork::new(gas);
    let mut cells = 0;
    let mut pipe = |network: &mut GasNetwork, length: f64, diameter: f64| {
        let n = (length / dx).round() as usize;
        cells += n;
        let area = std::f64::consts::FRAC_PI_4 * diameter * diameter;
        let mut duct = GasDuct::new(length, &vec![area; n + 1], gas);
        duct.fill(Primitive {
            density: gas.density(P0, 800.0, 1.0),
            velocity: 0.0,
            pressure: P0,
            burned_fraction: 1.0,
        });
        duct.set_wall(Wall {
            friction_factor: 0.02,
            heat_transfer_coefficient: 60.0,
            temperature: 600.0,
        });
        network.add_duct(duct)
    };
    let primaries: Vec<usize> = (0..4).map(|_| pipe(&mut network, 0.45, 0.038)).collect();
    let collector = pipe(&mut network, 0.3, 0.055);
    let tail = pipe(&mut network, 2.0, 0.06);
    let valves: Vec<usize> = primaries
        .iter()
        .map(|&p| network.add_valve((p, End::Left)))
        .collect();
    let mut ports: Vec<Port> = primaries.iter().map(|&p| (p, End::Right)).collect();
    ports.push((collector, End::Left));
    network.add_junction(1.5e-4, &ports);
    network.join((collector, End::Right), (tail, End::Left));
    network.duct_mut(tail).set_boundary(
        End::Right,
        Boundary::Open {
            pressure: P0,
            temperature: 300.0,
            burned_fraction: 0.0,
        },
    );

    (network, valves, cells)
}

/// Sets the manifold's valves as they stand at `time`: each open for a third of
/// the cycle at 6000 rpm, in turn, blowing down as it goes.
fn set_valves(network: &mut GasNetwork, valves: &[usize], time: f64) {
    let cycle = 120.0 / 6000.0;
    for (k, &valve) in valves.iter().enumerate() {
        let phase = (time / cycle + 0.25 * k as f64).fract() * 3.0;
        let (area, pressure) = if phase < 1.0 {
            let lift = (std::f64::consts::PI * phase).sin();
            (6e-4 * lift * lift, P0 * (1.1 + 3.0 * (-5.0 * phase).exp()))
        } else {
            (0.0, P0)
        };
        network.set_valve_area(valve, area);
        network.set_cylinder(
            valve,
            ValveCylinder {
                pressure,
                temperature: 1100.0,
                burned_fraction: 1.0,
            },
        );
    }
}

/// The manifold run for `seconds` one 48 kHz sample at a time. Returns cells,
/// substeps used, and the substeps rejected and cells dropped to first order on
/// the way.
fn run_manifold(
    gas: Gas,
    dx: f64,
    seconds: f64,
    mut observe: impl FnMut(usize, &GasNetwork),
) -> (usize, usize, u64, u64) {
    let (mut network, valves, cells) = manifold(dx, gas);
    let mut substeps = 0;
    for sample in 0..(seconds * 48_000.0) as usize {
        set_valves(&mut network, &valves, sample as f64 / 48_000.0);
        substeps += network.step(1.0 / 48_000.0).unwrap();
        observe(sample + 1, &network);
    }
    let fallbacks = (0..6)
        .map(|d| network.duct(d).first_order_fallbacks())
        .sum();
    (cells, substeps, network.rejected_substeps(), fallbacks)
}

/// The same run at the network's own substep, handing `observe` each one's
/// length. The valves are set before every substep.
fn run_manifold_free(
    dx: f64,
    seconds: f64,
    mut observe: impl FnMut(f64, &GasNetwork),
) -> (usize, usize) {
    let (mut network, valves, cells) = manifold(dx, petrol());
    let (mut time, mut substeps) = (0.0, 0);
    while time < seconds {
        set_valves(&mut network, &valves, time);
        let h = network.advance(f64::INFINITY).unwrap();
        time += h;
        substeps += 1;
        observe(h, &network);
    }
    (cells, substeps)
}

/// How the free-running tailpipe exit flow divides between bands: the level of
/// everything from each frequency up to 100 kHz, in decibels below everything
/// from zero up.
#[test]
#[ignore = "a measurement, not a check: run with --ignored --nocapture"]
fn report_outlet_spectrum() {
    let mut substeps = Vec::new();
    run_manifold_free(0.01, 0.06, |h, network| {
        substeps.push((h, network.end_flux((5, End::Right)).mass));
    });
    // Two engine cycles after one to settle, interpolated between substep
    // middles (the staircase of averages has steps of its own) onto 1 MHz.
    let mut middles = Vec::new();
    let mut time = 0.0;
    for &(h, value) in &substeps {
        middles.push((time + 0.5 * h, value));
        time += h;
    }
    let (from, span, rate) = (0.02, 0.0399, 1e6);
    let count = (span * rate) as usize;
    let mut at = 0;
    let signal: Vec<f64> = (0..count)
        .map(|i| {
            let t = from + i as f64 / rate;
            while middles[at + 1].0 < t {
                at += 1;
            }
            let ((t0, v0), (t1, v1)) = (middles[at], middles[at + 1]);
            // Blackman and Harris's window, against the ends not meeting.
            let x = std::f64::consts::TAU * i as f64 / count as f64;
            let window =
                0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos() - 0.01168 * (3.0 * x).cos();
            window * (v0 + (v1 - v0) * (t - t0) / (t1 - t0))
        })
        .collect();
    let mut power = Vec::new();
    for harmonic in 0..4000 {
        let frequency = f64::from(harmonic) / span;
        // Goertzel's recurrence.
        let turn = 2.0 * (std::f64::consts::TAU * frequency / rate).cos();
        let (mut one, mut two) = (0.0, 0.0);
        for x in &signal {
            (one, two) = (x + turn * one - two, one);
        }
        power.push((frequency, one * one + two * two - turn * one * two));
    }
    let total: f64 = power.iter().map(|p| p.1).sum();
    for from in [5e3, 1e4, 2e4, 2.4e4, 4e4] {
        let above: f64 = power.iter().filter(|p| p.0 >= from).map(|p| p.1).sum();
        println!(
            "tailpipe exit flow above {from:.0} Hz: {:.1} dB",
            10.0 * (above / total).log10()
        );
    }
}

/// Seconds this thread has spent on a processor, where Linux will say, so that
/// a busy machine does not inflate the cost; wall time otherwise.
fn processor_seconds(since: std::time::Instant) -> f64 {
    std::fs::read_to_string("/proc/thread-self/schedstat")
        .ok()
        .and_then(|s| s.split_whitespace().next()?.parse::<f64>().ok())
        .map_or_else(|| since.elapsed().as_secs_f64(), |ns| ns * 1e-9)
}

#[test]
#[ignore = "a measurement, not a check: run with --ignored --nocapture"]
fn report_manifold_cost() {
    for dx in [0.01, 0.02] {
        let seconds = 0.5;
        let clock = std::time::Instant::now();
        let start = processor_seconds(clock);
        let mut resampler = OutletResampler::new(48_000.0);
        let mut peak: f64 = 0.0;
        let (cells, substeps) = run_manifold_free(dx, seconds, |h, network| {
            let flow = network.end_flux((5, End::Right)).mass;
            resampler.push(h, flow, |y| peak = peak.max(y.abs()));
        });
        let busy = processor_seconds(clock) - start;
        let wall = clock.elapsed().as_secs_f64() / seconds;
        println!(
            "4-into-1 free-running at {} mm: {cells} cells, {:.2} substeps per sample, {:.0} ns per cell-step, {:.2} of a core at 48 kHz ({wall:.2} by the wall clock, outlet peak {peak:.3} kg/s)",
            dx * 1e3,
            substeps as f64 / (seconds * 48_000.0),
            1e9 * busy / (cells * substeps) as f64,
            busy / seconds
        );
        let seconds = 0.5;
        let clock = std::time::Instant::now();
        let start = processor_seconds(clock);
        let (cells, substeps, rejected, fallbacks) = run_manifold(petrol(), dx, seconds, |_, _| {});
        let busy = processor_seconds(clock) - start;
        let wall = clock.elapsed().as_secs_f64() / seconds;
        println!(
            "4-into-1 at {} mm: {cells} cells, {:.2} substeps per sample, {:.0} ns per cell-step, {:.2} of a core at 48 kHz ({wall:.2} by the wall clock), {rejected} rejected substeps, {fallbacks} first-order cells",
            dx * 1e3,
            substeps as f64 / (seconds * 48_000.0),
            1e9 * busy / (cells * substeps) as f64,
            busy / seconds
        );
    }
}

/// One cycle of the manifold at 20 mm: what is in the network and a few
/// pressures, every five milliseconds.
fn manifold_trace(gas: Gas) -> Vec<f64> {
    let mut trace = Vec::new();
    run_manifold(gas, 0.02, 0.02, |sample, network| {
        if sample % 240 == 0 {
            trace.extend([
                network.total_mass(),
                network.total_energy(),
                network.duct(0).cell(11).pressure,
                network.duct(4).cell(7).pressure,
                network.duct(5).cell(50).pressure,
                network.junction_state(0).pressure,
            ]);
        }
    });
    trace
}

/// A 0.5 L cylinder at 6 bar blowing down into a 0.45 m pipe on 90 cells: the
/// cylinder, two pressures and the gas left in the pipe, every millisecond.
fn blowdown_trace(gas: Gas) -> Vec<f64> {
    let (volume, area) = (0.5e-3, 1.134e-3);
    let mut network = GasNetwork::new(gas);
    let pipe = network.add_duct(GasDuct::new(0.45, &[area; 91], gas));
    network.duct_mut(pipe).set_boundary(
        End::Right,
        Boundary::Open {
            pressure: P0,
            temperature: 300.0,
            burned_fraction: 0.0,
        },
    );
    let valve = network.add_valve((pipe, End::Left));
    let mut mass = 6.0 * P0 * volume / (gas.r(1.0) * 1900.0);
    let mut energy = mass * gas.internal_energy(1900.0, 1.0);
    let dt = 1.0 / 48_000.0;
    let mut trace = Vec::new();
    for sample in 1..=240 {
        let temperature = gas.temperature_from_u(energy / mass, 1.0);
        let pressure = mass * gas.r(1.0) * temperature / volume;
        network.set_cylinder(
            valve,
            ValveCylinder {
                pressure,
                temperature,
                burned_fraction: 1.0,
            },
        );
        let time = f64::from(sample - 1) * dt;
        let lift = (std::f64::consts::FRAC_PI_2 * (time / 3e-3).min(1.0)).sin();
        network.set_valve_area(valve, 5e-4 * lift * lift);
        network.step(dt).unwrap();
        let flow = network.valve_flow(valve);
        mass -= flow.mass * dt;
        energy -= flow.energy * dt;
        if sample % 48 == 0 {
            trace.extend([
                pressure,
                network.duct(pipe).cell(20).pressure,
                network.duct(pipe).cell(84).pressure,
                network.total_mass(),
            ]);
        }
    }
    trace
}

/// [`blowdown_trace`] and [`manifold_trace`] on [`perfect_exhaust`], as the
/// plain scalar solver of commit a32c97b produced them.
const BLOWDOWN_REFERENCE: [f64; 20] = [
    576531.9981506539,
    166001.6778074064,
    101325.0,
    0.0006233481292870668,
    419158.98749968637,
    246739.77971119626,
    152920.11716703523,
    0.0005529360404512956,
    251410.7177422273,
    185306.31523921655,
    104639.82238383216,
    0.0001942106476577432,
    148121.47770718968,
    88567.9306908112,
    98034.96290000038,
    0.00012593086477770648,
    86457.97723508133,
    73539.72398108839,
    99268.26451826422,
    0.00011874785012098087,
];
const MANIFOLD_REFERENCE: [f64; 24] = [
    0.00410132561920269,
    2793.887993954358,
    111049.78230241743,
    116411.5302845123,
    112564.979383068,
    116061.11142750937,
    0.0038245654631315486,
    2622.685065768382,
    117036.16596525205,
    111420.46538607359,
    99125.63578008523,
    114122.88639894365,
    0.003544002219717862,
    2439.5121604460646,
    103026.29340941797,
    100438.24571544275,
    96670.06068907332,
    102072.99580172024,
    0.003507166441862599,
    2473.6505395236363,
    103615.15996065184,
    101672.65938715082,
    100204.54737696912,
    101847.57990169476,
];

/// The same two runs on the cylinder's mixture, as recorded when the solver
/// took it up: not checked against anything else, only against itself.
const MIXTURE_BLOWDOWN_REFERENCE: [f64; 20] = [
    579214.489441088,
    165548.96265811348,
    101325.0,
    0.0006517728787711944,
    431942.94257465244,
    250368.1483024149,
    154391.18452883043,
    0.0005859459815961829,
    266114.4532575434,
    199667.29716191476,
    116463.43501593973,
    0.00019562680804457544,
    160769.18343213794,
    98899.70953348944,
    97601.85255623767,
    0.00012199899910115155,
    94979.53028481724,
    70977.8731665203,
    99267.92031104842,
    0.00010663101962341357,
];
const MIXTURE_MANIFOLD_REFERENCE: [f64; 24] = [
    0.004065234221069559,
    1493.1360874398802,
    111273.1591462056,
    116407.44555809695,
    112207.23185269123,
    116059.46873761958,
    0.003787903236919022,
    1420.9517478026928,
    116877.80064786276,
    112012.4412223417,
    98813.64786060012,
    114564.38523795942,
    0.0034986581261808756,
    1332.310102439776,
    102794.59454194512,
    100531.39004474404,
    96604.93944612343,
    101766.77425139277,
    0.003449814831231517,
    1383.1210818095647,
    103100.46776159093,
    101092.0566121718,
    99709.19128222048,
    101676.03187334325,
];

/// A rearranged solver does the same arithmetic in another order, so it may
/// differ by round-off and by where each root search stops (1e-12 or better).
/// Over a few thousand substeps with shocks that stays far below 1e-8; a change
/// to the numerics (a limiter, a wave speed, a dropped term) shows at 1e-4 or
/// more.
#[test]
fn solver_matches_the_scalar_reference_on_blowdown_and_manifold() {
    for (trace, reference) in [
        (blowdown_trace(perfect_exhaust()), &BLOWDOWN_REFERENCE[..]),
        (manifold_trace(perfect_exhaust()), &MANIFOLD_REFERENCE[..]),
        (blowdown_trace(petrol()), &MIXTURE_BLOWDOWN_REFERENCE[..]),
        (manifold_trace(petrol()), &MIXTURE_MANIFOLD_REFERENCE[..]),
    ] {
        assert_eq!(trace.len(), reference.len());
        for (now, then) in trace.iter().zip(reference) {
            assert_close(*now, *then, 1e-8, "trace");
        }
    }
}

fn bits(w: Primitive) -> [u64; 4] {
    [w.density, w.velocity, w.pressure, w.burned_fraction].map(f64::to_bits)
}

/// The wide loops and the portable ones do the same arithmetic in the same
/// order, so they must agree to the bit. On a processor without AVX2 both runs
/// are the portable one.
#[test]
fn wide_and_portable_loops_give_the_same_bits() {
    for dx in [0.02, 0.01] {
        let (mut wide, valves, _) = manifold(dx, petrol());
        let (mut portable, _, _) = manifold(dx, petrol());
        for d in 0..6 {
            portable.duct_mut(d).use_portable();
        }
        let mut time = 0.0;
        for step in 0..3000 {
            set_valves(&mut wide, &valves, time);
            set_valves(&mut portable, &valves, time);
            let h = wide.advance(f64::INFINITY).unwrap();
            let other = portable.advance(f64::INFINITY).unwrap();
            assert_eq!(h.to_bits(), other.to_bits(), "substep {step}");
            time += h;
            if step % 100 == 99 {
                for d in 0..6 {
                    let (a, b) = (wide.duct(d), portable.duct(d));
                    for i in 0..a.cells() {
                        assert_eq!(
                            bits(a.cell(i)),
                            bits(b.cell(i)),
                            "step {step} duct {d} cell {i}"
                        );
                    }
                    assert_eq!(a.total_energy().to_bits(), b.total_energy().to_bits());
                }
            }
        }
    }
}

/// The same over every length of loop tail, on a taper, opening a near
/// vacuum that sends cells to first order.
#[test]
fn wide_and_portable_loops_agree_through_tails_and_fallbacks() {
    let mut fallbacks = 0;
    for cells in [2, 3, 5, 6, 7, 9, 31] {
        let areas: Vec<f64> = (0..=cells)
            .map(|i| PIPE * (1.0 + i as f64 / cells as f64))
            .collect();
        let gas = petrol();
        let mut wide = GasDuct::new(0.01 * cells as f64, &areas, gas);
        for i in 0..cells {
            // Halves flying apart, far faster than sound.
            wide.set_cell(
                i,
                Primitive {
                    density: gas.density(P0, 300.0, 0.5),
                    velocity: if 2 * i < cells { -2500.0 } else { 2500.0 },
                    pressure: P0,
                    burned_fraction: (i % 2) as f64,
                },
            );
        }
        let mut portable = wide.clone();
        portable.use_portable();
        for step in 0..200 {
            let a = wide.step(2e-6);
            assert_eq!(a, portable.step(2e-6), "{cells} cells, step {step}");
            for i in 0..cells {
                assert_eq!(bits(wide.cell(i)), bits(portable.cell(i)), "{cells}/{i}");
            }
            if a.is_err() {
                break;
            }
        }
        assert_eq!(
            wide.first_order_fallbacks(),
            portable.first_order_fallbacks()
        );
        fallbacks += wide.first_order_fallbacks();
    }
    assert!(fallbacks > 0, "no cell went to first order");
}

/// Two lengths of one pipe with a restriction between them.
fn restricted() -> (GasNetwork, [usize; 2], usize) {
    let mut network = GasNetwork::new(AIR);
    let ducts = [0; 2].map(|_| network.add_duct(duct(0.4, 20, PIPE)));
    let id = network.add_restriction((ducts[0], End::Right), (ducts[1], End::Left));
    (network, ducts, id)
}

#[test]
fn a_restriction_conserves_and_seals() {
    for throat in [f64::INFINITY, PIPE / 3.0, PIPE / 200.0] {
        let (mut network, ducts, id) = restricted();
        network.set_restriction(id, throat, 0.0);
        churn(&mut network, ducts[0], 0.1);
        churn(&mut network, ducts[1], 0.7);
        assert_conserves(&mut network, 500);
    }
    let (mut network, ducts, id) = restricted();
    network.set_restriction(id, 0.0, 0.0);
    network.duct_mut(ducts[0]).fill(still(2.0 * P0, 400.0));
    let held = network.duct(ducts[0]).total_mass();
    network.step(5e-3).unwrap();
    assert_close(network.duct(ducts[0]).total_mass(), held, 1e-12, "sealed");
}

/// Steady flow from a reservoir through the restriction to 5 percent less
/// pressure: the arriving velocity head `q`, the Borda-Carnot loss and the
/// jet out of the far end make up the whole drop, `q (1 + zeta) + R v A`.
#[test]
fn a_steady_flow_loses_the_borda_carnot_head() {
    let rho = AIR.density(P0, 300.0);
    let drop = 0.05 * P0;
    for (fraction, resistance) in [(1.0, 0.0), (0.5, 0.0), (0.25, 0.0), (1.0, 4.0e4)] {
        let (mut network, ducts, id) = restricted();
        network.set_restriction(id, fraction * PIPE, resistance);
        for (duct, end, pressure) in [(ducts[0], End::Left, P0), (ducts[1], End::Right, P0 - drop)]
        {
            network.duct_mut(duct).set_boundary(
                end,
                Boundary::Open {
                    pressure,
                    temperature: 300.0,
                    burned_fraction: 0.0,
                },
            );
        }
        for _ in 0..60 {
            network.step(0.01).unwrap();
        }
        // The open ends return every wave, so the flow is read over a while.
        let mut mass = 0.0;
        for _ in 0..1000 {
            network.step(1e-4).unwrap();
            mass += network.end_flux((ducts[1], End::Right)).mass / 1000.0;
        }
        let zeta = (1.0 / fraction - 1.0_f64).powi(2);
        let (a, b) = (0.5 * rho * (1.0 + zeta), resistance * PIPE);
        let speed = (-b + (b * b + 4.0 * a * drop).sqrt()) / (2.0 * a);
        assert_close(mass, rho * speed * PIPE, 0.04, "steady flow");
    }
}
