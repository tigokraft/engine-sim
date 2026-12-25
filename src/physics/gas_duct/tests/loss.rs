//! What a small wave loses to the grid. Without wall friction the exact answer
//! is nothing at all, at the speed of sound.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use super::*;
use crate::physics::gas_junction::GasNetwork;

const AMPLITUDE: f64 = 100.0;
const AREA: f64 = 0.001;

/// A burst of sine about `centre`, flat over `flat` metres with ramps of
/// `ramp`, running towards `+x` if `toward` is 1, in gas moving at `stream`.
#[allow(clippy::too_many_arguments)]
fn burst(
    duct: &mut GasDuct,
    temperature: f64,
    stream: f64,
    toward: f64,
    frequency_k: f64,
    centre: f64,
    flat: f64,
    ramp: f64,
) {
    let ambient = still(AIR, P0, temperature);
    let c = AIR.sound_speed(P0, ambient.density);
    for i in 0..duct.cells() {
        let x = (i as f64 + 0.5) * duct.dx() - centre;
        let from_edge = (0.5 * flat + ramp - x.abs()) / ramp;
        let envelope = (FRAC_PI_2 * from_edge.clamp(0.0, 1.0)).sin().powi(2);
        let p = AMPLITUDE * envelope * (frequency_k * x).sin();
        duct.set_cell(
            i,
            Primitive {
                density: ambient.density + p / (c * c),
                velocity: stream + toward * p / (ambient.density * c),
                pressure: P0 + p,
                burned_fraction: 0.0,
            },
        );
    }
}

/// Decibels a metre lost and error of the speed of sound [%] for a tone that
/// runs half a metre of pipe.
fn interior(temperature: f64, mach: f64, toward: f64, frequency: f64, dx: f64) -> (f64, f64) {
    let ambient = still(AIR, P0, temperature);
    let c = AIR.sound_speed(P0, ambient.density);
    let stream = mach * c;
    let lab = stream + toward * c;
    // The wavelength is the one the gas has at this frequency.
    let k = TAU * frequency / c;
    let length = 4.0;
    let n = (length / dx).round() as usize;
    let mut duct = GasDuct::new(length, &areas(n, |_| AREA), AIR);
    let mut base = ambient;
    base.velocity = stream;
    let through = Boundary::Flux(physical_flux(&duct.gas(), &base, AREA));
    duct.set_boundary(End::Left, through);
    duct.set_boundary(End::Right, through);
    let start = 2.0 - 0.25 * toward;
    burst(&mut duct, temperature, stream, toward, k, start, 1.5, 0.2);
    let fit = |duct: &GasDuct, centre: f64| fitted(duct, k, centre, 0.3);
    let (before, mut phase) = fit(&duct, start);
    let time = 0.5 / lab.abs();
    let mut after = before;
    let mut slip = 0.0;
    const LOOKS: usize = 20;
    for look in 1..=LOOKS {
        advance(&mut duct, time / LOOKS as f64);
        let (amplitude, now) = fit(&duct, start + lab * time * look as f64 / LOOKS as f64);
        slip += (now - phase + PI).rem_euclid(TAU) - PI;
        (after, phase) = (amplitude, now);
    }
    // A wave ahead of its place shows a phase that fell.
    let speed = -toward * slip / (k * time);
    (-20.0 * (after / before).log10() / 0.5, 100.0 * speed / c)
}

/// Amplitude [Pa] of the tone of wavenumber `k` within 0.15 m of `centre`.
fn tone(duct: &GasDuct, k: f64, centre: f64) -> f64 {
    fitted(duct, k, centre, 0.15).0
}

/// Amplitude [Pa] and phase of the tone of wavenumber `k` fitted to the cells
/// within `half` of `centre`.
fn fitted(duct: &GasDuct, k: f64, centre: f64, half: f64) -> (f64, f64) {
    let [mut ss, mut cc, mut sc, mut ps, mut pc] = [0.0; 5];
    for i in 0..duct.cells() {
        let x = (i as f64 + 0.5) * duct.dx() - centre;
        if x.abs() <= half {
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
    let (a, b) = ((ps * cc - pc * sc) / det, (pc * ss - ps * sc) / det);
    (a.hypot(b), b.atan2(a))
}

#[derive(Debug, Clone, Copy)]
enum Element {
    /// The reference: nothing but pipe.
    None,
    Wall,
    OpenEnd,
    Joint,
    Step,
    Cone,
    Junction,
}

/// The acoustic power, against what was sent, of a tone that has met `element`
/// half a metre on and has run another half metre, back or through.
fn share_after(element: Element, temperature: f64, frequency: f64, dx: f64) -> f64 {
    let ambient = still(AIR, P0, temperature);
    let c = AIR.sound_speed(P0, ambient.density);
    let k = TAU * frequency / c;
    let cells = |length: f64| (length / dx).round() as usize;
    let pipe = |length: f64, area: f64| {
        let mut duct = GasDuct::new(length, &areas(cells(length), |_| area), AIR);
        duct.fill(ambient);
        duct
    };
    // The element is at 2 m in the first duct or at its right end.
    let long = matches!(element, Element::None | Element::Cone);
    let first = if let Element::Cone = element {
        let shape = areas(cells(4.0), |x| {
            AREA * (1.0 + ((4.0 * x - 1.85) / 0.3).clamp(0.0, 1.0))
        });
        let mut duct = GasDuct::new(4.0, &shape, AIR);
        duct.fill(ambient);
        duct
    } else {
        pipe(if long { 4.0 } else { 2.0 }, AREA)
    };
    let mut network = GasNetwork::new(AIR);
    let first = network.add_duct(first);
    // Where to look for what came out: the duct, the place and the area.
    let mut out = vec![(first, 1.5, AREA)];
    match element {
        Element::None => out = vec![(first, 2.5, AREA)],
        Element::Cone => out.push((first, 2.5, 2.0 * AREA)),
        Element::Wall => {}
        Element::OpenEnd => network.duct_mut(first).set_boundary(
            End::Right,
            Boundary::Open {
                pressure: P0,
                temperature,
                burned_fraction: 0.0,
            },
        ),
        Element::Joint | Element::Step => {
            let area = if let Element::Step = element {
                2.0 * AREA
            } else {
                AREA
            };
            let second = network.add_duct(pipe(2.0, area));
            network.join((first, End::Right), (second, End::Left));
            out.push((second, 0.5, area));
        }
        Element::Junction => {
            let others = [0; 2].map(|_| network.add_duct(pipe(2.0, AREA)));
            network.add_junction(
                2e-5,
                &[
                    (first, End::Right),
                    (others[0], End::Left),
                    (others[1], End::Left),
                ],
            );
            out.extend(others.map(|id| (id, 0.5, AREA)));
        }
    }
    burst(
        network.duct_mut(first),
        temperature,
        0.0,
        1.0,
        k,
        1.5,
        0.4,
        0.2,
    );
    let before = AREA * tone(network.duct(first), k, 1.5).powi(2);
    let time = 1.0 / c;
    let calls = (time / 1e-4).ceil();
    for _ in 0..calls as usize {
        network.step(time / calls).unwrap();
    }
    out.iter()
        .map(|&(id, at, area)| area * tone(network.duct(id), k, at).powi(2))
        .sum::<f64>()
        / before
}

/// Decibels of a wave's level lost at one end, beyond what the pipe itself
/// takes over the same way.
fn end_loss(element: Element, temperature: f64, frequency: f64, dx: f64) -> f64 {
    let with = share_after(element, temperature, frequency, dx);
    let without = share_after(Element::None, temperature, frequency, dx);
    -10.0 * (with / without).log10()
}

const FREQUENCIES: [f64; 6] = [1e3, 2e3, 4e3, 6e3, 8e3, 10e3];
/// Name, Mach number of the stream and direction of the wave against `x`.
const FLOWS: [(&str, f64, f64); 3] = [
    ("still", 0.0, 1.0),
    ("with M0.2", 0.2, 1.0),
    ("against M0.2", 0.2, -1.0),
];

#[test]
#[ignore = "a measurement, not a check: run with --ignored --nocapture"]
fn report_small_wave_loss() {
    for dx in [0.02, 0.01] {
        println!(
            "interior, {} mm: dB/m (speed error %) at 1 2 4 6 8 10 kHz",
            dx * 1e3
        );
        for temperature in [293.0, 1000.0] {
            for (name, mach, toward) in FLOWS {
                let row: Vec<String> = FREQUENCIES
                    .iter()
                    .map(|&f| {
                        let (loss, speed) = interior(temperature, mach, toward, f, dx);
                        format!("{loss:7.2} ({speed:+6.2})")
                    })
                    .collect();
                println!("{temperature:5} K {name:13} {}", row.join(" "));
            }
        }
    }
    for dx in [0.02, 0.01] {
        println!("ends, {} mm: dB at 2 4 6 kHz, 293 K | 1000 K", dx * 1e3);
        for element in [
            Element::Wall,
            Element::OpenEnd,
            Element::Joint,
            Element::Step,
            Element::Cone,
            Element::Junction,
        ] {
            let row: Vec<String> = [293.0, 1000.0]
                .iter()
                .flat_map(|&t| [2e3, 4e3, 6e3].map(|f| (t, f)))
                .map(|(t, f)| format!("{:7.2}", end_loss(element, t, f, dx)))
                .collect();
            println!("{element:?}: {}", row.join(" "));
        }
    }
}
