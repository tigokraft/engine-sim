//! An engine as it is fitted and with its silencers swapped for plain pipe,
//! measured at full load: the exhaust alone, 0.5 m from an outlet at 45 degrees
//! over asphalt, with the car body around it.
//!
//! ```text
//! cargo run --release --example straight_pipe -- engines/bmw_s65.toml target/straight_pipe
//! ```
//!
//! Three exhausts, each at four speeds, all twelve at once: as shipped, with
//! everything but the catalysts replaced by plain pipe of its length, and with
//! the catalysts replaced too. The levels are printed and the audio written to
//! the output directory, full scale being 200 Pa.

use std::env;
use std::f64::consts::{PI, TAU};
use std::fs;
use std::path::PathBuf;
use std::thread;

use anyhow::{anyhow, Context, Result};

use rust_engine_sim::analysis::render::write_wav;
use rust_engine_sim::audio::gas_path::{GasPath, PASCALS_PER_UNIT};
use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
use rust_engine_sim::audio::propagation::{Aperture, PropagationModel};
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::gas_exhaust::build::Grid;
use rust_engine_sim::physics::gas_exhaust::GasExhaust;
use rust_engine_sim::physics::plumbing::Silencer;

const RATE: usize = 48_000;
const PHYSICS_HZ: usize = 240;
/// Seconds of physics before the gas starts, for the walls to warm.
const WARM: usize = 120;
const SPEEDS: [f64; 4] = [2000.0, 4000.0, 6000.0, 8000.0];
const OCTAVES: [f64; 8] = [63.0, 125.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0];
const DISTANCE: f64 = 0.5;
const FULL_SCALE: f64 = 200.0;

#[derive(Clone, Copy, PartialEq)]
enum Case {
    Shipped,
    CatalystsOnly,
    Bare,
}

impl Case {
    fn name(self) -> &'static str {
        match self {
            Case::Shipped => "shipped",
            Case::CatalystsOnly => "catalysts",
            Case::Bare => "bare",
        }
    }
}

/// Replaces silencers by plain pipe of the collector's outlet bore and of
/// their own length, a catalyst's being its can and both cones.
fn strip(preset: &mut EnginePreset, case: Case) {
    if case == Case::Shipped {
        return;
    }
    let outlet = preset.exhaust.collector.outlet_area;
    let bore = |area: f64| 2.0 * (area / PI).sqrt();
    for silencer in &mut preset.exhaust.silencers {
        let length = match silencer {
            Silencer::Absorptive { length, .. } => *length,
            Silencer::Catalyst { length, area, .. } if case == Case::Bare => {
                // As the builder cones it: 15 degrees half angle.
                let cone = ((bore(*area) - bore(outlet)).abs() / (2.0 * 0.268))
                    .max(Grid::default().cell_length);
                *length + 2.0 * cone
            }
            Silencer::Catalyst { .. } | Silencer::Straight | Silencer::Pipe(_) => continue,
            other => panic!("no plain pipe written for {other:?}"),
        };
        *silencer = Silencer::Absorptive {
            length,
            area: outlet,
            packing_thickness: 0.0,
            packing_absorption: 0.0,
        };
    }
}

/// Discrete Fourier transform of any length, by its smallest factor.
fn fft(x: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let n = x.len();
    if n <= 1 {
        return x.to_vec();
    }
    let p = (2..).find(|&p| n.is_multiple_of(p)).unwrap_or(n);
    let m = n / p;
    let parts: Vec<_> = (0..p)
        .map(|r| {
            let part: Vec<_> = x.iter().skip(r).step_by(p).copied().collect();
            fft(&part)
        })
        .collect();
    let turn: Vec<_> = (0..n)
        .map(|i| (-TAU * i as f64 / n as f64).sin_cos())
        .collect();
    (0..n)
        .map(|k| {
            let mut sum = (0.0, 0.0);
            for (r, part) in parts.iter().enumerate() {
                let (s, c) = turn[r * k % n];
                let (a, b) = part[k % m];
                sum.0 += a * c - b * s;
                sum.1 += a * s + b * c;
            }
            sum
        })
        .collect()
}

/// Mean square in each bin of a record, the two sides folded together.
fn power(x: &[f64]) -> Vec<f64> {
    let n = x.len();
    let spectrum = fft(&x.iter().map(|&v| (v, 0.0)).collect::<Vec<_>>());
    spectrum[..=n / 2]
        .iter()
        .enumerate()
        .map(|(k, (re, im))| {
            let sides = if k == 0 || 2 * k == n { 1.0 } else { 2.0 };
            sides * (re * re + im * im) / (n * n) as f64
        })
        .collect()
}

fn a_weight(f: f64) -> f64 {
    let f2 = f * f;
    let gain = (12_194.0f64.powi(2) * f2 * f2)
        / ((f2 + 20.6f64.powi(2))
            * ((f2 + 107.7f64.powi(2)) * (f2 + 737.9f64.powi(2))).sqrt()
            * (f2 + 12_194.0f64.powi(2)));
    (gain * 10f64.powf(2.0 / 20.0)).powi(2)
}

fn spl(mean_square: f64) -> f64 {
    10.0 * (mean_square / 4e-10).log10()
}

struct Measured {
    case: Case,
    rpm: f64,
    dba: f64,
    dba_free: f64,
    db: f64,
    octaves: [f64; 8],
    crest: f64,
    /// Steepest rise of a mouth's radiated pressure at 1 m [Pa/ms].
    rise: f64,
    mach: (f64, f64),
    /// Energy at firing orders, other whole orders, half orders and between.
    shares: [f64; 4],
}

fn run(mut preset: EnginePreset, case: Case, rpm: f64, out: &std::path::Path) -> Result<Measured> {
    strip(&mut preset, case);
    let mut block = preset.block(Environment::default());
    block.throttle = 1.0;
    let dt = 1.0 / PHYSICS_HZ as f64;
    for _ in 0..WARM * PHYSICS_HZ {
        block.update(dt, rpm);
    }
    let rate = RATE as f32;
    let mut path = GasPath::new(&block, rate, Grid::default());
    // The same gas again, for the velocity at the mouths.
    let mut gas = GasExhaust::new(&block, RATE as f64, Grid::default(), false);
    let mouths = path.mouths();
    let outlets = &preset.aperture_positions.tailpipes;
    let narrow = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
    let apertures: Vec<Aperture> = outlets
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            Aperture::new(
                narrow(p),
                gas.mouth_area(i.min(mouths - 1)) as f32,
                [0.0, -1.0, 0.0],
            )
        })
        .collect();
    // Behind and outboard of the first outlet.
    let step = DISTANCE * std::f64::consts::FRAC_1_SQRT_2;
    let first = outlets[0];
    let point = [first[0] - step, first[1] - step, first[2]];
    let listener = Listening {
        position: ListeningPosition::Custom(narrow(point)),
        environment: AcousticEnvironment::Asphalt,
    }
    .listener(&preset.aperture_positions)
    .map_err(|e| anyhow!("{e}"))?;
    let elsewhere = || Aperture::new([0.0, 1.0, 0.55], 1e-3, [0.0, 0.0, 1.0]);
    let model =
        || PropagationModel::new(listener, apertures.clone(), elsewhere(), elsewhere(), rate);
    // What is heard has the car round the pipes; the free-field copy of the
    // source does not.
    let mut ground = model()
        .with_body(preset.aperture_positions.car_body())
        .with_environment(AcousticEnvironment::Asphalt);
    let mut free = model().with_direct_monitoring(true);

    let cycles = (1.5 * rpm / 120.0).round() as usize;
    let measured = (cycles as f64 * 120.0 / rpm * RATE as f64).round() as usize;
    let settle = RATE / 2;
    let cycle_hz = (rpm / 120.0) as f32;
    let mut at_ears = [Vec::new(), Vec::new()];
    let mut in_free = [Vec::new(), Vec::new()];
    let mut units = vec![0.0f32; mouths];
    let mut pascals = vec![0.0f32; mouths];
    let mut flow = vec![0.0; mouths];
    let mut before = vec![0.0f32; mouths];
    let mut rise = 0.0f32;
    let mut mach = (0.0f64, 0.0f64);
    for i in 0..settle + measured {
        if i % (RATE / PHYSICS_HZ) == 0 {
            block.update(dt, rpm);
            path.update(&block);
            gas.update(&block);
        }
        if i % 16 == 0 {
            path.tune();
        }
        path.step(cycle_hz, &mut units);
        gas.set_cycle_hz(f64::from(cycle_hz));
        gas.next_sample(&mut flow)?;
        if let Some(error) = path.failure() {
            return Err(error.into());
        }
        for (p, u) in pascals.iter_mut().zip(&units) {
            *p = u * PASCALS_PER_UNIT;
        }
        let heard = ground.step_mouths(&pascals, &[0.0], 0.0);
        let direct = free.step_mouths(&pascals, &[0.0], 0.0);
        if i >= settle {
            at_ears[0].push(f64::from(heard.0));
            at_ears[1].push(f64::from(heard.1));
            in_free[0].push(f64::from(direct.0));
            in_free[1].push(f64::from(direct.1));
            for bank in 0..mouths {
                rise = rise.max((pascals[bank] - before[bank]) * rate / 1000.0);
                let m =
                    gas.volume_flow(bank) / gas.mouth_area(bank) / gas.mouth_gas(bank).sound_speed;
                mach = (mach.0.max(m), mach.1.min(m));
            }
        }
        before.copy_from_slice(&pascals);
    }

    // The mean of the two ears' powers: adding the signals would comb.
    let mean_of = |ears: &[Vec<f64>; 2]| -> Vec<f64> {
        power(&ears[0])
            .iter()
            .zip(power(&ears[1]))
            .map(|(a, b)| 0.5 * (a + b))
            .collect()
    };
    let spectrum = mean_of(&at_ears);
    let hz = RATE as f64 / measured as f64;
    let weighted = |s: &[f64]| -> f64 {
        s.iter()
            .enumerate()
            .skip(1)
            .map(|(k, p)| p * a_weight(k as f64 * hz))
            .sum()
    };
    let total: f64 = spectrum.iter().skip(1).sum();
    let octaves = OCTAVES.map(|centre| {
        let band = centre / 2f64.sqrt()..centre * 2f64.sqrt();
        spl(spectrum
            .iter()
            .enumerate()
            .filter(|(k, _)| band.contains(&(*k as f64 * hz)))
            .map(|(_, p)| p)
            .sum())
    });
    let mut shares = [0.0; 4];
    let cylinders = block.firing.len();
    for (k, p) in spectrum.iter().enumerate().skip(1) {
        // A bin on a harmonic of the cycle is an order: harmonic `m` is order
        // `m / 2`, and the firing orders are the multiples of the cylinders.
        let kind = match k % cycles {
            0 if (k / cycles).is_multiple_of(cylinders) => 0,
            0 if (k / cycles).is_multiple_of(2) => 1,
            0 => 2,
            _ => 3,
        };
        shares[kind] += p / total;
    }
    let crest = at_ears
        .iter()
        .map(|ear| {
            let peak = ear.iter().fold(0.0f64, |a, &v| a.max(v.abs()));
            let rms = (ear.iter().map(|v| v * v).sum::<f64>() / ear.len() as f64).sqrt();
            peak / rms
        })
        .sum::<f64>()
        / 2.0;

    let audio: Vec<f32> = at_ears[0]
        .iter()
        .zip(&at_ears[1])
        .flat_map(|(l, r)| [(l / FULL_SCALE) as f32, (r / FULL_SCALE) as f32])
        .collect();
    let file = out.join(format!("{}-{rpm}.wav", case.name()));
    write_wav(&file, &audio, 2, RATE as u32)?;

    Ok(Measured {
        case,
        rpm,
        dba: spl(weighted(&spectrum)),
        dba_free: spl(weighted(&mean_of(&in_free))),
        db: spl(total),
        octaves,
        crest,
        rise: f64::from(rise),
        mach,
        shares,
    })
}

fn main() -> Result<()> {
    let mut args = env::args().skip(1);
    let (Some(engine), Some(out)) = (args.next(), args.next()) else {
        return Err(anyhow!(
            "usage: straight_pipe <engine file> <output directory>"
        ));
    };
    let out = PathBuf::from(out);
    fs::create_dir_all(&out)?;
    let preset = EnginePreset::from_file(&engine)
        .map_err(|e| anyhow!("{e}"))
        .with_context(|| format!("reading {engine}"))?;
    for case in [Case::Shipped, Case::CatalystsOnly, Case::Bare] {
        let mut stripped = preset.clone();
        strip(&mut stripped, case);
        println!("{}: {:?}", case.name(), stripped.exhaust.silencers);
    }

    let results = thread::scope(|scope| {
        let jobs: Vec<_> = [Case::Shipped, Case::CatalystsOnly, Case::Bare]
            .into_iter()
            .flat_map(|case| SPEEDS.map(|rpm| (case, rpm)))
            .map(|(case, rpm)| {
                let (preset, out) = (preset.clone(), &out);
                scope.spawn(move || run(preset, case, rpm, out))
            })
            .collect();
        jobs.into_iter()
            .map(|job| job.join().map_err(|_| anyhow!("a render panicked"))?)
            .collect::<Result<Vec<_>>>()
    })?;

    println!(
        "\n{:<10}{:>6}{:>7}{:>8}{:>7}{}{:>7}{:>10}{:>7}{:>7}{:>8}{:>7}{:>6}{:>8}",
        "case",
        "rpm",
        "dBA",
        "dBA fr",
        "dB",
        OCTAVES.map(|f| format!("{f:>7}")).concat(),
        "crest",
        "rise Pa/ms",
        "M out",
        "M in",
        "firing%",
        "whole%",
        "half%",
        "between%"
    );
    for r in results {
        println!(
            "{:<10}{:>6}{:>7.1}{:>8.1}{:>7.1}{}{:>7.2}{:>10.0}{:>7.2}{:>7.2}{:>8.1}{:>7.1}{:>6.1}{:>8.1}",
            r.case.name(),
            r.rpm,
            r.dba,
            r.dba_free,
            r.db,
            r.octaves.map(|v| format!("{v:>7.1}")).concat(),
            r.crest,
            r.rise,
            r.mach.0,
            r.mach.1,
            100.0 * r.shares[0],
            100.0 * r.shares[1],
            100.0 * r.shares[2],
            100.0 * r.shares[3],
        );
    }
    Ok(())
}
