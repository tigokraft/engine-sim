//! Runs the live gas exhaust for a while with no sound device and says whether
//! this computer keeps up with it.
//!
//! ```text
//! cargo run --release --example gas_live
//! cargo run --release --example gas_live -- --threads 3 --seconds 40
//! cargo run --release --example gas_live -- --waveguide
//! cargo run --release --example gas_live -- --cell-mm 32
//! cargo run --release --example gas_live -- --preset "Inline-4"
//! cargo run --release --example gas_live -- --preset engines/bmw_s65.toml --rpm 7000
//! ```
//!
//! The callback is called every 512 frames by the clock, as a sound card would,
//! while the engine goes from idle to a part-throttle cruise, full throttle and
//! a lift off the throttle with the spark cut. `--waveguide` runs the same
//! without the gas, for comparison of level and cost. `--rpm R` holds that speed
//! at full throttle instead.

use std::collections::BTreeMap;
use std::env;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};

use rust_engine_sim::audio::gas_live::{self, LiveOptions};
use rust_engine_sim::audio::{EngineControls, EngineSynth};
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::gas_exhaust::build::Grid;

const RATE: f32 = 48_000.0;
const FRAMES: usize = 512;
/// Physics steps a second, as the application takes them.
const PHYSICS_HZ: f64 = 480.0;
/// Seconds between lines of the report.
const REPORT: f64 = 2.0;

/// Speed and throttle at `t` seconds into a script `length` long, and whether
/// the spark is cut.
fn script(t: f64, length: f64) -> (f64, f64, bool) {
    let ramp = |from: f64, to: f64, x: f64| from + (to - from) * x.clamp(0.0, 1.0);
    match t / length {
        x if x < 0.2 => (750.0, 0.06, false),
        x if x < 0.4 => (ramp(750.0, 3_000.0, (x - 0.2) / 0.1), 0.3, false),
        x if x < 0.6 => (3_000.0, 1.0, false),
        x if x < 0.8 => (ramp(3_000.0, 6_500.0, (x - 0.6) / 0.15), 1.0, false),
        x => (ramp(6_500.0, 1_500.0, (x - 0.8) / 0.2), 0.0, x < 0.9),
    }
}

/// Processor seconds used so far by each thread of this process, by name.
/// Empty where `/proc` does not say.
fn thread_seconds() -> BTreeMap<String, f64> {
    let mut seconds = BTreeMap::new();
    let Ok(tasks) = std::fs::read_dir("/proc/self/task") else {
        return seconds;
    };
    for task in tasks.flatten() {
        let Ok(stat) = std::fs::read_to_string(task.path().join("stat")) else {
            continue;
        };
        let (Some(open), Some(close)) = (stat.find('('), stat.rfind(')')) else {
            continue;
        };
        let name = stat[open + 1..close].to_string();
        let ticks: f64 = stat[close + 2..]
            .split_whitespace()
            .skip(11)
            .take(2)
            .filter_map(|v| v.parse::<f64>().ok())
            .sum();
        // The clock ticks a hundred times a second on every Linux in use.
        *seconds.entry(name).or_insert(0.0) += ticks / 100.0;
    }
    seconds
}

fn main() -> Result<()> {
    let mut length = 20.0f64;
    let mut options = LiveOptions::default();
    let mut waveguide = false;
    let mut held = None;
    let mut preset = EnginePreset::cross_plane_v8();
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut number = || -> Result<f64> {
            args.next()
                .and_then(|v| v.parse().ok())
                .with_context(|| format!("{arg} needs a number"))
        };
        match arg.as_str() {
            "--seconds" => length = number()?.max(1.0),
            "--threads" => options.threads = number()? as usize,
            "--waveguide" => waveguide = true,
            "--rpm" => held = Some(number()?),
            "--preset" => {
                let name = args.next().context("--preset needs a name")?;
                preset = if name.ends_with(".toml") {
                    EnginePreset::from_file(&name)
                        .map_err(|error| anyhow::anyhow!("{name}: {error}"))?
                } else {
                    EnginePreset::catalogue()
                        .into_iter()
                        .find(|p| p.name.to_lowercase().contains(&name.to_lowercase()))
                        .with_context(|| format!("no engine called {name}"))?
                };
            }
            "--cell-mm" => {
                options.grids = vec![Grid {
                    cell_length: number()? * 1e-3,
                    cfl: 0.9,
                }];
            }
            _ => anyhow::bail!(
                "usage: gas_live [--seconds S] [--threads N] [--cell-mm L] [--preset NAME] [--rpm R] [--waveguide]"
            ),
        }
    }

    let mut block = preset.block(Environment::default());
    let dt = 1.0 / PHYSICS_HZ;
    for _ in 0..1_200 {
        block.update(dt, 750.0);
    }
    let mut source = preset.snapshot_source(&block);
    let config = preset.synth_config(&block, RATE);
    let mut synth = EngineSynth::new(config);
    let (mut feed, tap) = gas_live::start(&block, RATE, &options)?;
    let stats = tap.stats().clone();
    stats.set_enabled(!waveguide);
    synth.set_live_gas(tap);

    println!(
        "{} for {length} s, {} solver threads on {} processors",
        preset.name,
        options.threads,
        thread::available_parallelism().map_or(0, usize::from),
    );
    println!("   t    rpm  heard       speed  grid  late  level    step  callback  lowest");

    let mut output = vec![0.0f32; 2 * FRAMES];
    let period = Duration::from_secs_f64(FRAMES as f64 / f64::from(RATE));
    let started = Instant::now();
    let mut due = started;
    let (mut t, mut physics_t, mut next_report) = (0.0, 0.0, REPORT);
    let (mut square, mut samples, mut step, mut last, mut slowest) =
        (0.0f64, 0usize, 0.0f32, 0.0f32, Duration::ZERO);
    let (mut callbacks, mut on_gas) = (0u64, 0u64);
    // Fewest samples waiting as a callback began.
    let mut lowest = u64::MAX;
    let drive = |t: f64| held.map_or_else(|| script(t, length), |rpm| (rpm, 1.0, false));
    while t < length {
        let rpm = drive(t).0;
        while physics_t <= t {
            let (rpm, throttle, cut) = drive(physics_t);
            block.throttle = throttle;
            block.update(dt, rpm);
            let controls = EngineControls {
                throttle,
                spark_cut: cut,
                ..EngineControls::wide_open()
            };
            synth.set_snapshot(&source.sample(&block, rpm, dt, controls));
            feed.update(&block, rpm, false);
            physics_t += dt;
        }

        lowest = lowest.min(stats.ahead());
        let entered = Instant::now();
        synth.render(&mut output, 2);
        slowest = slowest.max(entered.elapsed());
        for frame in output.chunks_exact(2) {
            square += f64::from(frame[0]).powi(2);
            step = step.max((frame[0] - last).abs());
            last = frame[0];
            samples += 1;
        }
        callbacks += 1;
        on_gas += u64::from(stats.playing());

        t += FRAMES as f64 / f64::from(RATE);
        if t >= next_report {
            next_report += REPORT;
            println!(
                "{t:5.1} {rpm:6.0}  {:<10} {:5.2}x {:4}  {:4}  {:5.1}  {step:6.3}  {:5.2} ms  {:4.0} ms",
                if stats.playing() { "gas" } else { "waveguide" },
                stats.speed(),
                stats.grid(),
                stats.underruns(),
                10.0 * (square / samples.max(1) as f64).max(1e-20).log10(),
                slowest.as_secs_f64() * 1e3,
                1e3 * lowest as f64 / f64::from(RATE),
            );
            lowest = u64::MAX;
            (square, samples, step, slowest) = (0.0, 0, 0.0, Duration::ZERO);
        }

        due += period;
        match due.checked_duration_since(Instant::now()) {
            Some(wait) => thread::sleep(wait),
            None => due = Instant::now(),
        }
    }

    let wall = started.elapsed().as_secs_f64();
    let busy = thread_seconds();
    println!(
        "gas heard {:.0} % of the time, fell behind {} times, about {:.0} ms ahead of playback, \
         ended on {} threads",
        100.0 * on_gas as f64 / callbacks as f64,
        stats.underruns(),
        1e3 * stats.target() as f64 / f64::from(RATE),
        stats.threads(),
    );
    println!("processor use by thread, in cores:");
    for (name, seconds) in &busy {
        println!("  {name:<16} {:.2}", seconds / wall);
    }
    drop(feed);
    Ok(())
}
