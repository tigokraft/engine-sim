//! How fast the live synth renders sound: every buffer of
//! `EngineSynth::render` timed on one thread, at one operating point held.
//!
//! ```text
//! cargo run --release --example live_speed -- engines/bmw_s65.toml
//! cargo run --release --example live_speed -- engines/bmw_s65.toml --compiled s65.engc
//! ```
//!
//! The engine file comes first.
//!
//! - `--compiled FILE` — play a file made by `examples/compile.rs` from this
//!   engine, at the file's speed and throttle; without it, the app's waveguide
//!   chain, with no gas solver beside it
//! - `--rpm R` (default 4100), `--throttle T` (0 to 1, default 1) — the point
//!   held; not with `--compiled`
//! - `--env NAME|FILE` — the surroundings (default the app's)
//! - `--ungrouped` — every source on its own; the app groups them
//! - `--frames N` — buffer length (default 512), at 48 kHz in stereo
//! - `--seconds S` — sound timed in each run (default 4)
//! - `--runs N` — runs, each on a fresh synth (default 5)
//!
//! Each run renders 1 s untimed first. The hash is of the timed samples' bits,
//! so equal hashes mean the same output. A buffer over half its own duration
//! is counted: it leaves less than half the time for everything else.

use std::env;
use std::path::Path;
use std::time::Instant;

use anyhow::{anyhow, bail, Context, Result};

use rust_engine_sim::analysis::render::{read_compiled, OFFLINE_RATE, PHYSICS_HZ, PRIME_STEPS};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::audio::dsp::{EngineSnapshot, EngineSynth, SynthConfig};
use rust_engine_sim::audio::gas_path::EnginePath;
use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
use rust_engine_sim::audio::SnapshotSource;
use rust_engine_sim::bench::{Driveline, EnginePreset};
use rust_engine_sim::compiled::format::Compiled;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::engine_block::EngineBlock;

const USAGE: &str = "live_speed <engine file> [--compiled FILE] [--rpm R] [--throttle T] \
                     [--env NAME|FILE] [--ungrouped] [--frames N] [--seconds S] [--runs N]";
const CHANNELS: usize = 2;
/// Seconds rendered and not timed at the start of each run.
const WARM_UP: f64 = 1.0;

struct Arguments {
    engine: String,
    compiled: Option<String>,
    rpm: Option<f64>,
    throttle: Option<f64>,
    environment: Option<AcousticEnvironment>,
    grouped: bool,
    frames: usize,
    seconds: f64,
    runs: usize,
}

fn number<T: std::str::FromStr>(flag: &str, value: &str) -> Result<T> {
    value
        .parse()
        .map_err(|_| anyhow!("{flag}: not a number: {value}"))
}

/// `None` when only the usage was asked for.
fn arguments() -> Result<Option<Arguments>> {
    let mut engine = None;
    let mut a = Arguments {
        engine: String::new(),
        compiled: None,
        rpm: None,
        throttle: None,
        environment: None,
        grouped: true,
        frames: 512,
        seconds: 4.0,
        runs: 5,
    };
    let mut args = env::args().skip(1);
    while let Some(flag) = args.next() {
        match flag.as_str() {
            "--help" | "-h" => return Ok(None),
            "--ungrouped" => a.grouped = false,
            "--compiled" | "--rpm" | "--throttle" | "--env" | "--frames" | "--seconds"
            | "--runs" => {
                let value = args
                    .next()
                    .with_context(|| format!("{flag} needs a value\n{USAGE}"))?;
                match flag.as_str() {
                    "--compiled" => a.compiled = Some(value),
                    "--rpm" => a.rpm = Some(number(&flag, &value)?),
                    "--throttle" => a.throttle = Some(number(&flag, &value)?),
                    "--env" => a.environment = Some(value.parse()?),
                    "--frames" => a.frames = number(&flag, &value)?,
                    "--seconds" => a.seconds = number(&flag, &value)?,
                    _ => a.runs = number(&flag, &value)?,
                }
            }
            other if engine.is_none() && !other.starts_with('-') => engine = Some(flag),
            other => bail!("unknown argument '{other}'\n{USAGE}"),
        }
    }
    a.engine = engine.ok_or_else(|| anyhow!("an engine file is needed\n{USAGE}"))?;
    if a.compiled.is_some() && (a.rpm.is_some() || a.throttle.is_some()) {
        bail!("--compiled takes its speed and throttle from the file\n{USAGE}");
    }
    if a.frames == 0 || a.runs == 0 || !(a.seconds > 0.0 && a.seconds <= 600.0) {
        bail!("--frames and --runs are at least 1, --seconds above 0 and at most 600");
    }
    Ok(Some(a))
}

/// What every run starts from.
struct Setup {
    block: EngineBlock,
    config: SynthConfig,
    snapshot: EngineSnapshot,
    compiled: Option<Compiled>,
    rpm: f64,
}

impl Setup {
    fn synth(&self) -> Result<EngineSynth> {
        let mut synth = EngineSynth::new(self.config.clone());
        if let Some(file) = &self.compiled {
            let mut path = EnginePath::compiled(&self.block, OFFLINE_RATE, file, 0)?;
            path.prime(self.rpm);
            synth.set_engine_path(path);
        }
        synth.validate_sources().map_err(anyhow::Error::msg)?;
        Ok(synth)
    }
}

struct Run {
    realtime: f64,
    median_ms: f64,
    p99_ms: f64,
    p999_ms: f64,
    /// Share of buffers that took over half their duration [%].
    over_half: f64,
    hash: u64,
}

/// One run: a fresh synth, the warm-up, then `seconds` of sound, timed.
fn run(setup: &Setup, frames: usize, seconds: f64) -> Result<Run> {
    let mut synth = setup.synth()?;
    let buffers =
        |seconds: f64| (seconds * f64::from(OFFLINE_RATE) / frames as f64).ceil() as usize;
    let length = frames * CHANNELS;
    let mut warm_up = vec![0.0f32; length];
    for _ in 0..buffers(WARM_UP) {
        synth.set_snapshot(&setup.snapshot);
        synth.render(&mut warm_up, CHANNELS);
    }

    let count = buffers(seconds);
    let mut samples = vec![0.0f32; count * length];
    let mut times = vec![0.0f64; count];
    for (buffer, time) in samples.chunks_exact_mut(length).zip(&mut times) {
        // As the stream's callback does, ahead of each buffer.
        synth.set_snapshot(&setup.snapshot);
        let entered = Instant::now();
        synth.render(buffer, CHANNELS);
        *time = entered.elapsed().as_secs_f64();
    }

    let duration = frames as f64 / f64::from(OFFLINE_RATE);
    let total: f64 = times.iter().sum();
    let over = times.iter().filter(|&&t| t > 0.5 * duration).count();
    times.sort_by(f64::total_cmp);
    // Nearest rank.
    let percentile = |p: f64| 1000.0 * times[((p * count as f64).ceil() as usize).max(1) - 1];
    // FNV-1a, 64 bits.
    let hash = samples
        .iter()
        .flat_map(|s| s.to_bits().to_le_bytes())
        .fold(0xcbf2_9ce4_8422_2325_u64, |hash, byte| {
            (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
        });
    Ok(Run {
        realtime: count as f64 * duration / total,
        median_ms: percentile(0.5),
        p99_ms: percentile(0.99),
        p999_ms: percentile(0.999),
        over_half: 100.0 * over as f64 / count as f64,
        hash,
    })
}

/// The 1-minute load average, where the system offers one.
fn load() -> Option<f64> {
    #[cfg(unix)]
    {
        let mut load = [0.0f64; 1];
        // SAFETY: the array holds the one value asked for.
        if unsafe { libc::getloadavg(load.as_mut_ptr(), 1) } == 1 {
            return Some(load[0]);
        }
    }
    None
}

fn median(runs: &[Run], of: impl Fn(&Run) -> f64) -> f64 {
    let mut values: Vec<f64> = runs.iter().map(of).collect();
    values.sort_by(f64::total_cmp);
    let middle = values.len() / 2;
    if values.len() % 2 == 1 {
        values[middle]
    } else {
        0.5 * (values[middle - 1] + values[middle])
    }
}

fn line(name: &str, figures: [f64; 5], rest: &str) {
    let [realtime, median, p99, p999, over] = figures;
    println!(
        "{name:<7} {realtime:6.2} x real time, buffer median {median:.3} ms, p99 {p99:.3} ms, \
         p99.9 {p999:.3} ms, over half {over:.1} %{rest}"
    );
}

fn main() -> Result<()> {
    let Some(a) = arguments()? else {
        println!("{USAGE}");
        return Ok(());
    };
    let mut preset = EnginePreset::from_file(&a.engine)
        .map_err(|why| anyhow!("{why}"))
        .with_context(|| format!("reading {}", a.engine))?;
    preset.check_sources().map_err(anyhow::Error::msg)?;

    // Where the app puts the listener.
    let environment = a.environment.unwrap_or_default();
    let position = if environment.is_cabin() {
        ListeningPosition::Driver
    } else {
        ListeningPosition::Beside
    };
    preset.listening = Listening {
        position,
        environment,
    };
    preset.listening.listener(&preset.aperture_positions)?;

    let air = Environment::default();
    let compiled = match &a.compiled {
        Some(file) => Some(
            read_compiled(Path::new(file), &preset, &air)
                .with_context(|| format!("{file} cannot be played as {}", preset.name))?,
        ),
        None => None,
    };
    let (rpm, throttle) = match &compiled {
        Some(file) => {
            let point = file.points.first().context("the file holds no point")?;
            (point.rpm, point.throttle)
        }
        None => (a.rpm.unwrap_or(4100.0), a.throttle.unwrap_or(1.0)),
    };

    // The engine running at the point, as a render primes it.
    let dt = 1.0 / PHYSICS_HZ;
    let script = RenderScript::new("point", "held", vec![Segment::hold(1.0, rpm, throttle)]);
    let controls = script.at(0.0).1;
    let mut block = preset.block(air);
    block.throttle = controls.throttle;
    let mut driveline = Driveline::new(&preset);
    driveline.rpm = rpm;
    driveline.throttle = controls.throttle;
    for _ in 0..PRIME_STEPS {
        driveline.govern_idle(&mut block, dt);
        block.update(dt, rpm);
    }
    let snapshot =
        SnapshotSource::with_induction(&block, preset.induction).sample(&block, rpm, dt, controls);
    let mut config = preset.synth_config(&block, OFFLINE_RATE);
    config.group_sources = a.grouped;
    let setup = Setup {
        block,
        config,
        snapshot,
        compiled,
        rpm,
    };

    let budget_ms = 1000.0 * a.frames as f64 / f64::from(OFFLINE_RATE);
    println!("engine      {}", preset.name);
    println!(
        "chain       {}, {}",
        a.compiled.as_ref().map_or("waveguide", |_| "compiled"),
        if a.grouped { "grouped" } else { "ungrouped" }
    );
    println!("point       {rpm:.0} rpm, throttle {throttle}");
    println!("surround    {}", preset.listening.environment.as_str());
    println!("sources     {}", setup.synth()?.source_names().len());
    println!(
        "buffer      {} frames at {OFFLINE_RATE} Hz, {budget_ms:.3} ms; {} runs of {} s",
        a.frames, a.runs, a.seconds
    );
    if cfg!(debug_assertions) {
        println!("WARNING     not a release build: these times mean nothing");
    }

    let mut runs = Vec::with_capacity(a.runs);
    for i in 1..=a.runs {
        let done = run(&setup, a.frames, a.seconds)?;
        let load = load().map_or_else(|| "n/a".to_string(), |l| format!("{l:.2}"));
        line(
            &format!("run {i}"),
            [
                done.realtime,
                done.median_ms,
                done.p99_ms,
                done.p999_ms,
                done.over_half,
            ],
            &format!(", hash {:016x}, load {load}", done.hash),
        );
        runs.push(done);
    }
    line(
        "median",
        [
            median(&runs, |r| r.realtime),
            median(&runs, |r| r.median_ms),
            median(&runs, |r| r.p99_ms),
            median(&runs, |r| r.p999_ms),
            median(&runs, |r| r.over_half),
        ],
        "",
    );
    if runs.iter().any(|r| r.hash != runs[0].hash) {
        println!("HASHES DIFFER: the runs did not render the same output");
    } else {
        println!("hashes      equal in all runs");
    }
    Ok(())
}
