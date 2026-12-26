//! Compiles one engine at one speed and throttle into a compiled-engine file.
//!
//! ```text
//! cargo run --release --example compile -- --preset standard --engine engines/bmw_s65.toml \
//!     --rpm 4100 --throttle 1.0 --out s65.engc
//! ```
//!
//! - `--preset NAME` — `draft`, `standard`, `high` or `reference`, from
//!   `compile.toml`; no default. None of them has been validated.
//! - `--engine FILE`, `--rpm R`, `--throttle T` (0 to 1), `--out FILE`
//! - `--cell-mm N`, `--cfl X`, `--settle N`, `--min-cycles N`, `--seconds S` —
//!   override the preset's values; the settings are then custom
//! - `--estimate-only` — print the estimate and stop; `--out` is not needed
//!
//! The size of the file's samples is printed before anything is solved. The
//! time left is printed once the engine is primed and one cycle is run, from
//! how long that cycle took.

use std::env;
use std::path::PathBuf;
use std::time::Instant;

use anyhow::{anyhow, bail, Context, Result};

use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::compiled::format::encode;
use rust_engine_sim::compiled::key::key;
use rust_engine_sim::compiled::record::{compile, write_atomic, Progress};
use rust_engine_sim::compiled::settings::{presets, Settings};
use rust_engine_sim::environment::Environment;

const PRESET_FILE: &str = include_str!("../compile.toml");
const USAGE: &str = "compile --preset NAME --engine FILE --rpm R --throttle T --out FILE \
                     [--cell-mm N] [--cfl X] [--settle N] [--min-cycles N] [--seconds S] \
                     [--estimate-only]";

struct Arguments {
    preset: String,
    settings: Settings,
    custom: bool,
    engine: String,
    rpm: f64,
    throttle: f64,
    out: Option<PathBuf>,
    estimate_only: bool,
}

fn number<T: std::str::FromStr>(flag: &str, value: &str) -> Result<T> {
    value
        .parse()
        .map_err(|_| anyhow!("{flag}: not a number: {value}"))
}

fn arguments() -> Result<Arguments> {
    let (mut preset, mut engine, mut rpm, mut throttle, mut out) = (None, None, None, None, None);
    let (mut cell_mm, mut cfl, mut settle, mut min_cycles, mut seconds) =
        (None, None, None, None, None);
    let mut estimate_only = false;
    let mut args = env::args().skip(1);
    while let Some(flag) = args.next() {
        if flag == "--estimate-only" {
            estimate_only = true;
            continue;
        }
        let value = args
            .next()
            .with_context(|| format!("{flag} needs a value\n{USAGE}"))?;
        match flag.as_str() {
            "--preset" => preset = Some(value),
            "--engine" => engine = Some(value),
            "--out" => out = Some(PathBuf::from(value)),
            "--rpm" => rpm = Some(number(&flag, &value)?),
            "--throttle" => throttle = Some(number(&flag, &value)?),
            "--cell-mm" => cell_mm = Some(number::<f64>(&flag, &value)?),
            "--cfl" => cfl = Some(number(&flag, &value)?),
            "--settle" => settle = Some(number(&flag, &value)?),
            "--min-cycles" => min_cycles = Some(number(&flag, &value)?),
            "--seconds" => seconds = Some(number(&flag, &value)?),
            _ => bail!("unknown flag {flag}\n{USAGE}"),
        }
    }
    let needed = |what: &str| anyhow!("{what} is needed\n{USAGE}");
    let preset: String = preset.ok_or_else(|| needed("--preset"))?;
    let mut settings = presets(PRESET_FILE)?
        .remove(&preset)
        .ok_or_else(|| anyhow!("no preset {preset:?} in compile.toml"))?;
    let custom = cell_mm.is_some()
        || cfl.is_some()
        || settle.is_some()
        || min_cycles.is_some()
        || seconds.is_some();
    if let Some(mm) = cell_mm {
        settings.cell_length = mm / 1000.0;
    }
    settings.cfl = cfl.unwrap_or(settings.cfl);
    settings.settle_cycles = settle.unwrap_or(settings.settle_cycles);
    settings.min_cycles = min_cycles.unwrap_or(settings.min_cycles);
    settings.seconds = seconds.unwrap_or(settings.seconds);
    settings.check()?;
    if out.is_none() && !estimate_only {
        return Err(needed("--out"));
    }
    Ok(Arguments {
        preset,
        settings,
        custom,
        engine: engine.ok_or_else(|| needed("--engine"))?,
        rpm: rpm.ok_or_else(|| needed("--rpm"))?,
        throttle: throttle.ok_or_else(|| needed("--throttle"))?,
        out,
        estimate_only,
    })
}

fn main() -> Result<()> {
    let a = arguments()?;
    let preset =
        EnginePreset::from_file(&a.engine).map_err(|why| anyhow!("{}: {why}", a.engine))?;
    let environment = Environment::default();
    let name = if a.custom { "custom" } else { &a.preset };
    println!(
        "{} at {} rev/min, throttle {}, {name} settings: {:?}",
        preset.name, a.rpm, a.throttle, a.settings
    );

    let started = Instant::now();
    let compiled = compile(
        &preset,
        environment,
        &a.settings,
        a.rpm,
        a.throttle,
        |progress| match progress {
            Progress::Size {
                stored_cycles,
                samples_per_cycle,
                payload_bytes,
            } => println!(
                "estimate: {stored_cycles} cycles of {samples_per_cycle} samples, \
                 {payload_bytes} bytes of samples"
            ),
            Progress::Time {
                per_cycle,
                cycles_left,
            } => {
                let left = per_cycle.as_secs_f64() * f64::from(cycles_left);
                println!(
                    "estimate: {left:.0} s more ({cycles_left} cycles at {:.2} s), \
                     after {:.0} s of priming and one cycle already spent",
                    per_cycle.as_secs_f64(),
                    started.elapsed().as_secs_f64()
                );
                if a.estimate_only {
                    std::process::exit(0);
                }
            }
        },
    )?;
    let bytes = encode(&compiled, key(&preset, &environment, &a.settings))?;
    let out = a.out.context("--out is needed")?;
    write_atomic(&out, &bytes).with_context(|| format!("writing {}", out.display()))?;
    println!(
        "wrote {}: {} bytes, {:.0} s in all",
        out.display(),
        bytes.len(),
        started.elapsed().as_secs_f64()
    );
    Ok(())
}
