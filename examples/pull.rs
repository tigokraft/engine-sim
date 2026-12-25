//! One full-throttle pull of an engine, rendered to a WAV and timed.
//!
//! ```text
//! cargo run --release --example pull -- engines/bmw_s65.toml --straight --out s65_straight.wav
//! ```
//!
//! The engine file comes first. The pull holds 0.5 s at the start speed,
//! ramps to the end speed and holds 0.3 s there, at full throttle all the way:
//! no limiter and no lift. The exhaust is the gas solver's, as
//! `engine_audio --gas` renders it, with the preset's induction.
//!
//! - `--straight` — silencers and catalysts replaced by plain pipe
//! - `--seconds S` — length of the ramp (default 8)
//! - `--from RPM` — speed the pull starts at (default 2000)
//! - `--to RPM` — speed it ends at (default the engine's redline)
//! - `--cell-mm L` — cell length of the gas solver, 5 to 100 (default 20)
//! - `--out FILE` — the WAV written (default `pull.wav`)
//! - `--listen NAME|x,y,z`, `--env NAME` — where it is heard from, and in what
//!
//! The render time printed is the wall clock of the render alone, warming the
//! engine up included and compiling the program not.

use std::env;
use std::ops::RangeInclusive;
use std::path::Path;
use std::time::Instant;

use anyhow::{anyhow, bail, Context, Result};

use rust_engine_sim::analysis::render::RenderPlan;
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::analysis::strip::{strip, Case};
use rust_engine_sim::audio::listening::Listening;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::physics::gas_exhaust::build::Grid;

const USAGE: &str = "pull <engine file> [--straight] [--seconds S] [--from RPM] [--to RPM] \
                     [--cell-mm L] [--out FILE] [--listen NAME|x,y,z] [--env NAME]";
/// Seconds held at the start speed before the ramp, and at the end speed after.
const HOLD: (f64, f64) = (0.5, 0.3);

/// The value after an option, as a number inside `range`.
fn number(
    args: &mut impl Iterator<Item = String>,
    option: &str,
    range: RangeInclusive<f64>,
) -> Result<f64> {
    let text = args
        .next()
        .with_context(|| format!("{option} needs a value"))?;
    text.parse()
        .ok()
        .filter(|v| range.contains(v))
        .with_context(|| {
            format!(
                "{option} takes a number from {} to {}, not '{text}'",
                range.start(),
                range.end()
            )
        })
}

fn main() -> Result<()> {
    let mut engine: Option<String> = None;
    let mut case = Case::Shipped;
    let mut seconds = 8.0;
    let mut from = 2000.0;
    let mut to: Option<f64> = None;
    let mut cell_mm = 20.0;
    let mut out = String::from("pull.wav");
    let mut listening = Listening::default();

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--straight" => case = Case::Bare,
            "--seconds" => seconds = number(&mut args, "--seconds", 0.5..=600.0)?,
            "--from" => from = number(&mut args, "--from", 100.0..=25_000.0)?,
            "--to" => to = Some(number(&mut args, "--to", 100.0..=25_000.0)?),
            "--cell-mm" => cell_mm = number(&mut args, "--cell-mm", 5.0..=100.0)?,
            "--out" => out = args.next().context("--out needs a file")?,
            "--listen" => {
                listening.position = args.next().context("--listen needs a value")?.parse()?
            }
            "--env" => {
                listening.environment = args.next().context("--env needs a value")?.parse()?
            }
            "--help" | "-h" => {
                println!("{USAGE}");
                return Ok(());
            }
            other if engine.is_none() && !other.starts_with('-') => engine = Some(arg),
            other => bail!("unknown argument '{other}'\nusage: {USAGE}"),
        }
    }
    let engine = engine.ok_or_else(|| anyhow!("usage: {USAGE}"))?;

    let mut preset = EnginePreset::from_file(&engine)
        .map_err(|e| anyhow!("{e}"))
        .with_context(|| format!("reading {engine}"))?;
    strip(&mut preset, case)?;
    preset.listening = listening.clone();
    listening.listener(&preset.aperture_positions)?;
    let to = to.unwrap_or(preset.redline);
    if to <= from {
        bail!("a pull goes up: --to {to} is not above --from {from}");
    }

    let script = RenderScript::new(
        "pull",
        "one full-throttle pull",
        vec![
            Segment::hold(HOLD.0, from, 1.0),
            Segment::ramp(seconds, (from, to), (1.0, 1.0)),
            Segment::hold(HOLD.1, to, 1.0),
        ],
    );
    let plan = RenderPlan::new(&preset, &script)
        .with_induction(preset.induction)
        .with_gas_exhaust(Grid {
            cell_length: cell_mm * 1e-3,
            ..Grid::default()
        });
    let exhaust = if case == Case::Shipped {
        "shipped"
    } else {
        "straight"
    };
    println!("engine            {}", preset.name);
    println!("exhaust           {exhaust}");
    println!("speed             {from:.0} to {to:.0} rpm");

    let started = Instant::now();
    let render = plan.render();
    let took = started.elapsed().as_secs_f64();
    render.write_wav(Path::new(&out))?;
    let report = render.continuity();

    println!("file              {out}");
    println!("audio             {:.2} s", render.seconds());
    println!("render            {took:.2} s");
    println!("per audio second  {:.2} s", took / render.seconds());
    println!(
        "continuity        peak {:.4}, non-finite {}",
        report.peak, report.non_finite
    );
    if !report.is_clean() {
        bail!("the render failed its continuity checks: {report:?}");
    }
    Ok(())
}
