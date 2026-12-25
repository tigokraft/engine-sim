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
//! - `--idle` — no pull: the engine idles by itself and, once its speed has
//!   settled, `--seconds` of it are recorded; not with `--from` or `--to`
//! - `--cell-mm L` — cell length of the gas solver, 5 to 100 (default 20)
//! - `--out FILE` — the WAV written (default `pull.wav`)
//! - `--listen NAME|x,y,z`, `--env NAME` — where it is heard from, and in what
//! - `--gain-db DB` — level of the file, -80 to 40, against the synth's normal
//!   master gain
//!
//! The file is not shaped by the synth's output clipper. Its level is that of
//! the normal master gain, so files of different runs compare, unless the peak
//! is over -1 dBFS: then the whole file is turned down to fit and the amount is
//! printed. With `--gain-db` the level is as asked, for two files to be compared
//! at one level; a gain that would go over full scale is an error, and the file
//! is written at the largest gain that fits.
//!
//! The render time printed is the wall clock of the render alone, warming the
//! engine up included and compiling the program not.

use std::env;
use std::ops::RangeInclusive;
use std::path::Path;
use std::time::Instant;

use anyhow::{anyhow, bail, Context, Result};

use rust_engine_sim::analysis::render::{set_level, IdleRender, RenderPlan};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::analysis::strip::{strip, Case};
use rust_engine_sim::audio::listening::Listening;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::physics::pipework::build::Grid;

const USAGE: &str = "pull <engine file> [--straight] [--seconds S] [--from RPM] [--to RPM] \
                     [--cell-mm L] [--out FILE] [--listen NAME|x,y,z] [--env NAME] \
                     [--gain-db DB] [--idle]";
/// Seconds held at the start speed before the ramp, and at the end speed after.
const HOLD: (f64, f64) = (0.5, 0.3);
/// Share of the normal master gain the pull is rendered at, and multiplied back
/// up by afterwards. The synth ends in a soft clipper with no linear part,
/// `x (1 - 8x²/27)` near zero: a mix up to 100 times full scale stays under 0.01
/// there, where that bends it by 3 parts in 100 000 at most, and by 1 in a
/// million below 0.0018.
const RENDER_GAIN: f64 = 1e-4;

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

/// What the engine did while it idled.
fn report_idle(idle: &IdleRender) {
    let means: Vec<f64> = idle.cycles.iter().map(|c| c.mean_rpm).collect();
    let count = means.len().max(1) as f64;
    let mean = means.iter().sum::<f64>() / count;
    let spread = (means.iter().map(|m| (m - mean).powi(2)).sum::<f64>() / count).sqrt();
    let swing = idle
        .cycles
        .iter()
        .map(|c| c.max_rpm - c.min_rpm)
        .sum::<f64>()
        / count;
    let settled = if idle.settled {
        "settled"
    } else {
        "did not settle"
    };
    println!("idle target       {:.0} rpm", idle.target);
    println!(
        "settling          {settled} after {:.0} s",
        idle.settle_seconds
    );
    println!(
        "mean speed        {mean:.1} rpm over {} cycles",
        means.len()
    );
    println!("cycle spread      {spread:.2} rpm rms");
    println!("swing in a cycle  {swing:.1} rpm");
    println!("bypass            {:.3}", idle.bypass);
    println!("spark             {:.1} deg BTDC", idle.spark);
    println!("residual          {:.1} %", 100.0 * idle.residual);
    for (i, c) in idle.cylinders.iter().enumerate() {
        println!(
            "cylinder {}        spark {:.1}, retard {:.2} deg, {} knocks (worst I-1 {:.2}), \
             work CoV {:.1} %",
            i + 1,
            c.spark,
            c.retard,
            c.knocks,
            c.knock_intensity,
            100.0 * c.work_cov,
        );
    }
    match idle.stalled_at {
        Some(at) => println!("stall             STALLED after {at:.1} s"),
        None => println!("stall             none"),
    }
}

fn main() -> Result<()> {
    let mut engine: Option<String> = None;
    let mut case = Case::Shipped;
    let mut seconds = 8.0;
    let mut from: Option<f64> = None;
    let mut idle = false;
    let mut to: Option<f64> = None;
    let mut cell_mm = 20.0;
    let mut out = String::from("pull.wav");
    let mut listening = Listening::default();
    let mut gain_db: Option<f64> = None;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--straight" => case = Case::Bare,
            "--seconds" => seconds = number(&mut args, "--seconds", 0.5..=600.0)?,
            "--from" => from = Some(number(&mut args, "--from", 100.0..=25_000.0)?),
            "--idle" => idle = true,
            "--to" => to = Some(number(&mut args, "--to", 100.0..=25_000.0)?),
            "--cell-mm" => cell_mm = number(&mut args, "--cell-mm", 5.0..=100.0)?,
            "--gain-db" => gain_db = Some(number(&mut args, "--gain-db", -80.0..=40.0)?),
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
    if idle && (from.is_some() || to.is_some()) {
        bail!("--idle takes neither --from nor --to\nusage: {USAGE}");
    }
    let from = from.unwrap_or(2000.0);
    let engine = engine.ok_or_else(|| anyhow!("usage: {USAGE}"))?;

    let mut preset = EnginePreset::from_file(&engine)
        .map_err(|e| anyhow!("{e}"))
        .with_context(|| format!("reading {engine}"))?;
    strip(&mut preset, case)?;
    preset.listening = listening;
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
        .with_gain(RENDER_GAIN)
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
    if !idle {
        println!("speed             {from:.0} to {to:.0} rpm");
    }

    let started = Instant::now();
    let mut render = if idle {
        let idled = plan.render_idle(seconds).map_err(|e| anyhow!("{e}"))?;
        report_idle(&idled);
        if idled.render.samples.is_empty() {
            bail!("nothing was recorded");
        }
        idled.render
    } else {
        plan.render()
    };
    let took = started.elapsed().as_secs_f64();
    for sample in &mut render.samples {
        *sample *= RENDER_GAIN.recip() as f32;
    }
    let applied = set_level(&mut render.samples, gain_db);
    render.write_wav(Path::new(&out))?;
    let report = render.continuity();

    println!("file              {out}");
    println!("audio             {:.2} s", render.seconds());
    println!("render            {took:.2} s");
    println!("per audio second  {:.2} s", took / render.seconds());
    match gain_db {
        Some(_) => println!("level             {applied:+.2} dB"),
        None if applied < 0.0 => {
            println!("level             turned down {:.1} dB to fit", -applied)
        }
        None => println!("level             normal"),
    }
    println!(
        "continuity        peak {:.4}, non-finite {}",
        report.peak, report.non_finite
    );
    // A step is measured against full scale, and a loud, sharp exhaust can have
    // a real one this large, so it is only reported.
    if report.max_slew >= 0.5 {
        println!(
            "note              largest step between samples {:.2} of full scale",
            report.max_slew
        );
    }
    if report.non_finite > 0 || report.silent_blocks > 0 {
        bail!("the render failed its continuity checks: {report:?}");
    }
    if let Some(asked) = gain_db.filter(|&asked| applied < asked) {
        bail!(
            "--gain-db {asked} goes over full scale; the largest that fits is \
             {applied:.2}, and {out} is written at that"
        );
    }
    Ok(())
}
