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
//! - `--config FILE` — render config name under `renders/` or direct `.toml` path
//! - `--straight` — silencers and catalysts replaced by plain pipe
//! - `--seconds S` — length of the ramp (default 8)
//! - `--from RPM` — speed the pull starts at (default 2000)
//! - `--to RPM` — speed it ends at (default the engine's redline)
//! - `--idle` — no pull: the engine idles by itself and, once its speed has
//!   settled, `--seconds` of it are recorded; not with `--from` or `--to`
//! - `--start` — no pull: the engine is cranked from cold and left to itself
//!   for `--seconds` (default 30), with the pedal as `--blip` says. An engine
//!   not running by the end is an error with its files written. One the starter
//!   cannot turn stops the render with "the starter cannot turn this engine"
//!   and writes nothing, so an older file at that path stays. With the shipped
//!   files `big_single` fails the first way, `turbo_inline_4` and
//!   `turbodiesel_i4` the second, and `inline_4` turns briefly, stands two to
//!   three seconds and then starts: no engine file has starter data yet. All of
//!   them start in the app
//! - `--blip AT,SECONDS,OPENING` — with `--start`, the pedal down to OPENING
//!   (0 to 1) from AT for SECONDS; any number of them
//! - `--speed-csv FILE` — with `--start`, speed, pedal and starter each frame
//! - `--cell-mm L` — cell length of the gas solver, 5 to 100 (default 20)
//! - `--out FILE` — the WAV written (default `pull.wav`)
//! - `--stems DIR` — write per-source stems and `pre_nonlinear_mix.wav` into
//!   `DIR`, at the level of the file
//! - `--listen NAME|x,y,z`, `--env NAME|FILE` — where it is heard from, and in what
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
//! With `--compiled FILE`, a file made by `examples/compile.rs` from this
//! engine, the file's one speed and throttle is held, once solved and once
//! played from the file, through the same synth, air, surroundings and ear, at
//! one gain for both. `--out NAME.wav` then writes `NAME_direct.wav`,
//! `NAME_compiled.wav` and `NAME_ab.wav` (up to 4 s of the first, 0.3 s of
//! silence, the same seconds of the second), and `--stems DIR` writes
//! `DIR/direct` and `DIR/compiled`. The first 4 s of both are rendered and
//! dropped, for the solved engine's knock retard to settle. `--seconds` is the
//! length kept (default 8). The cell length is the file's, and a file of
//! another engine, exhaust or solver is refused.
//!
//! The render time printed is the wall clock of the render alone, warming the
//! engine up included and compiling the program not.

use std::env;
use std::ops::RangeInclusive;
use std::path::Path;
use std::time::Instant;

use anyhow::{anyhow, bail, Context, Result};

use rust_engine_sim::analysis::render::{
    read_compiled, start_failure, write_wav, Blip, Firing, IdleRender, Render, RenderPlan,
    StartRender, StartTimeline, CHANNELS, OFFLINE_RATE, PHYSICS_HZ,
};
use rust_engine_sim::analysis::render_config::{ExhaustChoice, RenderConfig};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::analysis::strip::{strip, Case};
use rust_engine_sim::audio::listening::{AcousticEnvironment, ListeningPosition};
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::pipework::build::Grid;

const USAGE: &str = "pull [<engine file>] [--config FILE] [--straight] [--seconds S] \
                     [--from RPM] [--to RPM] [--cell-mm L] [--out FILE] [--stems DIR] \
                     [--listen NAME|x,y,z] [--env NAME|FILE] [--gain-db DB] [--idle] \
                     [--start] [--blip AT,SECONDS,OPENING]... [--speed-csv FILE] \
                     [--compiled FILE]";
/// Seconds of silence before the key with `--start`.
const KEY_ON: f64 = 0.5;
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

/// `AT,SECONDS,OPENING` as a blip of the pedal.
fn blip(text: &str) -> Result<Blip> {
    let parts: Vec<f64> = text
        .split(',')
        .map(|p| p.trim().parse())
        .collect::<Result<_, _>>()
        .with_context(|| format!("--blip {text}"))?;
    match parts[..] {
        [at, seconds, throttle]
            if at >= 0.0 && seconds > 0.0 && (0.0..=1.0).contains(&throttle) =>
        {
            Ok(Blip {
                at,
                seconds,
                throttle,
            })
        }
        _ => bail!("--blip takes AT,SECONDS,OPENING with OPENING from 0 to 1, not {text}"),
    }
}

fn write_speeds(start: &StartRender, path: &str) -> Result<()> {
    let mut text = String::from("seconds,rpm,throttle,starter\n");
    for (i, f) in start.frames.iter().enumerate() {
        let time = (i + 1) as f64 / PHYSICS_HZ;
        let starter = u8::from(f.cranking);
        text += &format!("{time:.4},{:.1},{:.4},{starter}\n", f.rpm, f.throttle);
    }
    std::fs::write(path, text).with_context(|| format!("writing {path}"))
}

/// Seconds rendered ahead of what a comparison keeps.
const LEAD: f64 = 4.0;
/// Seconds of each side in the file that plays one after the other, the silence
/// between them, and the fade at each cut [s].
const AB: (f64, f64, f64) = (4.0, 0.3, 0.005);

/// Drops the first `seconds` of a render, stems included.
fn drop_start(render: &mut Render, seconds: f64) {
    let samples = (seconds * render.sample_rate).round() as usize * render.channels;
    let stems = render.stems.iter_mut().map(|(_, buffer)| buffer);
    for buffer in stems.chain([&mut render.samples, &mut render.pre_nonlinear_mix]) {
        buffer.drain(..samples.min(buffer.len()));
    }
}

/// The mean spark and the knocks of each 2 s of `firing` after the lead.
fn report_firing(side: &str, firing: &[Firing]) {
    let steps = |seconds: f64| (seconds * PHYSICS_HZ).round() as usize;
    let lead = steps(LEAD);
    for (i, window) in firing[lead..].chunks_exact(steps(2.0)).enumerate() {
        let before = firing[lead + i * steps(2.0) - 1].knocks;
        let knocks = window[window.len() - 1].knocks - before;
        let sparks: Vec<f64> = window.iter().filter_map(|f| f.spark).collect();
        let spark = match sparks.len() {
            0 => String::new(),
            n => format!(
                "mean spark {:.2} deg, ",
                sparks.iter().sum::<f64>() / n as f64
            ),
        };
        println!(
            "{side:<9} {:>2}-{:<2} s       {spark}{knocks} knocks",
            2 * i,
            2 * i + 2
        );
    }
}

/// The two sides, one after the other with silence between them.
fn one_after_the_other(direct: &[f32], compiled: &[f32]) -> Vec<f32> {
    let frames = |seconds: f64| (seconds * f64::from(OFFLINE_RATE)).round() as usize;
    let fade = frames(AB.2);
    let part = |side: &[f32]| {
        let mut part = side[..side.len().min(frames(AB.0) * CHANNELS)].to_vec();
        let length = part.len() / CHANNELS;
        for (i, frame) in part.chunks_mut(CHANNELS).enumerate() {
            let gain = (i.min(length - 1 - i) as f32 / fade as f32).min(1.0);
            frame.iter_mut().for_each(|sample| *sample *= gain);
        }
        part
    };
    let mut both = part(direct);
    both.resize(both.len() + frames(AB.1) * CHANNELS, 0.0);
    both.extend(part(compiled));
    both
}

/// The point of the compiled file at `file`, solved and played, written beside
/// `out`, both at one gain.
fn compare(
    preset: &EnginePreset,
    file: &str,
    seconds: f64,
    out: &Path,
    stems_dir: Option<&str>,
    gain_db: Option<f64>,
) -> Result<()> {
    let environment = Environment::default();
    let compiled = read_compiled(Path::new(file), preset, &environment)
        .with_context(|| format!("{file} cannot stand in for {}", preset.name))?;
    let point = compiled
        .points
        .first()
        .with_context(|| format!("{file} holds no point"))?;
    let settings = &compiled.header.settings;
    let script = RenderScript::new(
        "point",
        "one operating point held",
        vec![Segment::hold(LEAD + seconds, point.rpm, point.throttle)],
    );
    let plan = RenderPlan::new(preset, &script)
        .with_induction(preset.induction)
        .with_gain(RENDER_GAIN)
        .with_stems(stems_dir.is_some());
    let grid = Grid {
        cell_length: settings.cell_length,
        cfl: settings.cfl,
    };
    println!("engine            {}", preset.name);
    println!(
        "point             {:.0} rpm, throttle {}",
        point.rpm, point.throttle
    );
    println!("surroundings      {:?}", preset.listening.environment);
    println!("ear               {:?}", preset.listening.position);

    let started = Instant::now();
    let (mut played, played_firing) = plan.clone().with_compiled(&compiled, 0).render_firing()?;
    println!("compiled render   {:.1} s", started.elapsed().as_secs_f64());
    let started = Instant::now();
    let (mut direct, direct_firing) = plan.with_gas_exhaust(grid).render_firing()?;
    println!("direct render     {:.1} s", started.elapsed().as_secs_f64());
    report_firing("direct", &direct_firing);
    report_firing("compiled", &played_firing);

    // One gain, from the louder of the two.
    drop_start(&mut direct, LEAD);
    drop_start(&mut played, LEAD);
    let peak = direct
        .samples
        .iter()
        .chain(&played.samples)
        .fold(0.0_f32, |peak, s| peak.max(s.abs()));
    let room = -1.0 - 20.0 * (f64::from(peak) / RENDER_GAIN).log10();
    let gain = gain_db.unwrap_or(room.min(0.0));
    for (side, render) in [("direct", &mut direct), ("compiled", &mut played)] {
        let applied = render.level(RENDER_GAIN, Some(gain));
        if applied < gain {
            bail!("--gain-db {gain} goes over full scale");
        }
        let report = render.continuity();
        if report.non_finite > 0 || report.silent_blocks > 0 {
            bail!("the {side} render failed its continuity checks: {report:?}");
        }
    }
    println!("level             {gain:+.2} dB, both");

    let stem = out.file_stem().and_then(|s| s.to_str()).unwrap_or("pull");
    let named = |side: &str| out.with_file_name(format!("{stem}_{side}.wav"));
    let both = one_after_the_other(&direct.samples, &played.samples);
    write_wav(&named("ab"), &both, CHANNELS as u16, OFFLINE_RATE as u32)?;
    for (side, render) in [("direct", &direct), ("compiled", &played)] {
        render.write_wav(&named(side))?;
        if let Some(dir) = stems_dir {
            render.write_stems(&Path::new(dir).join(side))?;
        }
    }
    for side in ["direct", "compiled", "ab"] {
        println!("file              {}", named(side).display());
    }
    Ok(())
}

fn main() -> Result<()> {
    let mut cli_engine: Option<String> = None;
    let mut cli_config: Option<String> = None;
    let mut cli_straight = false;
    let mut cli_seconds: Option<f64> = None;
    let mut cli_from: Option<f64> = None;
    let mut cli_to: Option<f64> = None;
    let mut cli_cell_mm: Option<f64> = None;
    let mut cli_out: Option<String> = None;
    let mut cli_stems: Option<String> = None;
    let mut cli_listen: Option<ListeningPosition> = None;
    let mut cli_env: Option<AcousticEnvironment> = None;
    let mut idle = false;
    let mut gain_db: Option<f64> = None;
    let mut start = false;
    let mut blips: Vec<Blip> = Vec::new();
    let mut speed_csv: Option<String> = None;
    let mut cli_compiled: Option<String> = None;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--config" => cli_config = Some(args.next().context("--config needs a file")?),
            "--straight" => cli_straight = true,
            "--idle" => idle = true,
            "--start" => start = true,
            "--blip" => blips.push(blip(&args.next().context("--blip needs a value")?)?),
            "--speed-csv" => speed_csv = Some(args.next().context("--speed-csv needs a file")?),
            "--compiled" => cli_compiled = Some(args.next().context("--compiled needs a file")?),
            "--seconds" => cli_seconds = Some(number(&mut args, "--seconds", 0.5..=600.0)?),
            "--from" => cli_from = Some(number(&mut args, "--from", 100.0..=25_000.0)?),
            "--to" => cli_to = Some(number(&mut args, "--to", 100.0..=25_000.0)?),
            "--cell-mm" => cli_cell_mm = Some(number(&mut args, "--cell-mm", 5.0..=100.0)?),
            "--out" => cli_out = Some(args.next().context("--out needs a file")?),
            "--stems" => cli_stems = Some(args.next().context("--stems needs a directory")?),
            "--gain-db" => gain_db = Some(number(&mut args, "--gain-db", -80.0..=40.0)?),
            "--listen" => {
                cli_listen = Some(args.next().context("--listen needs a value")?.parse()?)
            }
            "--env" => cli_env = Some(args.next().context("--env needs a value")?.parse()?),
            "--help" | "-h" => {
                println!("{USAGE}");
                return Ok(());
            }
            other if cli_engine.is_none() && !other.starts_with('-') => cli_engine = Some(arg),
            other => bail!("unknown argument '{other}'\nusage: {USAGE}"),
        }
    }
    if idle && (cli_from.is_some() || cli_to.is_some() || cli_config.is_some()) {
        bail!("--idle takes neither --from, --to nor --config\nusage: {USAGE}");
    }

    if cli_compiled.is_some()
        && (idle
            || start
            || !blips.is_empty()
            || speed_csv.is_some()
            || cli_straight
            || cli_config.is_some()
            || cli_from.is_some()
            || cli_to.is_some()
            || cli_cell_mm.is_some())
    {
        bail!(
            "--compiled holds one steady speed and throttle, taken with the cells from the file: \
             it takes neither --start, --blip, --speed-csv, --idle, --straight, --config, --from, \
             --to nor --cell-mm\nusage: {USAGE}"
        );
    }

    if start && (idle || cli_from.is_some() || cli_to.is_some() || cli_config.is_some()) {
        bail!("--start takes neither --idle, --from, --to nor --config\nusage: {USAGE}");
    }
    if !start && (!blips.is_empty() || speed_csv.is_some()) {
        bail!("--blip and --speed-csv go with --start\nusage: {USAGE}");
    }

    let config = match &cli_config {
        Some(cfg) => {
            if cli_seconds.is_some() || cli_from.is_some() || cli_to.is_some() {
                bail!("--seconds, --from, and --to conflict with --config segments");
            }
            Some(RenderConfig::load(cfg).map_err(|e| anyhow!("{e}"))?)
        }
        None => None,
    };

    let engine = cli_engine
        .or_else(|| config.as_ref().map(|c| c.engine.clone()))
        .ok_or_else(|| anyhow!("usage: {USAGE}"))?;

    let mut preset = EnginePreset::from_file(&engine)
        .map_err(|e| anyhow!("{e}"))
        .with_context(|| format!("reading {engine}"))?;

    let case = if cli_straight {
        Case::Bare
    } else if let Some(cfg) = &config {
        match cfg.exhaust {
            ExhaustChoice::Straight => Case::Bare,
            ExhaustChoice::Stock => Case::Shipped,
        }
    } else {
        Case::Shipped
    };
    strip(&mut preset, case)?;

    let mut listening = preset.listening.clone();
    if let Some(cfg) = &config {
        if let Some(pos) = cfg.listen {
            listening.position = pos;
        }
        if let Some(env) = &cfg.environment {
            listening.environment = env.clone();
        }
    }
    if let Some(pos) = cli_listen {
        listening.position = pos;
    }
    if let Some(env) = cli_env {
        listening.environment = env;
    }
    preset.listening = listening.clone();
    listening.listener(&preset.aperture_positions)?;

    if let Some(file) = &cli_compiled {
        return compare(
            &preset,
            file,
            cli_seconds.unwrap_or(8.0),
            Path::new(cli_out.as_deref().unwrap_or("pull.wav")),
            cli_stems.as_deref(),
            gain_db,
        );
    }

    let cell_mm = cli_cell_mm
        .or_else(|| config.as_ref().map(|c| c.cell_mm))
        .unwrap_or(20.0);
    let out = cli_out
        .or_else(|| config.as_ref().and_then(|c| c.out.clone()))
        .unwrap_or_else(|| String::from("pull.wav"));
    let stems_dir = cli_stems.or_else(|| {
        if config.as_ref().is_some_and(|c| c.stems) {
            let path = Path::new(&out);
            let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("pull");
            let dir = match path.parent() {
                Some(parent) if !parent.as_os_str().is_empty() => {
                    parent.join(format!("{stem}_stems"))
                }
                _ => std::path::PathBuf::from(format!("{stem}_stems")),
            };
            Some(dir.display().to_string())
        } else {
            None
        }
    });

    let (script, speed_line) = if let Some(cfg) = &config {
        let name = cli_config.as_deref().unwrap_or("pull");
        let script = cfg.to_script(name);
        let line = format!("duration          {:.2} s", script.seconds());
        (script, line)
    } else {
        let seconds = cli_seconds.unwrap_or(8.0);
        let from = cli_from.unwrap_or(2000.0);
        let to = cli_to.unwrap_or(preset.redline);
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
        (
            script,
            format!("speed             {from:.0} to {to:.0} rpm"),
        )
    };

    let plan = RenderPlan::new(&preset, &script)
        .with_induction(preset.induction)
        .with_gain(RENDER_GAIN)
        .with_gas_exhaust(Grid {
            cell_length: cell_mm * 1e-3,
            ..Grid::default()
        })
        .with_stems(stems_dir.is_some());
    let exhaust = if case == Case::Shipped {
        "shipped"
    } else {
        "straight"
    };
    println!("engine            {}", preset.name);
    println!("exhaust           {exhaust}");
    if !idle && !start {
        println!("{speed_line}");
    }

    let started = Instant::now();
    // When silence starts to count as a dropout, where the key decides it.
    let mut heard_from = None;
    let mut failed_start = None;
    let mut render = if start {
        let started = plan
            .render_start(&StartTimeline {
                seconds: cli_seconds.unwrap_or(30.0),
                key_on: KEY_ON,
                blips,
            })
            .with_context(|| format!("starting {engine}"))?;
        if let Some(path) = &speed_csv {
            write_speeds(&started, path)?;
        }
        heard_from = Some(started.heard_from);
        failed_start = start_failure(preset.name, &started.frames);
        started.render
    } else if idle {
        let idled = plan
            .render_idle(cli_seconds.unwrap_or(8.0))
            .with_context(|| format!("idling {engine}"))?;
        report_idle(&idled);
        if idled.render.samples.is_empty() {
            bail!("nothing was recorded");
        }
        idled.render
    } else {
        plan.render()
            .with_context(|| format!("rendering {engine}"))?
    };
    let took = started.elapsed().as_secs_f64();
    let applied = render.level(RENDER_GAIN, gain_db);
    render.write_wav(Path::new(&out))?;
    if let Some(dir) = &stems_dir {
        render.write_stems(Path::new(dir))?;
        let files = render.stems.len() + usize::from(!render.pre_nonlinear_mix.is_empty());
        println!("stems             {dir} ({files} files)");
    }
    let report = match heard_from {
        Some(from) => render.continuity_from(from),
        None => render.continuity(),
    };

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
    // Ahead of the checks on the audio: a start that failed is silent in places.
    if let Some(message) = failed_start {
        bail!("{message}");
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
