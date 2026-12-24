//! Measures a recording and a render, or two recordings, the same way and
//! prints where they differ. The measures are defined in
//! `docs/RECORDING_COMPARISON.md`.
//!
//! ```text
//! cargo run --release --example compare_recording -- idle.wav --from 20 --to 40 \
//!     --preset "Cross-plane V8" --na --listen tailpipe --listen chase --env asphalt
//! cargo run --release --example compare_recording -- idle.wav --cylinders 4 \
//!     --against other.wav
//! cargo run --release --example compare_recording -- ramp.wav --from 2 --to 28 \
//!     --ramp --rpm-range 1100,1800 --cylinders 5 --preset "Inline-4" \
//!     --listen above:0.15 --env asphalt --throttle 0.3 --throttle 1.0
//! ```
//!
//! `compare_recording --scan DIR` instead reads every WAV in a folder and lists
//! what can be told of it with nothing known: clipping, what repeats and how
//! often, rises that look like pulls, pass-bys and rumble.
//!
//! Options:
//!
//! - `--from S`, `--to S`: the window of the recording [s], all of it by default
//! - `--cylinders N`: needed with `--against`; a preset supplies its own
//! - `--uneven`: the engine repeats only once per cycle, as a V-twin does
//! - `--rec-rpm R`: the recording's speed, instead of estimating it
//! - `--rpm-range LO,HI`: where to look for it, 500,1200 by default
//! - `--against FILE`, `--against-from S`, `--against-to S`: a second recording
//! - `--preset NAME`: a catalogue engine to render
//! - `--rpm R`: its speed, the recording's by default
//! - `--throttle T`: its throttle, 0.06 by default; repeated where the load is
//!   not known, and each one then counts as another place to render from
//! - `--ramp`: the speed changes; measure window by window and render a sweep
//!   that follows it. `--rpm-range` is then where the first window is looked for
//! - `--window S`: length of those windows [s], 1.5 by default
//! - `--gas`: play the exhaust from the gas solver, `--cell-mm L` its grid,
//!   20 by default
//! - `--block-throttle`: solve the block at `--throttle` too; without it the
//!   block is wide open and the throttle only reaches the synth
//! - `--na`: render it without its supercharger or turbocharger voice
//! - `--listen P`, `--env E`: a place to render from, repeatable, as in the
//!   `engine_audio` example; all of them by default. `--listen above:D` is D
//!   metres straight above the preset's first tailpipe

use std::env;
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

use anyhow::{bail, Context, Result};

use rust_engine_sim::analysis::compare::{
    common_octaves, compare, measure, Difference, Engine, Measurement, Verdict,
};
use rust_engine_sim::analysis::render::{read_wav, Recording, RenderPlan};
use rust_engine_sim::analysis::scan::{scan, Scan, Span, HOP_SECONDS, TONAL};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
use rust_engine_sim::audio::Induction;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::physics::gas_exhaust::build::Grid;

/// Time a render runs before it is measured, for the fade-in and for a room to
/// fill [s].
const SETTLE_SECONDS: f64 = 3.0;

/// Longest stretch of render measured [s].
const LONGEST_RENDER: f64 = 20.0;

/// How far the speed may move between one window of a ramp and the next, as a
/// share of it, when looking for it.
const RAMP_STEP: f64 = 0.2;

/// Speeds that split the summary of a ramp [rev/min].
const SPEED_SPLITS: [f64; 2] = [2_500.0, 4_000.0];

/// A place to render from, as asked for.
#[derive(Debug, Clone, Copy)]
enum Place {
    At(ListeningPosition),
    /// This far straight above the preset's first tailpipe [m].
    Above(f32),
}

impl Place {
    fn position(self, preset: &EnginePreset) -> Result<ListeningPosition> {
        Ok(match self {
            Self::At(position) => position,
            Self::Above(height) => {
                let [x, y, z] = *preset
                    .aperture_positions
                    .tailpipes
                    .first()
                    .context("the preset has no tailpipe")?;
                ListeningPosition::Custom([x as f32, y as f32, z as f32 + height])
            }
        })
    }
}

impl fmt::Display for Place {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::At(position) => write!(f, "{position}"),
            Self::Above(height) => write!(f, "above:{height}"),
        }
    }
}

struct Options {
    recording: String,
    from: f64,
    to: f64,
    cylinders: Option<u32>,
    uneven: bool,
    recorded_rpm: Option<f64>,
    range: (f64, f64),
    against: Option<String>,
    against_from: f64,
    against_to: f64,
    preset: Option<String>,
    rpm: Option<f64>,
    throttles: Vec<f64>,
    ramp: bool,
    window: f64,
    atmospheric: bool,
    gas: bool,
    block_throttle: bool,
    cell_mm: f64,
    positions: Vec<Place>,
    environments: Vec<AcousticEnvironment>,
}

fn parse() -> Result<Options> {
    let mut options = Options {
        recording: String::new(),
        from: 0.0,
        to: f64::INFINITY,
        cylinders: None,
        uneven: false,
        recorded_rpm: None,
        range: (500.0, 1_200.0),
        against: None,
        against_from: 0.0,
        against_to: f64::INFINITY,
        preset: None,
        rpm: None,
        throttles: Vec::new(),
        ramp: false,
        window: 1.5,
        atmospheric: false,
        gas: false,
        block_throttle: false,
        cell_mm: 20.0,
        positions: Vec::new(),
        environments: Vec::new(),
    };
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut value = || args.next().with_context(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--from" => options.from = value()?.parse()?,
            "--to" => options.to = value()?.parse()?,
            "--cylinders" => options.cylinders = Some(value()?.parse()?),
            "--uneven" => options.uneven = true,
            "--rec-rpm" => options.recorded_rpm = Some(value()?.parse()?),
            "--rpm-range" => {
                let text = value()?;
                let (lo, hi) = text.split_once(',').context("--rpm-range is LO,HI")?;
                options.range = (lo.parse()?, hi.parse()?);
            }
            "--against" => options.against = Some(value()?),
            "--against-from" => options.against_from = value()?.parse()?,
            "--against-to" => options.against_to = value()?.parse()?,
            "--preset" => options.preset = Some(value()?),
            "--rpm" => options.rpm = Some(value()?.parse()?),
            "--throttle" => options.throttles.push(value()?.parse()?),
            "--ramp" => options.ramp = true,
            "--window" => options.window = value()?.parse()?,
            "--na" => options.atmospheric = true,
            "--gas" => options.gas = true,
            "--block-throttle" => options.block_throttle = true,
            "--cell-mm" => options.cell_mm = value()?.parse()?,
            "--listen" => {
                let text = value()?;
                options.positions.push(match text.strip_prefix("above:") {
                    Some(height) => Place::Above(height.parse()?),
                    None => Place::At(text.parse()?),
                });
            }
            "--env" => options.environments.push(value()?.parse()?),
            other if options.recording.is_empty() && !other.starts_with("--") => {
                options.recording = other.to_string();
            }
            other => bail!("unknown argument: {other}"),
        }
    }
    if options.recording.is_empty() || options.against.is_some() == options.preset.is_some() {
        bail!("usage: compare_recording RECORDING.wav (--against OTHER.wav | --preset NAME) ...");
    }
    if options.ramp && options.preset.is_none() {
        bail!("--ramp follows the speed with a render, so it needs --preset");
    }
    if options.throttles.is_empty() {
        options.throttles.push(0.06);
    }
    Ok(options)
}

fn preset_named(name: &str) -> Result<EnginePreset> {
    let catalogue = EnginePreset::catalogue();
    let names: Vec<&str> = catalogue.iter().map(|p| p.name).collect();
    catalogue
        .iter()
        .find(|p| p.name.eq_ignore_ascii_case(name))
        .cloned()
        .with_context(|| format!("no preset '{name}'; there are {}", names.join(", ")))
}

/// One stretch of a render to measure, and the speed it was made at.
struct Stretch {
    from: f64,
    to: f64,
    rpm: f64,
}

/// Renders the script at every place and throttle and measures each stretch.
fn renders(
    options: &Options,
    preset: &EnginePreset,
    engine: Engine,
    script: impl Fn(f64) -> RenderScript,
    stretches: &[Stretch],
) -> Result<Vec<(String, Vec<Measurement>)>> {
    let positions = if options.positions.is_empty() {
        ListeningPosition::NAMED.map(Place::At).to_vec()
    } else {
        options.positions.clone()
    };
    let environments = if options.environments.is_empty() {
        AcousticEnvironment::ALL.to_vec()
    } else {
        options.environments.clone()
    };
    let mut out = Vec::new();
    for &throttle in &options.throttles {
        let script = script(throttle);
        for &environment in &environments {
            for &place in &positions {
                let mut preset = preset.clone();
                preset.listening = Listening {
                    position: place.position(&preset)?,
                    environment,
                };
                if let Err(refused) = preset.listening.listener(&preset.aperture_positions) {
                    eprintln!("skipped: {refused}");
                    continue;
                }
                let mut plan = RenderPlan::new(&preset, &script);
                if options.atmospheric {
                    plan = plan.with_induction(Induction::NaturallyAspirated);
                }
                if options.gas {
                    plan = plan.with_gas_exhaust(Grid {
                        cell_length: options.cell_mm * 1e-3,
                        ..Grid::default()
                    });
                }
                if options.block_throttle {
                    plan = plan.with_block_throttle();
                }
                let render = plan.render();
                let render = Recording {
                    samples: render.samples,
                    channels: render.channels,
                    sample_rate: render.sample_rate,
                };
                let measured = stretches
                    .iter()
                    .map(|s| measure(&render, s.from, s.to, engine, Some(s.rpm), options.range))
                    .collect::<Result<Vec<_>>>()?;
                let mut label = format!("{place}@{environment}");
                if options.throttles.len() > 1 {
                    label.push_str(&format!(" throttle {throttle}"));
                }
                out.push((label, measured));
            }
        }
    }
    if out.is_empty() {
        bail!("none of the places asked for can exist");
    }
    Ok(out)
}

/// Renders one speed held, as long as the recording's window.
fn held(
    options: &Options,
    preset: &EnginePreset,
    engine: Engine,
    rpm: f64,
    seconds: f64,
) -> Result<Vec<(String, Measurement)>> {
    let length = seconds.min(LONGEST_RENDER) + SETTLE_SECONDS;
    let out = renders(
        options,
        preset,
        engine,
        |throttle| {
            RenderScript::new(
                "compare",
                "one speed held",
                vec![Segment::hold(length, rpm, throttle)],
            )
        },
        &[Stretch {
            from: SETTLE_SECONDS,
            to: length,
            rpm,
        }],
    )?;
    Ok(out
        .into_iter()
        .map(|(label, mut m)| (label, m.remove(0)))
        .collect())
}

/// Measures a changing recording window by window, looking for each window's
/// speed near the last one found.
fn windows(options: &Options, recording: &Recording, engine: Engine) -> Vec<(f64, Measurement)> {
    let end = options.to.min(recording.seconds());
    let mut out: Vec<(f64, Measurement)> = Vec::new();
    let mut missed = 0;
    let mut from = options.from;
    while from + options.window <= end + 1e-9 {
        let range = out.last().map_or(options.range, |(_, m)| {
            let reach = RAMP_STEP * f64::from(1 + missed);
            (m.rpm * (1.0 - reach), m.rpm * (1.0 + reach))
        });
        match measure(recording, from, from + options.window, engine, None, range) {
            Ok(m) if m.cycles_found() => {
                out.push((from, m));
                missed = 0;
            }
            _ => {
                eprintln!("no speed found in the window at {from} s");
                missed += 1;
            }
        }
        from += options.window;
    }
    out
}

fn median(mut values: Vec<f64>) -> Option<f64> {
    values.sort_by(f64::total_cmp);
    let n = values.len();
    (n > 0).then(|| 0.5 * (values[(n - 1) / 2] + values[n / 2]))
}

/// Follows a ramp with renders and prints what differs, by speed.
fn ramp(
    options: &Options,
    recording: &Recording,
    preset: &EnginePreset,
    engine: Engine,
) -> Result<()> {
    let recorded = windows(options, recording, engine);
    let (Some((start, first)), Some((_, last))) = (recorded.first(), recorded.last()) else {
        bail!("no window of the ramp could be followed");
    };
    let half = 0.5 * options.window;
    // The render runs on the recording's clock, offset by the settling time.
    let at = |from: f64| SETTLE_SECONDS + from - start;
    let script = |throttle: f64| {
        let mut legs = vec![Segment::hold(SETTLE_SECONDS + half, first.rpm, throttle)];
        for pair in recorded.windows(2) {
            legs.push(Segment::ramp(
                pair[1].0 - pair[0].0,
                (pair[0].1.rpm, pair[1].1.rpm),
                (throttle, throttle),
            ));
        }
        legs.push(Segment::hold(half, last.rpm, throttle));
        RenderScript::new("compare", "a sweep that follows a recording", legs)
    };
    let stretches: Vec<Stretch> = recorded
        .iter()
        .map(|(from, m)| Stretch {
            from: at(*from),
            to: at(*from) + options.window,
            rpm: m.rpm,
        })
        .collect();
    let cylinders = preset.firing.cylinders.len() as u32;
    let others = renders(
        options,
        preset,
        Engine {
            cylinders,
            pulses: cylinders,
        },
        script,
        &stretches,
    )?;

    println!(
        "\n{}{}",
        preset.name,
        if options.atmospheric {
            ", no forced induction"
        } else {
            ""
        }
    );
    println!("  against {}:", others.len());
    for (label, measured) in &others {
        let found = measured.iter().filter(|m| m.cycles_found()).count();
        let off = measured
            .iter()
            .zip(&stretches)
            .filter(|(m, s)| !m.follows(s.rpm))
            .count();
        println!(
            "    {label}: cycles followed in {found} of {} windows, {off} left out for their speed",
            measured.len()
        );
    }
    println!("\n| from [s] | rpm | estimate confidence | correlation | clipping |");
    println!("|---|---|---|---|---|");
    for (from, m) in &recorded {
        println!(
            "| {from:.1} | {:.0} | {:.2} | {:.2} | {:?} |",
            m.rpm,
            m.estimate.map_or(0.0, |e| e.confidence),
            m.cycles.correlation,
            m.clipping
        );
    }

    let tables: Vec<Vec<Difference>> = recorded
        .iter()
        .enumerate()
        .map(|(i, (_, m))| {
            let theirs: Vec<Measurement> = others
                .iter()
                .map(|(_, all)| &all[i])
                .filter(|theirs| theirs.follows(stretches[i].rpm))
                .cloned()
                .collect();
            compare(m, &theirs)
        })
        .collect();
    let mut names: Vec<&str> = Vec::new();
    for row in tables.iter().flatten() {
        if !names.contains(&row.name.as_str()) {
            names.push(&row.name);
        }
    }
    let [low, high] = SPEED_SPLITS;
    let bins = [(0.0, low), (low, high), (high, f64::INFINITY)];
    println!("\nmedians over the windows in each speed range: recording / renders");
    println!("an order marked * holds no line in most of those windows\n");
    print!("| measure |");
    for (lo, hi) in bins {
        let count = recorded
            .iter()
            .filter(|(_, m)| m.rpm >= lo && m.rpm < hi)
            .count();
        if hi.is_finite() {
            print!(" {lo:.0}-{hi:.0} rpm ({count}) |");
        } else {
            print!(" over {lo:.0} rpm ({count}) |");
        }
    }
    println!(" windows higher/lower/agrees/depends |");
    println!("|---|---|---|---|---|");
    for name in names {
        print!("| {name} |");
        let rows: Vec<(f64, &Difference)> = recorded
            .iter()
            .zip(&tables)
            .filter_map(|((_, m), t)| Some((m.rpm, t.iter().find(|r| r.name == name)?)))
            .collect();
        for (lo, hi) in bins {
            let inside: Vec<&Difference> = rows
                .iter()
                .filter(|(rpm, _)| *rpm >= lo && *rpm < hi)
                .map(|&(_, r)| r)
                .collect();
            let mine = median(inside.iter().filter_map(|r| r.recording).collect());
            let least = median(inside.iter().filter_map(|r| Some(r.renders?.0)).collect());
            let most = median(inside.iter().filter_map(|r| Some(r.renders?.1)).collect());
            let bare = |count: usize| if count * 2 > inside.len() { "*" } else { "" };
            print!(
                " {}{} / {}{} |",
                number(mine),
                bare(inside.iter().filter(|r| r.bare_recording).count()),
                span(least.zip(most)),
                bare(inside.iter().filter(|r| r.bare_renders).count()),
            );
        }
        let count = |v: Verdict| rows.iter().filter(|(_, r)| r.verdict == v).count();
        println!(
            " {}/{}/{}/{} |",
            count(Verdict::Higher),
            count(Verdict::Lower),
            count(Verdict::Agrees),
            count(Verdict::Depends)
        );
    }
    Ok(())
}

fn describe(label: &str, m: &Measurement) {
    let estimate = m.estimate.map_or("none found".to_string(), |e| {
        format!("{:.0} rpm, confidence {:.2}", e.rpm, e.confidence)
    });
    let cutoff = m
        .band
        .cutoff_hz
        .map_or("none".to_string(), |hz| format!("{hz:.0} Hz"));
    println!("{label}");
    println!(
        "  length          {:.1} s at {} Hz",
        m.seconds, m.sample_rate
    );
    println!("  speed used      {:.0} rpm (estimate: {estimate})", m.rpm);
    println!(
        "  cycles          {} followed, correlation {:.2}{}",
        m.cycles.count(),
        m.cycles.correlation,
        if m.cycles_found() { "" } else { " (NOT FOUND)" }
    );
    println!(
        "  clipped         {:.3} % ({:?}){}",
        100.0 * m.clipped_share,
        m.clipping,
        if m.limited { ", peaks limited" } else { "" }
    );
    println!(
        "  quietest 50 ms  {:.1} dBFS (noise floor is no higher)",
        m.quietest_dbfs
    );
    println!(
        "  trusted band    {:.0} to {:.0} Hz, codec cutoff {cutoff}",
        m.band.low_hz, m.band.high_hz
    );
}

fn number(value: Option<f64>) -> String {
    value.map_or("-".to_string(), |v| format!("{v:.1}"))
}

fn span(range: Option<(f64, f64)>) -> String {
    match range {
        None => "-".to_string(),
        Some((lo, hi)) if format!("{lo:.1}") == format!("{hi:.1}") => format!("{lo:.1}"),
        Some((lo, hi)) => format!("{lo:.1} .. {hi:.1}"),
    }
}

fn spans(spans: &[Span]) -> String {
    if spans.is_empty() {
        return "none".to_string();
    }
    spans
        .iter()
        .map(|s| format!("{:.1}-{:.1}", s.from, s.to))
        .collect::<Vec<_>>()
        .join(", ")
}

/// The track once a second, with `-` where no tone was found.
fn track_line(found: &Scan) -> String {
    let second = (1.0 / HOP_SECONDS).round() as usize;
    found
        .track
        .chunks(second)
        .map(|points| {
            let mut tonal: Vec<(f64, f64)> = points
                .iter()
                .filter(|p| p.confidence >= TONAL)
                .map(|p| (p.hz, p.confidence))
                .collect();
            tonal.sort_by(|a, b| a.0.total_cmp(&b.0));
            match tonal.get(tonal.len() / 2) {
                Some((hz, confidence)) if 2 * tonal.len() >= points.len() => {
                    format!("{hz:.0}({confidence:.1})")
                }
                _ => "-".to_string(),
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn report(name: &str, recording: &Recording, found: &Scan) {
    println!(
        "## {name}: {:.1} s, {} Hz, {} channel(s)",
        found.seconds, recording.sample_rate, recording.channels
    );
    let clipped: Vec<String> = found
        .clipped
        .iter()
        .map(|s| format!("{:.3}", 100.0 * s))
        .collect();
    println!("- clipped per channel [%]: {}", clipped.join(", "));
    println!("- clipped or limited windows [s]: {}", spans(&found.dirty));
    println!("- rumble windows [s]: {}", spans(&found.rumble));
    let tonal = found.track.iter().filter(|p| p.confidence >= TONAL).count();
    let levels = found.track.iter().map(|p| p.level_dbfs);
    println!(
        "- level {:.0} to {:.0} dBFS; a tone in {:.0} % of the file",
        levels.clone().fold(f64::INFINITY, f64::min),
        levels.fold(f64::NEG_INFINITY, f64::max),
        100.0 * tonal as f64 / found.track.len().max(1) as f64
    );
    println!(
        "- repeats at [Hz(confidence)], each second: {}",
        track_line(found)
    );
    for p in &found.pulls {
        println!(
            "- rise {:.1}-{:.1} s: {:.0} to {:.0} Hz, confidence {:.2}, level {:.0} dBFS",
            p.span.from, p.span.to, p.from_hz, p.to_hz, p.confidence, p.level_dbfs
        );
    }
    if let Some(p) = found.pass_by {
        let shift = p.shift.map_or("unknown".to_string(), |s| format!("{s:.2}"));
        println!(
            "- level peak at {:.1} s ({:.0} dB up, {:.0} dB down), frequency after/before {shift}",
            p.at, p.rise_db, p.fall_db
        );
    }
    println!();
}

/// Every WAV under `folder`, in name order.
fn wavs(folder: &Path, out: &mut Vec<PathBuf>) -> Result<()> {
    for entry in fs::read_dir(folder).with_context(|| format!("reading {}", folder.display()))? {
        let path = entry?.path();
        if path.is_dir() {
            wavs(&path, out)?;
        } else if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("wav"))
        {
            out.push(path);
        }
    }
    out.sort();
    Ok(())
}

fn scan_folder(folder: &Path) -> Result<()> {
    let mut files = Vec::new();
    wavs(folder, &mut files)?;
    for path in files {
        let name = path
            .file_name()
            .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        match read_wav(&path) {
            Ok(recording) => report(&name, &recording, &scan(&recording)),
            Err(error) => println!("## {name}: unreadable, {error:#}\n"),
        }
    }
    Ok(())
}

fn main() -> Result<()> {
    let mut args = env::args().skip(1);
    if args.next().as_deref() == Some("--scan") {
        let folder = args.next().context("--scan needs a folder")?;
        return scan_folder(Path::new(&folder));
    }
    let options = parse()?;
    let recording = read_wav(Path::new(&options.recording))?;
    let preset = options.preset.as_deref().map(preset_named).transpose()?;
    let cylinders = options
        .cylinders
        .or_else(|| preset.as_ref().map(|p| p.firing.cylinders.len() as u32))
        .context("--cylinders is needed to compare two recordings")?;
    let engine = Engine {
        cylinders,
        pulses: if options.uneven { 1 } else { cylinders },
    };
    if options.ramp {
        let preset = preset.context("--ramp needs --preset")?;
        return ramp(&options, &recording, &preset, engine);
    }
    let recorded = measure(
        &recording,
        options.from,
        options.to,
        engine,
        options.recorded_rpm,
        options.range,
    )?;
    describe(&options.recording, &recorded);

    // The speed the renders were made at; a second recording has none known.
    let made_at = preset.as_ref().map(|_| options.rpm.unwrap_or(recorded.rpm));
    let off = |m: &Measurement| made_at.is_some_and(|rpm| !m.follows(rpm));
    let others = match (&preset, &options.against) {
        (Some(preset), _) => {
            let rpm = options.rpm.unwrap_or(recorded.rpm);
            let cylinders = preset.firing.cylinders.len() as u32;
            let theirs = Engine {
                cylinders,
                pulses: if options.uneven { 1 } else { cylinders },
            };
            let others = held(&options, preset, theirs, rpm, recorded.seconds)?;
            println!(
                "\n{} at {rpm:.0} rpm, throttle {:?}{}",
                preset.name,
                options.throttles,
                if options.atmospheric {
                    ", no forced induction"
                } else {
                    ""
                }
            );
            others
        }
        (None, Some(path)) => {
            let other = measure(
                &read_wav(Path::new(path))?,
                options.against_from,
                options.against_to,
                engine,
                options.recorded_rpm,
                options.range,
            )?;
            println!();
            describe(path, &other);
            vec![(path.clone(), other)]
        }
        (None, None) => unreachable!("parse() asks for one of the two"),
    };
    println!("  against {}:", others.len());
    for (label, m) in &others {
        println!(
            "    {label}: cycles followed at {:.1} rpm, correlation {:.2}{}{}",
            m.cycles.rpm(),
            m.cycles.correlation,
            if m.cycles_found() { "" } else { " (NOT FOUND)" },
            if off(m) {
                " (left out for its speed)"
            } else {
                ""
            }
        );
    }

    let measurements: Vec<Measurement> = others
        .into_iter()
        .map(|(_, m)| m)
        .filter(|m| !off(m))
        .collect();
    if measurements.is_empty() {
        bail!("no render was followed at the speed it was made at");
    }
    let common = common_octaves(std::iter::once(&recorded).chain(&measurements));
    println!("\n  octave shares are of the {common:?} Hz octaves\n");
    println!("an order marked * holds no line: the value is what else is in its band\n");
    println!("| measure | recording | other | other - recording | verdict |");
    println!("|---|---|---|---|---|");
    for row in compare(&recorded, &measurements) {
        let verdict = match row.verdict {
            Verdict::Higher => "HIGHER",
            Verdict::Lower => "LOWER",
            Verdict::Agrees => "agrees",
            Verdict::Depends => "depends on place",
            Verdict::Unmeasured => "-",
        };
        let mark = |bare: bool| if bare { "*" } else { "" };
        let short = if row.places > 0 && row.places < measurements.len() {
            format!(" ({} of {})", row.places, measurements.len())
        } else {
            String::new()
        };
        println!(
            "| {}{} | {}{} | {}{} | {} | {verdict}{short} |",
            row.name,
            if row.suspect { " (clipping?)" } else { "" },
            number(row.recording),
            mark(row.bare_recording),
            span(row.renders),
            mark(row.bare_renders),
            span(row.difference),
        );
    }
    Ok(())
}
