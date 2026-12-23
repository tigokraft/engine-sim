//! Measures a recording and a render, or two recordings, the same way and
//! prints where they differ. The measures are defined in
//! `docs/RECORDING_COMPARISON.md`.
//!
//! ```text
//! cargo run --release --example compare_recording -- idle.wav --from 20 --to 40 \
//!     --preset "Cross-plane V8" --na --listen tailpipe --listen chase --env asphalt
//! cargo run --release --example compare_recording -- idle.wav --cylinders 4 \
//!     --against other.wav
//! ```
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
//! - `--throttle T`: its throttle, 0.06 by default
//! - `--na`: render it without its supercharger or turbocharger voice
//! - `--listen P`, `--env E`: a place to render from, repeatable, as in the
//!   `engine_audio` example; all of them by default

use std::env;
use std::path::Path;

use anyhow::{bail, Context, Result};

use rust_engine_sim::analysis::compare::{
    common_octaves, compare, measure, Engine, Measurement, Verdict,
};
use rust_engine_sim::analysis::render::{read_wav, Recording, RenderPlan};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
use rust_engine_sim::audio::Induction;
use rust_engine_sim::bench::EnginePreset;

/// Time a render runs before it is measured, for the fade-in and for a room to
/// fill [s].
const SETTLE_SECONDS: f64 = 3.0;

/// Longest stretch of render measured [s].
const LONGEST_RENDER: f64 = 20.0;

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
    throttle: f64,
    atmospheric: bool,
    positions: Vec<ListeningPosition>,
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
        throttle: 0.06,
        atmospheric: false,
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
            "--throttle" => options.throttle = value()?.parse()?,
            "--na" => options.atmospheric = true,
            "--listen" => options.positions.push(value()?.parse()?),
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

/// Renders the preset at every place and measures each.
fn renders(
    options: &Options,
    preset: &EnginePreset,
    engine: Engine,
    rpm: f64,
    seconds: f64,
) -> Result<Vec<(String, Measurement)>> {
    let positions = if options.positions.is_empty() {
        ListeningPosition::NAMED.to_vec()
    } else {
        options.positions.clone()
    };
    let environments = if options.environments.is_empty() {
        AcousticEnvironment::ALL.to_vec()
    } else {
        options.environments.clone()
    };
    let length = seconds.min(LONGEST_RENDER) + SETTLE_SECONDS;
    let script = RenderScript::new(
        "compare",
        "one speed held",
        vec![Segment::hold(length, rpm, options.throttle)],
    );
    let mut out = Vec::new();
    for &environment in &environments {
        for &position in &positions {
            let mut preset = preset.clone();
            preset.listening = Listening {
                position,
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
            let render = plan.render();
            let render = Recording {
                samples: render.samples,
                channels: render.channels,
                sample_rate: render.sample_rate,
            };
            let measured = measure(
                &render,
                SETTLE_SECONDS,
                length,
                engine,
                Some(rpm),
                options.range,
            )?;
            out.push((format!("{position}@{environment}"), measured));
        }
    }
    if out.is_empty() {
        bail!("none of the places asked for can exist");
    }
    Ok(out)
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
        "  clipped         {:.3} % ({:?})",
        100.0 * m.clipped_share,
        m.clipping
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

fn main() -> Result<()> {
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
    let recorded = measure(
        &recording,
        options.from,
        options.to,
        engine,
        options.recorded_rpm,
        options.range,
    )?;
    describe(&options.recording, &recorded);

    let others = match (&preset, &options.against) {
        (Some(preset), _) => {
            let rpm = options.rpm.unwrap_or(recorded.rpm);
            let others = renders(&options, preset, engine, rpm, recorded.seconds)?;
            println!(
                "\n{} at {rpm:.0} rpm, throttle {}{}",
                preset.name,
                options.throttle,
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
            "    {label}: cycles followed at {:.1} rpm, correlation {:.2}{}",
            m.cycles.rpm(),
            m.cycles.correlation,
            if m.cycles_found() { "" } else { " (NOT FOUND)" }
        );
    }

    let measurements: Vec<Measurement> = others.into_iter().map(|(_, m)| m).collect();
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
