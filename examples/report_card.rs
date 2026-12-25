//! A simulated engine against published figures and numbers from recordings.
//!
//! ```text
//! cargo run --release --example report_card -- engines/bmw_s65.toml [--quick] [--json FILE]
//! ```
//!
//! The figures come from `docs/measurements/references/` under the engine
//! file's name. It measures only: there is no pass mark, and flags do not
//! change the exit code.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use anyhow::{anyhow, bail, Context, Result};
use rust_engine_sim::analysis::compare::{measure, Engine};
use rust_engine_sim::analysis::orders::{AverageSpectrum, OCTAVE_CENTERS_HZ};
use rust_engine_sim::analysis::reference::{
    curve_torque, flags, relative_difference, Levels, OrderShares, Reference,
};
use rust_engine_sim::analysis::render::{Recording, RenderPlan, PHYSICS_HZ};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::audio::listening::ListeningPosition;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::gas_exhaust::build::Grid;

/// Length each speed is held, and the end of it that is measured [s].
const HOLD: f64 = 2.0;
const MEASURED: f64 = 1.0;

/// Throttle of an idle, as the render catalogue holds it.
const IDLE_THROTTLE: f64 = 0.06;

/// Gain the parts are rendered at, far under the output clipper, so that one
/// render can be taken from another.
const STEM_GAIN: f64 = 0.05;

/// Speed of the lift-off [rev/min].
const LIFT_RPM: f64 = 5000.0;

/// Window the level after the lift is read through [s].
const LIFT_WINDOW: f64 = 0.05;

/// Octave both sides are taken against [Hz].
const REFERENCE_OCTAVE: f64 = 500.0;

/// Octaves compared [Hz].
const OCTAVES: [f64; 4] = [250.0, 1_000.0, 2_000.0, 4_000.0];

/// Runs `jobs` across the machine's threads, keeping their order.
fn parallel<J: Sync, R: Send>(jobs: &[J], work: impl Fn(&J) -> R + Sync) -> Vec<R> {
    let next = AtomicUsize::new(0);
    let done: Vec<Mutex<Option<R>>> = jobs.iter().map(|_| Mutex::new(None)).collect();
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    std::thread::scope(|scope| {
        for _ in 0..threads.min(jobs.len()) {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(job) = jobs.get(i) else { break };
                let result = work(job);
                *done[i].lock().expect("no worker panics holding it") = Some(result);
            });
        }
    });
    done.into_iter()
        .map(|slot| {
            slot.into_inner()
                .expect("no worker panics holding it")
                .expect("every job ran")
        })
        .collect()
}

#[derive(Debug, Clone, Copy)]
enum Job {
    /// Full-load torque at a speed.
    Torque(f64),
    /// A held speed: rpm, throttle, gain, exhaust and block multipliers.
    Held(f64, f64, f64, (f64, f64)),
    Lift,
}

enum Done {
    Torque(f64),
    Audio(Recording),
}

fn torque(preset: &EnginePreset, rpm: f64) -> f64 {
    let mut block = preset.block(Environment::default());
    block.throttle = 1.0;
    let dt = 1.0 / PHYSICS_HZ;
    let settle = if preset.is_forced() { 8.0 } else { 3.0 };
    for _ in 0..(settle * PHYSICS_HZ) as usize {
        block.update(dt, rpm);
    }
    let steps = PHYSICS_HZ as usize;
    let mut sum = 0.0;
    for _ in 0..steps {
        block.update(dt, rpm);
        sum += block.mean_brake_torque(rpm);
    }
    sum / steps as f64
}

fn render(preset: &EnginePreset, segments: Vec<Segment>, gain: f64, mix: (f64, f64)) -> Recording {
    let script = RenderScript::new("report", "report card", segments);
    let render = RenderPlan::new(preset, &script)
        .with_gas_exhaust(Grid::default())
        .with_gain(gain)
        .with_mix(mix.0, mix.1)
        .render()
        .expect("a catalogue engine renders");
    Recording {
        samples: render.samples,
        channels: render.channels,
        sample_rate: render.sample_rate,
    }
}

fn run(preset: &EnginePreset, job: Job) -> Done {
    match job {
        Job::Torque(rpm) => Done::Torque(torque(preset, rpm)),
        Job::Held(rpm, throttle, gain, mix) => Done::Audio(render(
            preset,
            vec![Segment::hold(HOLD, rpm, throttle)],
            gain,
            mix,
        )),
        Job::Lift => Done::Audio(render(
            preset,
            vec![
                Segment::hold(HOLD, LIFT_RPM, 1.0),
                Segment::hold(1.0, LIFT_RPM, 0.0),
            ],
            1.0,
            (1.0, 1.0),
        )),
    }
}

/// RMS level [dB re full scale].
fn level(samples: &[f32]) -> f64 {
    let power: f64 = samples.iter().map(|&s| f64::from(s).powi(2)).sum();
    10.0 * (power / samples.len().max(1) as f64).max(1e-20).log10()
}

/// The measured end of a held render, mono.
fn tail(audio: &Recording) -> Vec<f32> {
    let mono = audio.mono();
    let keep = (MEASURED * audio.sample_rate) as usize;
    mono[mono.len().saturating_sub(keep)..].to_vec()
}

/// `count` speeds up to the redline, with the published peaks among them.
fn torque_speeds(preset: &EnginePreset, reference: &Reference, count: usize) -> Vec<f64> {
    let (low, high) = (2000.0, preset.redline - 100.0);
    let mut speeds: Vec<f64> = (0..count)
        .map(|i| (low + (high - low) * i as f64 / (count - 1) as f64).round())
        .collect();
    if let Some(peaks) = reference.peaks {
        for peak in [peaks.torque_rpm, peaks.power_rpm] {
            if let Some(nearest) = speeds
                .iter_mut()
                .min_by(|a, b| (**a - peak).abs().total_cmp(&(**b - peak).abs()))
            {
                *nearest = peak;
            }
        }
    }
    speeds
}

fn number(value: Option<f64>) -> String {
    value
        .filter(|v| v.is_finite())
        .map_or("-".into(), |v| format!("{v:.1}"))
}

fn json(value: Option<f64>) -> String {
    value
        .filter(|v| v.is_finite())
        .map_or("null".into(), |v| format!("{v:.3}"))
}

fn reference_path(engine: &Path) -> Result<PathBuf> {
    let name = engine.file_name().context("the engine file has no name")?;
    Ok(Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("docs/measurements/references")
        .join(name))
}

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let (mut engine_file, mut quick, mut json_file) = (None, false, None);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--quick" => quick = true,
            "--json" => {
                json_file = Some(PathBuf::from(args.next().context("--json needs a file")?))
            }
            _ if engine_file.is_none() && !arg.starts_with("--") => {
                engine_file = Some(PathBuf::from(arg));
            }
            _ => bail!("usage: report_card ENGINE.toml [--quick] [--json FILE]"),
        }
    }
    let engine_file = engine_file.context("usage: report_card ENGINE.toml [--quick]")?;
    let mut preset = EnginePreset::from_file(&engine_file)
        .map_err(|e| anyhow!("{}: {e}", engine_file.display()))?;
    let path = reference_path(&engine_file)?;
    let reference: Reference = match std::fs::read_to_string(&path) {
        Ok(text) => toml::from_str(&text).with_context(|| path.display().to_string())?,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Reference::default(),
        Err(e) => return Err(e).with_context(|| path.display().to_string()),
    };

    preset.listening.position = ListeningPosition::Chase;
    if preset
        .listening
        .listener(&preset.aperture_positions)
        .is_err()
    {
        preset.listening.position = ListeningPosition::Tailpipe;
    }

    let recorded = reference.recording.as_ref().map_or(&[][..], |r| &r.speeds);
    let power_speeds = torque_speeds(&preset, &reference, if quick { 4 } else { 8 });
    let tone_speeds: Vec<f64> = recorded.iter().map(|s| s.rpm).collect();
    let mut loud_speeds = if tone_speeds.is_empty() {
        power_speeds.clone()
    } else {
        tone_speeds.clone()
    };
    if quick {
        let last = loud_speeds.len().saturating_sub(1);
        loud_speeds = loud_speeds
            .iter()
            .enumerate()
            .filter(|&(i, _)| i % 2 == 0 || i == last)
            .map(|(_, &s)| s)
            .collect();
    }

    // Mix, then the parts: everything, without the block, intake alone.
    const PARTS: [(f64, f64); 3] = [(1.0, 1.0), (1.0, 0.0), (0.0, 0.0)];
    let idle = preset.idle;
    let mut jobs: Vec<Job> = power_speeds.iter().map(|&r| Job::Torque(r)).collect();
    let tone_at = jobs.len();
    jobs.extend(
        tone_speeds
            .iter()
            .map(|&r| Job::Held(r, 1.0, 1.0, (1.0, 1.0))),
    );
    let loud_at = jobs.len();
    let settings = std::iter::once((idle, IDLE_THROTTLE))
        .chain(loud_speeds.iter().map(|&r| (r, 1.0)))
        .collect::<Vec<_>>();
    for &(rpm, throttle) in &settings {
        jobs.push(Job::Held(rpm, throttle, 1.0, (1.0, 1.0)));
        jobs.extend(PARTS.map(|mix| Job::Held(rpm, throttle, STEM_GAIN, mix)));
    }
    let lift_at = jobs.len();
    jobs.push(Job::Lift);

    let started = std::time::Instant::now();
    let done = parallel(&jobs, |&job| run(&preset, job));
    let audio = |i: usize| match &done[i] {
        Done::Audio(audio) => audio,
        Done::Torque(_) => unreachable!("job {i} is a render"),
    };

    let cylinders = preset.firing.len() as u32;
    let firing = 0.5 * f64::from(cylinders);
    let mut report = vec![format!(
        "{}  listener {}  gas exhaust{}",
        preset.name,
        preset.listening.position,
        if quick { "  (quick)" } else { "" }
    )];
    let mut fields = vec![format!("\"engine\":\"{}\"", preset.name)];

    report.push("a. full throttle   rpm    Nm  ref   err%     kW  ref   err%".into());
    let mut rows = Vec::new();
    for (i, &rpm) in power_speeds.iter().enumerate() {
        let Done::Torque(nm) = done[i] else {
            unreachable!("the torque jobs come first")
        };
        let omega = rpm * std::f64::consts::TAU / 60.0;
        let kw = nm * omega / 1e3;
        let peaks = reference.peaks;
        let nm_ref = curve_torque(&reference.curve, rpm)
            .or(peaks.filter(|p| p.torque_rpm == rpm).map(|p| p.torque_nm));
        let kw_ref = curve_torque(&reference.curve, rpm)
            .map(|t| t * omega / 1e3)
            .or(peaks.filter(|p| p.power_rpm == rpm).map(|p| p.power_kw));
        let error = |sim: f64, real: Option<f64>| real.map(|r| 100.0 * (sim / r - 1.0));
        report.push(format!(
            "{:19}{:5.0} {:5.0} {:>4} {:>6} {:6.0} {:>4} {:>6}",
            "",
            rpm,
            nm,
            nm_ref.map_or("-".into(), |v| format!("{v:.0}")),
            number(error(nm, nm_ref)),
            kw,
            kw_ref.map_or("-".into(), |v| format!("{v:.0}")),
            number(error(kw, kw_ref)),
        ));
        rows.push(format!(
            "{{\"rpm\":{rpm},\"nm\":{},\"nm_ref\":{},\"kw\":{},\"kw_ref\":{}}}",
            json(Some(nm)),
            json(nm_ref),
            json(Some(kw)),
            json(kw_ref)
        ));
    }
    fields.push(format!("\"torque\":[{}]", rows.join(",")));

    if let Some(recording) = &reference.recording {
        report.push(format!(
            "b. octaves re 500 Hz, sim - rec [dB]   {}",
            OCTAVES.map(|hz| format!("{hz:>6.0}")).join("")
        ));
        let mut tone = Vec::new();
        let mut orders = Vec::new();
        report.push("   (recording: see its caveats in the reference file)".into());
        let multiples = [1.0, 2.0, 3.0].map(|h| h * firing);
        let mut order_lines = vec![format!(
            "c. orders, sim - rec [dB of total, from {:.0} Hz]  {}  firing share %: sim  rec diff",
            recording.low_cut_hz,
            multiples.map(|o| format!("{o:>6}")).join("")
        )];
        let engine = Engine {
            cylinders,
            pulses: cylinders,
        };
        for (i, speed) in recorded.iter().enumerate() {
            let held = audio(tone_at + i);
            let rpm = speed.rpm;
            let measured = measure(
                held,
                HOLD - MEASURED,
                HOLD,
                engine,
                Some(rpm),
                (0.9 * rpm, 1.1 * rpm),
            )?;
            let table = measured.rows(&OCTAVE_CENTERS_HZ);
            let octave = |hz: f64| {
                let name = format!("octave {hz} Hz [dB]");
                table.iter().find(|r| r.name == name).and_then(|r| r.value)
            };
            let differences = OCTAVES.map(|hz| {
                Some(relative_difference(
                    (octave(hz)?, octave(REFERENCE_OCTAVE)?),
                    (
                        speed.octave(recording, hz)?,
                        speed.octave(recording, REFERENCE_OCTAVE)?,
                    ),
                ))
            });
            report.push(format!(
                "{:28}{rpm:5.0}      {}",
                "",
                differences.map(|d| format!("{:>6}", number(d))).join("")
            ));
            tone.push(format!(
                "{{\"rpm\":{rpm},\"hz\":[{}],\"difference_db\":[{}]}}",
                OCTAVES.map(|hz| hz.to_string()).join(","),
                differences.map(json).join(",")
            ));

            let mono = tail(held);
            let window = 1usize << mono.len().ilog2();
            let spectrum = AverageSpectrum::windowed(&mono, held.sample_rate, window);
            let shares = OrderShares {
                power: spectrum.power(),
                bin_hz: spectrum.bin_hz(),
                rpm,
                from_hz: recording.low_cut_hz,
            };
            let differences = multiples.map(|order| {
                speed
                    .order(recording, order)
                    .map(|real| shares.order_db(order) - real)
            });
            let share = shares.firing_share(firing);
            let share_difference = speed.firing_share.map(|real| share - real);
            order_lines.push(format!(
                "{:33}{rpm:5.0}        {}{:19}{share:4.0} {:>4} {:>4}",
                "",
                differences.map(|d| format!("{:>6}", number(d))).join(""),
                "",
                speed.firing_share.map_or("-".into(), |v| format!("{v:.0}")),
                share_difference.map_or("-".into(), |v| format!("{v:+.0}")),
            ));
            orders.push(format!(
                "{{\"rpm\":{rpm},\"orders\":[{}],\"difference_db\":[{}],\"firing_share\":{},\"firing_share_ref\":{}}}",
                multiples.map(|o| o.to_string()).join(","),
                differences.map(json).join(","),
                json(Some(share)),
                json(speed.firing_share)
            ));
        }
        report.append(&mut order_lines);
        fields.push(format!("\"recording\":\"{}\"", recording.url));
        fields.push(format!("\"octaves\":[{}]", tone.join(",")));
        fields.push(format!("\"orders\":[{}]", orders.join(",")));
    } else {
        report.push("b, c. no recording in the reference file".into());
    }

    report.push("d. level [dBFS]   rpm    mix  exhaust intake  block".into());
    let mut full = Vec::new();
    let mut idle_db = f64::NAN;
    let mut loudness = Vec::new();
    for (i, &(rpm, throttle)) in settings.iter().enumerate() {
        let at = loud_at + i * (1 + PARTS.len());
        let mix = level(&tail(audio(at)));
        let [all, open, intake] = [1, 2, 3].map(|k| tail(audio(at + k)));
        let less = |a: &[f32], b: &[f32]| a.iter().zip(b).map(|(a, b)| a - b).collect::<Vec<_>>();
        let gain_db = 20.0 * STEM_GAIN.log10();
        let exhaust = level(&less(&open, &intake)) - gain_db;
        let block = level(&less(&all, &open)) - gain_db;
        let intake = level(&intake) - gain_db;
        let idling = throttle < 1.0;
        report.push(format!(
            "   {:12}{rpm:6.0} {mix:6.1} {exhaust:8.1} {intake:6.1} {block:6.1}",
            if idling { "idle" } else { "full" }
        ));
        loudness.push(format!(
            "{{\"rpm\":{rpm},\"throttle\":{throttle},\"mix\":{},\"exhaust\":{},\"intake\":{},\"block\":{}}}",
            json(Some(mix)),
            json(Some(exhaust)),
            json(Some(intake)),
            json(Some(block))
        ));
        if idling {
            idle_db = mix;
        } else {
            full.push(Levels {
                rpm,
                mix,
                exhaust_intake: Some((exhaust, intake)),
            });
        }
    }
    report.push("   parts are taken before the output clipper; the mix is as heard".into());
    fields.push(format!("\"loudness\":[{}]", loudness.join(",")));

    let lifted = audio(lift_at);
    let mono = lifted.mono();
    let frames = |seconds: f64| (seconds * lifted.sample_rate) as usize;
    let before = level(&mono[frames(HOLD - MEASURED)..frames(HOLD)]);
    let after = mono[frames(HOLD)..]
        .chunks_exact(frames(LIFT_WINDOW))
        .map(level)
        .fold(f64::NEG_INFINITY, f64::max);
    report.push(format!(
        "e. lift-off at {LIFT_RPM:.0} rpm: before {before:.1} dBFS, loudest 50 ms after {after:.1} dBFS"
    ));
    fields.push(format!(
        "\"lift\":{{\"before\":{},\"after\":{}}}",
        json(Some(before)),
        json(Some(after))
    ));

    let found = flags(idle_db, &full, Some((before, after)));
    report.push(format!(
        "f. flags: {}",
        if found.is_empty() {
            "none".into()
        } else {
            found.join("; ")
        }
    ));
    fields.push(format!(
        "\"flags\":[{}]",
        found
            .iter()
            .map(|f| format!("\"{f}\""))
            .collect::<Vec<_>>()
            .join(",")
    ));

    println!("{}", report.join("\n"));
    eprintln!("took {:.0} s", started.elapsed().as_secs_f64());
    if let Some(file) = json_file {
        std::fs::write(&file, format!("{{{}}}\n", fields.join(",")))
            .with_context(|| file.display().to_string())?;
    }
    Ok(())
}
