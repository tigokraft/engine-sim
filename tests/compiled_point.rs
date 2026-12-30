//! One operating point played from a compiled file against the gas solver
//! holding it, both through the whole renderer.
//!
//! The comparison wants half a minute of the solved engine, so it is ignored.
//! It is run on a file made by the compile command:
//!
//! ```text
//! cargo run --release --example compile -- --preset standard \
//!     --engine engines/bmw_s65.toml --rpm 4100 --throttle 1.0 --out s65.engc
//! ENGINE_COMPILED_FILE="$PWD/s65.engc" cargo test --release \
//!     --test compiled_point -- --ignored --nocapture
//! ```
//!
//! `T3_LEAD=S` drops the first `S` seconds of the solved engine, 4 by default.
//!
//! The two runs do not solve the same cycles, so they are compared by level:
//! in each octave, at each engine order and in total. What a level may differ
//! by is read off the solved engine alone, before the file is played.
//!
//! # When to run it
//!
//! Before merging a change to the recorder, the player, the radiators or the
//! solver, and before a release.
//!
//! # What a miss means
//!
//! One run judges some hundreds of levels, so a level may miss by chance. The
//! rule, fixed before the second run was made:
//!
//! > Limits and gated signals stay unchanged. More than 10 misses fails.
//! > Otherwise repeat T3 once with a file recorded from later cycles and later
//! > direct segments, sharing no cycles with the first run, and limits
//! > recomputed from them. T3 fails if any level that missed the first time
//! > misses again with the same sign, or is no longer gated. New misses are
//! > reported, not retested. No third run.
//!
//! T3 is this comparison. The test itself fails on any miss; the rule is
//! applied to what it prints. The repeat takes a file compiled with `--settle`
//! past every cycle of the first run, and `T3_LEAD`, the seconds of the solved
//! engine dropped before its segments, past the file's cycles.

use std::f64::consts::PI;
use std::path::{Path, PathBuf};

use rust_engine_sim::analysis::render::{
    read_compiled, Firing, Render, RenderPlan, OFFLINE_RATE, PHYSICS_HZ,
};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::compiled::format::{encode, Compiled, FormatError, Settings};
use rust_engine_sim::compiled::key::key;
use rust_engine_sim::compiled::record::{compile, write_atomic};
use rust_engine_sim::compiled::settings::presets;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::pipework::build::Grid;

const FS: f64 = OFFLINE_RATE as f64;
/// Share of the normal master gain both are rendered at, to stay clear of the
/// synth's clipper.
const GAIN: f64 = 1e-4;
/// The point compared, and the preset its file is compiled with. The solved
/// engine is run at these before the file is read, so a file may still be
/// compiling when the test starts.
const RPM: f64 = 4_100.0;
const THROTTLE: f64 = 1.0;
const PRESET: &str = "standard";
/// The cycles a path runs to prime, before either run's first cycle.
const PRIMING: f64 = 20.0;
/// Seconds rendered before anything is measured; `T3_LEAD` gives the solved
/// engine another.
const LEAD: f64 = 4.0;
/// Solved segments, none overlapping: this many references of the first
/// length, then as many of the second [s].
const SEGMENTS: usize = 5;
const LONG: f64 = 4.0;
const SHORT: f64 = 2.0;
/// An octave's or an order's limit is this times the largest difference
/// between a short segment and a long one, and at least `LEAST` [dB]; over
/// `MOST` it is reported and not judged.
const FACTOR: f64 = 1.5;
const LEAST: f64 = 1.0;
const MOST: f64 = 2.0;
/// The limit of each signal's total level [dB].
const TOTAL: f64 = 0.5;
/// Octaves within this of a signal's loudest are looked at [dB].
const AUDIBLE: f64 = 60.0;
/// An order is judged if it repeats this far over what does not [dB] and is
/// within `STRONG` of the strongest [dB].
const CLEAR: f64 = 10.0;
const STRONG: f64 = 30.0;
/// The highest engine order looked at [Hz].
const HIGHEST: f64 = 4_000.0;
/// What the mix has to have judged for the comparison to say anything.
const OCTAVES_NEEDED: usize = 5;
const ORDERS_NEEDED: usize = 10;
/// The mean spark of the file's loop may differ from the solved one's by this
/// [deg].
const SPARK: f64 = 1.4;
const FFT: usize = 1 << 18;

fn db(power: f64) -> f64 {
    10.0 * power.max(1e-300).log10()
}

/// Mean square levels of one stretch of one signal, linear.
struct Levels {
    /// Octaves from 31.5 Hz to 16 kHz.
    octaves: [f64; 10],
    total: f64,
    /// Power at each multiple of the cycle's frequency, and beside it.
    orders: Vec<f64>,
    beside: Vec<f64>,
}

fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let twiddle: Vec<(f64, f64)> = (0..n / 2)
        .map(|k| (-2.0 * PI * k as f64 / n as f64).sin_cos())
        .collect();
    let mut length = 2;
    while length <= n {
        for start in (0..n).step_by(length) {
            for k in 0..length / 2 {
                let (s, c) = twiddle[k * (n / length)];
                let (a, b) = (start + k, start + k + length / 2);
                let (x, y) = (re[b] * c - im[b] * s, re[b] * s + im[b] * c);
                (re[b], im[b]) = (re[a] - x, im[a] - y);
                (re[a], im[a]) = (re[a] + x, im[a] + y);
            }
        }
        length *= 2;
    }
}

/// The levels of interleaved stereo `x`, both sides' power summed, of an
/// engine whose cycles come `cycle_hz` times a second.
fn levels(x: &[f32], cycle_hz: f64) -> Levels {
    let frames = x.len() / 2;
    assert!(frames <= FFT);
    let window: Vec<f64> = (0..frames)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / frames as f64).cos())
        .collect();
    let (sum, square) = window
        .iter()
        .fold((0.0, 0.0), |(a, b), w| (a + w, b + w * w));
    let count = (HIGHEST / cycle_hz) as usize;
    let mut out = Levels {
        octaves: [0.0; 10],
        total: x.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>() / frames as f64,
        orders: vec![0.0; count],
        beside: vec![0.0; count],
    };
    for side in 0..2 {
        let windowed: Vec<f64> = x[side..]
            .iter()
            .step_by(2)
            .zip(&window)
            .map(|(&x, &w)| f64::from(x) * w)
            .collect();
        let mut re = windowed.clone();
        re.resize(FFT, 0.0);
        let mut im = vec![0.0; FFT];
        fft(&mut re, &mut im);
        for (band, octave) in out.octaves.iter_mut().enumerate() {
            let centre = 1_000.0 * 2.0_f64.powi(band as i32 - 5);
            let bin = |hz: f64| (hz * FFT as f64 / FS).ceil() as usize;
            let (from, to) = (bin(centre / 2.0_f64.sqrt()), bin(centre * 2.0_f64.sqrt()));
            let power: f64 = (from..to).map(|k| re[k] * re[k] + im[k] * im[k]).sum();
            *octave += 2.0 * power / (FFT as f64 * square);
        }
        let at = |hz: f64| {
            let (s, c) = (-2.0 * PI * hz / FS).sin_cos();
            let (mut a, mut b) = (1.0, 0.0);
            let (mut re, mut im) = (0.0, 0.0);
            for &x in &windowed {
                re += x * a;
                im += x * b;
                (a, b) = (a * c - b * s, a * s + b * c);
            }
            2.0 * (re * re + im * im) / (sum * sum)
        };
        for k in 0..count {
            let hz = (k + 1) as f64 * cycle_hz;
            out.orders[k] += at(hz);
            let beside = [-0.5, -0.375, -0.25, 0.25, 0.375, 0.5];
            out.beside[k] +=
                beside.iter().map(|d| at(hz + d * cycle_hz)).sum::<f64>() / beside.len() as f64;
        }
    }
    out
}

/// The mix and each stem of a render, by name.
fn signals(render: &Render) -> Vec<(&str, &[f32])> {
    let stems = render.stems.iter().map(|(n, b)| (n.as_str(), b.as_slice()));
    std::iter::once(("mix", render.samples.as_slice()))
        .chain(stems)
        .collect()
}

/// `of` each item, in order, eight at a time.
fn side_by_side<T: Sync, R: Send>(items: &[T], of: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let of = &of;
    items
        .chunks(8)
        .flat_map(|chunk| {
            std::thread::scope(|scope| {
                let running: Vec<_> = chunk
                    .iter()
                    .map(|item| scope.spawn(move || of(item)))
                    .collect();
                running
                    .into_iter()
                    .map(|thread| thread.join().unwrap())
                    .collect::<Vec<_>>()
            })
        })
        .collect()
}

fn stretch(x: &[f32], from: f64, seconds: f64) -> &[f32] {
    let frames = |s: f64| (s * FS).round() as usize;
    &x[2 * frames(from)..2 * (frames(from) + frames(seconds))]
}

/// One level judged: what the solved engine averages, the limit, and whether
/// it counts.
#[derive(Clone, Copy)]
struct Bar {
    solved: f64,
    limit: f64,
    gated: bool,
}

/// The bar of one level from its power in the long segments and the short.
fn bar(long: &[f64], short: &[f64], looked_at: bool) -> Bar {
    let mut largest = 0.0_f64;
    for &a in short {
        for &b in long {
            largest = largest.max((db(a) - db(b)).abs());
        }
    }
    let limit = (FACTOR * largest).max(LEAST);
    Bar {
        solved: db(long.iter().sum::<f64>() / long.len() as f64),
        limit,
        gated: looked_at && limit <= MOST,
    }
}

struct Bars {
    name: String,
    octaves: Vec<Option<Bar>>,
    /// Order number and its bar, of those clear and strong enough.
    orders: Vec<(usize, Bar)>,
    total: f64,
}

fn bars(name: &str, long: &[Levels], short: &[Levels]) -> Bars {
    let mean = |of: &dyn Fn(&Levels) -> f64| long.iter().map(of).sum::<f64>() / long.len() as f64;
    let take = |of: &dyn Fn(&Levels) -> f64| {
        bar(
            &long.iter().map(of).collect::<Vec<_>>(),
            &short.iter().map(of).collect::<Vec<_>>(),
            true,
        )
    };
    let loudest = (0..10).map(|b| mean(&|l| l.octaves[b])).fold(0.0, f64::max);
    let octaves = (0..10)
        .map(|b| {
            let heard = mean(&|l| l.octaves[b]) > loudest * 10.0_f64.powf(-AUDIBLE / 10.0);
            heard.then(|| take(&|l| l.octaves[b]))
        })
        .collect();
    let count = long[0].orders.len();
    let strongest = (0..count)
        .map(|k| mean(&|l| l.orders[k]))
        .fold(0.0, f64::max);
    let orders = (0..count)
        .filter(|&k| {
            let power = mean(&|l| l.orders[k]);
            power > 0.0
                && db(power) - db(mean(&|l| l.beside[k])) >= CLEAR
                && db(strongest) - db(power) <= STRONG
        })
        .map(|k| (k + 1, take(&|l| l.orders[k])))
        .collect();
    Bars {
        name: name.to_string(),
        octaves,
        orders,
        total: db(mean(&|l| l.total)),
    }
}

fn gated(bars: &Bars) -> (usize, usize) {
    (
        bars.octaves.iter().flatten().filter(|b| b.gated).count(),
        bars.orders.iter().filter(|(_, b)| b.gated).count(),
    )
}

fn print_limits(all: &[Bars], cycle_hz: f64) {
    println!("limits, from the solved engine alone [dB]; `*` over {MOST}, reported only");
    println!("octaves 31.5 Hz .. 16 kHz; `-` {AUDIBLE} dB under the loudest");
    for bars in all {
        let row: String = bars
            .octaves
            .iter()
            .map(|b| match b {
                Some(b) => format!(" {:5.2}{}", b.limit, if b.gated { ' ' } else { '*' }),
                None => "     - ".to_string(),
            })
            .collect();
        let (octaves, orders) = gated(bars);
        println!(
            "{:>22}:{row} | {octaves} octaves, {orders} of {} orders judged",
            bars.name,
            bars.orders.len()
        );
    }
    println!("mix orders (number, Hz, limit):");
    for (k, b) in &all[0].orders {
        let mark = if b.gated { ' ' } else { '*' };
        println!(
            "  {k:>3} {:7.1} {:5.2}{mark}",
            *k as f64 * cycle_hz,
            b.limit
        );
    }
}

/// Prints how far `played` is from the bars, and returns what is over.
fn compare(all: &[Bars], played: &Render, window: f64, cycle_hz: f64, print: bool) -> Vec<String> {
    let mut failed = Vec::new();
    let sounds = signals(played);
    let measured = side_by_side(&sounds, |(_, x)| levels(stretch(x, LEAD, window), cycle_hz));
    assert_eq!(all.len(), sounds.len());
    for ((bars, (name, _)), level) in all.iter().zip(sounds).zip(measured) {
        assert_eq!(bars.name, name);
        let mut row = String::new();
        for (band, b) in bars.octaves.iter().enumerate() {
            let Some(b) = b else {
                row.push_str("     - ");
                continue;
            };
            let off = db(level.octaves[band]) - b.solved;
            row.push_str(&format!(" {off:+5.2}{}", if b.gated { ' ' } else { '*' }));
            if b.gated && off.abs() > b.limit {
                failed.push(format!(
                    "{name} octave {band}: {off:+.2} dB, limit {:.2}",
                    b.limit
                ));
            }
        }
        if print {
            print_levels(&format!("file {name}"), &level);
        }
        let total = db(level.total) - bars.total;
        if total.abs() > TOTAL {
            failed.push(format!("{name} total: {total:+.2} dB, limit {TOTAL}"));
        }
        let (mut worst, mut over, mut judged) = ((0.0_f64, 0), 0, 0);
        for (k, b) in &bars.orders {
            let off = db(level.orders[k - 1]) - b.solved;
            if print {
                let mark = if b.gated { ' ' } else { '*' };
                println!(
                    "  {name} order {k:>3} {off:+5.2} (limit {:.2}){mark}",
                    b.limit
                );
            }
            if b.gated {
                judged += 1;
                if (off / b.limit).abs() > worst.0.abs() {
                    worst = (off / b.limit, *k);
                }
                if off.abs() > b.limit {
                    over += 1;
                    failed.push(format!(
                        "{name} order {k}: {off:+.2} dB, limit {:.2}",
                        b.limit
                    ));
                }
            }
        }
        if print {
            println!(
                "{name:>22}:{row} | total {total:+.2} | {over} of {judged} orders over, \
                 worst {:.2} of its limit (order {})",
                worst.0.abs(),
                worst.1
            );
        }
    }
    failed
}

/// Every level of one stretch of one signal [dB].
fn print_levels(of: &str, levels: &Levels) {
    let row = |power: &[f64]| {
        power
            .iter()
            .map(|&p| format!(" {:.2}", db(p)))
            .collect::<String>()
    };
    println!(
        "{of}: octaves{} | total {:.2} | orders{}",
        row(&levels.octaves),
        db(levels.total),
        row(&levels.orders)
    );
}

/// The file against the solved engine over the cycles the file was recorded
/// from, which the solved render passes through `from` seconds in: reported,
/// not judged.
fn compare_same_cycles(solved: &Render, played: &Render, from: f64, length: f64, cycle_hz: f64) {
    println!(
        "
file against the solved engine over the file's own cycles, per octave [dB]:"
    );
    let pairs: Vec<_> = signals(solved).into_iter().zip(signals(played)).collect();
    let rows = side_by_side(&pairs, |&((name, a), (_, b))| {
        let a = levels(stretch(a, from, length), cycle_hz);
        let b = levels(stretch(b, LEAD, length), cycle_hz);
        let row: String = a
            .octaves
            .iter()
            .zip(b.octaves)
            .map(|(&a, b)| format!(" {:+6.2}", db(b) - db(a)))
            .collect();
        format!("{name:>22}:{row} | total {:+.2}", db(b.total) - db(a.total))
    });
    rows.iter().for_each(|row| println!("{row}"));
}

fn knocks_between(firing: &[Firing], from: f64, to: f64) -> u64 {
    let step = |s: f64| (s * PHYSICS_HZ).round() as usize;
    firing[step(to) - 1].knocks - firing[step(from) - 1].knocks
}

/// The mean of the file's stored spark over the cycles its loop plays [deg].
fn loop_spark(file: &Compiled) -> f64 {
    let point = &file.points[0];
    let looped = point.n.len() - 1;
    let (mut sum, mut count) = (0.0, 0);
    for (channel, samples) in file.header.channels.iter().zip(&point.channels) {
        if channel.name.starts_with("cylinder") && channel.name.ends_with(".spark") {
            sum += (0..looped).map(|i| samples.value(i)).sum::<f64>();
            count += looped;
        }
    }
    (sum / count as f64).to_degrees()
}

fn s65() -> EnginePreset {
    EnginePreset::from_file("engines/bmw_s65.toml").unwrap()
}

#[test]
#[ignore = "half a minute of the solved engine; see the command at the top of the file"]
fn a_compiled_point_sounds_as_loud_as_the_solved_engine_holding_it() {
    let path = std::env::var_os("ENGINE_COMPILED_FILE")
        .expect("set ENGINE_COMPILED_FILE to a file of engines/bmw_s65.toml");
    let lead = std::env::var("T3_LEAD").map_or(LEAD, |s| s.parse().expect("T3_LEAD"));
    let preset = s65();
    let settings = presets(include_str!("../compile.toml")).unwrap()[PRESET].clone();
    let (rpm, throttle) = (RPM, THROTTLE);
    let cycle_hz = rpm / 120.0;

    let held = |seconds: f64, rpm: f64| {
        RenderScript::new(
            "point",
            "one operating point held",
            vec![Segment::hold(seconds, rpm, throttle)],
        )
    };
    let seconds = lead + SEGMENTS as f64 * (LONG + SHORT);
    let cycle = |t: f64| PRIMING + t * cycle_hz;
    println!(
        "solved segments: after {lead} s, cycles {:.1} to {:.1} of the engine",
        cycle(lead),
        cycle(seconds)
    );
    let script = held(seconds, rpm);
    let grid = Grid {
        cell_length: settings.cell_length,
        cfl: settings.cfl,
    };
    let (direct, direct_firing) = RenderPlan::new(&preset, &script)
        .with_induction(preset.induction)
        .with_gain(GAIN)
        .with_stems(true)
        .with_gas_exhaust(grid)
        .render_firing()
        .unwrap();

    let measured = side_by_side(&signals(&direct), |&(name, x)| {
        let take = |from: f64, length: f64| -> Vec<Levels> {
            (0..SEGMENTS)
                .map(|i| levels(stretch(x, from + i as f64 * length, length), cycle_hz))
                .collect()
        };
        let long = take(lead, LONG);
        let short = take(lead + SEGMENTS as f64 * LONG, SHORT);
        (bars(name, &long, &short), long, short)
    });
    let mut all = Vec::new();
    for (bars, long, short) in measured {
        for (length, segments) in [(LONG, &long), (SHORT, &short)] {
            for (i, level) in segments.iter().enumerate() {
                print_levels(&format!("solved {} {length} s #{i}", bars.name), level);
            }
        }
        all.push(bars);
    }
    print_limits(&all, cycle_hz);
    let (octaves, orders) = gated(&all[0]);
    assert!(
        octaves >= OCTAVES_NEEDED && orders >= ORDERS_NEEDED,
        "vacuous: the mix has {octaves} octaves and {orders} orders to judge"
    );

    // Nothing above has looked at the file.
    let file = read_compiled(Path::new(&path), &preset, &Environment::default()).unwrap();
    let point = &file.points[0];
    assert_eq!(
        (
            point.rpm,
            point.throttle,
            &file.header.settings.cell_length,
            &file.header.settings.cfl
        ),
        (rpm, throttle, &settings.cell_length, &settings.cfl),
        "the file is of another point or solve"
    );
    let looped = point.n.len() - 1;
    let first = PRIMING + f64::from(file.header.settings.settling(rpm)) + 1.0;
    println!(
        "the file: cycles {first} to {} of the engine, {looped} looped and one run on",
        first + point.n.len() as f64
    );
    // Two whole passes of the loop.
    let window = 2.0 * looped as f64 / cycle_hz;
    assert!(window <= FFT as f64 / FS);
    let play = |rpm: f64| {
        let script = held(LEAD + window + 0.1, rpm);
        RenderPlan::new(&preset, &script)
            .with_induction(preset.induction)
            .with_gain(GAIN)
            .with_stems(true)
            .with_compiled(&file, 0)
            .render_firing()
            .unwrap()
    };
    let (played, played_firing) = play(rpm);
    println!("\nfile against the solved mean [dB], over two passes of its loop ({window:.2} s):");
    let mut failed = compare(&all, &played, window, cycle_hz, true);
    let from = (first - PRIMING) / cycle_hz;
    if from + window / 2.0 <= seconds {
        compare_same_cycles(&direct, &played, from, window / 2.0, cycle_hz);
    }

    println!("\nspark [deg before top dead centre] and knocks, per 2 s after the lead:");
    let steps = |s: f64| (s * PHYSICS_HZ).round() as usize;
    let mut solved = Vec::new();
    for i in 0..((seconds - lead) / 2.0) as usize {
        let from = lead + 2.0 * i as f64;
        let sparks = &direct_firing[steps(from)..steps(from + 2.0)];
        let mean = sparks.iter().filter_map(|f| f.spark).sum::<f64>() / sparks.len() as f64;
        solved.push(mean);
        println!(
            "  solved {from:>4.0} s: {mean:6.2} deg, {} knocks",
            knocks_between(&direct_firing, from, from + 2.0)
        );
    }
    let played_knocks = knocks_between(&played_firing, LEAD, LEAD + 2.0);
    let solved = solved.iter().sum::<f64>() / solved.len() as f64;
    let stored = loop_spark(&file);
    println!("  file: loop {stored:.2} deg, {played_knocks} knocks in 2 s; solved {solved:.2} deg");
    if (stored - solved).abs() > SPARK {
        failed.push(format!(
            "spark: loop {stored:.2}, solved {solved:.2}, limit {SPARK}"
        ));
    }

    // What the comparison is for: the file played 1 % too fast must not pass.
    let (fast, _) = play(1.01 * rpm);
    let caught = compare(&all, &fast, window, cycle_hz, false);
    println!(
        "\nplayed 1 % fast: {} levels over, among them {:?}",
        caught.len(),
        &caught[..caught.len().min(3)]
    );
    assert!(!caught.is_empty(), "a file played 1 % fast passed");
    assert!(failed.is_empty(), "{failed:#?}");
}

/// A file of `preset` at the coarsest solve there is, written to `path`.
fn compile_to(preset: &EnginePreset, path: &Path) {
    let environment = Environment::default();
    let settings = Settings {
        cell_length: 0.08,
        cfl: Grid::default().cfl,
        settle_cycles: 0,
        settle_seconds: 0.0,
        min_cycles: 1,
        seconds: 0.0,
    };
    let file = compile(preset, environment, &settings, 4_100.0, 1.0, 1, |_| {}).unwrap();
    let bytes = encode(&file, key(preset, &environment, &settings)).unwrap();
    write_atomic(path, &bytes).unwrap();
}

#[test]
fn a_file_of_another_engine_is_refused() {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("compiled_point.engc");
    let preset = s65();
    compile_to(&preset, &path);
    let environment = Environment::default();
    let file = read_compiled(&path, &preset, &environment).unwrap();

    let script = RenderScript::new(
        "point",
        "one operating point held",
        vec![Segment::hold(0.5, 4_100.0, 1.0)],
    );
    let played = RenderPlan::new(&preset, &script)
        .with_compiled(&file, 0)
        .render()
        .unwrap();
    let report = played.continuity();
    assert!(report.non_finite == 0 && report.rms > 0.0, "{report:?}");

    let other = EnginePreset::from_file("engines/inline_4.toml").unwrap();
    let refused = read_compiled(&path, &other, &environment).unwrap_err();
    assert_eq!(refused, FormatError::Stale);
    let mut bytes = std::fs::read(&path).unwrap();
    let last = bytes.len() - 1;
    bytes[last] ^= 1;
    write_atomic(&path, &bytes).unwrap();
    let refused = read_compiled(&path, &preset, &environment).unwrap_err();
    assert_eq!(refused, FormatError::Checksum);
    std::fs::remove_file(&path).unwrap();
}
