//! The solver and the recorder still give the numbers in
//! `src/compiled/fingerprint.txt`, which the key of every compiled file is
//! hashed from. A change to what they record fails here, and writing new
//! numbers makes the old files stale.
//!
//! When it fails and the change was not meant, fix what changed. When it was
//! meant, regenerate from the repository's root:
//!
//! ```text
//! ENGC_FINGERPRINT=print cargo test -q --test solver_fingerprint -- --ignored --nocapture print_fingerprint > "${TMPDIR:-/tmp}/fp.log" \
//!  && sed -n '/^-----BEGIN FINGERPRINT-----$/,/^-----END FINGERPRINT-----$/{//!p}' "${TMPDIR:-/tmp}/fp.log" > "${TMPDIR:-/tmp}/fp.new" \
//!  && test -s "${TMPDIR:-/tmp}/fp.new" && cp "${TMPDIR:-/tmp}/fp.new" src/compiled/fingerprint.txt
//! ```
//!
//! - With every regeneration, report the table of largest relative changes
//!   that the failing test prints, and why the results changed.
//! - Never merge `fingerprint.txt` by hand: regenerate it after the merge.
//! - Edit a fixture only so that it still parses with the same meaning. They
//!   are frozen copies, so that tuning an engine does not fail this test.

use std::collections::{BTreeMap, BTreeSet};

use rust_engine_sim::audio::gas_path::EnginePath;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::compiled::format::Point;
use rust_engine_sim::compiled::key::FINGERPRINT;
use rust_engine_sim::compiled::record::{header, Capture, SAMPLE_RATE};
use rust_engine_sim::compiled::settings::Settings;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::pipework::build::Grid;

/// What the printed file says about itself.
const PREAMBLE: &str = r#"# The solver fingerprint: a case of tests/solver_fingerprint.rs, a channel of
# it and the rms of the values a compiled point records for it, on x86_64 Linux.
# Only for a solver change that is meant, regenerate from the repository's root:
#   ENGC_FINGERPRINT=print cargo test -q --test solver_fingerprint -- --ignored --nocapture print_fingerprint > "${TMPDIR:-/tmp}/fp.log" \
#    && sed -n '/^-----BEGIN FINGERPRINT-----$/,/^-----END FINGERPRINT-----$/{//!p}' "${TMPDIR:-/tmp}/fp.log" > "${TMPDIR:-/tmp}/fp.new" \
#    && test -s "${TMPDIR:-/tmp}/fp.new" && cp "${TMPDIR:-/tmp}/fp.new" src/compiled/fingerprint.txt
# With every regeneration, report the table of largest relative changes that
# the failing test prints, and why the results changed.
# Never merge this file by hand: regenerate it after the merge.
# Edit a fixture only so that it still parses with the same meaning."#;

/// Cycles run before the recording, and cycles recorded.
const BEFORE: f64 = 2.0;
const RECORDED: u32 = 4;

struct Case {
    name: &'static str,
    fixture: &'static str,
    throttle: f64,
    rpm: f64,
    /// The crank turns itself, against a torque [N m].
    free: Option<f64>,
}

/// 4000 rev/min with the throttle open.
const fn pulling(name: &'static str, fixture: &'static str) -> Case {
    Case {
        name,
        fixture,
        throttle: 1.0,
        rpm: 4000.0,
        free: None,
    }
}

const CASES: [Case; 12] = [
    pulling("s65", "bmw_s65"),
    pulling("ls7", "ls7_big_cam"),
    pulling("cross_plane", "cross_plane_v8"),
    pulling("turbo", "turbo_inline_4"),
    pulling("diesel", "turbodiesel_i4"),
    pulling("v10", "v10"),
    pulling("silencers", "silencers"),
    pulling("balance180", "balance180"),
    pulling("cam_high", "cam_switch"),
    Case {
        name: "knock",
        fixture: "ls7_big_cam",
        throttle: 1.0,
        rpm: 2000.0,
        free: None,
    },
    Case {
        name: "closed",
        fixture: "ls7_big_cam",
        throttle: 0.0,
        rpm: 900.0,
        free: None,
    },
    Case {
        name: "free",
        fixture: "bmw_s65",
        throttle: 0.0,
        rpm: 900.0,
        free: Some(10.0),
    },
];

/// Case and channel to value.
type Values = BTreeMap<(String, String), f64>;

/// What one case gives.
struct Solved {
    /// Channel and the rms of its recorded values.
    values: Vec<(String, f64)>,
    /// Channel, the rms of the path's own samples over the recorded cycles,
    /// and the rms recorded.
    raw: Vec<(String, f64, f64)>,
}

fn rms(values: impl ExactSizeIterator<Item = f64>) -> f64 {
    let count = values.len() as f64;
    (values.map(|x| x * x).sum::<f64>() / count).sqrt()
}

/// The signals of the sample the path has just made that are also recorded at
/// every angle, in [`raw_names`]'s order.
fn raw_sample(path: &EnginePath) -> Vec<f64> {
    let engine = path.engine().expect("a solved path");
    let (intakes, exhausts) = path.mouths();
    let mut sample = Vec::new();
    sample.extend((0..intakes).map(|i| engine.intake_mouth(i).volume_flow));
    sample.extend((0..exhausts).map(|i| engine.exhaust_mouth(i).volume_flow));
    sample.extend_from_slice(path.cylinder_pressures());
    let mut pressures = engine.wall_pressures().iter();
    for group in engine.wall_groups() {
        sample.push(
            group
                .taps
                .iter()
                .zip(&mut pressures)
                .map(|(tap, p)| tap.weight * p)
                .sum(),
        );
    }
    sample
}

fn raw_names(path: &EnginePath) -> Vec<String> {
    let engine = path.engine().expect("a solved path");
    let (intakes, exhausts) = path.mouths();
    let intakes = (0..intakes).map(|i| format!("intake{i}.volume_flow"));
    let exhausts = (0..exhausts).map(|i| format!("exhaust{i}.volume_flow"));
    let cylinders = 0..path.cylinder_pressures().len();
    let walls = 0..engine.wall_groups().len();
    intakes
        .chain(exhausts)
        .chain(cylinders.map(|i| format!("cylinder{i}.pressure")))
        .chain(walls.map(|i| format!("wall{i}.pressure")))
        .collect()
}

/// Records `case` as a compiled point is recorded, with the block held.
fn solve(case: &Case) -> Solved {
    let file = format!("tests/fixtures/solver/{}.toml", case.fixture);
    let preset = EnginePreset::from_file(&file).unwrap_or_else(|why| panic!("{file}: {why}"));
    let environment = Environment::default();
    let mut block = preset.block(environment);
    block.throttle = case.throttle;
    for _ in 0..240 {
        block.update(1.0 / 240.0, case.rpm);
    }
    if case.name == "cam_high" {
        let on_high = block.switching.map(|s| s.on_high);
        assert_eq!(on_high, Some([true; 2]), "cam_high is on its low lobes");
    }
    let settings = Settings {
        cell_length: 0.08,
        cfl: 0.8,
        settle_cycles: BEFORE as u32,
        settle_seconds: 0.0,
        min_cycles: RECORDED,
        seconds: 0.0,
    };
    let grid = Grid {
        cell_length: settings.cell_length,
        cfl: settings.cfl,
    };
    let mut path = EnginePath::new(&block, SAMPLE_RATE as f32, grid)
        .unwrap_or_else(|why| panic!("{}: {why}", case.name));
    path.prime(case.rpm);
    if let Some(torque) = case.free {
        path.set_free(preset.inertia).expect("a solved path");
        let engine = path.engine_mut().expect("a solved path");
        engine.set_resisting_torque(torque);
    }

    let (intakes, exhausts) = path.mouths();
    let mut intake = vec![0.0; intakes];
    let mut exhaust = vec![0.0; exhausts];
    let held = case.rpm / 120.0 / f64::from(SAMPLE_RATE);
    let mut capture: Option<Capture> = None;
    let mut run = 0.0;
    // Each recorded sample's angle and signals.
    let mut kept = Vec::new();
    while capture.as_ref().is_none_or(|c| c.cycles() < RECORDED) {
        if capture.is_none() && run >= BEFORE {
            capture = Some(Capture::new(&path).expect("a solved path"));
        }
        // A free crank turns as the solver says; a held one at the case's rpm.
        let turned = path.next_phase().map_or(held, |next| {
            let turned = (next - path.crank_phase()).rem_euclid(1.0);
            assert!(
                turned > 0.0 && turned < 0.5,
                "{}: turned {turned}",
                case.name
            );
            turned
        });
        path.step(turned, &mut exhaust, &mut intake);
        assert_eq!(path.failure(), None, "{}", case.name);
        run += turned;
        if let Some(capture) = &mut capture {
            capture.push(&path, turned, case.throttle);
            kept.push((capture.angle(), raw_sample(&path)));
        }
    }
    let capture = capture.expect("the loop ends only with a capture");
    let point: Point = capture
        .point(RECORDED, case.rpm, case.throttle)
        .unwrap_or_else(|why| panic!("{}: {why}", case.name));
    if case.name == "knock" {
        assert!(!point.knocks.is_empty(), "the knock case no longer knocks");
    }

    let head = header(preset.name, &environment, &settings, SAMPLE_RATE, &path)
        .unwrap_or_else(|why| panic!("{}: {why}", case.name));
    assert_eq!(head.channels.len(), point.channels.len());
    let values: Vec<(String, f64)> = head
        .channels
        .iter()
        .zip(&point.channels)
        .map(|(channel, samples)| {
            let recorded = rms((0..samples.len()).map(|i| samples.value(i)));
            (channel.name.clone(), recorded)
        })
        .collect();
    for (channel, value) in &values {
        assert!(value.is_finite(), "{} {channel}: {value}", case.name);
    }

    let start = capture.origin().expect("cycles were recorded");
    let end = start + f64::from(RECORDED);
    kept.retain(|(angle, _)| (start..end).contains(angle));
    let raw = raw_names(&path)
        .into_iter()
        .enumerate()
        .map(|(at, channel)| {
            let own = rms(kept.iter().map(|(_, sample)| sample[at]));
            let recorded = values.iter().find(|(name, _)| *name == channel);
            let recorded = recorded.unwrap_or_else(|| panic!("no channel {channel}")).1;
            (channel, own, recorded)
        })
        .collect();
    Solved { values, raw }
}

/// Every case, each on a thread of its own, in the order of [`CASES`].
fn solve_all() -> Vec<(&'static str, Solved)> {
    std::thread::scope(|scope| {
        let running: Vec<_> = CASES
            .iter()
            .map(|case| (case.name, scope.spawn(move || solve(case))))
            .collect();
        running
            .into_iter()
            .map(|(name, thread)| match thread.join() {
                Ok(solved) => (name, solved),
                Err(why) => std::panic::resume_unwind(why),
            })
            .collect()
    })
}

fn committed() -> Values {
    FINGERPRINT
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(|line| {
            let mut words = line.split_whitespace();
            let (Some(case), Some(channel), Some(value), None) =
                (words.next(), words.next(), words.next(), words.next())
            else {
                panic!("fingerprint.txt: not `case channel value`: {line}");
            };
            let value = value
                .parse()
                .unwrap_or_else(|why| panic!("fingerprint.txt: {line}: {why}"));
            ((case.to_owned(), channel.to_owned()), value)
        })
        .collect()
}

/// Prints each channel's own rms beside the recorded one, and each case's
/// largest difference between them.
fn print_raw(cases: &[(&str, Solved)]) {
    for (case, solved) in cases {
        let mut largest = (0.0, "-");
        for (channel, own, recorded) in &solved.raw {
            let by = change(Some(own), Some(recorded));
            println!("raw {case} {channel} {own:.9e} recorded {recorded:.9e} {by:.3e}");
            if by > largest.0 {
                largest = (by, channel.as_str());
            }
        }
        println!("raw largest {case:<12} {:>10.3e}  {}", largest.0, largest.1);
    }
}

/// How far apart, as a share of the larger; a channel only one side has is
/// infinitely far.
fn change(a: Option<&f64>, b: Option<&f64>) -> f64 {
    match (a, b) {
        (Some(&a), Some(&b)) if a == b => 0.0,
        (Some(&a), Some(&b)) => (a - b).abs() / a.abs().max(b.abs()),
        _ => f64::INFINITY,
    }
}

#[test]
#[cfg_attr(
    not(all(target_arch = "x86_64", target_os = "linux")),
    ignore = "fingerprint numbers are from x86_64 Linux"
)]
fn the_solver_gives_the_fingerprinted_results() {
    let old = committed();
    let cases = solve_all();
    print_raw(&cases);
    let new: Values = cases
        .into_iter()
        .flat_map(|(case, solved)| {
            solved
                .values
                .into_iter()
                .map(move |(channel, value)| ((case.to_owned(), channel), value))
        })
        .collect();

    let keys: BTreeSet<_> = old.keys().chain(new.keys()).collect();
    let mut differences = Vec::new();
    // Case to its largest change and the channel that made it.
    let mut largest: BTreeMap<&str, (f64, &str)> = BTreeMap::new();
    for key @ (case, channel) in keys {
        let (a, b) = (old.get(key), new.get(key));
        let by = change(a, b);
        let worst = largest.entry(case).or_insert((0.0, "-"));
        if by > worst.0 {
            *worst = (by, channel);
        }
        if by.is_nan() || by > 1e-6 {
            differences.push(format!("{case} {channel}: committed {a:?}, now {b:?}"));
        }
    }
    let table: String = largest
        .iter()
        .map(|(case, (by, channel))| format!("{case:<12} {by:>10.3e}  {channel}\n"))
        .collect();
    assert!(
        differences.is_empty(),
        "{} values differ from src/compiled/fingerprint.txt, the first:\n{}\n\n\
         largest relative change per case:\n{table}\n{PREAMBLE}\n",
        differences.len(),
        differences[..differences.len().min(5)].join("\n"),
    );
}

#[test]
#[ignore = "prints the fingerprint to commit; see the top of this file"]
fn print_fingerprint() {
    if std::env::var("ENGC_FINGERPRINT").as_deref() != Ok("print") {
        return;
    }
    let mut text = format!("\n-----BEGIN FINGERPRINT-----\n{PREAMBLE}\n");
    for (case, solved) in solve_all() {
        for (channel, value) in solved.values {
            text += &format!("{case} {channel} {value:.9e}\n");
        }
    }
    println!("{text}-----END FINGERPRINT-----");
}
