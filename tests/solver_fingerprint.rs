//! The solver still gives the numbers in `src/compiled/fingerprint.txt`, which
//! the key of every compiled file is hashed from. A change to the solver's
//! results fails here, and writing new numbers makes the old files stale.
//!
//! When it fails and the change was not meant, fix the solver. When it was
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

use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::compiled::key::FINGERPRINT;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::gas_engine::GasEngine;
use rust_engine_sim::physics::pipework::build::Grid;

/// What the printed file says about itself.
const PREAMBLE: &str = r#"# The solver fingerprint: a case of tests/solver_fingerprint.rs, a channel of
# it and the rms of its samples (for rpm the last value), on x86_64 Linux.
# Only for a solver change that is meant, regenerate from the repository's root:
#   ENGC_FINGERPRINT=print cargo test -q --test solver_fingerprint -- --ignored --nocapture print_fingerprint > "${TMPDIR:-/tmp}/fp.log" \
#    && sed -n '/^-----BEGIN FINGERPRINT-----$/,/^-----END FINGERPRINT-----$/{//!p}' "${TMPDIR:-/tmp}/fp.log" > "${TMPDIR:-/tmp}/fp.new" \
#    && test -s "${TMPDIR:-/tmp}/fp.new" && cp "${TMPDIR:-/tmp}/fp.new" src/compiled/fingerprint.txt
# With every regeneration, report the table of largest relative changes that
# the failing test prints, and why the results changed.
# Never merge this file by hand: regenerate it after the merge.
# Edit a fixture only so that it still parses with the same meaning."#;

/// The sample rate of the mouth flows [Hz].
const RATE: f64 = 48_000.0;

struct Case {
    name: &'static str,
    fixture: &'static str,
    throttle: f64,
    rpm: f64,
    samples: usize,
    /// The crank turns itself, against a torque [N m].
    free: Option<f64>,
}

/// Four cycles at 4000 rev/min with the throttle open.
const fn pulling(name: &'static str, fixture: &'static str) -> Case {
    Case {
        name,
        fixture,
        throttle: 1.0,
        rpm: 4000.0,
        samples: 5760,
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
        samples: 11_520,
        free: None,
    },
    Case {
        name: "closed",
        fixture: "ls7_big_cam",
        throttle: 0.0,
        rpm: 900.0,
        samples: 12_800,
        free: None,
    },
    Case {
        name: "free",
        fixture: "bmw_s65",
        throttle: 0.0,
        rpm: 900.0,
        samples: 12_800,
        free: Some(40.0),
    },
];

/// Case and channel to value.
type Values = BTreeMap<(String, String), f64>;

/// The value of each channel of `case`.
fn solve(case: &Case) -> Vec<(String, f64)> {
    let path = format!("tests/fixtures/solver/{}.toml", case.fixture);
    let preset = EnginePreset::from_file(&path).unwrap_or_else(|why| panic!("{path}: {why}"));
    let mut block = preset.block(Environment::default());
    block.throttle = case.throttle;
    for _ in 0..240 {
        block.update(1.0 / 240.0, case.rpm);
    }
    if case.name == "cam_high" {
        let on_high = block.switching.map(|s| s.on_high);
        assert_eq!(on_high, Some([true; 2]), "cam_high is on its low lobes");
    }
    let grid = Grid {
        cell_length: 0.08,
        cfl: 0.8,
    };
    let mut engine =
        GasEngine::new(&block, RATE, grid).unwrap_or_else(|why| panic!("{}: {why}", case.name));
    engine.set_noise(true);
    engine.set_scatter(true);
    engine.set_rpm(case.rpm);
    if let Some(torque) = case.free {
        engine.set_free(preset.inertia);
        engine.set_resisting_torque(torque);
    }

    let (intakes, exhausts) = engine.mouths();
    let mut channels = Vec::new();
    for i in 0..intakes {
        channels.push(format!("intake{i}.volume_flow"));
    }
    for i in 0..exhausts {
        channels.push(format!("exhaust{i}.volume_flow"));
    }
    for i in 0..engine.cylinder_pressures().len() {
        channels.push(format!("cylinder{i}.pressure"));
    }
    for i in 0..engine.wall_pressures().len() {
        channels.push(format!("wall{i}.pressure"));
    }

    let mut squares = vec![0.0; channels.len()];
    let mut intake = vec![0.0; intakes];
    let mut exhaust = vec![0.0; exhausts];
    let mut sample = Vec::with_capacity(channels.len());
    for k in 0..case.samples {
        engine
            .next_sample(&mut intake, &mut exhaust)
            .unwrap_or_else(|why| panic!("{} at sample {k}: {why}", case.name));
        sample.clear();
        sample.extend((0..intakes).map(|i| engine.intake_mouth(i).volume_flow));
        sample.extend((0..exhausts).map(|i| engine.exhaust_mouth(i).volume_flow));
        sample.extend_from_slice(engine.cylinder_pressures());
        sample.extend_from_slice(engine.wall_pressures());
        assert_eq!(sample.len(), squares.len());
        for (sum, x) in squares.iter_mut().zip(&sample) {
            *sum += x * x;
        }
    }
    if case.name == "knock" {
        let knocks: u64 = engine.cylinders().iter().map(|c| c.knocks()).sum();
        assert!(knocks > 0, "the knock case no longer knocks");
    }

    let mut values: Vec<(String, f64)> = channels
        .into_iter()
        .zip(squares)
        .map(|(channel, sum)| (channel, (sum / case.samples as f64).sqrt()))
        .collect();
    values.push(("rpm".to_owned(), engine.rpm()));
    for (channel, value) in &values {
        assert!(value.is_finite(), "{} {channel}: {value}", case.name);
    }
    values
}

/// Every case, each on a thread of its own, in the order of [`CASES`].
fn solve_all() -> Vec<(&'static str, Vec<(String, f64)>)> {
    std::thread::scope(|scope| {
        let running: Vec<_> = CASES
            .iter()
            .map(|case| (case.name, scope.spawn(move || solve(case))))
            .collect();
        running
            .into_iter()
            .map(|(name, thread)| match thread.join() {
                Ok(values) => (name, values),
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
    let new: Values = solve_all()
        .into_iter()
        .flat_map(|(case, values)| {
            values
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
    for (case, values) in solve_all() {
        for (channel, value) in values {
            text += &format!("{case} {channel} {value:.9e}\n");
        }
    }
    println!("{text}-----END FINGERPRINT-----");
}
