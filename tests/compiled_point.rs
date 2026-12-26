//! A compiled file is played through the offline renderer, and refused where
//! it is not of the engine asked for.

use std::path::{Path, PathBuf};

use rust_engine_sim::analysis::render::{read_compiled, RenderPlan};
use rust_engine_sim::analysis::script::{RenderScript, Segment};
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::compiled::format::{encode, FormatError, Settings};
use rust_engine_sim::compiled::key::key;
use rust_engine_sim::compiled::record::{compile, write_atomic};
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::pipework::build::Grid;

fn s65() -> EnginePreset {
    EnginePreset::from_file("engines/bmw_s65.toml").unwrap()
}

/// A file of `preset` at the coarsest solve there is, written to `path`.
fn compile_to(preset: &EnginePreset, path: &Path) {
    let environment = Environment::default();
    let settings = Settings {
        cell_length: 0.08,
        cfl: Grid::default().cfl,
        settle_cycles: 0,
        min_cycles: 1,
        seconds: 0.0,
    };
    let file = compile(preset, environment, &settings, 4_100.0, 1.0, |_| {}).unwrap();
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
