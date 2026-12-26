//! The compile settings and the recorder of compiled engines.

use rust_engine_sim::compiled::settings::{presets, Settings, SettingsError};

const PRESET_FILE: &str = include_str!("../compile.toml");

#[test]
fn a_loop_lasts_its_seconds_and_at_least_its_cycles() {
    let settings = Settings {
        cell_length: 0.01,
        cfl: 0.8,
        settle_cycles: 20,
        min_cycles: 64,
        seconds: 2.0,
    };
    assert_eq!(settings.cycles(1000.0), 64);
    assert_eq!(settings.cycles(4100.0), 69);
    assert_eq!(settings.cycles(8400.0), 140);
}

#[test]
fn the_presets_load_and_a_wrong_file_is_refused() {
    let all = presets(PRESET_FILE).unwrap();
    let cells: Vec<_> = all
        .iter()
        .map(|(name, s)| (name.as_str(), s.cell_length))
        .collect();
    assert_eq!(
        cells,
        [
            ("draft", 0.020),
            ("high", 0.005),
            ("reference", 0.0025),
            ("standard", 0.010),
        ]
    );
    for s in all.values() {
        assert_eq!(
            (s.cfl, s.settle_cycles, s.min_cycles, s.seconds),
            (0.8, 20, 64, 2.0)
        );
    }

    let good = "[draft]\ncell_length = 0.02\ncfl = 0.8\nsettle_cycles = 20\n\
                min_cycles = 64\nseconds = 2.0\n";
    assert!(presets(good).is_ok());
    let refused = |from: &str, to: &str| presets(&good.replace(from, to)).unwrap_err();
    assert!(matches!(
        refused("cfl = 0.8", "cfl = 0.8\ncells = 3"),
        SettingsError::Toml(_)
    ));
    assert!(matches!(refused("cfl = 0.8\n", ""), SettingsError::Toml(_)));
    assert!(matches!(
        refused("[draft]", "[quick]"),
        SettingsError::Preset(_)
    ));
    for (from, to) in [
        ("cell_length = 0.02", "cell_length = 0.0"),
        ("cell_length = 0.02", "cell_length = -0.02"),
        ("cell_length = 0.02", "cell_length = inf"),
        ("cfl = 0.8", "cfl = 0.0"),
        ("cfl = 0.8", "cfl = 1.1"),
        ("cfl = 0.8", "cfl = nan"),
        ("min_cycles = 64", "min_cycles = 0"),
        ("seconds = 2.0", "seconds = -1.0"),
        ("seconds = 2.0", "seconds = nan"),
    ] {
        assert!(
            matches!(refused(from, to), SettingsError::Value(_)),
            "{to} was not refused"
        );
    }
    assert!(matches!(
        refused("settle_cycles = 20", "settle_cycles = -1"),
        SettingsError::Toml(_)
    ));
}
