use super::*;
use crate::physics::gas_duct::Gas;
use crate::physics::pipework::build::build;

#[test]
fn export_and_validate_all_catalogue_toml_files() {
    let presets = [
        ("inline_4.toml", EnginePreset::inline_four()),
        ("cross_plane_v8.toml", EnginePreset::cross_plane_v8()),
        (
            "big_cam_chopping_v8.toml",
            EnginePreset::big_cam_chopping_v8(),
        ),
        ("flat_plane_v8.toml", EnginePreset::flat_plane_v8()),
        ("v10.toml", EnginePreset::v10()),
        ("v12.toml", EnginePreset::v12()),
        ("2_rotor_wankel.toml", EnginePreset::two_rotor_wankel()),
        ("turbo_inline_4.toml", EnginePreset::turbo_inline_four()),
        ("twin_turbo_v8.toml", EnginePreset::twin_turbo_v8()),
        ("turbo_inline_6.toml", EnginePreset::turbo_inline_six()),
        ("turbodiesel_i4.toml", EnginePreset::turbo_diesel_four()),
        ("big_single.toml", EnginePreset::big_single()),
        ("gt3_cup_992.toml", EnginePreset::gt3_cup_992()),
        ("gt3_cup_997.toml", EnginePreset::gt3_cup_997()),
        ("amg_gt3.toml", EnginePreset::amg_gt3()),
        ("ferrari_458_gt3.toml", EnginePreset::ferrari_458_gt3()),
        ("r8_lms_gt3.toml", EnginePreset::r8_lms_gt3()),
    ];

    // Not `engines/` itself: a test leaves the shipped files as they are.
    let folder = std::env::temp_dir().join(format!("engine-sim-export-{}", std::process::id()));
    std::fs::create_dir_all(&folder).expect("failed to make a folder to export into");
    for (name, preset) in &presets {
        let path = folder.join(name);
        preset
            .to_file(&path)
            .expect("failed to write preset to file");
        let loaded = EnginePreset::from_file(&path).expect("failed to read preset from file");
        assert_eq!(loaded.name, preset.name);
        assert_eq!(loaded.firing.len(), preset.firing.len());
        assert_eq!(loaded.redline, preset.redline);
    }
    std::fs::remove_dir_all(&folder).expect("failed to remove the export folder");
}

#[test]
fn engine_config_roundtrip_all_catalogue_presets() {
    for preset in EnginePreset::catalogue() {
        let toml_str = preset.to_toml().expect("failed to serialize preset");
        let restored = EnginePreset::from_toml(&toml_str).expect("failed to deserialize preset");

        assert_eq!(restored.name, preset.name);
        assert_eq!(restored.firing.len(), preset.firing.len());
        assert_eq!(restored.redline, preset.redline);
        assert!((restored.float_rpm - preset.float_rpm).abs() < 1e-6);
        assert_eq!(restored.limiter_mode, preset.limiter_mode);
        assert_eq!(restored.limiter_cut, preset.limiter_cut);
        assert!(
            (restored.model.geometry.displacement() - preset.model.geometry.displacement()).abs()
                < 1e-9
        );
    }
}

#[test]
fn engine_config_float_rpm_override_roundtrips() {
    let mut preset = EnginePreset::inline_four();
    preset.float_rpm = 8_200.0;
    let toml_str = preset.to_toml().expect("failed to serialize preset");
    assert!(toml_str.contains("float_rpm = 8200.0"));
    let restored = EnginePreset::from_toml(&toml_str).expect("failed to deserialize preset");
    assert_eq!(restored.float_rpm, 8_200.0);
}

#[test]
fn engine_config_open_headers_mode_override() {
    let preset = EnginePreset::inline_four();
    let mut config = EngineConfig::from_preset(&preset);
    config.exhaust.mode = Some("open_headers".to_string());

    let built = config.to_preset();
    assert!(built.exhaust.is_open_headers());
    assert!(built.exhaust.silencers.is_empty());
    // The inline-four has no cutout fitted, and the open-headers
    // conversion leaves fitment untouched rather than forcing it on.
    assert!(!built.exhaust.cutout_fitted);
}

/// An X-pipe's window survives the round trip, and a file that names none saves
/// none.
#[test]
fn an_x_pipe_window_round_trips_and_may_be_left_out() {
    let mut preset = EnginePreset::cross_plane_v8();
    for window in [None, Some(2.5e-3)] {
        preset.exhaust.crossover = Crossover::XPipe {
            position: 0.4,
            window_area: window,
            after_silencers: 0,
        };
        let file = preset.to_toml().unwrap();
        assert_eq!(file.contains("window_area"), window.is_some(), "{file}");
        let loaded = EnginePreset::from_toml(&file).unwrap();
        assert_eq!(loaded.exhaust.crossover, preset.exhaust.crossover);
    }
}

/// A crossover behind the first silencers says so in its file, and one that the
/// list cannot hold is refused.
#[test]
fn a_crossover_behind_silencers_round_trips_or_is_refused() {
    let mut preset = EnginePreset::cross_plane_v8();
    let tube = MufflerTube {
        length: 0.25,
        diameter: 0.05,
        packing_thickness: 0.0,
    };
    preset.exhaust.silencers = vec![
        Silencer::Straight,
        Silencer::SharedMuffler(Muffler {
            volume: 0.035,
            length: 0.5,
            inlet: tube,
            outlets: 2,
            outlet: tube,
        }),
    ];
    for (behind, refusal) in [(1, None), (2, Some("SharedMuffler")), (3, Some("has 2"))] {
        preset.exhaust.crossover = Crossover::XPipe {
            position: 0.4,
            window_area: None,
            after_silencers: behind,
        };
        let loaded = EnginePreset::from_toml(&preset.to_toml().unwrap());
        match refusal {
            None => assert_eq!(loaded.unwrap().exhaust.crossover, preset.exhaust.crossover),
            Some(why) => {
                let error = loaded.unwrap_err().to_string();
                assert!(error.contains(why), "{error}");
            }
        }
    }
}

/// A filter box and its tube are kept by an engine file, and one without the
/// other is refused.
#[test]
fn a_filter_box_and_tube_round_trip_and_go_together() {
    let mut preset = EnginePreset::flat_plane_v8();
    let section = |length, diameter| {
        Some(crate::physics::plumbing::PipeSection::from_diameter(
            length, diameter, 300.0,
        ))
    };
    preset.intake.filter_box = section(0.30, 0.206);
    preset.intake.tube = section(0.35, 0.090);
    let loaded = EnginePreset::from_toml(&preset.to_toml().unwrap()).unwrap();
    for (found, expected) in [
        (loaded.intake.filter_box, preset.intake.filter_box),
        (loaded.intake.tube, preset.intake.tube),
    ] {
        let (found, expected) = (found.unwrap(), expected.unwrap());
        assert!((found.length - expected.length).abs() < 1e-12);
        assert!((found.diameter() - expected.diameter()).abs() < 1e-12);
    }
    for tube in [true, false] {
        let mut half = preset.clone();
        if tube {
            half.intake.filter_box = None;
        } else {
            half.intake.tube = None;
        }
        let error = EnginePreset::from_toml(&half.to_toml().unwrap()).unwrap_err();
        assert!(error.to_string().contains("go together"), "{error}");
    }
}

/// A pipe in sections keeps them through its file, and a bad one is refused by
/// the pipe's and the section's name.
#[test]
fn a_pipe_in_sections_round_trips_or_is_refused() {
    let mut preset = EnginePreset::cross_plane_v8();
    let sections = vec![
        Section::Straight {
            length: 0.2,
            diameter: 0.044,
        },
        Section::Bend {
            diameter: 0.044,
            radius: 0.08,
            angle_deg: 60.0,
            plane_deg: Some(90.0),
        },
        Section::Cone {
            length: 0.1,
            inlet: 0.044,
            outlet: 0.050,
        },
    ];
    preset.exhaust.primaries[2] = PipeSection::from_sections(sections, 850.0).unwrap();
    let file = preset.to_toml().unwrap();
    let loaded = EnginePreset::from_toml(&file).unwrap();
    assert_eq!(loaded.exhaust.primaries, preset.exhaust.primaries);

    for (from, to, words) in [
        (
            "radius = 0.08",
            "radius = 0.01",
            ["exhaust.primaries[3]", "section 2"],
        ),
        (
            "diameter_in = 0.044",
            "diameter_in = 0.046",
            ["exhaust.primaries[3]", "section 3"],
        ),
    ] {
        assert!(file.contains(from), "{file}");
        let error = EnginePreset::from_toml(&file.replace(from, to)).unwrap_err();
        for word in words {
            assert!(error.to_string().contains(word), "{error}");
        }
    }
}

#[test]
fn a_run_between_silencers_round_trips_or_is_refused() {
    let mut preset = EnginePreset::cross_plane_v8();
    let section = Section::Straight {
        length: 0.6,
        diameter: 0.063,
    };
    let run = Silencer::Pipe(PipeSection::from_sections(vec![section], 600.0).unwrap());
    preset.exhaust.silencers = vec![run];
    preset.exhaust.tailpipe.wall_temperature = 600.0;
    let file = preset.to_toml().unwrap();
    let loaded = EnginePreset::from_toml(&file).unwrap();
    assert_eq!(loaded.exhaust.silencers, preset.exhaust.silencers);
    let error =
        EnginePreset::from_toml(&file.replace("length = 0.6", "length = -0.6")).unwrap_err();
    let words = ["exhaust.silencers[1]", "section 1"];
    assert!(
        words.iter().all(|w| error.to_string().contains(w)),
        "{error}"
    );
}

/// The inline four's file with `change` made to it, as text.
fn altered(change: impl FnOnce(&mut EngineConfig)) -> String {
    let mut config = EngineConfig::from_preset(&EnginePreset::inline_four());
    change(&mut config);
    toml::to_string(&config).expect("failed to serialize config")
}

/// Why the file was refused.
fn refusal(toml: &str) -> String {
    match EnginePreset::from_toml(toml) {
        Ok(_) => panic!("loaded"),
        Err(why) => why.to_string(),
    }
}

#[test]
fn an_empty_firing_sequence_is_refused() {
    let why = refusal(&altered(|c| c.firing.sequence.clear()));
    assert!(why.contains("firing.sequence is empty"), "{why}");
}

#[test]
fn a_value_no_pipe_can_have_is_refused_by_part() {
    let catalyst = |cells_per_square_inch, open_area_ratio| SilencerConfig::Catalyst {
        length: 0.1,
        diameter: 0.1,
        cells_per_square_inch,
        open_area_ratio,
        wall_thickness: None,
        wall_material: None,
    };
    let cases: [(&str, String, [&str; 2]); 7] = [
        (
            "a runner with no bore",
            altered(|c| c.intake.runners[1].diameter = Some(0.0)),
            ["intake.runners[2]", "diameter"],
        ),
        (
            "no cells",
            altered(|c| c.exhaust.silencers = vec![catalyst(0.0, 0.8)]),
            ["exhaust catalyst", "channel diameter"],
        ),
        (
            "no open area",
            altered(|c| c.exhaust.silencers = vec![catalyst(400.0, 0.0)]),
            ["exhaust.silencers[1]", "open_area_ratio"],
        ),
        (
            "less than no open area",
            altered(|c| {
                c.exhaust.silencers = vec![SilencerConfig::Straight, catalyst(400.0, -0.5)]
            }),
            ["exhaust.silencers[2]", "open_area_ratio"],
        ),
        (
            "more open than the face",
            altered(|c| {
                c.exhaust.silencers = vec![SilencerConfig::Straight, catalyst(400.0, 85.0)]
            }),
            ["exhaust.silencers[2]", "open_area_ratio"],
        ),
        (
            "a header at 0 K",
            altered(|c| c.exhaust.primaries[0].temperature = 0.0),
            ["exhaust.primaries", "wall temperature"],
        ),
        (
            "no throttle bore",
            altered(|c| c.intake.throttle = ThrottleConfig::IndividualBodies { bore: 0.0 }),
            ["intake restriction", "area"],
        ),
    ];
    for (name, toml, wanted) in cases {
        let why = refusal(&toml);
        for word in wanted {
            assert!(why.contains(word), "{name}: {why}");
        }
    }
}

#[test]
fn every_shipped_preset_builds_its_pipes() {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/engines");
    let mut files = 0;
    for entry in std::fs::read_dir(folder).expect("the engines folder") {
        let path = entry.expect("an entry").path();
        if path.extension().is_none_or(|x| x != "toml") {
            continue;
        }
        files += 1;
        let file = path.display();
        let preset = EnginePreset::from_file(&path).unwrap_or_else(|why| panic!("{file}: {why}"));
        let block = preset.block(Environment::default());
        let cylinders = block.firing.len();
        let banks: Vec<usize> = block
            .firing
            .cylinders
            .iter()
            .map(|c| c.bank.into())
            .collect();
        let gas = Gas::from(block.model.gas.mixture);
        let ambient = Ambient {
            pressure: block.environment.pressure,
            temperature: block.environment.temperature,
        };
        let grid = Grid::default();
        for open in [false, true] {
            let positions = block.firing.positions();
            let (layout, table) =
                gas_exhaust::layout::layout(&block.exhaust, &banks, &positions, grid, open);
            let built = build(&layout, cylinders, gas, ambient, grid)
                .unwrap_or_else(|why| panic!("{file}: exhaust: {why}"));
            gas_exhaust::layout::ducts(built, &table);
        }
        let (layout, table) = gas_intake::layout::layout(
            &block.intake_system,
            &block.firing,
            block.bore_spacing,
            ambient,
            grid,
            !block.forced_induction.is_empty(),
        );
        let built = build(&layout, cylinders, gas, ambient, grid)
            .unwrap_or_else(|why| panic!("{file}: intake: {why}"));
        gas_intake::layout::ducts(built, &table);
    }
    assert!(files >= 18, "only {files} engine files");
}

/// Four 44 mm primaries are 4 * pi * 0.022^2 = 6.1e-3 m^2 where the collector
/// starts, and a 1e-9 m outlet is 7.9e-19 m^2: 1.3e-16 of that, under the
/// rounding of the taper's face areas (2 * 2.2e-16).
#[test]
fn a_collector_outlet_that_closes_the_taper_is_refused() {
    let file = std::fs::read_to_string("engines/bmw_s65.toml").unwrap();
    assert!(file.contains("outlet_diameter = 0.063"));
    let file = file.replacen("outlet_diameter = 0.063", "outlet_diameter = 1e-9", 1);
    let why = EnginePreset::from_toml(&file).unwrap_err().to_string();
    assert!(why.contains("exhaust.collector.outlet_diameter"), "{why}");
}
