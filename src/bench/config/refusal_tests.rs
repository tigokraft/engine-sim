//! Where a refused file is refused: the exact path for each refusal.

use super::*;

const S65: &str = include_str!("../../../app/tests/fixtures/bmw_s65.toml");
const TURBO: &str = include_str!("../../../app/tests/fixtures/turbo_inline_4.toml");

/// `file` with `change` made to it.
fn altered(file: &str, change: impl FnOnce(&mut EngineConfig)) -> String {
    let mut config: EngineConfig = toml::from_str(file).expect("a shipped engine");
    change(&mut config);
    toml::to_string(&config).expect("it serializes")
}

/// `file` with its first `from` replaced, which must be there.
fn edited(file: &str, from: &str, to: &str) -> String {
    assert!(file.contains(from), "{from:?} is not in the file");
    file.replacen(from, to, 1)
}

/// Where `file` is refused. `from_toml` must say the same words.
fn refused_at(file: &str) -> String {
    let checked = EnginePreset::from_toml_checked(file).expect_err("it loaded");
    let plain = EnginePreset::from_toml(file).expect_err("it loaded");
    assert!(
        plain.to_string().contains(&checked.message) || checked.message == plain.to_string(),
        "{plain} against {checked}"
    );
    match &checked.path {
        Some(path) => path.to_string(),
        None => panic!("no path for: {checked}"),
    }
}

fn silencers(third: SilencerConfig) -> Vec<SilencerConfig> {
    vec![SilencerConfig::Straight, SilencerConfig::Straight, third]
}

fn catalyst(open_area_ratio: f64, wall_material: Option<&str>) -> SilencerConfig {
    SilencerConfig::Catalyst {
        length: 0.1,
        diameter: 0.1,
        cells_per_square_inch: 400.0,
        open_area_ratio,
        wall_thickness: None,
        wall_material: wall_material.map(str::to_string),
    }
}

#[test]
#[ignore = "piece: errors-sim"]
fn a_pipe_refusal_names_that_pipe_counted_from_zero() {
    let fourth = altered(S65, |c| {
        c.exhaust.primaries[3].sections[0] = SectionConfig::Straight {
            length: -1.0,
            diameter: 0.044,
        };
    });
    assert_eq!(refused_at(&fourth), "exhaust.primaries[3]");

    let tail = altered(S65, |c| {
        c.exhaust.tailpipe.sections.clear();
        c.exhaust.tailpipe.length = Some(-1.0);
        c.exhaust.tailpipe.diameter = Some(0.06);
    });
    assert_eq!(refused_at(&tail), "exhaust.tailpipe");

    let runner = altered(S65, |c| c.intake.runners[2].length = None);
    assert_eq!(refused_at(&runner), "intake.runners[2]");

    let airbox = altered(S65, |c| {
        c.intake.airbox.as_mut().expect("an airbox").diameter = Some(-0.2);
    });
    assert_eq!(refused_at(&airbox), "intake.airbox");
}

#[test]
#[ignore = "piece: errors-sim"]
fn a_silencer_refusal_names_the_third_of_three_that_differ() {
    let shut = altered(S65, |c| {
        c.exhaust.crossover = CrossoverConfig::None;
        c.exhaust.silencers = silencers(catalyst(1.5, None));
    });
    assert_eq!(refused_at(&shut), "exhaust.silencers[2].open_area_ratio");

    let metal = altered(S65, |c| {
        c.exhaust.crossover = CrossoverConfig::None;
        c.exhaust.silencers = silencers(catalyst(0.8, Some("no_such_metal")));
    });
    assert_eq!(refused_at(&metal), "exhaust.silencers[2]");
}

#[test]
#[ignore = "piece: errors-sim"]
fn a_refusal_between_parts_names_the_table_or_key() {
    let collector = altered(S65, |c| {
        c.exhaust.collector.wall_material = Some("no_such_metal".to_string());
    });
    assert_eq!(refused_at(&collector), "exhaust.collector");

    let behind = altered(S65, |c| {
        c.exhaust.crossover = CrossoverConfig::XPipe {
            position: 0.06,
            window_area: None,
            after_silencers: 99,
        };
    });
    assert_eq!(refused_at(&behind), "exhaust.crossover.after_silencers");

    let half = altered(S65, |c| c.intake.tube = None);
    assert_eq!(refused_at(&half), "intake");

    let still = altered(S65, |c| c.firing.sequence.clear());
    assert_eq!(refused_at(&still), "firing.sequence");

    // 1 nm is narrower than the collector's taper can reach.
    let closed = edited(S65, "outlet_diameter = 0.063", "outlet_diameter = 1e-9");
    assert_eq!(refused_at(&closed), "exhaust.collector.outlet_diameter");
}

#[test]
#[ignore = "piece: errors-sim"]
fn a_cam_refusal_names_the_cam_table() {
    let falling = edited(S65, "rpm = [1000, 2000", "rpm = [2000, 1000");
    assert_eq!(refused_at(&falling), "cylinder.cam_phasing");

    // The S65's intake opens at 707 and lasts 256: centre 115. At 500 the
    // centre is -92, outside 72 to 130.
    let outside = edited(S65, "intake_open_deg = 707.0", "intake_open_deg = 500.0");
    assert_eq!(refused_at(&outside), "cylinder.cam_phasing");

    let switch = format!(
        "{S65}\n[cylinder.cam_switch]\nengage_rpm = 5000.0\nrelease_rpm = 6000.0\n\
         [cylinder.cam_switch.intake_high]\nopen_deg = 700.0\nduration_deg = 280.0\nlift = 0.012\n"
    );
    assert_eq!(refused_at(&switch), "cylinder.cam_switch");
}

#[test]
#[ignore = "piece: errors-sim"]
fn an_unknown_turbo_word_is_refused_and_not_a_panic() {
    for (from, to, path) in [
        (
            "frame = \"Small\"",
            "frame = \"Huge\"",
            "induction.hardware.frame",
        ),
        (
            "bearing = \"BallBearing\"",
            "bearing = \"Magic\"",
            "induction.hardware.bearing",
        ),
        (
            "fitment = \"Internal\"",
            "fitment = \"Sideways\"",
            "induction.hardware.wastegate.fitment",
        ),
        (
            "fitment = \"Atmospheric\"",
            "fitment = \"Elsewhere\"",
            "induction.hardware.blow_off.fitment",
        ),
    ] {
        assert_eq!(refused_at(&edited(TURBO, from, to)), path);
    }
}
