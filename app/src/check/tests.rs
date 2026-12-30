use super::*;

const S65: &str = include_str!("../../tests/fixtures/bmw_s65.toml");
const FIXTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../tests/fixtures/solver");

/// A solver fixture's text. It names its metals by path from the repository's
/// folder, which is not where these tests run.
fn fixture(file: impl AsRef<std::path::Path>) -> String {
    let text = std::fs::read_to_string(std::path::Path::new(FIXTURES).join(file)).expect("a file");
    text.replace("tests/fixtures/solver", FIXTURES)
}

fn edited(from: &str, to: &str) -> String {
    changed(S65, &[(from, to)])
}

/// `text` with the first of each of the pairs' lines changed.
fn changed(text: &str, pairs: &[(&str, &str)]) -> String {
    let mut text = text.to_string();
    for (from, to) in pairs {
        assert!(text.contains(from), "{from:?} is not in the file");
        text = text.replacen(from, to, 1);
    }
    text
}

/// The paths of the problems, written out, sorted.
fn paths(problems: &[Problem]) -> Vec<String> {
    let mut paths: Vec<_> = problems
        .iter()
        .map(|p| p.path.as_ref().map_or(String::new(), Path::to_string))
        .collect();
    paths.sort();
    paths
}

/// Where `text` is wrong. No engine comes with a problem.
fn wrong_at(text: &str) -> Vec<String> {
    let report = check(text);
    assert!(report.engine.is_none(), "it passed");
    paths(&report.problems)
}

#[test]
fn every_shipped_engine_passes_with_nothing_to_say() {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../engines");
    let mut seen = 0;
    for entry in std::fs::read_dir(folder).expect("the engines") {
        let path = entry.expect("an entry").path();
        let report = check(&std::fs::read_to_string(&path).expect("a file"));
        assert_eq!(report.problems, [], "{}", path.display());
        assert_eq!(report.warnings, [], "{}", path.display());
        assert!(report.engine.is_some());
        seen += 1;
    }
    assert!(seen >= 20, "{seen}");
}

#[test]
fn a_value_out_of_range_is_refused_on_its_field() {
    let negative = edited("bore = 0.092", "bore = -0.09");
    assert_eq!(wrong_at(&negative), ["cylinder.bore"]);
    // 1e9 m of pipe would be 5e10 cells of 20 mm.
    let endless = edited("length = 0.06", "length = 1e9");
    assert_eq!(
        wrong_at(&endless),
        ["exhaust.primaries[0].sections[0].length"]
    );
}

#[test]
fn every_wrong_key_is_reported_at_once_each_at_its_own_path() {
    let two = edited("bore = 0.092", "bore = -0.09").replacen("mass = 202.0", "", 1);
    assert_eq!(wrong_at(&two), ["block.mass", "cylinder.bore"]);
}

#[test]
fn a_wrong_type_or_missing_key_in_a_tagged_table_is_found_at_the_key() {
    let word = edited("spark_angle_deg = 338.0", "spark_angle_deg = \"early\"");
    assert_eq!(wrong_at(&word), ["combustion.spark_angle_deg"]);
    let nested = edited("diameter = 0.044", "diameter = true");
    assert_eq!(
        wrong_at(&nested),
        ["exhaust.primaries[0].sections[0].diameter"]
    );
    let missing = edited("duration_deg = 50.0      # [est]", "");
    assert_eq!(wrong_at(&missing), ["combustion.duration_deg"]);
    let choice = edited("type = \"Spark\"", "type = \"Sparkly\"");
    assert_eq!(wrong_at(&choice), ["combustion.type"]);
}

#[test]
fn a_key_the_simulator_never_reads_warns_and_still_runs() {
    let report = check(&edited("[cylinder]\n", "[cylinder]\nboar = 1\n"));
    assert_eq!(report.problems, []);
    assert_eq!(paths(&report.warnings), ["cylinder.boar"]);
    assert!(report.engine.is_some());
}

#[test]
fn a_refusal_between_parts_keeps_the_simulators_path() {
    // Only the simulator counts the silencers the link is to come after.
    let behind = edited("after_silencers = 2", "after_silencers = 99");
    assert_eq!(wrong_at(&behind), ["exhaust.crossover.after_silencers"]);
}

/// The S65 with `to` for its combustion type: its report.
fn combustion_type(to: &str) -> Report {
    check(&edited("type = \"Spark\"", to))
}

#[test]
fn an_unknown_type_is_the_only_fault_of_its_table() {
    let report = combustion_type("type = \"Sparkly\"");
    assert_eq!(paths(&report.problems), ["combustion.type"]);
    assert_eq!(report.warnings, []);
}

#[test]
fn a_key_of_no_variant_still_warns_beside_an_unknown_type() {
    let report = combustion_type("type = \"Sparkly\"\nzzz = 1");
    assert_eq!(paths(&report.problems), ["combustion.type"]);
    assert_eq!(paths(&report.warnings), ["combustion.zzz"]);
}

#[test]
fn a_missing_type_keeps_quiet_about_the_keys_of_its_variants() {
    let report = combustion_type("zzz = 1");
    assert_eq!(paths(&report.problems), ["combustion.type"]);
    assert_eq!(paths(&report.warnings), ["combustion.zzz"]);
}

#[test]
fn another_variants_key_warns_where_the_type_is_right() {
    let report = combustion_type("type = \"Spark\"\ntrailing_share = 0.3");
    assert_eq!(report.problems, []);
    assert!(report.engine.is_some());
    assert_eq!(paths(&report.warnings), ["combustion.trailing_share"]);
}

/// Whether `range` takes `x`.
fn takes(range: Range, x: f64) -> bool {
    let mut found = Found::default();
    found.number(&Path::root().key("x"), x, range);
    found.problems.is_empty()
}

#[test]
fn a_range_between_two_values_takes_both_and_nothing_outside() {
    let range = Range::Between(2.0, 5.0);
    for x in [2.0, 3.5, 5.0] {
        assert!(takes(range, x), "{x}");
    }
    for x in [1.999, 5.001, f64::NAN, f64::INFINITY] {
        assert!(!takes(range, x), "{x}");
    }
}

/// The S65 with another bore and stroke, and one valve of each kind.
fn engine_of(bore: f64, stroke: f64, valve: f64) -> String {
    changed(
        S65,
        &[
            ("bore = 0.092", &format!("bore = {bore}")),
            ("stroke = 0.0752", &format!("stroke = {stroke}")),
            (
                "intake_diameter = 0.035",
                &format!("intake_diameter = {valve}"),
            ),
            ("intake_valves = 2", "intake_valves = 1"),
            (
                "exhaust_diameter = 0.030",
                &format!("exhaust_diameter = {valve}"),
            ),
            ("exhaust_valves = 2", "exhaust_valves = 1"),
        ],
    )
}

/// Ranges drawn round car engines alone would refuse one of these.
#[test]
fn a_model_engine_and_a_ship_diesel_pass() {
    for (bore, stroke, valve) in [(0.006, 0.0057, 0.002), (0.96, 3.5, 0.4)] {
        let report = check(&engine_of(bore, stroke, valve));
        assert_eq!(report.problems, [], "bore {bore}");
        assert!(report.engine.is_some());
    }
}

/// Every one of these once hung or killed the simulator.
#[test]
fn a_value_that_would_hang_the_simulator_is_refused_at_its_own_key() {
    let silencers = &fixture("silencers.toml");
    for (text, from, to, key) in [
        (S65, "bore = 0.092", "bore = 1e6", "cylinder.bore"),
        (S65, "bore = 0.092", "bore = 1e-6", "cylinder.bore"),
        (
            silencers,
            "length = 1.2\n",
            "length = 1.2e-6\n",
            "exhaust.tailpipe.length",
        ),
        (
            S65,
            "temperature = 880.0",
            "temperature = 9e8",
            "exhaust.primaries[0].temperature",
        ),
        (
            S65,
            "window_area = 0.0031172453",
            "window_area = 99.9",
            "exhaust.crossover.window_area",
        ),
        (
            silencers,
            "neck_diameter = 0.035",
            "neck_diameter = 99.9",
            "exhaust.silencers[1].neck_diameter",
        ),
        (
            silencers,
            "packing_thickness = 0.04",
            "packing_thickness = 1e4",
            "exhaust.silencers[4].packing_thickness",
        ),
        (S65, "banks = [0,", "banks = [4,", "firing.banks[0]"),
        (
            S65,
            "angle_deg = 45.0",
            "angle_deg = 181.0",
            "exhaust.primaries[0].sections[1].angle_deg",
        ),
        (
            S65,
            "angle_deg = 45.0",
            "angle_deg = -1.0",
            "exhaust.primaries[0].sections[1].angle_deg",
        ),
    ] {
        let report = check(&changed(text, &[(from, to)]));
        assert_eq!(paths(&report.problems), [key], "{to}");
        // The table's words, not the simulator's: it was never asked.
        let message = &report.problems[0].message;
        assert!(
            message.contains("as written in the file"),
            "{to}: {message}"
        );
    }
}

#[test]
fn a_wall_as_thick_as_the_simulator_refuses_is_refused_at_its_key() {
    let wall = |t| {
        check(&edited(
            "wall_thickness = 0.0012",
            &format!("wall_thickness = {t}"),
        ))
    };
    assert_eq!(wall(0.049).problems, []);
    assert_eq!(
        paths(&wall(0.05).problems),
        ["exhaust.primaries[0].wall_thickness"]
    );
}

#[test]
fn packing_may_be_absent_and_as_deep_as_half_a_metre() {
    let silencers = fixture("silencers.toml");
    let packed = |t| {
        let line = format!("packing_thickness = {t}");
        check(&changed(&silencers, &[("packing_thickness = 0.04", &line)])).problems
    };
    assert_eq!(packed(0.0), []);
    assert_eq!(packed(0.5), []);
    assert_eq!(
        paths(&packed(0.501)),
        ["exhaust.silencers[4].packing_thickness"]
    );
}

#[test]
fn the_solvers_fixtures_pass() {
    let mut seen = 0;
    for entry in std::fs::read_dir(FIXTURES).expect("the fixtures") {
        let path = entry.expect("an entry").path();
        if path.extension().is_some_and(|end| end == "toml") {
            let report = check(&fixture(&path));
            assert_eq!(report.problems, [], "{}", path.display());
            seen += 1;
        }
    }
    assert!(seen >= 9, "{seen}");
}

/// Two valves of 35 mm need a bore of 49.5 mm. Comparing one valve, or the
/// diameters' sum, would put the edge at 35 or 70.
#[test]
fn valves_that_do_not_fit_in_the_bore_are_refused_at_their_diameter() {
    let bore = |bore| check(&edited("bore = 0.092", &format!("bore = {bore}")));
    assert_eq!(bore(0.0496).problems, []);
    let tight = bore(0.0494);
    assert_eq!(paths(&tight.problems), ["cylinder.intake_diameter"]);
    // The largest that fits, 49.4 / sqrt(2), rounded down so that it does.
    let message = &tight.problems[0].message;
    assert!(message.contains("0.03493 "), "{message}");
}

/// Two valves in a bore of 92 mm: 65.05 mm fits. Checking the intake alone, or
/// the exhaust by the intake's key or its count, here three, fails this.
#[test]
#[ignore = "piece: limits"]
fn exhaust_valves_that_do_not_fit_are_refused_at_their_own_diameter() {
    let wide = |d| {
        let exhaust = format!("exhaust_diameter = {d}");
        let pairs = [
            ("intake_valves = 2", "intake_valves = 3"),
            ("exhaust_diameter = 0.030", &exhaust),
        ];
        check(&changed(S65, &pairs))
    };
    assert_eq!(wide("0.0650").problems, []);
    let tight = wide("0.0651");
    assert_eq!(paths(&tight.problems), ["cylinder.exhaust_diameter"]);
    let message = &tight.problems[0].message;
    assert!(message.contains("0.06505 "), "{message}");
}
