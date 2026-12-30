use super::*;

const S65: &str = include_str!("../../tests/fixtures/bmw_s65.toml");

fn edited(from: &str, to: &str) -> String {
    assert!(S65.contains(from), "{from:?} is not in the file");
    S65.replacen(from, to, 1)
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
    let closed = edited("outlet_diameter = 0.063", "outlet_diameter = 1e-9");
    assert_eq!(wrong_at(&closed), ["exhaust.collector.outlet_diameter"]);
}

/// The S65 with `to` for its combustion type: its report.
fn combustion_type(to: &str) -> Report {
    check(&edited("type = \"Spark\"", to))
}

#[test]
#[ignore = "piece: fixes"]
fn an_unknown_type_is_the_only_fault_of_its_table() {
    let report = combustion_type("type = \"Sparkly\"");
    assert_eq!(paths(&report.problems), ["combustion.type"]);
    assert_eq!(report.warnings, []);
}

#[test]
#[ignore = "piece: fixes"]
fn a_key_of_no_variant_still_warns_beside_an_unknown_type() {
    let report = combustion_type("type = \"Sparkly\"\nzzz = 1");
    assert_eq!(paths(&report.problems), ["combustion.type"]);
    assert_eq!(paths(&report.warnings), ["combustion.zzz"]);
}

#[test]
#[ignore = "piece: fixes"]
fn a_missing_type_keeps_quiet_about_the_keys_of_its_variants() {
    let report = combustion_type("zzz = 1");
    assert_eq!(paths(&report.problems), ["combustion.type"]);
    assert_eq!(paths(&report.warnings), ["combustion.zzz"]);
}

#[test]
#[ignore = "piece: fixes"]
fn another_variants_key_warns_where_the_type_is_right() {
    let report = combustion_type("type = \"Spark\"\ntrailing_share = 0.3");
    assert_eq!(report.problems, []);
    assert!(report.engine.is_some());
    assert_eq!(paths(&report.warnings), ["combustion.trailing_share"]);
}
