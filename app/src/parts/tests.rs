use std::collections::HashMap;

use super::*;
use crate::check::check;
use crate::form::rows;

const S65: &str = include_str!("../../tests/fixtures/bmw_s65.toml");

fn file(text: &str) -> DocumentMut {
    text.parse().expect("toml")
}

fn named(file: &DocumentMut, path: &str) -> (String, String) {
    let name = name(&Path::parse(path).expect("a path"), file);
    (name.title, name.label)
}

fn pair(title: &str, label: &str) -> (String, String) {
    (title.to_string(), label.to_string())
}

/// Wrong version: sections counted from 0, or each shape counted on its own.
#[test]
fn a_section_is_numbered_by_its_place_in_the_pipe() {
    assert_eq!(
        named(&file(S65), "exhaust.primaries[0].sections[1].radius"),
        pair("Header pipe 1", "bend 2, centreline radius")
    );
}

/// Wrong version: only the header pipes are parts of their own.
#[test]
fn a_collector_and_a_silencers_tube_name_their_part() {
    let file = file(
        "[exhaust.collector]\noutlet_diameter = 0.05\n\
         [[exhaust.silencers]]\ntype = \"SharedMuffler\"\n\
         [exhaust.silencers.inlet]\ndiameter = 0.05\n",
    );
    assert_eq!(
        named(&file, "exhaust.collector.outlet_diameter"),
        pair("Collector", "Outlet diameter")
    );
    assert_eq!(
        named(&file, "exhaust.silencers[0].inlet.diameter"),
        pair("Silencer 1", "Inlet tube, tube diameter")
    );
}

/// Wrong version: a list's index, a sub-table's title or a list's name is left
/// out of the label, or two keys share a help text up to its comma.
#[test]
fn no_two_rows_of_a_shipped_engine_have_one_name() {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../engines");
    let mut engines = 0;
    let mut without_help = 0;
    for entry in std::fs::read_dir(folder).expect("the engines") {
        let path = entry.expect("an entry").path();
        if path.extension().is_none_or(|e| e != "toml") {
            continue;
        }
        engines += 1;
        let text = std::fs::read_to_string(&path).expect("an engine");
        let file = file(&text);
        let mut seen = HashMap::new();
        for row in rows(&text, &check(&text)) {
            let name = name(&row.path, &file);
            without_help += usize::from(name.help.is_empty());
            assert!(!name.label.is_empty(), "{path:?}: {}", row.path);
            if let Some(other) = seen.insert((name.part, name.label.clone()), row.path.clone()) {
                panic!(
                    "{path:?}: {other} and {} are both {:?}",
                    row.path, name.label
                );
            }
        }
    }
    assert!(engines >= 19, "{engines} engines");
    assert!(without_help > 0, "no row without help was tried");
}

/// Wrong version: an entry of the firing order is called a cylinder number,
/// so its place in the order reads as the cylinder itself.
#[test]
fn an_entry_of_the_firing_order_is_named_by_its_position() {
    let engine = file("[firing]\nsequence = [1, 5]\n");
    assert_eq!(
        named(&engine, "firing.sequence[1]"),
        pair("Firing", "Firing position 2")
    );
}

/// Wrong version: a bank's entry is called a bank of its own, so `Bank 1`
/// reads as the first bank beside the value 0.
#[test]
fn a_bank_entry_is_named_by_the_firing_position_it_belongs_to() {
    let engine = file("[firing]\nbanks = [0, 1, 0]\n");
    let name = name(&Path::parse("firing.banks[2]").expect("a path"), &engine);
    assert_eq!(name.label, "Bank of firing position 3");
    assert!(name.help.contains("from 0"), "{}", name.help);
}

/// Wrong version: a part with no name of its own is titled with its key as
/// written, underscores and all.
#[test]
fn a_part_titled_after_its_table_has_no_underscore() {
    let engine = file("[piston_rings]\ntop_gap = 0.0003\n");
    let name = name(
        &Path::parse("piston_rings.top_gap").expect("a path"),
        &engine,
    );
    assert_eq!(name.title, "Piston rings");
}
