//! `docs/ENGINE_KEYS.md`, whose table is written from [`FIELDS`].

use std::path::Path as FilePath;

use super::*;

const START: &str =
    "<!-- Generated from app/src/schema.rs. The command above writes it; do not edit. -->\n";
const END: &str = "<!-- End of the generated part. -->\n";

/// A row, its key relative to the table of the file it is printed under.
#[derive(Clone, PartialEq)]
struct Row {
    key: String,
    rest: String,
}

/// The unit a value has in the file, where [`Unit::label`] is the shown one.
fn file_unit(unit: Unit) -> &'static str {
    match unit {
        Unit::Millimetre => "m",
        Unit::SquareMillimetre => "m2",
        Unit::CubicCentimetre => "m3",
        unit => unit.label(),
    }
}

fn words(list: &[&str]) -> String {
    let words: Vec<String> = list.iter().map(|word| format!("`{word}`")).collect();
    words.join(", ")
}

fn entry(pattern: &str) -> Option<&'static Field> {
    FIELDS.iter().find(|field| field.pattern == pattern)
}

/// The type of `field`, and the entry that holds its unit and range: that of
/// its innermost elements for a list.
fn kind(field: &'static Field) -> (String, &'static Field) {
    let word = match field.kind {
        Kind::Float => "number",
        Kind::Integer => "whole number",
        Kind::Bool => "true or false",
        Kind::Text | Kind::Choice(_) => "text",
        Kind::Table => "table",
        Kind::List(length) => {
            let element = format!("{}[]", field.pattern);
            let (of, inner) = match entry(&element) {
                Some(inner) => kind(inner),
                None => ("table".to_string(), field),
            };
            let list = match length {
                Some(n) => format!("list of {n}: {of}"),
                None => format!("list: {of}"),
            };
            return (list, inner);
        }
    };
    (word.to_string(), field)
}

fn allowed(field: &Field) -> String {
    match (field.kind, field.range) {
        (Kind::Choice(choices), _) => words(choices),
        (Kind::Float | Kind::Integer, range) => match range {
            Range::Any => "any".to_string(),
            Range::Positive => "above 0".to_string(),
            Range::Above(low, high) => format!("above {low}, to {high}"),
            Range::NotNegative => "0 or more".to_string(),
            Range::Fraction => "above 0, to 1".to_string(),
            Range::UpTo(high) => format!("above 0, to {high}"),
            Range::ZeroUpTo(high) => format!("0 to {high}"),
            Range::Between(low, high) => format!("{low} to {high}"),
        },
        _ => String::new(),
    }
}

/// Whether it must be there, and the types it belongs to. Those it does not
/// belong to are named instead where they are fewer.
fn needed(field: &Field) -> String {
    let word = if field.required { "yes" } else { "no" };
    let Some((key, types)) = field.when else {
        return word.to_string();
    };
    let table = field
        .pattern
        .rsplit_once('.')
        .map_or("", |(table, _)| table);
    let choices = match entry(&format!("{table}.{key}")).map(|field| field.kind) {
        Some(Kind::Choice(choices)) => choices,
        _ => &[],
    };
    let others: Vec<&str> = choices
        .iter()
        .filter(|choice| !types.contains(choice))
        .copied()
        .collect();
    if !others.is_empty() && others.len() < types.len() {
        format!("{word}; not in {}", words(&others))
    } else {
        format!("{word}; only in {}", words(types))
    }
}

fn row(field: &'static Field, table: &str) -> Row {
    let (kind, inner) = kind(field);
    let key = field.pattern.strip_prefix(table).unwrap_or(field.pattern);
    let cells = [
        kind,
        file_unit(inner.unit).to_string(),
        allowed(inner),
        needed(field),
        field.help.to_string(),
    ];
    Row {
        key: key.trim_start_matches('.').to_string(),
        rest: cells.join(" | "),
    }
}

fn print(out: &mut String, rows: &[Row]) {
    out.push_str("| Key | Type | Unit | Allowed | Required | What it is |\n");
    out.push_str("|---|---|---|---|---|---|\n");
    for Row { key, rest } in rows {
        // An empty cell is one space, not two.
        out.push_str(&format!("| `{key}` | {rest} |\n").replace("  ", " "));
    }
    out.push('\n');
}

/// The keys right in each table of `holders`, the tables with the same ones
/// together and named above them.
fn shared(out: &mut String, holders: &[&str]) {
    let mut groups: Vec<(Vec<&str>, Vec<Row>)> = Vec::new();
    for holder in holders {
        let rows: Vec<Row> = FIELDS
            .iter()
            .filter(|field| field.pattern.rsplit_once('.').map(|(t, _)| t) == Some(holder))
            .map(|field| row(field, holder))
            .collect();
        match groups.iter_mut().find(|(_, same)| *same == rows) {
            Some((names, _)) => names.push(holder),
            None => groups.push((vec![holder], rows)),
        }
    }
    for (names, rows) in groups {
        out.push_str(&format!("In {}:\n\n", words(&names)));
        print(out, &rows);
    }
}

/// The tables holding a key called `name`, for which `keep` holds.
fn holding(name: &str, keep: fn(&str) -> bool) -> Vec<&'static str> {
    FIELDS
        .iter()
        .filter_map(|field| field.pattern.strip_suffix(name)?.strip_suffix('.'))
        .filter(|holder| keep(holder))
        .collect()
}

fn generated() -> String {
    let pipes = holding("temperature", |_| true);
    let sections = holding("type", |holder| holder.ends_with(".sections[]"));
    let mut out = String::new();
    let mut top = "";
    let mut rows = Vec::new();
    for field in FIELDS {
        let table = field.pattern.split('.').next().unwrap_or_default();
        if table != top {
            if !rows.is_empty() {
                print(&mut out, &std::mem::take(&mut rows));
            }
            top = table;
            out.push_str(&format!("## {top}\n\n"));
        }
        let holder = field.pattern.rsplit_once('.').map_or("", |(t, _)| t);
        // A list's elements are told with the list.
        if !(field.pattern.ends_with("[]") || pipes.contains(&holder) || sections.contains(&holder))
        {
            rows.push(row(field, ""));
        }
    }
    print(&mut out, &rows);
    out.push_str("## Pipes\n\n");
    shared(&mut out, &pipes);
    out.push_str("## Sections\n\n");
    // The simulator refuses sections in an intake pipe.
    let fitted: Vec<&str> = sections
        .into_iter()
        .filter(|holder| !holder.starts_with("intake."))
        .collect();
    shared(&mut out, &fitted);
    out
}

/// Catches a key, type, unit, range or help text changed in the table of
/// fields and not in the document.
#[test]
fn the_document_holds_the_table_of_fields() {
    let path = FilePath::new(env!("CARGO_MANIFEST_DIR")).join("../docs/ENGINE_KEYS.md");
    let text = std::fs::read_to_string(&path).expect("docs/ENGINE_KEYS.md");
    let (before, rest) = text.split_once(START).expect("the start mark");
    let (table, after) = rest.split_once(END).expect("the end mark");
    let fresh = format!("\n{}", generated());
    if std::env::var_os("WRITE_ENGINE_KEYS").is_some() {
        let written = format!("{before}{START}{fresh}{END}{after}");
        std::fs::write(&path, written).expect("docs/ENGINE_KEYS.md written");
        return;
    }
    let differs = table.lines().zip(fresh.lines()).find(|(a, b)| a != b);
    assert!(
        table == fresh,
        "docs/ENGINE_KEYS.md is not what app/src/schema.rs says, first at {differs:?}. \
         Write it again with: WRITE_ENGINE_KEYS=1 cargo test -p engine-bench \
         the_document_holds_the_table_of_fields"
    );
}
