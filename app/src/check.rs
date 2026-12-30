//! What is wrong with a file's text, and where.

use std::sync::Arc;

use rust_engine_sim::bench::path::Path;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::ui::telemetry::Loaded;
use toml_edit::{DocumentMut, Item, Value};

use crate::schema::{field, Field, Kind, Range, EXCEPTIONS, FIELDS};

/// One thing wrong, or worth knowing.
#[derive(Debug, Clone, PartialEq)]
pub struct Problem {
    pub path: Option<Path>,
    pub message: String,
}

/// A text, checked. `engine` is there exactly when `problems` is empty.
#[derive(Debug, Clone)]
pub struct Report {
    /// What stops the engine being run.
    pub problems: Vec<Problem>,
    /// What does not: a key the simulator never reads.
    pub warnings: Vec<Problem>,
    pub engine: Option<Loaded>,
}

/// Checks `text`: first every key against the field table, reporting all that
/// is wrong, then, if nothing is, the simulator's own refusals.
pub fn check(text: &str) -> Report {
    let mut found = Found::default();
    // Text that is not TOML has no keys to walk; the simulator says why.
    if let Ok(file) = text.parse::<DocumentMut>() {
        found.table(&Path::root(), &entries(file.as_table()));
        // Not where a size was wrong already: it would be said twice.
        if found.problems.is_empty() {
            found.valves(&file);
        }
    }
    let Found {
        mut problems,
        warnings,
    } = found;
    let mut engine = None;
    if problems.is_empty() {
        match std::panic::catch_unwind(|| EnginePreset::from_toml_checked(text)) {
            Ok(Ok(preset)) => engine = Some(Loaded(Arc::new(preset))),
            Ok(Err(why)) => problems.push(Problem {
                path: why.path,
                message: why.message,
            }),
            Err(_) => problems.push(Problem {
                path: None,
                message: "the simulator could not read this file".to_string(),
            }),
        }
    }
    Report {
        problems,
        warnings,
        engine,
    }
}

/// A value of the file, however it is written there.
enum Node<'a> {
    Table(Vec<(&'a str, Node<'a>)>),
    List(Vec<Node<'a>>),
    Float(f64),
    Integer(i64),
    Bool,
    Text(&'a str),
    Date,
}

fn entries(table: &toml_edit::Table) -> Vec<(&str, Node<'_>)> {
    table
        .iter()
        .filter_map(|(key, item)| Some((key, of_item(item)?)))
        .collect()
}

fn of_item(item: &Item) -> Option<Node<'_>> {
    match item {
        Item::None => None,
        Item::Value(value) => Some(of_value(value)),
        Item::Table(table) => Some(Node::Table(entries(table))),
        Item::ArrayOfTables(list) => Some(Node::List(
            list.iter().map(|t| Node::Table(entries(t))).collect(),
        )),
    }
}

fn of_value(value: &Value) -> Node<'_> {
    match value {
        Value::String(text) => Node::Text(text.value()),
        Value::Integer(n) => Node::Integer(*n.value()),
        Value::Float(x) => Node::Float(*x.value()),
        Value::Boolean(_) => Node::Bool,
        Value::Datetime(_) => Node::Date,
        Value::Array(list) => Node::List(list.iter().map(of_value).collect()),
        Value::InlineTable(table) => Node::Table(
            table
                .iter()
                .map(|(key, value)| (key, of_value(value)))
                .collect(),
        ),
    }
}

/// What the walk of a file against [`FIELDS`] has found.
#[derive(Default)]
struct Found {
    problems: Vec<Problem>,
    warnings: Vec<Problem>,
}

impl Found {
    fn problem(&mut self, path: &Path, message: impl Into<String>) {
        self.problems.push(Problem {
            path: Some(path.clone()),
            message: message.into(),
        });
    }

    fn never_read(&mut self, path: &Path) {
        self.warnings.push(Problem {
            path: Some(path.clone()),
            message: "the simulator never reads this".to_string(),
        });
    }

    /// The keys a table has, then the ones it lacks.
    fn table(&mut self, path: &Path, keys: &[(&str, Node)]) {
        let sibling = |name: &str| {
            keys.iter().find_map(|(key, node)| match node {
                Node::Text(text) if *key == name => Some(text.to_string()),
                _ => None,
            })
        };
        let pattern = path.pattern();
        let chosen = sibling("type");
        let type_key = format!("{pattern}.type");
        let variant_known = FIELDS.iter().any(|f| {
            f.pattern == type_key
                && matches!((f.kind, &chosen), (Kind::Choice(words), Some(word)) if words.contains(&word.as_str()))
        });
        for (key, node) in keys {
            let path = path.key(key);
            let entry = field(&path, sibling);
            // Until the `type` says which variant this is, a key of any of
            // them may be one the simulator reads.
            if entry.is_none() && !variant_known && of_a_variant(&path.pattern()) {
                continue;
            }
            self.value(&path, node, entry);
        }
        for entry in FIELDS.iter().filter(|entry| entry.required) {
            let name = if pattern.is_empty() {
                Some(entry.pattern)
            } else {
                entry
                    .pattern
                    .strip_prefix(&pattern)
                    .and_then(|rest| rest.strip_prefix('.'))
            };
            // Only the keys of this table itself, not of one below it.
            let Some(name) = name.filter(|name| !name.contains(['.', '['])) else {
                continue;
            };
            let belongs = entry
                .when
                .is_none_or(|(tag, values)| sibling(tag).is_some_and(|v| values.contains(&&*v)));
            if belongs && keys.iter().all(|(key, _)| *key != name) {
                self.problem(&path.key(name), "is missing");
            }
        }
    }

    /// One value, with the entry that describes it where there is one.
    fn value(&mut self, path: &Path, node: &Node, entry: Option<&Field>) {
        let pattern = path.pattern();
        if excepted(&pattern) {
            return;
        }
        let Some(entry) = entry else {
            // Some tables have no entry of their own, only their keys do. A
            // key with an entry for another `type` alone is not read here.
            let another = FIELDS.iter().any(|f| f.pattern == pattern);
            let prefix = format!("{pattern}.");
            if another || !FIELDS.iter().any(|f| f.pattern.starts_with(&prefix)) {
                self.never_read(path);
            } else if let Node::Table(keys) = node {
                self.table(path, keys);
            } else {
                self.problem(path, "must be a table");
            }
            return;
        };
        match (entry.kind, node) {
            (Kind::Float, Node::Float(x)) => self.number(path, *x, entry.range),
            (Kind::Float | Kind::Integer, Node::Integer(n)) => {
                self.number(path, *n as f64, entry.range);
            }
            (Kind::Bool, Node::Bool) | (Kind::Text, Node::Text(_)) => {}
            (Kind::Choice(words), Node::Text(word)) if words.contains(word) => {}
            (Kind::List(length), Node::List(list)) if length.is_none_or(|n| n == list.len()) => {
                for (i, node) in list.iter().enumerate() {
                    let path = path.index(i);
                    // A list's elements belong to no `type`.
                    self.value(&path, node, field(&path, |_| None));
                }
            }
            (Kind::Table, Node::Table(keys)) => self.table(path, keys),
            (kind, _) => self.problem(path, wanted(kind)),
        }
    }

    /// The valves of each kind against the bore they open into. Wider ones
    /// take the simulator ever more steps to empty the cylinder through.
    fn valves(&mut self, file: &DocumentMut) {
        let number = |key: &str| {
            let item = file.get("cylinder")?.get(key)?;
            item.as_float().or(item.as_integer().map(|n| n as f64))
        };
        let Some(bore) = number("bore") else { return };
        for kind in ["intake", "exhaust"] {
            let key = format!("{kind}_diameter");
            let Some(diameter) = number(&key) else {
                continue;
            };
            let count = number(&format!("{kind}_valves")).unwrap_or(1.0);
            if count * diameter * diameter <= bore * bore {
                continue;
            }
            // Rounded down, so that the value named does fit.
            let most = (bore / count.sqrt() * 1e5).floor() / 1e5;
            self.problem(
                &Path::root().key("cylinder").key(&key),
                format!(
                    "must be at most {most} for {count} to fit in the bore \
                     (as written in the file)"
                ),
            );
        }
    }

    fn number(&mut self, path: &Path, x: f64, range: Range) {
        let (holds, bounds) = match range {
            Range::Any => (true, "finite".to_string()),
            Range::Positive => (x > 0.0, "above 0".to_string()),
            Range::Above(low, high) => {
                (x > low && x <= high, format!("above {low}, at most {high}"))
            }
            Range::NotNegative => (x >= 0.0, "0 or more".to_string()),
            Range::Fraction => (x > 0.0 && x <= 1.0, "above 0, at most 1".to_string()),
            Range::UpTo(high) => (x > 0.0 && x <= high, format!("above 0, at most {high}")),
            Range::Between(low, high) => (x >= low && x <= high, format!("from {low} to {high}")),
            Range::ZeroUpTo(high) => (x >= 0.0 && x <= high, format!("from 0 to {high}")),
        };
        if !(x.is_finite() && holds) {
            // The bounds are the file's, whatever unit a form shows.
            self.problem(path, format!("must be {bounds} (as written in the file)"));
        }
    }
}

/// Whether some `type` of its table, but not every one, has this key.
fn of_a_variant(pattern: &str) -> bool {
    FIELDS
        .iter()
        .any(|f| f.pattern == pattern && f.when.is_some())
}

fn excepted(pattern: &str) -> bool {
    EXCEPTIONS.iter().any(|e| {
        pattern
            .strip_prefix(e)
            .is_some_and(|rest| rest.is_empty() || rest.starts_with(['.', '[']))
    })
}

/// What a value of the wrong kind should have been.
fn wanted(kind: Kind) -> String {
    match kind {
        Kind::Float => "must be a number".to_string(),
        Kind::Integer => "must be a whole number".to_string(),
        Kind::Bool => "must be true or false".to_string(),
        Kind::Text => "must be text in quotes".to_string(),
        Kind::Choice(words) => format!("must be one of: {}", words.join(", ")),
        Kind::List(None) => "must be a list".to_string(),
        Kind::List(Some(n)) => format!("must be a list of {n}"),
        Kind::Table => "must be a table".to_string(),
    }
}

#[cfg(test)]
mod tests;
