//! What the parts of an engine file, and their values, are called. The form
//! names its rows with this, and whatever else shows a part is to use the same
//! names.

use rust_engine_sim::bench::path::{Path, Seg};
use toml_edit::{DocumentMut, Item};

use crate::schema::{self, Field, FIELDS};

/// The parts of the pipework, by [`Path::pattern`]. One in a list is numbered.
/// Anything else belongs to the top table it is under.
const PARTS: [(&str, &str); 13] = [
    ("exhaust.primaries[]", "Header pipe"),
    ("exhaust.collector", "Collector"),
    ("exhaust.secondary[]", "Secondary pipe"),
    ("exhaust.crossover", "Crossover"),
    ("exhaust.silencers[]", "Silencer"),
    ("exhaust.tailpipe", "Tailpipe"),
    ("exhaust.turbine", "Turbine housing"),
    ("intake.runners[]", "Intake runner"),
    ("intake.throttle", "Throttle"),
    ("intake.airbox", "Airbox"),
    ("intake.snorkel", "Snorkel"),
    ("intake.filter_box", "Filter box"),
    ("intake.tube", "Tube from the filter box"),
];

/// The names of one path of a file.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Name {
    /// The part holding the path: what tells it from every other part.
    pub part: Path,
    /// The part's name, `Header pipe 1`.
    pub title: String,
    /// The value's name within its part, `bend 2, centreline radius`. Empty
    /// for the part itself.
    pub label: String,
    /// The schema's whole text for the path; empty where it has none.
    pub help: &'static str,
}

impl Name {
    /// The part's name and the value's.
    pub fn full(&self) -> String {
        if self.label.is_empty() {
            self.title.clone()
        } else {
            format!("{}, {}", self.title, self.label)
        }
    }
}

/// The names of `path` in `file`, which tells what shape each section of a
/// pipe is.
pub fn name(path: &Path, file: &DocumentMut) -> Name {
    let (part, title) = part(path);
    let segments = path.segments();
    let mut words: Vec<String> = Vec::new();
    let mut at = part.clone();
    for (i, seg) in segments.iter().enumerate().skip(part.segments().len()) {
        let list = at.clone();
        at = match seg {
            Seg::Key(key) => at.key(key),
            Seg::Index(n) => at.index(*n),
        };
        match seg {
            // A list is named by its elements.
            Seg::Key(_) if matches!(segments.get(i + 1), Some(Seg::Index(_))) => {}
            Seg::Key(key) => words.push(short(&at, file).unwrap_or_else(|| key.clone())),
            Seg::Index(n) => element(&list, &at, n + 1, file, &mut words),
        }
    }
    let mut label = String::new();
    for (i, word) in words.iter().enumerate() {
        if i == 0 {
            label.push_str(word);
        } else {
            label.push_str(", ");
            label.push_str(&lowered(word));
        }
    }
    Name {
        part,
        title,
        label,
        help: entry(path, file).map_or("", |field| field.help),
    }
}

/// The part holding `path`, and its title.
fn part(path: &Path) -> (Path, String) {
    let mut at = Path::root();
    let mut top = (Path::root(), String::new());
    for (i, seg) in path.segments().iter().enumerate() {
        at = match seg {
            Seg::Key(key) => at.key(key),
            Seg::Index(n) => at.index(*n),
        };
        if i == 0 {
            if let Seg::Key(key) = seg {
                top = (at.clone(), raised(&key.replace('_', " ")));
            }
        }
        let pattern = at.pattern();
        if let Some((_, title)) = PARTS.iter().find(|(p, _)| *p == pattern) {
            return match seg {
                Seg::Index(n) => (at, format!("{title} {}", n + 1)),
                Seg::Key(_) => (at, title.to_string()),
            };
        }
    }
    top
}

/// Adds the words for element `number` of `list`, which is at `at`.
fn element(list: &Path, at: &Path, number: usize, file: &DocumentMut, words: &mut Vec<String>) {
    let key = match list.segments().last() {
        Some(Seg::Key(key)) => Some(key.as_str()),
        _ => None,
    };
    if key == Some("sections") {
        let shape = item(at, file)
            .and_then(|section| section.get("type")?.as_str())
            .map_or_else(|| "section".to_string(), str::to_lowercase);
        words.push(format!("{shape} {number}"));
        return;
    }
    let named = |path| short(path, file);
    match entry(at, file) {
        Some(field) => {
            // Several lists have elements of one name, so the list's own name
            // is what tells them apart.
            if key.is_some() && shared(field) {
                words.extend(named(list));
            }
            words.push(format!("{} {number}", cut(field.help)));
        }
        None => match key {
            Some(key) => {
                let list = named(list).unwrap_or_else(|| key.to_string());
                words.push(format!("{list} {number}"));
            }
            None => words.push(number.to_string()),
        },
    }
}

/// Whether another list beside this one calls its elements the same.
fn shared(element: &Field) -> bool {
    let top = |pattern: &'static str| pattern.split('.').next();
    FIELDS.iter().any(|other| {
        other.pattern != element.pattern
            && other.pattern.ends_with("[]")
            && other.help == element.help
            && top(other.pattern) == top(element.pattern)
    })
}

/// What `file` has at `path`.
fn item<'a>(path: &Path, file: &'a DocumentMut) -> Option<&'a Item> {
    path.segments()
        .iter()
        .try_fold(file.as_item(), |item, seg| match seg {
            Seg::Key(key) => item.get(key.as_str()),
            Seg::Index(n) => item.get(*n),
        })
}

/// The schema's entry for `path`.
fn entry(path: &Path, file: &DocumentMut) -> Option<&'static Field> {
    let table = path.parent().and_then(|parent| item(&parent, file));
    schema::field(path, |key| Some(table?.get(key)?.as_str()?.to_string()))
}

/// The short name the schema has for `path`.
fn short(path: &Path, file: &DocumentMut) -> Option<String> {
    entry(path, file)
        .map(|field| cut(field.help).to_string())
        .filter(|name| !name.is_empty())
}

/// A help text up to its first `,` or `:`.
fn cut(help: &str) -> &str {
    help.split([',', ':']).next().unwrap_or(help)
}

/// `word` as it reads after a comma. An abbreviation keeps its capitals.
fn lowered(word: &str) -> String {
    let mut letters = word.chars();
    match letters.next() {
        Some(first) if !letters.clone().next().is_some_and(char::is_uppercase) => {
            first.to_lowercase().chain(letters).collect()
        }
        _ => word.to_string(),
    }
}

fn raised(word: &str) -> String {
    let mut letters = word.chars();
    match letters.next() {
        Some(first) => first.to_uppercase().chain(letters).collect(),
        None => String::new(),
    }
}

#[cfg(test)]
mod tests;
