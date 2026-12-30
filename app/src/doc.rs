//! An engine file as it is being edited: its text, and every text before it.
//!
//! The text is the only truth. A changed value's line says so, in exactly
//! these forms, which are written into the user's own files and must not
//! change:
//!
//! - a value with the comment `# X` becomes `<new> # [user], was <old> X`,
//!   and one with none `<new> # [user], was <old>`, `<old>` being the value's
//!   literal text as it was (`0.0920` stays `0.0920`);
//! - only a comment `# X`, `X` not empty and not starting with `#`, is quoted
//!   as `X`; any other (`#X`, a bare `#`) follows `<old>` whole;
//! - the spaces before an existing `#` are kept, and a new comment gets one;
//! - a comment already starting `# [user]` is left as it is;
//! - setting a value back to `<old>`, compared as numbers, restores the
//!   literal and the comment byte for byte;
//! - an element of a one-line array marks the whole array, once, with the
//!   whole array as `<old>`;
//! - an element of an array over several lines puts `# [user]` after the
//!   opening `[` (`# [user] X` where the line had `# X`), and after the inner
//!   one where the first element opens such an array on the same line;
//! - a file with CRLF line ends keeps them;
//! - nothing under `[identity]` is marked;
//! - an inline table is refused.

use rust_engine_sim::bench::path::{Path, Seg};
use toml_edit::{Array, DocumentMut, Item, Table, Value};

/// How a mark starts, alone and in front of the value it quotes.
const MARK: &str = "# [user]";
const WAS: &str = "# [user], was ";

/// One change to a file.
#[derive(Debug, Clone, PartialEq)]
pub enum Edit {
    /// Puts the TOML literal `value` (`0.095`, `true`, `"SoftCut"`) at `path`,
    /// which must be there already. A literal equal to what is there, numbers
    /// compared as numbers, changes nothing.
    Set { path: Path, value: String },
}

/// The text of an engine file, its undo and redo stacks and what is saved.
#[derive(Debug, Clone)]
pub struct Document {
    saved: String,
    text: String,
    undone: Vec<String>,
    redone: Vec<String>,
    /// Shown in place of `text` while a drag lasts.
    preview: Option<String>,
}

impl Document {
    /// Takes `text`, without its byte order mark, as saved. Refuses what is
    /// not TOML.
    pub fn open(text: String) -> Result<Self, String> {
        let text = match text.strip_prefix('\u{feff}') {
            Some(rest) => rest.to_string(),
            None => text,
        };
        text.parse::<DocumentMut>().map_err(|e| e.to_string())?;
        Ok(Self {
            saved: text.clone(),
            text,
            undone: Vec::new(),
            redone: Vec::new(),
            preview: None,
        })
    }

    /// The text to show: the preview's while there is one.
    pub fn text(&self) -> &str {
        self.preview.as_deref().unwrap_or(&self.text)
    }

    /// Makes the edits of `batch` in order, as one undo step, on the committed
    /// text; any preview is dropped. Whether the text changed. On an error
    /// nothing changes. A change empties the redo stack.
    pub fn apply(&mut self, batch: &[Edit]) -> Result<bool, String> {
        let text = edited(&self.text, batch)?;
        self.preview = None;
        Ok(self.commit(text))
    }

    /// Takes `text`, which must be TOML, as the committed text, as one undo
    /// step made like [`Self::apply`]'s: how a save that rewrote the text
    /// hands it back. Whether the text changed.
    pub fn replace(&mut self, text: String) -> Result<bool, String> {
        text.parse::<DocumentMut>().map_err(|e| e.to_string())?;
        self.preview = None;
        Ok(self.commit(text))
    }

    /// Shows `batch` made on the committed text, without keeping it: each call
    /// starts from the committed text again, and no undo step is made.
    pub fn preview(&mut self, batch: &[Edit]) -> Result<(), String> {
        self.preview = Some(edited(&self.text, batch)?);
        Ok(())
    }

    /// Takes `text` as the committed one, keeping the text before it to go
    /// back to. Whether it differs.
    fn commit(&mut self, text: String) -> bool {
        if text == self.text {
            return false;
        }
        self.undone.push(std::mem::replace(&mut self.text, text));
        self.redone.clear();
        true
    }

    pub fn cancel_preview(&mut self) {
        self.preview = None;
    }

    /// Goes back one step; whether there was one.
    pub fn undo(&mut self) -> bool {
        let Some(text) = self.undone.pop() else {
            return false;
        };
        self.preview = None;
        self.redone.push(std::mem::replace(&mut self.text, text));
        true
    }

    /// Takes back the last [`Self::undo`]; whether there was one.
    pub fn redo(&mut self) -> bool {
        let Some(text) = self.redone.pop() else {
            return false;
        };
        self.preview = None;
        self.undone.push(std::mem::replace(&mut self.text, text));
        true
    }

    /// Whether there is a step to go back to, or one taken back.
    pub fn has_history(&self) -> bool {
        !(self.undone.is_empty() && self.redone.is_empty())
    }

    /// Whether the committed text differs from what was saved.
    pub fn is_dirty(&self) -> bool {
        self.text != self.saved
    }

    /// Takes the committed text as saved.
    pub fn mark_saved(&mut self) {
        self.saved.clone_from(&self.text);
    }
}

/// `text` with the edits of `batch` made one after another. It is parsed anew
/// for each, because where a line's comment is stored depends on what is around
/// it. An edit that changes nothing leaves the text as it was.
fn edited(original: &str, batch: &[Edit]) -> Result<String, String> {
    // toml_edit writes every line end as LF, so a CRLF file is edited as LF and
    // turned back.
    let crlf = original.contains("\r\n");
    let start = if crlf {
        original.replace("\r\n", "\n")
    } else {
        original.to_string()
    };
    let mut text = start.clone();
    for Edit::Set { path, value } in batch {
        let new: Value = value
            .parse()
            .map_err(|e| format!("{path}: not a TOML value `{value}`: {e}"))?;
        let mut file: DocumentMut = text.parse().map_err(|e| format!("{e}"))?;
        // What a file is called is nobody's measurement: it gets no mark.
        let marked = !matches!(path.segments().first(), Some(Seg::Key(k)) if k == "identity");
        let changed = set_in_table(file.as_table_mut(), path.segments(), &new, marked)
            .map_err(|e| format!("{path}: {e}"))?;
        if changed {
            text = file.to_string();
        }
    }
    Ok(match (text == start, crlf) {
        (true, _) => original.to_string(),
        (false, true) => text.replace('\n', "\r\n"),
        (false, false) => text,
    })
}

/// Walks the tables down to the key holding the value at `path` and sets it.
/// Whether anything changed.
fn set_in_table(
    table: &mut Table,
    path: &[Seg],
    new: &Value,
    marked: bool,
) -> Result<bool, String> {
    let Some((Seg::Key(key), rest)) = path.split_first() else {
        return Err("no such value".to_string());
    };
    match table.get_mut(key) {
        Some(Item::Table(inner)) => set_in_table(inner, rest, new, marked),
        Some(Item::ArrayOfTables(list)) => match rest.split_first() {
            Some((Seg::Index(i), rest)) => {
                let inner = list.get_mut(*i).ok_or("no such table")?;
                set_in_table(inner, rest, new, marked)
            }
            _ => Err("no such value".to_string()),
        },
        Some(Item::Value(value)) => set_value(value, rest, new, marked),
        _ => Err("no such value".to_string()),
    }
}

/// Puts `new` at `places` inside `whole`, the value of one key, and marks it.
/// Whether anything changed.
fn set_value(whole: &mut Value, places: &[Seg], new: &Value, marked: bool) -> Result<bool, String> {
    let old = whole.clone();
    let mut target = &mut *whole;
    for place in places {
        let Seg::Index(i) = place else {
            return Err(match target {
                Value::InlineTable(_) => "an inline table cannot be edited",
                _ => "no such value",
            }
            .to_string());
        };
        target = target
            .as_array_mut()
            .and_then(|list| list.get_mut(*i))
            .ok_or("no such value")?;
    }
    if target.is_inline_table() || new.is_inline_table() {
        return Err("an inline table cannot be edited".to_string());
    }
    if same(target, new) {
        return Ok(false);
    }

    // A mark is one line of comment, so what it quotes must be one line too.
    // An array over several lines is not quoted: its bracket is marked.
    let old_literal = literal(&old);
    let over_lines = old.is_array() && old_literal.contains('\n');
    if literal(new).contains('\n') || (old_literal.contains('\n') && !over_lines) {
        return Err("a value over several lines cannot be set".to_string());
    }
    if over_lines && places.is_empty() {
        return Err("an array over several lines is set element by element".to_string());
    }

    let decor = target.decor().clone();
    *target = new.clone();
    *target.decor_mut() = decor;

    if marked {
        match whole {
            Value::Array(list) if over_lines => mark_bracket(list),
            _ => mark_line(whole, &old_literal),
        }
    }
    Ok(true)
}

/// Writes the mark in the comment behind `value`, which was `old`; a value
/// back at what its mark quotes gets the quoted literal and comment back.
fn mark_line(value: &mut Value, old: &str) {
    let suffix = value
        .decor()
        .suffix()
        .and_then(|s| s.as_str())
        .unwrap_or("")
        .to_string();
    let (gap, comment) = match suffix.find('#') {
        Some(at) => (&suffix[..at], Some(&suffix[at..])),
        None => (" ", None),
    };

    let suffix = match comment {
        Some(comment) if comment.starts_with(MARK) => {
            let Some((first, note)) = comment.strip_prefix(WAS).and_then(quoted) else {
                return;
            };
            if !same(value, &first) {
                return;
            }
            let prefix = value.decor().prefix().cloned().unwrap_or_default();
            *value = first;
            value.decor_mut().set_prefix(prefix);
            match note.strip_prefix(' ') {
                // A comment quoted whole still has its own `#`.
                Some(note) if note.starts_with('#') => format!("{gap}{note}"),
                Some(note) => format!("{gap}# {note}"),
                None => String::new(),
            }
        }
        _ => format!("{gap}{WAS}{old}{}", note_after(comment)),
    };
    value.decor_mut().set_suffix(suffix);
}

/// Writes `# [user]` behind the opening bracket of an array over several
/// lines, which toml_edit keeps in front of the first element.
fn mark_bracket(list: &mut Array) {
    let Some(first) = list.get_mut(0) else {
        return;
    };
    let prefix = first
        .decor()
        .prefix()
        .and_then(|s| s.as_str())
        .unwrap_or("")
        .to_string();
    // An array opened on the same line takes the mark inside itself: in front
    // of it, the mark would part the two brackets.
    if !prefix.contains('\n') && first.is_array() && literal(first).contains('\n') {
        if let Some(inner) = first.as_array_mut() {
            mark_bracket(inner);
        }
        return;
    }
    let prefix = match prefix.split_once('\n') {
        Some((line, rest)) => {
            let (gap, comment) = match line.find('#') {
                Some(at) => (&line[..at], Some(&line[at..])),
                None => (" ", None),
            };
            if comment.is_some_and(|c| c.starts_with(MARK)) {
                return;
            }
            format!("{gap}{MARK}{}\n{rest}", note_after(comment))
        }
        // The first element is on the bracket's line: it moves down one.
        None => format!(" {MARK}\n{prefix}"),
    };
    first.decor_mut().set_prefix(prefix);
}

/// `comment` as it follows a mark, with the space before it: only the words of
/// a `# X` whose `X` does not start with `#`, any other comment whole.
fn note_after(comment: Option<&str>) -> String {
    let Some(comment) = comment else {
        return String::new();
    };
    let note = comment
        .strip_prefix("# ")
        .filter(|words| !words.is_empty() && !words.starts_with('#'))
        .unwrap_or(comment);
    format!(" {note}")
}

/// The first complete value at the start of `text`, and what follows it.
fn quoted(text: &str) -> Option<(Value, &str)> {
    text.match_indices(' ')
        .map(|(at, _)| at)
        .chain([text.len()])
        .find_map(|end| Some((text[..end].parse().ok()?, &text[end..])))
}

/// `value` as written, without the space and comments around it.
fn literal(value: &Value) -> String {
    value.clone().decorated("", "").to_string()
}

/// Whether two values say the same, numbers compared as numbers.
fn same(a: &Value, b: &Value) -> bool {
    let number = |v: &Value| v.as_float().or_else(|| v.as_integer().map(|n| n as f64));
    match (a, b) {
        (Value::String(a), Value::String(b)) => a.value() == b.value(),
        (Value::Boolean(a), Value::Boolean(b)) => a.value() == b.value(),
        (Value::Datetime(a), Value::Datetime(b)) => a.value() == b.value(),
        (Value::Array(a), Value::Array(b)) => {
            a.len() == b.len() && a.iter().zip(b.iter()).all(|(a, b)| same(a, b))
        }
        _ => number(a).is_some() && number(a) == number(b),
    }
}

#[cfg(test)]
mod tests;
