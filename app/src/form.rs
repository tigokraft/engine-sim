//! The plain form: one row for every value in a file.

use std::collections::BTreeMap;

use eframe::egui::{self, CollapsingHeader, RichText, TextEdit};
use rust_engine_sim::bench::path::{Path, Seg};
use toml_edit::{DocumentMut, Item, TableLike, Value};

use crate::check::Report;
use crate::doc::Edit;
use crate::parts::{self, Name};
use crate::schema::{self, Field, Kind, EXCEPTIONS, FIELDS};
use crate::units;

/// How a row is changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Widget {
    Number,
    Checkbox,
    Choice(&'static [&'static str]),
    Text,
    ReadOnly,
}

/// One value of the file.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    pub path: Path,
    /// What the value and its part are called.
    pub name: Name,
    pub widget: Widget,
    /// The entry's kind; `None` for a key the table does not have.
    pub kind: Option<Kind>,
    pub unit: &'static str,
    /// As [`crate::schema::Unit::places`].
    pub places: i32,
    /// The value as shown, in `unit`; a string without its quotes.
    pub shown: String,
    /// What is wrong at this path.
    pub error: Option<String>,
}

/// Text typed and not yet committed, by the path written out.
pub type Drafts = BTreeMap<String, String>;

/// A row for every value of `text`, list elements each on their own, in the
/// field table's order. Editable: numbers, booleans, text and choices with an
/// entry, but no `type` key (changing one adds and removes keys) and nothing
/// under [`crate::schema::EXCEPTIONS`]; the rest is read-only. A key the file
/// does not have gets no row.
///
/// Where [`crate::units::shift`] cannot move a number's point (it is written
/// with an exponent) the row shows the literal as written, with `places` 0, no
/// unit, and is read-only.
pub fn rows(text: &str, report: &Report) -> Vec<Row> {
    let Ok(file) = text.parse::<DocumentMut>() else {
        return Vec::new();
    };
    let mut found = Vec::new();
    let top = Place {
        path: Path::root(),
        order: Vec::new(),
        inline: false,
    };
    walk_table(file.as_table(), &top, report, &mut found);
    found.sort_by(|(a, _), (b, _)| a.cmp(b));
    let named = |(_, mut row): (_, Row)| {
        row.name = parts::name(&row.path, &file);
        row
    };
    found.into_iter().map(named).collect()
}

/// Where the walk through a file has come to.
struct Place {
    path: Path,
    /// What the rows are sorted by, one pair for each step of `path`: a key's
    /// place in the field table and then in the file, an element's index.
    order: Vec<(usize, usize)>,
    /// Inside an inline table, which the document refuses to edit.
    inline: bool,
}

impl Place {
    fn key(&self, name: &str, in_file: usize) -> Self {
        let path = self.path.key(name);
        let pattern = path.pattern();
        let in_fields = FIELDS
            .iter()
            .position(|field| covers(&pattern, field.pattern))
            .unwrap_or(usize::MAX);
        let mut order = self.order.clone();
        order.push((in_fields, in_file));
        Self {
            path,
            order,
            inline: self.inline,
        }
    }

    fn index(&self, i: usize) -> Self {
        let mut order = self.order.clone();
        order.push((i, 0));
        Self {
            path: self.path.index(i),
            order,
            inline: self.inline,
        }
    }
}

/// Whether `pattern` is `top` or something under it.
fn covers(top: &str, pattern: &str) -> bool {
    pattern
        .strip_prefix(top)
        .is_some_and(|rest| rest.is_empty() || rest.starts_with(['.', '[']))
}

type Found = Vec<(Vec<(usize, usize)>, Row)>;

fn walk_table(table: &dyn TableLike, at: &Place, report: &Report, found: &mut Found) {
    let sibling = |key: &str| table.get(key)?.as_str().map(str::to_string);
    for (n, (name, item)) in table.iter().enumerate() {
        let place = at.key(name, n);
        match item {
            Item::Table(inner) => walk_table(inner, &place, report, found),
            Item::ArrayOfTables(list) => {
                for (i, inner) in list.iter().enumerate() {
                    walk_table(inner, &place.index(i), report, found);
                }
            }
            Item::Value(value) => walk_value(value, &place, &sibling, report, found),
            Item::None => {}
        }
    }
}

/// `sibling` gives the text of another key of the table holding `value`.
fn walk_value(
    value: &Value,
    at: &Place,
    sibling: &dyn Fn(&str) -> Option<String>,
    report: &Report,
    found: &mut Found,
) {
    match value {
        Value::Array(list) => {
            for (i, element) in list.iter().enumerate() {
                walk_value(element, &at.index(i), sibling, report, found);
            }
        }
        Value::InlineTable(table) => {
            let place = Place {
                path: at.path.clone(),
                order: at.order.clone(),
                inline: true,
            };
            walk_table(table, &place, report, found);
        }
        _ => {
            let field = schema::field(&at.path, sibling);
            found.push((at.order.clone(), row(value, at, field, report)));
        }
    }
}

/// The row of one value that is neither a list nor a table.
fn row(value: &Value, at: &Place, field: Option<&Field>, report: &Report) -> Row {
    let kind = field.map(|field| field.kind);
    let unit = field.map_or(schema::Unit::None, |field| field.unit);
    let (mut unit, mut places) = (unit.label(), unit.places());

    let pattern = at.path.pattern();
    let type_key = matches!(at.path.segments().last(), Some(Seg::Key(key)) if key == "type");
    let mut widget = match kind {
        _ if at.inline || type_key => Widget::ReadOnly,
        _ if EXCEPTIONS.iter().any(|top| covers(top, &pattern)) => Widget::ReadOnly,
        Some(Kind::Float | Kind::Integer) => Widget::Number,
        Some(Kind::Bool) => Widget::Checkbox,
        Some(Kind::Text) => Widget::Text,
        Some(Kind::Choice(choices)) => Widget::Choice(choices),
        Some(Kind::List(_) | Kind::Table) | None => Widget::ReadOnly,
    };

    let literal = value.clone().decorated("", "").to_string();
    let literal_breaks = literal.contains('\n');
    let shown = match value {
        Value::String(text) if widget != Widget::Number => text.value().clone(),
        Value::Boolean(on) => on.value().to_string(),
        Value::Datetime(_) => literal,
        _ => units::shift(&literal, places).unwrap_or_else(|| {
            (unit, places, widget) = ("", 0, Widget::ReadOnly);
            literal
        }),
    };
    // The document refuses to edit a string written over more than one line.
    if matches!(value, Value::String(_)) && literal_breaks {
        widget = Widget::ReadOnly;
    }

    let problems: Vec<&str> = report
        .problems
        .iter()
        .filter(|problem| problem.path.as_ref() == Some(&at.path))
        .map(|problem| problem.message.as_str())
        .collect();

    Row {
        path: at.path.clone(),
        name: Name::default(),
        widget,
        kind,
        unit,
        places,
        shown,
        error: (!problems.is_empty()).then(|| problems.join("\n")),
    }
}

/// The edit that `input`, typed or picked in `row`, asks for. `None` where
/// the row is read-only, `input` is what is shown, or it is not a value of
/// the row's kind. A float's literal has a point; an integer's has none.
pub fn commit(row: &Row, input: &str) -> Option<Edit> {
    if row.widget == Widget::ReadOnly || input == row.shown {
        return None;
    }
    let value = match row.kind? {
        Kind::Float => {
            let typed = number(input)?;
            if typed.parse::<f64>().ok() == row.shown.parse::<f64>().ok() {
                return None;
            }
            let mut value = units::shift(&typed, -row.places)?;
            if !value.contains('.') {
                value.push_str(".0");
            }
            value
        }
        Kind::Integer => {
            let typed = number(input)?.parse::<i64>().ok()?;
            if row.shown.parse::<i64>() == Ok(typed) {
                return None;
            }
            typed.to_string()
        }
        Kind::Bool => input.parse::<bool>().ok()?.to_string(),
        Kind::Choice(choices) if choices.contains(&input) => Value::from(input).to_string(),
        Kind::Text => Value::from(input).to_string(),
        Kind::Choice(_) | Kind::List(_) | Kind::Table => return None,
    };
    Some(Edit::Set {
        path: row.path.clone(),
        value,
    })
}

/// The typed number in its shortest form, spaces around it aside; `None`
/// where it is not a plain decimal or is too large to hold.
fn number(input: &str) -> Option<String> {
    let typed = units::shift(input.trim(), 0)?;
    typed.parse::<f64>().ok()?.is_finite().then_some(typed)
}

/// Draws `rows`, grouped by top table and, in the pipework, by part; each
/// widget labelled with its name, each error under its row. Returns the edits
/// made this frame. A typed value is committed when its field loses focus
/// (Enter does that), not while typing.
pub fn show(ui: &mut egui::Ui, rows: &[Row], drafts: &mut Drafts) -> Vec<Edit> {
    let mut made = Vec::new();
    let sections: Vec<&[Row]> = rows
        .chunk_by(|a, b| a.path.segments().first() == b.path.segments().first())
        .collect();
    egui::ScrollArea::vertical().show(ui, |ui| {
        for section in &sections {
            let Some(Seg::Key(top)) = section[0].path.segments().first() else {
                continue;
            };
            // A lone section has nothing to be folded away from.
            header(ui, top, top, section)
                .default_open(sections.len() == 1)
                .show(ui, |ui| {
                    for group in section.chunk_by(|a, b| a.name.part == b.name.part) {
                        let part = &group[0].name.part;
                        // What belongs to no part of its own is not folded.
                        if part.segments().len() < 2 {
                            fields(ui, group, drafts, &mut made);
                            continue;
                        }
                        header(ui, &group[0].name.title, &part.to_string(), group)
                            .show(ui, |ui| fields(ui, group, drafts, &mut made));
                    }
                });
        }
    });
    made
}

/// A folding header, marked where one of its rows has something wrong. `id`
/// keeps it open or closed whatever its text.
fn header(ui: &egui::Ui, title: &str, id: &str, rows: &[Row]) -> CollapsingHeader {
    let text = if rows.iter().any(|row| row.error.is_some()) {
        RichText::new(format!("{title} (problem)")).color(ui.visuals().error_fg_color)
    } else {
        RichText::new(title)
    };
    CollapsingHeader::new(text).id_salt(id)
}

fn fields(ui: &mut egui::Ui, rows: &[Row], drafts: &mut Drafts, made: &mut Vec<Edit>) {
    for row in rows {
        let key = row.path.to_string();
        ui.push_id(&key, |ui| {
            ui.horizontal(|ui| made.extend(widget(ui, row, &key, drafts)));
            if let Some(error) = &row.error {
                ui.colored_label(ui.visuals().error_fg_color, error);
            }
        });
    }
}

/// Draws one row's name, widget and unit, and returns its edit.
fn widget(ui: &mut egui::Ui, row: &Row, name: &str, drafts: &mut Drafts) -> Option<Edit> {
    // A tick box carries its name itself.
    if row.widget == Widget::Checkbox {
        let mut on = row.shown == "true";
        let changed = ui.checkbox(&mut on, &row.name.label).changed();
        return changed.then(|| commit(row, &on.to_string())).flatten();
    }
    let label = ui.label(&row.name.label).id;
    let edit = match row.widget {
        Widget::Number | Widget::Text => {
            let mut text = drafts.get(name).unwrap_or(&row.shown).clone();
            let field = ui.add(TextEdit::singleline(&mut text)).labelled_by(label);
            // The field's undo history outlives a visit, and holds values
            // that have been committed since.
            if field.gained_focus() {
                if let Some(mut state) = TextEdit::load_state(ui.ctx(), field.id) {
                    state.clear_undoer();
                    state.store(ui.ctx(), field.id);
                }
            }
            if field.changed() {
                drafts.insert(name.to_string(), text);
            }
            // Also takes up what was typed in a field that was folded away.
            if field.has_focus() {
                None
            } else {
                drafts.remove(name).and_then(|draft| commit(row, &draft))
            }
        }
        Widget::Choice(choices) => {
            let mut picked = row.shown.as_str();
            egui::ComboBox::from_id_salt(name)
                .selected_text(picked)
                .show_ui(ui, |ui| {
                    for &choice in choices {
                        ui.selectable_value(&mut picked, choice, choice);
                    }
                })
                .response
                .labelled_by(label);
            commit(row, picked)
        }
        Widget::Checkbox | Widget::ReadOnly => {
            ui.label(&row.shown).labelled_by(label);
            None
        }
    };
    if !row.unit.is_empty() {
        ui.label(row.unit);
    }
    edit
}

#[cfg(test)]
mod tests;
