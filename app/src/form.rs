//! The plain form: one row for every value in a file.

use std::collections::BTreeMap;

use eframe::egui::{self, CollapsingHeader, Label, RichText, TextEdit};
use rust_engine_sim::bench::path::{Path, Seg};
use toml_edit::{DocumentMut, Item, TableLike, Value};

use crate::check::{Problem, Report};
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

/// Room kept right of the fields for the units.
const UNIT_WIDTH: f32 = 48.0;

/// Where the form's columns end, the same however deep a row is folded.
#[derive(Clone, Copy)]
struct Columns {
    label_end: f32,
    field_end: f32,
}

impl Columns {
    fn new(ui: &egui::Ui) -> Self {
        let (left, width) = (ui.cursor().left(), ui.available_width());
        Self {
            label_end: left + 0.4 * width,
            field_end: left + width - UNIT_WIDTH - ui.spacing().item_spacing.x,
        }
    }
}

/// Draws `rows`, grouped by top table and, in the pipework, by part; each
/// widget labelled with its name, each error under its row. Returns the edits
/// made this frame. A typed value is committed when its field loses focus
/// (Enter does that), not while typing. `problems` marks the headers too, as
/// some, a missing key among them, have no row to say them.
pub fn show(
    ui: &mut egui::Ui,
    rows: &[Row],
    problems: &[Problem],
    drafts: &mut Drafts,
) -> Vec<Edit> {
    let mut made = Vec::new();
    let sections: Vec<&[Row]> = rows
        .chunk_by(|a, b| a.path.segments().first() == b.path.segments().first())
        .collect();
    let area = egui::ScrollArea::vertical().auto_shrink(false);
    area.show(ui, |ui| {
        let columns = Columns::new(ui);
        for section in &sections {
            let Some(Seg::Key(top)) = section[0].path.segments().first() else {
                continue;
            };
            // A lone section has nothing to be folded away from.
            let under = &section[0].path.segments()[..1];
            header(ui, top, top, wrong(section, under, problems))
                .default_open(sections.len() == 1)
                .show(ui, |ui| {
                    for group in section.chunk_by(|a, b| a.name.part == b.name.part) {
                        let part = &group[0].name.part;
                        // What belongs to no part of its own is not folded.
                        if part.segments().len() < 2 {
                            fields(ui, group, columns, drafts, &mut made);
                            continue;
                        }
                        let marked = wrong(group, part.segments(), problems);
                        header(ui, &group[0].name.title, &part.to_string(), marked)
                            .show(ui, |ui| fields(ui, group, columns, drafts, &mut made));
                    }
                });
        }
    });
    made
}

/// Whether one of `rows` has something wrong, or a problem lies `under` the
/// header they are folded into.
fn wrong(rows: &[Row], under: &[Seg], problems: &[Problem]) -> bool {
    let under = |problem: &Problem| {
        let path = problem.path.as_ref();
        path.is_some_and(|path| path.segments().starts_with(under))
    };
    rows.iter().any(|row| row.error.is_some()) || problems.iter().any(under)
}

/// A folding header, marked where `wrong`. `id` keeps it open or closed
/// whatever its text.
fn header(ui: &egui::Ui, title: &str, id: &str, wrong: bool) -> CollapsingHeader {
    let text = if wrong {
        RichText::new(format!("{title} (problem)")).color(ui.visuals().error_fg_color)
    } else {
        RichText::new(title)
    };
    CollapsingHeader::new(text).id_salt(id)
}

fn fields(
    ui: &mut egui::Ui,
    rows: &[Row],
    columns: Columns,
    drafts: &mut Drafts,
    made: &mut Vec<Edit>,
) {
    for row in rows {
        let key = row.path.to_string();
        ui.push_id(&key, |ui| {
            ui.horizontal(|ui| made.extend(widget(ui, row, &key, columns, drafts)));
            if let Some(error) = &row.error {
                ui.colored_label(ui.visuals().error_fg_color, error);
            }
        });
    }
}

/// Lists every problem and warning with where it is; the rows show only those
/// that sit on a value. `text` is the file's, and nothing is drawn where there
/// is nothing wrong.
pub fn problems(ui: &mut egui::Ui, problems: &[Problem], warnings: &[Problem], text: &str) {
    if problems.is_empty() && warnings.is_empty() {
        return;
    }
    // A file that cannot be read has no names, only the keys.
    let file = text.parse::<DocumentMut>().unwrap_or_default();
    let (red, amber) = (ui.visuals().error_fg_color, ui.visuals().warn_fg_color);
    ui.label(format!(
        "Problems: {}, warnings: {}",
        problems.len(),
        warnings.len()
    ));
    egui::ScrollArea::vertical()
        .id_salt("problems")
        .max_height(110.0)
        .auto_shrink([false, true])
        .show(ui, |ui| {
            for (list, colour) in [(problems, red), (warnings, amber)] {
                for problem in list {
                    let path = problem.path.as_ref();
                    let place = match path.filter(|path| !path.segments().is_empty()) {
                        Some(path) => format!("{} ({path})", parts::name(path, &file).full()),
                        None => "whole file".to_string(),
                    };
                    ui.colored_label(colour, format!("{place}: {}", problem.message));
                }
            }
        });
}

/// Draws one row's name, widget and unit, and returns its edit.
fn widget(
    ui: &mut egui::Ui,
    row: &Row,
    name: &str,
    columns: Columns,
    drafts: &mut Drafts,
) -> Option<Edit> {
    let label = name_column(ui, row, columns);
    let width = columns.field_end - ui.cursor().left();
    let edit = match row.widget {
        Widget::Number | Widget::Text => {
            let mut text = drafts.get(name).unwrap_or(&row.shown).clone();
            let line = TextEdit::singleline(&mut text).desired_width(width);
            let field = ui.add(line).labelled_by(label);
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
                .width(width)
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
        Widget::Checkbox => {
            let mut on = row.shown == "true";
            let tick = ui.checkbox(&mut on, "");
            // Its own empty text would hide the name from a screen reader.
            ui.ctx()
                .accesskit_node_builder(tick.id, |node| node.clear_label());
            let changed = tick.labelled_by(label).changed();
            changed.then(|| commit(row, &on.to_string())).flatten()
        }
        Widget::ReadOnly => {
            // As wide as a field, so the unit stays in its column.
            column(ui, width, |ui| {
                ui.add(Label::new(&row.shown).truncate()).labelled_by(label)
            });
            None
        }
    };
    if !row.unit.is_empty() {
        ui.label(row.unit);
    }
    edit
}

/// Draws what `add` draws in a column `width` wide.
fn column<R>(ui: &mut egui::Ui, width: f32, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let size = egui::vec2(width.max(0.0), ui.spacing().interact_size.y);
    let layout = egui::Layout::left_to_right(egui::Align::Center);
    ui.allocate_ui_with_layout(size, layout, |ui| {
        ui.set_min_width(size.x);
        add(ui)
    })
    .inner
}

/// The row's name, cut short where the column is too narrow.
fn name_column(ui: &mut egui::Ui, row: &Row, columns: Columns) -> egui::Id {
    let width = columns.label_end - ui.cursor().left();
    column(ui, width, |ui| {
        let full = &row.name.label;
        let font = egui::TextStyle::Body.resolve(ui.style());
        let text = shortened(full, |text| {
            let line =
                ui.painter()
                    .layout_no_wrap(text.to_string(), font.clone(), egui::Color32::WHITE);
            line.size().x <= width
        });
        let label = Label::new(text).truncate().show_tooltip_when_elided(false);
        let id = ui.add(label).on_hover_text(explained(row)).id;
        // A screen reader has no column to fit the name into.
        ui.ctx()
            .accesskit_node_builder(id, |node| node.set_value(full.as_str()));
        id
    })
}

/// `label`, or as much of its end as `fits`: the tables it starts with are
/// shared by the rows around it, its end is what tells them apart.
fn shortened(label: &str, fits: impl Fn(&str) -> bool) -> String {
    if fits(label) {
        return label.to_string();
    }
    let mut short = label.to_string();
    for (at, comma) in label.match_indices(", ") {
        short = format!("\u{2026}{}", &label[at + comma.len()..]);
        if fits(&short) {
            break;
        }
    }
    short
}

/// The schema's whole text for the row, and its key in the file.
fn explained(row: &Row) -> String {
    if row.name.help.is_empty() {
        row.path.to_string()
    } else {
        format!("{}\n{}", row.name.help, row.path)
    }
}

#[cfg(test)]
mod tests;
