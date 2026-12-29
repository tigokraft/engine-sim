//! The plain form: one row for every value in a file.

use std::collections::BTreeMap;

use eframe::egui;
use rust_engine_sim::bench::path::Path;

use crate::check::Report;
use crate::doc::Edit;
use crate::schema::Kind;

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
    let _ = (text, report);
    todo!("piece: form")
}

/// The edit that `input`, typed or picked in `row`, asks for. `None` where
/// the row is read-only, `input` is what is shown, or it is not a value of
/// the row's kind. A float's literal has a point; an integer's has none.
pub fn commit(row: &Row, input: &str) -> Option<Edit> {
    let _ = (row, input);
    todo!("piece: form")
}

/// Draws `rows`, each widget labelled with its path written out, each error
/// under its row, and returns the edits made this frame. A typed value is
/// committed when its field loses focus (Enter does that), not while typing.
pub fn show(ui: &mut egui::Ui, rows: &[Row], drafts: &mut Drafts) -> Vec<Edit> {
    let _ = (ui, rows, drafts);
    todo!("piece: form")
}

#[cfg(test)]
mod tests;
