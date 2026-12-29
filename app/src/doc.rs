//! An engine file as it is being edited: its text, and every text before it.
//!
//! The text is the only truth. A changed value's line says so, in exactly
//! these forms, which are written into the user's own files and must not
//! change:
//!
//! - a value with the comment `# X` becomes `<new> # [user], was <old> X`,
//!   and one with none `<new> # [user], was <old>`, `<old>` being the value's
//!   literal text as it was (`0.0920` stays `0.0920`);
//! - the spaces before an existing `#` are kept, and a new comment gets one;
//! - a comment already starting `# [user]` is left as it is;
//! - setting a value back to `<old>`, compared as numbers, restores the
//!   literal and the comment byte for byte;
//! - an element of a one-line array marks the whole array, once, with the
//!   whole array as `<old>`;
//! - an element of an array over several lines puts `# [user]` after the
//!   opening `[` (`# [user] X` where the line had `# X`);
//! - nothing under `[identity]` is marked;
//! - an inline table is refused.

use rust_engine_sim::bench::path::Path;
use toml_edit::DocumentMut;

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
    /// Takes `text` as saved. Refuses what is not TOML.
    pub fn open(text: String) -> Result<Self, String> {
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
        let _ = (batch, &mut self.undone, &mut self.redone);
        todo!("piece: document")
    }

    /// Takes `text`, which must be TOML, as the committed text, as one undo
    /// step made like [`Self::apply`]'s: how a save that rewrote the text
    /// hands it back. Whether the text changed.
    pub fn replace(&mut self, text: String) -> Result<bool, String> {
        let _ = text;
        todo!("piece: document")
    }

    /// Shows `batch` made on the committed text, without keeping it: each call
    /// starts from the committed text again, and no undo step is made.
    pub fn preview(&mut self, batch: &[Edit]) -> Result<(), String> {
        let _ = batch;
        todo!("piece: document")
    }

    pub fn cancel_preview(&mut self) {
        self.preview = None;
    }

    /// Goes back one step; whether there was one.
    pub fn undo(&mut self) -> bool {
        todo!("piece: document")
    }

    /// Takes back the last [`Self::undo`]; whether there was one.
    pub fn redo(&mut self) -> bool {
        todo!("piece: document")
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

#[cfg(test)]
mod tests;
