//! One engine file open in the editor.

use std::path::{Path, PathBuf};

use rust_engine_sim::ui::telemetry::Loaded;

use crate::check::Report;
use crate::doc::{Document, Edit};
use crate::files::SaveError;
use crate::form::Drafts;

/// A file, its document and what is wrong with it.
#[derive(Debug, Clone)]
pub struct Editor {
    pub path: PathBuf,
    /// From the shipped folder: saved only as a copy.
    pub shipped: bool,
    pub doc: Document,
    /// Of `doc.text()`, made anew after every change.
    pub report: Report,
    pub drafts: Drafts,
    /// What was last read from or written to `path`.
    disk: String,
}

impl Editor {
    /// Reads `path`, which is shipped if it lies under `shipped`.
    pub fn open(path: &Path, shipped: &Path) -> Result<Self, String> {
        let _ = (path, shipped);
        todo!("piece: editor")
    }

    /// Makes `batch` as one undo step and checks the result.
    pub fn edit(&mut self, batch: &[Edit]) -> Result<(), String> {
        let _ = (batch, &self.disk);
        todo!("piece: editor")
    }

    /// Makes every draft an edit of its own, one undo step each, and takes
    /// them all out; one that is no value is dropped, as the form drops it.
    /// [`Self::undo`], [`Self::redo`], [`Self::save`] and [`Self::save_as`]
    /// do this first: a button can report its click before the form has
    /// committed the field just typed in.
    pub fn commit_drafts(&mut self) {
        todo!("piece: editor")
    }

    pub fn undo(&mut self) {
        todo!("piece: editor")
    }

    pub fn redo(&mut self) {
        todo!("piece: editor")
    }

    /// The engine to run; `None` while there are problems.
    pub fn drive(&self) -> Option<Loaded> {
        todo!("piece: editor")
    }

    /// Writes an own file back. A shipped one gives [`SaveError::Shipped`].
    pub fn save(&mut self, shipped: &Path) -> Result<(), SaveError> {
        let _ = shipped;
        todo!("piece: editor")
    }

    /// Writes a copy named `name` in `own` (a new file, `identity.name` set
    /// to `name`, the first line saying where it came from) and goes on
    /// editing that. Returns its path.
    ///
    /// The first line and the name are first put into the saved text only.
    /// Once it is written, the document takes that text as one undo step and
    /// as saved, so undo goes back past a Save As and then shows as unsaved.
    /// A failure leaves the editor as it was.
    pub fn save_as(
        &mut self,
        name: &str,
        own: &Path,
        shipped: &Path,
    ) -> Result<PathBuf, SaveError> {
        let _ = (name, own, shipped);
        todo!("piece: editor")
    }
}

#[cfg(test)]
mod tests;
