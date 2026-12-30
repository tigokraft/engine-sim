//! One engine file open in the editor.

use std::path::{Path, PathBuf};

use rust_engine_sim::bench::path::Path as DocPath;
use rust_engine_sim::ui::telemetry::Loaded;

use crate::check::{check, Report};
use crate::doc::{Document, Edit};
use crate::files::{self, SaveError};
use crate::form::{self, Drafts};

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
        let fail = |why: String| format!("{}: {why}", path.display());
        let disk = std::fs::read_to_string(path).map_err(|why| fail(why.to_string()))?;
        let doc = Document::open(disk.clone()).map_err(fail)?;
        // Compared resolved, so that a link or `..` does not hide the folder.
        let shipped = match (path.canonicalize(), shipped.canonicalize()) {
            (Ok(file), Ok(folder)) => file.starts_with(folder),
            _ => false,
        };
        Ok(Self {
            path: path.to_path_buf(),
            shipped,
            report: check(doc.text()),
            doc,
            drafts: Drafts::new(),
            disk,
        })
    }

    /// Makes `batch` as one undo step and checks the result.
    pub fn edit(&mut self, batch: &[Edit]) -> Result<(), String> {
        self.doc.apply(batch)?;
        self.recheck();
        Ok(())
    }

    /// Makes every draft an edit of its own, one undo step each, and takes
    /// them all out; one that is no value is dropped, as the form drops it.
    /// [`Self::undo`], [`Self::redo`], [`Self::save`] and [`Self::save_as`]
    /// do this first: a button can report its click before the form has
    /// committed the field just typed in.
    pub fn commit_drafts(&mut self) {
        for (path, input) in std::mem::take(&mut self.drafts) {
            // Anew each time: the edit before this one changed the text.
            let edit = form::rows(self.doc.text(), &self.report)
                .iter()
                .find(|row| row.path.to_string() == path)
                .and_then(|row| form::commit(row, &input));
            if let Some(edit) = edit {
                // A row that can be edited is one the document takes.
                let _ = self.edit(&[edit]);
            }
        }
    }

    pub fn undo(&mut self) {
        self.commit_drafts();
        self.doc.undo();
        self.recheck();
    }

    pub fn redo(&mut self) {
        self.commit_drafts();
        self.doc.redo();
        self.recheck();
    }

    /// The engine to run; `None` while there are problems.
    pub fn drive(&self) -> Option<Loaded> {
        self.report.engine.clone()
    }

    /// Writes an own file back. A shipped one gives [`SaveError::Shipped`].
    pub fn save(&mut self, shipped: &Path) -> Result<(), SaveError> {
        self.commit_drafts();
        if self.shipped {
            return Err(SaveError::Shipped);
        }
        files::save(&self.path, self.doc.text(), Some(&self.disk), shipped)?;
        self.disk = self.doc.text().to_string();
        self.doc.mark_saved();
        self.recheck();
        Ok(())
    }

    /// Writes a copy named `name` in `own` (a new file, `identity.name` set
    /// to `name`, the first line saying where it came from) and goes on
    /// editing that. Returns its path.
    ///
    /// The first line and the name are first put into the saved text only.
    /// Once it is written, the document takes that text as one undo step and
    /// as saved, so undo goes back past a Save As and then shows as unsaved.
    /// A failure leaves the editor as it was once the drafts were committed.
    pub fn save_as(
        &mut self,
        name: &str,
        own: &Path,
        shipped: &Path,
    ) -> Result<PathBuf, SaveError> {
        self.commit_drafts();
        let mut copy = self.doc.clone();
        let rename = Edit::Set {
            path: DocPath::parse("identity.name").expect("a path"),
            value: toml_edit::Value::from(name).to_string(),
        };
        copy.apply(&[rename]).map_err(SaveError::Io)?;
        let source = self.path.file_name().unwrap_or_default().to_string_lossy();
        let text = files::own_copy_text(copy.text(), &source);
        // Tried on the copy, so that nothing can refuse it once it is written.
        copy.replace(text.clone()).map_err(SaveError::Io)?;
        let path = files::free_path(own, name);
        files::save(&path, &text, None, shipped)?;

        self.doc.replace(text.clone()).map_err(SaveError::Io)?;
        self.doc.mark_saved();
        self.path.clone_from(&path);
        self.shipped = false;
        self.disk = text;
        self.recheck();
        Ok(path)
    }

    fn recheck(&mut self) {
        self.report = check(self.doc.text());
    }
}

#[cfg(test)]
mod tests;
