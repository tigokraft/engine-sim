//! The Engine tab: one engine file open to be changed, saved and driven, and
//! the list of engine files it shares with the bench.

use std::path::{Path, PathBuf};

use eframe::egui::{
    self, Button, ComboBox, Id, Key, KeyboardShortcut, Modal, Modifiers, RichText, TextEdit, Ui,
};
use engine_bench::check::Problem;
use engine_bench::editor::Editor;
use engine_bench::files::{self, Listed, Os, SaveError};
use engine_bench::form::{self, Row};
use engine_bench::live;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::ui::telemetry::{Command, Loaded};

use crate::controls;

/// The engine files, and which of them the engine has been given.
pub struct EngineList {
    /// Where the shipped files are, or the first place searched for them.
    shipped: PathBuf,
    /// The places searched, when none of them is there.
    searched: Vec<PathBuf>,
    /// The user's own folder, or why there is none.
    own: Result<PathBuf, String>,
    entries: Vec<Listed>,
    /// What the engine was last given, until it says that an engine failed.
    loaded: Option<Driven>,
    /// The file last tried, whether it could be run or not.
    tried: Option<PathBuf>,
    /// Which picker is open, so that the folders are read once as it opens.
    open: Option<&'static str>,
}

/// An engine given to the simulation: the file it came from, its name and the
/// text it was made from, which may not be what the file holds.
struct Driven {
    path: PathBuf,
    name: String,
    text: String,
}

impl EngineList {
    pub fn new() -> Self {
        let source = concat!(env!("CARGO_MANIFEST_DIR"), "/../engines");
        let (shipped, searched) = match files::shipped_dir(Path::new("engines"), Path::new(source))
        {
            Ok(folder) => (folder, Vec::new()),
            Err(searched) => (searched[0].clone(), searched),
        };
        let os = if cfg!(target_os = "macos") {
            Os::Mac
        } else {
            Os::Linux
        };
        let own = files::own_dir(os, |name| std::env::var(name).ok());
        let mut list = Self::with_folders(shipped, searched, own, Path::new(source));
        if let Some(first) = EnginePreset::catalogue_file(0) {
            list.running_at_start(Path::new(first));
        }
        list
    }

    /// The list of `shipped` and `own`. `source` is where the program's own
    /// engine files are kept, which no copy may be saved into.
    fn with_folders(
        shipped: PathBuf,
        searched: Vec<PathBuf>,
        own: Option<PathBuf>,
        source: &Path,
    ) -> Self {
        let mut list = Self {
            shipped,
            searched,
            own: own_folder(own, source),
            entries: Vec::new(),
            loaded: None,
            tried: None,
            open: None,
        };
        list.refresh();
        list
    }

    /// Counts `file` as loaded if it is one of the list's: the simulation
    /// starts on the engine read from there, so picking it changes nothing.
    fn running_at_start(&mut self, file: &Path) {
        if file.parent() == Some(self.shipped.as_path()) {
            // Where it cannot be read, a built-in engine stands in, and a
            // pick has something to load.
            let _ = self.load(file);
            self.tried = None;
        }
    }

    /// The name of the file last loaded.
    #[cfg(test)]
    pub fn loaded_file(&self) -> Option<&str> {
        self.loaded.as_ref()?.path.file_name()?.to_str()
    }

    /// Follows the running engine's file to the copy at `to`, if that file is
    /// `from`. The engine keeps the name it was given.
    fn copied(&mut self, from: &Path, to: &Path) {
        if let Some(driven) = &mut self.loaded {
            if driven.path == from {
                driven.path = to.to_path_buf();
            }
        }
    }

    /// Takes what was loaded for gone: after a failure another engine may run.
    pub fn engine_failed(&mut self) {
        self.loaded = None;
    }

    /// Reads the folders again.
    fn refresh(&mut self) {
        // An empty path is no folder, so it lists nothing.
        let own = self.own.as_deref().unwrap_or_else(|_| Path::new(""));
        self.entries = files::list(&self.shipped, own);
    }

    /// The file of the running engine: the one last loaded, without waiting
    /// for the engine to say its name, else the first of `name`, which is all
    /// the engine tells.
    fn running(&self, name: &str) -> Option<&Path> {
        if let Some(driven) = &self.loaded {
            return Some(&driven.path);
        }
        let first = self.entries.iter().find(|entry| entry.name == name)?;
        Some(&first.path)
    }

    /// The file `delta` places from the one last tried, or from the running
    /// one before any was. Stepping from a file that cannot be run goes past it.
    pub fn step(&self, delta: isize, running: &str) -> Option<PathBuf> {
        let place = |path: &Path| self.entries.iter().position(|entry| entry.path == path);
        let count = self.entries.len();
        let from = self
            .tried
            .as_deref()
            .and_then(place)
            .or_else(|| self.running(running).and_then(place))
            // From nowhere, the first step reaches one end of the list.
            .unwrap_or(if delta > 0 {
                count.saturating_sub(1)
            } else {
                0
            });
        let next = controls::step_index(from, delta, count)?;
        Some(self.entries[next].path.clone())
    }

    /// The command that runs the file at `path` as it is on disk, none if
    /// that is what runs already, or why it cannot be run.
    pub fn load(&mut self, path: &Path) -> Result<Option<Command>, String> {
        self.tried = Some(path.to_path_buf());
        let name = file_name(path);
        // The name alone leaves room for the reason on the one line it gets.
        let file = Editor::open(path, &self.shipped)
            .map_err(|why| why.replacen(&path.display().to_string(), &name, 1))?;
        if let Some(engine) = file.drive() {
            let text = file.doc.text();
            // The engine's name is written in the text, so the two say it all.
            let runs = self
                .loaded
                .as_ref()
                .is_some_and(|driven| driven.path == path && driven.text == text);
            return Ok((!runs).then(|| self.give(path, engine, text)));
        }
        let first = file.report.problems.first().map(written);
        Err(format!("{name}: {}", first.unwrap_or_default()))
    }

    /// The command that runs `engine`, made from `text`, the file at `path`'s.
    fn give(&mut self, path: &Path, engine: Loaded, text: &str) -> Command {
        self.tried = Some(path.to_path_buf());
        self.loaded = Some(Driven {
            path: path.to_path_buf(),
            name: engine.0.name.to_string(),
            text: text.to_string(),
        });
        Command::LoadEngine(engine)
    }

    /// A name for a copy of the engine called `name` that no listed engine
    /// has: `My <name>` for a shipped one, then with ` (2)`, ` (3)` and on.
    fn copy_name(&self, name: &str, shipped: bool) -> String {
        let taken = |name: &str| self.entries.iter().any(|entry| entry.name == name);
        // What a shipped engine has in brackets is part of its name, and an
        // own one's number is a copy's only beside the engine it copies.
        let base = if shipped {
            format!("My {name}")
        } else {
            let copied = unnumbered(name).filter(|stem| taken(stem));
            copied.unwrap_or(name).to_string()
        };
        let mut name = base.clone();
        let mut number = 1;
        while taken(&name) {
            number += 1;
            name = format!("{base} ({number})");
        }
        name
    }

    /// The bench's picker, showing the running engine. Returns the file picked.
    pub fn bench_picker(&mut self, ui: &mut Ui, running: &str) -> Option<PathBuf> {
        let current = self.running(running).map(Path::to_path_buf);
        self.picker(ui, "engine", running, current.as_deref())
    }

    fn picker(
        &mut self,
        ui: &mut Ui,
        salt: &'static str,
        text: &str,
        current: Option<&Path>,
    ) -> Option<PathBuf> {
        let mut picked = None;
        let list = ComboBox::from_id_salt(salt)
            .width(200.0)
            .selected_text(text)
            .show_ui(ui, |ui| {
                for entry in &self.entries {
                    let own = if entry.shipped { "" } else { " (own)" };
                    let label = format!("{}{own}", entry.name);
                    let here = current == Some(entry.path.as_path());
                    if ui
                        .selectable_label(here, label)
                        .on_hover_text(entry.path.display().to_string())
                        .clicked()
                    {
                        picked = Some(entry.path.clone());
                    }
                    if let Some(why) = &entry.error {
                        let red = ui.visuals().error_fg_color;
                        let first = why.lines().next().unwrap_or_default();
                        ui.label(RichText::new(first).small().color(red))
                            .on_hover_text(why);
                    }
                }
                self.show_searched(ui);
            });
        if ComboBox::is_open(ui.ctx(), list.response.id) {
            if self.open != Some(salt) {
                self.open = Some(salt);
                self.refresh();
            }
        } else if self.open == Some(salt) {
            self.open = None;
        }
        picked
    }

    /// Says why there is no folder for the user's own engines, and where the
    /// shipped files were looked for, if they were not found.
    fn show_searched(&self, ui: &mut Ui) {
        if let Err(why) = &self.own {
            ui.label(why);
        }
        if self.searched.is_empty() {
            return;
        }
        ui.label("No shipped engines found. Searched:");
        for path in &self.searched {
            ui.label(RichText::new(path.display().to_string()).small());
        }
    }
}

/// `name` without the ` (n)` at its end, such as a copy is given; `None`
/// where it has none.
fn unnumbered(name: &str) -> Option<&str> {
    name.strip_suffix(')')
        .and_then(|rest| rest.rsplit_once(" ("))
        .filter(|(_, n)| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        .map(|(stem, _)| stem)
}

/// The folder the user's own engines are saved in, or why there is none: a
/// copy saved among the program's files would be taken for a shipped one, or
/// write over it. A `source` folder that cannot be found protects nothing.
fn own_folder(own: Option<PathBuf>, source: &Path) -> Result<PathBuf, String> {
    let Some(own) = own else {
        return Err("There is no folder for your own engines: HOME is not set".to_string());
    };
    match source.canonicalize() {
        Ok(source) if resolved(&own).starts_with(&source) => Err(format!(
            "There is no folder for your own engines: {} is inside the program's own {}",
            own.display(),
            source.display()
        )),
        _ => Ok(own),
    }
}

/// `path` made absolute with its links resolved, as far as it exists: the own
/// folder is often not made yet, under a folder that is a link.
fn resolved(path: &Path) -> PathBuf {
    let mut real = PathBuf::new();
    for part in std::path::absolute(path).unwrap_or_default().components() {
        if part == std::path::Component::ParentDir {
            real.pop();
            continue;
        }
        real.push(part);
        if let Ok(target) = real.canonicalize() {
            real = target;
        }
    }
    real
}

/// What waits for the answer about unsaved changes.
enum Next {
    Close,
    Open(PathBuf),
}

/// What the unsaved question was answered with.
enum Answer {
    Save,
    SaveAs,
    Discard,
    Cancel,
}

/// The tab's own state. It outlives a look at the other tab.
#[derive(Default)]
pub struct EngineTab {
    editor: Option<Editor>,
    rows: Vec<Row>,
    /// The text `rows` were made from.
    rows_of: Option<String>,
    /// The name typed for a copy.
    name: String,
    /// The name put there, to tell whether anything was typed over it.
    proposed: String,
    /// What the last action has to say, if it failed.
    message: Option<String>,
    asking: Option<Next>,
    /// Whether the running engine's file has been opened by itself, once.
    started: bool,
    /// Whether the user has let the unsaved changes go and the window closes.
    closing: bool,
}

impl EngineTab {
    /// Whether the unsaved question is showing. It owns the keyboard then.
    pub fn asking(&self) -> bool {
        self.asking.is_some()
    }

    /// Makes what was typed part of the file, before anything looks at it.
    pub fn commit(&mut self) {
        if let Some(editor) = &mut self.editor {
            editor.commit_drafts();
        }
    }

    /// Whether the window has to stay open to ask about unsaved changes.
    pub fn holds_close(&mut self, screenshot: bool) -> bool {
        if self.closing || !self.unsaved(screenshot) {
            return false;
        }
        self.asking = Some(Next::Close);
        true
    }

    fn unsaved(&mut self, screenshot: bool) -> bool {
        self.commit();
        let dirty = self.editor.as_ref().is_some_and(|e| e.doc.is_dirty());
        live::must_ask(dirty, screenshot)
    }

    /// Opens the file at `path`, just picked on the bench, if nothing is
    /// lost by it: no step to undo or redo, and no name typed for a copy.
    pub fn follow(&mut self, path: &Path, list: &EngineList) {
        // This leaves no drafts behind.
        self.commit();
        let history = self.editor.as_ref().is_some_and(|e| e.doc.has_history());
        if !history && self.name == self.proposed {
            self.open(path, list);
        }
    }

    /// Opens the file at `path`, or says why not and keeps the one open.
    fn open(&mut self, path: &Path, list: &EngineList) {
        match Editor::open(path, &list.shipped) {
            Ok(editor) => {
                self.editor = Some(editor);
                self.message = None;
                self.remake_rows();
                self.propose_name(list);
            }
            Err(why) => self.message = Some(why),
        }
    }

    /// Puts a name for a copy of the open file in the field.
    fn propose_name(&mut self, list: &EngineList) {
        let shipped = self.editor.as_ref().is_some_and(|e| e.shipped);
        self.proposed = list.copy_name(&self.engine_name(), shipped);
        self.name.clone_from(&self.proposed);
    }

    /// The engine's name in the open file, else the file's.
    fn engine_name(&self) -> String {
        let row = self
            .rows
            .iter()
            .find(|row| row.path.to_string() == "identity.name");
        match (row, &self.editor) {
            (Some(row), _) => row.shown.clone(),
            (None, Some(editor)) => file_name(&editor.path),
            (None, None) => String::new(),
        }
    }

    /// Makes the form's rows anew if the text is no longer theirs.
    fn remake_rows(&mut self) {
        let Some(editor) = &self.editor else {
            return;
        };
        let text = editor.doc.text();
        if self.rows_of.as_deref() != Some(text) {
            self.rows = form::rows(text, &editor.report);
            self.rows_of = Some(text.to_string());
        }
    }

    fn save(&mut self, list: &mut EngineList) -> bool {
        let Some(editor) = &mut self.editor else {
            return false;
        };
        let saved = editor.save(&list.shipped);
        self.saved(saved, list)
    }

    fn save_as(&mut self, list: &mut EngineList) -> bool {
        let (Some(editor), Ok(own)) = (&mut self.editor, &list.own) else {
            return false;
        };
        let from = editor.path.clone();
        let saved = editor.save_as(self.name.trim(), own, &list.shipped);
        if let Ok(to) = &saved {
            list.copied(&from, to);
        }
        let done = self.saved(saved.map(|_| ()), list);
        if done {
            self.remake_rows();
            self.propose_name(list);
        }
        done
    }

    /// Reports a save. Whether it was one.
    fn saved(&mut self, result: Result<(), SaveError>, list: &mut EngineList) -> bool {
        self.message = result.err().map(|why| refusal(&why));
        list.refresh();
        self.message.is_none()
    }

    /// Draws the tab. `running` is the running engine's name.
    pub fn show(
        &mut self,
        ui: &mut Ui,
        list: &mut EngineList,
        running: &str,
        screenshot: bool,
        commands: &mut Vec<Command>,
    ) {
        if self.editor.is_none() && !self.started {
            if let Some(path) = list.running(running).map(Path::to_path_buf) {
                self.started = true;
                self.open(&path, list);
            }
        }
        list.show_searched(ui);
        self.running_line(ui, list, running, screenshot);
        self.file_line(ui, list, screenshot);
        self.buttons(ui, list, commands);
        if let Some(message) = &self.message {
            ui.colored_label(ui.visuals().error_fg_color, message);
        }
        self.remake_rows();
        let Some(editor) = &mut self.editor else {
            ui.label("No engine file is open.");
            return;
        };
        let report = &editor.report;
        form::problems(ui, &report.problems, &report.warnings, editor.doc.text());
        ui.separator();
        // A bar of its own width, as a floating one covers the units.
        ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
        // Each on its own, so that each is its own undo step.
        for edit in form::show(ui, &self.rows, &report.problems, &mut editor.drafts) {
            self.message = editor.edit(&[edit]).err();
        }
    }

    /// Says that another file runs than the one open, and offers it. Worked
    /// out each time, as either may change.
    fn running_line(&mut self, ui: &mut Ui, list: &EngineList, running: &str, screenshot: bool) {
        let Some(editor) = &self.editor else {
            return;
        };
        let Some(path) = list.running(running).filter(|path| *path != editor.path) else {
            return;
        };
        let name = list.loaded.as_ref().map_or(running, |driven| &driven.name);
        let mut wanted = false;
        ui.horizontal_wrapped(|ui| {
            let text = RichText::new(format!("Running: {name}")).color(ui.visuals().warn_fg_color);
            ui.label(text).on_hover_text(path.display().to_string());
            wanted = ui.button("Open it").clicked();
        });
        if wanted {
            let path = path.to_path_buf();
            self.ask_or_open(path, list, screenshot);
        }
    }

    /// Opens the file at `path`, asking first if changes would be lost.
    fn ask_or_open(&mut self, path: PathBuf, list: &EngineList, screenshot: bool) {
        if self.unsaved(screenshot) {
            self.asking = Some(Next::Open(path));
        } else {
            self.open(&path, list);
        }
    }

    /// The picker, and what is open.
    fn file_line(&mut self, ui: &mut Ui, list: &mut EngineList, screenshot: bool) {
        let mut picked = None;
        ui.horizontal(|ui| {
            let current = self.editor.as_ref().map(|editor| editor.path.clone());
            let text = if current.is_some() {
                self.engine_name()
            } else {
                "Open an engine".to_string()
            };
            picked = list.picker(ui, "engine file", &text, current.as_deref());
            let Some(editor) = &self.editor else {
                return;
            };
            let kind = if editor.shipped { "shipped" } else { "own" };
            let changed = if editor.doc.is_dirty() || !editor.drafts.is_empty() {
                ", not saved"
            } else {
                ""
            };
            let line = format!("{} ({kind}{changed})", file_name(&editor.path));
            ui.add(egui::Label::new(line).truncate())
                .on_hover_text(editor.path.display().to_string());
        });
        if let Some(path) = picked {
            self.ask_or_open(path, list, screenshot);
        }
    }

    fn buttons(&mut self, ui: &mut Ui, list: &mut EngineList, commands: &mut Vec<Command>) {
        let Some(editor) = &mut self.editor else {
            return;
        };
        let shipped = editor.shipped;
        let (mut save, mut save_as) = (false, false);
        ui.horizontal_wrapped(|ui| {
            // What is typed may be what mends the file, so it is tried first.
            let ready = editor.report.problems.is_empty() || !editor.drafts.is_empty();
            if ui
                .add_enabled(ready, Button::new("Drive"))
                .on_hover_text("Run this engine as it is here, saved or not")
                .on_disabled_hover_text("The problems below stop it")
                .clicked()
            {
                editor.commit_drafts();
                if let Some(engine) = editor.drive() {
                    commands.push(list.give(&editor.path, engine, editor.doc.text()));
                }
            }
            let (undo, redo) = undo_keys(ui, self.asking.is_some());
            if ui.button("Undo").on_hover_text("Ctrl+Z").clicked() || undo {
                editor.undo();
            }
            if ui.button("Redo").on_hover_text("Ctrl+Shift+Z").clicked() || redo {
                editor.redo();
            }
            save = ui
                .add_enabled(!shipped, Button::new("Save"))
                .on_disabled_hover_text("A shipped file is kept as it is: use Save As")
                .clicked();
            save_as = copy_line(ui, &mut self.name, list.own.as_ref().err());
        });
        if save {
            self.save(list);
        }
        if save_as {
            self.save_as(list);
        }
    }

    /// Draws the unsaved question while there is one, and does what it is
    /// answered. Whether the window may close now.
    pub fn question(&mut self, ctx: &egui::Context, list: &mut EngineList) -> bool {
        let (Some(_), Some(editor)) = (&self.asking, &self.editor) else {
            return false;
        };
        let shipped = editor.shipped;
        let name = self.engine_name();
        let mut answer = None;
        let modal = Modal::new(Id::new("unsaved")).show(ctx, |ui| {
            ui.set_width(380.0);
            ui.label(RichText::new(format!("{name} has unsaved changes.")).strong());
            if shipped {
                ui.label("It is a shipped engine, so they are saved as a copy.");
            }
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                if shipped {
                    if copy_line(ui, &mut self.name, list.own.as_ref().err()) {
                        answer = Some(Answer::SaveAs);
                    }
                } else if ui.button("Save").clicked() {
                    answer = Some(Answer::Save);
                }
                if ui.button("Discard").clicked() {
                    answer = Some(Answer::Discard);
                }
                if ui.button("Cancel").clicked() {
                    answer = Some(Answer::Cancel);
                }
            });
        });
        if answer.is_none() && modal.should_close() {
            answer = Some(Answer::Cancel);
        }
        let Some(answer) = answer else {
            return false;
        };
        let next = self.asking.take();
        // A failed save keeps the file open; the tab says why.
        let go_on = match answer {
            Answer::Save => self.save(list),
            Answer::SaveAs => self.save_as(list),
            Answer::Discard => true,
            Answer::Cancel => false,
        };
        match next {
            Some(Next::Open(path)) if go_on => self.open(&path, list),
            Some(Next::Close) if go_on => self.closing = true,
            _ => {}
        }
        self.closing
    }
}

/// The name for a copy and the button that saves it. Whether it was clicked.
fn copy_line(ui: &mut Ui, name: &mut String, no_folder: Option<&String>) -> bool {
    let has_folder = no_folder.is_none();
    let field = TextEdit::singleline(name)
        .desired_width(150.0)
        .hint_text("name of the copy");
    ui.add_enabled(has_folder, field);
    let why = no_folder.map_or("Give the copy a name", String::as_str);
    ui.add_enabled(
        has_folder && !name.trim().is_empty(),
        Button::new("Save As"),
    )
    .on_disabled_hover_text(why)
    .clicked()
}

/// Whether the undo or the redo keys were pressed. A text field that is being
/// typed in has its own.
fn undo_keys(ui: &Ui, asking: bool) -> (bool, bool) {
    if asking || ui.ctx().egui_wants_keyboard_input() {
        return (false, false);
    }
    const UNDO: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Z);
    const REDO: KeyboardShortcut =
        KeyboardShortcut::new(Modifiers::COMMAND.plus(Modifiers::SHIFT), Key::Z);
    ui.input_mut(|input| {
        // Redo first: the undo keys also match with shift held.
        let redo = input.consume_shortcut(&REDO);
        (input.consume_shortcut(&UNDO), redo)
    })
}

/// A problem with where it is.
fn written(problem: &Problem) -> String {
    let path = problem.path.as_ref().map(ToString::to_string);
    let place = path.filter(|path| !path.is_empty());
    let place = place.unwrap_or_else(|| "whole file".to_string());
    format!("{place}: {}", problem.message)
}

fn refusal(why: &SaveError) -> String {
    match why {
        SaveError::Shipped => {
            "Not saved: this file is shipped with the program. Use Save As.".to_string()
        }
        SaveError::ChangedOutside => "Not saved: the file was changed outside this window. \
             Use Save As to keep both."
            .to_string(),
        SaveError::Exists => {
            "Not saved: a file of that name has just appeared. Try again.".to_string()
        }
        SaveError::Io(why) => format!("Not saved: {why}"),
    }
}

fn file_name(path: &Path) -> String {
    let name = path.file_name().unwrap_or_default();
    name.to_string_lossy().into_owned()
}

#[cfg(test)]
pub(crate) mod tests;
