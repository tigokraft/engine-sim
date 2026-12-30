use std::sync::atomic::{AtomicU32, Ordering};

use egui::accesskit::Role;
use egui_kittest::kittest::Queryable;
use egui_kittest::Harness;

use super::*;

const ENGINE: &str = include_str!("../../../engines/inline_4.toml");

/// The text of an engine called `name`.
pub(crate) fn engine(name: &str) -> String {
    ENGINE.replacen("\"Inline-4\"", &format!("\"{name}\""), 1)
}

/// A folder of its own for one test, gone again with it.
pub(crate) struct Folder(pub PathBuf);

impl Folder {
    pub fn new() -> Self {
        static COUNT: AtomicU32 = AtomicU32::new(0);
        let number = COUNT.fetch_add(1, Ordering::Relaxed);
        let name = format!("engine-tab-{}-{number}", std::process::id());
        let path = std::env::temp_dir().join(name);
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(path.join("shipped")).expect("a folder");
        std::fs::create_dir_all(path.join("own")).expect("a folder");
        Self(path)
    }
}

impl Folder {
    /// Writes a shipped engine called `name` and returns its path.
    pub fn shipped(&self, file: &str, name: &str) -> PathBuf {
        let path = self.0.join("shipped").join(file);
        std::fs::write(&path, engine(name)).expect("written");
        path
    }

    pub fn own(&self, file: &str, name: &str) -> PathBuf {
        let path = self.0.join("own").join(file);
        std::fs::write(&path, engine(name)).expect("written");
        path
    }

    /// The list of the two folders.
    pub fn list(&self) -> EngineList {
        let (shipped, own) = (self.0.join("shipped"), self.0.join("own"));
        EngineList::with_folders(shipped, Vec::new(), Some(own), &self.0.join("sources"))
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Wrong version: the two folders are compared as written, so a link to the
/// program's files, or a folder under one, is taken for the user's own.
#[test]
fn an_own_folder_among_the_shipped_sources_is_no_own_folder() {
    let root = Folder::new();
    let source = root.0.join("shipped");
    let link = root.0.join("link");
    std::os::unix::fs::symlink(&source, &link).expect("a link");
    let roundabout = root.0.join("own/../shipped");
    for own in [
        source.clone(),
        link.clone(),
        link.join("not/made/yet"),
        roundabout,
    ] {
        let why = own_folder(Some(own.clone()), &source).expect_err("refused");
        assert!(why.contains("inside"), "{own:?}: {why}");
    }
    let own = root.0.join("own");
    assert_eq!(own_folder(Some(own.clone()), &source), Ok(own));
    // With no sources to protect, nothing is refused.
    let missing = root.0.join("no such folder");
    let own = missing.join("engines");
    assert_eq!(own_folder(Some(own.clone()), &missing), Ok(own));
    assert!(own_folder(None, &source).is_err());
}

/// A tab and its list in a window, and the commands they have given.
struct Window {
    tab: EngineTab,
    list: EngineList,
    running: &'static str,
    commands: Vec<Command>,
}

type Shown = Harness<'static, Window>;

/// The tab, with nothing open yet, while an engine called `running` runs.
fn window(list: EngineList, running: &'static str) -> Shown {
    let state = Window {
        tab: EngineTab::default(),
        list,
        running,
        commands: Vec::new(),
    };
    let mut window = Harness::builder()
        .with_size(egui::vec2(960.0, 640.0))
        .build_ui_state(
            |ui, w: &mut Window| {
                w.tab
                    .show(ui, &mut w.list, w.running, false, &mut w.commands);
                w.tab.question(ui.ctx(), &mut w.list);
            },
            state,
        );
    window.run();
    window
}

fn click(window: &mut Shown, label: &str) {
    window.get_by_label(label).click();
    window.run();
}

/// Types `text` over the form's limiter speed and leaves the focus there.
fn type_redline(window: &mut Shown, text: &str) {
    click(window, "block");
    let field = window.get_by_role_and_label(Role::TextInput, "Limiter speed");
    field.focus();
    window.run();
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    window.event(egui::Event::Text(text.to_string()));
    window.run();
}

/// What the command's engine is called and where its limiter is.
fn driven(command: &Command) -> (&str, f64) {
    match command {
        Command::LoadEngine(engine) => (engine.0.name, engine.0.redline),
        other => panic!("not an engine: {other:?}"),
    }
}

/// Wrong version: a pick is compared by its path alone, so a file changed on
/// disk, or driven with changes that were never saved, cannot be loaded again.
#[test]
fn a_repeated_pick_loads_only_what_does_not_run() {
    let folder = Folder::new();
    let path = folder.shipped("a.toml", "Alpha");
    let mut list = folder.list();
    assert!(list.load(&path).expect("a file").is_some());
    assert!(list.load(&path).expect("a file").is_none());

    let changed = format!("{}# changed outside\n", engine("Alpha"));
    std::fs::write(&path, changed).expect("written");
    assert!(list.load(&path).expect("a file").is_some());

    list.engine_failed();
    assert!(list.load(&path).expect("a file").is_some());
}

#[test]
fn a_pick_after_driving_unsaved_changes_loads_the_file() {
    let folder = Folder::new();
    let path = folder.shipped("a.toml", "Alpha");
    let mut list = folder.list();
    list.load(&path).expect("a file");
    let mut window = window(list, "Alpha");
    type_redline(&mut window, "5000");
    click(&mut window, "Drive");
    let commands = &window.state().commands;
    assert_eq!(commands.len(), 1);
    assert_eq!(driven(&commands[0]), ("Alpha", 5000.0));

    let command = window.state_mut().list.load(&path).expect("a file");
    let command = command.expect("the file is not what runs");
    assert_ne!(driven(&command).1, 5000.0);
}

/// Wrong version: the engine running at startup is not counted as loaded, so
/// picking it starts it over.
#[test]
fn the_engine_running_at_startup_is_not_loaded_again() {
    let folder = Folder::new();
    let first = folder.shipped("a.toml", "Alpha");
    let other = folder.own("a.toml", "Alpha");
    let mut list = folder.list();
    list.running_at_start(&other);
    assert!(list.loaded.is_none(), "not a file the simulation reads");
    list.running_at_start(&first);
    assert!(list.load(&first).expect("a file").is_none());
}

/// The name the tab proposes for a copy of the file at `path`.
fn proposed(window: &mut Shown, path: &Path) -> String {
    let state = window.state_mut();
    state.list.refresh();
    state.tab.open(path, &state.list);
    window.run();
    window.state().tab.name.clone()
}

/// Wrong version: every file is proposed as `My <name>`, a second copy
/// stacks a number on the first one's, or any digits at the end are cut.
#[test]
fn a_copy_is_proposed_under_a_name_that_is_free() {
    let folder = Folder::new();
    let shipped = folder.shipped("x.toml", "X");
    let porsche = folder.shipped("p.toml", "911");
    let bracket = folder.shipped("v.toml", "Alpha (V8)");
    let mut window = window(folder.list(), "none");
    assert_eq!(proposed(&mut window, &shipped), "My X");
    assert_eq!(proposed(&mut window, &porsche), "My 911");
    assert_eq!(proposed(&mut window, &bracket), "My Alpha (V8)");

    let own = folder.own("x.toml", "My X");
    assert_eq!(proposed(&mut window, &shipped), "My X (2)");
    assert_eq!(proposed(&mut window, &own), "My X (2)");
}

#[test]
fn a_second_save_as_does_not_stack_numbers() {
    let folder = Folder::new();
    let own = folder.own("x.toml", "X");
    let mut window = window(folder.list(), "none");
    assert_eq!(proposed(&mut window, &own), "X (2)");
    click(&mut window, "Save As");
    assert_eq!(window.state().tab.name, "X (3)");
    click(&mut window, "Save As");
    assert_eq!(window.state().tab.name, "X (4)");
    let names: Vec<&str> = window
        .state()
        .list
        .entries
        .iter()
        .map(|e| &*e.name)
        .collect();
    assert_eq!(names.len(), 3, "{names:?}");
    for name in ["X", "X (2)", "X (3)"] {
        assert!(names.contains(&name), "{names:?}");
    }
}

/// The file the tab has open, and the text it holds.
fn open_file(window: &Shown) -> (PathBuf, String) {
    let editor = window.state().tab.editor.as_ref().expect("a file open");
    (editor.path.clone(), editor.doc.text().to_string())
}

/// Picks `path` on the bench, as its list and keys do.
fn follow(window: &mut Shown, path: &Path) {
    let state = window.state_mut();
    state.tab.follow(path, &state.list);
    window.run();
}

/// An own file open and nothing done to it, and another to pick.
fn two_files() -> (Folder, PathBuf, PathBuf) {
    let folder = Folder::new();
    let first = folder.own("a.toml", "Alpha");
    let second = folder.own("b.toml", "Beta");
    (folder, first, second)
}

/// Wrong version: a pick opens whatever the tab holds, or `is_dirty` alone
/// is asked, and a saved file's undo history, or one undone to the start
/// with its redo, is dropped.
#[test]
fn a_pick_leaves_a_tab_with_a_history() {
    let (folder, first, second) = two_files();
    for done in ["edited", "saved", "undone"] {
        std::fs::write(&first, engine("Alpha")).expect("written");
        let mut window = window(folder.list(), "Alpha");
        type_redline(&mut window, "5000");
        click(&mut window, "Undo");
        click(&mut window, "Redo");
        match done {
            "saved" => click(&mut window, "Save"),
            "undone" => click(&mut window, "Undo"),
            _ => {}
        }
        let before = open_file(&window);
        assert_eq!(before.0, first, "{done}");
        follow(&mut window, &second);
        assert_eq!(open_file(&window), before, "{done}");
    }
}

/// Wrong version: the pick is made before what was typed is committed, so
/// the file looks untouched.
#[test]
fn a_pick_keeps_what_is_still_being_typed() {
    let (folder, first, second) = two_files();
    let mut window = window(folder.list(), "Alpha");
    type_redline(&mut window, "5000");
    let editor = window.state().tab.editor.as_ref().expect("a file open");
    assert!(!editor.doc.has_history() && !editor.drafts.is_empty());
    follow(&mut window, &second);
    let (path, text) = open_file(&window);
    assert_eq!(path, first);
    assert!(text.contains("redline = 5000.0"), "{text}");
}

/// Wrong version: the name typed for a copy is written over.
#[test]
fn a_pick_keeps_a_typed_name_for_a_copy() {
    let (folder, first, second) = two_files();
    let mut window = window(folder.list(), "Alpha");
    window.state_mut().tab.name = "Mine".to_string();
    follow(&mut window, &second);
    assert_eq!(open_file(&window).0, first);
    assert_eq!(window.state().tab.name, "Mine");
    // With the proposed name back, there is nothing to lose.
    let proposed = window.state().tab.proposed.clone();
    window.state_mut().tab.name = proposed;
    follow(&mut window, &second);
    assert_eq!(open_file(&window).0, second);
}

/// Wrong version: the line is kept from the last pick, so it stays after the
/// tab's file is driven, or "Open it" drops unsaved changes unasked.
#[test]
fn another_engine_running_is_said_until_the_tab_file_is_driven() {
    let folder = Folder::new();
    let first = folder.shipped("a.toml", "Alpha");
    let second = folder.shipped("b.toml", "Beta");
    let mut window = window(folder.list(), "Alpha");
    assert!(window.query_by_label_contains("Running:").is_none());
    type_redline(&mut window, "5000");
    // Picked while the tab has something to lose.
    let state = window.state_mut();
    state.list.load(&second).expect("a file");
    state.tab.follow(&second, &state.list);
    window.run();
    window.get_by_label("Running: Beta");
    click(&mut window, "Open it");
    window.get_by_label_contains("has unsaved changes");
    assert_eq!(open_file(&window).0, first);
    click(&mut window, "Cancel");
    assert!(open_file(&window).1.contains("redline = 5000.0"));

    click(&mut window, "Drive");
    assert!(window.query_by_label_contains("Running:").is_none());
}

/// Wrong version: the running file stays the one before the copy, so the tab
/// says the engine just driven is another one.
#[test]
fn a_copy_of_the_running_file_is_not_another_engine() {
    let folder = Folder::new();
    folder.shipped("a.toml", "Alpha");
    let mut window = window(folder.list(), "Alpha");
    type_redline(&mut window, "5000");
    click(&mut window, "Drive");
    click(&mut window, "Save As");
    let (path, _) = open_file(&window);
    assert_eq!(path, folder.0.join("own").join("my_alpha.toml"));
    assert!(window.query_by_label_contains("Running:").is_none());
}

/// Wrong version: Drive sends the file without what is still being typed.
#[test]
fn drive_sends_what_is_still_being_typed() {
    let folder = Folder::new();
    folder.shipped("a.toml", "Alpha");
    let mut window = window(folder.list(), "Alpha");
    type_redline(&mut window, "5000");
    click(&mut window, "Drive");
    let commands = &window.state().commands;
    assert_eq!(commands.len(), 1);
    assert_eq!(driven(&commands[0]), ("Alpha", 5000.0));
}

/// Wrong version: the tab's own list opens the file picked over unsaved
/// changes.
#[test]
fn opening_another_file_over_changes_asks_first() {
    let (folder, first, _) = two_files();
    let mut window = window(folder.list(), "Alpha");
    type_redline(&mut window, "5000");
    window
        .get_all_by_role(Role::ComboBox)
        .next()
        .expect("the picker")
        .click();
    window.run();
    click(&mut window, "Beta (own)");
    window.get_by_label("Alpha has unsaved changes.");
    let (path, text) = open_file(&window);
    assert_eq!(path, first);
    assert!(text.contains("redline = 5000.0"), "{text}");
}

/// Wrong version: the file loaded waits for the engine to say its name, so a
/// tab first looked at before that opens the engine before it, for good.
#[test]
fn a_tab_first_opened_takes_the_file_last_loaded() {
    let (folder, _, second) = two_files();
    let mut list = folder.list();
    list.load(&second).expect("a file");
    let window = window(list, "Alpha");
    assert_eq!(open_file(&window).0, second);
}

/// Wrong version: any number in brackets at the end of a name is taken for a
/// copy's, so a model's own is cut from it.
#[test]
fn a_number_that_is_part_of_a_name_stays() {
    let folder = Folder::new();
    let cup = folder.shipped("c.toml", "Porsche 911 GT3 Cup (992)");
    let year = folder.own("y.toml", "X (2008)");
    let mut window = window(folder.list(), "none");
    assert_eq!(proposed(&mut window, &cup), "My Porsche 911 GT3 Cup (992)");
    assert_eq!(proposed(&mut window, &year), "X (2008) (2)");

    folder.own("m.toml", "My Porsche 911 GT3 Cup (992)");
    assert_eq!(
        proposed(&mut window, &cup),
        "My Porsche 911 GT3 Cup (992) (2)"
    );
    // Beside the engine it was copied from, a number is a copy's.
    folder.own("x.toml", "X");
    let second = folder.own("x-2.toml", "X (2)");
    assert_eq!(proposed(&mut window, &second), "X (3)");
}
