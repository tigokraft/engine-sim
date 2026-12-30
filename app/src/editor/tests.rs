use std::fs;

use super::*;

const S65: &str = include_str!("../../tests/fixtures/bmw_s65.toml");

/// A shipped folder holding the S65, and an empty own folder.
fn folders(test: &str) -> (PathBuf, PathBuf) {
    let root = std::env::temp_dir().join(format!("engine-bench-ed-{}-{test}", std::process::id()));
    let _ = fs::remove_dir_all(&root);
    let (shipped, own) = (root.join("shipped"), root.join("own"));
    fs::create_dir_all(&shipped).expect("a folder");
    fs::write(shipped.join("bmw_s65.toml"), S65).expect("the S65");
    (shipped, own)
}

fn set(path: &str, value: &str) -> Edit {
    Edit::Set {
        path: rust_engine_sim::bench::path::Path::parse(path).expect("a path"),
        value: value.to_string(),
    }
}

fn redline(editor: &Editor) -> f64 {
    editor.drive().expect("it drives").0.redline
}

#[test]
#[ignore = "piece: editor"]
fn open_change_undo_redo_save_as_and_drive() {
    let (shipped, own) = folders("thin");
    let file = shipped.join("bmw_s65.toml");
    let mut editor = Editor::open(&file, &shipped).expect("opens");
    assert!(editor.shipped);
    editor
        .edit(&[set("block.redline", "7000.0")])
        .expect("edits");
    assert_eq!(redline(&editor), 7000.0);
    editor.undo();
    assert_eq!(redline(&editor), 8400.0);
    editor.redo();
    assert_eq!(redline(&editor), 7000.0);

    assert_eq!(editor.save(&shipped), Err(SaveError::Shipped));
    let saved = editor.save_as("My S65", &own, &shipped).expect("saves");
    assert_eq!(saved, own.join("my_s65.toml"));
    assert_eq!(fs::read_to_string(&file).expect("the S65"), S65);
    let text = fs::read_to_string(&saved).expect("the copy");
    assert!(
        text.starts_with("# Own engine saved from bmw_s65.toml."),
        "{text}"
    );
    assert!(text.contains("redline = 7000.0         # [user], was 8400.0 [pub]"));
    assert!(!editor.shipped && !editor.doc.is_dirty());
    assert_eq!(editor.path, saved);
    assert_eq!(editor.drive().expect("it drives").0.name, "My S65");

    // An own file is saved in place.
    editor
        .edit(&[set("block.redline", "7100.0")])
        .expect("edits");
    assert_eq!(editor.save(&shipped), Ok(()));
    let again = Editor::open(&saved, &shipped).expect("opens");
    assert_eq!(redline(&again), 7100.0);

    // And once more: what was saved is now what is expected on the disk.
    editor
        .edit(&[set("block.redline", "7200.0")])
        .expect("edits");
    assert_eq!(editor.save(&shipped), Ok(()));
    let again = Editor::open(&saved, &shipped).expect("opens");
    assert_eq!(redline(&again), 7200.0);
}

#[test]
#[ignore = "piece: editor"]
fn a_draft_with_a_problem_is_kept_and_does_not_drive() {
    let (shipped, own) = folders("draft");
    let mut editor = Editor::open(&shipped.join("bmw_s65.toml"), &shipped).expect("opens");
    editor.edit(&[set("cylinder.bore", "-0.09")]).expect("kept");
    assert!(editor.drive().is_none());
    assert_eq!(
        editor.report.problems[0]
            .path
            .as_ref()
            .map(ToString::to_string)
            .as_deref(),
        Some("cylinder.bore")
    );
    let saved = editor
        .save_as("Draft", &own, &shipped)
        .expect("saves a draft");
    assert!(fs::read_to_string(saved)
        .expect("it")
        .contains("bore = -0.09"));
}

#[test]
#[ignore = "piece: editor"]
fn undo_goes_back_past_a_save_as_and_shows_as_unsaved() {
    let (shipped, own) = folders("undo");
    let mut editor = Editor::open(&shipped.join("bmw_s65.toml"), &shipped).expect("opens");
    editor
        .edit(&[set("block.redline", "7000.0")])
        .expect("edits");
    let before = editor.doc.text().to_string();
    let saved = editor.save_as("My S65", &own, &shipped).expect("saves");
    let copy = fs::read_to_string(&saved).expect("the copy");
    assert_eq!(editor.doc.text(), copy, "it goes on with the saved text");
    assert!(!editor.doc.is_dirty());

    editor.undo();
    assert_eq!(editor.doc.text(), before, "no header, the old name");
    assert!(editor.doc.is_dirty());
    assert_eq!(editor.drive().expect("it drives").0.name, "BMW S65");
    assert_eq!(editor.path, saved);
    assert_eq!(fs::read_to_string(&saved).expect("the copy"), copy);

    // The edit from before the Save As is the step behind it.
    editor.undo();
    assert_eq!(redline(&editor), 8400.0);
}

#[test]
#[ignore = "piece: editor"]
fn a_failed_save_as_changes_nothing() {
    let (shipped, _) = folders("failed");
    let file = shipped.join("bmw_s65.toml");
    let mut editor = Editor::open(&file, &shipped).expect("opens");
    editor
        .edit(&[set("block.redline", "7000.0")])
        .expect("edits");
    let before = editor.doc.text().to_string();

    // Nothing is written under the shipped folder.
    assert_eq!(
        editor.save_as("My S65", &shipped, &shipped),
        Err(SaveError::Shipped)
    );
    assert_eq!(editor.doc.text(), before);
    assert_eq!(editor.path, file);
    assert!(editor.shipped && editor.doc.is_dirty());
    assert_eq!(editor.drive().expect("it drives").0.name, "BMW S65");
    // And no step was added.
    editor.undo();
    assert_eq!(redline(&editor), 8400.0);
}

#[test]
#[ignore = "piece: editor"]
fn a_name_with_a_quote_and_a_backslash_is_saved_as_it_is() {
    let (shipped, own) = folders("quoted");
    let mut editor = Editor::open(&shipped.join("bmw_s65.toml"), &shipped).expect("opens");
    let name = r#"My "S65" C:\new"#;
    let saved = editor.save_as(name, &own, &shipped).expect("saves");
    let again = Editor::open(&saved, &shipped).expect("opens");
    assert_eq!(again.drive().expect("it drives").0.name, name);
}
