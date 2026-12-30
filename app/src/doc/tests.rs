//! Expected texts are written by hand from the forms in the module's text.

use super::*;

const S65: &str = include_str!("../../tests/fixtures/bmw_s65.toml");

fn set(path: &str, value: &str) -> Edit {
    Edit::Set {
        path: Path::parse(path).expect("a path"),
        value: value.to_string(),
    }
}

fn open(text: &str) -> Document {
    Document::open(text.to_string()).expect("TOML")
}

/// `text` after one batch.
fn after(text: &str, batch: &[Edit]) -> String {
    let mut doc = open(text);
    doc.apply(batch).expect("applies");
    doc.text().to_string()
}

#[test]
fn every_shipped_file_is_held_byte_for_byte() {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../engines");
    let mut seen = 0;
    for entry in std::fs::read_dir(folder).expect("the engines") {
        let path = entry.expect("an entry").path();
        let text = std::fs::read_to_string(&path).expect("a file");
        let mut doc = open(&text);
        assert_eq!(doc.text(), text, "{}", path.display());
        // Changed and set back: the line, its comment and all the rest are as
        // they were.
        let file: toml::Value = toml::from_str(&text).expect("TOML");
        let redline = &file["block"]["redline"];
        let redline = redline
            .as_float()
            .or_else(|| redline.as_integer().map(|n| n as f64))
            .expect("a redline");
        assert_eq!(doc.apply(&[set("block.redline", "1234.0")]), Ok(true));
        assert_ne!(doc.text(), text, "{}", path.display());
        let back = format!("{redline:?}");
        assert_eq!(doc.apply(&[set("block.redline", &back)]), Ok(true));
        assert_eq!(doc.text(), text, "{}", path.display());
        seen += 1;
    }
    assert!(seen >= 20, "{seen}");
}

#[test]
fn a_set_in_a_list_of_tables_changes_one_line() {
    let new = after(
        S65,
        &[set("exhaust.primaries[1].sections[0].length", "0.07")],
    );
    assert_eq!(new.lines().count(), S65.lines().count());
    let changed: Vec<_> = S65
        .lines()
        .zip(new.lines())
        .filter(|(a, b)| a != b)
        .collect();
    assert_eq!(
        changed,
        [("length = 0.06", "length = 0.07 # [user], was 0.06")]
    );
}

#[test]
fn a_changed_value_keeps_the_old_text_and_comment_in_its_mark() {
    let text = "[cylinder]\nbore = 0.092             # [pub]\nstroke = 0.0752\n";
    let new = after(
        text,
        &[
            set("cylinder.bore", "0.095"),
            set("cylinder.stroke", "0.08"),
        ],
    );
    assert_eq!(
        new,
        "[cylinder]\nbore = 0.095             # [user], was 0.092 [pub]\n\
         stroke = 0.08 # [user], was 0.0752\n"
    );
}

#[test]
fn a_second_change_keeps_the_first_old_value() {
    let mut doc = open("a = 0.092 # [pub]\n");
    doc.apply(&[set("a", "0.095")]).expect("applies");
    doc.apply(&[set("a", "0.097")]).expect("applies");
    assert_eq!(doc.text(), "a = 0.097 # [user], was 0.092 [pub]\n");
}

#[test]
fn going_back_restores_the_literal_even_after_a_reopen() {
    let text = "a = 0.0920 # [pub] the bore\nb = 1\n";
    let changed = after(text, &[set("a", "0.1")]);
    assert_eq!(
        changed,
        "a = 0.1 # [user], was 0.0920 [pub] the bore\nb = 1\n"
    );
    assert_eq!(after(&changed, &[set("a", "0.092")]), text);
    // With no comment before, none is left.
    let bare = after("a = 5.0\n", &[set("a", "6.0")]);
    assert_eq!(after(&bare, &[set("a", "5.0")]), "a = 5.0\n");
}

#[test]
fn setting_what_is_there_changes_nothing() {
    let mut doc = open("a = 0.0920 # [pub]\n");
    assert_eq!(doc.apply(&[set("a", "0.092")]), Ok(false));
    assert_eq!(doc.text(), "a = 0.0920 # [pub]\n");
    assert!(!doc.undo());
}

#[test]
fn a_one_line_array_is_marked_once_with_the_whole_old_array() {
    let text = "[block]\nload = [5.0, 0.014, 0.000065] # [est] as the other V8s\n";
    let mut doc = open(text);
    doc.apply(&[set("block.load[1]", "0.02")]).expect("applies");
    assert_eq!(
        doc.text(),
        "[block]\nload = [5.0, 0.02, 0.000065] \
         # [user], was [5.0, 0.014, 0.000065] [est] as the other V8s\n"
    );
    doc.apply(&[set("block.load[0]", "6.0")]).expect("applies");
    assert_eq!(
        doc.text(),
        "[block]\nload = [6.0, 0.02, 0.000065] \
         # [user], was [5.0, 0.014, 0.000065] [est] as the other V8s\n"
    );
    doc.apply(&[set("block.load[0]", "5.0"), set("block.load[1]", "0.014")])
        .expect("applies");
    assert_eq!(doc.text(), text);

    // An element of an inner array: the old value is the whole outer one.
    let nested = "tips = [[1.0, 2.0], [3.0, 4.0]]\n";
    let mut doc = open(nested);
    doc.apply(&[set("tips[1][0]", "5.0")]).expect("applies");
    assert_eq!(
        doc.text(),
        "tips = [[1.0, 2.0], [5.0, 4.0]] # [user], was [[1.0, 2.0], [3.0, 4.0]]\n"
    );
    doc.apply(&[set("tips[1][0]", "3.0")]).expect("applies");
    assert_eq!(doc.text(), nested);
}

#[test]
fn an_array_over_several_lines_gets_a_plain_mark_after_its_bracket() {
    let bare = "intake = [\n    1.0,\n    2.0,\n]\n";
    let mut doc = open(bare);
    doc.apply(&[set("intake[1]", "3.0")]).expect("applies");
    doc.apply(&[set("intake[0]", "4.0")]).expect("applies");
    assert_eq!(doc.text(), "intake = [ # [user]\n    4.0,\n    3.0,\n]\n");

    let noted = "intake = [ # [est]\n    1.0,\n    2.0,\n]\n";
    assert_eq!(
        after(noted, &[set("intake[1]", "3.0")]),
        "intake = [ # [user] [est]\n    1.0,\n    3.0,\n]\n"
    );
}

#[test]
fn identity_is_changed_without_a_mark() {
    assert_eq!(
        after(
            "[identity]\nname = \"A\" # x\n",
            &[set("identity.name", "\"B\"")]
        ),
        "[identity]\nname = \"B\" # x\n"
    );
}

#[test]
fn an_inline_table_is_refused_and_nothing_changes() {
    let text = "a = 1\ngear = { Engaged = 3 }\n";
    let mut doc = open(text);
    assert!(doc
        .apply(&[set("a", "2"), set("gear.Engaged", "4")])
        .is_err());
    assert_eq!(doc.text(), text);
    assert!(!doc.is_dirty());

    // A key that is not there, a place past the end and a text that is not a
    // TOML value are refused too, after a good edit that must not stay.
    let text = "a = 1\nlist = [1, 2]\n";
    for (path, value) in [("b", "2"), ("list[2]", "3"), ("a", "1 2")] {
        let mut doc = open(text);
        let batch = [set("list[0]", "9"), set(path, value)];
        assert!(doc.apply(&batch).is_err(), "{path} = {value}");
        assert_eq!(doc.text(), text, "{path} = {value}");
        assert!(!doc.undo());
    }
}

#[test]
fn a_batch_is_one_step_and_a_new_edit_ends_the_redo() {
    let text = "a = 1\nb = 1\n";
    let mut doc = open(text);
    assert_eq!(doc.apply(&[set("a", "2"), set("b", "3")]), Ok(true));
    let both = doc.text().to_string();
    assert!(doc.is_dirty());
    assert!(doc.undo());
    assert_eq!(doc.text(), text);
    assert!(!doc.is_dirty(), "back at what is saved");
    assert!(!doc.undo(), "one step only");
    assert!(doc.redo());
    assert_eq!(doc.text(), both);

    assert!(doc.undo());
    doc.apply(&[set("a", "5")]).expect("applies");
    assert!(!doc.redo());
}

#[test]
fn a_preview_starts_from_the_committed_text_and_leaves_undo_alone() {
    let mut doc = open("a = 1\n");
    doc.preview(&[set("a", "2")]).expect("previews");
    doc.preview(&[set("a", "3")]).expect("previews");
    assert_eq!(doc.text(), "a = 3 # [user], was 1\n");
    assert!(!doc.is_dirty());
    assert!(!doc.undo());
    doc.cancel_preview();
    assert_eq!(doc.text(), "a = 1\n");

    doc.preview(&[set("a", "3")]).expect("previews");
    doc.apply(&[set("a", "4")]).expect("applies");
    assert_eq!(doc.text(), "a = 4 # [user], was 1\n");
    assert!(doc.undo());
    assert_eq!(doc.text(), "a = 1\n");
}

#[test]
fn a_replaced_text_is_one_undo_step() {
    let mut doc = open("a = 1\n");
    assert_eq!(doc.replace("# copy\na = 1\n".to_string()), Ok(true));
    assert_eq!(doc.text(), "# copy\na = 1\n");
    assert!(doc.is_dirty(), "replacing is not saving");
    doc.mark_saved();
    assert!(doc.undo());
    assert_eq!(doc.text(), "a = 1\n");
    assert!(doc.is_dirty());
    assert!(!doc.undo(), "one step only");
    assert!(doc.redo());
    assert!(!doc.is_dirty());

    // The same text is no step, and what is not TOML is refused.
    assert_eq!(doc.replace("# copy\na = 1\n".to_string()), Ok(false));
    assert!(doc.replace("a =".to_string()).is_err());
    assert_eq!(doc.text(), "# copy\na = 1\n");
    assert!(doc.undo());
    assert!(!doc.undo(), "nothing was pushed by either");

    // Replacing after an undo ends the redo.
    assert_eq!(doc.replace("a = 2\n".to_string()), Ok(true));
    assert!(!doc.redo());
    assert_eq!(doc.text(), "a = 2\n");
}

#[test]
#[ignore = "piece: document"]
fn a_comment_of_another_shape_is_kept_whole_and_comes_back() {
    for (text, marked) in [
        ("a = 1 #X\n", "a = 2 # [user], was 1 #X\n"),
        ("a = 1 #\n", "a = 2 # [user], was 1 #\n"),
    ] {
        let new = after(text, &[set("a", "2")]);
        assert_eq!(new, marked);
        assert_eq!(after(&new, &[set("a", "1")]), text);
    }
}

#[test]
#[ignore = "piece: document"]
fn an_inner_array_on_the_brackets_line_takes_the_mark() {
    let mut doc = open("tips = [[\n    0.35,\n    -2.2,\n]]\n");
    doc.apply(&[set("tips[0][0]", "0.4")]).expect("applies");
    assert_eq!(doc.text(), "tips = [[ # [user]\n    0.4,\n    -2.2,\n]]\n");
    doc.apply(&[set("tips[0][1]", "-2.0")]).expect("applies");
    assert_eq!(doc.text(), "tips = [[ # [user]\n    0.4,\n    -2.0,\n]]\n");
}

#[test]
#[ignore = "piece: document"]
fn a_file_with_crlf_line_ends_keeps_them() {
    let text = "a = 1\r\nb = 2 # x\r\n";
    let new = after(text, &[set("b", "3")]);
    assert_eq!(new, "a = 1\r\nb = 3 # [user], was 2 x\r\n");
    assert_eq!(after(&new, &[set("b", "2")]), text);
}

#[test]
#[ignore = "piece: document"]
fn a_byte_order_mark_is_dropped_on_open() {
    let doc = open("\u{feff}a = 1\n");
    assert_eq!(doc.text(), "a = 1\n");
    assert!(!doc.is_dirty());
}
