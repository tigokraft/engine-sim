use eframe::egui;
use egui::accesskit::Role;
use egui_kittest::kittest::Queryable;
use egui_kittest::Harness;

use super::*;
use crate::check::{check, Problem};

const S65: &str = include_str!("../../tests/fixtures/bmw_s65.toml");

fn row(rows: &[Row], path: &str) -> Row {
    rows.iter()
        .find(|r| r.path.to_string() == path)
        .unwrap_or_else(|| panic!("no row {path}"))
        .clone()
}

fn s65_rows() -> Vec<Row> {
    rows(S65, &check(S65))
}

fn set(path: &str, value: &str) -> Option<Edit> {
    Some(Edit::Set {
        path: Path::parse(path).expect("a path"),
        value: value.to_string(),
    })
}

#[test]
fn a_size_is_shown_in_millimetres_and_written_in_metres() {
    let rows = s65_rows();
    let bore = row(&rows, "cylinder.bore");
    assert_eq!((bore.shown.as_str(), bore.unit), ("92", "mm"));
    assert_eq!(commit(&bore, "95"), set("cylinder.bore", "0.095"));
    assert_eq!(commit(&bore, "0.03"), set("cylinder.bore", "0.00003"));
    for unchanged in ["92", "92.0", "abc", ""] {
        assert_eq!(commit(&bore, unchanged), None, "{unchanged:?}");
    }
}

#[test]
fn floats_and_integers_keep_their_kind() {
    let rows = s65_rows();
    let redline = row(&rows, "block.redline");
    assert_eq!(commit(&redline, "8000"), set("block.redline", "8000.0"));
    let valves = row(&rows, "cylinder.intake_valves");
    assert_eq!(commit(&valves, "3"), set("cylinder.intake_valves", "3"));
    assert_eq!(commit(&valves, "2.5"), None);
}

#[test]
fn list_elements_have_rows_of_their_own() {
    let rows = s65_rows();
    assert_eq!(row(&rows, "firing.sequence[1]").shown, "5");
    assert_eq!(row(&rows, "block.load[1]").shown, "0.014");
    let length = row(&rows, "exhaust.primaries[3].sections[0].length");
    assert_eq!(
        (length.widget, length.shown.as_str()),
        (Widget::Number, "60")
    );
}

#[test]
fn what_would_change_the_shape_of_the_file_is_read_only() {
    let rows = s65_rows();
    for path in [
        "combustion.type",
        "exhaust.crossover.type",
        "cylinder.cam_phasing.intake_deg[0][0]",
    ] {
        let row = row(&rows, path);
        assert_eq!(row.widget, Widget::ReadOnly, "{path}");
        assert_eq!(commit(&row, "1"), None, "{path}");
    }
    let limiter = row(&rows, "block.limiter_mode");
    assert_eq!(
        limiter.widget,
        Widget::Choice(&["HardCut", "SoftCut", "RotatingStutter"])
    );
    assert_eq!(
        commit(&limiter, "SoftCut"),
        set("block.limiter_mode", "\"SoftCut\"")
    );
    // Absent from the file, so no row: adding a key is a later piece.
    assert!(rows.iter().all(|r| r.path.to_string() != "exhaust.mode"));
}

#[test]
fn two_errors_each_sit_on_their_own_row() {
    let report = Report {
        problems: ["cylinder.bore", "block.mass"]
            .map(|path| Problem {
                path: Path::parse(path),
                message: format!("bad {path}"),
            })
            .to_vec(),
        warnings: Vec::new(),
        engine: None,
    };
    let rows = rows(S65, &report);
    assert_eq!(
        row(&rows, "cylinder.bore").error.as_deref(),
        Some("bad cylinder.bore")
    );
    assert_eq!(
        row(&rows, "block.mass").error.as_deref(),
        Some("bad block.mass")
    );
    assert_eq!(rows.iter().filter(|r| r.error.is_some()).count(), 2);
}

/// The S65's rows at these paths, in a window.
fn window(paths: &[&str]) -> Harness<'static, Vec<Edit>> {
    let all = s65_rows();
    let shown: Vec<Row> = paths.iter().map(|path| row(&all, path)).collect();
    let mut drafts = Drafts::new();
    Harness::new_ui_state(
        move |ui, made: &mut Vec<Edit>| made.extend(show(ui, &shown, &[], &mut drafts)),
        Vec::new(),
    )
}

#[test]
fn a_tick_box_makes_one_edit() {
    let mut window = window(&["block.anti_lag"]);
    window
        .get_by_role_and_label(Role::CheckBox, "Anti-lag fitted")
        .click();
    window.run();
    assert_eq!(
        Some(window.state().clone()),
        set("block.anti_lag", "true").map(|e| vec![e])
    );
}

#[test]
fn a_typed_number_is_one_edit_when_the_field_is_left() {
    let mut window = window(&["block.redline"]);
    window
        .get_by_role_and_label(Role::TextInput, "Limiter speed")
        .focus();
    window.run();
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    window.run();
    window
        .get_by_role_and_label(Role::TextInput, "Limiter speed")
        .type_text("7500");
    window.run();
    assert!(window.state().is_empty(), "committed while typing");
    window.key_press(egui::Key::Enter);
    window.run();
    assert_eq!(
        Some(window.state().clone()),
        set("block.redline", "7500.0").map(|e| vec![e])
    );
}

#[test]
fn a_choice_is_one_edit() {
    let mut window = window(&["block.limiter_mode"]);
    window
        .get_by_role_and_label(Role::ComboBox, "How the limiter cuts")
        .click();
    window.run();
    window.get_by_label("SoftCut").click();
    window.run();
    assert_eq!(
        Some(window.state().clone()),
        set("block.limiter_mode", "\"SoftCut\"").map(|e| vec![e])
    );
}

#[test]
fn a_number_with_an_exponent_is_read_only() {
    // Millimetres are made by moving the point, which an exponent does not
    // allow: "9.2e-2 mm" would be a thousandth of the bore, and 95 typed
    // there would be written as 95 m.
    let text = S65.replacen("bore = 0.092", "bore = 9.2e-2", 1);
    assert_ne!(text, S65);
    let rows = rows(&text, &check(&text));
    let bore = row(&rows, "cylinder.bore");
    assert_eq!(
        (bore.shown.as_str(), bore.places, bore.unit, bore.widget),
        ("9.2e-2", 0, "", Widget::ReadOnly)
    );
    assert_eq!(commit(&bore, "95"), None);
}

#[test]
fn quotes_and_backslashes_are_written_escaped() {
    let note = row(&s65_rows(), "identity.note");
    // Unescaped, the quotes end the string and `\n` and `\t` become a line
    // break and a tab.
    let typed = r#"the "M" car, C:\new\table"#;
    let Some(Edit::Set { value, .. }) = commit(&note, typed) else {
        panic!("no edit");
    };
    let back: toml::Table =
        toml::from_str(&format!("note = {value}\n")).unwrap_or_else(|e| panic!("{value}: {e}"));
    assert_eq!(back["note"].as_str(), Some(typed));
}

/// The `identity.note` row of a file that has `literal` for it.
fn note_row(literal: &str) -> Row {
    let text = format!("[identity]\nnote = {literal}\n");
    row(&rows(&text, &check(&text)), "identity.note")
}

#[test]
fn a_string_over_two_lines_is_read_only() {
    let note = note_row("\"\"\"a\nb\"\"\"");
    assert_eq!(
        (note.widget, note.shown.as_str()),
        (Widget::ReadOnly, "a\nb")
    );
    assert_eq!(commit(&note, "c"), None);
}

#[test]
fn an_escaped_break_in_a_one_line_string_stays_editable() {
    assert_eq!(note_row(r#""a\nb""#).widget, Widget::Text);
}

/// Wrong version: the field keeps its own undo history from the last visit,
/// so Ctrl+Z after coming back restores a value that was already committed.
#[test]
fn ctrl_z_on_coming_back_does_not_restore_a_committed_value() {
    let mut shown = vec![row(&s65_rows(), "block.redline")];
    let mut drafts = Drafts::new();
    let mut window = Harness::new_ui_state(
        move |ui, made: &mut Vec<Edit>| {
            for edit in show(ui, &shown, &[], &mut drafts) {
                shown[0].shown = "7500".to_string();
                made.push(edit);
            }
        },
        Vec::new(),
    );
    let field = |window: &Harness<'static, Vec<Edit>>| {
        window
            .get_by_role_and_label(Role::TextInput, "Limiter speed")
            .focus();
    };
    let wait = |window: &mut Harness<'static, Vec<Edit>>| {
        for _ in 0..8 {
            window.step();
        }
    };
    field(&window);
    wait(&mut window);
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    window.step();
    window
        .get_by_role_and_label(Role::TextInput, "Limiter speed")
        .type_text("7500");
    wait(&mut window);
    window.key_press(egui::Key::Enter);
    wait(&mut window);
    assert_eq!(window.state().len(), 1, "the typed value");
    field(&window);
    wait(&mut window);
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::Z);
    wait(&mut window);
    window.key_press(egui::Key::Enter);
    wait(&mut window);
    assert_eq!(
        Some(window.state().clone()),
        set("block.redline", "7500.0").map(|e| vec![e])
    );
}

/// Wrong version: a header's id comes from its text, which changes when a
/// problem marks it, or a closed group shows nothing of the problem in it.
#[test]
fn each_pipe_folds_by_itself_and_is_marked_when_wrong() {
    let all = s65_rows();
    let mut shown = vec![
        row(&all, "exhaust.primaries[0].sections[1].radius"),
        row(&all, "exhaust.primaries[1].sections[1].radius"),
    ];
    shown[1].error = Some("too tight".to_string());
    let mut drafts = Drafts::new();
    let mut window = Harness::new_ui_state(
        move |ui, wrong: &mut bool| {
            shown[0].error = wrong.then(|| "too wide".to_string());
            show(ui, &shown, &[], &mut drafts);
        },
        false,
    );
    let radii = |window: &Harness<'static, bool>| {
        window
            .query_all_by_role_and_label(Role::TextInput, "bend 2, centreline radius")
            .count()
    };
    assert_eq!(radii(&window), 0, "groups start closed");
    window.get_by_label("Header pipe 2 (problem)");
    window.get_by_label("exhaust (problem)");
    window.get_by_label("Header pipe 1").click();
    window.run();
    assert_eq!(radii(&window), 1);
    assert!(window.query_by_label("too tight").is_none());
    *window.state_mut() = true;
    window.run();
    window.get_by_label("Header pipe 1 (problem)");
    assert_eq!(radii(&window), 1, "marking the header closed it");
}

/// Wrong version: only the text fields are widened, so labels and ticks move
/// them about, or the form is as narrow as what is in it.
#[test]
fn fields_share_an_edge_and_the_form_fills_the_panel() {
    let text = "[block]\nredline = 8000.0\nanti_lag = false\nlimiter_mode = \"HardCut\"\n\
         [induction]\ntype = \"Turbocharged\"\n\
         [induction.hardware.wastegate.boost_controller]\ntarget_pressure_ratio = 2.0\n\
         [[exhaust.primaries]]\ntemperature = 900.0\n";
    const LONG: &str = "Turbocharger, wastegate, boost controller, target pressure ratio";
    for width in [960.0, 1600.0] {
        let shown = rows(text, &check(text));
        let mut drafts = Drafts::new();
        let mut window = Harness::builder()
            .with_size(egui::vec2(width, 640.0))
            .build_ui_state(
                move |ui, filled: &mut f32| {
                    let available = ui.available_width();
                    show(ui, &shown, &[], &mut drafts);
                    *filled = ui.min_rect().width() / available;
                },
                0.0,
            );
        // Folded, the headers alone are narrow.
        assert!(*window.state() >= 0.9, "{}", window.state());
        for header in ["block", "induction", "exhaust", "Header pipe 1"] {
            window.get_by_label(header).click();
            window.run();
        }
        let left = |role, label: &str| window.get_by_role_and_label(role, label).rect().left();
        let edge = left(Role::TextInput, "Limiter speed");
        for (role, label) in [
            (Role::TextInput, LONG),
            (Role::TextInput, "Wall temperature"),
            (Role::ComboBox, "How the limiter cuts"),
            (Role::CheckBox, "Anti-lag fitted"),
        ] {
            let at = left(role, label);
            assert!((at - edge).abs() <= 0.5, "{label}: {at}, not {edge}");
        }
        // The units' column and the scroll bar are all that is right of them.
        for label in ["Limiter speed", LONG, "Wall temperature"] {
            let field = window.get_by_role_and_label(Role::TextInput, label);
            let right = field.rect().right();
            assert!(right >= 0.9 * width - 40.0, "{label}: {right} of {width}");
            assert!(right <= width - UNIT_WIDTH, "{label}: no room for the unit");
        }
    }
}

/// Wrong version: the key is dropped from view, or the hover has only it.
#[test]
fn hovering_a_name_shows_the_whole_help_and_the_key() {
    let mut window = window(&["cylinder.cam_aggressiveness"]);
    window
        .get_by_role_and_label(Role::Label, "Cam ramp")
        .hover();
    // A tooltip waits for the pointer to rest.
    for _ in 0..80 {
        window.step();
    }
    window.get_by_label("Cam ramp, 0 gentle to 1 fastest\ncylinder.cam_aggressiveness");
}

/// Wrong version: the list shows the name alone, or the key alone.
#[test]
fn a_problem_line_names_the_value_and_its_key() {
    let wrong = |path: &str| Problem {
        path: Path::parse(path),
        message: "too tight".to_string(),
    };
    let listed = [wrong("exhaust.primaries[0].sections[1].radius"), wrong("")];
    let window = Harness::new_ui(move |ui| problems(ui, &listed, &[], S65));
    window.get_by_role_and_label(
        Role::Label,
        "Header pipe 1, bend 2, centreline radius \
         (exhaust.primaries[0].sections[1].radius): too tight",
    );
    window.get_by_role_and_label(Role::Label, "whole file: too tight");
}

/// Wrong version: a long name is cut at its end, so that the rows of one
/// table all read the same.
#[test]
fn a_long_name_is_shortened_from_its_start() {
    let fits = |text: &str| text.chars().count() <= 24;
    assert_eq!(shortened("Clutch, capacity", fits), "Clutch, capacity");
    assert_eq!(
        shortened("Turbocharger, wastegate, open area", fits),
        "\u{2026}wastegate, open area"
    );
    // Nothing shorter is left; the column cuts its end.
    assert_eq!(
        shortened("Turbocharger, gain per unit of ratio error", fits),
        "\u{2026}gain per unit of ratio error"
    );
}

/// Wrong version: only the rows mark the headers, so a key that is missing,
/// which has no row, leaves every header looking right.
#[test]
fn a_missing_key_marks_the_part_and_the_section_it_is_in() {
    let mut file: toml_edit::DocumentMut = S65.parse().expect("toml");
    let pipe = file["exhaust"]["primaries"]
        .as_array_of_tables_mut()
        .and_then(|list| list.get_mut(1))
        .expect("a second pipe");
    pipe.remove("temperature").expect("a temperature");
    let text = file.to_string();
    let report = check(&text);
    let missing = "exhaust.primaries[1].temperature";
    let shown = rows(&text, &report);
    assert!(shown.iter().all(|r| r.path.to_string() != missing));
    assert!(shown.iter().all(|r| r.error.is_none()), "no row says it");
    let mut drafts = Drafts::new();
    let mut window = Harness::new_ui(move |ui| {
        show(ui, &shown, &report.problems, &mut drafts);
    });
    window.get_by_label("block");
    window.get_by_label("exhaust (problem)").click();
    window.run();
    window.get_by_label("Header pipe 1");
    window.get_by_label("Header pipe 2 (problem)");
}
