use egui::accesskit::Role;
use egui_kittest::kittest::Queryable;
use egui_kittest::Harness;

use super::*;
use crate::engine_tab::tests::Folder;

/// A text field, and what the bench's keys gave over the frames drawn.
#[derive(Default)]
struct Window {
    text: String,
    given: Keys,
}

/// A window that reads the bench's keys and then draws the field, which has
/// the focus or not. An engine list is open or not.
fn window(focused: bool, picker_open: bool) -> Harness<'static, Window> {
    let mut window = Harness::new_ui_state(
        move |ui, window: &mut Window| {
            let frame = keys(ui.ctx(), picker_open);
            window.given.pedal |= frame.pedal;
            window.given.commands.extend(frame.commands);
            window.given.step += frame.step;
            ui.text_edit_singleline(&mut window.text);
        },
        Window::default(),
    );
    if focused {
        window.get_by_role(Role::TextInput).focus();
        window.run();
    }
    window
}

/// Presses and lets go of `key`, which types `text`, as a keyboard does.
fn press(window: &mut Harness<'static, Window>, key: Key, text: &str) -> Keys {
    window.key_down(key);
    if !text.is_empty() {
        window.event(egui::Event::Text(text.to_string()));
    }
    window.key_up(key);
    window.run();
    std::mem::take(&mut window.state_mut().given)
}

#[test]
fn typing_w_and_m_in_a_field_gives_no_pedal_and_no_command() {
    let pedal = || Keys {
        pedal: true,
        ..Keys::default()
    };
    let mute = Keys {
        commands: vec![Command::ToggleMute],
        ..Keys::default()
    };
    let next = Keys {
        step: 1,
        ..Keys::default()
    };
    let mut field = window(true, false);
    let mut bench = window(false, false);
    for (key, text, driven) in [
        (Key::W, "w", pedal()),
        (Key::M, "m", mute),
        (Key::CloseBracket, "]", next),
        (Key::ArrowUp, "", pedal()),
    ] {
        assert_eq!(press(&mut field, key, text), Keys::default(), "{key:?}");
        assert!(field.get_by_role(Role::TextInput).is_focused(), "{key:?}");
        // The same key with no field in use does drive the engine.
        assert_eq!(press(&mut bench, key, text), driven, "{key:?}");
    }
    // The keys did reach the one field, and only that.
    assert_eq!(field.state().text, "wm]");
    assert_eq!(bench.state().text, "");
}

#[test]
fn a_list_that_is_open_takes_the_keys() {
    let mut bench = window(false, true);
    for (key, text) in [
        (Key::W, "w"),
        (Key::ArrowUp, ""),
        (Key::M, "m"),
        (Key::CloseBracket, "]"),
    ] {
        assert_eq!(press(&mut bench, key, text), Keys::default(), "{key:?}");
    }
}

/// A whole bench whose engine list is that of `folder`.
fn bench(folder: &Folder) -> Harness<'static, Bench> {
    let options = Options {
        screenshot: None,
        after: 4.0,
        throttle: None,
        tab: Tab::Bench,
    };
    let session = Session::start().expect("a session");
    let mut bench = Bench::new(session, options, Arc::default());
    bench.engines = folder.list();
    let mut window = Harness::builder()
        .with_size(egui::vec2(1280.0, 800.0))
        .build_ui_state(
            |ui, bench: &mut Bench| {
                let mut frame = eframe::Frame::_new_kittest();
                eframe::App::ui(bench, ui, &mut frame);
            },
            bench,
        );
    window.run_steps(3);
    window
}

/// Wrong version: a pick that needs no command leaves the last error up.
#[test]
fn picking_the_running_engine_clears_an_old_error() {
    let folder = Folder::new();
    let good = folder.shipped("a.toml", "Alpha");
    let broken = folder.shipped("b.toml", "Beta");
    std::fs::write(&broken, "[identity]\nname = \"Beta\"\n").expect("written");
    let mut window = bench(&folder);
    let bench = window.state_mut();
    assert!(bench.load(&good).is_some());
    assert!(bench.load(&broken).is_none());
    assert!(bench.engine_error.is_some());
    assert!(bench.load(&good).is_none());
    assert_eq!(bench.engine_error, None);
}

/// Presses and lets go of a bench key, over frames of the whole window.
fn tap(window: &mut Harness<'static, Bench>, key: Key) {
    window.key_down(key);
    window.key_up(key);
    window.run_steps(3);
}

/// What the Engine tab has open, seen by looking at it.
fn tab_shows(window: &mut Harness<'static, Bench>, name: &str) {
    window.get_by_label("Engine").click();
    window.run_steps(3);
    let file = format!("{name}.toml (shipped)");
    window.get_by_label(&file);
    window.get_by_label("Bench").click();
    window.run_steps(3);
}

/// Wrong version: only the list moves the tab and the keys do not, or the
/// tab follows only once it has a file open and shows an older engine.
#[test]
fn a_tab_with_nothing_to_lose_follows_the_keys_and_the_list() {
    let folder = Folder::new();
    for (file, name) in [("a.toml", "Alpha"), ("b.toml", "Beta"), ("c.toml", "Gamma")] {
        folder.shipped(file, name);
    }
    let mut window = bench(&folder);
    // The tab has never been looked at.
    tap(&mut window, Key::CloseBracket);
    assert_eq!(window.state().engines.loaded_file(), Some("a.toml"));
    tab_shows(&mut window, "a");
    tap(&mut window, Key::CloseBracket);
    tab_shows(&mut window, "b");

    window
        .get_all_by_role(Role::ComboBox)
        .next()
        .expect("the picker")
        .click();
    window.run_steps(3);
    window.get_by_label("Gamma").click();
    window.run_steps(3);
    tab_shows(&mut window, "c");
}

/// Wrong version: the tab goes by what was picked, not by what loaded.
#[test]
fn a_pick_that_fails_leaves_the_tab() {
    let folder = Folder::new();
    let good = folder.shipped("a.toml", "Alpha");
    let broken = folder.shipped("b.toml", "Beta");
    std::fs::write(&broken, "[identity]\nname = \"Beta\"\n").expect("written");
    let mut window = bench(&folder);
    window.state_mut().load(&good);
    window.state_mut().load(&broken);
    window.run_steps(3);
    tab_shows(&mut window, "a");
}

/// Wrong version: the engine that failed is still taken to be running, so the
/// tab that followed to it shows as the running one.
#[test]
fn a_failed_engine_leaves_the_one_that_runs_named() {
    let folder = Folder::new();
    // The simulation starts on an engine of this name.
    folder.shipped("a.toml", "Inline-4");
    let bad = folder.shipped("b.toml", "Beta");
    let mut window = bench(&folder);
    let patience = Instant::now() + Duration::from_secs(60);
    while window.state().telemetry.preset_name != "Inline-4" {
        assert!(Instant::now() < patience, "no engine running");
        std::thread::sleep(Duration::from_millis(20));
        window.run_steps(1);
    }
    // Loaded, but the command is never sent, as for one that fails.
    window.state_mut().load(&bad);
    window.get_by_label("Engine").click();
    window.run_steps(3);
    assert!(window.query_by_label_contains("Running:").is_none());
    window.state_mut().engine_failed("it broke");
    window.run_steps(3);
    window.get_by_label("Running: Inline-4");
    window.get_by_label("Open it").click();
    window.run_steps(3);
    window.get_by_label("a.toml (shipped)");
}

/// Wrong version: the keys drive the engine while a list is open over it.
#[test]
fn the_pedal_stays_up_while_a_list_is_open() {
    let folder = Folder::new();
    let mut window = bench(&folder);
    window
        .get_all_by_role(Role::ComboBox)
        .next()
        .expect("the picker")
        .click();
    window.run_steps(3);
    assert!(egui::Popup::is_any_open(&window.ctx));
    window.key_down(Key::W);
    window.run_steps(3);
    assert_eq!(window.state().pedal, 0.0);
    window.key_up(Key::W);
    window.key_press(Key::Escape);
    window.run_steps(3);
    assert!(!egui::Popup::is_any_open(&window.ctx));
    window.key_down(Key::W);
    window.run_steps(3);
    assert!(window.state().pedal > 0.0);
}
