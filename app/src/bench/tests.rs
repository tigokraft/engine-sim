use egui::accesskit::Role;
use egui_kittest::kittest::Queryable;
use egui_kittest::Harness;

use super::*;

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
#[ignore = "piece: window"]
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
#[ignore = "piece: window"]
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
