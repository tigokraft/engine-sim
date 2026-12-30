use eframe::egui::{self, vec2, Event, Modifiers, PointerButton, Pos2};
use egui_kittest::Harness;

use super::*;

/// The tab in a window, the telemetry it is shown and what it has asked for.
struct Window {
    tab: RoomTab,
    telemetry: Telemetry,
    commands: Vec<Command>,
}

type Shown = Harness<'static, Window>;

/// A car in the open with one tailpipe, heard from off its right side.
fn telemetry() -> Telemetry {
    let point = [1.9, -0.5, 1.2];
    Telemetry {
        preset_name: "Alpha".to_string(),
        heard: Some(Heard {
            position: ListeningPosition::Beside,
            point,
            room: None,
            cabin: false,
            mouths: vec![[0.0, -2.0, 0.5], [0.5, 2.0, 0.6]],
            block: [0.0, 1.4, 0.5],
            car: Some(Default::default()),
        }),
        ..Telemetry::default()
    }
}

fn window() -> Shown {
    let state = Window {
        tab: RoomTab::default(),
        telemetry: telemetry(),
        commands: Vec::new(),
    };
    let mut window = Harness::builder()
        .with_size(egui::vec2(960.0, 640.0))
        .build_ui_state(
            |ui, w: &mut Window| w.tab.show(ui, &w.telemetry, &mut w.commands),
            state,
        );
    window.run();
    window
}

/// Where the top view of the scene now draws `point`, and its scale.
fn drawn(window: &Shown, point: [f32; 3]) -> (Pos2, f32) {
    let rect = window
        .ctx
        .read_response(Id::new(CANVAS))
        .expect("drawn")
        .rect;
    let heard = window.state().telemetry.heard.as_ref().expect("heard");
    let view = View::fit(Plane::Top, rect, heard, heard.point);
    (view.to_screen(point), view.scale)
}

fn button(window: &mut Shown, pos: Pos2, pressed: bool) {
    window.event(Event::PointerButton {
        pos,
        button: PointerButton::Primary,
        pressed,
        modifiers: Modifiers::NONE,
    });
    window.step();
}

/// Takes hold of the listener 4 pt off its centre, moves the pointer by
/// `metres` of the top view over several frames and lets go.
fn drag(window: &mut Shown, from: [f32; 3], metres: [f32; 2]) {
    let (marker, scale) = drawn(window, from);
    let grab = marker + vec2(4.0, 0.0);
    let by = vec2(metres[0], -metres[1]) * scale;
    window.event(Event::PointerMoved(grab));
    button(window, grab, true);
    for part in [0.3, 0.6, 1.0] {
        window.event(Event::PointerMoved(grab + by * part));
        window.step();
    }
    assert_eq!(window.state().commands, [], "sent before the release");
    button(window, grab + by, false);
    window.run();
}

fn moved_to(command: &Command) -> [f32; 3] {
    match command {
        Command::SetListeningPosition(Some(ListeningPosition::Custom(point))) => *point,
        other => panic!("not a place: {other:?}"),
    }
}

/// Where the tab draws the listener now.
fn shown(window: &Shown) -> [f32; 3] {
    let state = window.state();
    state
        .tab
        .point(state.telemetry.heard.as_ref().expect("heard"))
}

fn near(point: [f32; 3], want: [f32; 3]) {
    let off = (0..3).map(|i| (point[i] - want[i]).abs());
    assert!(off.fold(0.0, f32::max) < 1e-5, "{point:?}, not {want:?}");
}

/// Wrong version: each frame of a drag sends a command, or the marker goes
/// back to the old place until the telemetry has caught up.
#[test]
fn a_drag_sends_one_command_and_the_marker_stays() {
    let mut window = window();
    drag(&mut window, [1.9, -0.5, 1.2], [1.0, 2.0]);
    let commands = &window.state().commands;
    assert_eq!(commands.len(), 1, "{commands:?}");
    near(moved_to(&commands[0]), [2.9, 1.5, 1.2]);
    // The telemetry is still the old one.
    window.run_steps(3);
    near(shown(&window), [2.9, 1.5, 1.2]);
}
