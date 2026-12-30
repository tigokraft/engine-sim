use std::time::{Duration, Instant};

use eframe::egui::accesskit::Role;
use eframe::egui::{self, vec2, Event, Modifiers, PointerButton, Pos2};
use egui_kittest::kittest::Queryable;
use egui_kittest::Harness;
use rust_engine_sim::session::Session;
use rust_engine_sim::ui::telemetry::SimEvent;

use super::*;
use crate::bench::{Bench, Tab};
use crate::Options;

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
            |ui, w: &mut Window| {
                egui::Panel::right("readouts")
                    .exact_size(280.0)
                    .show(ui, |ui| w.tab.panel(ui, &w.telemetry, &mut w.commands));
                egui::CentralPanel::default()
                    .show(ui, |ui| w.tab.show(ui, &w.telemetry, &mut w.commands));
            },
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

/// Takes the listener as heard from `point` under the name `position`.
fn hear(window: &mut Shown, position: ListeningPosition, point: [f32; 3]) {
    let heard = window.state_mut().telemetry.heard.as_mut().expect("heard");
    (heard.position, heard.point) = (position, point);
    window.run();
}

/// Wrong version: a refused place stays on the screen as if it were heard,
/// with nothing said, or an earlier place arriving takes the reason away, or
/// nothing ever does.
#[test]
fn a_refused_place_is_given_up_with_the_reason_shown() {
    let mut window = window();
    drag(&mut window, [1.9, -0.5, 1.2], [1.0, 2.0]);
    let why = "cannot listen there";
    window.state_mut().tab.refused(why.to_string());
    window.run();
    window.get_by_label(why);
    near(shown(&window), [1.9, -0.5, 1.2]);
    // A place asked for earlier arrives late: the refused one is not it.
    hear(&mut window, ListeningPosition::Trackside, [7.5, 0.0, 1.2]);
    window.get_by_label(why);
    // The place last asked for is heard after all.
    let point = moved_to(&window.state().commands[0]);
    hear(&mut window, ListeningPosition::Custom(point), point);
    assert!(window.query_by_label(why).is_none());
}

/// Wrong version: the driver is offered in the open, or the places outside are
/// offered in a car, or nothing warns of a place inside the bodywork.
#[test]
fn the_places_offered_and_the_warning_follow_the_car() {
    let inside = "The car is not modelled from inside.";
    let mut window = window();
    assert!(window.query_by_label("Driver").is_none());
    assert!(window.query_by_label(inside).is_none());
    window.get_by_label("Beside");
    hear(
        &mut window,
        ListeningPosition::Custom([0.0, 0.0, 0.6]),
        [0.0, 0.0, 0.6],
    );
    window.get_by_label(inside);
    window
        .state_mut()
        .telemetry
        .heard
        .as_mut()
        .expect("heard")
        .cabin = true;
    window.run();
    assert!(window.query_by_label(inside).is_none());
    assert!(window.query_by_label("Beside").is_none());
    window.get_by_label("Automatic");
    window.get_by_label("Driver").click();
    window.run();
    let driver = Command::SetListeningPosition(Some(ListeningPosition::Driver));
    assert_eq!(window.state().commands, [driver]);
}

/// Wrong version: the 0.5 m rule is left to the simulation, or is measured
/// from the middle of the head and not from the nearer ear.
#[test]
fn a_place_too_near_a_mouth_is_not_asked_for() {
    let why = "Too close to a tailpipe or the intake. Stay 0.5\u{a0}m away.";
    let start = [1.9, -2.0, 0.5];
    let mut window = window();
    hear(&mut window, ListeningPosition::Beside, start);
    // The mouth is at x = 0. The nearer ear ends 0.31 m from it, then 0.46 m
    // with the head 0.55 m from it.
    for x in [0.4, 0.55] {
        drag(&mut window, start, [x - start[0], 0.0]);
        assert_eq!(window.state().commands, [], "at x = {x}");
        window.get_by_label(why);
        near(shown(&window), start);
    }
    drag(&mut window, start, [0.7 - start[0], 0.0]);
    let commands = &window.state().commands;
    assert_eq!(commands.len(), 1, "{commands:?}");
    near(moved_to(&commands[0]), [0.7, -2.0, 0.5]);
    assert!(window.query_by_label(why).is_none());
}

/// Wrong version: a typed value is put on a step or kept inside the walls as a
/// dragged one is, or is sent at every letter, or a second one is put into the
/// place last heard and undoes the first.
#[test]
fn a_typed_value_is_sent_as_typed_once_the_field_is_left() {
    let mut window = window();
    window
        .get_by_role_and_label(Role::TextInput, "X, right")
        .focus();
    window.run();
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    window.event(Event::Text("2.337".to_string()));
    window.run();
    assert_eq!(window.state().commands, []);
    window.key_press(egui::Key::Enter);
    window.run();
    let commands = &window.state().commands;
    assert_eq!(commands.len(), 1, "{commands:?}");
    assert_eq!(moved_to(&commands[0]), [2.337, -0.5, 1.2]);

    // The telemetry is still the old one when Y is typed after X.
    window
        .get_by_role_and_label(Role::TextInput, "Y, front")
        .focus();
    window.run();
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    window.event(Event::Text("1".to_string()));
    window.run();
    window.key_press(egui::Key::Enter);
    window.run();
    let commands = &window.state().commands;
    assert_eq!(commands.len(), 2, "{commands:?}");
    assert_eq!(moved_to(&commands[1]), [2.337, 1.0, 1.2]);
}

/// Wrong version: Automatic waits for a place the telemetry never names, or a
/// place asked for in one room or engine is still held in the next.
#[test]
fn a_held_place_gives_way_to_automatic_a_new_room_and_a_new_engine() {
    let mut window = window();
    hear(&mut window, ListeningPosition::Trackside, [7.5, 0.0, 1.2]);
    window.get_by_label("Automatic").click();
    window.run();
    assert_eq!(
        window.state().commands,
        [Command::SetListeningPosition(None)]
    );
    hear(&mut window, ListeningPosition::Beside, [1.9, -0.5, 1.2]);
    near(shown(&window), [1.9, -0.5, 1.2]);

    window.state_mut().commands.clear();
    drag(&mut window, [1.9, -0.5, 1.2], [1.0, 2.0]);
    near(shown(&window), [2.9, 1.5, 1.2]);
    window.state_mut().telemetry.acoustic_environment = "garage".to_string();
    window.run();
    near(shown(&window), [1.9, -0.5, 1.2]);

    window.state_mut().commands.clear();
    drag(&mut window, [1.9, -0.5, 1.2], [1.0, 2.0]);
    near(shown(&window), [2.9, 1.5, 1.2]);
    window.state_mut().telemetry.preset_name = "Beta".to_string();
    window.run();
    near(shown(&window), [1.9, -0.5, 1.2]);
}

/// Draws frames until `done`, for as long as a simulation may take to answer.
fn wait(window: &mut Harness<'static, Bench>, done: impl Fn(&Bench) -> bool) {
    let patience = Instant::now() + Duration::from_secs(60);
    while !done(window.state()) {
        assert!(Instant::now() < patience, "no answer");
        std::thread::sleep(Duration::from_millis(20));
        window.run_steps(1);
    }
}

/// Wrong version: a refusal is shown only on the Room tab, though the room list
/// is on every tab, or it is taken for a failure of the sound.
#[test]
fn a_refusal_shows_over_the_bench_tab_and_leaves_the_sound() {
    let options = Options {
        screenshot: None,
        after: 4.0,
        throttle: None,
        tab: Tab::Bench,
    };
    let session = Session::start().expect("a session");
    let mut window = Harness::builder()
        .with_size(egui::vec2(1280.0, 800.0))
        .build_ui_state(
            |ui, bench: &mut Bench| {
                let mut frame = eframe::Frame::_new_kittest();
                eframe::App::ui(bench, ui, &mut frame);
            },
            Bench::new(session, options, Default::default()),
        );
    wait(&mut window, |bench| {
        bench.telemetry().heard.is_some() && bench.audio_status() != "audio: starting"
    });
    let status = window.state().audio_status().to_string();
    let why = "cannot listen there";
    let refused = SimEvent::ListeningRefused(why.to_string());
    window.state_mut().hear(refused);
    window.run_steps(3);
    window.get_by_label(why);
    assert_eq!(window.state().audio_status(), status);

    // Another room heard ends the matter.
    let rooms = window.get_all_by_role(Role::ComboBox).nth(1);
    rooms.expect("the room list").click();
    window.run_steps(3);
    window.get_by_label("garage").click();
    window.run_steps(1);
    wait(&mut window, |bench| {
        bench.telemetry().acoustic_environment == "garage"
    });
    window.run_steps(3);
    assert!(window.query_by_label(why).is_none());
}

/// Wrong version: a value still in its field is dropped with the tab.
#[test]
fn a_value_still_being_typed_is_sent_when_the_tab_is_left() {
    let options = Options {
        screenshot: None,
        after: 4.0,
        throttle: None,
        tab: Tab::Room,
    };
    let session = Session::start().expect("a session");
    let mut window = Harness::builder()
        .with_size(egui::vec2(1280.0, 800.0))
        .build_ui_state(
            |ui, bench: &mut Bench| {
                let mut frame = eframe::Frame::_new_kittest();
                eframe::App::ui(bench, ui, &mut frame);
            },
            Bench::new(session, options, Default::default()),
        );
    wait(&mut window, |bench| bench.telemetry().heard.is_some());
    let [_, y, z] = window
        .state()
        .telemetry()
        .heard
        .as_ref()
        .expect("heard")
        .point;
    window
        .get_by_role_and_label(Role::TextInput, "X, right")
        .focus();
    window.run_steps(3);
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    window.event(Event::Text("2.337".to_string()));
    window.run_steps(3);
    // A click as a hand makes one, down in one frame and up in the next.
    let other = window.get_by_label("Bench").rect().center();
    window.event(Event::PointerMoved(other));
    for pressed in [true, false] {
        window.event(Event::PointerButton {
            pos: other,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        });
        window.run_steps(1);
    }
    window.run_steps(3);
    let moves: Vec<_> = window
        .state()
        .sent()
        .iter()
        .filter(|command| matches!(command, Command::SetListeningPosition(_)))
        .collect();
    assert_eq!(moves.len(), 1, "{moves:?}");
    assert_eq!(moved_to(moves[0]), [2.337, y, z]);
}

/// The label drawn at the marker, and the room it takes.
fn label(window: &Shown) -> (String, egui::Rect) {
    let shapes = &window.output().shapes;
    let found = shapes.iter().find_map(|clipped| match &clipped.shape {
        egui::Shape::Text(text) if text.galley.text().starts_with("you,") => {
            let words = text.galley.text().to_string();
            Some((words, text.visual_bounding_rect()))
        }
        _ => None,
    });
    found.expect("a label at the marker")
}

/// Wrong version: a view draws a bare "you", or cuts its label at the edge when
/// the listener is dragged out of the picture.
#[test]
fn each_view_labels_the_marker_with_the_hidden_value_in_full() {
    let mut window = window();
    hear(
        &mut window,
        ListeningPosition::Custom([-1.9, -0.5, 1.2]),
        [-1.9, -0.5, 1.2],
    );
    assert_eq!(label(&window).0, "you, 1.20 m up");
    let (marker, _) = drawn(&window, [-1.9, -0.5, 1.2]);
    window.event(Event::PointerMoved(marker));
    button(&mut window, marker, true);
    window.event(Event::PointerMoved(marker - vec2(2000.0, 2000.0)));
    window.run_steps(2);
    let canvas = window
        .ctx
        .read_response(Id::new(CANVAS))
        .expect("drawn")
        .rect;
    let (words, at) = label(&window);
    assert!(canvas.contains_rect(at), "{words} at {at:?} in {canvas:?}");
    button(&mut window, marker, false);

    window.state_mut().tab.plane = Plane::Side;
    window.run();
    assert_eq!(label(&window).0, "you, 1.90 m left");
}

/// Types `value` over X and leaves the field.
fn type_x(window: &mut Shown, value: &str) {
    window
        .get_by_role_and_label(Role::TextInput, "X, right")
        .focus();
    window.run();
    window.key_press_modifiers(egui::Modifiers::COMMAND, egui::Key::A);
    window.event(Event::Text(value.to_string()));
    window.run();
    window.key_press(egui::Key::Enter);
    window.run();
}

/// Takes the simulation to be in `room`, heard from `point`.
fn moved_into(window: &mut Shown, room: &str, position: ListeningPosition, point: [f32; 3]) {
    window.state_mut().telemetry.acoustic_environment = room.to_string();
    hear(window, position, point);
}

/// Wrong version: the line goes by the last place asked for, heard or not, or
/// Automatic does not forget the place, or a place heard on the way to a
/// refused one is not taken for accepted.
#[test]
fn a_room_that_cannot_take_the_accepted_place_says_so() {
    let line = "Your place does not fit in garage. Listening from Beside until it does.";
    let far = [30.0, 0.0, 1.2];
    let beside = [1.9, 0.0, 1.2];
    let mut window = window();
    moved_into(&mut window, "asphalt", ListeningPosition::Beside, beside);
    type_x(&mut window, "30");
    moved_into(&mut window, "asphalt", ListeningPosition::Custom(far), far);
    moved_into(&mut window, "garage", ListeningPosition::Beside, beside);
    window.get_by_label(line);
    moved_into(&mut window, "asphalt", ListeningPosition::Custom(far), far);
    assert!(window.query_by_label_contains("does not fit").is_none());

    // A refused place shows its reason alone and is not what is kept.
    moved_into(&mut window, "garage", ListeningPosition::Beside, beside);
    type_x(&mut window, "35");
    window
        .state_mut()
        .tab
        .refused("cannot listen there".to_string());
    window.run();
    window.get_by_label("cannot listen there");
    assert!(window.query_by_label_contains("does not fit").is_none());
    moved_into(&mut window, "asphalt", ListeningPosition::Custom(far), far);
    assert!(window.query_by_label_contains("does not fit").is_none());

    // Two asked before an answer: the first is heard, the second refused.
    type_x(&mut window, "20");
    type_x(&mut window, "90");
    let near_by = [20.0, 0.0, 1.2];
    moved_into(
        &mut window,
        "asphalt",
        ListeningPosition::Custom(near_by),
        near_by,
    );
    window
        .state_mut()
        .tab
        .refused("cannot listen there".to_string());
    moved_into(
        &mut window,
        "street",
        ListeningPosition::Custom(near_by),
        near_by,
    );
    assert!(window.query_by_label_contains("does not fit").is_none());

    window.get_by_label("Automatic").click();
    window.run();
    moved_into(&mut window, "asphalt", ListeningPosition::Beside, beside);
    assert!(window.query_by_label_contains("does not fit").is_none());
}
