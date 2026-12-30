//! Where the running engine is heard from, and the engine left alone by it.

use super::load_tests::{failure, load, named, s65, stop, wait_for};
use super::*;
use crate::audio::SourceOverride;
use crate::bench::DynoMode;
use crate::ui::telemetry::Loaded;

fn loaded(name: &'static str, change: impl FnOnce(&mut EnginePreset)) -> Loaded {
    let mut preset = s65();
    preset.name = name;
    change(&mut preset);
    Loaded(Arc::new(preset))
}

fn listen(session: &Session, position: Option<ListeningPosition>) {
    let _ = session
        .commands()
        .send(Command::SetListeningPosition(position));
}

/// Goes to the surroundings `name` and gives what is heard once there.
fn go_to(session: &Session, name: &str) -> Heard {
    let _ = session
        .commands()
        .send(Command::SelectAcousticEnvironment(name.to_string()));
    wait_for(session, |t| t.acoustic_environment == name)
        .heard
        .expect("published with the engine")
}

/// The telemetry once every command sent so far has been carried out. Moves the
/// pedal to `mark`, which must be new to it.
fn after_all(session: &Session, mark: f64) -> Telemetry {
    let _ = session.commands().send(Command::SetThrottle(mark));
    wait_for(session, |t| t.throttle_target == mark)
}

fn position(telemetry: &Telemetry) -> ListeningPosition {
    telemetry.heard.as_ref().expect("an engine runs").position
}

/// A position put back to the surroundings' own at each build is lost by the
/// first engine loaded.
#[test]
fn the_position_asked_for_outlives_the_engine() {
    let session = Session::start().expect("the thread starts");
    listen(&session, Some(ListeningPosition::Trackside));
    load(&session, named("Good"));
    let good = wait_for(&session, |t| t.preset_name == "Good");
    assert_eq!(position(&good), ListeningPosition::Trackside, "loaded");

    // The old audio goes before the new one fails, so this builds Good again.
    load(&session, named("Bad __panic_open"));
    assert!(failure(&session).contains("injected open fault"));
    let restored = after_all(&session, 0.5);
    assert_eq!(restored.preset_name, "Good");
    assert_eq!(
        position(&restored),
        ListeningPosition::Trackside,
        "restored"
    );

    load(&session, named("Worse __panic_step"));
    assert!(failure(&session).contains("injected step fault"));
    let back = after_all(&session, 0.25);
    assert_eq!(back.preset_name, "Good");
    assert_eq!(position(&back), ListeningPosition::Trackside, "given back");
    stop(session);
}

/// The driver's seat is also a point in a garage: were the cabin's own place
/// kept as if asked for, the listener would sit in no car there.
#[test]
fn the_cabins_own_place_is_left_with_the_cabin() {
    let session = Session::start().expect("the thread starts");
    for (wish, in_garage) in [
        (None, ListeningPosition::Beside),
        (
            Some(ListeningPosition::Trackside),
            ListeningPosition::Trackside,
        ),
    ] {
        listen(&session, wish);
        let cabin = go_to(&session, "cabin");
        assert_eq!(cabin.position, ListeningPosition::Driver, "{wish:?}");
        assert!(cabin.cabin);
        assert_eq!(go_to(&session, "garage").position, in_garage, "{wish:?}");
        go_to(&session, "asphalt");
    }
    stop(session);
}

/// The dyno's wall is 8 m behind the car. An engine let in there would run
/// silent in the place of the one that sounded.
#[test]
fn an_engine_the_room_cannot_hold_is_refused() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Good"));
    wait_for(&session, |t| t.preset_name == "Good");
    go_to(&session, "dyno");
    after_all(&session, 0.5);

    let long = || {
        loaded("Long", |preset| {
            preset.aperture_positions.tailpipes = vec![[0.0, -9.0, 0.35]];
        })
    };
    load(&session, long());
    let why = failure(&session);
    assert!(why.contains("Long") && why.contains("dyno"), "{why}");
    let _ = session.commands().send(Command::ToggleCut);
    let after = wait_for(&session, |t| t.manual_cut);
    // An engine built again would have its pedal at 0.
    assert_eq!(
        (
            after.preset_name.as_str(),
            after.throttle_target,
            after.loaded
        ),
        ("Good", 0.5, true)
    );

    // It is the room, not the engine.
    go_to(&session, "asphalt");
    load(&session, long());
    wait_for(&session, |t| t.preset_name == "Long");
    stop(session);
}

/// The mouths are those that sound: a trumpet over each cylinder where nothing
/// joins them, and a tailpipe where `[sources]` puts it.
#[test]
fn the_mouths_are_the_ones_that_sound() {
    let rig = |preset: EnginePreset| {
        let choice = Choice {
            preset,
            index: 0,
            loaded: true,
        };
        Rig::build(choice, Environment::default(), &Scene::default()).0
    };
    // Eight trumpets and two tailpipes.
    let open = heard(&rig(EnginePreset::flat_plane_v8()));
    assert_eq!(open.mouths.len(), 10);

    let mut moved = s65();
    let put = SourceOverride {
        position: Some([1.0, -1.5, 0.25]),
        ..SourceOverride::default()
    };
    moved.sources.insert("tailpipe_1".to_string(), put);
    let mouths = heard(&rig(moved)).mouths;
    assert_eq!(mouths[..2], [[-0.45, -2.3, 0.35], [1.0, -1.5, 0.25]]);
}

/// Lets the events of what has been done so far go by.
fn forget_events(session: &Session) {
    while session.events().try_recv().is_ok() {}
}

/// The reason of the next `ListeningRefused`; fails after 60 s, or on an event
/// that says the audio or the engine was touched.
fn refusal(session: &Session) -> String {
    match session.events().recv_timeout(Duration::from_secs(60)) {
        Ok(SimEvent::ListeningRefused(why)) => why,
        other => panic!("not refused: {other:?}"),
    }
}

/// Warms an engine up on the dyno with its trims moved, has `command` sent, and
/// checks once `arrived` that it is the same engine that runs on.
fn keeps_running(command: Command, arrived: impl Fn(&Telemetry) -> bool) {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Kept"));
    let cold = wait_for(&session, |t| t.preset_name == "Kept").coolant_k;
    for before in [
        Command::SetThrottle(1.0),
        Command::SetDynoMode(DynoMode::RpmHold { target_rpm: 3000.0 }),
        Command::TrimSpark(2.0),
        Command::TrimAfr(0.4),
    ] {
        let _ = session.commands().send(before);
    }
    let before = wait_for(&session, |t| {
        t.rpm > 2500.0 && t.coolant_k > cold + 0.2 && !t.curve.is_empty() && t.spark_trim != 0.0
    });
    assert_ne!(before.afr_trim, 0.0);
    assert!(!arrived(&before), "there already");
    forget_events(&session);

    let _ = session.commands().send(command);
    let after = wait_for(&session, arrived);
    assert_eq!(after.preset_name, "Kept");
    assert!(after.rpm > 2000.0, "{} rpm", after.rpm);
    assert!(after.coolant_k >= before.coolant_k, "{} K", after.coolant_k);
    assert!(after.curve.len() >= before.curve.len(), "a new curve");
    assert_eq!(after.spark_trim, before.spark_trim);
    assert_eq!(after.afr_trim, before.afr_trim);
    assert_eq!(after.dyno_mode, before.dyno_mode);
    assert_eq!(after.throttle_target, 1.0);
    // An audio opened again says so, whether it opens or not.
    let event = session.events().try_recv();
    assert!(event.is_err(), "{event:?}");
    stop(session);
}

#[test]
fn a_move_leaves_the_engine_running() {
    let there = ListeningPosition::Trackside;
    keeps_running(Command::SetListeningPosition(Some(there)), |t| {
        position(t) == there
    });
}

/// The S65's tailpipes are at (+-0.45, -2.3, 0.35) and the ears 0.18 m apart.
#[test]
fn a_place_that_cannot_be_had_is_refused_and_the_old_one_kept() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Good"));
    wait_for(&session, |t| t.preset_name == "Good");
    go_to(&session, "garage");
    listen(&session, Some(ListeningPosition::Trackside));
    let there = wait_for(&session, |t| position(t) == ListeningPosition::Trackside).heard;
    forget_events(&session);

    // Through the wall at 10 m, 0.31 m behind a tailpipe, and with an ear
    // 0.46 m beside one though the head is 0.55 m from it.
    for (point, mark) in [
        ([20.0, 0.0, 1.2], 0.1),
        ([0.45, -2.6, 0.35], 0.2),
        ([1.0, -2.3, 0.35], 0.3),
    ] {
        listen(&session, Some(ListeningPosition::Custom(point)));
        let why = refusal(&session);
        assert!(!why.is_empty());
        assert_eq!(after_all(&session, mark).heard, there, "{point:?}");
    }

    // 0.61 m behind it, and over the engine, nearer than that to the intake.
    for place in [
        ListeningPosition::Custom([0.45, -2.9, 0.35]),
        ListeningPosition::EngineBay,
    ] {
        listen(&session, Some(place));
        wait_for(&session, |t| position(t) == place);
    }
    let event = session.events().try_recv();
    assert!(event.is_err(), "{event:?}");

    // What was refused was not kept for the next engine either.
    listen(&session, Some(ListeningPosition::Custom([20.0, 0.0, 1.2])));
    refusal(&session);
    load(&session, named("Next"));
    let next = wait_for(&session, |t| t.preset_name == "Next");
    assert_eq!(position(&next), ListeningPosition::EngineBay);
    stop(session);
}

/// Published with a new engine only, the point would stay where it was.
#[test]
fn the_telemetry_follows_the_listener() {
    let session = Session::start().expect("the thread starts");
    let beside = wait_for(&session, |t| t.heard.is_some()).heard.unwrap();
    assert_eq!(beside.position, ListeningPosition::Beside);

    let point = [2.9, 1.5, 1.2];
    listen(&session, Some(ListeningPosition::Custom(point)));
    let moved = after_all(&session, 0.5).heard.unwrap();
    assert_eq!(moved.point, point);
    assert_eq!(moved.position, ListeningPosition::Custom(point));
    assert_eq!(moved.mouths, beside.mouths);

    listen(&session, None);
    assert_eq!(after_all(&session, 0.25).heard, Some(beside));
    stop(session);
}

/// The builder of a place panics on what it was not told of.
#[test]
fn a_panic_while_a_place_is_built_leaves_the_old_one() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Kept __panic_place"));
    wait_for(&session, |t| t.preset_name == "Kept __panic_place");
    after_all(&session, 0.5);
    forget_events(&session);

    listen(&session, Some(ListeningPosition::Trackside));
    assert!(refusal(&session).contains("injected place fault"));
    let _ = session.commands().send(Command::ToggleCut);
    let after = wait_for(&session, |t| t.manual_cut);
    assert_eq!(after.preset_name, "Kept __panic_place");
    assert_eq!(after.throttle_target, 0.5);
    assert_eq!(position(&after), ListeningPosition::Beside);
    stop(session);
}

/// Chosen from the list of rooms as the running engine's tests of a move do it.
#[test]
fn a_change_of_room_leaves_the_engine_running() {
    keeps_running(
        Command::SelectAcousticEnvironment("garage".to_string()),
        |t| t.acoustic_environment == "garage",
    );
}

/// A room whose file is missing, and one whose wall, 15 m back, stands before
/// where `[sources]` puts a tailpipe, are not the end of the audio.
#[test]
fn a_room_that_cannot_be_had_is_refused_and_the_old_one_kept() {
    let session = Session::start().expect("the thread starts");
    let far = loaded("Far", |preset| {
        let put = SourceOverride {
            position: Some([0.45, -20.0, 0.35]),
            ..SourceOverride::default()
        };
        preset.sources.insert("tailpipe_1".to_string(), put);
    });
    load(&session, far);
    let before = wait_for(&session, |t| t.preset_name == "Far").heard;
    after_all(&session, 0.5);
    forget_events(&session);

    for (room, says, mark) in [
        ("no_such_room", "no_such_room", 0.1),
        ("garage", "tailpipe_1", 0.2),
    ] {
        let _ = session
            .commands()
            .send(Command::SelectAcousticEnvironment(room.to_string()));
        let why = refusal(&session);
        assert!(why.contains(says), "{why}");
        let after = after_all(&session, mark);
        assert_eq!(after.acoustic_environment, "asphalt");
        assert_eq!(after.heard, before, "{room}");
        assert_eq!(after.preset_name, "Far");
    }
    let event = session.events().try_recv();
    assert!(event.is_err(), "{event:?}");
    stop(session);
}
