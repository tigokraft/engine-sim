//! Where the running engine is heard from, and the engine left alone by it.

use super::load_tests::{failure, load, named, s65, stop, wait_for};
use super::*;
use crate::audio::SourceOverride;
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
