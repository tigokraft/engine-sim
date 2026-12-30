//! Loading an engine that is not in the catalogue, and surviving a bad one.

use std::f64::consts::PI;
use std::mem::ManuallyDrop;
use std::sync::mpsc;

use super::*;
use crate::ui::telemetry::Loaded;

/// The frozen copy of the S65's file, so that the engine under test is one the catalogue has not.
pub(super) fn s65() -> EnginePreset {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/app/tests/fixtures/bmw_s65.toml"
    );
    let text = std::fs::read_to_string(path).expect("the S65's file");
    EnginePreset::from_toml(&text).expect("it loads")
}

pub(super) fn named(name: &'static str) -> Loaded {
    let mut preset = s65();
    preset.name = name;
    Loaded(Arc::new(preset))
}

pub(super) fn load(session: &Session, engine: Loaded) {
    session
        .commands()
        .send(Command::LoadEngine(engine))
        .expect("the thread is listening");
}

/// The telemetry once `done` accepts it; fails after 60 s.
pub(super) fn wait_for(session: &Session, done: impl Fn(&Telemetry) -> bool) -> Telemetry {
    let mut telemetry = Telemetry::default();
    let started = Instant::now();
    loop {
        session.read_telemetry(&mut telemetry);
        if done(&telemetry) {
            return telemetry;
        }
        assert!(
            started.elapsed() < Duration::from_secs(60),
            "stuck on {:?}",
            telemetry.preset_name
        );
        thread::sleep(Duration::from_millis(10));
    }
}

/// The reason of the next `EngineFailed`; fails after 60 s.
pub(super) fn failure(session: &Session) -> String {
    let started = Instant::now();
    while started.elapsed() < Duration::from_secs(60) {
        if let Ok(SimEvent::EngineFailed(why)) =
            session.events().recv_timeout(Duration::from_millis(50))
        {
            return why;
        }
    }
    panic!("no engine failure was reported");
}

/// The reason of the next `SolverStopped`; fails after 60 s, or on an
/// `EngineFailed`, which would have the front end forget a running engine.
fn solver_stopped(session: &Session) -> String {
    let started = Instant::now();
    while started.elapsed() < Duration::from_secs(60) {
        match session.events().recv_timeout(Duration::from_millis(50)) {
            Ok(SimEvent::SolverStopped(why)) => return why,
            Ok(SimEvent::EngineFailed(why)) => panic!("the engine was given up: {why}"),
            _ => {}
        }
    }
    panic!("no stopped solver was reported");
}

/// Stops the session from another thread, so that a hang fails.
pub(super) fn stop(session: Session) {
    let (done, stopped) = mpsc::channel();
    thread::spawn(move || done.send(session.stop()));
    stopped
        .recv_timeout(Duration::from_secs(30))
        .expect("the session stops")
        .expect("the thread ends cleanly");
}

#[test]
fn the_same_name_loaded_again_refreshes_the_spec_line() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Twice"));
    // 8 x pi/4 x 0.092^2 x 0.0752 m^3 = 3.999 L, and the S65's 12:1.
    wait_for(&session, |t| t.preset_spec == "4.0 L  8 cyl  12.0:1");

    let mut bigger = s65();
    bigger.name = "Twice";
    bigger.model.geometry.bore = 0.100;
    let litres = 8.0 * PI / 4.0 * 0.100_f64.powi(2) * 0.0752 * 1e3;
    assert_eq!(format!("{litres:.1}"), "4.7");
    load(&session, Loaded(Arc::new(bigger)));
    wait_for(&session, |t| t.preset_spec == "4.7 L  8 cyl  12.0:1");
    stop(session);
}

#[test]
fn changing_the_place_keeps_the_loaded_engine() {
    let session = Session::start().expect("the thread starts");
    let mut edited = s65();
    edited.name = "Edited";
    edited.redline = 7000.0;
    load(&session, Loaded(Arc::new(edited)));
    wait_for(&session, |t| t.preset_name == "Edited");

    let _ = session
        .commands()
        .send(Command::SelectAcousticEnvironment("garage".to_string()));
    let after = wait_for(&session, |t| t.acoustic_environment == "garage");
    assert_eq!(after.preset_name, "Edited");
    assert_eq!(after.redline, 7000.0);
    assert!(after.loaded);
    stop(session);
}

#[test]
fn choosing_the_catalogue_entry_again_leaves_the_loaded_engine() {
    let session = Session::start().expect("the thread starts");
    let first = wait_for(&session, |t| !t.preset_name.is_empty()).preset_name;
    load(&session, named("Mine"));
    wait_for(&session, |t| t.preset_name == "Mine" && t.loaded);

    let _ = session.commands().send(Command::SelectPreset(0));
    let back = wait_for(&session, |t| t.preset_name == first);
    assert!(!back.loaded);
    stop(session);
}

#[test]
fn an_engine_that_panics_being_built_is_reported_and_the_old_one_stays() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Good"));
    wait_for(&session, |t| t.preset_name == "Good");
    let _ = session.commands().send(Command::SetThrottle(0.5));
    wait_for(&session, |t| t.throttle_target == 0.5);

    load(&session, named("Bad __panic_build"));
    assert!(failure(&session).contains("injected build fault"));
    // The thread still takes commands, and the engine that was running was
    // never let go: one built again would have its pedal at 0.
    let _ = session.commands().send(Command::ToggleCut);
    let after = wait_for(&session, |t| t.manual_cut);
    assert_eq!(
        (
            after.preset_name.as_str(),
            after.throttle_target,
            after.loaded
        ),
        ("Good", 0.5, true)
    );
    stop(session);
}

#[test]
fn an_engine_that_panics_running_is_dropped_for_the_one_before() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Good"));
    wait_for(&session, |t| t.preset_name == "Good");

    load(&session, named("Bad __panic_step"));
    assert!(failure(&session).contains("injected step fault"));
    let _ = session.commands().send(Command::SetThrottle(0.25));
    let after = wait_for(&session, |t| t.throttle_target == 0.25);
    assert_eq!((after.preset_name.as_str(), after.loaded), ("Good", true));
    stop(session);
}

#[test]
fn a_panic_while_an_engine_is_discarded_still_loads_the_next() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Bad __panic_discard"));
    wait_for(&session, |t| t.preset_name == "Bad __panic_discard");

    load(&session, named("Next"));
    assert!(failure(&session).contains("injected discard fault"));
    wait_for(&session, |t| t.preset_name == "Next");
    stop(session);
}

#[test]
fn an_engine_that_panics_opening_its_audio_gives_way_to_the_one_before() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Good"));
    wait_for(&session, |t| t.preset_name == "Good");

    load(&session, named("Bad __panic_open"));
    assert!(failure(&session).contains("injected open fault"));
    // The old audio had gone, so the engine before is built again.
    let _ = session.commands().send(Command::SetThrottle(0.5));
    let after = wait_for(&session, |t| t.throttle_target == 0.5);
    assert_eq!((after.preset_name.as_str(), after.loaded), ("Good", true));
    stop(session);
}

#[test]
fn a_dead_solver_is_reported_once_and_the_engine_kept() {
    let session = Session::start().expect("the thread starts");
    load(&session, named("Quiet __dead_solver"));
    assert!(solver_stopped(&session).contains("Quiet"));
    let _ = session.commands().send(Command::SetThrottle(0.5));
    wait_for(&session, |t| t.throttle_target == 0.5);

    // Once for this engine, not once a step: a second would be here at once.
    let until = Instant::now() + Duration::from_secs(1);
    while Instant::now() < until {
        if let Ok(SimEvent::SolverStopped(why) | SimEvent::EngineFailed(why)) =
            session.events().recv_timeout(Duration::from_millis(50))
        {
            panic!("reported again: {why}");
        }
    }
    let _ = session.commands().send(Command::ToggleCut);
    let after = wait_for(&session, |t| t.manual_cut);
    assert_eq!(
        (
            after.preset_name.as_str(),
            after.throttle_target,
            after.loaded
        ),
        ("Quiet __dead_solver", 0.5, true)
    );

    // The next engine whose solver dies is reported too.
    load(&session, named("Again __dead_solver"));
    assert!(solver_stopped(&session).contains("Again"));
    stop(session);
}

/// The speed a bore of a kilometre gives is caught before the block is asked
/// to turn through it, which would take for ever.
#[test]
fn an_engine_that_runs_away_is_dropped_for_the_one_before() {
    // Not dropped if this fails: that would wait for the thread that hangs.
    let session = ManuallyDrop::new(Session::start().expect("the thread starts"));
    load(&session, named("Good"));
    wait_for(&session, |t| t.preset_name == "Good");

    let mut vast = s65();
    vast.name = "Vast";
    vast.model.geometry.bore = 1e6;
    load(&session, Loaded(Arc::new(vast)));
    failure(&session);
    wait_for(&session, |t| t.preset_name == "Good");
    stop(ManuallyDrop::into_inner(session));
}

/// Not 1e9 rpm: the drag at that speed brings it to a stop in one frame.
#[test]
fn a_frame_that_starts_too_fast_is_an_error() {
    let choice = Choice {
        preset: s65(),
        index: 0,
        loaded: true,
    };
    let (mut rig, _) = Rig::build(choice, Environment::default(), &Scene::default());
    rig.driveline.starter.engaged = false;
    rig.driveline.rpm = 100_000.0;
    assert!(advance(&mut rig, 1.0 / SIM_HZ, true).is_ok());
    rig.driveline.rpm = 1e6;
    assert!(advance(&mut rig, 1.0 / SIM_HZ, true).is_err());
}

#[test]
fn a_speed_or_torque_that_is_no_number_is_a_failure() {
    assert!(healthy(3000.0, 200.0));
    // Standing still, and braking.
    assert!(healthy(0.0, -40.0));
    // A frame's cost goes with its angle, so a speed has a most.
    assert!(healthy(400_000.0, 200.0));
    assert!(!healthy(400_001.0, 200.0));
    assert!(!healthy(-400_001.0, 200.0));
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(!healthy(bad, 200.0), "rpm {bad}");
        assert!(!healthy(3000.0, bad), "torque {bad}");
    }
}
