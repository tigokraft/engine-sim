use super::*;

#[test]
fn a_pedal_held_through_a_load_is_sent_again() {
    let mut pedal = Pedal::default();
    assert_eq!(pedal.next(0.0), None);
    assert_eq!(pedal.next(0.7), Some(Command::SetThrottle(0.7)));
    assert_eq!(pedal.next(0.7), None);
    pedal.engine_changed();
    assert_eq!(pedal.next(0.7), Some(Command::SetThrottle(0.7)));
    // Let go: the engine that was told 0.7 is told 0.
    assert_eq!(pedal.next(0.0), Some(Command::SetThrottle(0.0)));
}

#[test]
fn typing_or_an_open_list_takes_the_keys_from_the_engine() {
    assert!(bench_keys(false, false));
    assert!(!bench_keys(true, false));
    assert!(!bench_keys(false, true));
}

#[test]
fn only_unsaved_changes_in_a_real_window_ask() {
    assert!(must_ask(true, false));
    assert!(!must_ask(false, false));
    assert!(!must_ask(true, true));
}

#[test]
#[ignore = "piece: window"]
fn a_released_pedal_is_told_to_an_engine_that_may_have_kept_its_own() {
    let mut pedal = Pedal::default();
    assert_eq!(pedal.next(0.7), Some(Command::SetThrottle(0.7)));
    // A load that failed leaves the old engine running, still at 0.7.
    pedal.engine_changed();
    assert_eq!(pedal.next(0.0), Some(Command::SetThrottle(0.0)));
    assert_eq!(pedal.next(0.0), None);
}
