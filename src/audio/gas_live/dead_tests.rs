use super::*;
use crate::bench::EnginePreset;
use crate::environment::Environment;

fn feed() -> GasFeed {
    let block = EnginePreset::inline_four().block(Environment::default());
    let options = LiveOptions::default();
    start(&block, 48_000.0, &options).expect("a solver").0
}

#[test]
#[ignore = "piece: session"]
fn a_solver_thread_that_panicked_is_reported_dead() {
    let mut feed = feed();
    assert!(!feed.dead(), "a running solver is alive");

    // The real solver is told to leave and one that panics takes its place.
    let real = feed.solver.take().expect("a solver thread");
    feed.shared.stop.store(true, Ordering::SeqCst);
    real.thread().unpark();
    real.join().expect("it leaves");
    feed.shared.stop.store(false, Ordering::SeqCst);
    let broken = thread::spawn(|| panic!("injected solver fault"));
    while !broken.is_finished() {
        thread::yield_now();
    }
    feed.solver = Some(broken);

    assert!(feed.dead());
}
