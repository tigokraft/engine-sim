use super::*;
use crate::bench::EnginePreset;
use crate::environment::Environment;

fn feed() -> GasFeed {
    let block = EnginePreset::inline_four().block(Environment::default());
    let options = LiveOptions::default();
    start(&block, 48_000.0, &options).expect("a solver").0
}

#[test]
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

/// A pipe the solver cannot step ends its thread, on the last grid as on the
/// first, and letting go of the feed does not wait for it.
#[test]
fn a_solver_that_cannot_step_its_exhaust_is_dead_and_let_go() {
    let (done, ended) = std::sync::mpsc::channel();
    thread::spawn(move || {
        let mut preset = EnginePreset::inline_four();
        preset.exhaust.tailpipe.length = 1e-7;
        let mut block = preset.block(Environment::default());
        block.prime_ring(3_000.0);
        let (mut feed, _tap) = start(&block, 48_000.0, &LiveOptions::default()).expect("a solver");
        feed.update(&block, 3_000.0, false);
        while !feed.dead() {
            thread::sleep(Duration::from_millis(5));
        }
        done.send(()).expect("the test waits");
        drop(feed);
        done.send(()).expect("the test waits");
    });
    for what in ["the solver dies", "the feed is let go"] {
        ended.recv_timeout(Duration::from_secs(60)).expect(what);
    }
}

/// Every path holds the feed's stop flag: each grid, with the cutout shut and
/// open. They are all built before `start` returns, and a solver that has been
/// fed nothing only parks, so the count does not depend on time.
#[test]
fn every_path_of_the_solver_holds_the_stop_flag() {
    let mut block = EnginePreset::inline_four().block(Environment::default());
    block.exhaust.cutout_fitted = true;
    let (feed, _tap) = start(&block, 48_000.0, &LiveOptions::default()).expect("a solver");
    // The feed's own, and two grids by two states of the cutout.
    assert_eq!(Arc::strong_count(&feed.shared.stop), 5);
}
