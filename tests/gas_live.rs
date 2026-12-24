//! The live gas exhaust, driven as the application drives it but with no sound
//! device: the callback's side is called from the test.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::thread;
use std::time::{Duration, Instant};

use rust_engine_sim::audio::gas_live::{self, GasFeed, LiveOptions};
use rust_engine_sim::audio::{EngineControls, EngineSynth, SnapshotSource};
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::engine_block::EngineBlock;
use rust_engine_sim::physics::gas_exhaust::build::Grid;

const RATE: f32 = 48_000.0;
const FRAMES: usize = 512;

thread_local! {
    static COUNTING: Cell<bool> = const { Cell::new(false) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

/// The system's allocator, counting what the thread that asked for it does.
struct Counting;

fn note() {
    if COUNTING.try_with(Cell::get).unwrap_or(false) {
        let _ = ALLOCATIONS.try_with(|n| n.set(n.get() + 1));
    }
}

// SAFETY: every call is passed on to `System` unchanged.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        note();
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        note();
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// An engine, its synth and a live exhaust on a grid coarse enough for any
/// machine to solve.
struct Rig {
    block: EngineBlock,
    source: SnapshotSource,
    synth: EngineSynth,
    feed: GasFeed,
    output: Vec<f32>,
    cutout: bool,
}

impl Rig {
    fn new(preset: &EnginePreset) -> Self {
        Self::on(preset.block(Environment::default()), preset)
    }

    fn on(mut block: EngineBlock, preset: &EnginePreset) -> Self {
        for _ in 0..600 {
            block.update(1.0 / 240.0, 3_000.0);
        }
        let source = preset.snapshot_source(&block);
        let mut synth = EngineSynth::new(preset.synth_config(&block, RATE));
        let options = LiveOptions {
            threads: 2,
            grids: vec![Grid {
                cell_length: 0.08,
                cfl: 0.8,
            }],
        };
        let (feed, tap) = gas_live::start(&block, RATE, &options).expect("a live exhaust");
        synth.set_live_gas(tap);
        Self {
            block,
            source,
            synth,
            feed,
            output: vec![0.0; 2 * FRAMES],
            cutout: false,
        }
    }

    /// One physics frame's worth of state and one callback, after giving the
    /// solver all the time it wants: a machine of any speed.
    fn callback(&mut self) {
        let stats = self.feed.stats().clone();
        let dt = FRAMES as f64 / f64::from(RATE);
        self.block.update(dt, 3_000.0);
        let snapshot = self
            .source
            .sample(&self.block, 3_000.0, dt, EngineControls::wide_open());
        self.synth.set_snapshot(&snapshot);
        self.feed.update(&self.block, 3_000.0, 0.0, self.cutout);
        let waiting = Instant::now();
        while stats.enabled() && (stats.ahead() as usize) < stats.target() {
            assert!(!stats.failed(), "the solver failed");
            assert!(
                waiting.elapsed() < Duration::from_secs(20),
                "the solver stalled {} samples ahead",
                stats.ahead()
            );
            thread::sleep(Duration::from_micros(200));
        }
        self.synth.render(&mut self.output, 2);
        assert!(self.output.iter().all(|s| s.is_finite()));
    }
}

#[test]
fn a_solver_that_keeps_up_never_runs_dry_and_the_callback_never_allocates() {
    let mut rig = Rig::new(&EnginePreset::cross_plane_v8());
    for _ in 0..20 {
        rig.callback();
    }
    assert!(rig.feed.stats().playing(), "the gas is not being heard");

    // Twenty seconds of playback.
    for i in 0..(20.0 * RATE) as usize / FRAMES {
        // Away to the waveguide and back once, which the callback does too.
        if i == 100 || i == 200 {
            rig.feed.stats().set_enabled(i == 200);
        }
        rig.callback();
        // Measured apart from the waiting and the physics around it.
        COUNTING.set(true);
        rig.synth.render(&mut [0.0; 2 * 32], 2);
        COUNTING.set(false);
    }
    assert_eq!(ALLOCATIONS.get(), 0);
    assert_eq!(rig.feed.stats().underruns(), 0);
    assert!(rig.feed.stats().playing());
}

#[test]
fn the_gas_turns_in_step_with_the_synth() {
    let mut rig = Rig::new(&EnginePreset::cross_plane_v8());
    // Three seconds, the gas having started wherever it did.
    for _ in 0..280 {
        rig.callback();
    }
    let error = rig.feed.stats().crank_error();
    assert!(error.abs() < 0.02, "{error} of a cycle");
    // And it stays there.
    let mut worst = 0.0f32;
    for _ in 0..200 {
        rig.callback();
        worst = worst.max(rig.feed.stats().crank_error().abs());
    }
    assert!(worst < 0.02, "{worst} of a cycle");
}

#[test]
fn every_catalogue_engine_starts_solves_and_stops() {
    for preset in EnginePreset::catalogue() {
        let mut rig = Rig::new(&preset);
        for _ in 0..10 {
            rig.callback();
        }
        let stats = rig.feed.stats().clone();
        assert!(stats.playing(), "{}: not playing", preset.name);
        assert_eq!(stats.underruns(), 0, "{}", preset.name);
        // Dropping the rig joins the solver, as a change of preset does.
        drop(rig);
    }
}

#[test]
fn opening_and_shutting_the_cutout_keeps_the_gas_playing() {
    let preset = EnginePreset::cross_plane_v8();
    let mut block = preset.block(Environment::default());
    block.exhaust.cutout_fitted = true;
    let mut rig = Rig::on(block, &preset);
    for open in [false, true, false] {
        rig.cutout = open;
        for _ in 0..40 {
            rig.callback();
        }
        assert!(rig.feed.stats().playing(), "cutout open: {open}");
    }
    assert_eq!(rig.feed.stats().underruns(), 0);
}
