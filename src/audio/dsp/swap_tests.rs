//! Moving the listener while the engine sounds.
//!
//! Every limit here was set before the first run. The loudness limits compare a
//! move with steady renders at the two places it joins.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::f32::consts::PI;

use super::*;
use crate::analysis::render::{PHYSICS_HZ, PRIME_STEPS};
use crate::analysis::script::{RenderScript, Segment};
use crate::audio::listening::ListeningPosition;
use crate::audio::stream::place_queues;
use crate::audio::SnapshotSource;
use crate::bench::{Driveline, EnginePreset};
use crate::environment::Environment;

const FS: f32 = 48_000.0;
const FRAMES: usize = 512;
/// Half a second [samples].
const HALF_SECOND: usize = 24_000;
/// The buffer a move is asked for in: three seconds in, long after the start.
const MOVE_AT: usize = 281;
/// Five seconds.
const BUFFERS: usize = 469;

thread_local! {
    static COUNTING: Cell<bool> = const { Cell::new(false) };
    static CALLS: Cell<usize> = const { Cell::new(0) };
}

/// The system's allocator, counting what the thread that asked for it does.
struct Counting;

fn note() {
    if COUNTING.try_with(Cell::get).unwrap_or(false) {
        let _ = CALLS.try_with(|n| n.set(n.get() + 1));
    }
}

// SAFETY: every call is passed on to `System` unchanged.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        note();
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        note();
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        note();
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.realloc(ptr, layout, size) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        note();
        // SAFETY: the caller's contract is `System`'s.
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// Calls to the allocator `work` makes on this thread.
fn allocator_calls(work: impl FnOnce()) -> usize {
    CALLS.set(0);
    COUNTING.set(true);
    work();
    COUNTING.set(false);
    CALLS.get()
}

/// The S65 held at one speed.
struct Held {
    config: SynthConfig,
    snapshot: EngineSnapshot,
}

impl Held {
    fn idling() -> Self {
        let idle = EnginePreset::from_file("engines/bmw_s65.toml")
            .unwrap()
            .idle;
        Self::at(idle, 0.0)
    }

    fn at(rpm: f64, throttle: f64) -> Self {
        let preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
        let dt = 1.0 / PHYSICS_HZ;
        let script = RenderScript::new("p", "held", vec![Segment::hold(1.0, rpm, throttle)]);
        let controls = script.at(0.0).1;
        let mut block = preset.block(Environment::default());
        block.throttle = controls.throttle;
        let mut driveline = Driveline::new(&preset);
        driveline.rpm = rpm;
        driveline.throttle = controls.throttle;
        for _ in 0..PRIME_STEPS {
            driveline.govern_idle(&mut block, dt);
            block.update(dt, rpm);
        }
        let snapshot = SnapshotSource::with_induction(&block, preset.induction)
            .sample(&block, rpm, dt, controls);
        let mut config = preset.synth_config(&block, FS);
        config.group_sources = true;
        Self { config, snapshot }
    }

    fn synth(&self, environment: &str, position: ListeningPosition) -> EngineSynth {
        let mut config = self.config.clone();
        config.listening = Listening {
            position,
            environment: environment.parse().unwrap(),
        };
        EngineSynth::new(config)
    }

    /// [`BUFFERS`] of stereo from `synth`, which moves to `place` at [`MOVE_AT`].
    fn render(&self, mut synth: EngineSynth, place: Option<EngineSynth>) -> Vec<f32> {
        let mut place = place.map(EngineSynth::into_place);
        let mut sound = vec![0.0; BUFFERS * FRAMES * 2];
        for (i, out) in sound.chunks_exact_mut(FRAMES * 2).enumerate() {
            if i == MOVE_AT {
                if let Some(place) = place.take() {
                    let ramps = Ramps::between(synth.vantage(), place.vantage(), FS);
                    assert!(synth.request_swap(place, ramps).is_ok(), "refused");
                }
            }
            synth.set_snapshot(&self.snapshot);
            synth.render(out, 2);
        }
        sound
    }

    /// How long the farthest source takes to reach an ear at `point` [samples].
    fn longest_delay(&self, point: [f32; 3]) -> usize {
        let apertures = &self.config.aperture_positions;
        let farthest = apertures
            .tailpipes
            .iter()
            .chain([&apertures.intake, &apertures.block])
            .flat_map(|p| {
                // The ears are 0.18 m apart along x.
                [-0.09, 0.09].map(|ear| {
                    let [x, y, z] = [0, 1, 2].map(|i| p[i] as f32 - point[i]);
                    ((x - ear).powi(2) + y * y + z * z).sqrt()
                })
            })
            .fold(0.0, f32::max);
        // 343.2 m/s, air at 20 C.
        (farthest / 343.2 * FS) as usize
    }
}

fn custom(point: [f32; 3]) -> ListeningPosition {
    ListeningPosition::Custom(point)
}

/// The largest magnitude in frames `from..to`.
fn peak(sound: &[f32], from: usize, to: usize) -> f32 {
    sound[2 * from..2 * to]
        .iter()
        .fold(0.0, |most, x| most.max(x.abs()))
}

/// The largest step from one sample of a channel to its next in frames `from..to`.
fn step(sound: &[f32], from: usize, to: usize) -> f32 {
    sound[2 * from..2 * to]
        .windows(3)
        .fold(0.0, |most, x| most.max((x[2] - x[0]).abs()))
}

/// Frames of a render that are steady: all but its first second.
const STEADY: (usize, usize) = (FS as usize, BUFFERS * FRAMES);

/// A wrong body, room or position in the new place, or anything of the listener
/// left behind in the synth, moves a bit.
#[test]
fn a_move_before_the_first_sample_is_a_synth_built_there() {
    let held = Held::at(3000.0, 0.6);
    for (environment, position) in [
        ("asphalt", custom([7.5, 0.0, 1.2])),
        ("garage", custom([9.8, 14.8, 1.2])),
        ("cabin", ListeningPosition::Driver),
    ] {
        let mut built = held.synth(environment, position);
        let mut moved = held.synth("asphalt", ListeningPosition::Beside);
        let place = held.synth(environment, position).into_place();
        let ramps = Ramps::between(moved.vantage(), place.vantage(), FS);
        assert!(moved.request_swap(place, ramps).is_ok());
        assert!(!moved.swapping(), "{environment}: faded from nothing");
        assert_eq!(moved.config().listening, built.config().listening);

        let (mut a, mut b) = (vec![0.0; FRAMES * 2], vec![0.0; FRAMES * 2]);
        let mut loudest = 0.0f32;
        for buffer in 0..94 {
            for (synth, out) in [(&mut built, &mut a), (&mut moved, &mut b)] {
                synth.set_snapshot(&held.snapshot);
                synth.render(out, 2);
            }
            for (i, (x, y)) in a.iter().zip(&b).enumerate() {
                assert_eq!(
                    x.to_bits(),
                    y.to_bits(),
                    "{environment}: buffer {buffer}, {i}"
                );
                loudest = loudest.max(x.abs());
            }
        }
        assert!(loudest > 1e-4, "{environment}: nothing was heard");
    }
}

/// The two moves that get louder: to half a metre behind a tailpipe, and out of
/// the car. An exchange with no silence round it, no fade before it or a short
/// one after it breaks a bound.
#[test]
fn a_move_to_a_louder_place_fades_out_and_slowly_in() {
    let held = Held::idling();
    let behind = [0.45, -2.8, 0.35];
    let beside = ListeningPosition::Beside;
    for (from, to, point) in [
        (("asphalt", beside), custom(behind), behind),
        (
            ("cabin", ListeningPosition::Driver),
            beside,
            beside.point(&held.config.aperture_positions),
        ),
    ] {
        let there = || held.synth("asphalt", to);
        let old = held.render(held.synth(from.0, from.1), None);
        let new = held.render(there(), None);
        let moved = held.render(held.synth(from.0, from.1), Some(there()));
        let (old_peak, new_peak) = (
            peak(&old, STEADY.0, STEADY.1),
            peak(&new, STEADY.0, STEADY.1),
        );

        let start = MOVE_AT * FRAMES;
        assert_eq!(moved[..2 * start], old[..2 * start], "before the move");

        // 15 ms.
        let out = 720;
        let exchange = start + out;
        for k in 0..out {
            let gain = 0.5 + 0.5 * (PI * k as f32 / out as f32).cos();
            let found = peak(&moved, start + k, start + k + 1);
            assert!(found <= 1.2 * old_peak * gain, "{from:?} out {k}: {found}");
        }
        let hold = held.longest_delay(point);
        assert!(hold > 300, "{hold} samples are no distance");
        assert_eq!(peak(&moved, exchange, exchange + hold), 0.0, "{from:?}");
        let back = exchange + hold;
        for k in 0..HALF_SECOND {
            let gain = 0.5 - 0.5 * (PI * k as f32 / HALF_SECOND as f32).cos();
            let found = peak(&moved, back + k, back + k + 1);
            assert!(found <= 1.2 * new_peak * gain, "{from:?} in {k}: {found}");
        }
        // And it does come back.
        let after = peak(&moved, back + HALF_SECOND, STEADY.1);
        assert!(after > 0.5 * new_peak, "{from:?}: {after} of {new_peak}");
    }
}

/// Without any fade the exchange makes a step nine times the steady ones. The
/// silence itself is checked by
/// [`a_move_to_a_louder_place_fades_out_and_slowly_in`].
#[test]
fn a_move_away_makes_no_step_the_places_do_not() {
    let held = Held::at(8000.0, 1.0);
    let beside = || held.synth("asphalt", ListeningPosition::Beside);
    let trackside = || held.synth("asphalt", ListeningPosition::Trackside);
    let old = held.render(beside(), None);
    let new = held.render(trackside(), None);
    let moved = held.render(beside(), Some(trackside()));
    let steady = step(&old, STEADY.0, STEADY.1).max(step(&new, STEADY.0, STEADY.1));
    let start = MOVE_AT * FRAMES;
    let found = step(&moved, start - 1, start + FS as usize);
    assert!(found <= 1.05 * steady, "{found} against {steady}");
}

/// A wrong level after the move. Only towards the louder end: from it, the
/// place left would hide the same error in the one gone to.
#[test]
fn a_move_out_of_a_garage_corner_is_no_louder_than_its_end() {
    let held = Held::at(8000.0, 1.0);
    let beside = || held.synth("garage", ListeningPosition::Beside);
    let corner = held.synth("garage", custom([9.8, 14.8, 1.2]));
    let steady = peak(&held.render(beside(), None), STEADY.0, STEADY.1);
    let moved = held.render(corner, Some(beside()));
    // After the 15 ms of fading out.
    let found = peak(&moved, MOVE_AT * FRAMES + 720, STEADY.1);
    // 1 dB.
    assert!(
        found <= steady * 10f32.powf(1.0 / 20.0),
        "{found} against {steady}"
    );
}

/// What the DC blockers hold when the places are exchanged belongs to the old
/// one. Kept, an offset left in them is heard dying away in the new.
#[test]
fn a_move_forgets_the_offset_of_the_place_left() {
    let held = Held::idling();
    let mut synths = [(); 2].map(|()| {
        let mut synth = held.synth("asphalt", ListeningPosition::Beside);
        synth.set_snapshot(&held.snapshot);
        synth.render(&mut vec![0.0; HALF_SECOND * 2], 2);
        let place = held
            .synth("asphalt", ListeningPosition::Trackside)
            .into_place();
        let ramps = Ramps::between(synth.vantage(), place.vantage(), FS);
        assert!(synth.request_swap(place, ramps).is_ok());
        synth
    });

    // 15 ms out, silence, 30 ms in.
    let (out, back) = (720, 1440);
    let hold = held.longest_delay([7.5, 0.0, 1.2]);
    let mut loudest = 0.0f32;
    for k in 0..out + hold + back {
        if k == out {
            for blocker in &mut synths[1].dc {
                blocker.process(0.5);
            }
        }
        let mut frames = [[0.0f32; 2]; 2];
        for (synth, frame) in synths.iter_mut().zip(&mut frames) {
            synth.render(frame, 2);
        }
        if k >= out + hold {
            for (a, b) in frames[0].iter().zip(&frames[1]) {
                assert!((a - b).abs() <= 1e-6, "sample {k}: {a} and {b}");
                loudest = loudest.max(a.abs());
            }
        }
    }
    assert!(loudest > 1e-4, "nothing was heard");
}

/// A model, or the room's name beside it, dropped where the sound is made.
#[test]
fn a_move_leaves_the_allocator_alone() {
    let held = Held::idling();
    let mut synth = held.synth("asphalt", ListeningPosition::Beside);
    let mut place = Some(held.synth("garage", custom([9.8, 14.8, 1.2])).into_place());
    let mut out = vec![0.0; FRAMES * 2];
    synth.set_snapshot(&held.snapshot);
    synth.render(&mut out, 2);

    let mut retired = None;
    let calls = allocator_calls(|| {
        let next = place.take().expect("built");
        let ramps = Ramps::between(synth.vantage(), next.vantage(), FS);
        place = synth.request_swap(next, ramps).err();
        // Longer than the 15 ms, 58 ms and 30 ms of this move.
        for _ in 0..20 {
            synth.set_snapshot(&held.snapshot);
            synth.render(&mut out, 2);
            if let Some(old) = synth.take_retired() {
                retired = Some(old);
            }
        }
    });
    assert_eq!(calls, 0);
    assert!(place.is_none() && !synth.swapping(), "the move never ran");
    assert_eq!(synth.config().listening.environment.as_str(), "garage");
    let retired = retired.expect("the old place comes back");
    assert_eq!(retired.listening.environment.as_str(), "asphalt");
    // One made and one freed, so the count does count.
    assert_eq!(allocator_calls(|| drop(std::hint::black_box(vec![1u8]))), 2);
}

/// A second place put over the first mid-fade would jump, or lose the box it
/// replaced.
#[test]
fn a_place_sent_during_a_move_waits_for_it() {
    let held = Held::idling();
    let mut synth = held.synth("asphalt", ListeningPosition::Beside);
    let first = held
        .synth("asphalt", ListeningPosition::Trackside)
        .into_place();
    let second = held.synth("garage", ListeningPosition::Beside).into_place();
    let mut frame = [0.0; 2];
    synth.set_snapshot(&held.snapshot);
    synth.render(&mut frame, 2);

    let ramps = Ramps {
        out: 100,
        hold: 200,
        back: 300,
    };
    assert!(synth.request_swap(first, ramps).is_ok());
    let mut waiting = Some(second);
    let mut waited = 0;
    while let Some(second) = waiting.take() {
        waiting = synth.request_swap(second, ramps).err();
        if waiting.is_some() {
            waited += 1;
            assert!(waited < 2000, "never taken");
            synth.render(&mut frame, 2);
            let position = synth.config().listening.position;
            let expected = if waited <= 100 {
                ListeningPosition::Beside
            } else {
                ListeningPosition::Trackside
            };
            assert_eq!(position, expected, "after {waited} samples");
            if waited == 400 {
                assert!(synth.take_retired().is_some(), "the first place left");
            }
        }
    }
    assert!(waited >= 600, "taken after {waited} samples");
    for _ in 0..=600 {
        synth.render(&mut frame, 2);
    }
    assert!(!synth.swapping());
    assert_eq!(synth.config().listening.environment.as_str(), "garage");
    let left = synth.take_retired().expect("the second place left");
    assert_eq!(left.listening.position, ListeningPosition::Trackside);
}

/// Three places sent on while one is on its way or being moved to: whichever
/// had to wait, the newest is the one that counts.
#[test]
fn the_last_of_the_places_sent_is_the_one_in_force() {
    let held = Held::idling();
    let config_at = |environment: &str, position| {
        let mut config = held.config.clone();
        config.listening = Listening {
            position,
            environment: environment.parse().unwrap(),
        };
        config
    };
    let trackside = config_at("asphalt", ListeningPosition::Trackside);
    let chase = config_at("asphalt", ListeningPosition::Chase);
    let garage = config_at("garage", ListeningPosition::Beside);
    let tailpipe = config_at("asphalt", ListeningPosition::Tailpipe);

    // Muted, the callback does not run at all while the places are sent;
    // playing, a move is in its fade.
    for muted in [false, true] {
        let mut synth = held.synth("asphalt", ListeningPosition::Beside);
        let (mut sender, mut receiver) = place_queues(&synth);
        let mut out = vec![0.0; FRAMES * 2];
        synth.set_snapshot(&held.snapshot);
        synth.render(&mut out, 2);

        let mut calls = 0;
        let mut callback = |synth: &mut EngineSynth| {
            calls += allocator_calls(|| {
                receiver.service(synth);
                synth.render(&mut out, 2);
            });
        };
        sender.send(&trackside).unwrap();
        if !muted {
            callback(&mut synth);
            assert!(synth.swapping());
        }
        for config in [&chase, &tailpipe, &garage] {
            sender.send(config).unwrap();
            sender.service();
        }
        // Half a second for each move that may be a slow one.
        for _ in 0..200 {
            callback(&mut synth);
            sender.service();
        }
        assert!(!synth.swapping());
        assert_eq!(synth.config().listening, garage.listening, "muted {muted}");
        assert_eq!(calls, 0, "muted {muted}: the callback used the allocator");
    }
}

/// The session's configuration says 48 kHz whatever the device runs at: a
/// place built for that would put every delay and filter out.
#[test]
fn a_place_is_built_at_the_streams_rate() {
    let held = Held::at(3000.0, 0.6);
    let mut garage = held.config.clone();
    garage.listening.environment = "garage".parse().unwrap();
    let at_44100 = |config: &SynthConfig| {
        let mut config = config.clone();
        config.sample_rate = 44_100.0;
        EngineSynth::new(config)
    };
    let mut built = at_44100(&garage);
    let mut moved = at_44100(&held.config);
    let (mut sender, mut receiver) = place_queues(&moved);
    sender.send(&garage).unwrap();
    receiver.service(&mut moved);

    let (mut a, mut b) = (vec![0.0; FRAMES * 2], vec![0.0; FRAMES * 2]);
    for buffer in 0..40 {
        for (synth, out) in [(&mut built, &mut a), (&mut moved, &mut b)] {
            synth.set_snapshot(&held.snapshot);
            synth.render(out, 2);
        }
        assert_eq!(a, b, "buffer {buffer}");
    }
    assert!(peak(&a, 0, FRAMES) > 1e-4, "nothing was heard");
}
