//! A compiled path, once built and primed, plays without the allocator.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use rust_engine_sim::audio::gas_path::EnginePath;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::compiled::format::{
    Channel, Compiled, EnvironmentRecord, Header, Knock, Point, Rate, SampleType, Samples,
    Settings, WallRecord,
};
use rust_engine_sim::environment::Environment;

const RATE: u32 = 48_000;
const RPM: f64 = 4_100.0;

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

/// Eight cylinders, two tailpipes, an intake mouth and two walls over three
/// cycles, each with a knock.
fn compiled() -> Compiled {
    let n = [1400u32, 1405, 1402];
    let samples: usize = n.iter().map(|&n| n as usize).sum();
    let mut channels = Vec::new();
    let mut data = Vec::new();
    let mut add = |name: String, rate: Rate, value: f32| {
        let count = match rate {
            Rate::Angle => samples,
            _ => 64 * n.len(),
        };
        channels.push(Channel {
            name,
            unit: String::new(),
            sample: SampleType::F32,
            rate,
        });
        data.push(Samples::F32(
            (0..count)
                .map(|i| value * (1.0 + 0.01 * (i % 7) as f32))
                .collect(),
        ));
    };
    for mouth in ["exhaust0", "exhaust1", "intake0"] {
        add(format!("{mouth}.volume_flow"), Rate::Angle, 0.01);
        add(format!("{mouth}.density"), Rate::Fixed64, 0.5);
        add(format!("{mouth}.sound_speed"), Rate::Fixed64, 500.0);
        add(format!("{mouth}.excess"), Rate::Fixed64, 400.0);
    }
    for i in 0..8 {
        add(format!("cylinder{i}.pressure"), Rate::Angle, 1.0e5);
    }
    for i in 0..2 {
        add(format!("wall{i}.pressure"), Rate::Angle, 100.0);
        add(format!("wall{i}.sound_speed"), Rate::Fixed64, 500.0);
        add(format!("wall{i}.density"), Rate::Fixed64, 0.5);
    }
    let wall = WallRecord {
        part: "pipe".to_string(),
        silencer: 0,
        branch: 0,
        metal: "steel".to_string(),
        density: 7_800.0,
        youngs_modulus: 2.0e11,
        poisson_ratio: 0.3,
        thickness: 0.0015,
        diameter: 0.06,
        length: 1.0,
        area: 0.2,
        along: 0.5,
    };
    let knocks = (0..3)
        .map(|cycle| Knock {
            cycle,
            sample: 100,
            cylinder: cycle,
            intensity: 1.0,
        })
        .collect();
    Compiled {
        header: Header {
            engine: "test".to_string(),
            required: Vec::new(),
            sample_rate: RATE,
            cylinders: 8,
            settings: Settings {
                cell_length: 0.08,
                cfl: 0.9,
                settle_cycles: 20,
                settle_seconds: 0.0,
                min_cycles: 5,
                seconds: 1.0,
            },
            environment: EnvironmentRecord {
                pressure: 101_325.0,
                temperature: 293.0,
                relative_humidity: 0.5,
            },
            exhaust_mouths: vec![0.003, 0.003],
            intake_mouths: vec![0.005],
            walls: vec![wall.clone(), wall],
            channels,
            points: Vec::new(),
        },
        points: vec![Point {
            rpm: RPM,
            throttle: 1.0,
            n: n.to_vec(),
            knocks,
            channels: data,
        }],
    }
}

#[test]
fn a_compiled_path_plays_without_allocating() {
    let preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
    let block = preset.block(Environment::default());
    let file = compiled();
    let mut path = EnginePath::compiled(&block, RATE as f32, &file, 0).unwrap();
    path.prime(RPM);
    let turned = RPM / 120.0 / f64::from(RATE);
    let (mut exhaust, mut intake) = ([0.0f32; 2], [0.0f32; 1]);
    let mut knocks = 0;

    COUNTING.set(true);
    for k in 0..100_000 {
        path.step(turned, &mut exhaust, &mut intake);
        if k % 64 == 0 {
            path.tune();
        }
        if k % 200 == 0 {
            knocks = path.knocks()[0];
        }
        std::hint::black_box((exhaust, intake));
    }
    COUNTING.set(false);
    let during = ALLOCATIONS.get();

    assert_eq!(during, 0, "allocations and frees while playing");
    assert!(knocks > 10, "the loop went round: {knocks}");
    assert!(path.failure().is_none());
    // The counter does count.
    COUNTING.set(true);
    drop(std::hint::black_box(Box::new(1u64)));
    COUNTING.set(false);
    assert_eq!(ALLOCATIONS.get(), 2);
}
