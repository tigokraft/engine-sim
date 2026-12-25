//! The car's body in the propagation path, on the BMW S65 as its file places
//! it: what each listening position hears of each source, and that rendering
//! it allocates nothing.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::f64::consts::TAU;

use rust_engine_sim::audio::car_body::{CarBody, DIFFRACTION_CENTRES_HZ};
use rust_engine_sim::audio::listening::{AcousticEnvironment, ListeningPosition};
use rust_engine_sim::audio::{
    Aperture, AperturePath, Listener, PropagationModel, PropagationSource,
};
use rust_engine_sim::bench::EnginePreset;

const RATE: f32 = 48_000.0;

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

/// The S65's sources: two tailpipes, the intake and the block.
struct Car {
    tailpipes: Vec<Aperture>,
    intake: Aperture,
    block: Aperture,
    body: CarBody,
    preset: EnginePreset,
}

impl Car {
    fn s65() -> Self {
        let preset =
            EnginePreset::from_file(concat!(env!("CARGO_MANIFEST_DIR"), "/engines/bmw_s65.toml"))
                .expect("the S65 file");
        let at = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
        let apertures = &preset.aperture_positions;
        let pipe_area = preset.exhaust.tailpipe.area as f32;
        let tailpipes = apertures
            .tailpipes
            .iter()
            .map(|&p| Aperture::new(at(p), pipe_area, [0.0, -1.0, 0.0]))
            .collect();
        let mouth = preset
            .intake
            .snorkel
            .as_ref()
            .map(|s| s.area)
            .expect("the S65's air guide") as f32;
        Self {
            tailpipes,
            intake: Aperture::new(at(apertures.intake), mouth, [0.0, 1.0, 0.0]),
            block: Aperture::new(at(apertures.block), 1.0e-6, [0.0, 0.0, 1.0]),
            body: apertures.car_body().expect("a car"),
            preset,
        }
    }

    fn places(&self) -> [(&'static str, [f32; 3]); 5] {
        let named = |p: ListeningPosition| p.point(&self.preset.aperture_positions);
        [
            ("beside", named(ListeningPosition::Beside)),
            ("tailpipe", named(ListeningPosition::Tailpipe)),
            ("chase", named(ListeningPosition::Chase)),
            ("trackside", named(ListeningPosition::Trackside)),
            ("front 1.5 m", [0.0, 0.5 * self.body.length + 1.5, 1.2]),
        ]
    }

    /// Octave gains of the exhaust, intake and block [dB re 1 m free].
    fn heard(&self, at: [f32; 3], body: Option<CarBody>) -> [[f64; 7]; 3] {
        let listener = Listener::new(at);
        let power = |aperture: Aperture, tailpipe: bool| {
            octave_power(
                AperturePath::new(aperture, RATE).with_body(body, tailpipe),
                &listener,
            )
        };
        let mut exhaust = [0.0; 7];
        for &pipe in &self.tailpipes {
            for (sum, p) in exhaust.iter_mut().zip(power(pipe, true)) {
                *sum += p;
            }
        }
        [exhaust, power(self.intake, false), power(self.block, false)]
            .map(|bands| bands.map(|p| 10.0 * p.log10()))
    }
}

/// Mean square gain of a path over each octave, the two ears averaged.
fn octave_power(mut path: AperturePath, listener: &Listener) -> [f64; 7] {
    const STEPS: usize = 16;
    let response: Vec<(f32, f32)> = (0..4_096)
        .map(|n| path.step_propagated(if n == 0 { 1.0 } else { 0.0 }, listener))
        .collect();
    std::array::from_fn(|band| {
        let centre = f64::from(DIFFRACTION_CENTRES_HZ[band]);
        let mut sum = 0.0;
        for step in 0..STEPS {
            let hz = centre * 2f64.powf((step as f64 + 0.5) / STEPS as f64 - 0.5);
            let turn = TAU * hz / f64::from(RATE);
            let (cos, sin) = (turn.cos(), turn.sin());
            let mut phase = (1.0f64, 0.0f64);
            let mut ears = [(0.0f64, 0.0f64); 2];
            for &(l, r) in &response {
                for (ear, x) in ears.iter_mut().zip([l, r]) {
                    ear.0 += f64::from(x) * phase.0;
                    ear.1 -= f64::from(x) * phase.1;
                }
                phase = (phase.0 * cos - phase.1 * sin, phase.0 * sin + phase.1 * cos);
            }
            sum += ears.iter().map(|e| e.0 * e.0 + e.1 * e.1).sum::<f64>() * 0.5;
        }
        sum / STEPS as f64
    })
}

fn mean(bands: [f64; 7]) -> f64 {
    bands.iter().sum::<f64>() / 7.0
}

#[test]
fn the_table_of_what_each_position_hears() {
    let car = Car::s65();
    println!("octaves 125 250 500 1k 2k 4k 8k Hz, dB re 1 m in free field");
    for (name, at) in car.places() {
        let (before, after) = (car.heard(at, None), car.heard(at, Some(car.body)));
        for (i, source) in ["tailpipes", "intake", "block"].iter().enumerate() {
            let row = |v: [f64; 7]| v.map(|x| format!("{x:6.1}")).join(" ");
            println!(
                "{name:12} {source:9} before {} | after {}",
                row(before[i]),
                row(after[i])
            );
        }
    }
}

#[test]
fn behind_the_car_the_exhaust_gains_on_the_engine_and_ahead_it_loses() {
    let car = Car::s65();
    let places = car.places();
    for (place, gains) in [(places[1], true), (places[4], false)] {
        let (name, at) = place;
        let (before, after) = (car.heard(at, None), car.heard(at, Some(car.body)));
        for other in [1, 2] {
            let lead = |v: &[[f64; 7]; 3]| mean(v[0]) - mean(v[other]);
            let change = lead(&after) - lead(&before);
            assert!(
                if gains { change > 1.0 } else { change < -1.0 },
                "{name}, source {other}: {change} dB"
            );
        }
    }
}

/// A source a metre clear of the car, so that neither the line to an ear nor
/// its bounce off the road passes near an edge. The S65's own pipes end 23 cm
/// above the bumper's lower edge, where the lit-side formula still takes a
/// little at 125 Hz.
#[test]
fn a_free_line_of_sight_is_unchanged_sample_for_sample() {
    let car = Car::s65();
    let listener = Listener::new([0.3, -7.0, 1.2]);
    let mut pipe = car.tailpipes[1];
    pipe.position[1] -= 1.2;
    let mut bare = AperturePath::new(pipe, RATE);
    let mut near = AperturePath::new(pipe, RATE).with_body(Some(car.body), true);
    for n in 0..2_048 {
        let x = if n % 97 == 0 { 1.0 } else { 0.0 };
        let (a, b) = (
            bare.step_propagated(x, &listener),
            near.step_propagated(x, &listener),
        );
        assert_eq!(
            (a.0.to_bits(), a.1.to_bits()),
            (b.0.to_bits(), b.1.to_bits()),
            "sample {n}"
        );
    }
}

#[test]
fn rendering_round_the_body_allocates_nothing() {
    let car = Car::s65();
    let asphalt = AcousticEnvironment::load("asphalt").unwrap();
    let garage = AcousticEnvironment::load("garage").unwrap();
    for environment in [asphalt, garage] {
        let mut sources: Vec<PropagationSource> = car
            .tailpipes
            .iter()
            .enumerate()
            .map(|(i, &ap)| PropagationSource::new(format!("tailpipe_{i}"), ap, RATE, true))
            .collect();
        sources.push(PropagationSource::new("intake_0", car.intake, RATE, false));
        sources.push(PropagationSource::new("block", car.block, RATE, false));
        let mut model =
            PropagationModel::from_sources(Listener::new([1.5, 3.0, 1.2]), sources, RATE)
                .with_body(Some(car.body))
                .with_environment(environment.clone());
        // A car driving past has its paths worked out anew for every sample.
        model.set_velocity([0.0, 20.0, 0.0]);
        ALLOCATIONS.with(|n| n.set(0));
        COUNTING.with(|c| c.set(true));
        let mut heard = 0.0f32;
        for n in 0..4_800 {
            model.update_motion(1.0 / RATE);
            let x = if n == 0 { 1.0 } else { 0.0 };
            let (l, r) = model.step_sources(&[x, x, x, x], None);
            heard += l.abs() + r.abs();
        }
        COUNTING.with(|c| c.set(false));
        assert_eq!(ALLOCATIONS.with(Cell::get), 0, "{environment}");
        assert!(heard > 0.0 && heard.is_finite(), "{environment}: {heard}");
    }
}
