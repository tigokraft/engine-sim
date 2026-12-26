use super::*;
use crate::audio::car_body::DIFFRACTION_BANDS;
use crate::audio::listening::AcousticEnvironment;
use crate::audio::propagation::{Aperture, Listener, PropagationModel, PropagationSource};
use crate::bench::EnginePreset;

const FS: f32 = 48_000.0;

/// White noise from a counter.
fn noise(n: usize) -> f32 {
    let mut x = (n as u32).wrapping_add(1).wrapping_mul(0x9e37_79b9);
    x = (x ^ (x >> 15)).wrapping_mul(0x85eb_ca6b);
    x ^= x >> 13;
    x as f32 / u32::MAX as f32 * 2.0 - 1.0
}

/// The S65's tailpipes, intake and block, and one wall under the car.
fn s65() -> PropagationModel {
    let preset =
        EnginePreset::from_file(concat!(env!("CARGO_MANIFEST_DIR"), "/engines/bmw_s65.toml"))
            .expect("the S65 file");
    let places = &preset.aperture_positions;
    let source = |name: &str, at: [f64; 3], area: f32, facing: [f32; 3], exterior: bool| {
        let aperture = Aperture::new(at.map(|x| x as f32), area, facing);
        PropagationSource::new(name, aperture, FS, exterior)
    };
    let mut sources: Vec<PropagationSource> = places
        .tailpipes
        .iter()
        .map(|&at| source("tailpipe", at, 3.0e-3, [0.0, -1.0, 0.0], true))
        .collect();
    let [x, y, _] = places.block;
    sources.extend([
        source("intake", places.intake, 9.0e-3, [0.0, 1.0, 0.0], false),
        source("block", places.block, 1.0e-6, [0.0, 0.0, 1.0], false),
        source("wall", [x, y - 0.6, 0.2], 1.0e-6, [0.0, 0.0, -1.0], false),
    ]);
    let body = places.car_body();
    assert!(body.is_some(), "the S65 has a body");
    PropagationModel::from_sources(Listener::new([1.5, 3.0, 1.2]), sources, FS).with_body(body)
}

fn one_by_one(mut model: PropagationModel) -> PropagationModel {
    for source in &mut model.sources {
        let shadow = source.path.shadow.as_mut().expect("a body");
        shadow.rays.one_by_one = true;
    }
    model
}

fn environment(model: PropagationModel, name: &str) -> PropagationModel {
    model.with_environment(AcousticEnvironment::load(name).unwrap())
}

/// Stretch between two events [samples]. The farthest ray arrives in the first.
const STRETCH: usize = 1_500;
const STRETCHES: usize = 6;

/// What befalls a model as a stretch begins.
type Event = fn(PropagationModel, usize) -> PropagationModel;

/// The bits of every stem and of the sum, `event` at the start of each stretch
/// from the second on.
fn heard(mut model: PropagationModel, event: Event) -> Vec<(u32, u32)> {
    let sources = model.sources.len();
    let mut stems = vec![(0.0, 0.0); sources + 1];
    let mut inputs = vec![0.0; sources];
    let mut out = Vec::new();
    for stretch in 0..STRETCHES {
        if stretch > 0 {
            model = event(model, stretch);
        }
        for n in stretch * STRETCH..(stretch + 1) * STRETCH {
            for (i, x) in inputs.iter_mut().enumerate() {
                *x = noise(n * sources + i);
            }
            let sum = model.step_sources(&inputs, Some(&mut stems));
            for (l, r) in stems.iter().copied().chain([sum]) {
                out.push((l.to_bits(), r.to_bits()));
            }
        }
    }
    out
}

/// Beside the car, behind it, inside it (no rays) and ahead of it.
fn move_far(mut model: PropagationModel, stretch: usize) -> PropagationModel {
    const PLACES: [[f32; 3]; 5] = [
        [0.3, -4.0, 1.2],
        [0.0, 0.0, 0.8],
        [0.3, -4.0, 1.2],
        [0.0, 4.0, 0.3],
        [6.0, 0.0, 1.7],
    ];
    model.listener.position = PLACES[stretch - 1];
    model
}

#[test]
fn the_s65_is_the_scalar_path_to_the_bit() {
    let still: Event = |model, _| model;
    let creep: Event = |mut model, _| {
        // A millimetre is 0.14 of a sample: no allpass state is taken afresh.
        model.listener.position[1] -= 1.0e-3;
        model
    };
    let change: Event = |model, stretch| {
        environment(
            model,
            ["asphalt", "street", "asphalt", "grass"][stretch % 4],
        )
    };
    let reset: Event = |mut model, stretch| {
        if stretch % 2 == 1 {
            model.reset();
        }
        model
    };
    let monitor: Event = |mut model, stretch| {
        model.set_direct_monitoring(stretch % 2 == 1);
        model
    };
    let road: Event = |mut model, stretch| {
        // Nothing is solved again for this one.
        for source in &mut model.sources {
            source.path.ground_reflection = stretch % 2 == 0;
        }
        model
    };
    let cases: [(&str, &str, Event); 8] = [
        ("still, road", "asphalt", still),
        ("still, no road", "street", still),
        ("listener creeps", "asphalt", creep),
        ("listener jumps", "asphalt", move_far),
        ("environment changes", "asphalt", change),
        ("reset", "asphalt", reset),
        ("direct monitoring", "asphalt", monitor),
        ("road comes and goes", "asphalt", road),
    ];
    for (i, (name, place, event)) in cases.into_iter().enumerate() {
        let model = environment(s65(), place);
        let want = heard(one_by_one(model.clone()), event);
        let got = heard(model.clone(), event);
        if let Some(at) = got.iter().zip(&want).position(|(a, b)| a != b) {
            let row = model.sources.len() + 2;
            panic!("{name}: sample {}, output {}", at / row, at % row);
        }
        // Each event does something to the sound, or its row proves nothing.
        if i >= 2 {
            let undisturbed = heard(one_by_one(model), still);
            assert!(want != undisturbed, "{name} changed nothing");
        }
    }
}

/// Fans of `counts` rays, `None` where the line is free, no two rays alike.
fn retune(rays: &mut Rays, counts: [Option<usize>; 4], salt: usize) {
    for (f, (fan, count)) in rays.fans_mut().iter_mut().flatten().zip(counts).enumerate() {
        let in_use = fan.count;
        fan.free = count.is_none();
        fan.count = count.unwrap_or(0);
        for (i, ray) in fan.rays[..fan.count].iter_mut().enumerate() {
            let vary = |k: usize| 0.5 + 0.5 * noise(1_000 * salt + 100 * f + 10 * i + k);
            // From inside the linear read's reach to the far end of the line.
            ray.delay = match (salt + f + i) % 5 {
                0 => 1.0 + 0.4 * vary(0),
                1 => LINE as f32 - 10.0 * vary(0),
                _ => 2.0 + 0.5 * LINE as f32 * vary(0),
            };
            ray.gain = 0.1 + vary(1);
            ray.unsettled |= i >= in_use || salt % 2 != 1;
            ray.road.set_cutoff(FS, 2_000.0 + 1_000.0 * vary(2));
            ray.beam.set_cutoff(FS, 1_000.0 + 9_000.0 * vary(3));
            ray.air.set_cutoff(FS, 5_000.0 + 9_000.0 * vary(4));
            let mut gains = [0.0; DIFFRACTION_BANDS];
            for (band, gain) in gains.iter_mut().enumerate() {
                *gain = (0.3 + 0.7 * vary(5)) / (1.0 + vary(6) * band as f32);
            }
            ray.body.set(FS, &gains);
        }
    }
}

const LINE: usize = 500;

fn lines() -> [[DelayLine; 2]; 2] {
    std::array::from_fn(|_| std::array::from_fn(|_| DelayLine::with_max_delay(LINE + 4)))
}

/// What every ray of the source remembers, heard or not.
fn states(rays: &mut Rays) -> Vec<[u32; 8]> {
    rays.fans_mut()
        .iter()
        .flatten()
        .flat_map(|fan| fan.rays)
        .map(|ray| {
            let [a, b, c] = ray.body.state;
            let poles = [ray.road.value(), ray.beam.value(), ray.air.value()];
            let [road, beam, air] = poles;
            [ray.allpass.x, ray.allpass.y, road, beam, air, a, b, c].map(f32::to_bits)
        })
        .collect()
}

/// How loud the lines' input is at sample `i` of a turn: full, then down
/// through the denormal floor to a level far below it, nothing at all, and full
/// again before the next turn, which then finds states worth keeping.
fn fade(i: usize) -> f32 {
    match i {
        0..700 => 1.0,
        700..1_000 => 1.0e-20,
        1_000..2_000 => 10f32.powf(-20.0 - (i - 1_000) as f32 / 100.0),
        2_000..3_300 => 0.0,
        _ => 1.0,
    }
}

/// The lanes against [`Fan::read`] itself, called fan by fan.
#[test]
fn every_number_of_rays_gives_the_sums_of_its_fans() {
    let n = Some;
    // Rays in the direct fans, then in the road's.
    let cases: [[Option<usize>; 4]; 10] = [
        [None; 4],
        [n(0); 4],
        [n(1), None, None, None],
        [n(3), n(0), n(5), n(1)],
        [n(2), n(2), n(2), n(2)],
        [n(6), None, None, n(3)],
        [n(6), n(4), None, None],
        [n(3); 4],
        [None, n(6), n(6), n(5)],
        [n(6); 4],
    ];
    const LENGTH: usize = 4_000;
    for (c, &counts) in cases.iter().enumerate() {
        // Then other counts, then the first again: a ray that goes and comes
        // back finds its filters as it left them.
        let turns = [counts, cases[(c + 3) % cases.len()], counts];
        for directivity in [true, false] {
            let mut rays = Rays::new(FS);
            let mut alone = Rays::new(FS);
            let mut lines = lines();
            for (turn, counts) in turns.into_iter().enumerate() {
                retune(&mut rays, counts, c + turn);
                retune(&mut alone, counts, c + turn);
                for i in 0..LENGTH {
                    for (l, line) in lines.iter_mut().flatten().enumerate() {
                        line.push(fade(i) * noise(4 * i + l));
                    }
                    // The road stops within the loud part and comes back.
                    let off_road = !(200..400).contains(&i);
                    let got = rays.step(
                        lines.each_ref().map(|pair| pair.each_ref()),
                        off_road,
                        directivity,
                    );
                    let at = || format!("{counts:?}, turn {turn}, sample {i}");
                    for (f, fan) in alone.fans.iter_mut().flatten().enumerate() {
                        let (road, ear) = (f / 2 == 1, f % 2);
                        let want = (!fan.free && (off_road || !road))
                            .then(|| fan.read(&lines[f / 2][ear], road, directivity));
                        assert_eq!(
                            got[f / 2][ear].map(f32::to_bits),
                            want.map(f32::to_bits),
                            "{}, fan {f}",
                            at()
                        );
                    }
                    // Not a round number, so that it falls on no edge above.
                    if i % 97 == 96 {
                        assert_eq!(states(&mut rays), states(&mut alone), "{}", at());
                    }
                }
            }
        }
    }
}

/// The lanes are loops the compiler is trusted to turn into vector
/// instructions. Nothing in the output shows when it stops doing so.
#[test]
#[ignore = "timing; run alone in a release build"]
fn the_lanes_are_at_least_twice_as_fast() {
    // Fans of three and of six rays, as round the S65 with its walls.
    let mut sources: Vec<(Rays, [[DelayLine; 2]; 2])> = (0..18)
        .map(|s| {
            let mut rays = Rays::new(FS);
            retune(&mut rays, [Some(if s < 4 { 6 } else { 3 }); 4], s);
            for ray in rays.fans.iter_mut().flatten().flat_map(|f| &mut f.rays) {
                ray.delay = ray.delay.max(2.0);
            }
            (rays, lines())
        })
        .collect();
    let mut time = |one_by_one: bool| {
        for (rays, _) in &mut sources {
            rays.fans_mut();
            rays.one_by_one = one_by_one;
        }
        let start = std::time::Instant::now();
        for n in 0..4_800 {
            let x = noise(n);
            for (rays, lines) in &mut sources {
                lines.iter_mut().flatten().for_each(|line| line.push(x));
                let lines = lines.each_ref().map(|pair| pair.each_ref());
                std::hint::black_box(rays.step(lines, true, true));
            }
        }
        start.elapsed().as_secs_f64()
    };
    let (mut alone, mut lanes): (Vec<f64>, Vec<f64>) =
        (0..21).map(|_| (time(true), time(false))).unzip();
    alone.sort_by(f64::total_cmp);
    lanes.sort_by(f64::total_cmp);
    let ratio = alone[10] / lanes[10];
    println!(
        "a sample of 264 rays: {:.2} us one by one, {:.2} us in lanes, {ratio:.2} times",
        1.0e6 * alone[10] / 4_800.0,
        1.0e6 * lanes[10] / 4_800.0
    );
    assert!(ratio >= 2.0, "only {ratio:.2} times");
}
