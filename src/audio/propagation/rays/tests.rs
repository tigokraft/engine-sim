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

fn with_kernel(mut model: PropagationModel, kernel: Kernel) -> PropagationModel {
    for rays in rays_of(&mut model) {
        rays.kernel = kernel;
    }
    model
}

fn rays_of(model: &mut PropagationModel) -> impl Iterator<Item = &mut Rays> {
    model
        .sources
        .iter_mut()
        .map(|s| &mut s.path.shadow.as_mut().expect("a body").rays)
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
        let want = heard(with_kernel(model.clone(), Kernel::Scalar), event);
        let got = heard(with_kernel(model.clone(), Kernel::detect()), event);
        if let Some(at) = got.iter().zip(&want).position(|(a, b)| a != b) {
            let row = model.sources.len() + 2;
            panic!("{name}: sample {}, output {}", at / row, at % row);
        }
        // Each event does something to the sound, or its row proves nothing.
        if i >= 2 {
            let undisturbed = heard(with_kernel(model, Kernel::Scalar), still);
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

/// Both kernels against [`Fan::read`] itself, called fan by fan.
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
    // Silent until every state has passed the denormal floor, and loud again
    // before the next turn, which then finds states worth keeping.
    const SILENT: std::ops::Range<usize> = 700..3_200;
    const LENGTH: usize = 3_900;
    for (c, &counts) in cases.iter().enumerate() {
        // Then other counts, then the first again: a ray that goes and comes
        // back finds its filters as it left them.
        let turns = [counts, cases[(c + 3) % cases.len()], counts];
        for directivity in [true, false] {
            for kernel in [Kernel::Scalar, Kernel::detect()] {
                let mut rays = Rays::new(FS);
                rays.kernel = kernel;
                let mut alone = Rays::new(FS);
                alone.kernel = Kernel::Scalar;
                let mut lines: [[DelayLine; 2]; 2] = std::array::from_fn(|_| {
                    std::array::from_fn(|_| DelayLine::with_max_delay(LINE + 4))
                });
                for (turn, counts) in turns.into_iter().enumerate() {
                    retune(&mut rays, counts, c + turn);
                    retune(&mut alone, counts, c + turn);
                    for i in 0..LENGTH {
                        for (l, line) in lines.iter_mut().flatten().enumerate() {
                            line.push(if SILENT.contains(&i) {
                                0.0
                            } else {
                                noise(4 * i + l)
                            });
                        }
                        // The road stops within the loud part and comes back.
                        let off_road = !(200..400).contains(&i);
                        let got = rays.step(
                            lines.each_ref().map(|pair| pair.each_ref()),
                            off_road,
                            directivity,
                        );
                        for (f, fan) in alone.fans.iter_mut().flatten().enumerate() {
                            let (road, ear) = (f / 2 == 1, f % 2);
                            let want = (!fan.free && (off_road || !road))
                                .then(|| fan.read(&lines[f / 2][ear], road, directivity));
                            assert_eq!(
                                got[f / 2][ear].map(f32::to_bits),
                                want.map(f32::to_bits),
                                "{kernel:?}, {counts:?}, turn {turn}, sample {i}, fan {f}"
                            );
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn a_forced_scalar_path_runs_no_lanes() {
    let mut model = with_kernel(environment(s65(), "asphalt"), Kernel::Scalar);
    for stretch in 1..STRETCHES {
        model = move_far(environment(model, "asphalt"), stretch);
        model.reset();
        let inputs = vec![1.0; model.sources.len()];
        model.step_sources(&inputs, None);
        for rays in rays_of(&mut model) {
            assert_eq!((rays.kernel, rays.lane_steps), (Kernel::Scalar, 0));
        }
    }
}

/// Equal bits prove nothing about the lanes if every step took the scalar path.
#[test]
#[ignore = "the lanes are not written yet"]
fn the_lanes_run_where_the_processor_has_them() {
    let mut model = environment(s65(), "asphalt");
    let inputs = vec![1.0; model.sources.len()];
    let steps = 100;
    for _ in 0..steps {
        model.step_sources(&inputs, None);
    }
    #[cfg(target_arch = "x86_64")]
    let lanes = std::arch::is_x86_feature_detected!("avx2");
    #[cfg(not(target_arch = "x86_64"))]
    let lanes = false;
    for rays in rays_of(&mut model) {
        assert!(rays.fans.iter().flatten().any(|fan| fan.count > 0));
        assert_eq!(rays.lane_steps, if lanes { steps } else { 0 });
    }
}
