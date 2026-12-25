use super::*;
use crate::audio::car_body::CarBody;
use crate::audio::filters::Noise;

const FS: f32 = 48_000.0;

/// A source too small to beam anywhere.
fn point(position: [f32; 3]) -> Aperture {
    Aperture::new(position, 1.0e-6, [0.0, 0.0, 1.0])
}

fn impulse_response(room: &mut RoomAcoustics, samples: usize) -> Vec<f32> {
    (0..samples)
        .map(|n| {
            room.push(0, if n == 0 { 1.0 } else { 0.0 });
            room.mix().0
        })
        .collect()
}

/// Leaves only one octave band sounding.
fn solo(room: &mut RoomAcoustics, band: usize) {
    let tail_feeds = room.tail.iter_mut().flat_map(|(feeds, _)| feeds);
    for tap in room.early.iter_mut().flatten().chain(tail_feeds) {
        for (i, gain) in tap.gain.iter_mut().enumerate() {
            if i != band {
                *gain = 0.0;
            }
        }
    }
}

/// Energy of one band of a unit impulse.
fn band_energy(band: usize) -> f32 {
    let mut splitter = Splitter::new(FS);
    (0..FS as usize)
        .map(|n| splitter.process(if n == 0 { 1.0 } else { 0.0 })[band].powi(2))
        .sum()
}

/// Reverberation time from the backward-integrated energy (Schroeder), fitted
/// from -5 to -35 dB and extrapolated to -60.
fn measured_rt60(response: &[f32]) -> f32 {
    let mut remaining = 0.0f64;
    let mut decay: Vec<f64> = response
        .iter()
        .rev()
        .map(|&x| {
            remaining += f64::from(x * x);
            remaining
        })
        .collect();
    decay.reverse();
    let db = |e: f64| 10.0 * (e / decay[0]).log10();
    let points: Vec<(f64, f64)> = decay
        .iter()
        .enumerate()
        .map(|(n, &e)| (n as f64 / f64::from(FS), db(e)))
        .filter(|&(_, level)| (-35.0..=-5.0).contains(&level))
        .collect();
    let n = points.len() as f64;
    let (mt, ml) = (
        points.iter().map(|p| p.0).sum::<f64>() / n,
        points.iter().map(|p| p.1).sum::<f64>() / n,
    );
    let slope = points.iter().map(|p| (p.0 - mt) * (p.1 - ml)).sum::<f64>()
        / points.iter().map(|p| (p.0 - mt).powi(2)).sum::<f64>();
    (-60.0 / slope) as f32
}

use crate::audio::listening::AcousticEnvironment;

fn load_room(name: &str) -> Room {
    AcousticEnvironment::load(name)
        .unwrap_or_else(|e| panic!("{e}"))
        .room()
        .unwrap_or_else(|| panic!("{name} is not a room"))
        .clone()
}

fn load_cabin_body() -> Body {
    AcousticEnvironment::load("cabin")
        .expect("cabin loads")
        .cabin_body()
        .expect("cabin has body")
        .clone()
}

fn enclosed() -> [(&'static str, Room); 2] {
    [("garage", load_room("garage")), ("dyno", load_room("dyno"))]
}

fn solve(room: &Room, ear: [f32; 3]) -> RoomAcoustics {
    let listener = Listener {
        position: ear,
        ear_spacing: 0.0,
    };
    RoomAcoustics::new(room, &[point([0.0, -2.2, 0.35])], &listener, FS)
}

#[test]
fn the_bands_of_a_flat_surface_add_back_to_a_flat_response() {
    let mut splitter = Splitter::new(FS);
    let response: Vec<f32> = (0..16_384)
        .map(|n| {
            splitter
                .process(if n == 0 { 1.0 } else { 0.0 })
                .iter()
                .sum()
        })
        .collect();
    for hz in [50.0, 177.0, 354.0, 500.0, 1_414.0, 5_000.0, 12_000.0] {
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (n, &x) in response.iter().enumerate() {
            let phase = std::f64::consts::TAU * hz * n as f64 / f64::from(FS);
            re += f64::from(x) * phase.cos();
            im += f64::from(x) * phase.sin();
        }
        let magnitude = re.hypot(im);
        assert!((magnitude - 1.0).abs() < 0.01, "{hz} Hz: {magnitude}");
    }
}

#[test]
fn each_wall_returns_an_echo_at_the_image_time_and_level() {
    let source = [1.0, 2.0, 1.0];
    let ear = [3.0, 4.0, 1.5];
    let alpha = 0.36;
    for face in 0..6 {
        let mut faces = [None; 6];
        faces[face] = Some([alpha; BANDS]);
        let room = Room {
            lo: [0.0, 0.0, 0.0],
            hi: [5.0, 7.0, 3.0],
            faces,
        };
        let listener = Listener {
            position: ear,
            ear_spacing: 0.0,
        };
        let mut acoustics = RoomAcoustics::new(&room, &[point(source)], &listener, FS);
        let response = impulse_response(&mut acoustics, 8_192);

        let axis = face / 2;
        let wall = if face % 2 == 0 {
            room.lo[axis]
        } else {
            room.hi[axis]
        };
        let mut image = source;
        image[axis] = 2.0 * wall - source[axis];
        let r = distance(image, ear);
        let arrival = (r / SPEED_OF_SOUND_AIR * FS).round() as usize;

        assert!(response[..arrival].iter().all(|&x| x == 0.0), "face {face}");
        let peak = (0..response.len())
            .max_by(|&a, &b| response[a].abs().total_cmp(&response[b].abs()))
            .expect("a response");
        // The crossovers are minimum phase: the echo starts on time and peaks
        // within a sample or two.
        assert!(response[arrival] != 0.0, "face {face}");
        assert!(peak - arrival <= 2, "face {face}: {peak} against {arrival}");

        // The bands sum to an allpass, so the energy is the echo's own, less
        // the air's share.
        let energy: f32 = response.iter().map(|x| x * x).sum();
        let expected = (1.0 - alpha) / (r * r);
        let db = 10.0 * (energy / expected).log10();
        assert!((-0.3..0.05).contains(&db), "face {face}: {db} dB");
    }
}

#[test]
fn every_octave_decays_at_the_eyring_rate() {
    for (name, room) in enclosed() {
        for (band, hz) in OCTAVE_CENTRES_HZ.iter().enumerate() {
            let expected = room.rt60(band, SPEED_OF_SOUND_AIR);
            let mut acoustics = solve(&room, [1.0, -0.5, 1.2]);
            solo(&mut acoustics, band);
            let response = impulse_response(&mut acoustics, (1.3 * expected * FS) as usize);
            let measured = measured_rt60(&response);
            println!("{name} {hz} Hz: {measured:.3} s measured, {expected:.3} s Eyring");
            assert!(
                (measured / expected - 1.0).abs() < 0.1,
                "{name} {hz} Hz: {measured} s against {expected} s"
            );
        }
    }
}

/// Energy of one band of the room's answer to an impulse, and what `16 pi / A`
/// says it should be.
fn level(room: &Room, ear: [f32; 3], band: usize, tail_only: bool) -> (f32, f32) {
    let seconds = 1.3 * room.rt60(band, SPEED_OF_SOUND_AIR);
    let mut acoustics = solve(room, ear);
    solo(&mut acoustics, band);
    if tail_only {
        acoustics.early = [Vec::new(), Vec::new()];
    }
    let response = impulse_response(&mut acoustics, (seconds * FS) as usize);
    let energy = response.iter().map(|x| x * x).sum();
    let expected = 16.0 * PI / room.absorption_area(band) * band_energy(band);
    (energy, expected)
}

#[test]
fn the_reverberant_level_follows_four_over_the_absorption_area() {
    // For a source of 1 Pa at 1 m the reflected field is p^2 = 16 pi / R, with
    // the room constant R = A / (1 - alpha): the 4 / A law less the share the
    // first wall takes before anything has reverberated. It is a statement
    // about the average over a room, so it is tested as one, in a room with no
    // surface or direction favoured over another, and above the Schroeder
    // frequency, below which single modes rule.
    let positions = [
        [1.0, -0.5, 1.2],
        [-2.0, 3.0, 1.7],
        [0.0, -4.0, 3.0],
        [2.5, 1.0, 0.8],
        [-1.0, 0.0, 2.2],
        [1.8, -3.0, 4.0],
    ];
    for alpha in [0.1, 0.3] {
        let room = Room {
            lo: [-3.5, -5.0, 0.0],
            hi: [3.5, 4.0, 5.0],
            faces: [Some([alpha; BANDS]); 6],
        };
        for (band, hz) in OCTAVE_CENTRES_HZ.iter().enumerate() {
            let (mut measured, mut expected) = (0.0, 0.0);
            for ear in positions {
                let (m, e) = level(&room, ear, band, false);
                measured += m;
                expected += e;
            }
            let area = room.absorption_area(band);
            let rt60 = room.rt60(band, SPEED_OF_SOUND_AIR);
            let schroeder = 2_000.0 * (rt60 / room.volume()).sqrt();
            let db = 10.0 * (measured / (expected * (1.0 - alpha))).log10();
            println!(
                "alpha {alpha}, {hz} Hz: A = {area:.1} m^2, {db:+.2} dB from 16 pi / R \
                 (Schroeder {schroeder:.0} Hz)"
            );
            // The lowest band reaches down to 0 Hz.
            if band > 0 {
                assert!(db.abs() < 1.0, "alpha {alpha}, {hz} Hz: {db} dB");
            }
        }
    }
}

#[test]
fn the_tail_starts_with_what_diffuse_theory_has_still_to_come() {
    let ear = [1.0, -0.5, 1.2];
    for (name, room) in enclosed() {
        let start = distance([0.0, -2.2, 0.35], ear) / SPEED_OF_SOUND_AIR
            + MIXING_SECONDS_PER_ROOT_M3 * room.volume().sqrt();
        for (band, hz) in OCTAVE_CENTRES_HZ.iter().enumerate() {
            let (measured, total) = level(&room, ear, band, true);
            // exp(-t / tau), with tau = RT60 / ln(10^6).
            let tau = room.rt60(band, SPEED_OF_SOUND_AIR) / (6.0 * std::f32::consts::LN_10);
            let db = 10.0 * (measured / (total * (-start / tau).exp())).log10();
            let (all, _) = level(&room, ear, band, false);
            println!(
                "{name} {hz} Hz: tail {db:+.2} dB, early and tail {:+.2} dB from 16 pi / A",
                10.0 * (all / total).log10()
            );
            assert!(db.abs() < 1.0, "{name} {hz} Hz: {db} dB");
        }
    }
}

#[test]
fn a_room_never_gains_energy() {
    let pipe = point([0.0, -2.2, 0.35]);
    let driver = Listener::new([-0.37, -0.3, 1.15]);
    let cabin = RoomAcoustics::cabin(
        &load_room("cabin"),
        &load_cabin_body(),
        &[pipe],
        &driver,
        FS,
    );
    let places = enclosed()
        .into_iter()
        .chain([("street", load_room("street"))])
        .map(|(name, room)| (name, solve(&room, [1.0, -0.5, 1.2])))
        .chain([("cabin", cabin)]);
    for (name, mut acoustics) in places {
        let mut noise = Noise::new(7);
        let mut second = |acoustics: &mut RoomAcoustics, driven: bool| -> f64 {
            (0..FS as usize)
                .map(|_| {
                    let x = if driven { noise.next_bipolar() } else { 0.0 };
                    acoustics.push(0, x);
                    let (l, r) = acoustics.mix();
                    assert!(l.is_finite() && r.is_finite());
                    f64::from(l * l + r * r)
                })
                .sum()
        };
        let driven: Vec<f64> = (0..30).map(|_| second(&mut acoustics, true)).collect();
        // Steady once the longest tail has filled.
        let db = 10.0 * (driven[29] / driven[10]).log10();
        assert!(db.abs() < 1.0, "{name} drifted {db} dB under steady drive");

        let mut last = second(&mut acoustics, false);
        for _ in 0..12 {
            let next = second(&mut acoustics, false);
            assert!(next <= last, "{name} grew in silence");
            last = next;
        }
        assert!(last < 1e-6 * driven[10], "{name} is still ringing");
    }
}

/// Interior energy of one band, from a tailpipe behind the car.
fn inside(body: &Body, band: usize) -> f32 {
    let listener = Listener::new([-0.37, -0.3, 1.15]);
    let pipe = point([0.0, -2.2, 0.35]);
    let mut acoustics = RoomAcoustics::cabin(&load_room("cabin"), body, &[pipe], &listener, FS);
    solo(&mut acoustics, band);
    impulse_response(&mut acoustics, 24_000)
        .iter()
        .map(|x| x * x)
        .sum()
}

#[test]
fn doubling_the_bodys_mass_takes_six_decibels_off_the_cabin() {
    let sealed = Body {
        leak: 0.0,
        ..load_cabin_body()
    };
    let mut heavy = sealed.clone();
    for panel in heavy.faces.iter_mut().flatten() {
        panel.1 *= 2.0;
    }
    for (band, hz) in OCTAVE_CENTRES_HZ.iter().enumerate() {
        let db = 10.0 * (inside(&sealed, band) / inside(&heavy, band)).log10();
        println!("{hz} Hz: {db:.3} dB for twice the mass");
        assert!((db - 6.0206).abs() < 0.05, "{hz} Hz: {db} dB");
    }
}

#[test]
fn a_leak_bounds_what_a_heavier_body_can_do() {
    let leaky = Body {
        leak: 1.0e-2,
        ..load_cabin_body()
    };
    let mut heavy = leaky.clone();
    for panel in heavy.faces.iter_mut().flatten() {
        panel.1 *= 2.0;
    }
    let top = BANDS - 1;
    let db = 10.0 * (inside(&leaky, top) / inside(&heavy, top)).log10();
    assert!(db < 0.5, "{db} dB through a hole");
}

/// Grass-free check of the images against the car's outline: behind the car the
/// reflections of a source under the bonnet lose more of the top than of the
/// bottom.
#[test]
fn an_image_path_across_the_car_loses_its_top() {
    let room = load_room("street");
    let source = point([0.0, 1.1, 0.55]);
    let listener = Listener {
        position: [0.0, -4.0, 1.2],
        ear_spacing: 0.0,
    };
    let energy = |body: Option<(CarBody, &[bool])>| {
        let mut acoustics = RoomAcoustics::around_body(&room, &[source], body, &listener, FS);
        let mut power = [0.0f32; BANDS];
        for tap in &acoustics.early[0] {
            for (sum, g) in power.iter_mut().zip(tap.gain) {
                *sum += g * g;
            }
        }
        acoustics.reset();
        power
    };
    let (bare, shadowed) = (
        energy(None),
        energy(Some((CarBody::default(), &[false][..]))),
    );
    let lost = |band: usize| 10.0 * (shadowed[band] / bare[band]).log10();
    assert!(lost(0) < -0.5, "{}", lost(0));
    assert!(lost(5) < lost(0) - 3.0, "{} {}", lost(0), lost(5));
}
