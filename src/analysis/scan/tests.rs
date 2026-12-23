use super::*;
use crate::analysis::cycles::synthetic::{pulses, times};
use crate::audio::filters::Noise;

const FS: f64 = 24_000.0;

fn noisy(mut samples: Vec<f32>, amount: f32) -> Recording {
    let mut noise = Noise::new(23);
    for s in &mut samples {
        *s += amount * noise.next_bipolar();
    }
    Recording {
        samples,
        channels: 1,
        sample_rate: FS,
    }
}

/// Pulses whose rate climbs from 50 to 150 Hz over eight seconds, after a
/// second held at 50.
fn sweep() -> Recording {
    let mut at = vec![0.0f64];
    while *at.last().expect("a start") < 9.0 {
        let t = *at.last().expect("a start");
        at.push(t + 1.0 / (50.0 + 12.5 * (t - 1.0).max(0.0)));
    }
    noisy(pulses(&at, &[0.4], 9.0, FS), 0.005)
}

#[test]
fn a_sweep_is_followed_and_found_to_be_a_pull() {
    let found = scan(&sweep());
    for p in found
        .track
        .iter()
        .filter(|p| (0.3..8.7).contains(&p.seconds))
    {
        let truth = 50.0 + 12.5 * (p.seconds - 1.0).max(0.0);
        assert!(
            (p.hz / truth - 1.0).abs() < 0.05,
            "{} Hz at {} s",
            p.hz,
            p.seconds
        );
    }
    let [pull] = found.pulls[..] else {
        panic!("{:?}", found.pulls)
    };
    assert!(pull.from_hz < 55.0 && pull.to_hz > 140.0, "{pull:?}");
    assert!(found.dirty.is_empty() && found.rumble.is_empty());
}

#[test]
fn cylinders_that_differ_are_counted_and_cylinders_that_do_not_are_not() {
    let firing = times(500, 1.0 / 90.0, 0.0);
    let guess = |gains: &[f64]| {
        scan(&noisy(pulses(&firing, gains, 5.0, FS), 0.01))
            .cylinders
            .map(|g| g.cylinders)
    };
    assert_eq!(guess(&[0.45, 0.4, 0.3, 0.25]), Some(4));
    assert_eq!(guess(&[0.45, 0.4, 0.3, 0.25, 0.35]), Some(5));
    assert_eq!(guess(&[0.4]), None);
}

#[test]
fn a_loud_passage_with_a_falling_tone_reads_as_a_pass() {
    // 100 Hz coming, 85 Hz going, loudest at five seconds.
    let samples = (0..(10.0 * FS) as usize)
        .map(|n| {
            let t = n as f64 / FS;
            let phase = if t < 5.0 {
                100.0 * t
            } else {
                500.0 + 85.0 * (t - 5.0)
            };
            let level = 0.5 * 10f64.powf(-4.0 * (t - 5.0).abs() / 20.0);
            (level * (std::f64::consts::TAU * phase).sin()) as f32
        })
        .collect();
    let pass = scan(&noisy(samples, 0.0)).pass_by.expect("a pass");
    assert!((pass.at - 5.0).abs() < 0.4, "{pass:?}");
    let shift = pass.shift.expect("tones both sides");
    assert!((shift - 0.85).abs() < 0.03, "{shift}");
}
