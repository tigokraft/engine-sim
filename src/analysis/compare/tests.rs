use super::*;
use crate::analysis::cycles::synthetic::{pulses, times};

const EIGHT: Engine = Engine {
    cylinders: 8,
    pulses: 8,
};
const RANGE: (f64, f64) = (500.0, 1_200.0);

/// An eight at 780 rpm whose cylinders are not all alike.
fn engine(sample_rate: f64, gains: &[f64], jitter: f64) -> Recording {
    let firing = times(600, 1.0 / 52.0, jitter);
    Recording {
        samples: pulses(&firing, gains, 10.0, sample_rate),
        channels: 1,
        sample_rate,
    }
}

const GAINS: [f64; 8] = [0.3, 0.2, 0.25, 0.3, 0.22, 0.3, 0.2, 0.28];

fn read(recording: &Recording) -> Measurement {
    measure(recording, 0.0, 10.0, EIGHT, None, RANGE).expect("measurable")
}

#[test]
fn a_resampled_copy_of_itself_reads_no_different() {
    let original = read(&engine(48_000.0, &GAINS, 0.0));
    let copy = read(&engine(44_100.0, &GAINS, 0.0));
    assert!((original.rpm - 780.0).abs() < 1.0, "{}", original.rpm);
    let table = compare(&original, &[copy]);
    let mut compared = 0;
    for row in table {
        let (Some(mine), Some((low, _))) = (row.recording, row.difference) else {
            continue;
        };
        // Octaves and lines 50 dB down are rounding, not sound.
        if row.name.ends_with("[dB]") && mine < -50.0 {
            continue;
        }
        compared += 1;
        assert!(low.abs() < 0.5, "{}: {low}", row.name);
        assert_eq!(row.verdict, Verdict::Agrees, "{}", row.name);
    }
    assert!(compared > 15, "{compared} rows");
}

#[test]
fn channels_and_gain_do_not_enter() {
    let mono = engine(48_000.0, &GAINS, 0.0);
    let stereo = Recording {
        samples: mono.samples.iter().flat_map(|&s| [0.1 * s; 2]).collect(),
        channels: 2,
        sample_rate: mono.sample_rate,
    };
    for row in compare(&read(&mono), &[read(&stereo)]) {
        if let Some((low, _)) = row.difference {
            assert!(low.abs() < 0.01, "{}: {low}", row.name);
        }
    }
}

#[test]
fn only_what_every_place_shows_is_laid_on_the_engine() {
    let recorded = read(&engine(48_000.0, &GAINS, 0.002));
    let rough = read(&engine(48_000.0, &GAINS, 0.02));
    let smooth = read(&engine(48_000.0, &GAINS, 0.002));
    let row = |table: Vec<Difference>| {
        table
            .into_iter()
            .find(|r| r.name == "cycle period variation [%]")
            .expect("the row")
            .verdict
    };
    assert_eq!(
        row(compare(&recorded, &[rough.clone(), rough.clone()])),
        Verdict::Higher
    );
    assert_eq!(row(compare(&recorded, &[rough, smooth])), Verdict::Depends);
}

#[test]
fn a_clipped_window_refuses_what_clipping_corrupts() {
    let mut loud = engine(48_000.0, &GAINS, 0.0);
    for s in &mut loud.samples {
        *s = (*s * 30.0).clamp(-1.0, 1.0);
    }
    let measured = read(&loud);
    assert_eq!(measured.clipping, Clipping::Refused);
    let rows = measured.rows(&common_octaves([&measured]));
    for row in &rows {
        let kept = row.name == "cycle period variation [%]";
        assert_eq!(row.value.is_some(), kept, "{}", row.name);
    }
}

#[test]
fn a_window_too_short_to_read_is_refused() {
    let recording = engine(48_000.0, &GAINS, 0.0);
    assert!(measure(&recording, 9.5, 20.0, EIGHT, None, RANGE).is_err());
}

#[test]
fn noise_is_not_read_as_order_lines() {
    // Eight equal cylinders drive only the multiples of order 4.
    let mut noisy = engine(48_000.0, &[0.3], 0.0);
    let mut noise = crate::audio::filters::Noise::new(17);
    for s in &mut noisy.samples {
        *s += 0.05 * noise.next_bipolar();
    }
    let rows = read(&noisy).rows(&[]);
    let value = |name: &str| rows.iter().find(|r| r.name == name).expect("a row").value;
    for order in ["0.5", "1.5", "2.5", "5", "7"] {
        assert_eq!(value(&format!("order {order} re 4 [dB]")), None, "{order}");
    }
    assert!(value("order 8 re 4 [dB]").is_some());
}
