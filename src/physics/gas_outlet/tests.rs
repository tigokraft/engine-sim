use super::*;
use std::f64::consts::TAU;

const RATE: f64 = 48_000.0;

/// Feeds `seconds` of a unit sine through, in substeps of random length between
/// `shortest` and `longest`, each carrying the sine's exact average. Returns the
/// output and the delay.
fn resample(frequency: f64, shortest: f64, longest: f64, seconds: f64) -> (Vec<f64>, f64) {
    let mut resampler = OutletResampler::new(RATE);
    let mut output = Vec::new();
    let omega = TAU * frequency;
    let (mut time, mut random) = (0.0, 0x2545_f491_4f6c_dd1d_u64);
    while time < seconds {
        // Xorshift: the same uneven steps every run.
        random ^= random << 13;
        random ^= random >> 7;
        random ^= random << 17;
        let h = shortest + (longest - shortest) * (random >> 11) as f64 / (1u64 << 53) as f64;
        let average = ((omega * time).cos() - (omega * (time + h)).cos()) / (omega * h);
        resampler.push(h, average, |y| output.push(y));
        time += h;
    }
    let delay = resampler.delay();
    (output, delay)
}

/// Level of what differs from the delayed sine, in decibels below it, once the
/// filter has filled.
fn error_db(frequency: f64, shortest: f64, longest: f64) -> f64 {
    let (output, delay) = resample(frequency, shortest, longest, 0.1);
    let settled = &output[200..];
    let sum: f64 = settled
        .iter()
        .enumerate()
        .map(|(k, y)| {
            let time = (k + 200) as f64 / RATE - delay;
            (y - (TAU * frequency * time).sin()).powi(2)
        })
        .sum();
    10.0 * (2.0 * sum / settled.len() as f64).log10()
}

/// The substeps the four-into-one takes at 10 mm.
const SHORTEST: f64 = 6e-6;
const LONGEST: f64 = 14e-6;

#[test]
fn uneven_substeps_give_a_clean_tone() {
    // Gain, phase, delay and spurious products all count against these.
    for (frequency, limit) in [
        (100.0, -90.0),
        (1000.0, -90.0),
        (5000.0, -60.0),
        (10_000.0, -40.0),
    ] {
        let error = error_db(frequency, SHORTEST, LONGEST);
        println!("{frequency} Hz: error {error:.1} dB");
        assert!(error < limit, "{frequency} Hz: {error} dB");
    }
}

/// Level that comes out of a tone, in decibels below it.
fn level_db(frequency: f64, shortest: f64, longest: f64) -> f64 {
    let (output, _) = resample(frequency, shortest, longest, 0.1);
    let settled = &output[200..];
    let power = settled.iter().map(|y| y * y).sum::<f64>() / settled.len() as f64;
    10.0 * (2.0 * power).log10()
}

#[test]
fn what_is_above_half_the_sample_rate_does_not_fold_back() {
    for frequency in [24_500.0, 30_000.0, 40_000.0, 47_000.0] {
        // With substeps fine enough to carry the tone, only the filter is at
        // work.
        let filtered = level_db(frequency, 0.5e-6, 1.5e-6);
        // At the solver's own steps such a tone has two to four points to a
        // period, and part of what the interpolation gets wrong lands in band.
        // That is only printed: how much it matters depends on how much the
        // solver puts up there, which the network's measurements report.
        let coarse = level_db(frequency, SHORTEST, LONGEST);
        println!("{frequency} Hz: {filtered:.1} dB on fine steps, {coarse:.1} dB on the solver's");
        assert!(filtered < -90.0, "{frequency} Hz: {filtered} dB");
    }
}

#[test]
fn the_output_integrates_to_what_went_in() {
    let mut resampler = OutletResampler::new(RATE);
    let mut sum = 0.0;
    // A burst of uneven value and length, then quiet for the filter to empty.
    let mut put = 0.0;
    for i in 0..3000 {
        let h = SHORTEST + (LONGEST - SHORTEST) * f64::from(i * 37 % 101) / 101.0;
        let value = if i < 1000 {
            f64::from(i * 13 % 29) - 7.0
        } else {
            0.0
        };
        put += value * h;
        resampler.push(h, value, |y| sum += y / RATE);
    }
    // To the ripple of a 100 dB filter: its eight phases do not weigh alike.
    assert!((sum - put).abs() < 1e-5 * put.abs(), "{sum} against {put}");
}
