//! What of a recording can be believed: whether it clipped, how quiet it ever
//! gets, and the band it actually holds.

use crate::analysis::orders::{db, AverageSpectrum, OCTAVE_CENTERS_HZ, SILENCE_DB};
use crate::analysis::render::Recording;

/// Magnitude from which a run of samples counts as pinned to full scale [-].
const FULL_SCALE: f32 = 0.999;

/// Identical consecutive samples at the file's own peak that count as a flat
/// top, for a recording that was clipped and then turned down.
///
/// Long enough that the rounded crest of a clean low note in 16 bits, which
/// repeats a handful of values, does not qualify.
const FLAT_RUN: usize = 8;

/// Share of clipped samples above which spectral readings are marked suspect.
pub const SUSPECT_CLIPPING: f64 = 0.001;

/// Share of clipped samples above which spectral readings are refused.
pub const REFUSED_CLIPPING: f64 = 0.01;

/// How close to a polarity's peak a sample has to come to have reached it.
const CEILING: f32 = 0.999;

/// Separate peaks at one and the same level that mark it as a ceiling.
const CEILING_PEAKS: usize = 8;

/// Time between samples at the ceiling for them to count as separate peaks [s].
const CEILING_GAP_SECONDS: f64 = 0.002;

/// Frame the quietest level is read over [s].
const FLOOR_FRAME_SECONDS: f64 = 0.05;

/// Which of the frames' levels is taken as the floor.
const FLOOR_PERCENTILE: f64 = 0.05;

/// Step down in the spectrum that marks a codec's cutoff [dB].
const CUTOFF_STEP_DB: f64 = 25.0;

/// Width of the blocks compared either side of a cutoff [Hz].
const CUTOFF_BLOCK_HZ: f64 = 1_000.0;

/// How far under the strongest third octave the low end is still trusted [dB].
const LOW_RANGE_DB: f64 = 40.0;

/// The verdict on clipping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clipping {
    Clean,
    Suspect,
    Refused,
}

impl Clipping {
    pub fn of(share: f64) -> Self {
        if share > REFUSED_CLIPPING {
            Self::Refused
        } else if share > SUSPECT_CLIPPING {
            Self::Suspect
        } else {
            Self::Clean
        }
    }
}

/// Share of the samples of `recording` between `from` and `to` seconds that are
/// clipped, over all channels.
///
/// A sample is clipped if it belongs to a run of two or more at
/// [`FULL_SCALE`], or of [`FLAT_RUN`] or more identical values at the largest
/// magnitude anywhere in the file.
pub fn clipped_share(recording: &Recording, from: f64, to: f64) -> f64 {
    let channels = recording.channels.max(1);
    let peak = recording.samples.iter().fold(0.0f32, |a, s| a.max(s.abs()));
    if peak <= 0.0 {
        return 0.0;
    }
    let frame = |t: f64| ((t * recording.sample_rate) as usize).min(recording.frames());
    let (first, last) = (frame(from), frame(to));
    let mut clipped = 0usize;
    for channel in 0..channels {
        let at = |i: usize| recording.samples[i * channels + channel];
        let mut i = first;
        while i < last {
            let value = at(i);
            let pinned = value.abs() >= FULL_SCALE;
            let mut end = i + 1;
            while end < last
                && if pinned {
                    at(end).abs() >= FULL_SCALE && at(end).signum() == value.signum()
                } else {
                    at(end) == value
                }
            {
                end += 1;
            }
            let run = end - i;
            if (pinned && run >= 2) || (value.abs() >= FULL_SCALE * peak && run >= FLAT_RUN) {
                clipped += run;
            }
            i = end;
        }
    }
    clipped as f64 / ((last.saturating_sub(first)).max(1) * channels) as f64
}

/// Whether the window shows light limiting: many separate peaks of one
/// polarity reaching the very level of the file's peak, where the other
/// polarity comes to its own less than half as often.
///
/// Such peaks are not flat, so [`clipped_share`] does not see them. Limiting
/// that treats both polarities alike is not told apart from a signal that
/// simply repeats, and is not reported.
pub fn limited(recording: &Recording, from: f64, to: f64) -> bool {
    let channels = recording.channels.max(1);
    let frame = |t: f64| ((t * recording.sample_rate) as usize).min(recording.frames());
    let gap = (CEILING_GAP_SECONDS * recording.sample_rate) as usize;
    (0..channels).any(|channel| {
        let at = |i: usize| recording.samples[i * channels + channel];
        let touches = |sign: f32| {
            let peak = (0..recording.frames()).fold(0.0f32, |a, i| a.max(sign * at(i)));
            let mut count = 0;
            let mut last: Option<usize> = None;
            for i in frame(from)..frame(to) {
                if peak > 0.0 && sign * at(i) >= CEILING * peak {
                    if last.is_none_or(|l| i - l > gap) {
                        count += 1;
                    }
                    last = Some(i);
                }
            }
            count
        };
        let (up, down) = (touches(1.0), touches(-1.0));
        up.max(down) >= CEILING_PEAKS && 2 * up.min(down) < up.max(down)
    })
}

/// The RMS level the quietest frames of a recording reach [dBFS].
///
/// An upper bound on the noise floor: a recording with no silence in it never
/// shows its own.
pub fn quietest_dbfs(mono: &[f32], sample_rate: f64) -> f64 {
    let size = ((FLOOR_FRAME_SECONDS * sample_rate) as usize).max(1);
    let mut levels: Vec<f64> = mono
        .chunks_exact(size)
        .map(|frame| {
            let mean = frame.iter().map(|&s| f64::from(s)).sum::<f64>() / size as f64;
            let square = frame
                .iter()
                .map(|&s| (f64::from(s) - mean).powi(2))
                .sum::<f64>();
            db((square / size as f64).sqrt())
        })
        .collect();
    levels.sort_by(f64::total_cmp);
    levels
        .get((levels.len() as f64 * FLOOR_PERCENTILE) as usize)
        .copied()
        .unwrap_or(SILENCE_DB)
}

/// The band a stretch of audio can be trusted over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    pub low_hz: f64,
    pub high_hz: f64,
    /// Where the spectrum falls off a cliff, if it does: a lossy codec or a
    /// resampling filter.
    pub cutoff_hz: Option<f64>,
}

impl Band {
    /// Whether the whole of the octave around `centre` is inside.
    pub fn holds_octave(&self, centre: f64) -> bool {
        centre / std::f64::consts::SQRT_2 >= self.low_hz * 0.999
            && centre * std::f64::consts::SQRT_2 <= self.high_hz * 1.001
    }

    /// The octave centres that are wholly inside.
    pub fn octaves(&self) -> impl Iterator<Item = f64> + '_ {
        OCTAVE_CENTERS_HZ
            .into_iter()
            .filter(|&c| self.holds_octave(c))
    }
}

/// Reads the trusted band off the long-term spectrum.
///
/// The top is the codec cutoff, a step of more than [`CUTOFF_STEP_DB`] between
/// adjacent kilohertz that nothing above recovers from, or else 0.45 of the
/// sample rate. The bottom is the lowest third octave from 20 Hz whose power
/// density is within [`LOW_RANGE_DB`] of the densest one.
pub fn band(mono: &[f32], sample_rate: f64) -> Band {
    let spectrum = AverageSpectrum::of(mono, sample_rate);
    let bin = spectrum.bin_hz();
    let power = spectrum.power();
    // Mean power density between two frequencies, in decibels.
    let density = |lo: f64, hi: f64| {
        let first = ((lo / bin).ceil() as usize).min(power.len() - 1);
        let last = ((hi / bin) as usize).clamp(first, power.len() - 1);
        let mean = power[first..=last].iter().sum::<f64>() / (last - first + 1) as f64;
        10.0 * mean.max(1e-30).log10()
    };

    let nyquist = 0.5 * sample_rate;
    let block = CUTOFF_BLOCK_HZ;
    let mut cutoff = None;
    let mut edge = 2.0 * block;
    while edge + block <= nyquist {
        let below = density(edge - block, edge);
        let mut above = edge;
        let mut stays_down = true;
        while above + block <= nyquist {
            stays_down &= density(above, above + block) < below - CUTOFF_STEP_DB;
            above += block;
        }
        if stays_down {
            cutoff = Some(edge);
            break;
        }
        edge += 100.0;
    }

    let thirds: Vec<(f64, f64)> = (0..)
        .map(|i| 20.0 * 2f64.powf(f64::from(i) / 3.0))
        .take_while(|&lo| lo < 2_000.0)
        .map(|lo| (lo, density(lo, lo * 2f64.powf(1.0 / 3.0))))
        .collect();
    let densest = thirds.iter().fold(f64::MIN, |a, t| a.max(t.1));
    let low_hz = thirds
        .iter()
        .find(|t| t.1 > densest - LOW_RANGE_DB)
        .map_or(20.0, |t| t.0);

    Band {
        low_hz,
        high_hz: cutoff.unwrap_or(f64::MAX).min(0.45 * sample_rate),
        cutoff_hz: cutoff,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::filters::Noise;

    fn recording(samples: Vec<f32>) -> Recording {
        Recording {
            samples,
            channels: 1,
            sample_rate: 48_000.0,
        }
    }

    fn sine(amplitude: f64, hz: f64) -> impl Iterator<Item = f64> {
        (0..48_000)
            .map(move |n| amplitude * (std::f64::consts::TAU * hz * f64::from(n) / 48_000.0).sin())
    }

    #[test]
    fn a_clipped_sine_is_counted_at_any_later_gain() {
        // Driven to twice full scale: clipped while |sin| > 1/2, two thirds of
        // the time.
        for gain in [1.0f32, 0.4] {
            let samples = sine(2.0, 100.0)
                .map(|x| x.clamp(-1.0, 1.0) as f32 * gain)
                .collect();
            let share = clipped_share(&recording(samples), 0.0, 1.0);
            assert!((share - 2.0 / 3.0).abs() < 0.01, "gain {gain}: {share}");
            assert_eq!(Clipping::of(share), Clipping::Refused);
        }
    }

    #[test]
    fn a_clean_low_note_in_sixteen_bits_is_not_clipped() {
        let samples = sine(0.9, 30.0)
            .map(|x| (x * 32_768.0).round() as f32 / 32_768.0)
            .collect();
        assert_eq!(clipped_share(&recording(samples), 0.0, 1.0), 0.0);
    }

    #[test]
    fn a_ceiling_on_one_side_is_limiting_and_a_wandering_crest_is_not() {
        // A tone whose crests rise and fall by a fifth.
        let wandering = || {
            sine(0.75, 100.0).enumerate().map(|(n, x)| {
                x * (1.0 + 0.2 * (std::f64::consts::TAU * 0.7 * n as f64 / 48_000.0).sin())
            })
        };
        let held = wandering().map(|x| x.min(0.75) as f32).collect();
        assert!(limited(&recording(held), 0.0, 1.0));
        let clean = wandering().map(|x| x as f32).collect();
        assert!(!limited(&recording(clean), 0.0, 1.0));
    }

    #[test]
    fn the_floor_is_the_level_of_the_quiet_stretch() {
        let mut noise = Noise::new(3);
        // Uniform noise of half-width a has RMS a / sqrt(3).
        let mono: Vec<f32> = (0..96_000)
            .map(|n| noise.next_bipolar() * if n < 48_000 { 0.5 } else { 0.001 })
            .collect();
        let floor = quietest_dbfs(&mono, 48_000.0);
        let expected = db(0.001 / 3f64.sqrt());
        assert!((floor - expected).abs() < 0.5, "{floor} against {expected}");
    }

    #[test]
    fn a_brick_wall_is_found_and_its_absence_is_not_invented() {
        // Tones every 37 Hz up to 11 kHz.
        let lossy: Vec<f32> = (0..48_000)
            .map(|n| {
                let t = f64::from(n) / 48_000.0;
                (1..=297)
                    .map(|k| {
                        let hz = 37.0 * f64::from(k);
                        (std::f64::consts::TAU * hz * t + f64::from(k * k)).sin() * 0.003
                    })
                    .sum::<f64>() as f32
            })
            .collect();
        let found = band(&lossy, 48_000.0);
        let cut = found.cutoff_hz.expect("a cutoff");
        assert!((cut - 11_000.0).abs() <= 200.0, "{cut} Hz");
        assert!(found.low_hz < 45.0, "{} Hz", found.low_hz);

        let mut noise = Noise::new(9);
        let white: Vec<f32> = (0..48_000).map(|_| noise.next_bipolar()).collect();
        let open = band(&white, 48_000.0);
        assert_eq!(open.cutoff_hz, None);
        assert_eq!(open.high_hz, 0.45 * 48_000.0);
    }
}
