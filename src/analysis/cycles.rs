//! An engine cycle by cycle: how fast it is turning, how much one cycle
//! differs from the next, and how much of the sound repeats at all.
//!
//! Nothing here needs to know more about the engine than how many pulses of
//! the same shape it puts into a 720-degree cycle.

use std::f64::consts::{PI, TAU};

use crate::analysis::orders::fft;

/// Rate the periodicity is read at [Hz], about: blowdown pulses and their
/// timing live far below it, and it keeps the correlations cheap.
const PERIODICITY_RATE: f64 = 4_000.0;

/// Shortest frame a speed estimate is taken from [s].
const ESTIMATE_FRAME_SECONDS: f64 = 2.0;

/// Normalised difference below which the first dip is taken as the period,
/// after de Cheveigne and Kawahara (YIN, 2002).
const DIP_THRESHOLD: f64 = 0.15;

/// How far a frame may sit from the median and still agree with it [-].
const AGREEMENT: f64 = 0.03;

/// How far one cycle's length may differ from the last [-].
const CYCLE_SEARCH: f64 = 0.07;

/// How far the lengths may drift from where they started before the tracker is
/// held back [-].
const CYCLE_DRIFT: f64 = 0.3;

/// Cycles the template being matched averages over.
const TEMPLATE_MEMORY: usize = 8;

/// Mean correlation between successive cycles below which they have not really
/// been found.
pub const CYCLES_FOUND: f64 = 0.5;

/// Averages whole blocks of samples down to about [`PERIODICITY_RATE`],
/// removing the mean.
fn reduce(mono: &[f32], sample_rate: f64) -> (Vec<f64>, f64) {
    let step = ((sample_rate / PERIODICITY_RATE).round() as usize).max(1);
    let mut out: Vec<f64> = mono
        .chunks_exact(step)
        .map(|c| c.iter().map(|&s| f64::from(s)).sum::<f64>() / step as f64)
        .collect();
    let mean = out.iter().sum::<f64>() / out.len().max(1) as f64;
    out.iter_mut().for_each(|s| *s -= mean);
    (out, sample_rate / step as f64)
}

/// Offset of the vertex of the parabola through three equally spaced values.
fn vertex(before: f64, at: f64, after: f64) -> f64 {
    let curve = before - 2.0 * at + after;
    if curve.abs() < 1e-30 {
        0.0
    } else {
        (0.5 * (before - after) / curve).clamp(-0.5, 0.5)
    }
}

/// The difference of `block` from itself `lag` samples on, for every lag up to
/// `longest + 1`, each over its mean at all shorter lags (de Cheveigne and
/// Kawahara's cumulative mean normalised difference): zero where the block
/// repeats exactly, about one where it does not.
fn differences(block: &[f64], width: usize, longest: usize) -> Vec<f64> {
    let mut difference = vec![1.0f64; longest + 2];
    let mut running = 0.0;
    for lag in 1..=longest + 1 {
        let d: f64 = (0..width)
            .map(|n| (block[n] - block[n + lag]).powi(2))
            .sum();
        running += d;
        if running > 0.0 {
            difference[lag] = d * lag as f64 / running;
        }
    }
    difference
}

/// A period a frame might be repeating with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Candidate {
    /// How often it repeats [Hz].
    pub hz: f64,
    /// Difference left after that period, zero for an exact repeat.
    pub difference: f64,
}

/// The likeliest periods of each frame of `frame_seconds`, every `hop_seconds`,
/// between `range` Hz. A frame's candidates are the dips of its difference
/// function, deepest first.
pub fn period_candidates(
    mono: &[f32],
    sample_rate: f64,
    range: (f64, f64),
    frame_seconds: f64,
    hop_seconds: f64,
) -> Vec<Vec<Candidate>> {
    /// Dips kept per frame.
    const KEPT: usize = 8;
    let (x, rate) = reduce(mono, sample_rate);
    let shortest = ((rate / range.1).floor() as usize).max(2);
    let longest = (rate / range.0).ceil() as usize;
    let frame = ((frame_seconds * rate) as usize).max(3 * longest);
    let hop = ((hop_seconds * rate) as usize).max(1);
    let width = frame - longest - 1;

    let mut out = Vec::new();
    let mut start = 0;
    while start + frame <= x.len() {
        let difference = differences(&x[start..start + frame], width, longest);
        let mut dips: Vec<Candidate> = (shortest..=longest)
            .filter(|&l| difference[l] <= difference[l - 1] && difference[l] <= difference[l + 1])
            .map(|l| {
                let lag = l as f64 + vertex(difference[l - 1], difference[l], difference[l + 1]);
                Candidate {
                    hz: rate / lag,
                    difference: difference[l],
                }
            })
            .collect();
        dips.sort_by(|a, b| a.difference.total_cmp(&b.difference));
        dips.truncate(KEPT);
        out.push(dips);
        start += hop;
    }
    out
}

/// A speed read from the sound.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RpmEstimate {
    pub rpm: f64,
    /// Mean depth of the periodicity, times the share of frames that agree,
    /// `0..=1`. One is a perfectly repeating signal at one steady speed.
    pub confidence: f64,
}

/// Estimates a steady speed between `range` rev/min, for an engine that repeats
/// `pulses` times per cycle of two revolutions.
///
/// An evenly firing engine has one pulse per cylinder; an uneven twin repeats
/// only once a cycle. The sound cannot say which: a four at 1600 rpm and an
/// eight at 800 both pulse 53 times a second.
pub fn estimate_rpm(
    mono: &[f32],
    sample_rate: f64,
    pulses: u32,
    range: (f64, f64),
) -> Option<RpmEstimate> {
    let (x, rate) = reduce(mono, sample_rate);
    let lag_of = |rpm: f64| rate * 120.0 / (rpm * f64::from(pulses.max(1)));
    let shortest = (lag_of(range.1).floor() as usize).max(2);
    let longest = lag_of(range.0).ceil() as usize;
    let frame = ((ESTIMATE_FRAME_SECONDS * rate) as usize)
        .max(4 * longest)
        .min(x.len());
    let width = frame.checked_sub(longest + 1).filter(|&w| w >= longest)?;

    let mut found = Vec::new();
    let mut start = 0;
    while start + frame <= x.len() {
        let block = &x[start..start + frame];
        let difference = differences(block, width, longest);
        let dips = |lag: usize| {
            difference[lag] <= difference[lag - 1] && difference[lag] <= difference[lag + 1]
        };
        let best = (shortest..=longest)
            .find(|&lag| difference[lag] < DIP_THRESHOLD && dips(lag))
            .or_else(|| {
                (shortest..=longest).min_by(|&a, &b| difference[a].total_cmp(&difference[b]))
            })?;
        let lag =
            best as f64 + vertex(difference[best - 1], difference[best], difference[best + 1]);
        let rpm = rate * 120.0 / (lag * f64::from(pulses.max(1)));
        found.push((rpm, (1.0 - difference[best]).clamp(0.0, 1.0)));
        start += frame / 2;
    }

    let mut speeds: Vec<f64> = found.iter().map(|f| f.0).collect();
    speeds.sort_by(f64::total_cmp);
    let rpm = *speeds.get(speeds.len() / 2)?;
    let agreeing: Vec<f64> = found
        .iter()
        .filter(|f| (f.0 / rpm - 1.0).abs() < AGREEMENT)
        .map(|f| f.1)
        .collect();
    Some(RpmEstimate {
        rpm,
        confidence: agreeing.iter().sum::<f64>() / found.len() as f64,
    })
}

/// Successive cycles found in a stretch of audio.
#[derive(Debug, Clone)]
pub struct Cycles {
    /// Where each cycle starts [s]; one more than there are cycles.
    pub starts: Vec<f64>,
    /// Mean correlation of each cycle with the ones just before it, `-1..=1`.
    pub correlation: f64,
}

impl Cycles {
    pub fn count(&self) -> usize {
        self.starts.len().saturating_sub(1)
    }

    /// Length of each cycle [s].
    pub fn periods(&self) -> Vec<f64> {
        self.starts.windows(2).map(|w| w[1] - w[0]).collect()
    }

    /// Mean speed over the cycles found [rev/min].
    pub fn rpm(&self) -> f64 {
        let span = self.starts.last().unwrap_or(&0.0) - self.starts.first().unwrap_or(&0.0);
        if span > 0.0 {
            120.0 * self.count() as f64 / span
        } else {
            0.0
        }
    }

    /// Scatter of the cycle length from one cycle to the next over its mean
    /// [-]; see [`variation`].
    pub fn period_variation(&self) -> f64 {
        variation(&self.periods())
    }

    /// The same for the cycles' RMS level [-].
    pub fn level_variation(&self, mono: &[f32], sample_rate: f64) -> f64 {
        let levels: Vec<f64> = self
            .starts
            .windows(2)
            .map(|w| {
                let first = ((w[0] * sample_rate).round() as usize).min(mono.len());
                let last = ((w[1] * sample_rate).round() as usize).min(mono.len());
                let cycle = &mono[first..last];
                let n = cycle.len().max(1) as f64;
                let mean = cycle.iter().map(|&s| f64::from(s)).sum::<f64>() / n;
                let square: f64 = cycle.iter().map(|&s| (f64::from(s) - mean).powi(2)).sum();
                (square / n).sqrt()
            })
            .collect();
        variation(&levels)
    }
}

/// The RMS step from each value to the next, over `sqrt(2)` and over the mean.
///
/// For values scattered independently this is their standard deviation over
/// their mean. Unlike that it does not count a steady change, so an engine
/// being revved is not reported as uneven for getting faster and louder.
fn variation(values: &[f64]) -> f64 {
    let n = values.len();
    if n < 2 {
        return 0.0;
    }
    let mean = values.iter().sum::<f64>() / n as f64;
    if mean == 0.0 {
        return 0.0;
    }
    let steps: f64 = values.windows(2).map(|w| (w[1] - w[0]).powi(2)).sum();
    (0.5 * steps / (n - 1) as f64).sqrt() / mean
}

/// Follows the engine from cycle to cycle, starting from a speed of `rpm`.
///
/// Each cycle's length is the lag, within [`CYCLE_SEARCH`] of the one before,
/// at which the signal best matches the mean of the last [`TEMPLATE_MEMORY`]
/// cycles, to a fraction of a sample. Matching the last cycle alone would let
/// each error in alignment carry into all that follow.
pub fn track_cycles(mono: &[f32], sample_rate: f64, rpm: f64) -> Cycles {
    let (x, rate) = reduce(mono, sample_rate);
    let nominal = rate * 120.0 / rpm.max(1.0);
    let length = nominal.round() as usize;
    let limit = (nominal * (1.0 + CYCLE_DRIFT)).ceil() as usize;
    let mut previous = nominal;
    let at = |t: f64| {
        let i = t as usize;
        let f = t - i as f64;
        x[i] * (1.0 - f) + x.get(i + 1).copied().unwrap_or(0.0) * f
    };

    let mut start = 0.0f64;
    let mut starts = vec![0.0];
    let mut correlations = Vec::new();
    let mut template = vec![0.0f64; length];
    while length > 8 && (start as usize) + limit + length + 3 < x.len() {
        let shortest = (previous * (1.0 - CYCLE_SEARCH)).floor() as usize;
        let longest = (previous * (1.0 + CYCLE_SEARCH)).ceil() as usize;
        let weight = 1.0 / starts.len().min(TEMPLATE_MEMORY) as f64;
        for (n, t) in template.iter_mut().enumerate() {
            *t += weight * (at(start + n as f64) - *t);
        }
        let energy: f64 = template.iter().map(|v| v * v).sum();
        let first = start as usize;
        let correlate = |lag: usize| {
            let other = &x[first + lag..first + lag + length];
            let dot: f64 = template.iter().zip(other).map(|(a, b)| a * b).sum();
            let norm: f64 = other.iter().map(|v| v * v).sum();
            dot / (energy * norm).sqrt().max(1e-30)
        };
        let scores: Vec<f64> = (shortest - 1..=longest + 1).map(correlate).collect();
        let best = (1..scores.len() - 1)
            .max_by(|&a, &b| scores[a].total_cmp(&scores[b]))
            .unwrap_or(1);
        let lag =
            (shortest - 1 + best) as f64 + vertex(scores[best - 1], scores[best], scores[best + 1]);
        correlations.push(scores[best]);
        previous = lag.clamp(nominal * (1.0 - CYCLE_DRIFT), limit as f64 - 2.0);
        // The template starts at `start`, between samples, and `lag` is
        // counted from the sample below it.
        start = first as f64 + lag;
        starts.push(start / rate);
    }
    Cycles {
        starts,
        correlation: correlations.iter().sum::<f64>() / correlations.len().max(1) as f64,
    }
}

/// How much of the sound between two frequencies repeats from cycle to cycle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Periodic {
    pub low_hz: f64,
    pub high_hz: f64,
    /// Energy that repeats every cycle over all the energy, `0..=1`; `None`
    /// where the band is empty.
    pub share: Option<f64>,
}

/// Points either side of the one being read that resampling draws on.
const SINC_REACH: isize = 16;

/// The signal between its samples, by a Hann-windowed sinc.
///
/// A short polynomial would do for the pulses but not for the noise: it rolls
/// the top octave off, and noise that has been turned down reads as periodic
/// sound.
fn interpolate(mono: &[f32], at: f64) -> f64 {
    let below = at.floor() as isize;
    let fraction = at - below as f64;
    (1 - SINC_REACH..=SINC_REACH)
        .filter_map(|j| {
            let sample = *mono.get(usize::try_from(below + j).ok()?)?;
            let x = j as f64 - fraction;
            let sinc = if x.abs() < 1e-9 {
                1.0
            } else {
                (PI * x).sin() / (PI * x)
            };
            let taper = (0.5 * PI * x / SINC_REACH as f64).cos().powi(2);
            Some(f64::from(sample) * sinc * taper)
        })
        .sum()
}

/// Splits the energy in each of `bands` into what repeats cycle by cycle, the
/// harmonics of the engine cycle, and what does not.
///
/// Every cycle is stretched to the same number of points, so that a wandering
/// speed does not count against it. Half the mean squared difference between
/// each cycle's spectrum and the next one's is what does not repeat; the rest
/// of the mean cycle's energy does. Differencing neighbours, rather than
/// measuring the scatter about one mean cycle, lets the sound change slowly, as
/// it does when an engine is revved, without that counting as noise.
pub fn periodic_shares(
    mono: &[f32],
    sample_rate: f64,
    cycles: &Cycles,
    bands: &[(f64, f64)],
) -> Vec<Periodic> {
    let count = cycles.count();
    let empty = |&(low_hz, high_hz)| Periodic {
        low_hz,
        high_hz,
        share: None,
    };
    if count < 3 {
        return bands.iter().map(empty).collect();
    }
    let span = cycles.starts[count] - cycles.starts[0];
    let fundamental = count as f64 / span;
    let size = ((sample_rate / fundamental) as usize)
        .next_power_of_two()
        .max(8);
    let twiddle: Vec<(f64, f64)> = (0..size / 2)
        .map(|k| {
            let angle = -TAU * k as f64 / size as f64;
            (angle.cos(), angle.sin())
        })
        .collect();

    let mut square = vec![0.0f64; size / 2];
    let mut step = vec![0.0f64; size / 2];
    let mut before: Option<(Vec<f64>, Vec<f64>)> = None;
    for w in cycles.starts.windows(2) {
        let (from, to) = (w[0] * sample_rate, w[1] * sample_rate);
        let mut re: Vec<f64> = (0..size)
            .map(|n| interpolate(mono, from + (to - from) * n as f64 / size as f64))
            .collect();
        let mut im = vec![0.0; size];
        fft(&mut re, &mut im, &twiddle);
        for k in 0..size / 2 {
            square[k] += (re[k] * re[k] + im[k] * im[k]) / count as f64;
            if let Some((last_re, last_im)) = &before {
                let change = (re[k] - last_re[k]).powi(2) + (im[k] - last_im[k]).powi(2);
                step[k] += 0.5 * change / (count - 1) as f64;
            }
        }
        before = Some((re, im));
    }

    bands
        .iter()
        .map(|&(low_hz, high_hz)| {
            let (mut scatter, mut total) = (0.0, 0.0);
            for k in 1..size / 2 {
                let hz = k as f64 * fundamental;
                if hz < low_hz || hz >= high_hz {
                    continue;
                }
                scatter += step[k];
                total += square[k];
            }
            Periodic {
                low_hz,
                high_hz,
                share: (total > 0.0).then(|| (1.0 - scatter / total).clamp(0.0, 1.0)),
            }
        })
        .collect()
}

#[cfg(test)]
pub(crate) mod synthetic {
    //! Signals whose speed, jitter and noise are known, for any sample rate.

    use super::*;
    use crate::audio::filters::Noise;

    /// Start of each of `count` pulses `interval` seconds apart, each moved by
    /// a Gaussian share `jitter` of the interval, accumulating as an engine's
    /// does.
    pub fn times(count: usize, interval: f64, jitter: f64) -> Vec<f64> {
        let mut noise = Noise::new(11);
        let mut t = 0.0;
        (0..count)
            .map(|_| {
                let at = t;
                t += interval * (1.0 + jitter * f64::from(noise.next_gaussian()));
                at
            })
            .collect()
    }

    /// A decaying 120 Hz ring at each time, scaled by the matching gain: the
    /// same continuous signal at whatever rate it is sampled.
    pub fn pulses(times: &[f64], gains: &[f64], seconds: f64, sample_rate: f64) -> Vec<f32> {
        let mut out = vec![0.0f32; (seconds * sample_rate) as usize];
        for (i, &t) in times.iter().enumerate() {
            let gain = gains[i % gains.len()];
            let first = (t * sample_rate).ceil() as usize;
            let last = (((t + 0.2) * sample_rate) as usize).min(out.len());
            for (n, x) in out.iter_mut().enumerate().take(last).skip(first) {
                let since = n as f64 / sample_rate - t;
                let attack = (0.5 * PI * (since / 0.002).min(1.0)).sin().powi(2);
                *x += (gain * attack * (-since / 0.012).exp() * (TAU * 120.0 * since).sin()) as f32;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::synthetic::{pulses, times};
    use super::*;
    use crate::audio::filters::Noise;

    const FS: f64 = 48_000.0;

    #[test]
    fn the_speed_of_a_pulse_train_is_read_back() {
        // An eight firing at 52 Hz turns at 780.
        let signal = pulses(&times(400, 1.0 / 52.0, 0.0), &[0.5], 6.0, FS);
        let found = estimate_rpm(&signal, FS, 8, (500.0, 1_200.0)).expect("a speed");
        assert!((found.rpm - 780.0).abs() < 1.0, "{} rpm", found.rpm);
        assert!(found.confidence > 0.9, "{}", found.confidence);
    }

    #[test]
    fn an_uneven_engine_is_read_from_its_whole_cycle() {
        // A 45 degree twin: 315 and 405 degrees between pulses, at 900 rpm.
        let cycle = 120.0 / 900.0;
        let times: Vec<f64> = (0..50)
            .flat_map(|i| {
                let t = f64::from(i) * cycle;
                [t, t + cycle * 315.0 / 720.0]
            })
            .collect();
        let signal = pulses(&times, &[0.5, 0.4], 6.0, FS);
        let found = estimate_rpm(&signal, FS, 1, (600.0, 1_400.0)).expect("a speed");
        assert!((found.rpm - 900.0).abs() < 2.0, "{} rpm", found.rpm);
    }

    #[test]
    fn noise_has_no_speed_worth_believing() {
        let mut noise = Noise::new(5);
        let signal: Vec<f32> = (0..288_000).map(|_| noise.next_bipolar()).collect();
        let found = estimate_rpm(&signal, FS, 4, (500.0, 1_200.0)).expect("a guess");
        assert!(found.confidence < 0.4, "{}", found.confidence);
    }

    #[test]
    fn known_jitter_and_level_scatter_are_measured() {
        // One pulse per cycle at 800 rpm, lengths scattered by 1 %.
        let cycle = 0.15;
        let times = times(200, cycle, 0.01);
        let mut noise = Noise::new(23);
        let gains: Vec<f64> = (0..200)
            .map(|_| 0.5 * (1.0 + 0.05 * f64::from(noise.next_gaussian())))
            .collect();
        let signal = pulses(&times, &gains, 20.0, FS);
        let cycles = track_cycles(&signal, FS, 800.0);
        assert!(cycles.count() > 120, "{}", cycles.count());

        let true_lengths: Vec<f64> = times
            .windows(2)
            .take(cycles.count())
            .map(|w| w[1] - w[0])
            .collect();
        let jitter = variation(&true_lengths);
        let found = cycles.period_variation();
        assert!(
            (found / jitter - 1.0).abs() < 0.1,
            "{found} against {jitter}"
        );
        let scatter = variation(&gains[..cycles.count()]);
        let found = cycles.level_variation(&signal, FS);
        assert!(
            (found / scatter - 1.0).abs() < 0.15,
            "{found} against {scatter}"
        );
    }

    #[test]
    fn the_periodic_share_is_signal_over_signal_and_noise() {
        let clean = pulses(&times(200, 0.15, 0.0), &[0.5], 12.0, FS);
        let power = |x: &[f32]| x.iter().map(|&s| f64::from(s).powi(2)).sum::<f64>();
        let mut noise = Noise::new(31);
        // Uniform noise of the same energy as the pulses.
        let half_width = (3.0 * power(&clean) / clean.len() as f64).sqrt() as f32;
        let noisy: Vec<f32> = clean
            .iter()
            .map(|&s| s + half_width * noise.next_bipolar())
            .collect();
        let everything = [(0.0, FS / 2.0)];
        let share = |signal: &[f32]| {
            let cycles = track_cycles(signal, FS, 800.0);
            periodic_shares(signal, FS, &cycles, &everything)[0]
                .share
                .expect("a share")
        };
        assert!(share(&clean) > 0.995, "{}", share(&clean));
        let found = share(&noisy);
        assert!((found - 0.5).abs() < 0.03, "{found}");

        // Noise alone repeats not at all, whatever cycle it is cut into.
        let alone: Vec<f32> = (0..576_000).map(|_| noise.next_bipolar()).collect();
        assert!(share(&alone) < 0.02, "{}", share(&alone));
    }

    #[test]
    fn a_long_noisy_stretch_stays_in_step() {
        // Noise of three times the pulses' energy: a quarter of it repeats. An
        // alignment that wandered over 260 cycles would read far less.
        let clean = pulses(&times(300, 0.15, 0.0), &[0.5], 40.0, FS);
        let power: f64 = clean.iter().map(|&s| f64::from(s).powi(2)).sum();
        let half_width = (9.0 * power / clean.len() as f64).sqrt() as f32;
        let mut noise = Noise::new(41);
        let noisy: Vec<f32> = clean
            .iter()
            .map(|&s| s + half_width * noise.next_bipolar())
            .collect();
        let cycles = track_cycles(&noisy, FS, 800.0);
        let share = periodic_shares(&noisy, FS, &cycles, &[(0.0, FS / 2.0)])[0]
            .share
            .expect("a share");
        assert!((share - 0.25).abs() < 0.04, "{share}");
    }

    #[test]
    fn a_rev_is_not_read_as_unevenness() {
        // From 1200 to 1800 rpm in ten seconds, one pulse per cycle.
        let mut times = vec![0.0];
        while *times.last().expect("a start") < 10.0 {
            let t: f64 = *times.last().expect("a start");
            times.push(t + 120.0 / (1_200.0 + 60.0 * t));
        }
        let signal = pulses(&times, &[0.5], 10.0, FS);
        let cycles = track_cycles(&signal, FS, 1_200.0);
        assert!(cycles.count() > 100, "{}", cycles.count());
        assert!(cycles.rpm() > 1_400.0, "{}", cycles.rpm());
        assert!(
            cycles.period_variation() < 0.003,
            "{}",
            cycles.period_variation()
        );
        let share = periodic_shares(&signal, FS, &cycles, &[(20.0, 2_000.0)])[0]
            .share
            .expect("a share");
        assert!(share > 0.98, "{share}");
    }
}
