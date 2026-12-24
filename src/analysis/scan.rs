//! A first look through recordings nothing is known about: whether they
//! clipped, what repeats in them and how often, and whether that rises as it
//! would in a pull.
//!
//! What a recording repeats at is not an engine speed. It is the firing
//! frequency, or a multiple or fraction of it, and turning it into rev/min
//! needs the number of cylinders, which a scan does not try to tell: on real
//! exhausts the sound does not give it away reliably.

use crate::analysis::cycles::{period_candidates, Candidate};
use crate::analysis::orders::{db, AverageSpectrum};
use crate::analysis::render::Recording;
use crate::analysis::validity::{clipped_share, limited, Clipping};

/// Frequencies a track is looked for between [Hz]: a twin idling to a V8 flat
/// out.
const TRACK_RANGE_HZ: (f64, f64) = (20.0, 450.0);

/// Length of the frames a track is read from [s].
const FRAME_SECONDS: f64 = 0.25;

/// Time between track points [s].
pub const HOP_SECONDS: f64 = 0.1;

/// Cost of taking a period an octave longer, which decides between a period and
/// its own multiples, that fit nearly as well.
const LONGER_COST: f64 = 0.05;

/// Cost of the track moving an octave between points.
const JUMP_COST: f64 = 2.0;

/// Confidence from which a point counts as holding a tone.
pub const TONAL: f64 = 0.6;

/// Least rise in frequency that makes a pull, as a ratio.
const PULL_RISE: f64 = 1.3;

/// Shortest pull [s].
const PULL_SECONDS: f64 = 1.5;

/// Most the track may move between two points and still be one smooth rise, up
/// and down, as ratios.
const PULL_STEP: (f64, f64) = (0.97, 1.08);

/// Window clipping is judged over [s].
const CLIP_WINDOW_SECONDS: f64 = 1.0;

/// Frequency under which wind and handling put their noise [Hz].
const RUMBLE_HZ: f64 = 30.0;

/// Share of a window's energy under [`RUMBLE_HZ`] that marks it.
const RUMBLE_SHARE: f64 = 0.3;

/// One point of a track.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    /// Middle of the frame [s].
    pub seconds: f64,
    pub hz: f64,
    /// `0..=1`: how nearly the frame repeats at that frequency.
    pub confidence: f64,
    /// RMS level of the hop [dBFS].
    pub level_dbfs: f64,
}

/// A stretch of the recording.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Span {
    pub from: f64,
    pub to: f64,
}

/// A smooth rise.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pull {
    pub span: Span,
    pub from_hz: f64,
    pub to_hz: f64,
    /// Mean confidence of its points.
    pub confidence: f64,
    pub level_dbfs: f64,
}

/// Signs of the source going past the microphone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PassBy {
    /// Where the level peaks [s].
    pub at: f64,
    /// How far under the peak the level is at the quieter of the two ends, on
    /// the side that rises and the side that falls [dB].
    pub rise_db: f64,
    pub fall_db: f64,
    /// Frequency in the second after the peak over that in the second before,
    /// where both hold a tone. Under one is what a Doppler shift looks like,
    /// and also what lifting off looks like.
    pub shift: Option<f64>,
}

/// Everything a scan says about one file.
#[derive(Debug, Clone)]
pub struct Scan {
    pub seconds: f64,
    /// Share of each channel's samples that are clipped.
    pub clipped: Vec<f64>,
    /// Windows that clipped, or that are limited, in any channel.
    pub dirty: Vec<Span>,
    /// Windows with much of their energy under the engine.
    pub rumble: Vec<Span>,
    pub track: Vec<Point>,
    pub pulls: Vec<Pull>,
    pub pass_by: Option<PassBy>,
}

/// Scans a whole recording.
pub fn scan(recording: &Recording) -> Scan {
    let seconds = recording.seconds();
    let mono = recording.mono();
    let rate = recording.sample_rate;
    let channels = recording.channels.max(1);

    let single: Vec<Recording> = (0..channels)
        .map(|c| Recording {
            samples: recording
                .samples
                .iter()
                .skip(c)
                .step_by(channels)
                .copied()
                .collect(),
            channels: 1,
            sample_rate: rate,
        })
        .collect();
    let clipped = single
        .iter()
        .map(|r| clipped_share(r, 0.0, seconds))
        .collect();
    let windows = (seconds / CLIP_WINDOW_SECONDS).ceil() as usize;
    let span = |i: usize| Span {
        from: i as f64 * CLIP_WINDOW_SECONDS,
        to: ((i + 1) as f64 * CLIP_WINDOW_SECONDS).min(seconds),
    };
    let dirty = merge((0..windows).map(span).filter(|s| {
        single.iter().any(|r| {
            Clipping::of(clipped_share(r, s.from, s.to)) != Clipping::Clean
                || limited(r, s.from, s.to)
        })
    }));
    let rumble = merge((0..windows).map(span).filter(|s| {
        let part = &mono[(s.from * rate) as usize..((s.to * rate) as usize).min(mono.len())];
        rumbles(part, rate)
    }));

    let track = track(&mono, rate);
    let pulls = pulls(&track);
    let pass_by = pass_by(&track);
    Scan {
        seconds,
        clipped,
        dirty,
        rumble,
        track,
        pulls,
        pass_by,
    }
}

fn merge(spans: impl Iterator<Item = Span>) -> Vec<Span> {
    let mut out: Vec<Span> = Vec::new();
    for s in spans {
        match out.last_mut() {
            Some(last) if s.from <= last.to + 1e-9 => last.to = s.to,
            _ => out.push(s),
        }
    }
    out
}

fn rumbles(mono: &[f32], sample_rate: f64) -> bool {
    if mono.len() < 1_024 {
        return false;
    }
    let window = 1 << mono.len().ilog2();
    let spectrum = AverageSpectrum::windowed(mono, sample_rate, window);
    let power = spectrum.power();
    // From the third bin, clear of any offset.
    let low = (RUMBLE_HZ / spectrum.bin_hz()) as usize;
    let total: f64 = power.iter().skip(3).sum();
    let under: f64 = power.iter().take(low + 1).skip(3).sum();
    total > 0.0 && under > RUMBLE_SHARE * total
}

/// The path through the frames' candidate periods that fits best without
/// jumping about, after Mauch and Dixon (pYIN, 2014) with a plain jump cost.
pub fn track(mono: &[f32], sample_rate: f64) -> Vec<Point> {
    let frames = period_candidates(
        mono,
        sample_rate,
        TRACK_RANGE_HZ,
        FRAME_SECONDS,
        HOP_SECONDS,
    );
    let own = |c: &Candidate| c.difference + LONGER_COST * (TRACK_RANGE_HZ.1 / c.hz).log2();
    let mut cost: Vec<Vec<(f64, usize)>> = Vec::with_capacity(frames.len());
    for (i, candidates) in frames.iter().enumerate() {
        let row = candidates
            .iter()
            .map(|c| {
                let before = i
                    .checked_sub(1)
                    .into_iter()
                    .flat_map(|p| frames[p].iter().zip(&cost[p]).enumerate())
                    .map(|(j, (b, &(total, _)))| {
                        (total + JUMP_COST * (c.hz / b.hz).log2().abs(), j)
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .unwrap_or((0.0, 0));
                (before.0 + own(c), before.1)
            })
            .collect();
        cost.push(row);
    }
    let mut at = cost
        .last()
        .and_then(|row| (0..row.len()).min_by(|&a, &b| row[a].0.total_cmp(&row[b].0)))
        .unwrap_or(0);
    let hop = (HOP_SECONDS * sample_rate) as usize;
    let mut out = Vec::with_capacity(frames.len());
    for i in (0..frames.len()).rev() {
        let seconds = i as f64 * HOP_SECONDS + 0.5 * FRAME_SECONDS;
        let first = ((seconds * sample_rate) as usize).saturating_sub(hop / 2);
        let part = &mono[first.min(mono.len())..(first + hop).min(mono.len())];
        let square: f64 = part.iter().map(|&s| f64::from(s).powi(2)).sum();
        let level_dbfs = db((square / part.len().max(1) as f64).sqrt());
        let (hz, confidence) = frames[i]
            .get(at)
            .map_or((0.0, 0.0), |c| (c.hz, (1.0 - c.difference).clamp(0.0, 1.0)));
        out.push(Point {
            seconds,
            hz,
            confidence,
            level_dbfs,
        });
        at = cost[i].get(at).map_or(0, |c| c.1);
    }
    out.reverse();
    out
}

fn mean(values: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = values.fold((0.0, 0usize), |(s, n), v| (s + v, n + 1));
    sum / n.max(1) as f64
}

/// Smooth rises of at least [`PULL_RISE`].
pub fn pulls(track: &[Point]) -> Vec<Pull> {
    let mut out = Vec::new();
    let mut start = 0;
    for i in 1..=track.len() {
        let carries_on = i < track.len() && {
            let (a, b) = (track[i - 1], track[i]);
            a.confidence >= TONAL
                && b.confidence >= TONAL
                && (PULL_STEP.0..=PULL_STEP.1).contains(&(b.hz / a.hz))
        };
        if carries_on {
            continue;
        }
        let run = &track[start..i];
        start = i;
        // From the lowest point to the highest after it.
        let Some(low) = (0..run.len()).min_by(|&a, &b| run[a].hz.total_cmp(&run[b].hz)) else {
            continue;
        };
        let Some(high) = (low..run.len()).max_by(|&a, &b| run[a].hz.total_cmp(&run[b].hz)) else {
            continue;
        };
        let part = &run[low..=high];
        let span = Span {
            from: run[low].seconds,
            to: run[high].seconds,
        };
        if span.to - span.from >= PULL_SECONDS && run[high].hz >= PULL_RISE * run[low].hz {
            out.push(Pull {
                span,
                from_hz: run[low].hz,
                to_hz: run[high].hz,
                confidence: mean(part.iter().map(|p| p.confidence)),
                level_dbfs: mean(part.iter().map(|p| p.level_dbfs)),
            });
        }
    }
    out
}

/// A level that rises to one peak and falls again, by 10 dB each way within
/// five seconds.
fn pass_by(track: &[Point]) -> Option<PassBy> {
    const REACH: usize = 50;
    const DEPTH_DB: f64 = 10.0;
    let smoothed: Vec<f64> = (0..track.len())
        .map(|i| {
            let around = &track[i.saturating_sub(2)..(i + 3).min(track.len())];
            mean(around.iter().map(|p| p.level_dbfs))
        })
        .collect();
    let peak = (0..track.len()).max_by(|&a, &b| smoothed[a].total_cmp(&smoothed[b]))?;
    let depth = |side: &[f64]| smoothed[peak] - side.iter().fold(smoothed[peak], |a, &b| a.min(b));
    let rise_db = depth(&smoothed[peak.saturating_sub(REACH)..peak]);
    let fall_db = depth(&smoothed[peak..(peak + REACH).min(track.len())]);
    if rise_db < DEPTH_DB || fall_db < DEPTH_DB {
        return None;
    }
    let second = (1.0 / HOP_SECONDS) as usize;
    let tone = |side: &[Point]| {
        let mut hz: Vec<f64> = side
            .iter()
            .filter(|p| p.confidence >= TONAL)
            .map(|p| p.hz)
            .collect();
        hz.sort_by(f64::total_cmp);
        (hz.len() >= side.len() / 2)
            .then(|| hz.get(hz.len() / 2).copied())
            .flatten()
    };
    let before = tone(&track[peak.saturating_sub(second)..peak]);
    let after = tone(&track[peak..(peak + second).min(track.len())]);
    Some(PassBy {
        at: track[peak].seconds,
        rise_db,
        fall_db,
        shift: before.zip(after).map(|(b, a)| a / b),
    })
}

#[cfg(test)]
mod tests;
