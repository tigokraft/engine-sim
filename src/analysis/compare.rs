//! One set of measures for a recording and a render, and where they differ.
//!
//! Every measure is a ratio, so that neither the recorder's gain nor the
//! synth's master gain enters. None of them undoes where the microphone was:
//! a comparison is therefore made against renders from every place the
//! recording could have been made, and only a difference that stays the same
//! side of its tolerance through all of them is laid at the engine's door.
//! The definitions are set out in `docs/RECORDING_COMPARISON.md`.

use anyhow::{bail, Result};

use crate::analysis::cycles::{
    estimate_rpm, periodic_shares, track_cycles, Cycles, RpmEstimate, CYCLES_FOUND,
};
use crate::analysis::orders::{
    crest_db, track_windowed, AverageSpectrum, RpmCurve, OCTAVE_CENTERS_HZ, SILENCE_DB,
};
use crate::analysis::render::Recording;
use crate::analysis::validity::{band, clipped_share, limited, quietest_dbfs, Band, Clipping};

/// Highest engine order reported.
pub const TOP_ORDER: f64 = 12.0;

/// Cycles in the window the order lines are read through, which puts half
/// orders four bins apart; rounded up to a power of two samples.
const ORDER_WINDOW_CYCLES: f64 = 8.0;

/// Shortest order window [samples].
const SHORTEST_ORDER_WINDOW: usize = 8192;

/// Harmonics of the firing order reported under a name that does not depend on
/// the number of cylinders.
pub const FIRING_HARMONICS: [u32; 3] = [2, 3, 4];

/// Window the octave shares and floor slope are read through [s]; rounded up
/// to a power of two samples.
const SPECTRUM_WINDOW_SECONDS: f64 = 1.2;

/// Band the floor slope is read over [Hz], cut short where the audio cannot
/// be trusted that far.
const SLOPE_BAND_HZ: (f64, f64) = (200.0, 12_000.0);

/// How far an order's band has to stand above its background to hold a line
/// [dB].
const LINE_PROMINENCE_DB: f64 = 3.0;

/// Most the followed speed may differ from the true one, as a share of it.
const SPEED_AGREEMENT: f64 = 0.05;

/// Bands the repeating share is reported in [Hz].
pub const SHARE_BANDS_HZ: [(f64, f64); 3] = [(20.0, 200.0), (200.0, 2_000.0), (2_000.0, 8_000.0)];

/// Spacing of the speed curve handed to the order tracker [s].
const CURVE_STEP_SECONDS: f64 = 0.05;

/// Level difference worth reporting, for octaves, orders and crest [dB].
pub const LEVEL_TOLERANCE_DB: f64 = 3.0;

/// Difference in floor slope worth reporting [dB/octave].
pub const SLOPE_TOLERANCE: f64 = 1.0;

/// Difference in repeating share worth reporting [percentage points].
pub const SHARE_TOLERANCE: f64 = 10.0;

/// Ratio of two cycle-to-cycle variations worth reporting, as 20 log10 [dB]:
/// a factor of 1.5.
pub const VARIATION_TOLERANCE_DB: f64 = 3.5;

/// What has to be known about an engine to measure it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Engine {
    /// Cylinders, which set the firing order at half their number.
    pub cylinders: u32,
    /// Times the sound repeats per 720 degrees: the cylinders where they fire
    /// evenly, one where they do not.
    pub pulses: u32,
}

/// What a row measures, which sets how two of them are compared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Level,
    Slope,
    Share,
    Variation,
}

impl Kind {
    pub fn tolerance(self) -> f64 {
        match self {
            Self::Level => LEVEL_TOLERANCE_DB,
            Self::Slope => SLOPE_TOLERANCE,
            Self::Share => SHARE_TOLERANCE,
            Self::Variation => VARIATION_TOLERANCE_DB,
        }
    }

    /// `render` less `recording` on this measure's own scale.
    pub fn difference(self, recording: f64, render: f64) -> f64 {
        match self {
            Self::Level | Self::Slope | Self::Share => render - recording,
            Self::Variation => 20.0 * (render.max(1e-6) / recording.max(1e-6)).log10(),
        }
    }
}

/// One measured number.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    pub name: String,
    pub kind: Kind,
    /// `None` where it could not be measured or was refused.
    pub value: Option<f64>,
    /// Measured, but on audio that clipped a little.
    pub suspect: bool,
    /// For an order: no line stands clear of the bands beside it, so the value
    /// is what else is there and only bounds a line from above.
    pub bare: bool,
}

/// Everything measured about one stretch of audio.
#[derive(Debug, Clone)]
pub struct Measurement {
    /// The speed the measures were read at [rev/min].
    pub rpm: f64,
    /// What the sound itself said the speed was.
    pub estimate: Option<RpmEstimate>,
    pub sample_rate: f64,
    pub seconds: f64,
    pub clipped_share: f64,
    pub clipping: Clipping,
    /// Peaks piled at one level on one side; marks the window suspect.
    pub limited: bool,
    pub quietest_dbfs: f64,
    pub band: Band,
    pub cycles: Cycles,
    /// Share of the total energy in each of [`OCTAVE_CENTERS_HZ`] [dB].
    octaves: [f64; 10],
    /// Slope of the floor between the lines up to the top of each of those octaves [dB/octave].
    slopes: [Option<f64>; 10],
    /// Every row but the octaves and the slope.
    others: Vec<Row>,
}

impl Measurement {
    /// Whether successive cycles were matched well enough to trust what is
    /// read cycle by cycle.
    pub fn cycles_found(&self) -> bool {
        self.cycles.count() >= 3 && self.cycles.correlation >= CYCLES_FOUND
    }

    /// Whether the cycles followed run at `rpm`, the speed the audio is known
    /// to have been made at. Where they do not, what is read cycle by cycle
    /// and against the orders belongs to another speed.
    pub fn follows(&self, rpm: f64) -> bool {
        (self.cycles.rpm() / rpm - 1.0).abs() <= SPEED_AGREEMENT
    }

    /// The table, with the octave shares taken over the octaves in `common` and
    /// the slope read no higher than the top of them.
    pub fn rows(&self, common: &[f64]) -> Vec<Row> {
        let linear = |db: f64| 10f64.powf(db / 10.0);
        let held = || {
            OCTAVE_CENTERS_HZ
                .iter()
                .zip(self.octaves)
                .filter(|(c, _)| common.contains(c))
        };
        let total: f64 = held().map(|(_, db)| linear(db)).sum();
        let refused = self.clipping == Clipping::Refused;
        let suspect = self.clipping == Clipping::Suspect;
        held()
            .map(|(&centre, db)| Row {
                name: format!("octave {centre} Hz [dB]"),
                kind: Kind::Level,
                value: (!refused && db > SILENCE_DB && total > 0.0)
                    .then(|| db - 10.0 * total.log10()),
                suspect,
                bare: false,
            })
            .chain(std::iter::once(Row {
                name: "floor slope [dB/octave]".into(),
                kind: Kind::Slope,
                value: OCTAVE_CENTERS_HZ
                    .iter()
                    .rposition(|c| common.contains(c))
                    .and_then(|i| self.slopes[i])
                    .filter(|_| !refused),
                suspect,
                bare: false,
            }))
            .chain(self.others.iter().cloned())
            .collect()
    }
}

/// Measures `recording` from `from` to `to` seconds.
///
/// `rpm` overrides the speed; without it the speed is estimated between
/// `range`.
pub fn measure(
    recording: &Recording,
    from: f64,
    to: f64,
    engine: Engine,
    rpm: Option<f64>,
    range: (f64, f64),
) -> Result<Measurement> {
    let rate = recording.sample_rate;
    let to = to.min(recording.seconds());
    let frame = |t: f64| (t * rate) as usize;
    if !(from >= 0.0 && to - from >= 1.0) {
        bail!("the window {from}..{to} s holds less than a second of audio");
    }
    let whole = recording.mono();
    let mono = &whole[frame(from)..frame(to)];

    let estimate = estimate_rpm(mono, rate, engine.pulses, range);
    let Some(speed) = rpm.or(estimate.map(|e| e.rpm)) else {
        bail!("no speed found between {} and {} rpm", range.0, range.1);
    };
    let cycles = track_cycles(mono, rate, speed);
    let found = cycles.count() >= 3 && cycles.correlation >= CYCLES_FOUND;

    let clipped = clipped_share(recording, from, to);
    let limited = limited(recording, from, to);
    let clipping = match Clipping::of(clipped) {
        Clipping::Clean if limited => Clipping::Suspect,
        verdict => verdict,
    };
    let kept = clipping != Clipping::Refused;
    let suspect = clipping == Clipping::Suspect;
    let row = |name: String, kind, value: Option<f64>, spectral: bool| Row {
        name,
        kind,
        value: value.filter(|_| kept || !spectral),
        suspect: suspect && spectral,
        bare: false,
    };

    let mut others = Vec::new();
    // Order lines, against the firing order.
    let curve = if found {
        speed_curve(&cycles)
    } else {
        RpmCurve::constant(speed)
    };
    let firing = 0.5 * f64::from(engine.cylinders);
    let highest = TOP_ORDER.max(f64::from(FIRING_HARMONICS[2]) * firing);
    let orders: Vec<f64> = (1..=(2.0 * highest) as u32)
        .map(|k| 0.5 * f64::from(k))
        .collect();
    let window = ((ORDER_WINDOW_CYCLES * 120.0 / speed * rate) as usize)
        .next_power_of_two()
        .max(SHORTEST_ORDER_WINDOW);
    // The level in each order's band, which is defined whether or not a line
    // stands in it; a line's own level is not, and most orders of a real
    // engine would drop out of the table.
    let table = (mono.len() >= window).then(|| track_windowed(mono, rate, &curve, &orders, window));
    let balance = table
        .as_ref()
        .map(|t| t.balance(firing))
        .filter(|b| b.reference_db > SILENCE_DB);
    let order_row = |name: String, order: f64| {
        let value = balance.as_ref().and_then(|b| b.at(order));
        let bare = table
            .as_ref()
            .and_then(|t| t.level(order))
            .is_some_and(|l| l.mean_db < l.background_db + LINE_PROMINENCE_DB);
        Row {
            bare,
            ..row(name, Kind::Level, value, true)
        }
    };
    for &order in orders.iter().filter(|&&o| o != firing && o <= TOP_ORDER) {
        others.push(order_row(format!("order {order} re {firing} [dB]"), order));
    }
    for h in FIRING_HARMONICS {
        others.push(order_row(
            format!("firing harmonic {h} [dB]"),
            f64::from(h) * firing,
        ));
    }

    for share in periodic_shares(mono, rate, &cycles, &SHARE_BANDS_HZ) {
        others.push(row(
            format!("repeating {}-{} Hz [%]", share.low_hz, share.high_hz),
            Kind::Share,
            share.share.filter(|_| found).map(|s| 100.0 * s),
            true,
        ));
    }
    others.push(row(
        "cycle period variation [%]".into(),
        Kind::Variation,
        found.then(|| 100.0 * cycles.period_variation()),
        false,
    ));
    others.push(row(
        "cycle level variation [%]".into(),
        Kind::Variation,
        found.then(|| 100.0 * cycles.level_variation(mono, rate)),
        true,
    ));
    others.push(row(
        "crest factor [dB]".into(),
        Kind::Level,
        Some(crest_db(mono)),
        true,
    ));

    let spectrum = long_spectrum(mono, rate);
    let slopes = OCTAVE_CENTERS_HZ.map(|centre| {
        let top = (centre * std::f64::consts::SQRT_2).min(SLOPE_BAND_HZ.1);
        spectrum.tilt_db_per_octave(SLOPE_BAND_HZ.0, top)
    });

    Ok(Measurement {
        rpm: speed,
        estimate,
        sample_rate: rate,
        seconds: to - from,
        clipped_share: clipped,
        clipping,
        limited,
        quietest_dbfs: quietest_dbfs(&whole, rate),
        band: band(mono, rate),
        cycles,
        octaves: octaves(&spectrum),
        slopes,
        others,
    })
}

/// The averaged spectrum through a window about as long at every sample rate.
fn long_spectrum(mono: &[f32], sample_rate: f64) -> AverageSpectrum {
    let longest = ((SPECTRUM_WINDOW_SECONDS * sample_rate) as usize).next_power_of_two();
    // The longest power of two the audio fills.
    let window = longest.min(1 << mono.len().max(4).ilog2());
    AverageSpectrum::windowed(mono, sample_rate, window)
}

/// Power in each octave over the whole spectrum's [dB].
///
/// As [`crate::analysis::orders::octave_bands`], but through the long window,
/// with a bin that straddles a band edge divided between the two. An idle's lines are 6 Hz apart, and whole bins of the
/// short window move 1 dB of the bottom octave with the sample rate alone.
fn octaves(spectrum: &AverageSpectrum) -> [f64; 10] {
    let bin = spectrum.bin_hz();
    let power = spectrum.power();
    let total: f64 = power.iter().sum();
    OCTAVE_CENTERS_HZ.map(|centre| {
        let (lo, hi) = (
            centre / std::f64::consts::SQRT_2,
            centre * std::f64::consts::SQRT_2,
        );
        let inside: f64 = power
            .iter()
            .enumerate()
            .skip((lo / bin) as usize)
            .take_while(|&(k, _)| (k as f64 - 0.5) * bin < hi)
            .map(|(k, p)| {
                let k = k as f64;
                let overlap = ((k + 0.5) * bin).min(hi) - ((k - 0.5) * bin).max(lo);
                p * (overlap / bin).max(0.0)
            })
            .sum();
        if inside > 0.0 && total > 0.0 {
            10.0 * (inside / total).log10()
        } else {
            SILENCE_DB
        }
    })
}

/// The speed over time that the found cycles imply.
fn speed_curve(cycles: &Cycles) -> RpmCurve {
    let periods = cycles.periods();
    let end = cycles.starts.last().copied().unwrap_or(0.0);
    let mut cycle = 0;
    let speeds = (0..=(end / CURVE_STEP_SECONDS) as usize)
        .map(|i| {
            let t = i as f64 * CURVE_STEP_SECONDS;
            while cycle + 1 < periods.len() && cycles.starts[cycle + 1] <= t {
                cycle += 1;
            }
            120.0 / periods[cycle]
        })
        .collect();
    RpmCurve::new(speeds, CURVE_STEP_SECONDS)
}

/// The octaves every one of these measurements can be trusted over.
pub fn common_octaves<'a>(measurements: impl IntoIterator<Item = &'a Measurement>) -> Vec<f64> {
    let mut common = OCTAVE_CENTERS_HZ.to_vec();
    for m in measurements {
        common.retain(|&c| m.band.holds_octave(c));
    }
    common
}

/// What a row's differences add up to over all the places.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Beyond tolerance the same way from every place: the engine's.
    Higher,
    Lower,
    /// Within tolerance from every place.
    Agrees,
    /// The answer changes with where the recording is supposed to be from.
    Depends,
    /// The recording, or every render, has no number.
    Unmeasured,
}

/// One row of a recording against the same row of every render.
#[derive(Debug, Clone)]
pub struct Difference {
    pub name: String,
    pub recording: Option<f64>,
    /// Least and greatest of the renders' values.
    pub renders: Option<(f64, f64)>,
    /// Least and greatest of render less recording.
    pub difference: Option<(f64, f64)>,
    pub verdict: Verdict,
    /// How many of the renders had a number to compare; the verdict speaks for
    /// those alone.
    pub places: usize,
    pub suspect: bool,
    /// The recording shows no order line here.
    pub bare_recording: bool,
    /// No render shows one.
    pub bare_renders: bool,
}

/// Holds a recording against renders of it from several places.
pub fn compare(recording: &Measurement, renders: &[Measurement]) -> Vec<Difference> {
    let common = common_octaves(std::iter::once(recording).chain(renders));
    let tables: Vec<Vec<Row>> = renders.iter().map(|r| r.rows(&common)).collect();
    let span = |values: &[f64]| {
        values.iter().fold(None, |range, &v| {
            let (lo, hi) = range.unwrap_or((v, v));
            Some((f64::min(lo, v), f64::max(hi, v)))
        })
    };
    recording
        .rows(&common)
        .into_iter()
        // An order row is named after its firing order, so engines with
        // different cylinder counts have none in common.
        .filter(|row| tables.iter().any(|t| t.iter().any(|r| r.name == row.name)))
        .map(|row| {
            let theirs: Vec<&Row> = tables
                .iter()
                .filter_map(|t| t.iter().find(|r| r.name == row.name))
                .collect();
            let values: Vec<f64> = theirs.iter().filter_map(|r| r.value).collect();
            let differences: Vec<f64> = row.value.map_or_else(Vec::new, |mine| {
                values
                    .iter()
                    .map(|&v| row.kind.difference(mine, v))
                    .collect()
            });
            let difference = span(&differences);
            let tolerance = row.kind.tolerance();
            let verdict = match difference {
                None => Verdict::Unmeasured,
                Some((lo, _)) if lo > tolerance => Verdict::Higher,
                Some((_, hi)) if hi < -tolerance => Verdict::Lower,
                Some((lo, hi)) if lo >= -tolerance && hi <= tolerance => Verdict::Agrees,
                Some(_) => Verdict::Depends,
            };
            Difference {
                suspect: row.suspect || theirs.iter().any(|r| r.suspect),
                places: differences.len(),
                bare_recording: row.bare,
                bare_renders: !theirs.is_empty() && theirs.iter().all(|r| r.bare),
                name: row.name,
                recording: row.value,
                renders: span(&values),
                difference,
                verdict,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests;
