//! What an engine is held against: published figures and numbers measured from
//! recordings, the shares both sides are read as, and what is flagged.
//!
//! Nothing here renders or passes judgement; `examples/report_card.rs` does the
//! measuring.

use serde::Deserialize;

/// Lowest frequency counted into a total [Hz].
pub const FLOOR_HZ: f64 = 30.0;

/// The reference file of one engine; every section may be missing.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Reference {
    pub peaks: Option<Peaks>,
    /// Full-load torque curve, `[rpm, N m]`, in rising speed.
    pub curve: Vec<[f64; 2]>,
    pub recording: Option<ReferenceRecording>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Peaks {
    pub power_kw: f64,
    pub power_rpm: f64,
    pub torque_nm: f64,
    pub torque_rpm: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReferenceRecording {
    pub url: String,
    #[serde(default)]
    pub caveats: Vec<String>,
    /// Frequency under which the recording holds little [Hz].
    #[serde(default)]
    pub low_cut_hz: f64,
    pub octave_hz: Vec<f64>,
    pub orders: Vec<f64>,
    #[serde(default)]
    pub speeds: Vec<ReferenceSpeed>,
}

/// One speed of a recording.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReferenceSpeed {
    pub rpm: f64,
    /// Share of the energy on multiples of the firing order [%].
    pub firing_share: Option<f64>,
    /// Share on the other half orders [%].
    pub other_share: Option<f64>,
    pub band_crest_db: Option<f64>,
    /// Level of each of the recording's octaves [dB of total].
    pub octaves_db: Vec<f64>,
    /// Level of each of the recording's orders [dB of total].
    pub orders_db: Vec<f64>,
}

impl ReferenceSpeed {
    /// The value listed under `key`.
    fn listed(keys: &[f64], values: &[f64], key: f64) -> Option<f64> {
        let i = keys.iter().position(|&k| (k - key).abs() < 1e-6)?;
        values.get(i).copied()
    }

    pub fn octave(&self, recording: &ReferenceRecording, hz: f64) -> Option<f64> {
        Self::listed(&recording.octave_hz, &self.octaves_db, hz)
    }

    pub fn order(&self, recording: &ReferenceRecording, order: f64) -> Option<f64> {
        Self::listed(&recording.orders, &self.orders_db, order)
    }
}

/// How far the render's octave stands from the recording's, each taken against
/// its own reference octave [dB]. Arguments are `(octave, reference octave)`.
pub fn relative_difference(render: (f64, f64), recording: (f64, f64)) -> f64 {
    (render.0 - render.1) - (recording.0 - recording.1)
}

/// Torque on the curve at `rpm` [N m]; `None` outside it.
pub fn curve_torque(curve: &[[f64; 2]], rpm: f64) -> Option<f64> {
    curve.windows(2).find_map(|w| {
        let ([a, lo], [b, hi]) = (w[0], w[1]);
        (a <= rpm && rpm <= b && b > a).then(|| lo + (hi - lo) * (rpm - a) / (b - a))
    })
}

/// Shares of a power spectrum on the engine's orders, the way the reference
/// recordings were measured.
#[derive(Debug, Clone, Copy)]
pub struct OrderShares<'a> {
    pub power: &'a [f64],
    pub bin_hz: f64,
    pub rpm: f64,
    /// Nothing under this enters the total [Hz].
    pub from_hz: f64,
}

impl OrderShares<'_> {
    /// Power within `half_width` orders of `order`, but never within less than
    /// `least_hz`.
    fn around(&self, order: f64, half_width: f64, least_hz: f64) -> f64 {
        let per_order = self.rpm / 60.0;
        let centre = order * per_order;
        let half = (half_width * per_order).max(least_hz);
        self.sum(|hz| (hz - centre).abs() < half)
    }

    fn sum(&self, keep: impl Fn(f64) -> bool) -> f64 {
        self.power
            .iter()
            .enumerate()
            .filter(|&(k, _)| {
                let hz = k as f64 * self.bin_hz;
                hz >= self.from_hz.max(FLOOR_HZ) && keep(hz)
            })
            .map(|(_, p)| p)
            .sum()
    }

    /// Level of one order [dB of total].
    pub fn order_db(&self, order: f64) -> f64 {
        let total = self.sum(|_| true).max(f64::MIN_POSITIVE);
        10.0 * (self.around(order, 0.15, 3.5) / total + 1e-9).log10()
    }

    /// Share on the first four multiples of the firing order [%].
    pub fn firing_share(&self, firing: f64) -> f64 {
        let total = self.sum(|_| true).max(f64::MIN_POSITIVE);
        let on: f64 = (1..=4)
            .map(|h| self.around(f64::from(h) * firing, 0.12, 3.0))
            .sum();
        100.0 * on / total
    }
}

/// Full-throttle levels at one speed [dB].
#[derive(Debug, Clone, Copy)]
pub struct Levels {
    pub rpm: f64,
    pub mix: f64,
    /// Exhaust and intake alone, where the render could separate them.
    pub exhaust_intake: Option<(f64, f64)>,
}

/// What stands out in the loudness table and the lift-off.
///
/// `lift` is the level before the throttle shut and the loudest short window
/// after it [dB].
pub fn flags(idle_db: f64, full: &[Levels], lift: Option<(f64, f64)>) -> Vec<String> {
    let speeds = |keep: &dyn Fn(&Levels) -> bool| {
        full.iter()
            .filter(|l| keep(l))
            .map(|l| format!("{:.0}", l.rpm))
            .collect::<Vec<_>>()
            .join("/")
    };
    let mut flags = Vec::new();
    let quiet = speeds(&|l| l.mix <= idle_db);
    if !quiet.is_empty() {
        flags.push(format!("full throttle not louder than idle at {quiet} rpm"));
    }
    let buried = speeds(&|l| l.exhaust_intake.is_some_and(|(e, i)| e < i));
    if !buried.is_empty() {
        flags.push(format!("exhaust quieter than intake at {buried} rpm"));
    }
    if let Some((before, after)) = lift.filter(|&(before, after)| after > before) {
        flags.push(format!("lift-off rises {:.1} dB", after - before));
    }
    flags
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_s65_reference_reads() {
        let text = include_str!("../../docs/measurements/references/bmw_s65.toml");
        let reference: Reference = toml::from_str(text).unwrap();
        assert_eq!(reference.peaks.unwrap().torque_nm, 400.0);
        let recording = reference.recording.unwrap();
        assert_eq!(recording.speeds.len(), 7);
        for speed in &recording.speeds {
            assert_eq!(speed.octaves_db.len(), recording.octave_hz.len());
            assert_eq!(speed.orders_db.len(), recording.orders.len());
        }
        assert_eq!(recording.speeds[0].octave(&recording, 500.0), Some(-4.0));
        assert_eq!(recording.speeds[0].order(&recording, 4.0), Some(-7.0));
    }

    #[test]
    fn every_section_may_be_missing() {
        let reference: Reference = toml::from_str("").unwrap();
        assert!(reference.peaks.is_none() && reference.recording.is_none());
        assert!(reference.curve.is_empty());
    }

    #[test]
    fn octaves_are_compared_against_their_own_reference() {
        // A gain on either side changes nothing.
        assert_eq!(relative_difference((-10.0, -4.0), (-27.0, -24.0)), -3.0);
    }

    #[test]
    fn the_curve_is_read_between_its_points_only() {
        let curve = [[1000.0, 100.0], [2000.0, 200.0]];
        assert_eq!(curve_torque(&curve, 1500.0), Some(150.0));
        assert_eq!(curve_torque(&curve, 2500.0), None);
    }

    #[test]
    fn a_line_on_the_firing_order_is_the_whole_firing_share() {
        let mut power = vec![0.0; 1000];
        power[200] = 1.0; // order 4 at 3000 rpm
        power[75] = 1.0; // order 1.5
        power[10] = 50.0; // under the floor
        let shares = OrderShares {
            power: &power,
            bin_hz: 1.0,
            rpm: 3000.0,
            from_hz: 0.0,
        };
        assert!((shares.firing_share(4.0) - 50.0).abs() < 1e-9);
        assert!((shares.order_db(4.0) + 3.01).abs() < 0.01);
    }

    #[test]
    fn flags_name_the_speeds() {
        let at = |rpm, mix, exhaust, intake| Levels {
            rpm,
            mix,
            exhaust_intake: Some((exhaust, intake)),
        };
        let full = [
            at(2000.0, -30.0, -20.0, -25.0),
            at(6000.0, -10.0, -30.0, -12.0),
        ];
        let found = flags(-20.0, &full, Some((-12.0, -9.0)));
        assert_eq!(
            found,
            [
                "full throttle not louder than idle at 2000 rpm",
                "exhaust quieter than intake at 6000 rpm",
                "lift-off rises 3.0 dB",
            ]
        );
        assert!(flags(-40.0, &full[..1], Some((-12.0, -13.0))).is_empty());
    }
}
