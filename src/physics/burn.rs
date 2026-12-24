//! A burn moved and stretched, and what that does to the pressure cycle.
//!
//! No two cycles burn at the same crank angles. Rather than solve each one, the
//! heat release is read back out of the solved cycle, moved, and put in again.
//! Over the closed part of the cycle, with the charge compressed along
//! `p V^n`, the quantity `g = p V^n` changes only through heat, and a parcel
//! of heat released at volume `V` adds `(gamma - 1) V^(n-1) dQ` to it. So heat
//! that arrives at another volume `V'` adds that much times `(V'/V)^(n-1)`: a
//! late burn lifts the pressure less at its peak and leaves more of it at
//! exhaust valve opening.

use std::f64::consts::PI;

/// Range a fitted compression exponent is held in [-].
const EXPONENT: (f64, f64) = (1.2, 1.45);

/// Rise of `p V^n` over its value at compression below which a cycle is taken
/// to have burned nothing [-].
const MOTORED: f64 = 0.1;

/// Most points a table may have.
pub const MAX_POINTS: usize = 720;

/// Writes to `out` the change in cylinder pressure [Pa] that moving the burn
/// by `shift` and stretching it by `scale` about its half-burned angle makes.
///
/// The tables cover one cycle from exhaust valve opening in equal steps, and
/// `intake_closing` and `shift` are in cycles. Nothing is allocated.
pub fn rephase(
    pressure: &[f32],
    volume: &[f32],
    intake_closing: f32,
    shift: f32,
    scale: f32,
    out: &mut [f32],
) {
    out.fill(0.0);
    let n = pressure.len();
    if !(16..=MAX_POINTS).contains(&n) || volume.len() != n || out.len() != n {
        return;
    }
    let (shift, scale) = (f64::from(shift) * n as f64, f64::from(scale));
    if (shift == 0.0 && scale == 1.0) || scale.is_nan() || scale <= 0.0 {
        return;
    }
    // Positions from intake valve closing to exhaust valve opening, which is
    // point `n`, the same as point zero.
    let p = |i: usize| f64::from(pressure[i % n]);
    let v = |i: usize| f64::from(volume[i % n]).max(1e-9);
    let at = |x: f64| {
        let i = x.floor().max(0.0) as usize;
        v(i) + (v(i + 1) - v(i)) * (x - x.floor())
    };
    let start = (f64::from(intake_closing).rem_euclid(1.0) * n as f64).ceil() as usize + 1;
    if start + 4 >= n {
        return;
    }
    let top = (start..n).fold(start, |best, i| if v(i) < v(best) { i } else { best });
    // Compression is read up to 45 degrees before top dead centre, ahead of
    // any spark.
    let before = top.saturating_sub(n / 16);
    if before < start + 2 || p(start) <= 0.0 || p(before) <= 0.0 {
        return;
    }
    let exponent =
        ((p(before) / p(start)).ln() / (v(start) / v(before)).ln()).clamp(EXPONENT.0, EXPONENT.1);
    let volume_factor = |i: usize| (v(i) / v(start)).powf(exponent);
    let mut heat = [0.0f64; MAX_POINTS + 1];
    let mut most = 0.0f64;
    for (i, slot) in heat.iter_mut().enumerate().take(n + 1).skip(start) {
        *slot = p(i) * volume_factor(i) - p(start);
        most = most.max(*slot);
    }
    if most < MOTORED * p(start) {
        return;
    }
    let Some(half) = (before + 1..=n).find(|&i| heat[i] >= 0.5 * most) else {
        return;
    };
    let centre = half as f64 - (heat[half] - 0.5 * most) / (heat[half] - heat[half - 1]).max(1e-9);

    // The moved heat, still indexed by where it came from.
    let mut moved = [0.0f64; MAX_POINTS + 1];
    for i in start..n {
        let from = i as f64 + 0.5;
        let to = (centre + shift + scale * (from - centre)).clamp(start as f64, n as f64);
        let weight = (at(to) / at(from)).powf(exponent - 1.0);
        moved[i + 1] = moved[i] + (heat[i + 1] - heat[i]) * weight;
    }
    let mut last = 0.0;
    for i in start..=n {
        let from = (centre + (i as f64 - centre - shift) / scale).clamp(start as f64, n as f64);
        let k = (from.floor() as usize).min(n - 1);
        // A cubic through the four points about it: a straight line between two
        // would flatten the steepest part of the burn on every draw.
        let (m0, m1) = (moved[k.saturating_sub(1).max(start)], moved[k]);
        let (m2, m3) = (moved[k + 1], moved[(k + 2).min(n)]);
        let t = from - k as f64;
        let g = m1
            + 0.5
                * t
                * ((m2 - m0)
                    + t * ((2.0 * m0 - 5.0 * m1 + 4.0 * m2 - m3)
                        + t * (3.0 * (m1 - m2) + m3 - m0)));
        last = (g - heat[i]) / volume_factor(i);
        out[i % n] = last as f32;
    }
    // Past exhaust valve opening the difference blows down with the rest.
    let end = n / 8;
    let span = p(0) - p(end);
    for (k, value) in out.iter_mut().enumerate().take(end).skip(1) {
        let share = if span > 0.0 {
            ((p(k) - p(end)) / span).clamp(0.0, 1.0)
        } else {
            0.5 + 0.5 * (PI * k as f64 / end as f64).cos()
        };
        *value = (last * share) as f32;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::Environment;
    use crate::physics::cylinder::{wrap_cycle, CYCLE_ANGLE};
    use crate::physics::engine_block::{EngineBlock, PhaseRing, CYCLE_TABLE};
    use crate::physics::scatter::{CombustionScatter, COV_FLOOR};

    const N: usize = 360;
    const CLOSING: f32 = 440.0 / 720.0;

    /// A cycle with a Wiebe burn centred 8 degrees after top dead centre,
    /// which sits 220 degrees before the table's end.
    fn cycle() -> ([f32; N], [f32; N]) {
        let mut volume = [0.0f32; N];
        let mut pressure = [1.0e5f32; N];
        let (top, exponent) = (500.0, 1.32);
        for i in 0..N {
            let degrees = 2.0 * i as f64;
            let v = 1.0 + 5.5 * (1.0 - ((degrees - top) * PI / 180.0).cos());
            volume[i] = (v * 5e-5) as f32;
        }
        let v0 = f64::from(volume[220]);
        for (i, slot) in pressure.iter_mut().enumerate().skip(220) {
            let burnt = ((2.0 * i as f64 - 480.0) / 50.0).clamp(0.0, 1.0);
            let x = 1.0 - (-5.0 * burnt.powi(3)).exp();
            let v = f64::from(volume[i]);
            *slot = ((1.5e5 + 4.0e5 * x) * (v0 / v).powf(exponent)) as f32;
        }
        pressure[0] = pressure[N - 1];
        for (k, p) in pressure.iter_mut().enumerate().take(45).skip(1) {
            *p = 1.0e5 + (*p - 1.0e5).max(0.0) + 4.0e5 * (1.0 - k as f32 / 45.0);
        }
        (pressure, volume)
    }

    fn moved(shift_deg: f32, scale: f32) -> ([f32; N], [f32; N]) {
        let (pressure, volume) = cycle();
        let mut out = [0.0; N];
        rephase(
            &pressure,
            &volume,
            CLOSING,
            shift_deg / 720.0,
            scale,
            &mut out,
        );
        (pressure, out)
    }

    fn peak(pressure: &[f32; N], change: &[f32; N]) -> f32 {
        (0..N).map(|i| pressure[i] + change[i]).fold(0.0, f32::max)
    }

    #[test]
    fn an_unmoved_burn_changes_nothing() {
        let (_, change) = moved(0.0, 1.0);
        assert!(change.iter().all(|&d| d == 0.0));
        let (pressure, change) = moved(1e-4, 1.0);
        let most = change.iter().fold(0.0f32, |m, d| m.max(d.abs()));
        assert!(most < 1e-3 * peak(&pressure, &[0.0; N]), "{most}");
    }

    #[test]
    fn a_late_burn_peaks_lower_and_opens_the_valve_higher() {
        let (pressure, late) = moved(6.0, 1.0);
        let (_, early) = moved(-6.0, 1.0);
        assert!(peak(&pressure, &late) < peak(&pressure, &[0.0; N]));
        assert!(peak(&pressure, &early) > peak(&pressure, &[0.0; N]));
        assert!(late[0] > 0.0 && early[0] < 0.0, "{} {}", late[0], early[0]);
    }

    #[test]
    fn compression_before_the_burn_is_left_alone() {
        let (_, change) = moved(6.0, 1.1);
        assert!(change[220..230].iter().all(|&d| d.abs() < 1.0));
    }

    /// The solver's own cycle at full load, as the audio thread plays it, with
    /// the phasing drawn over and over.
    #[test]
    fn drawn_burns_spread_the_peak_pressure_rate_and_keep_its_mean() {
        let mut block = EngineBlock::cross_plane_v8(Environment::default());
        block.throttle = 1.0;
        for _ in 0..1_200 {
            block.update(1.0 / 240.0, 5_000.0);
        }
        let valves = block.model.valves;
        let geometry = block.model.geometry;
        let evo = valves.exhaust.open_angle;
        let pressure = block.ring.downsample_from(evo, |s| s.pressure);
        let volume = PhaseRing::downsample_angles_from(evo, |a| geometry.safe_volume(a));
        let closing = (wrap_cycle(valves.intake.close_angle() - evo) / CYCLE_ANGLE) as f32;
        let peak_rate = |change: &[f32; CYCLE_TABLE]| {
            (0..CYCLE_TABLE)
                .map(|k| {
                    let at = |i: usize| pressure[i % CYCLE_TABLE] + change[i % CYCLE_TABLE];
                    at(k + 1) - at(k + CYCLE_TABLE - 1)
                })
                .fold(0.0f32, f32::max)
        };
        let nominal = f64::from(peak_rate(&[0.0; CYCLE_TABLE]));

        let mut scatter = CombustionScatter::default();
        let (mut sum, mut square) = (0.0, 0.0);
        const CYCLES: usize = 4_000;
        for _ in 0..CYCLES {
            scatter.draw(0, COV_FLOOR);
            let mut change = [0.0; CYCLE_TABLE];
            rephase(
                &pressure,
                &volume,
                closing,
                (scatter.burn_shift(0) / CYCLE_ANGLE) as f32,
                scatter.burn_scale(0) as f32,
                &mut change,
            );
            let rate = f64::from(peak_rate(&change)) / nominal;
            sum += rate;
            square += rate * rate;
        }
        let mean = sum / CYCLES as f64;
        let spread = (square / CYCLES as f64 - mean * mean).sqrt();
        println!("peak pressure rate: mean {mean:.4}, spread {spread:.4}");
        assert!((mean - 1.0).abs() < 0.01, "mean {mean}");
        assert!((0.05..0.10).contains(&spread), "spread {spread}");
    }
}
