//! The rev counter: a 270 degree dial from zero to the first 1000 above redline.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Sense, Shape, Stroke, Vec2};
use rust_engine_sim::ui::telemetry::Telemetry;

/// Angle of the first stop, clockwise from straight up [deg].
const START_DEG: f32 = -135.0;
/// Angle the scale sweeps through [deg].
const SWEEP_DEG: f32 = 270.0;

/// Top of the scale [rev/min]: the next 1000 above redline.
pub fn full_scale(redline: f64) -> f64 {
    ((redline / 1000.0).floor() + 1.0) * 1000.0
}

/// Place on the dial, 0 at the first stop and 1 at the last, clamped to the scale.
pub fn dial_fraction(rpm: f64, full: f64) -> f64 {
    let fraction = rpm / full;
    if fraction.is_finite() {
        fraction.clamp(0.0, 1.0)
    } else {
        0.0
    }
}

fn point(center: Pos2, radius: f32, fraction: f64) -> Pos2 {
    let angle = (START_DEG + SWEEP_DEG * fraction as f32).to_radians();
    center + Vec2::new(radius * angle.sin(), -radius * angle.cos())
}

fn arc(center: Pos2, radius: f32, from: f64, to: f64) -> Vec<Pos2> {
    let steps = (((to - from) * 200.0).ceil() as usize).max(2);
    (0..=steps)
        .map(|i| point(center, radius, from + (to - from) * i as f64 / steps as f64))
        .collect()
}

/// Draws the dial into the space left in `ui`.
pub fn show(ui: &mut egui::Ui, telemetry: &Telemetry) {
    let size = ui.available_size();
    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
    let painter = ui.painter_at(rect);
    let center = rect.center();
    let radius = rect.width().min(rect.height()) * 0.45;
    let full = full_scale(telemetry.redline);
    let redline = dial_fraction(telemetry.redline, full);
    let ink = Color32::from_gray(190);
    let red = Color32::from_rgb(210, 45, 45);

    painter.add(Shape::line(
        arc(center, radius, 0.0, 1.0),
        Stroke::new(radius * 0.015, Color32::from_gray(90)),
    ));
    painter.add(Shape::line(
        arc(center, radius, redline, 1.0),
        Stroke::new(radius * 0.05, red),
    ));

    // One tick every 250 rev/min; every fourth is a major tick with a number.
    let steps = (full / 250.0).round() as usize;
    for step in 0..=steps {
        let fraction = dial_fraction(step as f64 * 250.0, full);
        let major = step % 4 == 0;
        let inner = if major { 0.82 } else { 0.9 };
        painter.line_segment(
            [
                point(center, radius * inner, fraction),
                point(center, radius, fraction),
            ],
            Stroke::new(radius * if major { 0.025 } else { 0.012 }, ink),
        );
        if major {
            painter.text(
                point(center, radius * 0.68, fraction),
                Align2::CENTER_CENTER,
                (step / 4).to_string(),
                FontId::monospace(radius * 0.13),
                ink,
            );
        }
    }

    let needle = dial_fraction(telemetry.rpm, full);
    painter.line_segment(
        [center, point(center, radius * 0.92, needle)],
        Stroke::new(radius * 0.02, Color32::from_rgb(255, 140, 40)),
    );
    painter.circle_filled(center, radius * 0.05, ink);

    let lit = if telemetry.limiter {
        Color32::from_rgb(255, 190, 40)
    } else {
        Color32::from_gray(135)
    };
    painter.text(
        center + Vec2::new(0.0, -radius * 0.35),
        Align2::CENTER_CENTER,
        "LIMITER",
        FontId::monospace(radius * 0.12),
        lit,
    );
    painter.text(
        center + Vec2::new(0.0, radius * 0.35),
        Align2::CENTER_CENTER,
        format!("{:.0}", telemetry.rpm),
        FontId::monospace(radius * 0.3),
        Color32::WHITE,
    );
    if telemetry.stalled {
        painter.text(
            center + Vec2::new(0.0, radius * 0.6),
            Align2::CENTER_CENTER,
            "STALLED: press E",
            FontId::monospace(radius * 0.12),
            red,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_scale_ends_at_the_first_thousand_above_redline() {
        assert_eq!(full_scale(7000.0), 8000.0);
        assert_eq!(full_scale(7500.0), 8000.0);
    }

    #[test]
    fn the_dial_runs_from_zero_at_the_first_stop_to_full_scale() {
        let full = full_scale(7000.0);
        assert_eq!(dial_fraction(0.0, full), 0.0);
        assert_eq!(dial_fraction(full, full), 1.0);
        assert!((dial_fraction(7000.0, full) - 0.875).abs() < 1e-12);
    }

    #[test]
    fn the_needle_is_clamped_to_the_scale() {
        let full = full_scale(7000.0);
        assert_eq!(dial_fraction(-500.0, full), 0.0);
        assert_eq!(dial_fraction(9000.0, full), 1.0);
        assert_eq!(dial_fraction(f64::NAN, full), 0.0);
    }
}
