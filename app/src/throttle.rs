//! The pedal: the keyboard ramp and the vertical throttle bar.

use eframe::egui::{self, Color32, Pos2, Rect, Sense, Stroke, StrokeKind, Vec2};

/// Keyboard rise of the pedal [1/s]: 200 % a second.
pub const RISE_PER_S: f64 = 2.0;
/// Keyboard return of the pedal [1/s]: 400 % a second.
pub const FALL_PER_S: f64 = 4.0;

/// Moves the pedal for `dt` seconds: up while `pressed`, back to zero otherwise.
pub fn ramp(pedal: f64, dt: f64, pressed: bool) -> f64 {
    if pressed {
        (pedal + RISE_PER_S * dt).min(1.0)
    } else {
        (pedal - FALL_PER_S * dt).max(0.0)
    }
}

/// Draws the bar with the `hold` checkbox under it.
///
/// Returns the position the mouse set this frame, if it moved the pedal.
pub fn show(ui: &mut egui::Ui, pedal: f64, fill: f64, hold: &mut bool) -> Option<f64> {
    let mut set = None;
    ui.vertical_centered(|ui| {
        let height = (ui.available_height() - 30.0).max(60.0);
        let (rect, response) =
            ui.allocate_exact_size(Vec2::new(56.0, height), Sense::click_and_drag());
        if response.dragged() {
            if let Some(pointer) = response.interact_pointer_pos() {
                let position = ((rect.bottom() - pointer.y) / rect.height()).clamp(0.0, 1.0);
                set = Some(f64::from(position));
            }
        }
        if response.drag_stopped() && !*hold {
            set = Some(0.0);
        }

        let level = |fraction: f64| rect.bottom() - rect.height() * fraction as f32;
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 4.0, Color32::from_gray(25));
        let filled = Rect::from_min_max(Pos2::new(rect.left(), level(fill)), rect.right_bottom());
        painter.rect_filled(filled, 4.0, Color32::from_rgb(60, 160, 90));
        let target = Rect::from_min_max(Pos2::new(rect.left(), level(pedal)), rect.right_bottom());
        painter.rect_stroke(
            target,
            0.0,
            Stroke::new(2.0, Color32::WHITE),
            StrokeKind::Inside,
        );
        painter.rect_stroke(
            rect,
            4.0,
            Stroke::new(1.0, Color32::GRAY),
            StrokeKind::Inside,
        );
        ui.checkbox(hold, "hold");
    });
    set
}

#[cfg(test)]
mod tests {
    use super::*;

    const STEP: f64 = 0.001;

    #[test]
    fn holding_the_key_reaches_full_pedal_in_half_a_second() {
        let (mut pedal, mut time) = (0.0, 0.0);
        while pedal < 1.0 {
            pedal = ramp(pedal, STEP, true);
            time += STEP;
            assert!(time < 1.0, "the pedal never reached full travel");
        }
        assert!((time - 0.5).abs() < 2.0 * STEP, "reached full in {time} s");
    }

    #[test]
    fn releasing_the_key_returns_the_pedal_to_zero_in_a_quarter_second() {
        let (mut pedal, mut time) = (1.0, 0.0);
        while pedal > 0.0 {
            pedal = ramp(pedal, STEP, false);
            time += STEP;
            assert!(time < 1.0, "the pedal never returned to zero");
        }
        assert!((time - 0.25).abs() < 2.0 * STEP, "returned in {time} s");
    }

    #[test]
    fn the_ramp_stays_inside_the_pedal_travel() {
        assert_eq!(ramp(1.0, 0.1, true), 1.0);
        assert_eq!(ramp(0.0, 0.1, false), 0.0);
    }
}
