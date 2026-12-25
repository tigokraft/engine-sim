//! The bench's control panels in the right column, and the keys that drive them.
//!
//! Every button sends the command its key sends, so the window and the terminal
//! dashboard stay in step. Each button's hover text names its key.

use eframe::egui::{self, Align, Button, Color32, Key, Layout, RichText, Ui, Vec2};
use rust_engine_sim::bench::DynoMode;
use rust_engine_sim::physics::control::{CylinderHealth, LimiterCut, LimiterMode};
use rust_engine_sim::ui::telemetry::{Command, Telemetry};

use crate::bench::row;

/// Keys that send a command when pressed, and the command each sends.
///
/// Held-pedal keys and the engine step keys `[` and `]` are not here: the pedal
/// is a level, not a press, and the engine step wraps around the catalogue.
pub const KEYS: [(Key, Command); 16] = [
    (Key::E, Command::StartEngine),
    (Key::Space, Command::ToggleCut),
    (Key::M, Command::ToggleMute),
    (Key::G, Command::ToggleExhaust),
    (Key::P, Command::TriggerDynoPull),
    (Key::H, Command::ToggleRpmHold),
    (Key::Plus, Command::AdjustHeldRpm(100.0)),
    (Key::Equals, Command::AdjustHeldRpm(100.0)),
    (Key::Minus, Command::AdjustHeldRpm(-100.0)),
    (Key::J, Command::TrimSpark(1.0)),
    (Key::K, Command::TrimSpark(-1.0)),
    (Key::U, Command::TrimAfr(0.2)),
    (Key::I, Command::TrimAfr(-0.2)),
    (Key::R, Command::ResetTrims),
    (Key::L, Command::CycleLimiterMode),
    (Key::C, Command::CycleLimiterCut),
];

/// Cylinder button fill when the cylinder is healthy.
const LIT: Color32 = Color32::from_rgb(60, 140, 90);
/// Cylinder button fill when the cylinder is failed.
const DIM_RED: Color32 = Color32::from_rgb(120, 45, 45);

/// The commands whose keys were pressed this frame.
pub fn pressed(input: &egui::InputState) -> Vec<Command> {
    KEYS.iter()
        .filter(|(key, _)| input.key_pressed(*key))
        .map(|(_, command)| command.clone())
        .collect()
}

/// The index `delta` places from `current` in a list of `count`, wrapping at both ends.
///
/// `None` for an empty list, so there is nothing to step to.
pub fn step_index(current: usize, delta: isize, count: usize) -> Option<usize> {
    if count == 0 {
        return None;
    }
    let count = count as isize;
    let next = (current as isize + delta).rem_euclid(count);
    usize::try_from(next).ok()
}

/// The limiter strategy as the button shows it.
pub fn limiter_mode_label(mode: LimiterMode) -> &'static str {
    match mode {
        LimiterMode::HardCut => "hard cut",
        LimiterMode::SoftCut => "soft cut",
        LimiterMode::RotatingStutter => "rotating",
    }
}

/// The limiter cut mechanism as the button shows it.
pub fn limiter_cut_label(cut: LimiterCut) -> &'static str {
    match cut {
        LimiterCut::Spark => "spark",
        LimiterCut::Fuel => "fuel",
        LimiterCut::None => "none",
    }
}

/// Whether a cylinder has both its spark and its fuel.
pub fn is_healthy(health: CylinderHealth) -> bool {
    health.spark_ok && health.fuel_ok
}

/// The dyno section: the two modes, the held speed and the absorber torque.
pub fn dyno(ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
    ui.label(RichText::new("Dyno").strong());
    let pulling = matches!(telemetry.dyno_mode, DynoMode::SweepPull { .. });
    let held = match telemetry.dyno_mode {
        DynoMode::RpmHold { target_rpm } => Some(target_rpm),
        _ => None,
    };
    ui.horizontal(|ui| {
        if ui
            .add(Button::new("Power pull").selected(pulling))
            .on_hover_text("Key P")
            .clicked()
        {
            commands.push(Command::TriggerDynoPull);
        }
        if ui
            .add(Button::new("Hold speed").selected(held.is_some()))
            .on_hover_text("Key H")
            .clicked()
        {
            commands.push(Command::ToggleRpmHold);
        }
    });
    if let Some(target) = held {
        ui.horizontal(|ui| {
            ui.monospace(format!("{target:.0} rpm"));
            if ui.button("-100").on_hover_text("Key -").clicked() {
                commands.push(Command::AdjustHeldRpm(-100.0));
            }
            if ui.button("+100").on_hover_text("Key +").clicked() {
                commands.push(Command::AdjustHeldRpm(100.0));
            }
        });
    }
    row(
        ui,
        "absorber torque",
        format!("{:.1}", telemetry.dyno_absorber_torque),
        "N m",
    );
}

/// The tuning section: spark and mixture trims, the reset, and the limiter.
pub fn tuning(ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
    ui.label(RichText::new("Tuning").strong());
    trim_row(
        ui,
        "spark trim",
        format!("{:+.1} deg", telemetry.spark_trim),
        ("-", Command::TrimSpark(-1.0), "Key K"),
        ("+", Command::TrimSpark(1.0), "Key J"),
        commands,
    );
    trim_row(
        ui,
        "mixture trim",
        format!("{:+.2}", telemetry.afr_trim),
        ("-", Command::TrimAfr(-0.2), "Key I"),
        ("+", Command::TrimAfr(0.2), "Key U"),
        commands,
    );
    if ui.button("Reset trims").on_hover_text("Key R").clicked() {
        commands.push(Command::ResetTrims);
    }
    let mode = limiter_mode_label(telemetry.limiter_mode);
    let cut = limiter_cut_label(telemetry.limiter_cut);
    ui.horizontal(|ui| {
        if ui
            .add(Button::new(format!("limiter: {mode}")))
            .on_hover_text("Key L")
            .clicked()
        {
            commands.push(Command::CycleLimiterMode);
        }
        if ui
            .add(Button::new(format!("cut: {cut}")))
            .on_hover_text("Key C")
            .clicked()
        {
            commands.push(Command::CycleLimiterCut);
        }
    });
}

/// A trim on one row: its label on the left, then "-", the value with its unit,
/// and "+" on the right. Each button is `(text, command, key hint)`.
fn trim_row(
    ui: &mut Ui,
    label: &str,
    value: String,
    minus: (&str, Command, &str),
    plus: (&str, Command, &str),
    commands: &mut Vec<Command>,
) {
    ui.horizontal(|ui| {
        ui.label(label);
        // Right to left, so the items are added in reverse of how they read.
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if ui.button(plus.0).on_hover_text(plus.2).clicked() {
                commands.push(plus.1);
            }
            ui.monospace(value);
            if ui.button(minus.0).on_hover_text(minus.2).clicked() {
                commands.push(minus.1);
            }
        });
    });
}

/// The cylinder section: one numbered switch per cylinder, lit when healthy.
pub fn cylinders(ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
    ui.label(RichText::new("Cylinders").strong());
    ui.horizontal_wrapped(|ui| {
        for (index, health) in telemetry.cylinder_health.iter().enumerate() {
            let healthy = is_healthy(*health);
            let fill = if healthy { LIT } else { DIM_RED };
            let button = Button::new(RichText::new((index + 1).to_string()))
                .fill(fill)
                .min_size(Vec2::splat(22.0));
            let state = if healthy { "healthy" } else { "failed" };
            if ui
                .add(button)
                .on_hover_text(format!("cylinder {}: {state}", index + 1))
                .clicked()
            {
                commands.push(Command::ToggleCylinder(index));
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn limiter_labels_name_every_variant() {
        assert_eq!(limiter_mode_label(LimiterMode::HardCut), "hard cut");
        assert_eq!(limiter_mode_label(LimiterMode::SoftCut), "soft cut");
        assert_eq!(limiter_mode_label(LimiterMode::RotatingStutter), "rotating");
        assert_eq!(limiter_cut_label(LimiterCut::Spark), "spark");
        assert_eq!(limiter_cut_label(LimiterCut::Fuel), "fuel");
        assert_eq!(limiter_cut_label(LimiterCut::None), "none");
    }

    #[test]
    fn stepping_wraps_at_both_ends() {
        assert_eq!(step_index(0, -1, 5), Some(4));
        assert_eq!(step_index(4, 1, 5), Some(0));
        assert_eq!(step_index(2, 1, 5), Some(3));
        assert_eq!(step_index(2, -1, 5), Some(1));
        assert_eq!(step_index(0, 1, 1), Some(0));
    }

    #[test]
    fn stepping_an_empty_list_goes_nowhere() {
        assert_eq!(step_index(0, 1, 0), None);
        assert_eq!(step_index(0, -1, 0), None);
    }

    #[test]
    fn a_cylinder_is_healthy_only_with_spark_and_fuel() {
        assert!(is_healthy(CylinderHealth::healthy()));
        assert!(!is_healthy(CylinderHealth::dead_plug()));
        assert!(!is_healthy(CylinderHealth::dead_injector()));
        assert!(!is_healthy(CylinderHealth::dead()));
    }
}
