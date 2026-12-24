//! The bench's control panels in the right column, and the keys that drive them.
//!
//! Every button sends the command its key sends, so the window and the terminal
//! dashboard stay in step. Each button's hover text names its key.

use eframe::egui::{Button, Color32, RichText, Ui, Vec2};
use rust_engine_sim::bench::DynoMode;
use rust_engine_sim::physics::control::{CylinderHealth, LimiterCut, LimiterMode};
use rust_engine_sim::ui::telemetry::{Command, Telemetry};

use crate::bench::row;

/// Cylinder button fill when the cylinder is healthy.
const LIT: Color32 = Color32::from_rgb(60, 140, 90);
/// Cylinder button fill when the cylinder is failed.
const DIM_RED: Color32 = Color32::from_rgb(120, 45, 45);

/// The dyno section: the two modes, the held speed and the absorber torque.
pub fn dyno(ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
    ui.label(RichText::new("Dyno").strong());
    let pulling = matches!(telemetry.dyno_mode, DynoMode::SweepPull { .. });
    if ui
        .add(Button::new("Power pull").selected(pulling))
        .on_hover_text("Key P")
        .clicked()
    {
        commands.push(Command::TriggerDynoPull);
    }
    let held = match telemetry.dyno_mode {
        DynoMode::RpmHold { target_rpm } => Some(target_rpm),
        _ => None,
    };
    if ui
        .add(Button::new("Hold speed").selected(held.is_some()))
        .on_hover_text("Key H")
        .clicked()
    {
        commands.push(Command::ToggleRpmHold);
    }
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
    row(
        ui,
        "spark trim",
        format!("{:+.1}", telemetry.spark_trim),
        "deg",
    );
    ui.horizontal(|ui| {
        if ui.button("-").on_hover_text("Key K").clicked() {
            commands.push(Command::TrimSpark(-1.0));
        }
        if ui.button("+").on_hover_text("Key J").clicked() {
            commands.push(Command::TrimSpark(1.0));
        }
    });
    row(ui, "mixture trim", format!("{:+.2}", telemetry.afr_trim), "");
    ui.horizontal(|ui| {
        if ui.button("-").on_hover_text("Key I").clicked() {
            commands.push(Command::TrimAfr(-0.2));
        }
        if ui.button("+").on_hover_text("Key U").clicked() {
            commands.push(Command::TrimAfr(0.2));
        }
        if ui.button("Reset").on_hover_text("Key R").clicked() {
            commands.push(Command::ResetTrims);
        }
    });
    let mode = limiter_mode_label(telemetry.limiter_mode);
    if ui
        .add(Button::new(format!("limiter: {mode}")))
        .on_hover_text("Key L")
        .clicked()
    {
        commands.push(Command::CycleLimiterMode);
    }
    let cut = limiter_cut_label(telemetry.limiter_cut);
    if ui
        .add(Button::new(format!("cut: {cut}")))
        .on_hover_text("Key C")
        .clicked()
    {
        commands.push(Command::CycleLimiterCut);
    }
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

/// The cylinder section: one numbered switch per cylinder, lit when healthy.
pub fn cylinders(ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
    ui.label(RichText::new("Cylinders").strong());
    ui.horizontal_wrapped(|ui| {
        for (index, health) in telemetry.cylinder_health.iter().enumerate() {
            let healthy = is_healthy(*health);
            let fill = if healthy { LIT } else { DIM_RED };
            let button = Button::new(RichText::new((index + 1).to_string()).small())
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

/// Whether a cylinder has both its spark and its fuel.
pub fn is_healthy(health: CylinderHealth) -> bool {
    health.spark_ok && health.fuel_ok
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
    fn a_cylinder_is_healthy_only_with_spark_and_fuel() {
        assert!(is_healthy(CylinderHealth::healthy()));
        assert!(!is_healthy(CylinderHealth::dead_plug()));
        assert!(!is_healthy(CylinderHealth::dead_injector()));
        assert!(!is_healthy(CylinderHealth::dead()));
    }
}
