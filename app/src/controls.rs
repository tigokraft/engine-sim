//! The bench's control panels in the right column, and the keys that drive them.
//!
//! Every button sends the command its key sends, so the window and the terminal
//! dashboard stay in step. Each button's hover text names its key.

use eframe::egui::{Button, RichText, Ui};
use rust_engine_sim::bench::DynoMode;
use rust_engine_sim::ui::telemetry::{Command, Telemetry};

use crate::bench::row;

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
