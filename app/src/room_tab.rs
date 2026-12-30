//! The Room tab: where the running engine is heard from.

use eframe::egui::Ui;
use rust_engine_sim::ui::telemetry::Heard;

/// What the tab keeps between frames.
#[derive(Default)]
pub struct RoomTab {}

impl RoomTab {
    /// Draws the tab.
    // piece: P2
    pub fn show(&self, ui: &mut Ui, heard: Option<&Heard>) {
        if let Some(heard) = heard {
            let [x, y, z] = heard.point;
            ui.label(format!("Listening at {x:.2}, {y:.2}, {z:.2} m"));
        }
    }
}
