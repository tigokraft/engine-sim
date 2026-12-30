//! The Room tab: where the running engine is heard from.

use eframe::egui::Ui;
use rust_engine_sim::ui::telemetry::Heard;

/// What the tab keeps between frames.
#[derive(Default)]
pub struct RoomTab {
    /// Why the last place asked for was refused.
    refused: Option<String>,
}

impl RoomTab {
    /// Takes the reason the simulation refused a place.
    pub fn refused(&mut self, reason: String) {
        self.refused = Some(reason);
    }

    /// Draws the tab.
    // piece: P2
    pub fn show(&self, ui: &mut Ui, heard: Option<&Heard>) {
        if let Some(reason) = &self.refused {
            ui.colored_label(ui.visuals().error_fg_color, reason);
        }
        if let Some(heard) = heard {
            let [x, y, z] = heard.point;
            ui.label(format!("Listening at {x:.2}, {y:.2}, {z:.2} m"));
        }
    }
}
