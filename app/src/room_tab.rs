//! The Room tab: where the running engine is heard from.

mod view;

use eframe::egui::{Sense, Ui};
use rust_engine_sim::ui::telemetry::Heard;

use view::{Plane, View};

/// What the tab keeps between frames.
#[derive(Default)]
pub struct RoomTab {
    /// Why the last place asked for was refused.
    refused: Option<String>,
    /// The view shown.
    plane: Plane,
}

impl RoomTab {
    /// Takes the reason the simulation refused a place.
    pub fn refused(&mut self, reason: String) {
        self.refused = Some(reason);
    }

    /// Draws the tab.
    // piece: P2
    pub fn show(&mut self, ui: &mut Ui, heard: Option<&Heard>) {
        if let Some(reason) = &self.refused {
            ui.colored_label(ui.visuals().error_fg_color, reason);
        }
        let Some(heard) = heard else {
            return;
        };
        let [x, y, z] = heard.point;
        ui.label(format!("Listening at {x:.2}, {y:.2}, {z:.2} m"));
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.plane, Plane::Top, "Top");
            ui.selectable_value(&mut self.plane, Plane::Side, "Side");
        });
        let (rect, _) = ui.allocate_exact_size(ui.available_size(), Sense::hover());
        let view = View::fit(self.plane, rect, heard, heard.point);
        view::paint(ui, rect, &view, heard, heard.point);
    }
}
