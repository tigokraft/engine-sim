//! The Room tab: where the running engine is heard from.

mod view;

use eframe::egui::{CursorIcon, Id, Sense, Ui};
use rust_engine_sim::audio::listening::ListeningPosition;
use rust_engine_sim::ui::telemetry::{Command, Heard, Telemetry};

use view::{Drag, Plane, View};

/// The name of the picture, under which egui keeps its response.
const CANVAS: &str = "room view";

/// The surroundings and the engine a place was chosen in.
type Scene = (String, String);

/// What the tab keeps between frames.
#[derive(Default)]
pub struct RoomTab {
    /// Why the last place asked for was refused.
    refused: Option<String>,
    /// The view shown.
    plane: Plane,
    /// The drag under way, and where it has the listener.
    drag: Option<(Drag, [f32; 3], Scene)>,
    /// A place asked for and not yet heard from.
    pending: Option<([f32; 3], Scene)>,
}

fn scene(telemetry: &Telemetry) -> Scene {
    (
        telemetry.acoustic_environment.clone(),
        telemetry.preset_name.clone(),
    )
}

impl RoomTab {
    /// Takes the reason the simulation refused a place.
    pub fn refused(&mut self, reason: String) {
        self.refused = Some(reason);
        self.pending = None;
    }

    /// Drops what `telemetry` has overtaken: a place that is now heard, and
    /// anything chosen in surroundings or an engine that are gone.
    pub fn observe(&mut self, telemetry: &Telemetry) {
        let now = scene(telemetry);
        if self.drag.as_ref().is_some_and(|(_, _, then)| *then != now) {
            self.drag = None;
        }
        let heard = telemetry.heard.as_ref().map(|heard| heard.position);
        if self.pending.as_ref().is_some_and(|(point, then)| {
            *then != now || heard == Some(ListeningPosition::Custom(*point))
        }) {
            self.pending = None;
        }
    }

    /// Where the listener is drawn.
    fn point(&self, heard: &Heard) -> [f32; 3] {
        match (&self.drag, &self.pending) {
            (Some((_, point, _)), _) => *point,
            (None, Some((point, _))) => *point,
            (None, None) => heard.point,
        }
    }

    /// Asks to listen from `point`.
    fn ask(&mut self, point: [f32; 3], telemetry: &Telemetry, commands: &mut Vec<Command>) {
        self.refused = None;
        self.pending = Some((point, scene(telemetry)));
        let position = ListeningPosition::Custom(point);
        commands.push(Command::SetListeningPosition(Some(position)));
    }

    /// Draws the tab.
    pub fn show(&mut self, ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
        self.observe(telemetry);
        if let Some(reason) = &self.refused {
            ui.colored_label(ui.visuals().error_fg_color, reason);
        }
        let Some(heard) = telemetry.heard.as_ref() else {
            return;
        };
        let [x, y, z] = self.point(heard);
        ui.label(format!("Listening at {x:.2}, {y:.2}, {z:.2} m"));
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.plane, Plane::Top, "Top");
            ui.selectable_value(&mut self.plane, Plane::Side, "Side");
        });
        self.picture(ui, heard, telemetry, commands);
    }

    /// The view, in which the listener is dragged.
    fn picture(
        &mut self,
        ui: &mut Ui,
        heard: &Heard,
        telemetry: &Telemetry,
        commands: &mut Vec<Command>,
    ) {
        let (rect, _) = ui.allocate_exact_size(ui.available_size(), Sense::hover());
        let response = ui.interact(rect, Id::new(CANVAS), Sense::drag());
        let shown = self.point(heard);
        let view = match &self.drag {
            Some((drag, _, _)) => drag.view,
            None => View::fit(self.plane, rect, heard, shown),
        };
        let marker = view.to_screen(shown);
        let near = |at: eframe::egui::Pos2| at.distance(marker) <= view::GRAB;
        if response.drag_started() {
            if let Some(press) = ui.input(|i| i.pointer.press_origin()).filter(|&p| near(p)) {
                let drag = Drag::new(view, shown, press);
                self.drag = Some((drag, shown, scene(telemetry)));
            }
        }
        if let Some((drag, point, _)) = &mut self.drag {
            if let Some(pointer) = response.interact_pointer_pos() {
                let snapped = !ui.input(|i| i.modifiers.alt);
                *point = drag.at(pointer, snapped, heard.room);
            }
        }
        if !response.dragged() {
            if let Some((drag, point, _)) = self.drag.take() {
                if response.drag_stopped() && point != drag.from {
                    self.ask(point, telemetry, commands);
                }
            }
        }
        if self.drag.is_some() {
            ui.ctx().set_cursor_icon(CursorIcon::Grabbing);
        } else if response.hover_pos().is_some_and(near) {
            ui.ctx().set_cursor_icon(CursorIcon::Grab);
        }
        view::paint(ui, rect, &view, heard, self.point(heard));
    }
}

#[cfg(test)]
mod tests;
