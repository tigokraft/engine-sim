//! The Room tab: where the running engine is heard from.

mod view;

use eframe::egui::{Button, Color32, CursorIcon, Grid, Id, Key, Pos2, Sense, TextEdit, Ui, Vec2};
use rust_engine_sim::audio::listening::ListeningPosition;
use rust_engine_sim::audio::propagation::Listener;
use rust_engine_sim::ui::telemetry::{Command, Heard, Telemetry};

use view::{Drag, Plane, View};

/// The name of the picture, under which egui keeps its response.
const CANVAS: &str = "room view";
/// Closest either ear may be put to a pipe's or the intake's mouth [m]. Closer
/// than this the sound is many times louder than anywhere else.
const MOUTH_CLEARANCE: f32 = 0.5;
/// Height of the key to the picture under it [pt].
const KEY_HEIGHT: f32 = 22.0;

/// The places with a name, outside a car and inside one.
const OUTSIDE: [(&str, Option<ListeningPosition>); 6] = [
    ("Automatic", None),
    ("Beside", Some(ListeningPosition::Beside)),
    ("Tailpipe", Some(ListeningPosition::Tailpipe)),
    ("Chase", Some(ListeningPosition::Chase)),
    ("Trackside", Some(ListeningPosition::Trackside)),
    ("Engine bay", Some(ListeningPosition::EngineBay)),
];
const INSIDE: [(&str, Option<ListeningPosition>); 2] = [
    ("Automatic", None),
    ("Driver", Some(ListeningPosition::Driver)),
];

/// The surroundings and the engine a place was chosen in.
type Scene = (String, String);

/// What a place is called on its button.
fn name_of(position: ListeningPosition) -> &'static str {
    let mut names = OUTSIDE.iter().chain(&INSIDE);
    names
        .find(|(_, named)| *named == Some(position))
        .map_or("another place", |&(name, _)| name)
}

/// One typed coordinate.
#[derive(Default)]
struct Field {
    text: String,
    /// What the field showed before anything was typed into it.
    shown: String,
    typing: bool,
}

impl Field {
    /// The number typed over what the field showed, if it is one.
    fn typed(&self) -> Option<f32> {
        if self.text == self.shown {
            return None;
        }
        let value = self.text.trim().replace(',', ".").parse::<f32>().ok()?;
        value.is_finite().then_some(value)
    }
}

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
    /// Whether the last place was not asked for, being too near a mouth.
    too_close: bool,
    /// The place and the scene heard when last looked.
    heard: Option<(ListeningPosition, Scene)>,
    /// The place last asked for here; `None` for the room's own, or for none.
    asked: Option<ListeningPosition>,
    /// Places sent and neither heard nor refused yet, oldest first, which is
    /// the order they are answered in.
    awaiting: Vec<ListeningPosition>,
    /// The last place asked for here that was heard: what the simulation goes
    /// back to wherever it fits.
    accepted: Option<ListeningPosition>,
    /// X, Y and Z as typed.
    fields: [Field; 3],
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
        if !self.awaiting.is_empty() {
            self.awaiting.remove(0);
        }
        self.refused = Some(reason);
        self.pending = None;
    }

    /// Why the simulation refused the last place, while that still holds.
    pub fn refusal(&self) -> Option<&str> {
        self.refused.as_deref()
    }

    /// Drops what `telemetry` has overtaken: a place that is now heard, and
    /// anything chosen in surroundings or an engine that are gone.
    pub fn observe(&mut self, telemetry: &Telemetry) {
        let now = scene(telemetry);
        if self.drag.as_ref().is_some_and(|(_, _, then)| *then != now) {
            self.drag = None;
        }
        let position = telemetry.heard.as_ref().map(|heard| heard.position);
        if self.pending.as_ref().is_some_and(|(point, then)| {
            *then != now || position == Some(ListeningPosition::Custom(*point))
        }) {
            self.pending = None;
        }
        let Some(position) = position else {
            return;
        };
        if let Some(at) = self.awaiting.iter().position(|&sent| sent == position) {
            self.accepted = Some(position);
            self.awaiting.drain(..=at);
        }
        if let Some((before, then)) = &self.heard {
            // An earlier place arriving says nothing about one asked for since.
            let answered = self.asked.is_none_or(|asked| asked == position);
            if *then != now || (*before != position && answered) {
                self.refused = None;
                self.too_close = false;
            }
        }
        self.heard = Some((position, now));
    }

    /// Where the listener is drawn.
    fn point(&self, heard: &Heard) -> [f32; 3] {
        match (&self.drag, &self.pending) {
            (Some((_, point, _)), _) => *point,
            (None, Some((point, _))) => *point,
            (None, None) => heard.point,
        }
    }

    /// Asks to listen from `point`, unless an ear would be too near a mouth.
    fn ask(&mut self, point: [f32; 3], telemetry: &Telemetry, commands: &mut Vec<Command>) {
        let (left, right) = Listener::new(point).ears();
        let near = |mouth: &[f32; 3]| {
            [left, right].into_iter().any(|ear| {
                let apart: f32 = (0..3).map(|i| (ear[i] - mouth[i]).powi(2)).sum();
                apart.sqrt() < MOUTH_CLEARANCE
            })
        };
        self.asked = Some(ListeningPosition::Custom(point));
        self.refused = None;
        self.pending = None;
        self.too_close = telemetry
            .heard
            .as_ref()
            .is_some_and(|heard| heard.mouths.iter().any(near));
        if !self.too_close {
            self.pending = Some((point, scene(telemetry)));
            let position = ListeningPosition::Custom(point);
            self.awaiting.push(position);
            commands.push(Command::SetListeningPosition(Some(position)));
        }
    }

    /// Asks for a place by its name, or with `None` for the room's own. No
    /// marker is held for it: the telemetry says where it is.
    fn choose(&mut self, position: Option<ListeningPosition>, commands: &mut Vec<Command>) {
        self.asked = position;
        self.refused = None;
        self.too_close = false;
        self.pending = None;
        match position {
            Some(place) => self.awaiting.push(place),
            None => {
                self.awaiting.clear();
                self.accepted = None;
            }
        }
        commands.push(Command::SetListeningPosition(position));
    }

    /// Draws the panel beside the picture.
    pub fn panel(&mut self, ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
        self.observe(telemetry);
        ui.heading("Where you listen from");
        let Some(heard) = telemetry.heard.as_ref() else {
            ui.label("No engine is running yet.");
            return;
        };
        ui.label("Drag the red dot in the picture, type a place or pick one.");
        ui.separator();
        ui.horizontal(|ui| {
            ui.label("View");
            ui.selectable_value(&mut self.plane, Plane::Top, "Top");
            ui.selectable_value(&mut self.plane, Plane::Side, "Side");
        });
        ui.separator();
        self.fields(ui, heard, telemetry, commands);
        ui.label("Metres from the middle of the car, and up from the road.");
        ui.separator();
        let held = self.pending.is_some() || self.drag.is_some();
        let choices: &[_] = if heard.cabin { &INSIDE } else { &OUTSIDE };
        ui.horizontal_wrapped(|ui| {
            for &(name, position) in choices {
                let selected = !held && position == Some(heard.position);
                let button = ui.add(Button::new(name).selected(selected));
                if button.clicked() {
                    self.choose(position, commands);
                }
            }
        });
        let inside = !heard.cabin && heard.car.is_some_and(|car| car.contains(self.point(heard)));
        // The room or the engine has no space for the user's place.
        let elsewhere = !self.too_close
            && self.refused.is_none()
            && self.accepted.is_some_and(|place| place != heard.position);
        if self.too_close || self.refused.is_some() || inside || elsewhere {
            ui.separator();
        }
        let warning = ui.visuals().warn_fg_color;
        let error = ui.visuals().error_fg_color;
        if self.too_close {
            let why = "Too close to a tailpipe or the intake. Stay 0.5\u{a0}m away.";
            ui.colored_label(error, why);
        }
        if let Some(reason) = &self.refused {
            ui.colored_label(error, reason);
        }
        if elsewhere {
            ui.label(format!(
                "Your place does not fit in {}. Listening from {} until it does.",
                telemetry.acoustic_environment,
                name_of(heard.position),
            ));
        }
        if inside {
            ui.colored_label(warning, "The car is not modelled from inside.");
        }
    }

    /// The three coordinates, each sent when its field is left.
    fn fields(
        &mut self,
        ui: &mut Ui,
        heard: &Heard,
        telemetry: &Telemetry,
        commands: &mut Vec<Command>,
    ) {
        let point = self.point(heard);
        let mut typed = None;
        Grid::new("room place").num_columns(3).show(ui, |ui| {
            for (axis, name) in ["X, right", "Y, front", "Z, up"].into_iter().enumerate() {
                let field = &mut self.fields[axis];
                if !field.typing {
                    field.text = format!("{:.2}", point[axis]);
                    field.shown.clone_from(&field.text);
                }
                let label = ui.label(name).id;
                let entry = TextEdit::singleline(&mut field.text)
                    .id(Id::new(("room field", axis)))
                    .desired_width(70.0);
                let response = ui.add(entry).labelled_by(label);
                ui.label("m");
                ui.end_row();
                field.typing = response.has_focus();
                let left = response.lost_focus() && !ui.input(|i| i.key_pressed(Key::Escape));
                if let Some(value) = field.typed().filter(|_| left) {
                    typed = Some((axis, value));
                }
            }
        });
        if let Some((axis, value)) = typed {
            self.ask_typed(axis, value, telemetry, commands);
        }
    }

    /// Asks for the place with one coordinate as typed.
    fn ask_typed(
        &mut self,
        axis: usize,
        value: f32,
        telemetry: &Telemetry,
        commands: &mut Vec<Command>,
    ) {
        if let Some(heard) = telemetry.heard.as_ref() {
            let mut point = self.point(heard);
            point[axis] = value;
            self.ask(point, telemetry, commands);
        }
    }

    /// Sends what is still being typed, for when the tab is left: its fields
    /// are not drawn again to see that they were.
    pub fn commit(&mut self, telemetry: &Telemetry, commands: &mut Vec<Command>) {
        for axis in 0..3 {
            let field = &mut self.fields[axis];
            if std::mem::take(&mut field.typing) {
                if let Some(value) = field.typed() {
                    self.ask_typed(axis, value, telemetry, commands);
                }
            }
        }
    }

    /// Draws the picture, with the key to it underneath.
    pub fn show(&mut self, ui: &mut Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
        self.observe(telemetry);
        let Some(heard) = telemetry.heard.as_ref() else {
            return;
        };
        self.picture(ui, heard, telemetry, commands);
        ui.horizontal(|ui| {
            key(ui, view::LISTENER, "you");
            key(ui, view::MOUTH, "tailpipes and intake");
            key(ui, view::BLOCK, "engine");
            if heard.room.is_some() {
                key(ui, view::WALL, "walls");
            }
            ui.weak("Hold Alt while dragging for fine steps.");
        });
    }

    /// The view, in which the listener is dragged.
    fn picture(
        &mut self,
        ui: &mut Ui,
        heard: &Heard,
        telemetry: &Telemetry,
        commands: &mut Vec<Command>,
    ) {
        let size = ui.available_size() - Vec2::new(0.0, KEY_HEIGHT);
        let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
        let response = ui.interact(rect, Id::new(CANVAS), Sense::drag());
        let shown = self.point(heard);
        let view = match &self.drag {
            Some((drag, _, _)) => drag.view,
            None => View::fit(self.plane, rect, heard, shown),
        };
        let marker = view.to_screen(shown);
        let near = |at: Pos2| at.distance(marker) <= view::GRAB;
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

/// One entry of the key to the picture.
fn key(ui: &mut Ui, color: Color32, name: &str) {
    let (dot, _) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
    ui.painter().circle_filled(dot.center(), 5.0, color);
    ui.label(name);
    ui.add_space(8.0);
}

#[cfg(test)]
mod tests;
