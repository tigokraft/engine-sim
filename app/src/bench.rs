//! The test bench window: engine picker and buttons, rev counter, pedal and readouts.

use std::time::Duration;

use eframe::egui::{self, Align, Key, Layout, RichText};
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::physics::vehicle::Gear;
use rust_engine_sim::session::Session;
use rust_engine_sim::ui::telemetry::{Command, SimEvent, Telemetry};

use crate::{tach, throttle};

/// Redraw interval, so the engine is read about 30 times a second.
const FRAME: Duration = Duration::from_millis(33);

/// The window. Owns the running session; closing the window stops it.
pub struct Bench {
    session: Session,
    presets: Vec<&'static str>,
    telemetry: Telemetry,
    audio_status: String,
    /// Pedal position this window is driving, 0..=1.
    pedal: f64,
    /// Last pedal position sent to the engine.
    sent: f64,
    hold: bool,
}

impl Bench {
    pub fn new(session: Session) -> Self {
        let presets = EnginePreset::catalogue()
            .iter()
            .map(|preset| preset.name)
            .collect();
        Self {
            session,
            presets,
            telemetry: Telemetry::default(),
            audio_status: "audio: starting".to_string(),
            pedal: 0.0,
            sent: 0.0,
            hold: false,
        }
    }

    fn send(&self, command: Command) {
        // Fails only once the simulation thread has gone, which is at shutdown.
        let _ = self.session.commands().send(command);
    }

    fn drain_events(&mut self) {
        while let Ok(event) = self.session.events().try_recv() {
            self.audio_status = match event {
                SimEvent::AudioReady { .. } => "audio: on".to_string(),
                SimEvent::AudioFailed(reason) => format!("audio: off ({reason})"),
                SimEvent::Stopped => "audio: stopped".to_string(),
            };
        }
    }

    fn send_pedal(&mut self) {
        if self.pedal != self.sent {
            self.send(Command::SetThrottle(self.pedal));
            self.sent = self.pedal;
        }
    }
}

impl eframe::App for Bench {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.drain_events();
        self.session.read_telemetry(&mut self.telemetry);
        let dt = f64::from(ui.input(|i| i.stable_dt)).min(0.1);
        let (pedal_key, start, cut, mute, exhaust, pull) = ui.input(|i| {
            (
                i.key_down(Key::W) || i.key_down(Key::ArrowUp),
                i.key_pressed(Key::E),
                i.key_pressed(Key::Space),
                i.key_pressed(Key::M),
                i.key_pressed(Key::G),
                i.key_pressed(Key::P),
            )
        });
        if pedal_key || !self.hold {
            self.pedal = throttle::ramp(self.pedal, dt, pedal_key);
        }

        let mut commands = Vec::new();
        if start {
            commands.push(Command::StartEngine);
        }
        if cut {
            commands.push(Command::ToggleCut);
        }
        if mute {
            commands.push(Command::ToggleMute);
        }
        if exhaust {
            commands.push(Command::ToggleExhaust);
        }
        if pull {
            commands.push(Command::TriggerDynoPull);
        }

        let telemetry = &self.telemetry;
        let presets = &self.presets;
        let audio_status = &self.audio_status;
        egui::Panel::top("top").show(ui, |ui| {
            ui.horizontal(|ui| {
                let mut chosen = telemetry.preset;
                egui::ComboBox::from_id_salt("engine")
                    .selected_text(telemetry.preset_name.as_str())
                    .show_ui(ui, |ui| {
                        for (index, name) in presets.iter().enumerate() {
                            ui.selectable_value(&mut chosen, index, *name);
                        }
                    });
                if chosen != telemetry.preset {
                    commands.push(Command::SelectPreset(chosen));
                }
                ui.small(telemetry.preset_note.as_str());
                if ui.button("Start").clicked() {
                    commands.push(Command::StartEngine);
                }
                let cut_button = egui::Button::new("Cut ignition").selected(telemetry.manual_cut);
                if ui.add(cut_button).clicked() {
                    commands.push(Command::ToggleCut);
                }
                let mute_button = egui::Button::new("Mute").selected(telemetry.muted);
                if ui.add(mute_button).clicked() {
                    commands.push(Command::ToggleMute);
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(audio_status.as_str());
                });
            });
        });

        let mut set = None;
        let pedal = self.pedal;
        let hold = &mut self.hold;
        egui::Panel::left("throttle")
            .exact_size(110.0)
            .show(ui, |ui| {
                set = throttle::show(ui, pedal, telemetry.throttle, hold);
            });
        egui::Panel::right("readouts")
            .exact_size(280.0)
            .show(ui, |ui| readouts(ui, telemetry));
        egui::CentralPanel::default().show(ui, |ui| tach::show(ui, telemetry));

        if let Some(position) = set {
            self.pedal = position;
        }
        self.send_pedal();
        for command in commands {
            self.send(command);
        }
        ui.ctx().request_repaint_after(FRAME);
    }
}

/// The column of numbers on the right, label left and value with unit right.
fn readouts(ui: &mut egui::Ui, telemetry: &Telemetry) {
    row(ui, "torque", format!("{:.1}", telemetry.torque), "N m");
    row(ui, "power", format!("{:.1}", telemetry.power_kw), "kW");
    row(
        ui,
        "manifold pressure",
        format!("{:.1}", telemetry.map_pa / 1000.0),
        "kPa",
    );
    row(
        ui,
        "load",
        format!("{:.0}", telemetry.load_fraction * 100.0),
        "%",
    );
    row(
        ui,
        "exhaust temperature",
        format!("{:.0}", telemetry.exhaust_k - 273.15),
        "deg C",
    );
    row(
        ui,
        "coolant",
        format!("{:.1}", telemetry.coolant_c()),
        "deg C",
    );
    row(ui, "oil", format!("{:.1}", telemetry.oil_c()), "deg C");
    row(
        ui,
        "oil pressure",
        format!("{:.2}", telemetry.oil_pressure_bar),
        "bar",
    );
    row(
        ui,
        "spark advance",
        format!("{:.1}", telemetry.spark_advance_deg),
        "deg",
    );
    row(
        ui,
        "air/fuel ratio",
        format!("{:.2}", telemetry.actual_afr),
        "",
    );
    row(ui, "gear", gear_text(telemetry.gear), "");
    if telemetry.turbo_fitted {
        let boost_bar = telemetry.manifold_gauge_pa() / 100_000.0;
        row(ui, "boost", format!("{boost_bar:.2}"), "bar");
    }
}

fn row(ui: &mut egui::Ui, label: &str, value: String, unit: &str) {
    ui.horizontal(|ui| {
        ui.label(label);
        // Right to left: the unit goes in first so it sits at the far edge.
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.monospace(RichText::new(unit));
            ui.monospace(value);
        });
    });
}

fn gear_text(gear: Gear) -> String {
    match gear {
        Gear::Neutral => "N".to_string(),
        Gear::Engaged(number) => number.to_string(),
    }
}
