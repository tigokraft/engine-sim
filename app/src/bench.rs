//! The test bench window: engine picker and buttons, rev counter, pedal and readouts.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::Context;
use eframe::egui::{self, Align, ColorImage, Key, Layout, Pos2, Rect, RichText, UiBuilder, Vec2};
use engine_bench::live;
use rust_engine_sim::audio::listening::AcousticEnvironment;
use rust_engine_sim::audio::AudioScope;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::physics::vehicle::Gear;
use rust_engine_sim::session::Session;
use rust_engine_sim::ui::spectrum::SpectrumAnalyzer;
use rust_engine_sim::ui::telemetry::{AudioHealth, Command, SimEvent, Telemetry};

use crate::{controls, graphs, tach, throttle, Options};

/// Redraw interval, so the engine is read about 30 times a second.
const FRAME: Duration = Duration::from_millis(33);

/// A picture of the window requested on the command line.
struct Shot {
    path: PathBuf,
    after: Duration,
    started: Option<Instant>,
    requested: bool,
}

/// The window. Owns the running session; closing the window stops it.
pub struct Bench {
    session: Session,
    presets: Vec<&'static str>,
    environments: Vec<String>,
    telemetry: Telemetry,
    audio_status: String,
    /// The tap on the rendered sound, once a stream has opened.
    scope: Option<AudioScope>,
    /// Spectrum of the tapped sound.
    analyzer: SpectrumAnalyzer,
    /// Pedal position this window is driving, 0..=1.
    pedal: f64,
    /// Last pedal position sent to the engine.
    sent: f64,
    hold: bool,
    /// Whether the engine list was open at the end of the last frame. The keys
    /// stand down while it is, because the list owns the keyboard then.
    picker_open: bool,
    shot: Option<Shot>,
    /// Set when the picture could not be saved; read after the window closes.
    failure: Arc<Mutex<Option<String>>>,
}

impl Bench {
    pub fn new(session: Session, options: Options, failure: Arc<Mutex<Option<String>>>) -> Self {
        let presets = EnginePreset::catalogue()
            .iter()
            .map(|preset| preset.name)
            .collect();
        let environments = AcousticEnvironment::available();
        let after = Duration::from_secs_f64(options.after);
        let shot = options.screenshot.map(|path| Shot {
            path,
            after,
            started: None,
            requested: false,
        });
        // A pinned pedal for the picture: held, so the keyboard ramp leaves it alone.
        let pinned = options.throttle;
        Self {
            session,
            presets,
            environments,
            telemetry: Telemetry::default(),
            audio_status: "audio: starting".to_string(),
            scope: None,
            analyzer: SpectrumAnalyzer::default(),
            pedal: pinned.unwrap_or(0.0),
            sent: 0.0,
            hold: pinned.is_some(),
            picker_open: false,
            shot,
            failure,
        }
    }

    fn send(&self, command: Command) {
        // Fails only once the simulation thread has gone, which is at shutdown.
        let _ = self.session.commands().send(command);
    }

    fn drain_events(&mut self) {
        while let Ok(event) = self.session.events().try_recv() {
            self.audio_status = match event {
                SimEvent::AudioReady { scope, .. } => {
                    self.analyzer.set_sample_rate(scope.sample_rate() as f32);
                    self.analyzer.reset();
                    self.scope = Some(*scope);
                    "audio: on".to_string()
                }
                SimEvent::AudioFailed(reason) => {
                    self.scope = None;
                    self.analyzer.reset();
                    format!("audio: off ({reason})")
                }
                SimEvent::EngineFailed(reason) => format!("engine failed: {reason}"),
                SimEvent::Stopped => {
                    self.scope = None;
                    self.analyzer.reset();
                    "audio: stopped".to_string()
                }
            };
        }
    }

    /// Asks for the picture once its delay has passed, and saves it when it arrives.
    fn picture(&mut self, ui: &egui::Ui) {
        let Some(shot) = self.shot.as_mut() else {
            return;
        };
        let ctx = ui.ctx();
        let arrived = ui.input(|input| {
            input.events.iter().find_map(|event| match event {
                egui::Event::Screenshot { image, .. } => Some(Arc::clone(image)),
                _ => None,
            })
        });
        if let Some(image) = arrived {
            if let Err(error) = save(&image, &shot.path) {
                if let Ok(mut slot) = self.failure.lock() {
                    *slot = Some(format!("{error:#}"));
                }
            }
            self.shot = None;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        let started = *shot.started.get_or_insert_with(Instant::now);
        if !shot.requested && started.elapsed() >= shot.after {
            shot.requested = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::default()));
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
        self.picture(ui);
        let dt = f64::from(ui.input(|i| i.stable_dt)).min(0.1);
        self.analyzer.update(self.scope.as_mut(), dt as f32);
        let Keys {
            pedal: pedal_key,
            mut commands,
            step,
        } = keys(ui.ctx(), self.picker_open);
        if pedal_key || !self.hold {
            self.pedal = throttle::ramp(self.pedal, dt, pedal_key);
        }
        if step != 0 {
            if let Some(index) =
                controls::step_index(self.telemetry.preset, step, self.presets.len())
            {
                commands.push(Command::SelectPreset(index));
            }
        }
        let mut picker_now = false;

        let telemetry = &self.telemetry;
        let presets = &self.presets;
        let environments = &self.environments;
        let audio_status = &self.audio_status;
        egui::Panel::top("top").show(ui, |ui| {
            ui.horizontal(|ui| {
                let mut chosen = telemetry.preset;
                let picker = egui::ComboBox::from_id_salt("engine")
                    .width(200.0)
                    .selected_text(telemetry.preset_name.as_str())
                    .show_ui(ui, |ui| {
                        for (index, name) in presets.iter().enumerate() {
                            ui.selectable_value(&mut chosen, index, *name);
                        }
                    });
                picker_now = egui::ComboBox::is_open(ui.ctx(), picker.response.id);
                if chosen != telemetry.preset {
                    commands.push(Command::SelectPreset(chosen));
                }
                let mut chosen_env = telemetry.acoustic_environment.clone();
                let env_picker = egui::ComboBox::from_id_salt("environment")
                    .width(110.0)
                    .selected_text(telemetry.acoustic_environment.as_str())
                    .show_ui(ui, |ui| {
                        for name in environments {
                            ui.selectable_value(&mut chosen_env, name.clone(), name.as_str());
                        }
                    });
                picker_now |= egui::ComboBox::is_open(ui.ctx(), env_picker.response.id);
                if chosen_env != telemetry.acoustic_environment {
                    commands.push(Command::SelectAcousticEnvironment(chosen_env));
                }
                if ui.button("Start").on_hover_text("Key E").clicked() {
                    commands.push(Command::StartEngine);
                }
                let cut_button = egui::Button::new("Cut ignition").selected(telemetry.manual_cut);
                if ui.add(cut_button).on_hover_text("Key Space").clicked() {
                    commands.push(Command::ToggleCut);
                }
                let mute_button = egui::Button::new("Mute").selected(telemetry.muted);
                if ui.add(mute_button).on_hover_text("Key M").clicked() {
                    commands.push(Command::ToggleMute);
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.label(sound_label(&telemetry.audio))
                        .on_hover_text(audio_status.as_str());
                });
            });
            ui.add(
                egui::Label::new(RichText::new(telemetry.preset_note.as_str()).small()).truncate(),
            )
            .on_hover_text(telemetry.preset_note.as_str());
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
            .show(ui, |ui| readouts(ui, telemetry, &mut commands));
        let analyzer = &self.analyzer;
        egui::CentralPanel::default().show(ui, |ui| centre(ui, telemetry, analyzer));

        if let Some(position) = set {
            self.pedal = position;
        }
        self.picker_open = picker_now;
        self.send_pedal();
        for command in commands {
            self.send(command);
        }
        ui.ctx().request_repaint_after(FRAME);
    }
}

/// What the bench's keys ask of the engine this frame.
#[derive(Debug, Default, PartialEq)]
struct Keys {
    /// Whether W or the up arrow holds the pedal down.
    pedal: bool,
    /// Those of [`controls::pressed`].
    commands: Vec<Command>,
    /// Engines to step along the list: -1 for `[`, 1 for `]`.
    step: isize,
}

/// Reads the bench's keys. All of them, the pedal's too, stand down while a
/// list or a question is open or text is being typed.
fn keys(ctx: &egui::Context, picker_open: bool) -> Keys {
    // Read before `input`, which holds the lock this takes.
    let typing = ctx.egui_wants_keyboard_input();
    if !live::bench_keys(picker_open, typing) {
        return Keys::default();
    }
    ctx.input(|i| Keys {
        pedal: i.key_down(Key::W) || i.key_down(Key::ArrowUp),
        commands: controls::pressed(i),
        step: if i.key_pressed(Key::OpenBracket) {
            -1
        } else if i.key_pressed(Key::CloseBracket) {
            1
        } else {
            0
        },
    })
}

/// Gap between the panes of the centre area [pt].
const GAP: f32 = 6.0;

/// The centre area: the rev counter with the torque and power graph beside it,
/// and cylinder pressure with the spectrum below, the two lower panes equal.
fn centre(ui: &mut egui::Ui, telemetry: &Telemetry, analyzer: &SpectrumAnalyzer) {
    let area = ui.max_rect();
    let width = area.width();
    let top_height = (area.height() - GAP) / 2.0;
    let bottom_top = area.top() + top_height + GAP;
    // Square, at most 42 % of the centre width and half its height (a row is just under half).
    let dial = (width * 0.42).min(top_height).max(0.0);
    let half_width = ((width - GAP) / 2.0).max(0.0);

    let dial_rect = Rect::from_min_size(area.min, Vec2::splat(dial));
    let curve_rect = Rect::from_min_max(
        Pos2::new(area.left() + dial + GAP, area.top()),
        Pos2::new(area.right(), area.top() + top_height),
    );
    let pressure_rect = Rect::from_min_size(
        Pos2::new(area.left(), bottom_top),
        Vec2::new(half_width, top_height),
    );
    let spectrum_rect = Rect::from_min_size(
        Pos2::new(area.left() + half_width + GAP, bottom_top),
        Vec2::new(half_width, top_height),
    );

    ui.scope_builder(UiBuilder::new().max_rect(dial_rect), |ui| {
        tach::show(ui, telemetry)
    });
    ui.scope_builder(UiBuilder::new().max_rect(curve_rect), |ui| {
        graphs::curve(ui, telemetry)
    });
    ui.scope_builder(UiBuilder::new().max_rect(pressure_rect), |ui| {
        graphs::cylinder_pressure(ui, telemetry)
    });
    ui.scope_builder(UiBuilder::new().max_rect(spectrum_rect), |ui| {
        graphs::spectrum(ui, analyzer, telemetry)
    });
}

/// The column of numbers on the right, label left and value with unit right.
fn readouts(ui: &mut egui::Ui, telemetry: &Telemetry, commands: &mut Vec<Command>) {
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
    ui.separator();
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            controls::dyno(ui, telemetry, commands);
            ui.separator();
            controls::tuning(ui, telemetry, commands);
            ui.separator();
            controls::cylinders(ui, telemetry, commands);
        });
}

pub(crate) fn row(ui: &mut egui::Ui, label: &str, value: String, unit: &str) {
    ui.horizontal(|ui| {
        ui.label(label);
        // Right to left: the unit goes in first so it sits at the far edge.
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.monospace(RichText::new(unit));
            ui.monospace(value);
        });
    });
}

/// The short sound status for the top bar. The full audio message is its hover text.
fn sound_label(audio: &AudioHealth) -> &'static str {
    if !audio.open || audio.disconnected {
        "no sound"
    } else if audio.gas.is_some_and(|gas| gas.playing) {
        "gas exhaust"
    } else if audio.gas.is_some_and(|gas| gas.wanted) {
        "waveguide"
    } else {
        "sound on"
    }
}

fn gear_text(gear: Gear) -> String {
    match gear {
        Gear::Neutral => "N".to_string(),
        Gear::Engaged(number) => number.to_string(),
    }
}

/// Writes the window's picture as a PNG.
fn save(image: &ColorImage, path: &Path) -> anyhow::Result<()> {
    let [width, height] = image.size;
    let picture = image::RgbaImage::from_raw(width as u32, height as u32, image.as_raw().to_vec())
        .context("the screenshot does not match its size")?;
    picture
        .save_with_format(path, image::ImageFormat::Png)
        .with_context(|| format!("could not write {}", path.display()))
}

#[cfg(test)]
mod tests;
