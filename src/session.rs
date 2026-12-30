//! The running engine, apart from whatever is showing it.
//!
//! [`Session`] owns the rig and the thread that steps it. A front end sends
//! [`Command`]s, receives [`SimEvent`]s and copies out [`Telemetry`]; it never
//! touches the simulation's own state.
//!
//! ```text
//!   simulation thread            front end                  audio callback
//!   ─────────────────            ─────────                  ──────────────
//!   480 Hz, elevated             its own frame rate         device-driven, RT
//!   RK4 substepping              read telemetry             drain to newest
//!   flywheel + block             draw                       synth.render()
//!        │                            │                          ▲
//!        ├─ Mutex<Telemetry> ────────▶│                          │
//!        │◀──── mpsc<Command> ────────┤                          │
//!        └─ rtrb<EngineSnapshot> ────────────────────────────────┘
//!                                     ◀──── rtrb<f32> scope tap ─┘
//! ```
//!
//! The three rates are unrelated on purpose, and nothing waits on anything else:
//!
//! - The **audio callback** has a hard deadline — about 10 ms at 48 kHz with a
//!   512-frame buffer — and misses it audibly. It therefore takes no lock and
//!   makes no allocation; see [`crate::audio::stream`].
//! - The **simulation thread** runs at a fixed 480 Hz, eight times the draw rate,
//!   because the audio wants fresh state far more often than a person wants a
//!   new picture. Decoupling it from the draw is what stops a slow front end
//!   from changing the engine note.
//! - The **front end** reads a consistent snapshot of the telemetry under a
//!   mutex, at whatever rate it draws.
//!
//! The simulation thread asks the scheduler for a real-time priority and carries
//! on at normal priority if it is refused; the telemetry says which it got.

use std::any::Any;
use std::panic::{self, AssertUnwindSafe};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use anyhow::{Context, Result};

use crate::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
use crate::audio::propagation::distance;
use crate::audio::{EngineAudio, EngineControls, EngineSynth, SnapshotSource, SynthConfig};
use crate::bench::{Driveline, EnginePreset};
use crate::environment::Environment;
use crate::physics::engine_block::{BlockOutput, EngineBlock, PHASE_CELLS};
use crate::physics::LimiterCut;
use crate::ui::telemetry::{
    AudioHealth, Command, CurveTrace, GasHealth, Heard, SharedTelemetry, SimEvent, Telemetry,
};

/// Simulation frames per second.
///
/// Each of these frames is itself substepped by the RK4 solver, which plans its
/// own angular step from the shaft speed — a degree of crank at a time under
/// normal conditions, stretched to four when the engine is spinning fast enough
/// that a degree would cost too many substeps. So the real integration rate at
/// 7000 rpm is around 20 kHz, not 480 Hz; this is the rate at which the flywheel
/// closes the loop and the audio thread is handed new state.
const SIM_HZ: f64 = 480.0;

/// How often the simulation publishes telemetry [Hz].
///
/// Matched to the draw rate: publishing faster would take the lock more often
/// for frames nobody draws.
const PUBLISH_HZ: f64 = 60.0;

/// The longest simulated frame that will be honoured [s].
///
/// If the thread is descheduled for longer than this — a laptop suspending, or
/// the machine paging heavily — the missing time is dropped rather than
/// simulated in one enormous catch-up step. Dropping it makes the engine appear
/// to hesitate; simulating it would put a single 200 ms step into a solver whose
/// substep budget is measured in degrees of crank, and the result would not be
/// an engine at all.
const MAX_CATCH_UP: f64 = 0.05;

/// Fastest a crank may turn [rpm], some ten times what any engine does. The
/// block solves a frame in pieces of a few degrees, so one that runs away
/// would hold the thread for ever.
const MAX_RPM: f64 = 400_000.0;

/// Closest an ear may be put to a tailpipe or intake mouth by its coordinates
/// [m]. Ten centimetres off a tailpipe is some 27 dB louder than beside the
/// car, which is no place to put headphones by a slip of the pointer.
const MOUTH_CLEARANCE: f32 = 0.5;

// ---------------------------------------------------------------------------
// The handle
// ---------------------------------------------------------------------------

/// A running simulation.
///
/// Dropping it stops the engine, closes the audio device and joins the thread.
/// Use [`Session::stop`] instead to get the closing summary.
pub struct Session {
    commands: Sender<Command>,
    events: Receiver<SimEvent>,
    telemetry: SharedTelemetry,
    /// `None` once the thread has been joined.
    thread: Option<JoinHandle<Result<String>>>,
}

impl Session {
    /// Starts the simulation thread on the first engine in the catalogue.
    ///
    /// The thread opens the audio device itself. Having none is not an error
    /// here: it arrives as [`SimEvent::AudioFailed`] and the engine runs silent.
    pub fn start() -> Result<Self> {
        let telemetry: SharedTelemetry = Arc::new(Mutex::new(Telemetry::default()));
        let (commands, command_rx) = mpsc::channel::<Command>();
        let (event_tx, events) = mpsc::channel::<SimEvent>();

        let thread = {
            let telemetry = Arc::clone(&telemetry);
            thread::Builder::new()
                .name("engine-simulation".to_string())
                .spawn(move || simulation_thread(telemetry, command_rx, event_tx))
                .context("could not start the simulation thread")?
        };

        Ok(Self {
            commands,
            events,
            telemetry,
            thread: Some(thread),
        })
    }

    /// Where the front end's commands go.
    pub fn commands(&self) -> &Sender<Command> {
        &self.commands
    }

    /// What the simulation has to say that is not telemetry.
    pub fn events(&self) -> &Receiver<SimEvent> {
        &self.events
    }

    /// Copies the latest published telemetry into `into`.
    ///
    /// One lock, one clone: a front end wants a consistent set of numbers, and
    /// holding the lock while drawing would stall the simulation.
    pub fn read_telemetry(&self, into: &mut Telemetry) {
        match self.telemetry.lock() {
            Ok(published) => into.clone_from(&published),
            // A poisoned mutex means the simulation thread panicked while
            // holding it. The front end keeps its last good frame; the join in
            // [`Session::stop`] will surface the panic.
            Err(poisoned) => into.clone_from(&poisoned.into_inner()),
        }
    }

    /// Stops the engine and returns the closing summary.
    pub fn stop(mut self) -> Result<String> {
        match self.join() {
            Some(Ok(summary)) => summary,
            Some(Err(_)) => anyhow::bail!("the simulation thread panicked"),
            None => anyhow::bail!("the simulation thread was already joined"),
        }
    }

    /// Tells the thread to stop and waits for it, the first time it is called.
    fn join(&mut self) -> Option<thread::Result<Result<String>>> {
        let thread = self.thread.take()?;
        // The send failing means the thread has already gone.
        let _ = self.commands.send(Command::Quit);
        Some(thread.join())
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        // Nothing to hand the summary or a panic to from here.
        let _ = self.join();
    }
}

// ---------------------------------------------------------------------------
// Simulation thread
// ---------------------------------------------------------------------------

/// One engine, its flywheel, and the audio stream it is feeding.
///
/// Grouped because switching presets replaces all of them together: a different
/// cylinder count means a different [`SynthConfig`], which means a new stream.
struct Rig {
    preset: EnginePreset,
    index: usize,
    /// Whether `preset` was handed in rather than taken from the catalogue.
    loaded: bool,
    block: EngineBlock,
    driveline: Driveline,
    source: SnapshotSource,
    audio: Option<EngineAudio>,
    /// What the audio is built from.
    config: SynthConfig,
    /// Where the openings the engine breathes through are [m].
    mouths: Vec<[f32; 3]>,
    curve: CurveTrace,
    /// Crank angle turned at steady full load up to the last frame [deg].
    full_load_deg: f64,
    /// Whether the telemetry has yet to be told this rig's name and spec, or
    /// where it is now heard from.
    unpublished: bool,
    /// Whether this rig's dead gas solver has been reported.
    solver_reported: bool,
}

/// Where the engine is asked to be heard from.
#[derive(Clone, Default)]
struct Scene {
    surroundings: AcousticEnvironment,
    /// The position last asked for, or `None` for the surroundings' own. It
    /// stays while the engine or the surroundings have no such place, and is
    /// taken up again once they do.
    wish: Option<ListeningPosition>,
}

impl Scene {
    fn at(&self, position: ListeningPosition) -> Listening {
        Listening {
            position,
            environment: self.surroundings.clone(),
        }
    }

    /// Where the surroundings are heard from when nothing else is asked for.
    fn own_place(&self) -> Listening {
        self.at(if self.surroundings.is_cabin() {
            ListeningPosition::Driver
        } else {
            ListeningPosition::Beside
        })
    }
}

/// Why the engine of `config`, which breathes through `mouths`, cannot be heard
/// from `listening`, if it cannot.
fn check_place(
    config: &SynthConfig,
    mouths: &[[f32; 3]],
    listening: &Listening,
) -> Result<(), String> {
    let listener = listening
        .listener(&config.aperture_positions)
        .map_err(|why| why.to_string())?;
    if matches!(listening.position, ListeningPosition::Custom(_)) {
        let (left, right) = listener.ears();
        for &mouth in mouths {
            let nearest = distance(mouth, left).min(distance(mouth, right));
            if nearest < MOUTH_CLEARANCE {
                return Err(format!(
                    "cannot listen at {}: an ear is {nearest:.2} m from a tailpipe or intake \
                     mouth, and the closest allowed is {MOUTH_CLEARANCE} m",
                    listening.position
                ));
            }
        }
    }
    let mut config = config.clone();
    config.listening = listening.clone();
    EngineSynth::check_sources(&config)
}

/// The place `scene` gives that engine: the wish where it can be had, else the
/// surroundings' own. An error when they cannot hold the engine at all.
fn place_in(config: &SynthConfig, mouths: &[[f32; 3]], scene: &Scene) -> Result<Listening, String> {
    let wished = scene
        .wish
        .map(|position| scene.at(position))
        .filter(|place| check_place(config, mouths, place).is_ok());
    if let Some(place) = wished {
        return Ok(place);
    }
    let own = scene.own_place();
    check_place(config, mouths, &own).map(|()| own)
}

/// What it takes to build a rig again.
#[derive(Clone)]
struct Choice {
    preset: EnginePreset,
    /// The catalogue entry it came from, or the last one chosen when `loaded`.
    index: usize,
    loaded: bool,
}

impl Choice {
    /// Catalogue entry `index`, or the last one if there are fewer.
    fn catalogue(index: usize) -> Self {
        let catalogue = EnginePreset::catalogue();
        let index = index.min(catalogue.len() - 1);
        Self {
            preset: catalogue[index].clone(),
            index,
            loaded: false,
        }
    }
}

impl Rig {
    /// Builds everything but the audio, which [`Self::open_audio`] adds: the
    /// two fail apart, and only this half can be done while another engine
    /// still holds the device.
    ///
    /// An error beside the rig says why `scene` cannot hold this engine. The
    /// rig then runs, but its audio will not open.
    fn build(
        choice: Choice,
        environment: Environment,
        scene: &Scene,
    ) -> (Self, Result<(), String>) {
        let Choice {
            mut preset,
            index,
            loaded,
        } = choice;
        #[cfg(test)]
        injected_fault(preset.name, "build");

        // The dashboard is somebody starting an engine, not a dyno reading a
        // steady state: it begins stone cold, on the starter, and warms up while
        // they drive it. Nothing about the first few seconds is scripted — the
        // motor turns the engine over against its own compression and lets go
        // when the engine outruns it.
        let mut block = preset.block(environment);
        block.cold_start();
        let driveline = Driveline::cranking(&preset, &mut block);
        // Both halves of the induction come from the preset, so a turbo that
        // spins is a turbo that is heard and an atmospheric engine has neither.
        let source = preset.snapshot_source(&block);

        // The stream replaces this sample rate with whatever the device
        // negotiates and rebuilds the synth for it, so the engine is always
        // tuned to the rate it will actually be played at.
        let mut config = preset.synth_config(&block, 48_000.0);
        config.group_sources = true;
        let mouths = EngineSynth::mouths(&config);

        let (place, fits) = match place_in(&config, &mouths, scene) {
            Ok(place) => (place, Ok(())),
            Err(why) => (scene.own_place(), Err(format!("{}: {why}", preset.name))),
        };
        config.listening = place.clone();
        preset.listening = place;

        let rig = Self {
            preset,
            index,
            loaded,
            block,
            driveline,
            source,
            audio: None,
            config,
            mouths,
            curve: CurveTrace::new(),
            full_load_deg: 0.0,
            unpublished: true,
            solver_reported: false,
        };
        (rig, fits)
    }

    /// Opens an audio stream for the rig.
    ///
    /// A failure to open the device is reported and then ignored: an engine
    /// simulator with no sound card is still a working engine simulator, and
    /// exiting would be a worse answer than a silent one.
    fn open_audio(&mut self, events: &Sender<SimEvent>) {
        #[cfg(test)]
        injected_fault(self.preset.name, "open");

        // The catalogue read the file without checking its source names.
        let started = match self.preset.check_sources() {
            Ok(()) => EngineAudio::start_with_gas(self.config.clone(), &self.block),
            Err(why) => Err(anyhow::anyhow!(
                "{}: {why}",
                EnginePreset::catalogue_file(self.index)
                    .filter(|_| !self.loaded)
                    .unwrap_or(self.preset.name)
            )),
        };
        self.audio = match started {
            Ok(mut audio) => {
                let info = Box::new(audio.info().clone());
                match audio.take_scope() {
                    Some(scope) => {
                        let _ = events.send(SimEvent::AudioReady {
                            info,
                            scope: Box::new(scope),
                        });
                    }
                    None => {
                        let _ = events.send(SimEvent::AudioFailed(
                            "the output tap was already taken".to_string(),
                        ));
                    }
                }
                Some(audio)
            }
            Err(error) => {
                // The whole chain, not just the top: "no default audio output
                // device" is useful, "failed to open a stream" on its own is not.
                let mut reason = format!("silent — {error}");
                for cause in error.chain().skip(1) {
                    reason.push_str(&format!(": {cause}"));
                }
                let _ = events.send(SimEvent::AudioFailed(reason));
                None
            }
        };
    }

    /// What this rig was built from.
    fn choice(&self) -> Choice {
        Choice {
            preset: self.preset.clone(),
            index: self.index,
            loaded: self.loaded,
        }
    }

    /// The place `scene` wishes for, refused where [`place_in`] would settle
    /// for another.
    fn place_asked_for(&self, scene: &Scene) -> Result<Listening, String> {
        let place = scene
            .wish
            .map_or_else(|| scene.own_place(), |wish| scene.at(wish));
        check_place(&self.config, &self.mouths, &place).map(|()| place)
    }

    /// Moves the listener to `place`, which must have been checked. The engine
    /// runs on, and on an error is heard from where it was.
    fn listen_from(&mut self, place: Listening) -> Result<(), String> {
        if place == self.preset.listening {
            return Ok(());
        }
        #[cfg(test)]
        injected_fault(self.preset.name, "place");
        let mut config = self.config.clone();
        config.listening = place.clone();
        // Built while the old place still sounds.
        if let Some(audio) = self.audio.as_mut() {
            audio.listen_from(&config)?;
        }
        self.config = config;
        self.preset.listening = place;
        self.unpublished = true;
        Ok(())
    }

    /// Whether the gas solver has died under this rig.
    fn solver_dead(&self) -> bool {
        #[cfg(test)]
        if injected_dead_solver(self.preset.name) {
            return true;
        }
        self.audio.as_ref().is_some_and(EngineAudio::solver_dead)
    }
}

// ---------------------------------------------------------------------------
// Failures
// ---------------------------------------------------------------------------

/// What a panic said.
fn panic_message(payload: &(dyn Any + Send)) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|why| (*why).to_string())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "the engine panicked".to_string())
}

/// Runs `work`, reporting a panic in it as a failed engine.
fn guarded<T>(events: &Sender<SimEvent>, work: impl FnOnce() -> T) -> Option<T> {
    // What `work` borrows is either thrown away after a panic or, like the
    // telemetry, written over whole.
    match panic::catch_unwind(AssertUnwindSafe(work)) {
        Ok(done) => Some(done),
        Err(payload) => {
            let why = panic_message(payload.as_ref());
            let _ = events.send(SimEvent::EngineFailed(why));
            None
        }
    }
}

/// Runs `work`, which moves the listener, and says whether it did. A refusal or
/// a panic is reported and leaves the old place, which nothing touches before
/// the new one is whole.
fn moved(events: &Sender<SimEvent>, work: impl FnOnce() -> Result<(), String>) -> bool {
    let done = panic::catch_unwind(AssertUnwindSafe(work))
        .unwrap_or_else(|payload| Err(panic_message(payload.as_ref())));
    match done {
        Ok(()) => true,
        Err(why) => {
            let _ = events.send(SimEvent::ListeningRefused(why));
            false
        }
    }
}

/// Closes the rig's audio. A stream that panics on the way out is reported and
/// left behind.
fn discard(rig: &mut Rig, events: &Sender<SimEvent>) {
    let name = rig.preset.name;
    let audio = rig.audio.take();
    guarded(events, move || {
        #[cfg(test)]
        injected_fault(name, "discard");
        #[cfg(not(test))]
        let _ = name;
        drop(audio);
    });
}

/// The first of `choices` that can be built, fits `scene` and has its audio
/// opened. The last need not fit: an engine running silent is better than none.
fn first_working(
    choices: impl IntoIterator<Item = Choice>,
    environment: Environment,
    scene: &Scene,
    events: &Sender<SimEvent>,
) -> Option<Rig> {
    let mut choices = choices.into_iter().peekable();
    while let Some(choice) = choices.next() {
        let built = guarded(events, || Rig::build(choice, environment, scene));
        let Some((mut rig, fits)) = built else {
            continue;
        };
        if let (Err(why), true) = (fits, choices.peek().is_some()) {
            let _ = events.send(SimEvent::EngineFailed(why));
            continue;
        }
        if guarded(events, || rig.open_audio(events)).is_some() {
            return Some(rig);
        }
    }
    None
}

/// Puts `choice` in the rig's place, and says whether it did.
///
/// An engine that cannot be built, or that the surroundings cannot hold, leaves
/// the running one untouched. One whose
/// audio cannot be opened finds the old audio already gone, so the engine before
/// is built again where it was, else the first of the catalogue.
fn switch(
    rig: &mut Rig,
    choice: Choice,
    environment: Environment,
    scene: &Scene,
    events: &Sender<SimEvent>,
) -> bool {
    let Some((mut next, fits)) = guarded(events, || Rig::build(choice, environment, scene)) else {
        return false;
    };
    if let Err(why) = fits {
        let _ = events.send(SimEvent::EngineFailed(why));
        return false;
    }
    let before = rig.choice();
    let before_scene = Scene {
        surroundings: rig.preset.listening.environment.clone(),
        wish: scene.wish,
    };
    // Dropped before the new one is opened, so the old device is released before
    // another is asked for — some backends will not open a second stream
    // otherwise.
    discard(rig, events);
    if guarded(events, || next.open_audio(events)).is_some() {
        *rig = next;
        return true;
    }
    let choices = [before, Choice::catalogue(0)];
    if let Some(restored) = first_working(choices, environment, &before_scene, events) {
        *rig = restored;
    }
    false
}

/// Applies what the listener has asked for to a rig that may be new.
fn settle(rig: &mut Rig, muted: bool, gas_wanted: bool) {
    set_exhaust(rig, gas_wanted);
    if muted {
        if let Some(audio) = rig.audio.as_mut() {
            let _ = audio.pause();
        }
    }
}

/// Pedal travel from which the throttle counts as wide open [-]. The applied
/// throttle only approaches the pedal, so it never has to reach 1 exactly.
const FULL_THROTTLE: f64 = 0.99;

/// How far the crank must turn at full load before a point is recorded [deg]:
/// one four-stroke cycle, since the torque is a mean over the last one.
const SETTLE_DEG: f64 = 720.0;

/// Whether the engine made its full torque this frame: the phase ring holds a
/// whole cycle, the starter is off (see the caller), the throttle is wide open
/// and nothing cuts the engine, neither the driver nor a limiter.
fn at_full_load(
    primed: bool,
    starter_engaged: bool,
    driveline: &Driveline,
    active_cut: LimiterCut,
) -> bool {
    primed
        && !starter_engaged
        && driveline.throttle >= FULL_THROTTLE
        && !driveline.cutting()
        && active_cut == LimiterCut::None
}

/// Says whether this frame belongs on the live torque curve, then counts the
/// `turned_deg` it turns the crank into `held_deg`. Its torque was read before
/// the turn, so full load must have held for [`SETTLE_DEG`] before this frame.
/// A frame short of full load starts the count again.
fn records_torque(held_deg: &mut f64, full_load: bool, turned_deg: f64) -> bool {
    let settled = full_load && *held_deg >= SETTLE_DEG;
    *held_deg = if full_load {
        *held_deg + turned_deg
    } else {
        0.0
    };
    settled
}

/// Tells the rig's gas solver whether it is wanted.
fn set_exhaust(rig: &Rig, gas_wanted: bool) {
    if let Some(gas) = rig.audio.as_ref().and_then(EngineAudio::gas_stats) {
        gas.set_enabled(gas_wanted);
    }
}

/// Lets a test make an engine fail: one whose name holds `__panic_<at>`.
#[cfg(test)]
fn injected_fault(name: &str, at: &str) {
    assert!(
        !name.contains(&format!("__panic_{at}")),
        "injected {at} fault"
    );
}

/// Lets a test say an engine's gas solver has died, where there is no audio
/// device to run one: one whose name holds `__dead_solver`.
#[cfg(test)]
fn injected_dead_solver(name: &str) -> bool {
    name.contains("__dead_solver")
}

/// Whether a step left the engine in a state that can be shown and run on:
/// its torque is a finite number and its speed one the block can turn at.
fn healthy(rpm: f64, torque: f64) -> bool {
    rpm.abs() <= MAX_RPM && torque.is_finite()
}

/// Advances the engine by `dt` and hands the audio its new state. An error when
/// the engine is no longer [`healthy`].
fn advance(rig: &mut Rig, dt: f64, muted: bool) -> Result<BlockOutput, String> {
    // Read before the update: the starter can let go inside it, and that
    // frame's torque is still the instantaneous one (see `records_torque`).
    let cranking = rig.driveline.starter.engaged;
    #[cfg(test)]
    injected_fault(rig.preset.name, "step");
    rig.driveline.update(&mut rig.block, dt);
    // Before the block turns: a frame's cost goes with its crank angle.
    if !healthy(rig.driveline.rpm, rig.driveline.torque) {
        return Err(format!(
            "{}: speed {} rpm, torque {} N m",
            rig.preset.name, rig.driveline.rpm, rig.driveline.torque
        ));
    }
    let output = rig.block.update(dt, rig.driveline.rpm);

    let is_spark_cut = rig.driveline.manual_cut
        || rig.block.ecu.active_cut == LimiterCut::Spark
        || (rig.driveline.rpm >= rig.driveline.redline
            && rig.block.ecu.limiter_cut_type == LimiterCut::Spark);
    let controls = EngineControls {
        throttle: rig.driveline.throttle.clamp(0.0, 1.0),
        spark_cut: is_spark_cut,
        exhaust_cutout: rig.driveline.exhaust_cutout,
        anti_lag: false,
        starter_hz: rig.driveline.starter.whine_hz(rig.driveline.rpm),
    };
    let snapshot = rig
        .source
        .sample(&rig.block, rig.driveline.rpm, dt, controls);

    if let Some(audio) = rig.audio.as_mut() {
        audio.service_places();
    }

    // While muted the stream is paused, so its callback is not running and
    // the queue would only fill up and start reporting drops that mean
    // nothing. The synth picks up the current state on the first callback
    // after unmuting.
    if !muted {
        if let Some(audio) = rig.audio.as_mut() {
            audio.update_gas(&rig.block, rig.driveline.rpm, controls.exhaust_cutout);
            audio.push(snapshot);
        }
    }

    // The torque curve is a full-throttle curve, like a dyno's: part throttle,
    // a cut or a coast-down would drag it towards nothing. Cranking frames,
    // including the one the starter lets go in, carry the instantaneous gas
    // torque rather than the cycle mean.
    let full_load = at_full_load(
        rig.block.ring.is_primed(),
        cranking,
        &rig.driveline,
        rig.block.ecu.active_cut,
    );
    // Degrees per second are six times the speed in rev/min.
    let turned_deg = rig.driveline.rpm * 6.0 * dt;
    if records_torque(&mut rig.full_load_deg, full_load, turned_deg) {
        rig.curve
            .record(rig.driveline.rpm, rig.driveline.torque.max(0.0));
    }
    Ok(output)
}

/// Runs the engine until told to stop. Returns the closing summary.
fn simulation_thread(
    telemetry: SharedTelemetry,
    commands: Receiver<Command>,
    events: Sender<SimEvent>,
) -> Result<String> {
    let realtime = request_realtime_priority();
    let environment = Environment::default();
    let mut scene = Scene::default();

    // Nothing to fall back on yet: a first engine that cannot be built ends the
    // thread, and one whose audio panics runs silent.
    let (mut rig, _) = Rig::build(Choice::catalogue(0), environment, &scene);
    guarded(&events, || rig.open_audio(&events));
    // The engine to go back to if the running one fails.
    let mut before: Option<Choice> = None;
    let mut muted = false;
    let mut gas_wanted = true;

    let dt = 1.0 / SIM_HZ;
    let step = Duration::from_secs_f64(dt);
    let publish_every = Duration::from_secs_f64(1.0 / PUBLISH_HZ);

    let started = Instant::now();
    let mut next_step = Instant::now();
    let mut next_publish = Instant::now();
    let mut measured_hz = SIM_HZ;
    let mut last_step_at = Instant::now();
    let mut frames: u64 = 0;

    loop {
        // --- commands ---------------------------------------------------
        let mut quit = false;
        loop {
            match commands.try_recv() {
                Ok(Command::Quit) => quit = true,
                Ok(Command::Throttle(delta)) => rig.driveline.nudge_throttle(delta),
                Ok(Command::SetThrottle(position)) => {
                    rig.driveline.throttle_target = position.clamp(0.0, 1.0);
                }
                Ok(Command::ToggleCut) => {
                    // A toggle, not a hold: terminals report key presses, not a
                    // key being held down, so tracking it as a hold would either
                    // stutter with the auto-repeat delay or never release.
                    rig.driveline.manual_cut = !rig.driveline.manual_cut;
                }
                Ok(Command::StartEngine) => {
                    rig.driveline.start_engine(&rig.preset, &mut rig.block);
                }
                Ok(Command::ToggleMute) => {
                    muted = !muted;
                    if let Some(audio) = rig.audio.as_mut() {
                        let _ = if muted { audio.pause() } else { audio.play() };
                    }
                }
                Ok(Command::ToggleExhaust) => {
                    gas_wanted = !gas_wanted;
                    set_exhaust(&rig, gas_wanted);
                }
                Ok(Command::SelectPreset(index)) => {
                    if index != rig.index || rig.loaded {
                        let old = rig.choice();
                        let choice = Choice::catalogue(index);
                        if switch(&mut rig, choice, environment, &scene, &events) {
                            before = Some(old);
                        }
                        settle(&mut rig, muted, gas_wanted);
                    }
                }
                Ok(Command::LoadEngine(engine)) => {
                    let old = rig.choice();
                    let choice = Choice {
                        preset: EnginePreset::clone(&engine.0),
                        index: rig.index,
                        loaded: true,
                    };
                    if switch(&mut rig, choice, environment, &scene, &events) {
                        before = Some(old);
                    }
                    settle(&mut rig, muted, gas_wanted);
                }
                Ok(Command::SelectAcousticEnvironment(name)) => {
                    if name != scene.surroundings.as_str() {
                        match AcousticEnvironment::load(&name) {
                            Ok(surroundings) => {
                                let next = Scene {
                                    surroundings,
                                    wish: scene.wish,
                                };
                                let choice = rig.choice();
                                if switch(&mut rig, choice, environment, &next, &events) {
                                    scene = next;
                                }
                                settle(&mut rig, muted, gas_wanted);
                            }
                            Err(err) => {
                                let _ = events.send(SimEvent::AudioFailed(err.to_string()));
                            }
                        }
                    }
                }
                Ok(Command::SetListeningPosition(wish)) => {
                    let next = Scene {
                        surroundings: scene.surroundings.clone(),
                        wish,
                    };
                    if moved(&events, || {
                        let place = rig.place_asked_for(&next)?;
                        rig.listen_from(place)
                    }) {
                        scene = next;
                    }
                }
                Ok(Command::SetDynoMode(mode)) => rig.driveline.dyno_mode = mode,
                Ok(Command::TriggerDynoPull) => rig.driveline.trigger_sweep_pull(),
                Ok(Command::ToggleRpmHold) => rig.driveline.toggle_rpm_hold(),
                Ok(Command::AdjustHeldRpm(delta)) => rig.driveline.nudge_held_rpm(delta),
                Ok(Command::TrimSpark(delta)) => rig.block.ecu.nudge_spark_trim(delta),
                Ok(Command::TrimAfr(delta)) => rig.block.ecu.nudge_afr_trim(delta),
                Ok(Command::ResetTrims) => rig.block.ecu.reset_trims(),
                Ok(Command::CycleLimiterMode) => rig.block.ecu.cycle_limiter_mode(),
                Ok(Command::CycleLimiterCut) => rig.block.ecu.cycle_limiter_cut(),
                Ok(Command::ToggleCylinder(cyl)) => rig.block.ecu.toggle_cylinder_health(cyl),
                Err(TryRecvError::Empty) => break,
                // The dashboard has gone: shut down rather than run headless.
                Err(TryRecvError::Disconnected) => quit = true,
            }
            if quit {
                break;
            }
        }
        if quit {
            break;
        }

        // --- one simulated frame ----------------------------------------
        let now = Instant::now();
        let elapsed = (now - last_step_at).as_secs_f64().min(MAX_CATCH_UP);
        last_step_at = now;
        // A smoothed measure of what the thread is really achieving, which is
        // the honest number to show — the nominal rate is only a request.
        if elapsed > 1e-9 {
            measured_hz += (1.0 / elapsed - measured_hz) * 0.02;
        }

        let due = now >= next_publish;
        if due {
            next_publish = now + publish_every;
        }
        frames += 1;
        let stepped = panic::catch_unwind(AssertUnwindSafe(|| {
            let output = advance(&mut rig, dt, muted)?;
            if !rig.solver_reported && rig.solver_dead() {
                rig.solver_reported = true;
                let _ = events.send(SimEvent::EngineFailed(format!(
                    "{}: the gas solver has stopped",
                    rig.preset.name
                )));
            }
            // --- publish ------------------------------------------------
            if due {
                let mut shared = telemetry.lock().unwrap_or_else(PoisonError::into_inner);
                publish(&mut shared, &rig, &output, muted, realtime, measured_hz);
                rig.unpublished = false;
            }
            Ok(())
        }))
        .unwrap_or_else(|payload| Err(panic_message(payload.as_ref())));

        if let Err(why) = stepped {
            let _ = events.send(SimEvent::EngineFailed(why));
            discard(&mut rig, &events);
            let choices = before.take().into_iter().chain([Choice::catalogue(0)]);
            if let Some(restored) = first_working(choices, environment, &scene, &events) {
                rig = restored;
                settle(&mut rig, muted, gas_wanted);
            }
        }

        // --- pace -------------------------------------------------------
        next_step += step;
        match next_step.checked_duration_since(Instant::now()) {
            Some(wait) => thread::sleep(wait),
            // Behind schedule: resynchronise rather than trying to make the time
            // back, which would only push the thread further behind.
            None => next_step = Instant::now(),
        }
    }

    // --- graceful shutdown ---------------------------------------------
    //
    // Pause before dropping so the device stops asking for samples while the
    // stream is still whole, then drop it, which closes it and releases the
    // callback's borrow of the queue.
    let dropped = rig
        .audio
        .as_ref()
        .map_or(0, |audio| audio.dropped_snapshots());
    let starvation = rig
        .audio
        .as_ref()
        .map_or(0.0, |audio| audio.stats().starvation_ratio());
    if let Some(audio) = rig.audio.as_mut() {
        let _ = audio.pause();
    }
    discard(&mut rig, &events);
    let _ = events.send(SimEvent::Stopped);

    let seconds = started.elapsed().as_secs_f64().max(1e-9);
    Ok(format!(
        "engine stopped — {} at {:.0} rpm after {:.1} s\n\
         simulation {:.0} frames, {:.1} Hz average{}\n\
         audio: {:.2} % of callbacks ran without fresh physics, {dropped} snapshots dropped",
        rig.preset.name,
        rig.driveline.rpm,
        seconds,
        frames as f64,
        frames as f64 / seconds,
        if realtime {
            " (real-time priority)"
        } else {
            " (normal priority)"
        },
        starvation * 100.0,
    ))
}

/// The listening scene of `rig` as the dashboard draws it.
fn heard(rig: &Rig) -> Heard {
    let narrow = |p: [f64; 3]| [p[0] as f32, p[1] as f32, p[2] as f32];
    let apertures = &rig.preset.aperture_positions;
    let listening = &rig.preset.listening;
    Heard {
        position: listening.position,
        point: listening.position.point(apertures),
        room: listening.environment.room().map(|room| (room.lo, room.hi)),
        cabin: listening.environment.is_cabin(),
        mouths: rig.mouths.clone(),
        block: narrow(apertures.block),
        car: apertures.car_body(),
    }
}

/// Copies the rig's state into the shared telemetry.
///
/// Writes in place rather than replacing the struct: the `Vec`s keep their
/// capacity from frame to frame, so publishing sixty times a second allocates
/// nothing after the first call.
fn publish(
    shared: &mut Telemetry,
    rig: &Rig,
    output: &BlockOutput,
    muted: bool,
    realtime: bool,
    measured_hz: f64,
) {
    let driveline = &rig.driveline;
    let block = &rig.block;

    if rig.unpublished {
        shared.preset_name.clear();
        shared.preset_name.push_str(rig.preset.name);
        shared.preset_note.clear();
        shared.preset_note.push_str(rig.preset.note);
        shared.preset_spec = rig.preset.spec();
        shared.heard = Some(heard(rig));
    }
    shared.induction = rig.preset.induction.label();
    shared.preset = rig.index;
    shared.loaded = rig.loaded;
    shared.cylinders = block.firing.len();
    shared.banks = block.exhaust_banks.len();
    if shared.acoustic_environment != rig.preset.listening.environment.as_str() {
        shared.acoustic_environment.clear();
        shared
            .acoustic_environment
            .push_str(rig.preset.listening.environment.as_str());
    }
    shared.redline = driveline.redline;

    shared.rpm = driveline.rpm;
    shared.stalled = driveline.is_stalled();
    shared.throttle = driveline.throttle;
    shared.throttle_target = driveline.throttle_target;
    shared.manual_cut = driveline.manual_cut;
    shared.limiter = block.ecu.active_cut != LimiterCut::None
        || (driveline.on_the_limiter() && block.ecu.limiter_cut_type != LimiterCut::None);
    shared.muted = muted;

    shared.map_pa = block.intake.pressure();
    shared.ambient_pa = block.environment.pressure;
    let banks = block.exhaust_banks.len().max(1) as f64;
    shared.exhaust_pa = block
        .exhaust_banks
        .iter()
        .map(|bank| bank.port_pressure())
        .sum::<f64>()
        / banks;
    shared.exhaust_k = block
        .exhaust_banks
        .iter()
        .map(|bank| bank.plenum.temperature)
        .sum::<f64>()
        / banks;
    shared.manifold_modes.clear();
    shared
        .manifold_modes
        .extend_from_slice(&output.manifold_modes);

    // The mean over the cycle, not the instantaneous value: `output.brake_torque`
    // swings from strongly negative on compression to hugely positive just after
    // ignition, and a readout of it would be unreadable. This is the number a
    // dyno would print.
    shared.torque = driveline.torque;
    shared.power_kw = driveline.torque * driveline.rpm * std::f64::consts::PI / 30.0 / 1_000.0;
    shared.imep = output.imep;
    shared.bmep = output.bmep;
    shared.peak_pressure = output.peak_pressure;
    shared.mean_piston_speed = block.geometry().mean_piston_speed(driveline.rpm);
    shared.knock_integral = output.knock_integral;
    shared.knocking = output.knocking;
    shared.ignition_delay = block
        .master
        .latch
        .autoignition
        .map(|ignition| ignition.delay);

    shared.turbo_fitted = rig.source.has_turbo(block);
    shared.turbo_rpm = rig.source.turbo_shaft_rpm(block);
    shared.turbo_surge = rig.source.turbo_surge(block);

    // The whole cycle, every other cell. 360 points is finer than a braille
    // canvas can resolve in any terminal this will run in, and halves what the
    // lock is held for.
    shared.pv.clear();
    let cells = block.ring.cells();
    shared.pv.extend(
        cells
            .iter()
            .step_by(2)
            .map(|cell| (cell.volume * 1e6, cell.pressure / 1e5)),
    );
    debug_assert!(shared.pv.len() <= PHASE_CELLS);
    shared.curve.copy_from(&rig.curve);

    shared.substeps = output.step.plan.substeps;
    shared.dtheta_deg = output.step.plan.dtheta.to_degrees();
    shared.physics_hz = measured_hz;
    shared.ring_primed = block.ring.is_primed();
    shared.realtime = realtime;

    shared.audio = match rig.audio.as_ref() {
        Some(audio) => {
            let stats = audio.stats();
            AudioHealth {
                device: audio.info().device.clone(),
                sample_rate: audio.info().sample_rate,
                channels: audio.info().channels,
                playing: audio.is_playing(),
                open: true,
                starvation: stats.starvation_ratio(),
                peak: stats.peak(),
                dropped: audio.dropped_snapshots(),
                errors: stats.errors(),
                disconnected: stats.disconnected(),
                gas: audio.gas_stats().map(|gas| GasHealth {
                    wanted: gas.enabled(),
                    playing: gas.playing(),
                    speed: gas.speed(),
                    underruns: gas.underruns(),
                }),
            }
        }
        None => AudioHealth::default(),
    };

    // --- Dyno loading & test cell ------------------------------------------
    shared.dyno_mode = driveline.dyno_mode;
    shared.dyno_absorber_torque = driveline.dyno_absorber_torque;
    shared.last_pull = driveline.last_pull.clone();

    // --- Driveline -----------------------------------------------------------
    shared.gear = driveline.gearbox.gear;
    shared.vehicle_speed_mps = driveline.vehicle_speed_mps();
    shared.clutch_state = driveline.clutch_state;
    shared.idle_hunt_period_s = driveline.idle_hunt.period;
    shared.idle_hunt_rpm = driveline.idle_hunt.amplitude;

    // --- Combustion diagnostics & efficiency ------------------------------
    shared.lpp_deg_atdc = block.lpp_deg_atdc();
    shared.volumetric_efficiency = block.volumetric_efficiency();
    shared.load_fraction = block.load_fraction();
    shared.bsfc_g_kwh = block.bsfc_g_kwh(driveline.rpm, driveline.torque);

    // --- Thermal & fluid circuits ------------------------------------------
    shared.coolant_k = block.thermal.coolant_temperature();
    shared.oil_k = block.thermal.oil_temperature();
    shared.head_k = block.thermal.head_temperature();
    shared.oil_pressure_bar = block.thermal.oil_pressure(driveline.rpm) / 100_000.0;

    // --- Calibration & ECU trims -------------------------------------------
    let load = block.load_fraction();
    shared.spark_advance_deg =
        block
            .ecu
            .schedule_spark_advance_with_throttle(load, driveline.rpm, driveline.throttle);
    shared.knock_retard_deg = block.ecu.knock_retard;
    shared.spark_trim = block.ecu.spark_trim;
    shared.afr_trim = block.ecu.afr_trim;
    shared.actual_afr = block
        .ecu
        .target_afr(load, driveline.rpm, driveline.throttle);
    shared.limiter_mode = block.ecu.limiter_mode;
    shared.limiter_cut = block.ecu.limiter_cut_type;
    shared.cylinder_health.clear();
    shared
        .cylinder_health
        .extend((0..block.firing.len()).map(|i| block.ecu.cylinder_health(i)));
}

// ---------------------------------------------------------------------------
// Thread priority
// ---------------------------------------------------------------------------

/// Asks the scheduler to run this thread at a real-time priority.
///
/// Returns whether it was granted. The standard library has no priority API, so
/// this is a direct `pthread` call, and it is a request rather than a guarantee:
/// a container, a hardened kernel or an RLIMIT_RTPRIO of zero will refuse it and
/// the simulation carries on at normal priority. That degradation is real but
/// mild — the audio callback is scheduled by the audio system at a priority of
/// its own and is unaffected, so what is lost is only the freshness of the state
/// the callback reads, and the synth coasts through a late frame rather than
/// glitching.
///
/// The priority asked for is deliberately modest — a third of the way up the
/// real-time band — because the audio thread must continue to outrank this one.
/// A simulation that could preempt the callback it is feeding would be the one
/// arrangement worse than no elevation at all.
#[cfg(unix)]
fn request_realtime_priority() -> bool {
    // SAFETY: `sched_get_priority_{min,max}` and `pthread_setschedparam` are
    // called with a valid policy, this thread's own handle, and a fully
    // initialised `sched_param`. None of them can fail in a way that is
    // undefined; they report refusal through their return value, which is
    // checked. Nothing here touches memory the Rust side owns.
    unsafe {
        let policy = libc::SCHED_RR;
        let (min, max) = (
            libc::sched_get_priority_min(policy),
            libc::sched_get_priority_max(policy),
        );
        if min < 0 || max < min {
            return false;
        }

        let mut param: libc::sched_param = std::mem::zeroed();
        param.sched_priority = min + (max - min) / 3;
        libc::pthread_setschedparam(libc::pthread_self(), policy, &param) == 0
    }
}

/// Not implemented off unix; the simulation runs at normal priority.
#[cfg(not(unix))]
fn request_realtime_priority() -> bool {
    false
}

#[cfg(test)]
mod listening_tests;

#[cfg(test)]
mod load_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bench::DynoMode;
    use crate::physics::control::LimiterMode;

    /// Reads the telemetry until `done` accepts it, or panics after `limit`.
    fn wait_for(session: &Session, done: impl Fn(&Telemetry) -> bool) -> Telemetry {
        let limit = Instant::now() + Duration::from_secs(20);
        let mut telemetry = Telemetry::default();
        loop {
            session.read_telemetry(&mut telemetry);
            if done(&telemetry) {
                return telemetry;
            }
            assert!(Instant::now() < limit, "the telemetry never changed");
            thread::sleep(Duration::from_millis(5));
        }
    }

    /// Only steady full load belongs on the curve: not part throttle, not a
    /// cut, and not before a whole cycle of it.
    #[test]
    fn torque_is_recorded_only_after_a_cycle_at_full_throttle() {
        let preset = EnginePreset::turbo_inline_six();
        let mut driveline = Driveline::new(&preset);
        driveline.rpm = 3000.0;
        let full = |d: &Driveline, cut| at_full_load(true, false, d, cut);

        for part in [0.0, 0.4, 0.98] {
            driveline.throttle = part;
            assert!(!full(&driveline, LimiterCut::None), "throttle {part}");
        }
        driveline.throttle = 0.995;
        assert!(full(&driveline, LimiterCut::None));
        assert!(!at_full_load(false, false, &driveline, LimiterCut::None));
        assert!(!at_full_load(true, true, &driveline, LimiterCut::None));
        assert!(!full(&driveline, LimiterCut::Spark));
        assert!(!full(&driveline, LimiterCut::Fuel));
        driveline.manual_cut = true;
        assert!(!full(&driveline, LimiterCut::None), "the driver's cut");
        driveline.manual_cut = false;
        driveline.rpm = preset.redline;
        assert!(!full(&driveline, LimiterCut::None), "on the limiter");

        let mut held = 0.0;
        assert!(!records_torque(&mut held, true, 719.0));
        assert!(!records_torque(&mut held, true, 1.0));
        assert!(
            records_torque(&mut held, true, 1.0),
            "a whole cycle lies behind this frame"
        );
        assert!(!records_torque(&mut held, false, 10.0));
        assert!(
            !records_torque(&mut held, true, 720.0),
            "the count did not start again"
        );
        assert!(records_torque(&mut held, true, 1.0));
    }

    /// A rig with no audio, started as the dashboard starts it and idling.
    fn running_rig() -> Rig {
        let (mut rig, _) = Rig::build(
            Choice::catalogue(0),
            Environment::default(),
            &Scene::default(),
        );
        for _ in 0..(480 * 5) {
            advance(&mut rig, 1.0 / SIM_HZ, true).expect("the engine runs");
        }
        assert!(!rig.driveline.starter.engaged, "still cranking");
        assert!(rig.block.ring.is_primed());
        assert!(rig.driveline.rpm > 500.0, "{} rpm", rig.driveline.rpm);
        rig
    }

    /// The pedal being down is not enough: the throttle has to have followed.
    #[test]
    fn a_throttle_still_opening_records_nothing() {
        let mut rig = running_rig();
        rig.driveline.throttle_target = 1.0;
        let mut frames = 0;
        loop {
            advance(&mut rig, 1.0 / SIM_HZ, true).expect("the engine runs");
            if rig.driveline.throttle >= FULL_THROTTLE {
                break;
            }
            assert_eq!(rig.curve.len(), 0, "at {}", rig.driveline.throttle);
            frames += 1;
        }
        assert!(frames > 100, "the throttle opened in {frames} frames");
    }

    /// The coast-down after a pull leaves the curve as the pull drew it.
    #[test]
    fn the_coast_after_a_pull_leaves_the_curve_alone() {
        let mut rig = running_rig();
        rig.driveline.rpm = rig.driveline.redline - 600.0;
        rig.driveline.dyno_mode = DynoMode::SweepPull {
            start_rpm: rig.driveline.rpm,
            rate_rpm_s: 1500.0,
        };
        let mut frames = 0;
        while matches!(rig.driveline.dyno_mode, DynoMode::SweepPull { .. }) {
            advance(&mut rig, 1.0 / SIM_HZ, true).expect("the engine runs");
            frames += 1;
            assert!(frames < 4800, "the pull never ended");
        }
        let pulled: Vec<_> = rig.curve.points().copied().collect();
        assert!(!pulled.is_empty(), "the pull drew nothing");

        for _ in 0..960 {
            advance(&mut rig, 1.0 / SIM_HZ, true).expect("the engine runs");
        }
        let coasted: Vec<_> = rig.curve.points().copied().collect();
        assert_eq!(coasted, pulled);
    }

    /// The curve starts once the crank has turned a whole four-stroke cycle,
    /// two revolutions, at full load: the torque is a mean over that cycle.
    #[test]
    fn the_first_point_comes_after_two_revolutions_at_full_load() {
        let mut rig = running_rig();
        rig.driveline.throttle_target = 1.0;
        let dt = 1.0 / SIM_HZ;
        // Crank travel at full load before the frame just run [deg].
        let mut before = 0.0;
        for _ in 0..4800 {
            advance(&mut rig, dt, true).expect("the engine runs");
            if rig.driveline.throttle < FULL_THROTTLE {
                continue;
            }
            assert!(!rig.driveline.cutting(), "the limiter came first");
            // 360 degrees a revolution, 60 seconds a minute.
            let turned = rig.driveline.rpm / 60.0 * 360.0 * dt;
            if !rig.curve.is_empty() {
                assert!(before >= 720.0, "recorded after {before} deg");
                assert!(before < 720.0 + 2.0 * turned, "late, at {before} deg");
                return;
            }
            before += turned;
        }
        panic!("nothing was recorded");
    }

    /// A soft limiter cuts some frames below the redline, where nothing else
    /// says the engine is cut. Halfway into its margin that is four frames in
    /// eight, too often for a whole cycle at full load to pass between them.
    #[test]
    fn a_soft_limiter_cutting_below_the_redline_records_nothing() {
        let mut rig = running_rig();
        rig.block.ecu.limiter_mode = LimiterMode::SoftCut;
        let margin = rig.block.ecu.limiter_soft_margin.max(50.0);
        let held = rig.driveline.redline - margin / 2.0;
        rig.driveline.rpm = held;
        // A pull that does not climb: the dyno holds the speed at full load.
        rig.driveline.dyno_mode = DynoMode::SweepPull {
            start_rpm: held,
            rate_rpm_s: 0.0,
        };
        let (mut cut, mut fired) = (0, 0);
        for _ in 0..1440 {
            advance(&mut rig, 1.0 / SIM_HZ, true).expect("the engine runs");
            if rig.driveline.throttle < FULL_THROTTLE {
                continue;
            }
            assert!(!rig.driveline.cutting(), "at {} rpm", rig.driveline.rpm);
            match rig.block.ecu.active_cut {
                LimiterCut::None => fired += 1,
                _ => cut += 1,
            }
        }
        assert!(cut > 100 && fired > 100, "{cut} cut, {fired} fired");
        assert_eq!(rig.curve.len(), 0);
    }

    /// The frame the starter lets go in is not full load, even with the
    /// throttle open. Its torque is still the instantaneous gas torque, about
    /// half the cycle mean on this preset (166 N m against 331 N m at 2307
    /// rpm), so it would put a false low point on the curve.
    #[test]
    fn the_frame_the_starter_releases_in_is_not_full_load() {
        let preset = EnginePreset::turbo_inline_six();
        let mut block = preset.block(Environment::default());
        block.cold_start();
        let mut driveline = Driveline::cranking(&preset, &mut block);

        let dt = 1.0 / 480.0;
        let mut releases = 0;
        for _ in 0..(480 * 5) {
            // Mirrors the order in `advance`.
            let cranking = driveline.starter.engaged;
            driveline.update(&mut block, dt);
            block.update(dt, driveline.rpm);
            if cranking && !driveline.starter.engaged {
                releases += 1;
                let primed = block.ring.is_primed();
                assert!(primed, "an unprimed frame would be left out anyway");
                let mut open = driveline.clone();
                open.throttle = 1.0;
                let cut = block.ecu.active_cut;
                assert!(at_full_load(primed, false, &open, cut));
                assert!(!at_full_load(primed, cranking, &open, cut));
            }
        }
        assert_eq!(releases, 1, "the starter should release once");
    }

    /// An exact pedal position is clamped into travel, not passed through.
    #[test]
    fn set_throttle_is_clamped_to_the_pedal() {
        let session = Session::start().expect("the thread starts");
        let _ = session.commands().send(Command::SetThrottle(2.0));
        wait_for(&session, |t| t.throttle_target == 1.0);
        let _ = session.commands().send(Command::SetThrottle(-1.0));
        wait_for(&session, |t| t.throttle_target == 0.0);
        let (done, stopped) = mpsc::channel();
        thread::spawn(move || done.send(session.stop()));
        stopped
            .recv_timeout(Duration::from_secs(20))
            .expect("the session stops")
            .expect("the thread ends cleanly");
    }

    /// Runs with or without a sound device: the audio either opens or is
    /// reported as failed, and the engine runs either way.
    #[test]
    fn a_session_takes_a_command_and_quits() {
        let session = Session::start().expect("the thread starts");
        let audio = session.events().recv_timeout(Duration::from_secs(60));
        assert!(matches!(
            audio,
            Ok(SimEvent::AudioReady { .. } | SimEvent::AudioFailed(_))
        ));

        let before = wait_for(&session, |t| !t.preset_name.is_empty()).throttle_target;
        let _ = session.commands().send(Command::Throttle(0.5));
        wait_for(&session, |t| t.throttle_target > before);

        // Stopped from another thread, so a hang fails instead of stalling.
        let (done, stopped) = mpsc::channel();
        thread::spawn(move || done.send(session.stop()));
        let summary = stopped
            .recv_timeout(Duration::from_secs(20))
            .expect("the session stops")
            .expect("the thread ends cleanly");
        assert!(summary.starts_with("engine stopped"), "{summary}");
    }
}
