//! The interactive benchtop engine simulator.
//!
//! ```text
//! cargo run --release
//! ```
//!
//! ```text
//!   Up / W, Down / S   throttle, 0-100 %
//!   SPACE              ignition cut — 2-step launch control, pops on the way out
//!   E                  starter, for an engine that has stopped
//!   1 - 6              inline-4, cross-plane V8, flat-plane V8, V10, V12, 2-rotor
//!   M                  mute
//!   Q / Esc            quit
//! ```
//!
//! The engine itself runs on a thread of its own, behind
//! [`rust_engine_sim::session::Session`]. This program is the terminal in front
//! of it: the main thread draws at 60 fps and owns the screen, so a slow
//! terminal — over ssh, or scrolled, or resized — cannot change the engine note.

use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};

use rust_engine_sim::session::Session;
use rust_engine_sim::ui::telemetry::SimEvent;
use rust_engine_sim::ui::terminal::{Dashboard, TerminalSession};

/// Frames per second on the terminal.
const DRAW_HZ: f64 = 60.0;

fn main() -> Result<()> {
    let session = Session::start()?;

    // The terminal is taken over only after the simulation is running, so an
    // early failure prints somewhere the user can read it.
    let result = run_dashboard(&session);

    // Whatever happened above — a clean quit or a draw error — the simulation is
    // told to stop and given the chance to close the audio device properly.
    let stopped = session.stop();

    // The terminal has been restored by now (`run_dashboard` drops its screen
    // before returning), so anything printed here is visible.
    result?;
    println!("{}", stopped?);
    Ok(())
}

// ---------------------------------------------------------------------------
// Draw at 60 fps
// ---------------------------------------------------------------------------

/// Owns the terminal and draws until the driver quits.
fn run_dashboard(session: &Session) -> Result<()> {
    let mut screen = TerminalSession::open()?;
    let mut dashboard = Dashboard::new();

    let frame_time = Duration::from_secs_f64(1.0 / DRAW_HZ);
    let mut next_frame = Instant::now();
    let mut last = Instant::now();

    loop {
        // Keystrokes first: a command issued this frame should reach the
        // simulation before the frame it will be seen in is drawn.
        dashboard.drain_input(|command| {
            let _ = session.commands().send(command);
        })?;

        for event in session.events().try_iter() {
            match event {
                SimEvent::AudioReady { info, scope } => {
                    let status = format!(
                        "{} · {} Hz · {} ch{}",
                        info.device,
                        info.sample_rate,
                        info.channels,
                        if info.sample_rate_honoured {
                            ""
                        } else {
                            " (device chose the rate)"
                        }
                    );
                    dashboard.attach_scope(*scope, status);
                }
                SimEvent::AudioFailed(reason) => dashboard.audio_failed(reason),
                SimEvent::EngineFailed(reason) => {
                    dashboard.audio_failed(format!("engine failed: {reason}"));
                }
                // The sound goes on, so the scope stays.
                SimEvent::SolverStopped(reason) | SimEvent::ListeningRefused(reason) => {
                    dashboard.notice(reason);
                }
                SimEvent::Stopped => {}
            }
        }

        session.read_telemetry(&mut dashboard.telemetry);

        let now = Instant::now();
        dashboard.tick(now - last);
        last = now;

        screen
            .terminal()
            .draw(|frame| dashboard.draw(frame))
            .context("could not draw the dashboard")?;

        if dashboard.quitting() {
            break;
        }

        // Fixed cadence rather than sleep-per-frame, so a slow draw is absorbed
        // by the next frame instead of making every frame late.
        next_frame += frame_time;
        match next_frame.checked_duration_since(Instant::now()) {
            Some(wait) => thread::sleep(wait),
            None => next_frame = Instant::now(),
        }
    }

    // Explicit, so the terminal is restored before `main` prints anything.
    drop(screen);
    Ok(())
}
