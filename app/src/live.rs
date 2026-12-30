//! The small rules between the window and the running engine.

use rust_engine_sim::ui::telemetry::Command;

/// What has been told to the engine about the pedal.
#[derive(Debug, Clone, Default)]
pub struct Pedal {
    /// `None` when the running engine has not been told.
    sent: Option<f64>,
}

impl Pedal {
    /// The command to send for the pedal at `position`, if the engine does
    /// not know it already. A new engine's pedal is at 0, so 0 is not sent.
    pub fn next(&mut self, position: f64) -> Option<Command> {
        if position == self.sent.unwrap_or(0.0) {
            return None;
        }
        self.sent = Some(position);
        Some(Command::SetThrottle(position))
    }

    /// Another engine has been built: it knows nothing.
    pub fn engine_changed(&mut self) {
        self.sent = None;
    }
}

/// Whether the bench's keys drive the engine: not while the engine list is
/// open or text is being typed.
pub fn bench_keys(picker_open: bool, typing: bool) -> bool {
    !picker_open && !typing
}

/// Whether to ask before the editor's engine is let go, on closing the window
/// or opening another. A screenshot run never asks.
pub fn must_ask(dirty: bool, screenshot: bool) -> bool {
    dirty && !screenshot
}

#[cfg(test)]
mod tests;
