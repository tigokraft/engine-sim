//! The small rules between the window and the running engine.

use rust_engine_sim::ui::telemetry::Command;

/// What the running engine's pedal is known to be at.
#[derive(Debug, Clone)]
pub struct Pedal {
    /// `None` when it is not known.
    known: Option<f64>,
}

impl Default for Pedal {
    /// The first engine starts with its pedal at 0.
    fn default() -> Self {
        Self { known: Some(0.0) }
    }
}

impl Pedal {
    /// The command to send for the pedal at `position`, if the engine's is
    /// not known to be there already.
    pub fn next(&mut self, position: f64) -> Option<Command> {
        if self.known == Some(position) {
            return None;
        }
        self.known = Some(position);
        Some(Command::SetThrottle(position))
    }

    /// Another engine was asked for, or one failed. A new engine has its pedal
    /// at 0, but a failed load keeps the old engine and its pedal, so even 0
    /// must be sent.
    pub fn engine_changed(&mut self) {
        self.known = None;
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
