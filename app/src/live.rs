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
        let _ = (position, &mut self.sent);
        todo!("piece: editor")
    }

    /// Another engine has been built: it knows nothing.
    pub fn engine_changed(&mut self) {
        todo!("piece: editor")
    }
}

/// Whether the bench's keys drive the engine: not while the engine list is
/// open or text is being typed.
pub fn bench_keys(picker_open: bool, typing: bool) -> bool {
    let _ = (picker_open, typing);
    todo!("piece: editor")
}

/// Whether to ask before the editor's engine is let go, on closing the window
/// or opening another. A screenshot run never asks.
pub fn must_ask(dirty: bool, screenshot: bool) -> bool {
    let _ = (dirty, screenshot);
    todo!("piece: editor")
}

#[cfg(test)]
mod tests;
