//! What is wrong with a file's text, and where.

use std::sync::Arc;

use rust_engine_sim::bench::path::Path;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::ui::telemetry::Loaded;

/// One thing wrong, or worth knowing.
#[derive(Debug, Clone, PartialEq)]
pub struct Problem {
    pub path: Option<Path>,
    pub message: String,
}

/// A text, checked. `engine` is there exactly when `problems` is empty.
#[derive(Debug, Clone)]
pub struct Report {
    /// What stops the engine being run.
    pub problems: Vec<Problem>,
    /// What does not: a key the simulator never reads.
    pub warnings: Vec<Problem>,
    pub engine: Option<Loaded>,
}

/// Checks `text`: first every key against the field table, reporting all that
/// is wrong, then, if nothing is, the simulator's own refusals.
pub fn check(text: &str) -> Report {
    // As yet only the simulator is asked, and it stops at the first thing.
    let read = std::panic::catch_unwind(|| EnginePreset::from_toml_checked(text));
    let (problems, engine) = match read {
        Ok(Ok(preset)) => (Vec::new(), Some(Loaded(Arc::new(preset)))),
        Ok(Err(why)) => (
            vec![Problem {
                path: why.path,
                message: why.message,
            }],
            None,
        ),
        Err(_) => (
            vec![Problem {
                path: None,
                message: "the simulator could not read this file".to_string(),
            }],
            None,
        ),
    };
    Report {
        problems,
        warnings: Vec::new(),
        engine,
    }
}

#[cfg(test)]
mod tests;
