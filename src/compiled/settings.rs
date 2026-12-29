//! The quality presets an engine is compiled with: how finely it is solved and
//! how many cycles of it are kept. They are read from `compile.toml`.

use std::collections::BTreeMap;
use std::fmt;

use serde::Deserialize;

pub use super::format::Settings;

/// The presets a file may name.
pub const PRESETS: [&str; 4] = ["draft", "standard", "high", "reference"];

/// Why settings were refused.
#[derive(Debug, Clone, PartialEq)]
pub enum SettingsError {
    /// Not TOML, an unknown or missing key, or a number its key cannot hold.
    Toml(String),
    /// A preset not in [`PRESETS`].
    Preset(String),
    /// A value out of range.
    Value(&'static str),
}

impl fmt::Display for SettingsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Toml(why) => write!(f, "{why}"),
            Self::Preset(name) => write!(f, "unknown preset {name:?}"),
            Self::Value(what) => write!(f, "refused: {what}"),
        }
    }
}

impl std::error::Error for SettingsError {}

/// [`Settings`] as a preset is written: every key, and no other.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Written {
    cell_length: f64,
    cfl: f64,
    settle_cycles: u32,
    settle_seconds: f64,
    min_cycles: u32,
    seconds: f64,
}

/// The presets of a file, by name.
pub fn presets(toml: &str) -> Result<BTreeMap<String, Settings>, SettingsError> {
    let written: BTreeMap<String, Written> =
        toml::from_str(toml).map_err(|why| SettingsError::Toml(why.to_string()))?;
    written
        .into_iter()
        .map(|(name, w)| {
            if !PRESETS.contains(&name.as_str()) {
                return Err(SettingsError::Preset(name));
            }
            let settings = Settings {
                cell_length: w.cell_length,
                cfl: w.cfl,
                settle_cycles: w.settle_cycles,
                settle_seconds: w.settle_seconds,
                min_cycles: w.min_cycles,
                seconds: w.seconds,
            };
            settings.check()?;
            Ok((name, settings))
        })
        .collect()
}

impl Settings {
    /// Refuses values no engine can be compiled with.
    pub fn check(&self) -> Result<(), SettingsError> {
        let refused = if !(self.cell_length > 0.0 && self.cell_length.is_finite()) {
            "cell_length must be above 0"
        } else if !(self.cfl > 0.0 && self.cfl <= 1.0) {
            "cfl must be above 0 and at most 1"
        } else if !(self.settle_seconds >= 0.0 && self.settle_seconds.is_finite()) {
            "settle_seconds must be 0 or more"
        } else if self.min_cycles == 0 {
            "min_cycles must be at least 1"
        } else if !(self.seconds >= 0.0 && self.seconds.is_finite()) {
            "seconds must be 0 or more"
        } else {
            return Ok(());
        };
        Err(SettingsError::Value(refused))
    }

    /// The cycles run before recording at `rpm`: at least `settle_cycles`,
    /// and enough to last `settle_seconds`, for what takes a time and not a
    /// number of cycles to settle.
    pub fn settling(&self, rpm: f64) -> u32 {
        self.settle_cycles
            .max((self.settle_seconds * rpm / 120.0).ceil() as u32)
    }

    /// The cycles of a loop at `rpm`: enough to last `seconds`, and at least
    /// `min_cycles`. A point stores one more, a run-on that the player
    /// crossfades from at the loop's seam.
    pub fn cycles(&self, rpm: f64) -> u32 {
        // A cycle is two turns: rpm / 120 of them a second.
        self.min_cycles
            .max((self.seconds * rpm / 120.0).ceil() as u32)
    }
}
