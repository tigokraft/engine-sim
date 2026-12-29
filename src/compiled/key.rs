//! What a compiled file is stale against: the engine, the air, the settings
//! and the solver that made it, hashed to the one number in its head.

use super::format::{Fnv, Settings, FORMAT_VERSION};
use crate::bench::EnginePreset;
use crate::environment::Environment;

/// The numbers the solver gave when its results were last accepted. They are
/// not read here, only hashed: `tests/solver_fingerprint.rs` fails once the
/// solver no longer gives them, and writing new ones makes every compiled
/// file stale. How to do that is in the file's own comment lines.
pub const FINGERPRINT: &str = include_str!("fingerprint.txt");

/// The key of a file compiled from `preset` in the air of `env` with
/// `settings`, by this solver.
pub fn key(preset: &EnginePreset, env: &Environment, settings: &Settings) -> u64 {
    key_with(FINGERPRINT, preset, env, settings)
}

/// [`key`] for a solver whose fingerprint is `fingerprint`, of which blank
/// lines and `#` lines do not count.
///
/// The engine goes in as its `Debug` text, so a field added to it is in the
/// key without anyone remembering to put it there. What the solver is not
/// built from is first given one value for every engine.
///
/// A bend's `plane_deg` is one of those, and is taken out of the text
/// ([`without_planes`]): the plane only places the pipe in space, and nothing
/// in the gas depends on it. It sits deep inside the pipes, so the text is
/// changed, not the engine: a `Debug` of our own would have to name every
/// field and could forget one, and rebuilding the pipes would derive their
/// length and area a second time.
pub fn key_with(
    fingerprint: &str,
    preset: &EnginePreset,
    env: &Environment,
    settings: &Settings,
) -> u64 {
    let numbers = fingerprint
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .collect::<Vec<_>>()
        .join("\n");

    let neutral = EnginePreset::inline_four();
    let mut solved = preset.clone();
    // `EnginePreset::block` reads none of these.
    solved.note = neutral.note;
    solved.mechanical = neutral.mechanical;
    solved.gearbox = neutral.gearbox;
    solved.road_load = neutral.road_load;
    solved.clutch = neutral.clutch;
    // Nor these, which are only about showing and playing it.
    solved.name = neutral.name;
    solved.listening = neutral.listening;
    solved.aperture_positions = neutral.aperture_positions;
    solved.sources.clear();

    let mut hash = Fnv::new();
    // Each part behind its length, so that none can run into the next.
    for part in [
        &FORMAT_VERSION.to_le_bytes()[..],
        numbers.as_bytes(),
        without_planes(&format!("{solved:?}")).as_bytes(),
        format!("{env:?}").as_bytes(),
        format!("{settings:?}").as_bytes(),
    ] {
        hash.write(&(part.len() as u64).to_le_bytes());
        hash.write(part);
    }
    hash.finish()
}

/// `text` with every `plane_deg: None` and `plane_deg: Some(..)` made the same.
fn without_planes(text: &str) -> String {
    let mut parts = text.split("plane_deg: ");
    let mut out = parts.next().unwrap_or_default().to_owned();
    for part in parts {
        let rest = match part.strip_prefix("Some(") {
            Some(some) => some.split_once(')').map(|(_, rest)| rest),
            None => part.strip_prefix("None"),
        };
        out.push_str("plane_deg: _");
        out.push_str(rest.unwrap_or(part));
    }
    out
}
