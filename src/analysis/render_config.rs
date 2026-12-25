//! Render configs loaded from `renders/<name>.toml` or a direct `.toml` path.
//!
//! A render config names the engine preset, exhaust choice, gas-solver cell
//! length, optional listening overrides, output path, and the sequence of
//! [`SegmentConfig`] legs to drive the engine through.

use std::fs;
use std::path::Path;

use serde::Deserialize;

use crate::analysis::script::{RenderScript, Segment};
use crate::audio::listening::{AcousticEnvironment, ListeningPosition};
use crate::audio::room::{list_data_names, resolve_data_file};

/// Longest a config's segments may run together [s], as long as `pull --seconds`
/// takes. The whole render is held in memory.
const MAX_SECONDS: f64 = 600.0;

fn default_cell_mm() -> f64 {
    20.0
}

/// Which exhaust configuration to render.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ExhaustChoice {
    /// Keep the preset's shipped silencers and catalysts.
    #[default]
    Stock,
    /// Replace silencers and catalysts with plain pipe.
    Straight,
}

/// One leg of a render config, matching `[[segments]]` in TOML.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub enum SegmentConfig {
    /// Hold a fixed speed [rev/min] and throttle `0..=1`.
    Hold {
        seconds: f64,
        rpm: f64,
        throttle: f64,
    },
    /// Linearly ramp speed [rev/min] and throttle `0..=1`.
    Ramp {
        seconds: f64,
        rpm: [f64; 2],
        throttle: [f64; 2],
    },
}

/// A deterministic offline render definition loaded from TOML.
///
/// A relative path in it, the engine's or an environment file's, starts at the
/// folder the config is in.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RenderConfig {
    pub engine: String,
    #[serde(default)]
    pub exhaust: ExhaustChoice,
    #[serde(default = "default_cell_mm")]
    pub cell_mm: f64,
    pub listen: Option<ListeningPosition>,
    pub environment: Option<AcousticEnvironment>,
    #[serde(default)]
    pub stems: bool,
    pub out: Option<String>,
    pub segments: Vec<SegmentConfig>,
}

impl RenderConfig {
    /// Names of shipped and local render configs under `renders/*.toml`.
    pub fn available() -> Vec<String> {
        list_data_names("renders")
    }

    /// Loads and validates a render config by shipped name or direct `.toml` path.
    pub fn load(name: &str) -> Result<Self, String> {
        let path = resolve_data_file("renders", name);
        let at = path.display();
        let text = fs::read_to_string(&path)
            .map_err(|why| format!("render '{name}': cannot read {at}: {why}"))?;
        let why = |why: toml::de::Error| format!("render '{name}' ({at}): {why}");
        let mut table: toml::Table = toml::from_str(&text).map_err(why)?;
        let beside = path.parent().unwrap_or_else(|| Path::new(""));
        for key in ["engine", "environment"] {
            if let Some(toml::Value::String(value)) = table.get_mut(key) {
                // A short environment name is looked up, not a path.
                if !value.is_empty() && (key == "engine" || value.ends_with(".toml")) {
                    *value = beside.join(&*value).display().to_string();
                }
            }
        }
        let config: Self = table.try_into().map_err(why)?;
        let err = |field: &str, reason: String| format!("render '{name}' ({at}): {field} {reason}");

        if config.engine.trim().is_empty() {
            return Err(err("engine", "cannot be empty".to_string()));
        }
        if !config.cell_mm.is_finite() || !(5.0..=100.0).contains(&config.cell_mm) {
            return Err(err(
                "cell_mm",
                format!("is {}, outside 5 to 100", config.cell_mm),
            ));
        }
        if config.segments.is_empty() {
            return Err(err("segments", "cannot be empty".to_string()));
        }

        for (i, segment) in config.segments.iter().enumerate() {
            match *segment {
                SegmentConfig::Hold {
                    seconds,
                    rpm,
                    throttle,
                } => {
                    validate_positive(seconds, &format!("segments[{i}].seconds"), &err)?;
                    validate_positive(rpm, &format!("segments[{i}].rpm"), &err)?;
                    validate_throttle(throttle, &format!("segments[{i}].throttle"), &err)?;
                }
                SegmentConfig::Ramp {
                    seconds,
                    rpm,
                    throttle,
                } => {
                    validate_positive(seconds, &format!("segments[{i}].seconds"), &err)?;
                    for (j, value) in rpm.into_iter().enumerate() {
                        validate_positive(value, &format!("segments[{i}].rpm[{j}]"), &err)?;
                    }
                    for (j, value) in throttle.into_iter().enumerate() {
                        validate_throttle(value, &format!("segments[{i}].throttle[{j}]"), &err)?;
                    }
                }
            }
        }
        let total: f64 = config
            .segments
            .iter()
            .map(|segment| match *segment {
                SegmentConfig::Hold { seconds, .. } | SegmentConfig::Ramp { seconds, .. } => {
                    seconds
                }
            })
            .sum();
        if total > MAX_SECONDS {
            return Err(err(
                "segments",
                format!("run {total} s together, more than the {MAX_SECONDS} s limit"),
            ));
        }

        Ok(config)
    }

    /// Converts this config's segments into a [`RenderScript`].
    pub fn to_script(&self, name: &str) -> RenderScript {
        let segments = self
            .segments
            .iter()
            .map(|segment| match *segment {
                SegmentConfig::Hold {
                    seconds,
                    rpm,
                    throttle,
                } => Segment::hold(seconds, rpm, throttle),
                SegmentConfig::Ramp {
                    seconds,
                    rpm,
                    throttle,
                } => Segment::ramp(seconds, (rpm[0], rpm[1]), (throttle[0], throttle[1])),
            })
            .collect();
        RenderScript::new(
            Box::leak(name.to_owned().into_boxed_str()),
            "loaded from render config",
            segments,
        )
    }
}

fn validate_positive(
    value: f64,
    field: &str,
    err: &impl Fn(&str, String) -> String,
) -> Result<(), String> {
    if !value.is_finite() || value <= 0.0 {
        return Err(err(field, format!("is {value}, must be finite and > 0")));
    }
    Ok(())
}

fn validate_throttle(
    value: f64,
    field: &str,
    err: &impl Fn(&str, String) -> String,
) -> Result<(), String> {
    if !value.is_finite() || !(0.0..=1.0).contains(&value) {
        return Err(err(field, format!("is {value}, outside 0 to 1")));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn write_temp_toml(tag: &str, contents: &str) -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "engine_sim_render_config_{}_{}.toml",
            std::process::id(),
            tag
        ));
        fs::write(&path, contents).expect("write temp render config");
        path
    }

    fn assert_shipped(path: &str, file: &str) {
        let shipped = Path::new(env!("CARGO_MANIFEST_DIR")).join(file);
        assert_eq!(
            fs::canonicalize(path).unwrap(),
            fs::canonicalize(shipped).unwrap(),
        );
    }

    #[test]
    fn paths_in_a_config_start_at_its_folder() {
        let folder = std::env::temp_dir().join(format!(
            "engine_sim_render_config_folder_{}",
            std::process::id()
        ));
        fs::create_dir_all(&folder).unwrap();
        let shipped = Path::new(env!("CARGO_MANIFEST_DIR")).join("environments/grass.toml");
        fs::copy(shipped, folder.join("lawn.toml")).unwrap();
        let path = folder.join("render.toml");
        fs::write(
            &path,
            r#"
engine = "mine.toml"
environment = "lawn.toml"

[[segments]]
type = "hold"
seconds = 1.0
rpm = 2000.0
throttle = 0.5
"#,
        )
        .unwrap();
        let config = RenderConfig::load(path.to_str().unwrap()).unwrap();
        let _ = fs::remove_dir_all(&folder);
        assert_eq!(Path::new(&config.engine), folder.join("mine.toml"));
        let environment = config.environment.unwrap();
        assert_eq!(Path::new(environment.as_str()), folder.join("lawn.toml"));
    }

    #[test]
    fn shipped_configs_load_and_convert_to_scripts() {
        let names = RenderConfig::available();
        assert!(names.iter().any(|n| n == "full_throttle_pull"));
        assert!(names.iter().any(|n| n == "held_speed"));

        let pull = RenderConfig::load("full_throttle_pull").expect("load full_throttle_pull");
        assert_shipped(&pull.engine, "engines/bmw_s65.toml");
        assert_eq!(pull.exhaust, ExhaustChoice::Stock);
        assert_eq!(pull.cell_mm, 20.0);
        assert_eq!(pull.listen, Some(ListeningPosition::Beside));
        assert_eq!(
            pull.environment.as_ref().map(AcousticEnvironment::as_str),
            Some("asphalt")
        );
        assert!(!pull.stems);
        assert_eq!(pull.out.as_deref(), Some("pull.wav"));
        let pull_script = pull.to_script("full_throttle_pull");
        assert_eq!(pull_script.name, "full_throttle_pull");
        assert!((pull_script.seconds() - 8.8).abs() < 1e-9);
        assert!((pull_script.start_rpm() - 2000.0).abs() < 1e-9);
        let (mid_rpm, mid_controls) = pull_script.at(4.5);
        assert!((mid_rpm - 5200.0).abs() < 1e-9);
        assert!((mid_controls.throttle - 1.0).abs() < 1e-9);

        let held = RenderConfig::load("held_speed").expect("load held_speed");
        assert_shipped(&held.engine, "engines/inline_4.toml");
        assert_eq!(held.out.as_deref(), Some("held_speed.wav"));
        let held_script = held.to_script("held_speed");
        assert_eq!(held_script.name, "held_speed");
        assert!((held_script.seconds() - 2.0).abs() < 1e-9);
        let (rpm, controls) = held_script.at(1.0);
        assert!((rpm - 3000.0).abs() < 1e-9);
        assert!((controls.throttle - 0.25).abs() < 1e-9);
    }

    #[test]
    fn rejects_unknown_field() {
        let path = write_temp_toml(
            "unknown_field",
            r#"
engine = "engines/inline_4.toml"
bogus = true

[[segments]]
type = "hold"
seconds = 1.0
rpm = 2000.0
throttle = 0.5
"#,
        );
        let err = RenderConfig::load(path.to_str().unwrap()).expect_err("should fail");
        let _ = fs::remove_file(&path);
        assert!(err.contains(&path.display().to_string()), "{err}");
        assert!(err.contains("bogus"), "{err}");
        assert!(err.contains("unknown field"), "{err}");
    }

    #[test]
    fn rejects_empty_segments() {
        let path = write_temp_toml(
            "empty_segments",
            r#"
engine = "engines/inline_4.toml"
segments = []
"#,
        );
        let err = RenderConfig::load(path.to_str().unwrap()).expect_err("should fail");
        let _ = fs::remove_file(&path);
        assert!(err.contains(&path.display().to_string()), "{err}");
        assert!(err.contains("segments"), "{err}");
        assert!(err.contains("empty"), "{err}");
    }

    #[test]
    fn rejects_out_of_range_cell_mm() {
        let path = write_temp_toml(
            "bad_cell_mm",
            r#"
engine = "engines/inline_4.toml"
cell_mm = 2.0

[[segments]]
type = "hold"
seconds = 1.0
rpm = 2000.0
throttle = 0.5
"#,
        );
        let err = RenderConfig::load(path.to_str().unwrap()).expect_err("should fail");
        let _ = fs::remove_file(&path);
        assert!(err.contains(&path.display().to_string()), "{err}");
        assert!(err.contains("cell_mm"), "{err}");
        assert!(err.contains("outside 5 to 100"), "{err}");
    }

    #[test]
    fn rejects_segments_too_long_to_render() {
        let load = |tag: &str, last: f64| {
            let text = format!(
                r#"
engine = "engines/inline_4.toml"

[[segments]]
type = "hold"
seconds = 500.0
rpm = 2000.0
throttle = 0.5

[[segments]]
type = "ramp"
seconds = {last:?}
rpm = [2000.0, 3000.0]
throttle = [0.5, 0.5]
"#
            );
            let path = write_temp_toml(tag, &text);
            let loaded = RenderConfig::load(path.to_str().unwrap());
            let _ = fs::remove_file(&path);
            loaded
        };
        assert!(load("at_limit", 100.0).is_ok());
        for (tag, last) in [("over", 101.0), ("huge", 1.0e300)] {
            let err = load(tag, last).expect_err("should fail");
            assert!(err.contains("segments"), "{err}");
            assert!(err.contains("600 s limit"), "{err}");
        }
    }

    #[test]
    fn rejects_throttle_above_one() {
        let path = write_temp_toml(
            "bad_throttle",
            r#"
engine = "engines/inline_4.toml"

[[segments]]
type = "hold"
seconds = 1.0
rpm = 2000.0
throttle = 1.2
"#,
        );
        let err = RenderConfig::load(path.to_str().unwrap()).expect_err("should fail");
        let _ = fs::remove_file(&path);
        assert!(err.contains(&path.display().to_string()), "{err}");
        assert!(err.contains("segments[0].throttle"), "{err}");
        assert!(err.contains("outside 0 to 1"), "{err}");
    }
}
