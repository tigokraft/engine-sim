//! Local data files in the working directory, which only a test of its own
//! process may change.

use std::{env, fs};

use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening};

#[test]
fn a_malformed_local_asphalt_is_an_error_only_when_asked_for() {
    let dir = env::temp_dir().join(format!("engine_sim_bad_asphalt_{}", std::process::id()));
    fs::create_dir_all(dir.join("environments")).unwrap();
    fs::write(dir.join("environments/asphalt.toml"), "kind = ").unwrap();
    env::set_current_dir(&dir).unwrap();

    assert_eq!(Listening::default().environment.as_str(), "asphalt");
    assert!(AcousticEnvironment::load("garage").is_ok());
    let refused = AcousticEnvironment::load("asphalt").unwrap_err().to_string();
    assert!(refused.contains("asphalt.toml"), "{refused}");
    let _ = fs::remove_dir_all(&dir);
}
