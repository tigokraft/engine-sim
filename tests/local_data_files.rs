//! Local data files in the working directory, which only a test of its own
//! process may change.

use std::{env, fs, process::Command};

use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening};

#[test]
fn a_malformed_local_asphalt_is_an_error_only_when_asked_for() {
    let dir = env::temp_dir().join(format!("engine_sim_bad_asphalt_{}", std::process::id()));
    fs::create_dir_all(dir.join("environments")).unwrap();
    fs::write(dir.join("environments/asphalt.toml"), "kind = ").unwrap();
    env::set_current_dir(&dir).unwrap();

    assert_eq!(Listening::default().environment.as_str(), "asphalt");
    assert!(AcousticEnvironment::load("garage").is_ok());
    let refused = AcousticEnvironment::load("asphalt")
        .unwrap_err()
        .to_string();
    assert!(refused.contains("asphalt.toml"), "{refused}");
    let _ = fs::remove_dir_all(&dir);
}

/// Loads twice in a process of its own, whose standard error is then read.
#[test]
fn a_local_file_that_replaces_a_shipped_one_is_named_once() {
    const CHILD: &str = "ENGINE_SIM_LOCAL_DATA_CHILD";
    const NAME: &str = "a_local_file_that_replaces_a_shipped_one_is_named_once";
    if let Some(dir) = env::var_os(CHILD) {
        env::set_current_dir(dir).unwrap();
        for name in ["garage", "garage", "street"] {
            AcousticEnvironment::load(name).unwrap();
        }
        return;
    }
    let dir = env::temp_dir().join(format!("engine_sim_local_garage_{}", std::process::id()));
    fs::create_dir_all(dir.join("environments")).unwrap();
    let shipped = concat!(env!("CARGO_MANIFEST_DIR"), "/environments/garage.toml");
    fs::copy(shipped, dir.join("environments/garage.toml")).unwrap();
    let child = Command::new(env::current_exe().unwrap())
        .args(["--exact", NAME, "--nocapture"])
        .env(CHILD, &dir)
        .output()
        .unwrap();
    assert!(child.status.success());
    let told = String::from_utf8_lossy(&child.stderr);
    let lines: Vec<&str> = told.lines().filter(|l| l.contains("replaces")).collect();
    assert_eq!(lines.len(), 1, "{told}");
    assert!(lines[0].contains("garage.toml"), "{told}");
    let _ = fs::remove_dir_all(&dir);
}
