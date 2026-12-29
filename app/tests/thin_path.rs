//! The whole way once: a file, its document, its check, the running engine.

use std::thread;
use std::time::{Duration, Instant};

use engine_bench::check::check;
use engine_bench::doc::Document;
use rust_engine_sim::session::Session;
use rust_engine_sim::ui::telemetry::{Command, Telemetry};

#[test]
fn a_file_the_catalogue_lacks_is_opened_checked_and_run() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../engines/bmw_s65.toml");
    let text = std::fs::read_to_string(path).expect("the S65");
    let document = Document::open(text).expect("TOML");
    let report = check(document.text());
    assert_eq!(report.problems, []);

    let session = Session::start().expect("the thread starts");
    session
        .commands()
        .send(Command::LoadEngine(report.engine.expect("an engine")))
        .expect("the thread is listening");
    let mut telemetry = Telemetry::default();
    let started = Instant::now();
    while !(telemetry.preset_name == "BMW S65" && telemetry.loaded) {
        assert!(
            started.elapsed() < Duration::from_secs(60),
            "still running {:?}",
            telemetry.preset_name
        );
        thread::sleep(Duration::from_millis(10));
        session.read_telemetry(&mut telemetry);
    }
    session.stop().expect("it stops");
}
