//! Desktop front end for the engine simulator, laid out as a test bench.

mod bench;
mod controls;
mod engine_tab;
mod graphs;
mod room_tab;
mod tach;
mod throttle;

use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use anyhow::{bail, ensure, Context};
use eframe::egui;
use rust_engine_sim::session::Session;

/// Start-up options from the command line.
pub struct Options {
    /// Save a picture of the window to this PNG, then exit.
    pub screenshot: Option<PathBuf>,
    /// Seconds to wait before the picture.
    pub after: f64,
    /// Pedal position held while the picture is taken.
    pub throttle: Option<f64>,
    /// The tab the window opens on.
    pub tab: bench::Tab,
}

fn parse_args(mut args: impl Iterator<Item = String>) -> anyhow::Result<Options> {
    let mut options = Options {
        screenshot: None,
        after: 4.0,
        throttle: None,
        tab: bench::Tab::Bench,
    };
    while let Some(flag) = args.next() {
        match flag.as_str() {
            "--screenshot" => {
                options.screenshot = Some(PathBuf::from(next_value(&mut args, &flag)?));
            }
            "--after" => {
                let seconds: f64 = next_value(&mut args, &flag)?
                    .parse()
                    .context("--after takes seconds")?;
                options.after = seconds;
            }
            "--throttle" => {
                let position: f64 = next_value(&mut args, &flag)?
                    .parse()
                    .context("--throttle takes a position from 0 to 1")?;
                ensure!((0.0..=1.0).contains(&position), "--throttle takes 0 to 1");
                options.throttle = Some(position);
            }
            "--tab" => {
                options.tab = match next_value(&mut args, &flag)?.as_str() {
                    "bench" => bench::Tab::Bench,
                    "engine" => bench::Tab::Engine,
                    "room" => bench::Tab::Room,
                    other => bail!("--tab takes bench, engine or room, not {other}"),
                };
            }
            other => bail!("unknown argument {other}"),
        }
    }
    ensure!(
        options.after.is_finite() && options.after >= 0.0,
        "--after takes seconds, 0 or more"
    );
    Ok(options)
}

fn next_value(args: &mut impl Iterator<Item = String>, flag: &str) -> anyhow::Result<String> {
    args.next().with_context(|| format!("{flag} needs a value"))
}

fn main() -> anyhow::Result<()> {
    let options = parse_args(std::env::args().skip(1))?;
    let session = Session::start()?;
    let failure = Arc::new(Mutex::new(None));
    let window = egui::ViewportBuilder::default()
        .with_title("Engine test bench")
        .with_inner_size([1280.0, 800.0])
        .with_min_inner_size([960.0, 640.0]);
    let app_failure = Arc::clone(&failure);
    eframe::run_native(
        "Engine test bench",
        eframe::NativeOptions {
            viewport: window,
            ..Default::default()
        },
        Box::new(move |cc| {
            cc.egui_ctx.set_visuals(egui::Visuals::dark());
            Ok(Box::new(bench::Bench::new(session, options, app_failure)))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))?;
    let failed = failure.lock().ok().and_then(|slot| slot.clone());
    match failed {
        Some(message) => bail!(message),
        None => Ok(()),
    }
}
