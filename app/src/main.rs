//! Desktop front end for the engine simulator, laid out as a test bench.

mod bench;
mod tach;
mod throttle;

use eframe::egui;
use rust_engine_sim::session::Session;

fn main() -> anyhow::Result<()> {
    let session = Session::start()?;
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Engine test bench")
            .with_inner_size([1280.0, 800.0])
            .with_min_inner_size([960.0, 640.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Engine test bench",
        options,
        Box::new(move |cc| {
            cc.egui_ctx.set_visuals(egui::Visuals::dark());
            Ok(Box::new(bench::Bench::new(session)))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))
}
