//! The live graphs around the rev counter, drawn with `egui_plot`.
//!
//! Plots are read-only: no dragging, zooming or scrolling, so the axes always
//! show the engine's full speed range.

use eframe::egui::{self, Color32};
use egui_plot::{AxisHints, HPlacement, Legend, Line, LineStyle, Plot, PlotPoints, VLine};
use rust_engine_sim::ui::telemetry::Telemetry;

/// Torque colour, solid for a pull and faint for the live curve.
const TORQUE: Color32 = Color32::from_rgb(235, 160, 60);
/// Power colour, solid for a pull and faint for the live curve.
const POWER: Color32 = Color32::from_rgb(90, 170, 230);
/// Alpha of the live curve when a pull is drawn over it.
const FAINT: u8 = 70;
/// Headroom above the highest value on each scale.
const HEADROOM: f64 = 1.1;

/// Draws torque [N m] and power [kW] against speed [rev/min] from 0 to redline.
///
/// The power is drawn scaled onto the torque axis; the right-hand axis shows
/// kilowatts by undoing that scale, so both readings share one plot.
pub fn curve(ui: &mut egui::Ui, telemetry: &Telemetry) {
    let redline = if telemetry.redline.is_finite() && telemetry.redline > 0.0 {
        telemetry.redline
    } else {
        1.0
    };
    let pull = telemetry.last_pull.as_ref();
    let pull_points = || pull.into_iter().flat_map(|run| run.points.iter());
    let torque_top = top_value(
        telemetry
            .curve
            .points()
            .map(|p| p.torque)
            .chain(pull_points().map(|p| p.torque)),
    );
    let power_top = top_value(
        telemetry
            .curve
            .points()
            .map(|p| p.power)
            .chain(pull_points().map(|p| p.power_kw)),
    );
    // Scale that puts the highest power level at the highest torque level.
    let scale = torque_top / power_top;

    let faint = |colour: Color32| {
        if pull.is_some() {
            Color32::from_rgba_unmultiplied(colour.r(), colour.g(), colour.b(), FAINT)
        } else {
            colour
        }
    };
    let axes = vec![
        AxisHints::new_y().label("torque [N m]"),
        AxisHints::new_y()
            .label("power [kW]")
            .placement(HPlacement::Right)
            .formatter(move |mark, _range| format!("{:.0}", mark.value / scale)),
    ];

    Plot::new("torque_power")
        .legend(Legend::default())
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .allow_double_click_reset(false)
        .custom_y_axes(axes)
        .x_axis_label("speed [rev/min]")
        .include_x(0.0)
        .include_x(redline)
        .include_y(0.0)
        .include_y(torque_top)
        .show(ui, |plot_ui| {
            let live_torque: Vec<[f64; 2]> = telemetry
                .curve
                .points()
                .map(|p| [p.rpm, p.torque])
                .collect();
            let live_power: Vec<[f64; 2]> = telemetry
                .curve
                .points()
                .map(|p| [p.rpm, p.power * scale])
                .collect();
            plot_ui.line(
                Line::new("torque (live)", PlotPoints::new(live_torque))
                    .color(faint(TORQUE))
                    .width(2.0)
                    .style(LineStyle::Solid),
            );
            plot_ui.line(
                Line::new("power (live)", PlotPoints::new(live_power))
                    .color(faint(POWER))
                    .width(2.0)
                    .style(LineStyle::Solid),
            );
            if let Some(run) = pull {
                plot_ui.line(
                    Line::new(
                        "torque (pull)",
                        PlotPoints::new(run.points.iter().map(|p| [p.rpm, p.torque]).collect()),
                    )
                    .color(TORQUE)
                    .width(2.0),
                );
                plot_ui.line(
                    Line::new(
                        "power (pull)",
                        PlotPoints::new(
                            run.points.iter().map(|p| [p.rpm, p.power_kw * scale]).collect(),
                        ),
                    )
                    .color(POWER)
                    .width(2.0),
                );
            }
            plot_ui.vline(
                VLine::new("rpm now", telemetry.rpm)
                    .color(Color32::from_gray(200))
                    .width(1.0),
            );
        });
}

/// The axis top for a set of values: the highest one with headroom, and 1 when there are none.
fn top_value(values: impl Iterator<Item = f64>) -> f64 {
    let highest = values
        .filter(|value| value.is_finite())
        .fold(0.0_f64, f64::max);
    if highest > 0.0 {
        highest * HEADROOM
    } else {
        1.0
    }
}
