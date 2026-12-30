//! The live graphs around the rev counter, drawn with `egui_plot`.
//!
//! Plots are read-only: no dragging, zooming or scrolling, so the axes always
//! show the engine's full speed range.

use eframe::egui::{self, Align2, Color32, FontId};
use egui_plot::{
    AxisHints, Corner, GridInput, GridMark, HPlacement, Legend, Line, LineStyle, Plot, PlotPoints,
    VLine,
};
use rust_engine_sim::ui::spectrum::{SpectrumAnalyzer, FLOOR_DB};
use rust_engine_sim::ui::telemetry::Telemetry;

/// Torque colour, solid for a pull and faint for the live curve.
const TORQUE: Color32 = Color32::from_rgb(235, 160, 60);
/// Power colour, solid for a pull and faint for the live curve.
const POWER: Color32 = Color32::from_rgb(90, 170, 230);
/// Alpha of the live curve when a pull is drawn over it.
const FAINT: u8 = 70;
/// Headroom above the highest torque, so the legend in the top band never sits on a curve.
const HEADROOM: f64 = 1.6;
/// Gridline divisions on the torque and power axes; both axes share them.
const DIVISIONS: usize = 5;
/// Narrowest and widest spacing of the torque plot's gridlines [points]; egui_plot's default.
const GRID_SPACING: (f32, f32) = (8.0, 300.0);
/// Room a speed label needs [points]. egui_plot fades a label in up to this
/// spacing, and skips one wider than the spacing.
const SPEED_LABEL_ROOM: f32 = 40.0;

/// Draws torque [N m] and power [kW] against speed [rev/min] from 0 to redline.
///
/// The power is drawn scaled onto the torque axis; the right-hand axis shows
/// kilowatts by undoing that scale, so both readings share one plot. Both axes
/// use round 1/2/5 steps with the same number of divisions, so the kilowatt
/// labels fall on round values too.
pub fn curve(ui: &mut egui::Ui, telemetry: &Telemetry) {
    let redline = if telemetry.redline.is_finite() && telemetry.redline > 0.0 {
        telemetry.redline
    } else {
        1.0
    };
    let pull = telemetry.last_pull.as_ref();
    let pull_points = || pull.into_iter().flat_map(|run| run.points.iter());
    let torque_max = max_value(
        telemetry
            .curve
            .points()
            .map(|p| p.torque)
            .chain(pull_points().map(|p| p.torque)),
    );
    let power_max = max_value(
        telemetry
            .curve
            .points()
            .map(|p| p.power)
            .chain(pull_points().map(|p| p.power_kw)),
    );
    let divisions = DIVISIONS as f64;
    let torque_step = nice_step(torque_max * HEADROOM / divisions);
    let power_step = nice_step(power_max * HEADROOM / divisions);
    // One power step lands exactly on one torque gridline, so the power labels
    // on the torque gridlines read as round kilowatts.
    let scale = torque_step / power_step;
    let torque_top = torque_step * divisions;
    let power_decimals = (-power_step.log10()).ceil().max(0.0) as usize;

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
            .formatter(move |mark, _range| format!("{:.*}", power_decimals, mark.value / scale)),
    ];

    Plot::new("torque_power")
        .legend(Legend::default().position(Corner::LeftTop))
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .allow_double_click_reset(false)
        .custom_x_axes(vec![AxisHints::new_x()
            .label("speed [rev/min]")
            .label_spacing(SPEED_LABEL_ROOM / 2.0..=SPEED_LABEL_ROOM)])
        .custom_y_axes(axes)
        .grid_spacing(GRID_SPACING.0..=GRID_SPACING.1)
        .x_grid_spacer(speed_marks)
        .y_grid_spacer(move |_input| {
            (0..=DIVISIONS)
                .map(|k| GridMark {
                    value: k as f64 * torque_step,
                    step_size: torque_step,
                })
                .collect()
        })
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
                            run.points
                                .iter()
                                .map(|p| [p.rpm, p.power_kw * scale])
                                .collect(),
                        ),
                    )
                    .color(POWER)
                    .width(2.0),
                );
            }
            // Unnamed, so the legend skips it (egui_plot hides empty names).
            plot_ui.vline(
                VLine::new("", telemetry.rpm)
                    .color(Color32::from_gray(200))
                    .width(1.0),
            );
        });
}

/// Gridlines of the speed axis: every 1000 rev/min where the plot is wide
/// enough to label each one, every 2000 where it is not.
fn speed_marks(input: GridInput) -> Vec<GridMark> {
    // `base_step_size` is the speed that the narrowest gridline spacing covers.
    let points_per_1000 = 1000.0 * f64::from(GRID_SPACING.0) / input.base_step_size;
    let step = if points_per_1000 >= f64::from(SPEED_LABEL_ROOM) {
        1000.0
    } else {
        2000.0
    };
    let (low, high) = input.bounds;
    ((low / step).ceil() as i64..=(high / step).floor() as i64)
        .map(|k| GridMark {
            value: k as f64 * step,
            step_size: step,
        })
        .collect()
}

/// The smallest 1, 2 or 5 times a power of ten that is at least `raw`.
///
/// Falls back to 1 for a value that is not a positive number, so a step always exists.
fn nice_step(raw: f64) -> f64 {
    if !(raw.is_finite() && raw > 0.0) {
        return 1.0;
    }
    let magnitude = 10f64.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|multiple| multiple * magnitude)
        .find(|step| *step >= raw)
        .unwrap_or(10.0 * magnitude)
}

/// The highest finite value, or 1 when there is none above zero, so a scale always exists.
fn max_value(values: impl Iterator<Item = f64>) -> f64 {
    let highest = values
        .filter(|value| value.is_finite())
        .fold(0.0_f64, f64::max);
    if highest > 0.0 {
        highest
    } else {
        1.0
    }
}

/// Colour of the cylinder pressure loop.
const PRESSURE: Color32 = Color32::from_rgb(230, 120, 90);
/// Lowest frequency on the spectrum axis [Hz].
const AXIS_LOW_HZ: f64 = 20.0;
/// Highest frequency on the spectrum axis [Hz].
const AXIS_HIGH_HZ: f64 = 16_000.0;
/// Colour of the spectrum trace.
const LEVEL: Color32 = Color32::from_rgb(120, 210, 150);
/// Frequencies labelled on the spectrum's log axis [Hz].
const LABELLED_HZ: [f64; 10] = [
    20.0, 50.0, 100.0, 200.0, 500.0, 1_000.0, 2_000.0, 5_000.0, 10_000.0, 16_000.0,
];

/// Cylinder pressure against volume, from the logged cycle.
///
/// `pv` holds (volume [cc], pressure [bar]) pairs.
pub fn cylinder_pressure(ui: &mut egui::Ui, telemetry: &Telemetry) {
    let loop_points: Vec<[f64; 2]> = telemetry
        .pv
        .iter()
        .map(|&(volume, pressure)| [volume, pressure])
        .collect();
    Plot::new("cylinder_pressure")
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .allow_double_click_reset(false)
        .x_axis_label("volume [cc]")
        .y_axis_label("pressure [bar]")
        .include_y(0.0)
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new("pressure", PlotPoints::new(loop_points))
                    .color(PRESSURE)
                    .width(2.0),
            );
        });
}

/// The spectrum of the audio on a log frequency axis, in dB, with the firing
/// frequency and its second and third multiples marked.
pub fn spectrum(ui: &mut egui::Ui, analyzer: &SpectrumAnalyzer, telemetry: &Telemetry) {
    let points: Vec<[f64; 2]> = analyzer
        .bands()
        .iter()
        .enumerate()
        .map(|(index, &level)| {
            let hz = f64::from(SpectrumAnalyzer::band_frequency(index));
            [log_hz(hz), level_db(level)]
        })
        .collect();
    let firing = firing_frequency(telemetry.rpm, telemetry.cylinders);
    let axis_low = log_hz(AXIS_LOW_HZ);
    let axis_high = log_hz(AXIS_HIGH_HZ);

    let response = Plot::new("spectrum")
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .allow_double_click_reset(false)
        .x_axis_label("frequency [Hz]")
        .y_axis_label("level [dB]")
        .x_axis_formatter(|mark, _range| format_hz(10f64.powf(mark.value)))
        .x_grid_spacer(|_input| {
            LABELLED_HZ
                .iter()
                .map(|&hz| GridMark {
                    value: log_hz(hz),
                    step_size: 1.0,
                })
                .collect()
        })
        .include_x(axis_low)
        .include_x(axis_high)
        .include_y(f64::from(FLOOR_DB))
        .include_y(0.0)
        .show(ui, |plot_ui| {
            // With no sound the analyzer holds the floor, which would draw a
            // misleading flat line, so the trace is left out.
            if analyzer.is_live() {
                plot_ui.line(
                    Line::new("level", PlotPoints::new(points))
                        .color(LEVEL)
                        .width(1.5),
                );
            }
            for harmonic in 1..=3u32 {
                let hz = firing * f64::from(harmonic);
                if hz.is_finite() && hz > 0.0 {
                    plot_ui.vline(
                        VLine::new(format!("{harmonic}x firing"), log_hz(hz))
                            .color(Color32::from_rgba_unmultiplied(200, 200, 200, 60))
                            .width(1.0),
                    );
                }
            }
        });

    if !analyzer.is_live() {
        ui.painter().text(
            response.response.rect.center(),
            Align2::CENTER_CENTER,
            "no sound",
            FontId::proportional(16.0),
            Color32::from_gray(140),
        );
    }
}

/// Firing frequency of a four-stroke engine [Hz]: each cylinder fires every two revolutions.
pub fn firing_frequency(rpm: f64, cylinders: usize) -> f64 {
    rpm / 120.0 * cylinders as f64
}

/// Position of a frequency on the log axis: its base-10 logarithm.
pub fn log_hz(hz: f64) -> f64 {
    hz.log10()
}

/// Decibels of a band level stored as `0..=1` over the analyser's floor.
fn level_db(level: f32) -> f64 {
    f64::from(FLOOR_DB) + f64::from(level) * f64::from(-FLOOR_DB)
}

/// A frequency label: hertz below a kilohertz, kilohertz above.
fn format_hz(hz: f64) -> String {
    if hz >= 1_000.0 {
        format!("{:.0}k", hz / 1_000.0)
    } else {
        format!("{hz:.0}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn firing_frequency_is_one_pulse_per_cylinder_every_two_revolutions() {
        assert_eq!(firing_frequency(750.0, 8), 50.0);
        assert!((firing_frequency(6000.0, 4) - 200.0).abs() < 1e-12);
        assert_eq!(firing_frequency(0.0, 6), 0.0);
    }

    #[test]
    fn the_firing_harmonics_are_whole_multiples_of_the_firing_frequency() {
        let firing = firing_frequency(3000.0, 4);
        assert!((firing * 2.0 - 200.0).abs() < 1e-12);
        assert!((firing * 3.0 - 300.0).abs() < 1e-12);
    }

    #[test]
    fn the_log_axis_puts_a_decade_one_unit_apart() {
        assert!((log_hz(1_000.0) - 3.0).abs() < 1e-12);
        assert!((log_hz(100.0) - 2.0).abs() < 1e-12);
        assert!((log_hz(10_000.0) - log_hz(1_000.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn equal_frequency_ratios_are_equal_distances_on_the_log_axis() {
        let octave = log_hz(2_000.0) - log_hz(1_000.0);
        assert!((log_hz(400.0) - log_hz(200.0) - octave).abs() < 1e-12);
        assert!((log_hz(16_000.0) - log_hz(8_000.0) - octave).abs() < 1e-12);
    }

    #[test]
    fn the_display_range_spans_about_two_point_nine_decades() {
        let span = log_hz(16_000.0) - log_hz(20.0);
        assert!((span - (800.0_f64).log10()).abs() < 1e-12);
        assert!((span - 2.903).abs() < 1e-3);
    }

    #[test]
    fn grid_steps_are_round_and_cover_the_value() {
        assert_eq!(nice_step(0.7), 1.0);
        assert_eq!(nice_step(2.0), 2.0);
        assert_eq!(nice_step(3.1), 5.0);
        assert_eq!(nice_step(61.0), 100.0);
        assert_eq!(nice_step(0.0), 1.0);
        assert_eq!(nice_step(f64::NAN), 1.0);
    }
}
