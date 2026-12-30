use eframe::egui::pos2;

use super::*;

/// The brief's view: 40 pt a metre, the origin at (300, 300).
fn view(plane: Plane) -> View {
    View {
        plane,
        scale: 40.0,
        centre: pos2(300.0, 300.0),
        middle: [0.0; 3],
    }
}

/// Wrong version: forward is drawn downwards, as screen rows count.
#[test]
fn the_top_view_has_right_to_the_right_and_front_up() {
    let top = view(Plane::Top);
    assert_eq!(top.to_screen([1.0, 2.0, 0.7]), pos2(340.0, 220.0));
    assert_eq!(
        top.to_world(pos2(340.0, 220.0), [0.0, 0.0, 0.7]),
        [1.0, 2.0, 0.7]
    );
}

/// Wrong version: a dragged value is cut down to a step, not rounded to it.
#[test]
fn a_dragged_value_goes_to_the_nearest_five_centimetres() {
    assert!((snap(1.2349) - 1.25).abs() < 1e-6, "{}", snap(1.2349));
    assert!((snap(-0.374) + 0.35).abs() < 1e-6, "{}", snap(-0.374));
}
