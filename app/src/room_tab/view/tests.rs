use eframe::egui::{pos2, vec2, Rect};
use rust_engine_sim::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
use rust_engine_sim::audio::propagation::AperturePositions;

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

/// Wrong version: the side is seen from the left, so the car points the wrong
/// way, or the axis the view does not show is zeroed.
#[test]
fn the_side_view_is_seen_from_the_right() {
    let side = view(Plane::Side);
    assert_eq!(side.to_screen([0.7, 2.0, 1.0]), pos2(380.0, 260.0));
    assert_eq!(
        side.to_world(pos2(380.0, 260.0), [0.7, 0.0, 0.0]),
        [0.7, 2.0, 1.0]
    );
    let top = view(Plane::Top);
    assert_eq!(top.to_world(pos2(380.0, 260.0), [0.0, 0.0, 1.2])[2], 1.2);
}

/// Wrong version: the value is kept inside the walls first and put on a step
/// after, which carries it to 0.65 m and an ear through the wall.
#[test]
fn a_drag_stops_short_of_a_wall_where_the_ears_still_fit() {
    let environment = AcousticEnvironment::load("cabin").expect("the shipped cabin");
    let room = environment.room().map(|room| (room.lo, room.hi));
    let top = view(Plane::Top);
    let from = [-0.37, -0.3, 1.15];
    let grab = top.to_screen(from);
    let pointer = grab + vec2((50.0 - from[0]) * top.scale, 0.0);
    let point = Drag::new(top, from, grab).at(pointer, true, room);
    assert!((point[0] - 0.625).abs() < 1e-6, "{point:?}");
    let listening = Listening {
        position: ListeningPosition::Custom(point),
        environment,
    };
    listening
        .listener(&AperturePositions::front_engine_single())
        .expect("a seat in the car");
}

/// Wrong version: the listener jumps to the pointer, so taking hold off centre
/// moves it by that much more.
#[test]
fn a_drag_moves_the_listener_as_far_as_the_pointer_moves() {
    let top = view(Plane::Top);
    let from = [1.9, -0.5, 1.2];
    let grab = top.to_screen(from) + vec2(4.0, 0.0);
    let drag = Drag::new(top, from, grab);
    let point = drag.at(grab + vec2(40.0, -80.0), true, None);
    for (axis, want) in [2.9, 1.5, 1.2].into_iter().enumerate() {
        assert!((point[axis] - want).abs() < 1e-6, "{point:?}");
    }
}

/// Wrong version: the label hides which side or how high, or the sign is read
/// the wrong way round.
#[test]
fn the_marker_says_what_its_view_cannot_show() {
    let words = |plane, x| marker_words(plane, [x, -0.5, 1.2]);
    assert_eq!(words(Plane::Side, 1.9), "you, 1.90 m right");
    assert_eq!(words(Plane::Side, -1.9), "you, 1.90 m left");
    assert_eq!(words(Plane::Side, -0.001), "you, in the middle");
    assert_eq!(words(Plane::Top, -1.9), "you, 1.20 m up");
}

/// Wrong version: the label is centred over the marker wherever that is, and
/// the edge of the picture cuts it.
#[test]
fn the_marker_label_stays_inside_the_picture() {
    let canvas = Rect::from_min_max(pos2(100.0, 100.0), pos2(500.0, 400.0));
    let size = vec2(120.0, 20.0);
    for marker in [
        pos2(300.0, 250.0),
        pos2(102.0, 102.0),
        pos2(498.0, 398.0),
        pos2(900.0, -50.0),
    ] {
        let label = marker_label(size, marker, canvas);
        assert!(canvas.contains_rect(label), "{marker:?}: {label:?}");
        assert!(!label.contains(marker), "{marker:?}: {label:?}");
    }
}
