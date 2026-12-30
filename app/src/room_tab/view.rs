//! The Room tab's picture of the listening scene, in vehicle coordinates [m]
//! (X right, Y forward, Z up).

use eframe::egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke, StrokeKind, Ui, Vec2};
use rust_engine_sim::audio::car_body::CarBody;
use rust_engine_sim::ui::telemetry::Heard;

/// Most points a metre is drawn as, so that a small scene is not blown up.
const MAX_SCALE: f32 = 100.0;
/// Room left round the scene inside the canvas [pt].
const MARGIN: f32 = 36.0;
/// How near its centre the listener can be taken hold of [pt].
pub const GRAB: f32 = 14.0;
/// How far inside a wall, and above the floor, a drag stops [m].
const CLEAR: f32 = 0.1;

pub const LISTENER: Color32 = Color32::from_rgb(230, 70, 60);
pub const MOUTH: Color32 = Color32::from_rgb(240, 160, 50);
pub const BLOCK: Color32 = Color32::from_gray(150);
pub const WALL: Color32 = Color32::from_rgb(120, 170, 230);
const CANVAS_FILL: Color32 = Color32::from_gray(22);
const BODY: Color32 = Color32::from_gray(110);
const GROUND: Color32 = Color32::from_rgb(130, 105, 70);

/// Which way the scene is looked at.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Plane {
    /// From above: +x to the right, +y up.
    #[default]
    Top,
    /// From the car's right: +y to the right, +z up.
    Side,
}

impl Plane {
    /// The vehicle axes drawn to the right and upwards.
    pub fn axes(self) -> [usize; 2] {
        match self {
            Self::Top => [0, 1],
            Self::Side => [1, 2],
        }
    }
}

/// One plane of the scene on the screen.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct View {
    pub plane: Plane,
    /// Points a metre, the same along both axes.
    pub scale: f32,
    /// Where on the screen `middle` is drawn.
    pub centre: Pos2,
    pub middle: [f32; 3],
}

impl View {
    pub fn to_screen(self, point: [f32; 3]) -> Pos2 {
        let [h, v] = self.plane.axes();
        let right = (point[h] - self.middle[h]) * self.scale;
        let up = (point[v] - self.middle[v]) * self.scale;
        self.centre + Vec2::new(right, -up)
    }

    /// The point drawn at `at`, its third coordinate that of `keep`.
    #[cfg(test)]
    pub fn to_world(self, at: Pos2, keep: [f32; 3]) -> [f32; 3] {
        let [h, v] = self.plane.axes();
        let from_centre = at - self.centre;
        let mut point = keep;
        point[h] = self.middle[h] + from_centre.x / self.scale;
        point[v] = self.middle[v] - from_centre.y / self.scale;
        point
    }

    /// The view that shows the car, the listener and every wall that has a
    /// place, in the middle of `rect`.
    pub fn fit(plane: Plane, rect: Rect, heard: &Heard, listener: [f32; 3]) -> Self {
        let (mut low, mut high) = (listener, listener);
        let mut take = |point: [f32; 3]| {
            for axis in 0..3 {
                if point[axis].is_finite() {
                    low[axis] = low[axis].min(point[axis]);
                    high[axis] = high[axis].max(point[axis]);
                }
            }
        };
        take(heard.block);
        heard.mouths.iter().for_each(|&mouth| take(mouth));
        if let Some(car) = &heard.car {
            let (w, l) = (0.5 * car.width, 0.5 * car.length);
            // From the road, so that a side view keeps its ground line.
            take([-w, -l, 0.0]);
            take([w, l, car.height]);
        }
        if let Some((lo, hi)) = heard.room {
            take(lo);
            take(hi);
        }
        let [h, v] = plane.axes();
        let span = |axis: usize| (high[axis] - low[axis]).max(0.1);
        let scale = ((rect.width() - 2.0 * MARGIN) / span(h))
            .min((rect.height() - 2.0 * MARGIN) / span(v))
            .clamp(1.0, MAX_SCALE);
        let middle = std::array::from_fn(|axis| 0.5 * (low[axis] + high[axis]));
        Self {
            plane,
            scale,
            centre: rect.center(),
            middle,
        }
    }
}

/// A dragged coordinate on the nearest 5 cm.
pub fn snap(value: f32) -> f32 {
    (value * 20.0).round() / 20.0
}

/// The listener being moved in one view.
#[derive(Debug, Clone, Copy)]
pub struct Drag {
    /// The view as it was when the drag began, held so that the picture does
    /// not move under the pointer.
    pub view: View,
    /// Where the listener was.
    pub from: [f32; 3],
    /// Where the pointer took hold.
    grab: Pos2,
}

impl Drag {
    pub fn new(view: View, from: [f32; 3], grab: Pos2) -> Self {
        Self { view, from, grab }
    }

    /// Where the listener is with the pointer at `pointer`: moved as far as
    /// the pointer has, put on a step if `snapped`, then kept inside the
    /// walls. The axis the view does not show stays.
    pub fn at(&self, pointer: Pos2, snapped: bool, room: Option<([f32; 3], [f32; 3])>) -> [f32; 3] {
        let mut point = self.from;
        if pointer == self.grab {
            return point;
        }
        let moved = (pointer - self.grab) / self.view.scale;
        for (axis, by) in self.view.plane.axes().into_iter().zip([moved.x, -moved.y]) {
            let value = self.from[axis] + by;
            let value = if snapped { snap(value) } else { value };
            point[axis] = inside(value, axis, room);
        }
        point
    }
}

/// `value` of one axis kept clear of the walls, and on Z of the floor or road.
fn inside(value: f32, axis: usize, room: Option<([f32; 3], [f32; 3])>) -> f32 {
    let (low, high) = room.map_or((f32::NEG_INFINITY, f32::INFINITY), |(lo, hi)| {
        (lo[axis], hi[axis])
    });
    let low = if axis == 2 { low.max(0.0) } else { low };
    value.min(high - CLEAR).max(low + CLEAR)
}

/// Draws the scene into `rect`, the listener last so that nothing hides it.
pub fn paint(ui: &Ui, rect: Rect, view: &View, heard: &Heard, listener: [f32; 3]) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, CANVAS_FILL);
    let text = |at: Pos2, align: Align2, words: &str, color: Color32| {
        painter.text(at, align, words, FontId::proportional(12.0), color);
    };
    if let Some(car) = &heard.car {
        paint_car(&painter, view, car);
    }
    if let Some(room) = heard.room {
        paint_walls(&painter, rect, view, room);
    }
    if view.plane == Plane::Side {
        let road = view.to_screen([0.0; 3]).y;
        painter.hline(rect.x_range(), road, Stroke::new(1.0, GROUND));
        text(
            Pos2::new(rect.right() - 8.0, road + 3.0),
            Align2::RIGHT_TOP,
            "ground",
            GROUND,
        );
    }
    // Over the lines, on its own ground, so that a wall does not cross it out.
    let caption = match view.plane {
        Plane::Top => "Seen from above. The front of the car is up.",
        Plane::Side => "Seen from the right side. The front of the car is right.",
    };
    let words = painter.layout_no_wrap(
        caption.to_string(),
        FontId::proportional(12.0),
        Color32::from_gray(170),
    );
    let corner = rect.left_top() + Vec2::new(8.0, 6.0);
    let under = Rect::from_min_size(corner, words.size()).expand(3.0);
    painter.rect_filled(under, 2.0, CANVAS_FILL);
    painter.galley(corner, words, Color32::from_gray(170));
    let block = view.to_screen(heard.block);
    painter.rect_filled(Rect::from_center_size(block, Vec2::splat(10.0)), 1.0, BLOCK);
    for &mouth in &heard.mouths {
        painter.circle_stroke(view.to_screen(mouth), 4.0, Stroke::new(2.0, MOUTH));
    }
    let at = view.to_screen(listener);
    painter.circle(at, 7.0, LISTENER, Stroke::new(2.0, Color32::WHITE));
    let words = painter.layout_no_wrap(
        marker_words(view.plane, listener),
        FontId::proportional(12.0),
        Color32::WHITE,
    );
    // On its own ground, so that the car's lines do not run through it.
    let pad = Vec2::splat(3.0);
    let ground = marker_label(words.size() + 2.0 * pad, at, rect);
    painter.rect_filled(ground, 3.0, CANVAS_FILL);
    painter.galley(ground.min + pad, words, Color32::WHITE);
}

/// What the listener's label says: the coordinate the view cannot show, without
/// which a place beside the car looks like one inside it.
pub fn marker_words(plane: Plane, [x, _, z]: [f32; 3]) -> String {
    match plane {
        Plane::Top => format!("you, {z:.2} m up"),
        // What would be written as 0.00 m is neither right nor left.
        Plane::Side if x.abs() < 0.005 => "you, in the middle".to_string(),
        Plane::Side => {
            let side = if x > 0.0 { "right" } else { "left" };
            format!("you, {:.2} m {side}", x.abs())
        }
    }
}

/// Where a label of `size` goes for a marker at `marker`: over it, under it at
/// the top of `canvas`, and never past an edge.
pub fn marker_label(size: Vec2, marker: Pos2, canvas: Rect) -> Rect {
    // Clear of the marker and its ring.
    let gap = 10.0;
    let over = marker.y - gap - size.y;
    let top = if over < canvas.top() {
        marker.y + gap
    } else {
        over
    };
    let left = marker.x - 0.5 * size.x;
    let corner = Pos2::new(
        left.min(canvas.right() - size.x).max(canvas.left()),
        top.min(canvas.bottom() - size.y).max(canvas.top()),
    );
    Rect::from_min_size(corner, size)
}

/// The car's outline: the lower body, the boot and the cabin.
fn paint_car(painter: &Painter, view: &View, car: &CarBody) {
    let (w, l, c) = (0.5 * car.width, 0.5 * car.length, 0.5 * car.cabin_width);
    let boxes = [
        ([-w, -l, car.ground_clearance], [w, l, car.bonnet_height]),
        (
            [-w, -l, car.bonnet_height],
            [w, car.cabin_rear, car.boot_height],
        ),
        (
            [-c, car.cabin_rear, car.bonnet_height],
            [c, car.cabin_front, car.height],
        ),
    ];
    for (low, high) in boxes {
        painter.rect_stroke(
            Rect::from_two_pos(view.to_screen(low), view.to_screen(high)),
            2.0,
            Stroke::new(1.0, BODY),
            StrokeKind::Middle,
        );
    }
}

/// A line along each side of the room that has an end. A line stops at the
/// walls beside it, or at the edge of the picture where there is none.
fn paint_walls(painter: &Painter, rect: Rect, view: &View, (lo, hi): ([f32; 3], [f32; 3])) {
    let [h, v] = view.plane.axes();
    let (low, high) = (view.to_screen(lo), view.to_screen(hi));
    let or = |value: f32, edge: f32| if value.is_finite() { value } else { edge };
    let (left, right) = (or(low.x, rect.left()), or(high.x, rect.right()));
    let (top, bottom) = (or(high.y, rect.top()), or(low.y, rect.bottom()));
    let stroke = Stroke::new(2.0, WALL);
    for (bound, x) in [(lo[h], low.x), (hi[h], high.x)] {
        if bound.is_finite() {
            painter.line_segment([Pos2::new(x, top), Pos2::new(x, bottom)], stroke);
        }
    }
    for (bound, y) in [(lo[v], low.y), (hi[v], high.y)] {
        if bound.is_finite() {
            painter.line_segment([Pos2::new(left, y), Pos2::new(right, y)], stroke);
        }
    }
}

#[cfg(test)]
mod tests;
