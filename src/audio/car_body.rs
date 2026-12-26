//! The car's body as an obstacle between the sources and the listener.
//!
//! Sound does not stop at a bonnet or a boot lid as a ray would: at the firing
//! tone the wavelength is as long as the parts, so it bends round them. The
//! body is taken as a few solid axis-aligned boxes in vehicle coordinates (X
//! right, Y forward, Z up, origin at the car's centre on the ground). Where the
//! straight line to an ear is blocked, the sound takes the shortest ways round:
//! over, under through the gap above the road, and past either side. Each loses
//! what a barrier of that detour takes.
//!
//! The loss of a path is Kurze and Anderson's fit to Maekawa's chart (J. Sound
//! Vib. 1971), `5 + 20 log10(x / tanh x)` dB with `x = sqrt(2 pi N)` and the
//! Fresnel number `N = 2 (path - direct) / wavelength`. A line that only just
//! clears an edge already loses a little: the same with `tan` for negative `N`,
//! down to about -0.2. Two edges are handled by the factor of ISO 9613-2
//! (clause 7.4, equation 15), `C3 = (1 + (5 lambda/e)^2) / (1/3 + (5 lambda/e)^2)`
//! on `N`, with `e` the distance along the path between its first and last
//! edge, and the loss is capped at that standard's 20 dB for one edge and 25 dB
//! for two. The standard counts an edge or does not, which would step the level
//! as a listener moves: here the factor and the higher cap come in over the
//! same detour as a line takes to go fully into shadow.
//!
//! Left out, for stage 2: the engine bay as a space of its own, and what comes
//! through the panels.

use std::f32::consts::{FRAC_1_SQRT_2, PI, TAU};

use serde::{Deserialize, Serialize};

use crate::audio::propagation::{distance, dot, normalize, Aperture, SPEED_OF_SOUND_AIR};

/// Octave bands the diffraction filters are designed at.
pub const DIFFRACTION_BANDS: usize = 7;

/// Centre frequencies of those bands [Hz].
pub const DIFFRACTION_CENTRES_HZ: [f32; DIFFRACTION_BANDS] =
    [125.0, 250.0, 500.0, 1_000.0, 2_000.0, 4_000.0, 8_000.0];

/// ISO 9613-2's limits on a barrier's attenuation, for one edge and two [dB].
const SINGLE_EDGE_CAP_DB: f32 = 20.0;
const DOUBLE_EDGE_CAP_DB: f32 = 25.0;

/// Paths kept round the body.
pub const MAX_ARRIVALS: usize = 3;

/// Fresnel number at 125 Hz of a detour by which what it brings has its full
/// share: the width of the transition on the lit side, mirrored. It fades in
/// the other ways round as the line of sight closes and a second edge as a
/// path starts to bend over it, which would otherwise appear all at once.
const ONSET: f32 = 0.2;

/// How far outside a face a point taken to it sits [m].
const SKIN: f32 = 0.005;

/// Half the width of the front and rear grilles [m] [est].
const GRILLE_HALF_WIDTH: f32 = 0.4;

/// A car's outline [m].
///
/// The default is a three-box saloon of the BMW E92 M3's outer size: length,
/// width and height are BMW's published 4.615, 1.804 and 1.418 m (wheelbase
/// 2.761 m; wheels are not modelled). Everything else is an estimate, marked
/// `[est]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CarBody {
    pub length: f32,
    pub width: f32,
    pub height: f32,
    /// Underside above the road [est].
    pub ground_clearance: f32,
    /// Top of the lower body, the bonnet and waist line [est].
    pub bonnet_height: f32,
    /// Top of the boot lid [est].
    pub boot_height: f32,
    /// Forward end of the cabin, between windscreen base and roof [est].
    pub cabin_front: f32,
    /// Rear end of the cabin, between roof and boot lid [est].
    pub cabin_rear: f32,
    /// Width of the glasshouse [est].
    pub cabin_width: f32,
}

impl Default for CarBody {
    fn default() -> Self {
        Self {
            length: 4.615,
            width: 1.804,
            height: 1.418,
            ground_clearance: 0.12,
            bonnet_height: 0.90,
            boot_height: 1.02,
            cabin_front: 0.45,
            cabin_rear: -1.25,
            cabin_width: 1.45,
        }
    }
}

impl CarBody {
    /// The saloon's proportions at another outer size.
    fn sized(length: f32, width: f32, height: f32) -> Self {
        let saloon = Self::default();
        let (along, up) = (length / saloon.length, height / saloon.height);
        Self {
            length,
            width,
            height,
            ground_clearance: saloon.ground_clearance,
            bonnet_height: saloon.bonnet_height * up,
            boot_height: saloon.boot_height * up,
            cabin_front: saloon.cabin_front * along,
            cabin_rear: saloon.cabin_rear * along,
            cabin_width: saloon.cabin_width * width / saloon.width,
        }
    }

    /// The body of a car whose engine block sits at `block`, where nothing
    /// says otherwise: the saloon for a front engine, and the outer size of a
    /// Ferrari 458 (mid) or a Porsche 911 (992, rear) for the others.
    pub fn for_engine_at(block: [f64; 3]) -> Self {
        if block[1] < -1.0 {
            Self::sized(4.519, 1.852, 1.298)
        } else if block[1] < 0.0 {
            Self::sized(4.527, 1.937, 1.213)
        } else {
            Self::default()
        }
    }

    fn solid(&self) -> Solid {
        let (l, w) = (0.5 * self.length, 0.5 * self.width);
        let mut solid = Solid::default();
        solid.add([-w, -l, self.ground_clearance], [w, l, self.bonnet_height]);
        // The upper boxes reach down into the lower one, so that no path can
        // slip between two faces that only touch.
        let root = self.bonnet_height - 0.05;
        if self.boot_height > self.bonnet_height {
            solid.add(
                [-w + SKIN, -l + SKIN, root],
                [w - SKIN, self.cabin_rear + 0.05, self.boot_height],
            );
        }
        let c = 0.5 * self.cabin_width;
        solid.add(
            [-c, self.cabin_rear, root],
            [c, self.cabin_front, self.height],
        );
        solid
    }

    /// Whether `point` is inside the body.
    pub fn contains(&self, point: [f32; 3]) -> bool {
        self.solid().contains(point)
    }

    /// Where a source's sound leaves the body from.
    ///
    /// A tailpipe ends at the bumper: one that its coordinates put inside the
    /// outline is seen by the body from the face it is nearest to, and keeps
    /// its own place for everything else.
    ///
    /// Anything else inside (the block, an intake under the bonnet) is heard
    /// from the openings, half the power each: the gap below the engine and
    /// the grille at the nearer end. This is a placeholder until the engine
    /// bay is a space of its own (stage 2).
    pub fn radiators(&self, aperture: Aperture, tailpipe: bool) -> Radiators {
        let own = Radiator {
            aperture,
            seen_from: aperture.position,
            amplitude: 1.0,
        };
        let mut radiators = Radiators {
            list: [own; 2],
            count: 1,
        };
        let [x, y, z] = aperture.position;
        if !self.contains(aperture.position) {
            return radiators;
        }
        let (l, w) = (0.5 * self.length, 0.5 * self.width);
        if tailpipe {
            let faces = [
                (y + l, [x, -l - SKIN, z]),
                (l - y, [x, l + SKIN, z]),
                (x + w, [-w - SKIN, y, z]),
                (w - x, [w + SKIN, y, z]),
            ];
            if let Some(&(_, point)) = faces.iter().min_by(|a, b| a.0.total_cmp(&b.0)) {
                radiators.list[0].seen_from = point;
            }
            return radiators;
        }
        let ahead = if y < 0.0 { -1.0 } else { 1.0 };
        let openings = [
            ([x, y, self.ground_clearance - SKIN], [0.0, 0.0, -1.0]),
            (
                [
                    x.clamp(-GRILLE_HALF_WIDTH, GRILLE_HALF_WIDTH),
                    ahead * (l + SKIN),
                    // Middle of the grille [est].
                    0.65 * self.bonnet_height,
                ],
                [0.0, ahead, 0.0],
            ),
        ];
        for (radiator, (position, facing)) in radiators.list.iter_mut().zip(openings) {
            *radiator = Radiator {
                aperture: Aperture::new(position, aperture.area, facing),
                seen_from: position,
                amplitude: FRAC_1_SQRT_2,
            };
        }
        radiators.count = 2;
        radiators
    }

    /// How sound from `from` reaches `to`.
    ///
    /// With `bounced`, `to` is an ear mirrored below the road and the line to
    /// it is the reflection off the road, which the body's own mirror image
    /// stands in the way of after the bounce.
    ///
    /// Allocates nothing.
    pub fn arrivals(&self, from: [f32; 3], to: [f32; 3], bounced: bool) -> Arrivals {
        let real = self.solid();
        let solid = if bounced { real.with_mirror() } else { real };
        let direct = distance(from, to);
        let plain = Arrival {
            length: direct,
            toward: to,
            gain: [1.0; DIFFRACTION_BANDS],
        };
        let mut arrivals = Arrivals {
            list: [plain; MAX_ARRIVALS],
            count: 1,
        };
        if solid.contains(from) || solid.contains(to) || direct < 1.0e-3 {
            return arrivals;
        }
        if solid.clear(from, to) {
            let detour = solid.nearest_edge_detour(from, to);
            arrivals.list[0].gain = std::array::from_fn(|band| {
                let n = -fresnel(detour, DIFFRACTION_CENTRES_HZ[band]);
                amplitude(barrier_loss_db(n, 0.0, 0.0, DIFFRACTION_CENTRES_HZ[band]))
            });
            return arrivals;
        }

        let mut routes: [Option<Route>; 5] = [None; 5];
        let along = normalize(std::array::from_fn(|i| to[i] - from[i]));
        let up = if along[2].abs() < 0.999 {
            [0.0, 0.0, 1.0]
        } else {
            [0.0, 1.0, 0.0]
        };
        let rise = dot(up, along);
        let upward = normalize(std::array::from_fn(|i| up[i] - rise * along[i]));
        let sideways = cross(along, upward);
        // With the mirrored body there, the way over is over the car and the
        // way under is under its image; between the two is the gap above the
        // road, where a path may bend off either floor.
        const ALL: [f32; 2] = [f32::NEG_INFINITY, f32::INFINITY];
        let (above, below) = if bounced {
            ([0.0, f32::INFINITY], [f32::NEG_INFINITY, 0.0])
        } else {
            (ALL, ALL)
        };
        for (slot, (axis, side, heights)) in routes.iter_mut().zip([
            (upward, 1.0, above),
            (upward, -1.0, below),
            (sideways, 1.0, ALL),
            (sideways, -1.0, ALL),
        ]) {
            *slot = solid.route(from, to, axis, side, heights);
        }
        if bounced {
            let gap = self.ground_clearance + ON_FACE;
            routes[4] = solid.route(from, to, upward, 0.0, [-gap, gap]);
        }
        routes.sort_unstable_by(|a, b| {
            let length = |r: &Option<Route>| r.map_or(f32::INFINITY, |r| r.length);
            length(a).total_cmp(&length(b))
        });

        let Some(shortest) = routes[0] else {
            // Shut in on every side: what two edges can take at most.
            arrivals.list[0].gain = [amplitude(DOUBLE_EDGE_CAP_DB); DIFFRACTION_BANDS];
            return arrivals;
        };
        let others = onset(shortest.length - direct);
        let gains = |route: &Route, weight: f32| -> [f32; DIFFRACTION_BANDS] {
            std::array::from_fn(|band| {
                let hz = DIFFRACTION_CENTRES_HZ[band];
                let n = fresnel((route.length - direct).max(0.0), hz);
                weight * amplitude(barrier_loss_db(n, route.spread, route.second, hz))
            })
        };
        arrivals.count = 0;
        for (i, route) in routes.iter().flatten().take(MAX_ARRIVALS).enumerate() {
            let weight = if i == 0 { 1.0 } else { others };
            arrivals.list[i] = Arrival {
                length: route.length,
                toward: route.toward,
                gain: gains(route, weight),
            };
            arrivals.count += 1;
        }
        // The last place kept is shared with the first path left out as their
        // lengths meet, so that which of the two is longer does not matter.
        if let (Some(last), Some(next)) = (routes[MAX_ARRIVALS - 1], routes[MAX_ARRIVALS]) {
            let share = 0.5 * (1.0 - onset(next.length - last.length));
            let other = gains(&next, others);
            for (gain, other) in arrivals.list[MAX_ARRIVALS - 1].gain.iter_mut().zip(other) {
                *gain += share * (other - *gain);
            }
        }
        arrivals
    }
}

/// Fresnel number of a detour [m] at `hz`.
fn fresnel(detour: f32, hz: f32) -> f32 {
    2.0 * detour * hz / SPEED_OF_SOUND_AIR
}

/// The share a detour [m] has come to, 0 at none.
fn onset(detour: f32) -> f32 {
    (fresnel(detour, DIFFRACTION_CENTRES_HZ[0]) / ONSET).clamp(0.0, 1.0)
}

fn amplitude(loss_db: f32) -> f32 {
    10f32.powf(-loss_db / 20.0)
}

/// Attenuation of a path round a barrier [dB], positive for a loss.
///
/// `n` is the Fresnel number, negative where the line of sight is clear.
/// `spread` is the distance between the first and last edge [m] and `second`
/// how far a second edge counts, from 0 for one edge to 1 for two.
pub fn barrier_loss_db(n: f32, spread: f32, second: f32, hz: f32) -> f32 {
    let c3 = if second > 0.0 && spread > 0.0 {
        let ratio = (5.0 * SPEED_OF_SOUND_AIR / (hz * spread)).powi(2);
        1.0 + second * ((1.0 + ratio) / (1.0 / 3.0 + ratio) - 1.0)
    } else {
        1.0
    };
    let x = (TAU * n.abs() * c3).sqrt();
    let fit = if x < 1.0e-3 {
        1.0
    } else if n > 0.0 {
        x / x.tanh()
    } else if x < 0.45 * PI {
        x / x.tan()
    } else {
        0.0
    };
    let cap = SINGLE_EDGE_CAP_DB + second * (DOUBLE_EDGE_CAP_DB - SINGLE_EDGE_CAP_DB);
    (5.0 + 20.0 * fit.max(1.0e-6).log10()).clamp(0.0, cap)
}

/// One way for sound to arrive.
#[derive(Debug, Clone, Copy)]
pub struct Arrival {
    /// Length of the path [m].
    pub length: f32,
    /// The point it leaves the source towards.
    pub toward: [f32; 3],
    /// What the body leaves of it in each band [-].
    pub gain: [f32; DIFFRACTION_BANDS],
}

/// The ways sound gets from one point to another.
#[derive(Debug, Clone, Copy)]
pub struct Arrivals {
    list: [Arrival; MAX_ARRIVALS],
    count: usize,
}

impl Arrivals {
    pub fn paths(&self) -> &[Arrival] {
        &self.list[..self.count]
    }

    /// Whether this is the straight line, untouched.
    pub fn is_free(&self) -> bool {
        self.count == 1 && self.list[0].gain.iter().all(|&g| g == 1.0)
    }

    /// What the paths together leave of each band relative to a free line
    /// `direct` metres long, adding their powers [-].
    pub fn power_sum(&self, direct: f32) -> [f32; DIFFRACTION_BANDS] {
        std::array::from_fn(|band| {
            self.paths()
                .iter()
                .map(|p| (p.gain[band] * direct / p.length.max(0.1)).powi(2))
                .sum::<f32>()
                .sqrt()
        })
    }
}

/// A point a source radiates from, once the body is around it.
#[derive(Debug, Clone, Copy)]
pub struct Radiator {
    /// Where it is, and what it is.
    pub aperture: Aperture,
    /// Where the body sees it from [m].
    pub seen_from: [f32; 3],
    /// Its share of the source's pressure [-].
    pub amplitude: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct Radiators {
    list: [Radiator; 2],
    count: usize,
}

impl Radiators {
    pub fn points(&self) -> &[Radiator] {
        &self.list[..self.count]
    }

    /// The source alone, with no body around it.
    pub fn bare(aperture: Aperture) -> Self {
        let own = Radiator {
            aperture,
            seen_from: aperture.position,
            amplitude: 1.0,
        };
        Self {
            list: [own; 2],
            count: 1,
        }
    }
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

const MAX_BOXES: usize = 6;
const MAX_NODES: usize = 64;
/// Points of a path, ends included.
const MAX_POINTS: usize = 16;

/// How far inside a face still counts as on it [m].
const ON_FACE: f32 = 1.0e-4;

#[derive(Debug, Clone, Copy, Default)]
struct Block {
    lo: [f32; 3],
    hi: [f32; 3],
}

impl Block {
    fn contains(&self, p: [f32; 3]) -> bool {
        (0..3).all(|i| p[i] > self.lo[i] + ON_FACE && p[i] < self.hi[i] - ON_FACE)
    }

    /// Whether the segment passes through the inside.
    fn pierced(&self, a: [f32; 3], b: [f32; 3]) -> bool {
        let (mut enter, mut leave) = (0.0f32, 1.0f32);
        for i in 0..3 {
            let (lo, hi) = (self.lo[i] + ON_FACE, self.hi[i] - ON_FACE);
            let d = b[i] - a[i];
            if d.abs() < 1.0e-9 {
                if a[i] <= lo || a[i] >= hi {
                    return false;
                }
            } else {
                let (s, t) = ((lo - a[i]) / d, (hi - a[i]) / d);
                enter = enter.max(s.min(t));
                leave = leave.min(s.max(t));
            }
        }
        leave - enter > 1.0e-6
    }

    fn corner(&self, k: usize) -> [f32; 3] {
        std::array::from_fn(|i| {
            if k >> i & 1 == 0 {
                self.lo[i]
            } else {
                self.hi[i]
            }
        })
    }

    /// The twelve edges, as pairs of corners.
    fn edges(&self) -> impl Iterator<Item = ([f32; 3], [f32; 3])> + '_ {
        (0..8).flat_map(move |k| {
            (0..3)
                .filter(move |axis| k >> axis & 1 == 0)
                .map(move |axis| (self.corner(k), self.corner(k | 1 << axis)))
        })
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct Solid {
    boxes: [Block; MAX_BOXES],
    count: usize,
}

impl Solid {
    fn add(&mut self, lo: [f32; 3], hi: [f32; 3]) {
        self.boxes[self.count] = Block { lo, hi };
        self.count += 1;
    }

    fn boxes(&self) -> &[Block] {
        &self.boxes[..self.count]
    }

    /// With its reflection in the road.
    fn with_mirror(&self) -> Self {
        let mut both = *self;
        for b in self.boxes() {
            both.add([b.lo[0], b.lo[1], -b.hi[2]], [b.hi[0], b.hi[1], -b.lo[2]]);
        }
        both
    }

    fn contains(&self, p: [f32; 3]) -> bool {
        self.boxes().iter().any(|b| b.contains(p))
    }

    fn clear(&self, a: [f32; 3], b: [f32; 3]) -> bool {
        !self.boxes().iter().any(|block| block.pierced(a, b))
    }

    /// The smallest detour of a path from `from` to `to` that touches an edge
    /// [m].
    fn nearest_edge_detour(&self, from: [f32; 3], to: [f32; 3]) -> f32 {
        let direct = distance(from, to);
        let mut best = f32::INFINITY;
        for (index, block) in self.boxes().iter().enumerate() {
            for (a, b) in block.edges() {
                let at = |t: f32| -> [f32; 3] { std::array::from_fn(|i| a[i] + t * (b[i] - a[i])) };
                let via = |t: f32| distance(from, at(t)) + distance(at(t), to);
                // The sum is convex along the edge.
                let (mut lo, mut hi) = (0.0f32, 1.0f32);
                for _ in 0..30 {
                    let third = (hi - lo) / 3.0;
                    if via(lo + third) < via(hi - third) {
                        hi -= third;
                    } else {
                        lo += third;
                    }
                }
                let t = 0.5 * (lo + hi);
                let buried = self
                    .boxes()
                    .iter()
                    .enumerate()
                    .any(|(other, o)| other != index && o.contains(at(t)));
                if !buried {
                    best = best.min(via(t) - direct);
                }
            }
        }
        best.max(0.0)
    }

    /// The shortest way from `from` to `to` through the corners the plane of
    /// the line and `axis` cuts on one `side` of the line (either, if 0),
    /// between two `heights`.
    fn route(
        &self,
        from: [f32; 3],
        to: [f32; 3],
        axis: [f32; 3],
        side: f32,
        heights: [f32; 2],
    ) -> Option<Route> {
        let along = normalize(std::array::from_fn(|i| to[i] - from[i]));
        let normal = cross(along, axis);
        let off =
            |p: [f32; 3], v: [f32; 3]| -> f32 { (0..3).map(|i| (p[i] - from[i]) * v[i]).sum() };
        let mut nodes = [[0.0f32; 3]; MAX_NODES];
        nodes[0] = from;
        nodes[1] = to;
        let mut count = 2;
        for block in self.boxes() {
            for (a, b) in block.edges() {
                let (s, t) = (off(a, normal), off(b, normal));
                if s * t > 0.0 || (s - t).abs() < 1.0e-9 {
                    continue;
                }
                let k = s / (s - t);
                let p: [f32; 3] = std::array::from_fn(|i| a[i] + k * (b[i] - a[i]));
                if off(p, axis) * side < -1.0e-5
                    || p[2] < heights[0]
                    || p[2] > heights[1]
                    || self.contains(p)
                    || count == MAX_NODES
                    || nodes[..count].iter().any(|&q| distance(p, q) < 1.0e-4)
                {
                    continue;
                }
                nodes[count] = p;
                count += 1;
            }
        }

        // Dijkstra over what can see what.
        let mut best = [f32::INFINITY; MAX_NODES];
        let mut previous = [0usize; MAX_NODES];
        let mut done = [false; MAX_NODES];
        best[0] = 0.0;
        loop {
            let at = (0..count)
                .filter(|&i| !done[i] && best[i].is_finite())
                .min_by(|&a, &b| best[a].total_cmp(&best[b]))?;
            if at == 1 {
                break;
            }
            done[at] = true;
            for next in 1..count {
                let length = best[at] + distance(nodes[at], nodes[next]);
                if !done[next] && length < best[next] && self.clear(nodes[at], nodes[next]) {
                    best[next] = length;
                    previous[next] = at;
                }
            }
        }

        let mut points = [[0.0f32; 3]; MAX_NODES];
        let (mut at, mut n) = (1usize, 0usize);
        loop {
            points[n] = nodes[at];
            n += 1;
            if at == 0 || n == MAX_NODES {
                break;
            }
            at = previous[at];
        }
        points[..n].reverse();
        Some(Route::new(&points[..n], best[1]))
    }
}

/// One way round the body.
#[derive(Debug, Clone, Copy)]
struct Route {
    length: f32,
    /// First edge, or the far end of a straight line.
    toward: [f32; 3],
    /// Distance along the path from the first edge to the last [m].
    spread: f32,
    /// How far a second edge counts [-].
    second: f32,
}

impl Route {
    fn new(path: &[[f32; 3]], length: f32) -> Self {
        let len = path.len().min(MAX_POINTS);
        let mut points = [[0.0f32; 3]; MAX_POINTS];
        points[..len].copy_from_slice(&path[..len]);
        // How much of an edge each point is: none where the path runs straight.
        let mut edge = [0.0f32; MAX_POINTS];
        for i in 1..len.saturating_sub(1) {
            let (a, b, c) = (points[i - 1], points[i], points[i + 1]);
            edge[i] = onset(distance(a, b) + distance(b, c) - distance(a, c));
        }
        let strongest = |range: &[f32]| range.iter().copied().fold(0.0f32, f32::max);
        let (mut spread, mut second) = (0.0, 0.0f32);
        for i in 1..len.saturating_sub(2) {
            // A stretch lies between two edges as far as there is one each side.
            let both = strongest(&edge[..=i]).min(strongest(&edge[i + 1..len]));
            spread += both * distance(points[i], points[i + 1]);
            second = second.max(both);
        }
        Self {
            length,
            toward: points[1],
            spread,
            second,
        }
    }
}

/// First-order shelves in the filter, and where they turn [Hz]. A diffraction
/// loss is a smooth curve of at most 3 dB an octave between its two ends, and
/// three of them follow every such curve within 1 dB.
pub(super) const SHELVES: usize = 3;
const CORNERS_HZ: [f32; SHELVES] = [300.0, 1_200.0, 4_500.0];

#[derive(Debug, Clone, Copy)]
pub(super) struct Shelf {
    pub(super) b0: f32,
    pub(super) b1: f32,
    pub(super) a1: f32,
}

impl Shelf {
    /// Unity below `corner`, `gain_db` above it, by the bilinear transform.
    fn high(sample_rate: f32, corner: f32, gain_db: f32) -> Self {
        let k = (PI * corner.min(0.45 * sample_rate) / sample_rate).tan();
        let root = 10f32.powf(gain_db / 40.0);
        let a0 = 1.0 / root + k;
        Self {
            b0: (root + k) / a0,
            b1: (k - root) / a0,
            a1: (k - 1.0 / root) / a0,
        }
    }

    fn magnitude_db(&self, sample_rate: f32, hz: f32) -> f32 {
        let (sin, cos) = (TAU * hz / sample_rate).sin_cos();
        let top = (self.b0 + self.b1 * cos).powi(2) + (self.b1 * sin).powi(2);
        let bottom = (1.0 + self.a1 * cos).powi(2) + (self.a1 * sin).powi(2);
        10.0 * (top / bottom).log10()
    }
}

/// An IIR filter with a given gain at each band centre.
#[derive(Debug, Clone, Copy)]
pub struct DiffractionFilter {
    pub(super) gain: f32,
    pub(super) shelves: [Shelf; SHELVES],
    pub(super) state: [f32; SHELVES],
}

impl Default for DiffractionFilter {
    fn default() -> Self {
        Self {
            gain: 1.0,
            shelves: [Shelf {
                b0: 1.0,
                b1: 0.0,
                a1: 0.0,
            }; SHELVES],
            state: [0.0; SHELVES],
        }
    }
}

impl DiffractionFilter {
    /// Retunes to `target` gains at the band centres, keeping state.
    ///
    /// A broadband gain and three shelves are fitted to the seven bands by
    /// least squares. A shelf's response in decibels is nearly proportional to
    /// its gain, so a few Gauss-Newton steps with the response of a 6 dB shelf
    /// as the slope settle them. Allocates nothing.
    pub fn set(&mut self, sample_rate: f32, target: &[f32; DIFFRACTION_BANDS]) {
        const N: usize = SHELVES + 1;
        const PROBE_DB: f32 = 6.0;
        let hz = |band: usize| DIFFRACTION_CENTRES_HZ[band].min(0.45 * sample_rate);
        let wanted: [f32; DIFFRACTION_BANDS] =
            std::array::from_fn(|b| 20.0 * target[b].max(1.0e-3).log10());
        let slope: [[f32; N]; DIFFRACTION_BANDS] = std::array::from_fn(|band| {
            std::array::from_fn(|i| {
                if i == 0 {
                    1.0
                } else {
                    Shelf::high(sample_rate, CORNERS_HZ[i - 1], PROBE_DB)
                        .magnitude_db(sample_rate, hz(band))
                        / PROBE_DB
                }
            })
        });
        let mut x = [0.0f32; N];
        x[0] = wanted[0];
        for _ in 0..6 {
            let shelves: [Shelf; SHELVES] =
                std::array::from_fn(|i| Shelf::high(sample_rate, CORNERS_HZ[i], x[i + 1]));
            let mut normal = [[0.0f32; N]; N];
            let mut step = [0.0f32; N];
            for (band, row) in slope.iter().enumerate() {
                let response: f32 = shelves
                    .iter()
                    .map(|s| s.magnitude_db(sample_rate, hz(band)))
                    .sum();
                let error = wanted[band] - x[0] - response;
                for i in 0..N {
                    step[i] += row[i] * error;
                    for j in 0..N {
                        normal[i][j] += row[i] * row[j];
                    }
                }
            }
            solve(&mut normal, &mut step);
            for (value, step) in x.iter_mut().zip(step) {
                *value = (*value + step).clamp(-60.0, 60.0);
            }
        }
        self.gain = 10f32.powf(x[0] / 20.0);
        self.shelves = std::array::from_fn(|i| Shelf::high(sample_rate, CORNERS_HZ[i], x[i + 1]));
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let mut y = self.gain * x;
        for (shelf, z) in self.shelves.iter().zip(&mut self.state) {
            let out = shelf.b0 * y + *z;
            *z = crate::audio::filters::flush(shelf.b1 * y - shelf.a1 * out);
            y = out;
        }
        y
    }

    pub fn reset(&mut self) {
        self.state = [0.0; SHELVES];
    }
}

/// Gaussian elimination with partial pivoting; `b` becomes the solution.
fn solve<const N: usize>(a: &mut [[f32; N]; N], b: &mut [f32; N]) {
    for column in 0..N {
        let mut pivot = column;
        for row in column + 1..N {
            if a[row][column].abs() > a[pivot][column].abs() {
                pivot = row;
            }
        }
        a.swap(column, pivot);
        b.swap(column, pivot);
        let (done, rest) = a.split_at_mut(column + 1);
        let pivot = &done[column];
        for (offset, row) in rest.iter_mut().enumerate() {
            let k = row[column] / pivot[column];
            for (value, above) in row.iter_mut().zip(pivot).skip(column) {
                *value -= k * above;
            }
            b[column + 1 + offset] -= k * b[column];
        }
    }
    for column in (0..N).rev() {
        for i in column + 1..N {
            b[column] -= a[column][i] * b[i];
        }
        b[column] /= a[column][column];
    }
}

#[cfg(test)]
mod tests;
