//! Acoustic propagation from engine apertures to a listener.
//!
//! Real engine sound does not leave the car from a single point or a static stereo
//! pan. Different parts of the engine radiate from different physical locations,
//! through openings of different sizes, facing in different directions:
//!
//! - **Tailpipes** sit at the rear bumper (or side exits), pointed backward or
//!   downward, radiating high pressure pulses through small exhaust mouths.
//! - **Intake mouth** (snorkel or trumpets) sits at the front grille or under the
//!   hood, pointed into oncoming air, radiating intake rarefaction and throttle hiss.
//! - **Engine block** sits between the front or rear wheels, vibrating as a large
//!   structural casting, radiating combustion knock, mechanical clatter, and piston slap.
//!
//! Because these apertures are metres apart on a vehicle chassis:
//! 1. **Path delays** differ by several milliseconds, creating an audible comb filter
//!    when their sounds combine at the listener.
//! 2. **Inverse-square law** attenuates each aperture by $1/r$ according to its distance.
//! 3. **Air absorption** filters high frequencies over distance.
//! 4. **Aperture directivity** radiates as an omnidirectional monopole below $ka = 1$
//!    ($f_c = c / (2 \pi a)$) and beams forward along its facing normal above $ka = 1$,
//!    attenuating high frequencies off-axis.
//! 5. **Ground reflection** produces acoustic interference between the direct path and the
//!    ground-reflected bounce, creating characteristic cancellation notches.
//! 6. **Per-aperture Doppler** shifts the intake and exhaust frequencies differently
//!    during a pass-by, because the front and rear of the vehicle pass the observer
//!    at different moments.

use std::f32::consts::PI;

use serde::{Deserialize, Serialize};

use crate::audio::car_body::{CarBody, DiffractionFilter, Radiators, MAX_ARRIVALS};
use crate::audio::filters::{AllpassState, DelayLine, OnePole};
use crate::audio::ground::SoftGround;
use crate::audio::listening::{AcousticEnvironment, EnvironmentKind, GroundSpec};
use crate::audio::reflections::RoomAcoustics;
use crate::audio::room::Room;

/// Speed of sound in ambient air at reference conditions (20 °C, 101.3 kPa) [m/s].
pub const SPEED_OF_SOUND_AIR: f32 = 343.2;

/// Standard listener ear separation for interaural time and level differences [m].
pub const LISTENER_EAR_SPACING: f32 = 0.18;

/// Reference distance for 1/r geometric attenuation [m].
pub const REFERENCE_PROPAGATION_DISTANCE: f32 = 1.0;

/// Maximum propagation distance supported by internal delay lines [m].
pub const MAX_PROPAGATION_DISTANCE: f32 = 40.0;

/// Base cutoff frequency for air absorption at reference distance (1 m) [Hz].
pub const AIR_ABSORPTION_BASE_HZ: f32 = 20_000.0;

/// Air absorption rolloff rate per metre of propagation distance [1/m].
pub const AIR_ABSORPTION_RATE: f32 = 0.05;

/// Normalizes a 3D vector to unit length.
#[inline]
pub fn normalize(v: [f32; 3]) -> [f32; 3] {
    let norm = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if norm > 1e-6 {
        [v[0] / norm, v[1] / norm, v[2] / norm]
    } else {
        [0.0, 1.0, 0.0]
    }
}

/// Dot product between two 3D vectors.
#[inline]
pub fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Euclidean distance between two 3D points [m].
#[inline]
pub fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Propagation delay in seconds for a given path length [s].
#[inline]
pub fn path_delay_seconds(distance: f32, c: f32) -> f32 {
    distance / c.max(1.0)
}

/// Propagation delay in samples for a given path length [samples].
#[inline]
pub fn path_delay_samples(distance: f32, c: f32, sample_rate: f32) -> f32 {
    path_delay_seconds(distance, c) * sample_rate
}

/// High-frequency cutoff for atmospheric air absorption over distance $r$ [Hz].
///
/// Models the progressive high-frequency attenuation of sound in air (ISO 9613-1).
#[inline]
pub fn air_absorption_cutoff(distance: f32) -> f32 {
    let excess = (distance - REFERENCE_PROPAGATION_DISTANCE).max(0.0);
    AIR_ABSORPTION_BASE_HZ / (1.0 + AIR_ABSORPTION_RATE * excess)
}

/// Directivity cutoff frequency for an aperture of corner frequency $f_c$ at angle $\theta$ [Hz].
///
/// An open mouth is a monopole below $ka = 1$ ($f \le f_c$) and beams along its facing
/// normal above $ka = 1$. Off-axis listeners receive full low-end but progressively
/// lose high frequencies.
#[inline]
pub fn directivity_cutoff(angle_rad: f32, corner_hz: f32, sample_rate: f32) -> f32 {
    let max_cutoff = 0.45 * sample_rate;
    if corner_hz >= max_cutoff {
        return max_cutoff;
    }
    let half_angle = angle_rad.clamp(0.0, PI) * 0.5;
    let s = half_angle.sin();
    if s < 1e-3 {
        max_cutoff
    } else {
        (corner_hz / s).clamp(corner_hz, max_cutoff)
    }
}

/// Geometric distance attenuation factor $r_0 / r$ [-].
///
/// Follows the inverse-square law for sound intensity, which corresponds to
/// $1/r$ for acoustic pressure in the free field.
#[inline]
pub fn distance_attenuation(distance: f32) -> f32 {
    REFERENCE_PROPAGATION_DISTANCE / distance.max(0.1)
}

/// Default pressure reflection coefficient of hard ground (asphalt/road) [-].
pub const GROUND_REFLECTION_COEFF: f32 = 0.8;

/// Cutoff frequency above which ground reflection loses specular coherence to roughness and absorption [Hz].
pub const GROUND_ABSORPTION_CUTOFF_HZ: f32 = 2_500.0;

/// Ground bounce path difference between reflected and direct paths [m]:
///
/// ```text
/// delta = sqrt((h_s + h_r)^2 + d^2) - sqrt((h_s - h_r)^2 + d^2)
/// ```
#[inline]
pub fn ground_path_difference(source_pos: [f32; 3], receiver_pos: [f32; 3]) -> f32 {
    let hs = source_pos[2].max(0.01);
    let hr = receiver_pos[2].max(0.01);
    let dx = source_pos[0] - receiver_pos[0];
    let dy = source_pos[1] - receiver_pos[1];
    let d2 = dx * dx + dy * dy;

    let r_direct = ((hs - hr) * (hs - hr) + d2).sqrt();
    let r_reflected = ((hs + hr) * (hs + hr) + d2).sqrt();

    (r_reflected - r_direct).max(0.0)
}

/// Interference cancellation notch frequency predicted by ground reflection [Hz]:
///
/// ```text
/// f_notch = c / (2 * delta)
/// ```
#[inline]
pub fn ground_notch_hz(delta_r: f32, c: f32) -> f32 {
    c / (2.0 * delta_r.max(1e-4))
}

/// Doppler pitch shift factor $c / (c - v_r)$ [-]:
///
/// ```text
/// f' = f * c / (c - v_r)
/// ```
///
/// where $v_r$ is the radial velocity of the source towards the observer [m/s].
#[inline]
pub fn doppler_factor(v_r: f32, c: f32) -> f32 {
    let clamped = v_r.clamp(-0.8 * c, 0.8 * c);
    c / (c - clamped)
}

/// Relative radial velocity of a source at `source_pos` moving with `velocity`
/// towards `target_pos` [m/s].
///
/// Positive when approaching the observer, negative when receding.
#[inline]
pub fn aperture_radial_velocity(
    source_pos: [f32; 3],
    velocity: [f32; 3],
    target_pos: [f32; 3],
) -> f32 {
    let dx = target_pos[0] - source_pos[0];
    let dy = target_pos[1] - source_pos[1];
    let dz = target_pos[2] - source_pos[2];
    let dir = normalize([dx, dy, dz]);
    dot(velocity, dir)
}

/// An acoustic radiating aperture on the engine / vehicle.
///
/// Every source that couples to the outside air does so through an aperture with
/// a physical location, radiating cross-sectional area, and outward normal facing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aperture {
    /// 3D position in vehicle coordinates [m] (X right, Y forward, Z up).
    pub position: [f32; 3],
    /// Radiating cross-sectional area [m^2].
    pub area: f32,
    /// Facing normal vector pointing outward from the opening (unit vector).
    pub facing: [f32; 3],
}

impl Aperture {
    /// Creates a new aperture with a position, area, and facing vector.
    pub fn new(position: [f32; 3], area: f32, facing: [f32; 3]) -> Self {
        Self {
            position,
            area: area.max(1e-6),
            facing: normalize(facing),
        }
    }

    /// Equivalent radius $a = \sqrt{A / \pi}$ of a circular aperture of this area [m].
    #[inline]
    pub fn radius(&self) -> f32 {
        (self.area / PI).sqrt()
    }

    /// Corner frequency $f_c = c / (2 \pi a)$ where $ka = 1$ [Hz].
    ///
    /// Below this frequency the aperture is smaller than the wavelength and acts
    /// as an omnidirectional monopole. Above this frequency radiation beams
    /// forward along the aperture's facing normal.
    #[inline]
    pub fn corner_hz(&self, c: f32) -> f32 {
        c / (2.0 * PI * self.radius().max(1e-4))
    }

    /// 3D Euclidean distance from this aperture to a target point [m].
    #[inline]
    pub fn distance_to(&self, target: [f32; 3]) -> f32 {
        distance(self.position, target)
    }

    /// Normalized direction unit vector pointing from this aperture towards `target`.
    #[inline]
    pub fn direction_to(&self, target: [f32; 3]) -> [f32; 3] {
        let dx = target[0] - self.position[0];
        let dy = target[1] - self.position[1];
        let dz = target[2] - self.position[2];
        normalize([dx, dy, dz])
    }

    /// Angle $\theta \in [0, \pi]$ between the aperture facing and the direction to `target` [rad].
    ///
    /// $\theta = 0$ is on-axis (directly in front of the opening);
    /// $\theta = \pi$ is 180° off-axis (behind the aperture).
    #[inline]
    pub fn angle_to(&self, target: [f32; 3]) -> f32 {
        let dir = self.direction_to(target);
        let cos_theta = dot(self.facing, dir).clamp(-1.0, 1.0);
        cos_theta.acos()
    }
}

/// Listener position and ear geometry in vehicle coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Listener {
    /// Position of the listener's head center [m] (X right, Y forward, Z up).
    pub position: [f32; 3],
    /// Ear-to-ear spacing along the lateral axis [m].
    pub ear_spacing: f32,
}

impl Default for Listener {
    /// Beside the car: 1 m off its right side, which is 1.9 m from the
    /// centreline (half the 1.804 m width of the default [`CarBody`] plus 1 m),
    /// 0.5 m behind the vehicle centre and 1.2 m above the ground, with no
    /// cabin around it.
    fn default() -> Self {
        Self {
            position: [1.9, -0.5, 1.2],
            ear_spacing: LISTENER_EAR_SPACING,
        }
    }
}

impl Listener {
    /// Creates a new listener at `position` with standard ear separation.
    pub fn new(position: [f32; 3]) -> Self {
        Self {
            position,
            ear_spacing: LISTENER_EAR_SPACING,
        }
    }

    /// Dyno or engine test cell listening position: 1.5 m from the engine with direct line of sight.
    pub fn dyno() -> Self {
        Self {
            position: [1.2, 0.0, 0.8],
            ear_spacing: LISTENER_EAR_SPACING,
        }
    }

    /// Left and right ear 3D positions `(left, right)` in world/vehicle coordinates [m].
    #[inline]
    pub fn ears(&self) -> ([f32; 3], [f32; 3]) {
        let half = self.ear_spacing * 0.5;
        let left = [self.position[0] - half, self.position[1], self.position[2]];
        let right = [self.position[0] + half, self.position[1], self.position[2]];
        (left, right)
    }
}

/// What a path's geometry comes to, and the geometry it was worked out for.
#[derive(Debug, Clone, Copy)]
struct PathGeometry {
    aperture: Aperture,
    ears: [[f32; 3]; 2],
    directivity: bool,
    diffraction: bool,
    delay: [f32; 2],
    gain: [f32; 2],
    ground_delay: [f32; 2],
    ground_gain: [f32; 2],
}

impl PathGeometry {
    fn holds(&self, path: &AperturePath, ears: [[f32; 3]; 2]) -> bool {
        self.aperture == path.aperture
            && self.ears == ears
            && self.directivity == path.directivity
            && self.diffraction == path.diffraction
    }
}

/// Paths to one ear round the body: each way, from each opening.
const RAYS: usize = 2 * MAX_ARRIVALS;

/// One path round the body to one ear.
#[derive(Debug, Clone, Copy)]
struct Ray {
    delay: f32,
    gain: f32,
    /// This ray's own read of the line the rays share.
    allpass: AllpassState,
    /// Set when the ray starts or its delay jumps: the state then belongs to
    /// some other stretch of the line and is taken afresh.
    unsettled: bool,
    road: OnePole,
    beam: OnePole,
    air: OnePole,
    body: DiffractionFilter,
}

impl Ray {
    fn new(sample_rate: f32) -> Self {
        Self {
            delay: 1.0,
            gain: 0.0,
            allpass: AllpassState::default(),
            unsettled: true,
            road: OnePole::new(sample_rate, GROUND_ABSORPTION_CUTOFF_HZ),
            beam: OnePole::new(sample_rate, 0.45 * sample_rate),
            air: OnePole::new(sample_rate, AIR_ABSORPTION_BASE_HZ),
            body: DiffractionFilter::default(),
        }
    }

    fn reset(&mut self) {
        self.allpass = AllpassState::default();
        self.unsettled = true;
        self.road.reset();
        self.beam.reset();
        self.air.reset();
        self.body.reset();
    }
}

/// The paths to one ear, directly or by way of the road.
#[derive(Debug, Clone, Copy)]
struct Fan {
    /// Whether the straight line stands as it is, and the path's own delay and
    /// filters serve.
    free: bool,
    rays: [Ray; RAYS],
    count: usize,
}

impl Fan {
    #[inline]
    fn read(&mut self, delay: &DelayLine, road: bool, directivity: bool) -> f32 {
        let mut sum = 0.0;
        for ray in &mut self.rays[..self.count] {
            if ray.unsettled {
                ray.allpass = delay.settled(ray.delay);
                ray.unsettled = false;
            }
            let mut x = delay.read_with(ray.delay, &mut ray.allpass);
            if road {
                x = ray.road.process(x);
            }
            if directivity {
                x = ray.beam.process(x);
            }
            sum += ray.body.process(ray.air.process(x)) * ray.gain;
        }
        sum
    }
}

/// A car's body around one source.
#[derive(Debug, Clone)]
struct Shadow {
    body: CarBody,
    /// Where the source was when the body was put round it; the two move
    /// together.
    home: [f32; 3],
    radiators: Radiators,
    /// `[direct, off the road][ear]`.
    fans: [[Fan; 2]; 2],
}

impl Shadow {
    fn new(body: CarBody, aperture: Aperture, tailpipe: bool, sample_rate: f32) -> Self {
        let fan = Fan {
            free: true,
            rays: [Ray::new(sample_rate); RAYS],
            count: 0,
        };
        Self {
            body,
            home: aperture.position,
            radiators: body.radiators(aperture, tailpipe),
            fans: [[fan; 2]; 2],
        }
    }

    /// Works out the paths for the source now at `at`. Allocates nothing.
    fn solve(
        &mut self,
        at: [f32; 3],
        ears: [[f32; 3]; 2],
        directivity: bool,
        sample_rate: f32,
        road_lag: f32,
        max_delay: [f32; 2],
    ) {
        let moved: [f32; 3] = std::array::from_fn(|i| at[i] - self.home[i]);
        let ears = ears.map(|ear| -> [f32; 3] { std::array::from_fn(|i| ear[i] - moved[i]) });
        // A listener inside the outline is in the car, which is not modelled
        // here.
        let inside = ears.iter().any(|&ear| self.body.contains(ear));
        for (bounced, fans) in self.fans.iter_mut().enumerate() {
            for (fan, ear) in fans.iter_mut().zip(ears) {
                let bounced = bounced == 1;
                let to = if bounced {
                    [ear[0], ear[1], -ear[2]]
                } else {
                    ear
                };
                let in_use = fan.count;
                fan.free = inside;
                fan.count = 0;
                if inside {
                    continue;
                }
                let points = self.radiators.points();
                for point in points {
                    let arrivals = self.body.arrivals(point.seen_from, to, bounced);
                    if points.len() == 1 && arrivals.is_free() {
                        fan.free = true;
                        break;
                    }
                    let corner = point.aperture.corner_hz(SPEED_OF_SOUND_AIR);
                    for path in arrivals.paths() {
                        // 60 dB down is not worth filtering.
                        if path.gain.iter().all(|&g| g < 1.0e-3) {
                            continue;
                        }
                        let ray = &mut fan.rays[fan.count];
                        let lag = if bounced { road_lag } else { 0.0 };
                        let samples = (1.0
                            + path_delay_samples(path.length, SPEED_OF_SOUND_AIR, sample_rate)
                            - lag)
                            .clamp(1.0, max_delay[usize::from(bounced)]);
                        // Further in one solve than the allpass can follow.
                        if fan.count >= in_use || (samples - ray.delay).abs() > 1.0 {
                            ray.unsettled = true;
                        }
                        ray.delay = samples;
                        ray.gain = distance_attenuation(path.length) * point.amplitude;
                        if directivity {
                            let to_edge = normalize(std::array::from_fn(|i| {
                                path.toward[i] - point.seen_from[i]
                            }));
                            let angle = dot(point.aperture.facing, to_edge).clamp(-1.0, 1.0).acos();
                            ray.beam.set_cutoff(
                                sample_rate,
                                directivity_cutoff(angle, corner, sample_rate),
                            );
                        }
                        ray.air
                            .set_cutoff(sample_rate, air_absorption_cutoff(path.length));
                        ray.body.set(sample_rate, &path.gain);
                        fan.count += 1;
                    }
                }
            }
        }
    }

    fn reset(&mut self) {
        for fan in self.fans.iter_mut().flatten() {
            fan.rays.iter_mut().for_each(Ray::reset);
        }
    }
}

/// Propagation path from one aperture to the listener's ears.
///
/// Owns its delay lines sized for [`MAX_PROPAGATION_DISTANCE`] and air absorption filters.
#[derive(Debug, Clone)]
pub struct AperturePath {
    pub aperture: Aperture,
    sample_rate: f32,
    left_delay: DelayLine,
    right_delay: DelayLine,
    left_air: OnePole,
    right_air: OnePole,
    left_directivity: OnePole,
    right_directivity: OnePole,
    left_ground: DelayLine,
    right_ground: DelayLine,
    left_ground_filter: OnePole,
    right_ground_filter: OnePole,
    left_ground_directivity: OnePole,
    right_ground_directivity: OnePole,
    left_ground_air: OnePole,
    right_ground_air: OnePole,
    pub ground_reflection: bool,
    pub directivity: bool,
    /// Whether the body, if there is one, stands in the way.
    pub diffraction: bool,
    /// Velocity vector of the aperture [m/s] (X right, Y forward, Z up).
    pub velocity: [f32; 3],
    geometry: Option<PathGeometry>,
    shadow: Option<Box<Shadow>>,
}

impl AperturePath {
    /// Creates a new path for `aperture` at the given sample rate.
    pub fn new(aperture: Aperture, sample_rate: f32) -> Self {
        let max_samples =
            (MAX_PROPAGATION_DISTANCE / SPEED_OF_SOUND_AIR * sample_rate) as usize + 64;
        // A bounce off the ground travels further than the direct sound, by up
        // to twice the lower of the two heights.
        let max_ground_samples = max_samples + (10.0 / SPEED_OF_SOUND_AIR * sample_rate) as usize;
        Self {
            aperture,
            sample_rate,
            left_delay: DelayLine::with_max_delay(max_samples),
            right_delay: DelayLine::with_max_delay(max_samples),
            left_air: OnePole::new(sample_rate, AIR_ABSORPTION_BASE_HZ),
            right_air: OnePole::new(sample_rate, AIR_ABSORPTION_BASE_HZ),
            left_directivity: OnePole::new(sample_rate, 0.45 * sample_rate),
            right_directivity: OnePole::new(sample_rate, 0.45 * sample_rate),
            left_ground: DelayLine::with_max_delay(max_ground_samples),
            right_ground: DelayLine::with_max_delay(max_ground_samples),
            left_ground_filter: OnePole::new(sample_rate, GROUND_ABSORPTION_CUTOFF_HZ),
            right_ground_filter: OnePole::new(sample_rate, GROUND_ABSORPTION_CUTOFF_HZ),
            left_ground_directivity: OnePole::new(sample_rate, 0.45 * sample_rate),
            right_ground_directivity: OnePole::new(sample_rate, 0.45 * sample_rate),
            left_ground_air: OnePole::new(sample_rate, AIR_ABSORPTION_BASE_HZ),
            right_ground_air: OnePole::new(sample_rate, AIR_ABSORPTION_BASE_HZ),
            ground_reflection: true,
            directivity: true,
            diffraction: true,
            velocity: [0.0, 0.0, 0.0],
            geometry: None,
            shadow: None,
        }
    }

    /// Puts a car's `body` around the source. A `tailpipe` ends outside it;
    /// anything else inside it is heard from its openings. See
    /// [`CarBody::radiators`].
    pub fn with_body(mut self, body: Option<CarBody>, tailpipe: bool) -> Self {
        self.shadow =
            body.map(|body| Box::new(Shadow::new(body, self.aperture, tailpipe, self.sample_rate)));
        self.geometry = None;
        self
    }

    /// Sets whether ground reflection interference is modelled.
    pub fn with_ground_reflection(mut self, enabled: bool) -> Self {
        self.ground_reflection = enabled;
        self
    }

    /// Sets whether high-frequency aperture directivity shadowing is modelled.
    pub fn with_directivity(mut self, enabled: bool) -> Self {
        self.directivity = enabled;
        self
    }

    /// Configures direct monitoring: bypasses ground reflection and off-axis shadowing.
    pub fn with_direct_monitoring(mut self, direct: bool) -> Self {
        self.ground_reflection = !direct;
        self.directivity = !direct;
        self.diffraction = !direct;
        self
    }

    /// Sets the velocity vector of the aperture [m/s].
    pub fn with_velocity(mut self, velocity: [f32; 3]) -> Self {
        self.velocity = velocity;
        self
    }

    /// Advances aperture position by `dt` seconds according to its velocity vector.
    #[inline]
    pub fn update_motion(&mut self, dt: f32) {
        self.aperture.position[0] += self.velocity[0] * dt;
        self.aperture.position[1] += self.velocity[1] * dt;
        self.aperture.position[2] += self.velocity[2] * dt;
    }

    /// Returns the Doppler factor of this aperture towards a receiver position [-].
    #[inline]
    pub fn doppler_factor_to(&self, receiver_pos: [f32; 3]) -> f32 {
        let vr = aperture_radial_velocity(self.aperture.position, self.velocity, receiver_pos);
        doppler_factor(vr, SPEED_OF_SOUND_AIR)
    }

    pub fn reset(&mut self) {
        self.geometry = None;
        if let Some(shadow) = &mut self.shadow {
            shadow.reset();
        }
        self.left_delay.reset();
        self.right_delay.reset();
        self.left_air.reset();
        self.right_air.reset();
        self.left_directivity.reset();
        self.right_directivity.reset();
        self.left_ground.reset();
        self.right_ground.reset();
        self.left_ground_filter.reset();
        self.right_ground_filter.reset();
        self.left_ground_directivity.reset();
        self.right_ground_directivity.reset();
        self.left_ground_air.reset();
        self.right_ground_air.reset();
    }

    /// Delays one input sample by the physical path length to each ear.
    ///
    /// Returns stereo `(left, right)` delayed samples.
    #[inline]
    pub fn step_delay(&mut self, sample: f32, listener: &Listener) -> (f32, f32) {
        let (left_ear, right_ear) = listener.ears();
        let r_left = self.aperture.distance_to(left_ear);
        let r_right = self.aperture.distance_to(right_ear);

        let d_left = (1.0 + path_delay_samples(r_left, SPEED_OF_SOUND_AIR, self.sample_rate))
            .clamp(1.0, self.left_delay.max_delay());
        let d_right = (1.0 + path_delay_samples(r_right, SPEED_OF_SOUND_AIR, self.sample_rate))
            .clamp(1.0, self.right_delay.max_delay());

        self.left_delay.push(sample);
        self.right_delay.push(sample);

        (self.left_delay.read(d_left), self.right_delay.read(d_right))
    }

    /// Propagates a sample to each ear: directly, and by way of the ground.
    ///
    /// The bounce is sound from the source's image below the road, so it has
    /// that longer path's delay, spreading, air absorption and direction out of
    /// the aperture, and on top of them what the road takes.
    #[inline]
    pub fn step_propagated(&mut self, sample: f32, listener: &Listener) -> (f32, f32) {
        let (left_ear, right_ear) = listener.ears();
        let geometry = match self.geometry {
            Some(g) if g.holds(self, [left_ear, right_ear]) => g,
            _ => self.solve_geometry([left_ear, right_ear]),
        };

        self.left_delay.push(sample);
        self.right_delay.push(sample);

        let directivity = self.directivity;
        let shadow = if self.diffraction {
            self.shadow.as_deref_mut()
        } else {
            None
        };
        let [mut around, mut around_road] = match shadow {
            Some(shadow) => shadow.fans.each_mut().map(|fans| {
                fans.each_mut()
                    .map(|fan| if fan.free { None } else { Some(fan) })
            }),
            None => [[None, None], [None, None]],
        };

        let direct = |gain: f32, delayed: f32, beam: &mut OnePole, air: &mut OnePole| {
            let x = if directivity {
                beam.process(delayed)
            } else {
                delayed
            };
            air.process(x) * gain
        };
        // Behind the body the straight line's read carries on unheard, so that
        // its allpass state is current when the body stops standing in the way.
        let mut left = match &mut around[0] {
            Some(fan) => {
                self.left_delay.read(geometry.delay[0]);
                fan.read(&self.left_delay, false, directivity)
            }
            None => direct(
                geometry.gain[0],
                self.left_delay.read(geometry.delay[0]),
                &mut self.left_directivity,
                &mut self.left_air,
            ),
        };
        let mut right = match &mut around[1] {
            Some(fan) => {
                self.right_delay.read(geometry.delay[1]);
                fan.read(&self.right_delay, false, directivity)
            }
            None => direct(
                geometry.gain[1],
                self.right_delay.read(geometry.delay[1]),
                &mut self.right_directivity,
                &mut self.right_air,
            ),
        };

        if self.ground_reflection && self.aperture.position[2] > 0.0 && left_ear[2] > 0.0 {
            let bounce = |d: f32,
                          gain: f32,
                          delay: &mut DelayLine,
                          road: &mut OnePole,
                          beam: &mut OnePole,
                          air: &mut OnePole| {
                delay.push(sample);
                let mut x = road.process(delay.read(d));
                if directivity {
                    x = beam.process(x);
                }
                GROUND_REFLECTION_COEFF * air.process(x) * gain
            };

            left += match &mut around_road[0] {
                Some(fan) => {
                    self.left_ground.push(sample);
                    self.left_ground.read(geometry.ground_delay[0]);
                    GROUND_REFLECTION_COEFF * fan.read(&self.left_ground, true, directivity)
                }
                None => bounce(
                    geometry.ground_delay[0],
                    geometry.ground_gain[0],
                    &mut self.left_ground,
                    &mut self.left_ground_filter,
                    &mut self.left_ground_directivity,
                    &mut self.left_ground_air,
                ),
            };
            right += match &mut around_road[1] {
                Some(fan) => {
                    self.right_ground.push(sample);
                    self.right_ground.read(geometry.ground_delay[1]);
                    GROUND_REFLECTION_COEFF * fan.read(&self.right_ground, true, directivity)
                }
                None => bounce(
                    geometry.ground_delay[1],
                    geometry.ground_gain[1],
                    &mut self.right_ground,
                    &mut self.right_ground_filter,
                    &mut self.right_ground_directivity,
                    &mut self.right_ground_air,
                ),
            };
        }

        (left, right)
    }

    /// Works out the delays, spreading and filters for ears at `ears`. None of
    /// it changes until the aperture or an ear moves, and it costs far more
    /// than the filtering it sets up.
    fn solve_geometry(&mut self, ears: [[f32; 3]; 2]) -> PathGeometry {
        let aperture = self.aperture;
        let sample_rate = self.sample_rate;
        let fc = aperture.corner_hz(SPEED_OF_SOUND_AIR);
        let mut geometry = PathGeometry {
            aperture,
            ears,
            directivity: self.directivity,
            diffraction: self.diffraction,
            delay: [0.0; 2],
            gain: [0.0; 2],
            ground_delay: [0.0; 2],
            ground_gain: [0.0; 2],
        };
        let direct = [
            (
                &self.left_delay,
                &mut self.left_directivity,
                &mut self.left_air,
            ),
            (
                &self.right_delay,
                &mut self.right_directivity,
                &mut self.right_air,
            ),
        ];
        for (i, (delay, beam, air)) in direct.into_iter().enumerate() {
            let r = aperture.distance_to(ears[i]);
            geometry.delay[i] = (1.0 + path_delay_samples(r, SPEED_OF_SOUND_AIR, sample_rate))
                .clamp(1.0, delay.max_delay());
            geometry.gain[i] = distance_attenuation(r);
            if self.directivity {
                let angle = aperture.angle_to(ears[i]);
                beam.set_cutoff(sample_rate, directivity_cutoff(angle, fc, sample_rate));
            }
            air.set_cutoff(sample_rate, air_absorption_cutoff(r));
        }

        let comp = self.left_ground_filter.phase_delay_samples();
        let bounced = [
            (
                &self.left_ground,
                &mut self.left_ground_directivity,
                &mut self.left_ground_air,
            ),
            (
                &self.right_ground,
                &mut self.right_ground_directivity,
                &mut self.right_ground_air,
            ),
        ];
        for (i, (delay, beam, air)) in bounced.into_iter().enumerate() {
            // Each ear as the source's image sees it.
            let image = [ears[i][0], ears[i][1], -ears[i][2]];
            let r = aperture.distance_to(image);
            geometry.ground_delay[i] =
                (1.0 + path_delay_samples(r, SPEED_OF_SOUND_AIR, sample_rate) - comp)
                    .clamp(1.0, delay.max_delay());
            geometry.ground_gain[i] = distance_attenuation(r);
            if self.directivity {
                let angle = aperture.angle_to(image);
                beam.set_cutoff(sample_rate, directivity_cutoff(angle, fc, sample_rate));
            }
            air.set_cutoff(sample_rate, air_absorption_cutoff(r));
        }

        if let Some(shadow) = &mut self.shadow {
            shadow.solve(
                aperture.position,
                ears,
                self.directivity,
                sample_rate,
                comp,
                [self.left_delay.max_delay(), self.left_ground.max_delay()],
            );
        }

        self.geometry = Some(geometry);
        geometry
    }

    /// Backwards-compatible alias for [`Self::step_propagated`].
    #[inline]
    pub fn step_attenuated(&mut self, sample: f32, listener: &Listener) -> (f32, f32) {
        self.step_propagated(sample, listener)
    }
}

/// Physical radiating aperture locations on the vehicle chassis [m] (X right, Y forward, Z up).
#[derive(Debug, Clone, PartialEq)]
pub struct AperturePositions {
    /// 3D position of each exhaust tailpipe [m].
    pub tailpipes: Vec<[f64; 3]>,
    /// 3D position of intake mouth (snorkel / airbox inlet / trumpets) [m].
    pub intake: [f64; 3],
    /// 3D position of engine block center of mass [m].
    pub block: [f64; 3],
    /// The car's outline, where the engine file states one.
    pub body: Option<CarBody>,
}

impl AperturePositions {
    /// The body around these apertures: the stated one, else a typical car's
    /// for where the engine sits. Open headers on a bench have none.
    pub fn car_body(&self) -> Option<CarBody> {
        self.body
            .or_else(|| (*self != Self::dyno_headers()).then(|| CarBody::for_engine_at(self.block)))
    }

    /// Standard front-engine single-exhaust layout (e.g. inline-4, inline-6).
    pub fn front_engine_single() -> Self {
        Self {
            tailpipes: vec![[0.35, -2.2, 0.35]],
            intake: [0.2, 1.3, 0.65],
            block: [0.0, 0.8, 0.5],
            body: None,
        }
    }

    /// Standard front-engine dual-exhaust layout (e.g. cross-plane V8, twin-turbo V8, V12).
    pub fn front_engine_dual() -> Self {
        Self {
            tailpipes: vec![[-0.45, -2.4, 0.35], [0.45, -2.4, 0.35]],
            intake: [0.0, 1.4, 0.65],
            block: [0.0, 0.8, 0.5],
            body: None,
        }
    }

    /// Mid-engine dual-exhaust layout (e.g. flat-plane V8, V10).
    pub fn mid_engine_dual() -> Self {
        Self {
            tailpipes: vec![[-0.35, -2.1, 0.45], [0.35, -2.1, 0.45]],
            intake: [0.0, 0.25, 0.75],
            block: [0.0, -0.4, 0.45],
            body: None,
        }
    }

    /// Rear-engine dual-exhaust layout (e.g. Porsche 911 GT3 Cup).
    pub fn rear_engine_dual() -> Self {
        Self {
            tailpipes: vec![[-0.10, -2.10, 0.35], [0.10, -2.10, 0.35]],
            intake: [0.0, -1.20, 0.85],
            block: [0.0, -1.45, 0.45],
            body: None,
        }
    }

    /// Front-mid rotary layout (e.g. RX-7).
    pub fn rotary() -> Self {
        Self {
            tailpipes: vec![[0.40, -2.0, 0.32]],
            intake: [-0.2, 1.1, 0.60],
            block: [0.0, 0.5, 0.40],
            body: None,
        }
    }

    /// Dyno bench layout where open headers discharge directly into the test cell.
    pub fn dyno_headers() -> Self {
        Self {
            tailpipes: vec![[-0.50, 0.0, 0.40], [0.50, 0.0, 0.40]],
            intake: [0.0, 0.5, 0.60],
            block: [0.0, 0.0, 0.40],
            body: None,
        }
    }
}

impl Default for AperturePositions {
    fn default() -> Self {
        Self::front_engine_dual()
    }
}

/// What the surroundings add to the direct paths.
#[derive(Debug, Clone)]
enum Surroundings {
    Ground(Box<SoftGround>),
    Room(Box<RoomAcoustics>),
}

impl Surroundings {
    #[inline]
    fn push(&mut self, source: usize, sample: f32) {
        match self {
            Self::Ground(ground) => ground.push(source, sample),
            Self::Room(room) => room.push(source, sample),
        }
    }

    #[inline]
    fn mix(&mut self) -> (f32, f32) {
        match self {
            Self::Ground(ground) => ground.mix(),
            Self::Room(room) => room.mix(),
        }
    }

    fn reset(&mut self) {
        match self {
            Self::Ground(ground) => ground.reset(),
            Self::Room(room) => room.reset(),
        }
    }
}

/// Optional per-source geometry override in an engine file's `[sources.<name>]`.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SourceOverride {
    pub position: Option<[f64; 3]>,
    pub facing: Option<[f64; 3]>,
    pub area: Option<f64>,
}

impl SourceOverride {
    /// Validates finite coordinates, non-zero facing vector, and positive area.
    pub fn validate(&self, name: &str) -> Result<(), String> {
        if let Some(p) = self.position {
            if !p.iter().all(|v| v.is_finite()) {
                return Err(format!(
                    "sources.{name}.position: must contain only finite coordinates"
                ));
            }
        }
        if let Some(f) = self.facing {
            if !f.iter().all(|v| v.is_finite()) {
                return Err(format!(
                    "sources.{name}.facing: must contain only finite components"
                ));
            }
            let norm_sq = f[0] * f[0] + f[1] * f[1] + f[2] * f[2];
            if norm_sq <= 1.0e-12 {
                return Err(format!(
                    "sources.{name}.facing: direction vector must be non-zero"
                ));
            }
        }
        if let Some(area) = self.area {
            if !area.is_finite() || area <= 0.0 {
                return Err(format!(
                    "sources.{name}.area: is {area}, must be finite and > 0"
                ));
            }
        }
        Ok(())
    }

    /// Applies any present fields onto `aperture`.
    pub fn apply_to(&self, aperture: &mut Aperture) {
        if let Some(p) = self.position {
            aperture.position = [p[0] as f32, p[1] as f32, p[2] as f32];
        }
        if let Some(f) = self.facing {
            aperture.facing = normalize([f[0] as f32, f[1] as f32, f[2] as f32]);
        }
        if let Some(area) = self.area {
            aperture.area = area.max(1.0e-6) as f32;
        }
    }
}

/// One named acoustic source on the vehicle chassis.
#[derive(Debug, Clone)]
pub struct PropagationSource {
    pub name: String,
    pub path: AperturePath,
    /// Whether the opening ends outside the car's body outline (e.g. a tailpipe mouth).
    pub exterior: bool,
}

impl PropagationSource {
    pub fn new(
        name: impl Into<String>,
        aperture: Aperture,
        sample_rate: f32,
        exterior: bool,
    ) -> Self {
        Self {
            name: name.into(),
            path: AperturePath::new(aperture, sample_rate),
            exterior,
        }
    }
}

/// Acoustic propagation model placing vehicle radiator apertures in 3D space relative to a listener.
#[derive(Debug, Clone)]
pub struct PropagationModel {
    /// Listener position and ear geometry.
    pub listener: Listener,
    /// Named acoustic sources on the vehicle chassis.
    pub sources: Vec<PropagationSource>,
    sample_rate: f32,
    /// What [`Self::with_environment`] was last given.
    environment: Option<AcousticEnvironment>,
    surroundings: Option<Surroundings>,
    /// Whether the paths above do their own bounce off the road. Every other
    /// environment solves its floor among its surroundings.
    path_ground: bool,
    /// Whether the paths above reach the listener at all. A closed cabin stands
    /// in their way.
    direct_path: bool,
    /// The car's outline around the sources, for the walls of a room.
    body: Option<CarBody>,
}

impl PropagationModel {
    /// Creates a new propagation model from named sources and a listener at `sample_rate`.
    pub fn from_sources(
        listener: Listener,
        sources: Vec<PropagationSource>,
        sample_rate: f32,
    ) -> Self {
        Self {
            listener,
            sources,
            sample_rate,
            environment: None,
            surroundings: None,
            path_ground: true,
            direct_path: true,
            body: None,
        }
    }

    /// Puts `body` around the sources, or nothing. Call before
    /// [`Self::with_environment`], which solves the walls for what it finds.
    pub fn with_body(mut self, body: Option<CarBody>) -> Self {
        self.sources = self
            .sources
            .into_iter()
            .map(|mut source| {
                source.path = source.path.with_body(body, source.exterior);
                source
            })
            .collect();
        self.body = body;
        self
    }

    /// Appends `extra` sources, copying body, path flags, and velocity from
    /// existing settings, and re-solves the environment if one is set.
    pub fn add_sources(mut self, extra: Vec<PropagationSource>) -> Self {
        let template = self.sources.first().map(|s| {
            (
                s.path.ground_reflection,
                s.path.directivity,
                s.path.diffraction,
                s.path.velocity,
            )
        });
        let body = self.body;
        for mut source in extra {
            source.path = source.path.with_body(body, source.exterior);
            if let Some((ground, directivity, diffraction, velocity)) = template {
                source.path.ground_reflection = ground;
                source.path.directivity = directivity;
                source.path.diffraction = diffraction;
                source.path.velocity = velocity;
            }
            self.sources.push(source);
        }
        let direct = self.sources.first().is_some_and(|s| !s.path.directivity);
        match self.environment.clone() {
            Some(environment) => {
                let mut model = self.with_environment(environment);
                if direct {
                    model.set_direct_monitoring(true);
                }
                model
            }
            None => self,
        }
    }

    /// Puts the car and the listener, where they now stand, in `environment`.
    ///
    /// Open air over asphalt is what [`Self::from_sources`] already models. The
    /// walls and ground of the others are solved here, once, so they suit a car
    /// that is not moving. Whether the listener can be there at all is
    /// [`crate::audio::listening::Listening::listener`]'s question, asked before
    /// this.
    pub fn with_environment(mut self, environment: AcousticEnvironment) -> Self {
        let sample_rate = self.sample_rate;
        let apertures: Vec<Aperture> = self.sources.iter().map(|s| s.path.aperture).collect();
        let exterior: Vec<bool> = self.sources.iter().map(|s| s.exterior).collect();
        let body = self.body.map(|body| (body, exterior.as_slice()));
        let room = |room: &Room| {
            Surroundings::Room(Box::new(RoomAcoustics::around_body(
                room,
                &apertures,
                body,
                &self.listener,
                sample_rate,
            )))
        };
        let (surroundings, path_ground, direct_path) = match &environment.spec().kind {
            EnvironmentKind::Open {
                ground: GroundSpec::Rigid,
            } => (None, true, true),
            EnvironmentKind::Open {
                ground: GroundSpec::Porous { flow_resistivity },
            } => (
                Some(Surroundings::Ground(Box::new(SoftGround::new(
                    &apertures,
                    &self.listener,
                    *flow_resistivity,
                    sample_rate,
                )))),
                false,
                true,
            ),
            EnvironmentKind::Box {
                room: r,
                cabin: None,
            } => (Some(room(r)), false, true),
            EnvironmentKind::Box {
                room: r,
                cabin: Some(cabin_body),
            } => (
                Some(Surroundings::Room(Box::new(RoomAcoustics::cabin(
                    r,
                    cabin_body,
                    &apertures,
                    &self.listener,
                    sample_rate,
                )))),
                false,
                false,
            ),
        };
        self.surroundings = surroundings;
        self.environment = Some(environment);
        self.path_ground = path_ground;
        self.direct_path = direct_path;
        self.set_direct_monitoring(false);
        self
    }

    /// Whether an environment's surroundings (soft ground or room) are active.
    pub fn has_surroundings(&self) -> bool {
        self.surroundings.is_some()
    }

    /// Returns the index of the first source with the given name, if present.
    pub fn source_index(&self, name: &str) -> Option<usize> {
        self.sources.iter().position(|s| s.name == name)
    }

    /// Resets all internal delay lines and filters.
    pub fn reset(&mut self) {
        for source in &mut self.sources {
            source.path.reset();
        }
        if let Some(surroundings) = &mut self.surroundings {
            surroundings.reset();
        }
    }

    /// Sets common vehicle velocity vector [m/s] for all engine apertures.
    pub fn set_velocity(&mut self, velocity: [f32; 3]) {
        for source in &mut self.sources {
            source.path.velocity = velocity;
        }
    }

    /// Advances the position of all apertures by `dt` seconds according to their velocities.
    pub fn update_motion(&mut self, dt: f32) {
        for source in &mut self.sources {
            source.path.update_motion(dt);
        }
    }

    /// Configures direct monitoring (dyno / open-air / near-field),
    /// which bypasses off-axis aperture directivity shadowing and ground comb filtering.
    pub fn set_direct_monitoring(&mut self, direct: bool) {
        let ground = self.path_ground && !direct;
        for source in &mut self.sources {
            source.path.ground_reflection = ground;
            source.path.directivity = !direct;
            source.path.diffraction = !direct;
        }
    }

    /// Builder for direct monitoring mode.
    pub fn with_direct_monitoring(mut self, direct: bool) -> Self {
        self.set_direct_monitoring(direct);
        self
    }

    /// Propagates sound from all sources to the listener's ears.
    ///
    /// - `inputs`: Radiated pressure for each source [Pa], aligned with [`Self::sources`].
    /// - `stems`: Optional per-source stereo outputs `(left, right)`. When surroundings
    ///   are active, their combined contribution is stored at `stems[self.sources.len()]`.
    ///
    /// Returns stereo `(left, right)` acoustic pressure at the listener's ears.
    #[inline]
    pub fn step_sources(
        &mut self,
        inputs: &[f32],
        mut stems: Option<&mut [(f32, f32)]>,
    ) -> (f32, f32) {
        let mut left = 0.0f32;
        let mut right = 0.0f32;

        for (i, source) in self.sources.iter_mut().enumerate() {
            let sample = inputs.get(i).copied().unwrap_or(0.0);
            if let Some(surroundings) = &mut self.surroundings {
                surroundings.push(i, sample);
            }
            if self.direct_path {
                let (l, r) = source.path.step_propagated(sample, &self.listener);
                if let Some(stem) = stems.as_deref_mut().and_then(|s| s.get_mut(i)) {
                    *stem = (l, r);
                }
                left += l;
                right += r;
            } else if let Some(stem) = stems.as_deref_mut().and_then(|s| s.get_mut(i)) {
                *stem = (0.0, 0.0);
            }
        }

        if let Some(surroundings) = &mut self.surroundings {
            let (sl, sr) = surroundings.mix();
            if let Some(stem) = stems.and_then(|s| s.get_mut(self.sources.len())) {
                *stem = (sl, sr);
            }
            left += sl;
            right += sr;
        }

        (left, right)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aperture_geometry_and_angles() {
        let tailpipe = Aperture::new([0.0, -2.0, 0.3], PI * 0.03 * 0.03, [0.0, -1.0, 0.0]);
        assert!((tailpipe.radius() - 0.03).abs() < 1e-4);

        // A listener directly behind the tailpipe is on-axis (angle ~ 0).
        let behind = [0.0, -5.0, 0.3];
        assert!(tailpipe.angle_to(behind) < 1e-4);
        assert!((tailpipe.distance_to(behind) - 3.0).abs() < 1e-4);

        // A listener directly in front is 180 degrees off-axis (angle ~ PI).
        let in_front = [0.0, 2.0, 0.3];
        assert!((tailpipe.angle_to(in_front) - PI).abs() < 1e-4);

        // A listener alongside (lateral) is 90 degrees off-axis (angle ~ PI/2).
        let alongside = [3.0, -2.0, 0.3];
        assert!((tailpipe.angle_to(alongside) - PI * 0.5).abs() < 1e-4);
    }

    #[test]
    fn listener_ears_are_separated_laterally() {
        let listener = Listener::new([0.0, -3.0, 1.2]);
        let (l, r) = listener.ears();
        assert!((r[0] - l[0] - LISTENER_EAR_SPACING).abs() < 1e-5);
        assert_eq!(l[1], -3.0);
        assert_eq!(r[1], -3.0);
        assert_eq!(l[2], 1.2);
        assert_eq!(r[2], 1.2);
    }

    /// A path keeps its geometry between samples, so it has to notice when the
    /// aperture or the listener has moved under it.
    #[test]
    fn a_path_follows_a_listener_that_moves() {
        let aperture = Aperture::new([0.0, 0.0, 0.5], 4.0e-3, [0.0, 1.0, 0.0]);
        let near = Listener::new([2.0, 0.0, 1.5]);
        let far = Listener::new([9.0, 0.0, 1.5]);
        let level = |path: &mut AperturePath, listener: &Listener| {
            (0..4_000)
                .map(|n| {
                    let x = (n as f32 * 0.05).sin();
                    path.step_propagated(x, listener).0.abs()
                })
                .skip(2_000)
                .sum::<f32>()
        };
        let mut moved = AperturePath::new(aperture, 48_000.0);
        level(&mut moved, &near);
        let after = level(&mut moved, &far);
        let fresh = level(&mut AperturePath::new(aperture, 48_000.0), &far);
        assert!(
            (after / fresh - 1.0).abs() < 0.01,
            "{after} against {fresh}"
        );
    }

    #[test]
    fn aperture_delays_match_r_over_c_and_sum_shows_comb() {
        let sample_rate = 48_000.0;
        let c = SPEED_OF_SOUND_AIR; // 343.2 m/s

        // Test 1: Impulse delay matches r / c.
        let dist = 3.432;
        let aperture = Aperture::new([0.0, 0.0, 1.0], 0.01, [0.0, -1.0, 0.0]);
        let listener = Listener {
            position: [0.0, -dist, 1.0],
            ear_spacing: 0.0, // Monoaural for exact sample count assertion
        };
        let mut path = AperturePath::new(aperture, sample_rate).with_ground_reflection(false);

        let expected_samples = (dist / c * sample_rate).round() as usize; // 480 samples
        let mut peak_sample = 0;
        let mut peak_val = 0.0f32;

        for n in 0..1000 {
            let input = if n == 0 { 1.0 } else { 0.0 };
            let (l, _) = path.step_delay(input, &listener);
            if l.abs() > peak_val {
                peak_val = l.abs();
                peak_sample = n;
            }
        }
        assert_eq!(
            peak_sample, expected_samples,
            "Impulse should arrive at exactly r / c samples"
        );

        // Test 2: Two apertures with path difference produce expected comb cancellation.
        let ap_a = Aperture::new([0.0, 0.0, 1.0], 0.01, [0.0, -1.0, 0.0]);
        let ap_b = Aperture::new([0.0, 1.0, 1.0], 0.01, [0.0, -1.0, 0.0]);
        let listener_comb = Listener {
            position: [0.0, -5.0, 1.0],
            ear_spacing: 0.0,
        };

        let measure_response_at = |freq: f32| -> f32 {
            let mut path_a = AperturePath::new(ap_a, sample_rate);
            let mut path_b = AperturePath::new(ap_b, sample_rate);
            let mut max_sum = 0.0f32;
            for n in 0..4000 {
                let t = n as f32 / sample_rate;
                let sig = (2.0 * PI * freq * t).sin();
                let (la, _) = path_a.step_delay(sig, &listener_comb);
                let (lb, _) = path_b.step_delay(sig, &listener_comb);
                if n > 2000 {
                    let sum = (la + lb).abs();
                    if sum > max_sum {
                        max_sum = sum;
                    }
                }
            }
            max_sum
        };

        let f_notch = c / 2.0; // 171.6 Hz
        let f_peak = c; // 343.2 Hz
        let level_at_notch = measure_response_at(f_notch);
        let level_at_peak = measure_response_at(f_peak);

        assert!(
            level_at_notch < 0.05,
            "Comb notch at f = c / (2 * delta_r) should cancel, got {}",
            level_at_notch
        );
        assert!(
            level_at_peak > 1.90,
            "Comb peak at f = c / delta_r should reinforce to ~2.0, got {}",
            level_at_peak
        );
    }

    #[test]
    fn total_level_falls_as_one_over_r_with_distance() {
        let sample_rate = 48_000.0;
        let aperture = Aperture::new([0.0, 0.0, 1.0], 0.01, [0.0, -1.0, 0.0]);

        // Measure low-frequency sine amplitude at 1m, 2m, and 4m distance.
        // At 80 Hz, air absorption is negligible, isolating the geometric 1/r law.
        let freq = 80.0;
        let distances = [1.0f32, 2.0, 4.0];
        let mut amplitudes = Vec::new();

        for &dist in &distances {
            let listener = Listener {
                position: [0.0, -dist, 1.0],
                ear_spacing: 0.0,
            };
            let mut path = AperturePath::new(aperture, sample_rate).with_ground_reflection(false);
            let mut max_val = 0.0f32;
            for n in 0..3000 {
                let t = n as f32 / sample_rate;
                let sig = (2.0 * PI * freq * t).sin();
                let (l, _) = path.step_attenuated(sig, &listener);
                if n > 1500 && l.abs() > max_val {
                    max_val = l.abs();
                }
            }
            amplitudes.push(max_val);
        }

        assert!(
            (amplitudes[0] - 1.0).abs() < 0.02,
            "Expected ~1.0 at 1m, got {}",
            amplitudes[0]
        );
        assert!(
            (amplitudes[1] - 0.5).abs() < 0.02,
            "Expected ~0.5 at 2m, got {}",
            amplitudes[1]
        );
        assert!(
            (amplitudes[2] - 0.25).abs() < 0.02,
            "Expected ~0.25 at 4m, got {}",
            amplitudes[2]
        );

        let ratio_1_2 = amplitudes[0] / amplitudes[1];
        assert!(
            (ratio_1_2 - 2.0).abs() < 0.05,
            "Level should halve when doubling distance: got ratio {}",
            ratio_1_2
        );

        let ratio_1_4 = amplitudes[0] / amplitudes[2];
        assert!(
            (ratio_1_4 - 4.0).abs() < 0.10,
            "Level should quarter when quadrupling distance: got ratio {}",
            ratio_1_4
        );
    }

    #[test]
    fn air_absorption_attenuates_high_frequencies_over_distance() {
        let sample_rate = 48_000.0;
        let aperture = Aperture::new([0.0, 0.0, 1.0], 0.01, [0.0, -1.0, 0.0]);
        let dist = 20.0;
        let listener = Listener {
            position: [0.0, -dist, 1.0],
            ear_spacing: 0.0,
        };

        let measure_response = |freq: f32| -> f32 {
            let mut path = AperturePath::new(aperture, sample_rate).with_ground_reflection(false);
            let mut max_val = 0.0f32;
            for n in 0..4000 {
                let t = n as f32 / sample_rate;
                let sig = (2.0 * PI * freq * t).sin();
                let (l, _) = path.step_attenuated(sig, &listener);
                if n > 2000 && l.abs() > max_val {
                    max_val = l.abs();
                }
            }
            // Normalize by 1/r gain so we only observe air absorption
            max_val / distance_attenuation(dist)
        };

        let low_gain = measure_response(100.0);
        let high_gain = measure_response(10_000.0);

        assert!(
            (low_gain - 1.0).abs() < 0.05,
            "Low frequencies should pass unattenuated by air absorption: got {}",
            low_gain
        );
        assert!(
            high_gain < 0.85,
            "10 kHz should be measurably attenuated at 20 m: got {}",
            high_gain
        );
    }

    #[test]
    fn moving_the_listener_behind_the_car_attenuates_the_tailpipes_high_end_and_not_its_low_end() {
        let sample_rate = 48_000.0;
        // Tailpipe pointed downward (0, 0, -1) or transversely, common on road vehicles.
        // A listener behind the car is off-axis relative to the downward aperture opening.
        let tailpipe = Aperture::new([0.0, -2.0, 0.3], PI * 0.03 * 0.03, [0.0, 0.0, -1.0]);
        let dist = 4.0;
        let behind = Listener {
            position: [0.0, -dist - 2.0, 0.3],
            ear_spacing: 0.0,
        };
        // Directly on-axis under the opening at the exact same distance:
        let on_axis = Listener {
            position: [0.0, -2.0, 0.3 - dist],
            ear_spacing: 0.0,
        };

        let measure_gain = |listener: &Listener, freq: f32| -> f32 {
            let mut path = AperturePath::new(tailpipe, sample_rate).with_ground_reflection(false);
            let mut max_val = 0.0f32;
            for n in 0..4000 {
                let t = n as f32 / sample_rate;
                let sig = (2.0 * PI * freq * t).sin();
                let (l, _) = path.step_propagated(sig, listener);
                if n > 2000 && l.abs() > max_val {
                    max_val = l.abs();
                }
            }
            max_val
        };

        // Low frequency (60 Hz), well below ka = 1 (corner ~ 1820 Hz):
        let low_on_axis = measure_gain(&on_axis, 60.0);
        let low_behind = measure_gain(&behind, 60.0);
        assert!(
            (low_behind - low_on_axis).abs() / low_on_axis < 0.05,
            "Low frequencies must be omnidirectional (monopole): behind={}, on_axis={}",
            low_behind,
            low_on_axis
        );

        // High frequency (8000 Hz), well above ka = 1:
        let high_on_axis = measure_gain(&on_axis, 8000.0);
        let high_behind = measure_gain(&behind, 8000.0);
        assert!(
            high_behind < 0.55 * high_on_axis,
            "High frequencies must beam along the aperture normal and attenuate off-axis: behind={}, on_axis={}",
            high_behind,
            high_on_axis
        );
    }

    #[test]
    fn ground_path_difference_formula_analytic_check() {
        // Source height hs = 0.35 m, receiver height hr = 1.2 m, horizontal dist d = 5.0 m
        let source = [0.0, 0.0, 0.35];
        let receiver = [3.0, 4.0, 1.2]; // d^2 = 3^2 + 4^2 = 25
        let delta = ground_path_difference(source, receiver);

        // Analytic:
        // r_direct = sqrt((0.35 - 1.2)^2 + 25) = sqrt((-0.85)^2 + 25) = sqrt(0.7225 + 25) = sqrt(25.7225)
        // r_reflect = sqrt((0.35 + 1.2)^2 + 25) = sqrt((1.55)^2 + 25) = sqrt(2.4025 + 25) = sqrt(27.4025)
        let expected_direct = (0.85f32 * 0.85 + 25.0).sqrt();
        let expected_reflected = (1.55f32 * 1.55 + 25.0).sqrt();
        let expected_delta = expected_reflected - expected_direct;

        assert!(
            (delta - expected_delta).abs() < 1e-5,
            "Path difference must match sqrt((hs+hr)^2+d^2) - sqrt((hs-hr)^2+d^2)"
        );

        let f_notch = ground_notch_hz(delta, SPEED_OF_SOUND_AIR);
        let expected_f_notch = SPEED_OF_SOUND_AIR / (2.0 * expected_delta);
        assert!((f_notch - expected_f_notch).abs() < 1e-3);
    }

    #[test]
    fn doppler_shift_matches_radial_velocity_formula() {
        let c = SPEED_OF_SOUND_AIR;
        let f = 1000.0f32;

        // Stationary: vr = 0 -> f' = f
        let factor_zero = doppler_factor(0.0, c);
        assert!((factor_zero - 1.0).abs() < 1e-6);

        // Approaching at 34.32 m/s (Mach 0.1): vr = +34.32
        // f' = f * c / (c - vr) = 1000 * 343.2 / (343.2 - 34.32) = 1000 * 10/9 = 1111.11 Hz
        let vr_approach = 0.1 * c;
        let factor_approach = doppler_factor(vr_approach, c);
        let expected_approach = c / (c - vr_approach);
        assert!((factor_approach - expected_approach).abs() < 1e-5);
        let f_prime_approach = f * factor_approach;
        assert!((f_prime_approach - 1111.1111).abs() < 1e-2);

        // Receding at 34.32 m/s (Mach 0.1): vr = -34.32
        // f' = f * c / (c - vr) = 1000 * 343.2 / (343.2 + 34.32) = 1000 * 10/11 = 909.09 Hz
        let vr_recede = -0.1 * c;
        let factor_recede = doppler_factor(vr_recede, c);
        let expected_recede = c / (c - vr_recede);
        assert!((factor_recede - expected_recede).abs() < 1e-5);
        let f_prime_recede = f * factor_recede;
        assert!((f_prime_recede - 909.0909).abs() < 1e-2);
    }

    #[test]
    fn pass_by_shifts_tailpipe_and_intake_separately() {
        // Vehicle travelling in +Y direction at 25 m/s (90 km/h)
        let velocity = [0.0, 25.0, 0.0];
        // Observer at roadside: [5.0, 0.0, 1.2]
        let observer = [5.0, 0.0, 1.2];

        // Vehicle center is at y = 0.0 at this instant.
        // Intake mouth is at vehicle front: y = +1.8 m
        // Tailpipe is at vehicle rear: y = -2.2 m
        let intake = Aperture::new([0.0, 1.8, 0.6], 0.01, [0.0, 1.0, 0.0]);
        let tailpipe = Aperture::new([0.0, -2.2, 0.3], 0.01, [0.0, -1.0, 0.0]);

        let intake_path = AperturePath::new(intake, 48_000.0).with_velocity(velocity);
        let tailpipe_path = AperturePath::new(tailpipe, 48_000.0).with_velocity(velocity);

        let intake_doppler = intake_path.doppler_factor_to(observer);
        let tailpipe_doppler = tailpipe_path.doppler_factor_to(observer);

        // The intake mouth has already passed y = 0 (is at y = +1.8), so it is moving away from the observer!
        // Radial velocity is negative, Doppler factor < 1.0 (shifted down).
        assert!(
            intake_doppler < 1.0,
            "Intake mouth having passed the observer must be pitch shifted down: got {}",
            intake_doppler
        );

        // The tailpipe has NOT yet reached y = 0 (is at y = -2.2), so it is still approaching the observer!
        // Radial velocity is positive, Doppler factor > 1.0 (shifted up).
        assert!(
            tailpipe_doppler > 1.0,
            "Tailpipe still approaching the observer must be pitch shifted up: got {}",
            tailpipe_doppler
        );

        // They must differ measurably:
        assert!(
            tailpipe_doppler > intake_doppler + 0.05,
            "Intake and tailpipe must have distinctly separate Doppler shifts during pass-by"
        );
    }

    #[test]
    fn propagation_model_propagates_all_apertures_to_stereo() {
        let sample_rate = 48_000.0;
        let listener = Listener::new([0.0, -3.5, 1.2]);
        let sources = vec![
            PropagationSource::new(
                "tailpipe_0",
                Aperture::new([-0.4, -2.4, 0.35], 0.003, [0.0, -1.0, 0.0]),
                sample_rate,
                true,
            ),
            PropagationSource::new(
                "tailpipe_1",
                Aperture::new([0.4, -2.4, 0.35], 0.003, [0.0, -1.0, 0.0]),
                sample_rate,
                true,
            ),
            PropagationSource::new(
                "intake_0",
                Aperture::new([0.0, 1.5, 0.65], 0.004, [0.0, 1.0, 0.0]),
                sample_rate,
                false,
            ),
            PropagationSource::new(
                "block",
                Aperture::new([0.0, 0.8, 0.50], 0.20, [0.0, 0.0, 1.0]),
                sample_rate,
                false,
            ),
        ];

        let mut model = PropagationModel::from_sources(listener, sources, sample_rate);

        // Feed impulse to tailpipe 0
        let (l, r) = model.step_sources(&[1.0, 0.0, 0.0, 0.0], None);
        // Direct propagation will arrive after path delay, so initial sample is zero
        assert_eq!((l, r), (0.0, 0.0));

        // Step through until pulses arrive and verify finite output
        let mut sum_energy = 0.0f32;
        for _ in 0..1000 {
            let (out_l, out_r) = model.step_sources(&[0.0, 0.0, 0.0, 0.0], None);
            assert!(out_l.is_finite() && out_r.is_finite());
            sum_energy += out_l * out_l + out_r * out_r;
        }
        assert!(
            sum_energy > 1e-6,
            "Acoustic energy must arrive at the listener"
        );
    }

    #[test]
    fn ground_notch_matches_the_path_difference() {
        let sample_rate = 48_000.0;
        let hs = 0.5f32;
        let hr = 1.2f32;
        let d = 4.0f32;
        let source_pos = [0.0, 0.0, hs];
        let receiver_pos = [d, 0.0, hr];

        let delta_r = ground_path_difference(source_pos, receiver_pos);
        let predicted_f_notch = ground_notch_hz(delta_r, SPEED_OF_SOUND_AIR);

        let aperture = Aperture::new(source_pos, 1e-6, [1.0, 0.0, 0.0]);
        let listener = Listener {
            position: receiver_pos,
            ear_spacing: 0.0,
        };

        // Measure steady-state transmission amplitude as a function of frequency
        let measure_amplitude = |freq: f32| -> f32 {
            let mut path = AperturePath::new(aperture, sample_rate);
            let mut max_val = 0.0f32;
            let n_samples = (sample_rate * 0.1) as usize; // 100 ms
            for n in 0..n_samples {
                let t = n as f32 / sample_rate;
                let sig = (2.0 * PI * freq * t).sin();
                let (l, _) = path.step_propagated(sig, &listener);
                if n > n_samples / 2 && l.abs() > max_val {
                    max_val = l.abs();
                }
            }
            max_val
        };

        let amp_notch = measure_amplitude(predicted_f_notch);
        let amp_half = measure_amplitude(0.5 * predicted_f_notch);
        let amp_double = measure_amplitude(2.0 * predicted_f_notch);

        // Transmission at notch must be much lower than below and above it
        assert!(
            amp_notch < 0.25 * amp_half,
            "Cancellation notch at {predicted_f_notch:.1} Hz must be deep: notch={amp_notch}, half={amp_half}"
        );
        assert!(
            amp_notch < 0.20 * amp_double,
            "Cancellation notch at {predicted_f_notch:.1} Hz must be deep: notch={amp_notch}, double={amp_double}"
        );

        // Sweep in 5 Hz steps around predicted notch and verify minimum lands right at predicted notch
        let mut min_amp = f32::MAX;
        let mut min_freq = 0.0f32;
        let f_start = (predicted_f_notch * 0.7) as u32;
        let f_end = (predicted_f_notch * 1.3) as u32;
        for f in (f_start..=f_end).step_by(5) {
            let amp = measure_amplitude(f as f32);
            if amp < min_amp {
                min_amp = amp;
                min_freq = f as f32;
            }
        }

        let error = (min_freq - predicted_f_notch).abs() / predicted_f_notch;
        assert!(
            error < 0.03,
            "Minimum transmission frequency ({min_freq:.1} Hz) must match predicted notch ({predicted_f_notch:.1} Hz) within 3%"
        );
    }

    /// The direct sound and the bounce, summed exactly: each a delay, `1/r`
    /// spreading and the one-pole filters that path's distance and angle call
    /// for.
    fn two_paths(aperture: &Aperture, ear: [f32; 3], hz: f64, sample_rate: f32) -> (f64, f64) {
        let turn = std::f64::consts::TAU * hz / f64::from(sample_rate);
        // Response of `y += a (x - y)` as (magnitude, phase).
        let one_pole = |cutoff: f32| {
            let cutoff = f64::from(cutoff.clamp(1.0, 0.45 * sample_rate));
            let a = 1.0 - (-std::f64::consts::TAU * cutoff / f64::from(sample_rate)).exp();
            let (re, im) = (1.0 - (1.0 - a) * turn.cos(), (1.0 - a) * turn.sin());
            (a / re.hypot(im), -im.atan2(re))
        };
        let path = |point: [f32; 3], lead: f32, extra: (f64, f64), gain: f64| {
            let r = aperture.distance_to(point);
            let beam = one_pole(directivity_cutoff(
                aperture.angle_to(point),
                aperture.corner_hz(SPEED_OF_SOUND_AIR),
                sample_rate,
            ));
            let air = one_pole(air_absorption_cutoff(r));
            let magnitude = gain * beam.0 * air.0 * extra.0 * f64::from(distance_attenuation(r));
            // The line holds the newest sample at a delay of one.
            let delay = f64::from(r / SPEED_OF_SOUND_AIR * sample_rate - lead);
            let phase = beam.1 + air.1 + extra.1 - turn * delay;
            (magnitude * phase.cos(), magnitude * phase.sin())
        };
        let direct = path(ear, 0.0, (1.0, 0.0), 1.0);
        let road = OnePole::new(sample_rate, GROUND_ABSORPTION_CUTOFF_HZ);
        let bounce = path(
            [ear[0], ear[1], -ear[2]],
            road.phase_delay_samples(),
            one_pole(GROUND_ABSORPTION_CUTOFF_HZ),
            f64::from(GROUND_REFLECTION_COEFF),
        );
        (direct.0 + bounce.0, direct.1 + bounce.1)
    }

    #[test]
    fn the_output_is_the_sum_of_the_direct_path_and_the_bounce() {
        let sample_rate = 48_000.0;
        // A mouth facing down, so that the two paths leave it at very different
        // angles, heard from over it and from along the road.
        let aperture = Aperture::new([0.0, 0.0, 0.35], PI * 0.03 * 0.03, [0.0, 0.0, -1.0]);
        for position in [
            [0.0, 0.0, 0.5],
            [0.0, -1.0, 0.8],
            [3.0, -4.0, 1.2],
            [0.0, -30.0, 1.5],
        ] {
            // The fractional delay is an allpass, which holds an ideal delay up
            // to a few kilohertz.
            for hz in [100.0, 440.0, 1_000.0, 3_000.0, 5_000.0] {
                let listener = Listener {
                    position,
                    ear_spacing: 0.0,
                };
                let mut path = AperturePath::new(aperture, sample_rate);
                // Correlate a whole number of seconds once everything has
                // arrived.
                let (mut re, mut im) = (0.0f64, 0.0f64);
                let settle = 12_000;
                for n in 0..settle + 48_000 {
                    let angle = std::f64::consts::TAU * hz * n as f64 / f64::from(sample_rate);
                    let (y, _) = path.step_propagated(angle.sin() as f32, &listener);
                    if n >= settle {
                        re += f64::from(y) * angle.sin() / 24_000.0;
                        im += f64::from(y) * angle.cos() / 24_000.0;
                    }
                }
                let (x, y) = two_paths(&aperture, position, hz, sample_rate);
                let error = (re - x).hypot(im - y) * f64::from(aperture.distance_to(position));
                assert!(
                    error < 0.02,
                    "{position:?} at {hz} Hz: ({re:.4}, {im:.4}) against ({x:.4}, {y:.4})"
                );
            }
        }
    }

    #[test]
    fn ground_reflection_absorbs_high_frequencies() {
        // Road roughness and porous ground attenuate high-frequency specular reflections.
        let low_mag = 1.0 / (1.0 + (200.0 / GROUND_ABSORPTION_CUTOFF_HZ).powi(2)).sqrt();
        let high_mag = 1.0 / (1.0 + (8_000.0 / GROUND_ABSORPTION_CUTOFF_HZ).powi(2)).sqrt();
        assert!(
            low_mag > 0.99,
            "ground reflection must be fully reflective at low frequencies"
        );
        assert!(
            high_mag < 0.35,
            "ground reflection must attenuate high frequencies to prevent comb ripple"
        );
    }

    #[test]
    fn direct_monitoring_bypasses_ground_and_directivity() {
        let sample_rate = 48_000.0;
        let mut model = PropagationModel::from_sources(
            Listener::dyno(),
            vec![
                PropagationSource::new(
                    "tailpipe_0",
                    Aperture::new([-0.5, 0.0, 0.4], 0.003, [0.0, -1.0, 0.0]),
                    sample_rate,
                    true,
                ),
                PropagationSource::new(
                    "intake_0",
                    Aperture::new([0.0, 0.5, 0.6], 0.004, [0.0, 1.0, 0.0]),
                    sample_rate,
                    false,
                ),
                PropagationSource::new(
                    "block",
                    Aperture::new([0.0, 0.0, 0.4], 0.05, [0.0, 0.0, 1.0]),
                    sample_rate,
                    false,
                ),
            ],
            sample_rate,
        );
        model.set_direct_monitoring(true);
        for source in &model.sources {
            assert!(!source.path.ground_reflection);
            assert!(!source.path.directivity);
        }
    }

    fn model(listener: Listener) -> PropagationModel {
        let layout = AperturePositions::front_engine_dual();
        let at = |p: [f64; 3], area: f32, facing: [f32; 3]| {
            Aperture::new([p[0] as f32, p[1] as f32, p[2] as f32], area, facing)
        };
        let sample_rate = 48_000.0;
        let mut sources: Vec<PropagationSource> = layout
            .tailpipes
            .iter()
            .enumerate()
            .map(|(i, &p)| {
                PropagationSource::new(
                    format!("tailpipe_{i}"),
                    at(p, 2.0e-3, [0.0, -1.0, 0.0]),
                    sample_rate,
                    true,
                )
            })
            .collect();
        sources.push(PropagationSource::new(
            "intake_0",
            at(layout.intake, 4.0e-3, [0.0, 1.0, 0.0]),
            sample_rate,
            false,
        ));
        sources.push(PropagationSource::new(
            "block",
            at(layout.block, 1.0e-6, [0.0, 0.0, 1.0]),
            sample_rate,
            false,
        ));
        PropagationModel::from_sources(listener, sources, sample_rate)
    }

    fn drive(model: &mut PropagationModel, samples: usize) -> Vec<(f32, f32)> {
        (0..samples)
            .map(|n| {
                let x = if n == 0 { 1.0 } else { 0.0 };
                model.step_sources(&[x, x, x, x], None)
            })
            .collect()
    }

    #[test]
    fn open_air_over_asphalt_is_the_model_as_it_was_to_the_bit() {
        let mut plain = model(Listener::default());
        let asphalt = AcousticEnvironment::load("asphalt").unwrap();
        let mut placed = model(Listener::default()).with_environment(asphalt);
        let (a, b) = (drive(&mut plain, 4_096), drive(&mut placed, 4_096));
        for (x, y) in a.iter().zip(&b) {
            assert_eq!(
                (x.0.to_bits(), x.1.to_bits()),
                (y.0.to_bits(), y.1.to_bits())
            );
        }
    }

    #[test]
    fn every_environment_sounds_and_then_dies_away() {
        for name in AcousticEnvironment::available() {
            let environment = AcousticEnvironment::load(&name).unwrap();
            let listener = Listener::new([-0.37, -0.3, 1.15]);
            let mut model = model(listener).with_environment(environment.clone());
            let response = drive(&mut model, 48_000);
            assert!(response.iter().all(|s| s.0.is_finite() && s.1.is_finite()));
            assert!(
                response.iter().any(|s| s.0 != 0.0),
                "{environment} is silent"
            );
            model.reset();
            assert_eq!(drive(&mut model, 48_000), response, "{environment}");
        }
    }

    #[test]
    fn a_room_adds_to_the_direct_sound_and_leaves_its_arrival_alone() {
        let listener = Listener::new([0.0, -3.4, 0.35]);
        let pipe = model(listener).sources[0].path.aperture;
        let nearest = distance(pipe.position, listener.ears().0);
        let arrival = (nearest / SPEED_OF_SOUND_AIR * 48_000.0) as usize;
        for name in ["garage", "dyno", "street"] {
            let environment = AcousticEnvironment::load(name).unwrap();
            let response = drive(&mut model(listener).with_environment(environment), 2_000);
            let first = response
                .iter()
                .position(|s| s.0.abs() > 1e-4)
                .expect("something arrives");
            assert!(
                first.abs_diff(arrival) <= 2,
                "{name}: {first} against {arrival}"
            );
        }
    }

    #[test]
    fn source_delay_matches_r_over_c_and_drops_6db_per_doubling() {
        let fs = 48_000.0;
        let c = SPEED_OF_SOUND_AIR;
        let dist = 3.432f32;
        let expected_samples = (dist / c * fs).round() as usize;
        let listener = Listener {
            position: [0.0, -dist, 1.0],
            ear_spacing: 0.0,
        };
        let src = PropagationSource::new(
            "test",
            Aperture::new([0.0, 0.0, 1.0], 1e-6, [0.0, -1.0, 0.0]),
            fs,
            true,
        );
        let mut model =
            PropagationModel::from_sources(listener, vec![src], fs).with_direct_monitoring(true);
        let mut peak_at = 0usize;
        let mut peak_val = 0.0f32;
        for n in 0..1_000 {
            let x = if n == 0 { 1.0 } else { 0.0 };
            let (l, _) = model.step_sources(&[x], None);
            if l.abs() > peak_val {
                peak_val = l.abs();
                peak_at = n;
            }
        }
        assert_eq!(peak_at, expected_samples, "delay should be d/c");

        let measure_amp = |d: f32| {
            let l = Listener {
                position: [0.0, -d, 1.0],
                ear_spacing: 0.0,
            };
            let s = PropagationSource::new(
                "test",
                Aperture::new([0.0, 0.0, 1.0], 1e-6, [0.0, -1.0, 0.0]),
                fs,
                true,
            );
            let mut m = PropagationModel::from_sources(l, vec![s], fs).with_direct_monitoring(true);
            let mut max_v = 0.0f32;
            for n in 0..4_000 {
                let sig = (2.0 * PI * 80.0 * n as f32 / fs).sin();
                let (out, _) = m.step_sources(&[sig], None);
                if n > 2_000 {
                    max_v = max_v.max(out.abs());
                }
            }
            max_v
        };
        let amp_2m = measure_amp(2.0);
        let amp_4m = measure_amp(4.0);
        let drop_db = 20.0 * (amp_4m / amp_2m).log10();
        assert!(
            (drop_db + 6.0206).abs() < 0.1,
            "expected -6.02 dB per doubling, got {drop_db:.3} dB"
        );
    }

    #[test]
    fn moving_one_source_changes_only_its_own_stem() {
        let fs = 48_000.0;
        let listener = Listener::new([1.5, -1.0, 1.2]);
        let run = |pos_b: [f32; 3]| {
            let s0 = PropagationSource::new(
                "a",
                Aperture::new([0.0, -2.0, 0.4], 1e-6, [0.0, -1.0, 0.0]),
                fs,
                true,
            );
            let s1 =
                PropagationSource::new("b", Aperture::new(pos_b, 1e-6, [0.0, 1.0, 0.0]), fs, false);
            let mut m = PropagationModel::from_sources(listener, vec![s0, s1], fs);
            let mut stems = vec![(0.0f32, 0.0f32); 2];
            let mut out0 = Vec::with_capacity(2_000);
            let mut out1 = Vec::with_capacity(2_000);
            for n in 0..2_000 {
                let x = (n as f32 * 0.07).sin();
                m.step_sources(&[x, x], Some(&mut stems));
                out0.push(stems[0]);
                out1.push(stems[1]);
            }
            (out0, out1)
        };
        let (a0, a1) = run([0.0, 0.8, 0.5]);
        let (b0, b1) = run([0.0, 1.8, 0.5]);
        for (x, y) in a0.iter().zip(&b0) {
            assert_eq!(x.0.to_bits(), y.0.to_bits());
            assert_eq!(x.1.to_bits(), y.1.to_bits());
        }
        assert!(
            a1.iter().zip(&b1).any(|(x, y)| (x.0 - y.0).abs() > 1e-4),
            "moving source b must change stem b"
        );
    }

    #[test]
    fn add_sources_preserves_direct_monitoring() {
        let fs = 48_000.0;
        let listener = Listener::new([1.5, -1.0, 1.2]);
        let s0 = PropagationSource::new(
            "a",
            Aperture::new([0.0, 0.5, 0.5], 1e-6, [0.0, 1.0, 0.0]),
            fs,
            false,
        );
        let env = AcousticEnvironment::load("asphalt").unwrap();
        let m = PropagationModel::from_sources(listener, vec![s0], fs)
            .with_environment(env)
            .with_direct_monitoring(true);
        let s1 = PropagationSource::new(
            "b",
            Aperture::new([0.0, -2.0, 0.4], 1e-6, [0.0, -1.0, 0.0]),
            fs,
            true,
        );
        let m = m.add_sources(vec![s1]);
        assert_eq!(m.sources.len(), 2);
        for s in &m.sources {
            assert!(!s.path.directivity, "{} lost direct monitoring", s.name);
            assert!(!s.path.diffraction, "{} lost direct monitoring", s.name);
            assert!(
                !s.path.ground_reflection,
                "{} kept ground reflection",
                s.name
            );
        }
    }

    /// A fan of open rays, one per delay, each at unit gain.
    fn fan_of(delays: &[f32]) -> Fan {
        let mut fan = Fan {
            free: false,
            rays: [Ray::new(48_000.0); RAYS],
            count: delays.len(),
        };
        for (ray, &delay) in fan.rays.iter_mut().zip(delays) {
            ray.delay = delay;
            ray.gain = 1.0;
        }
        fan
    }

    #[test]
    fn each_rays_impulse_arrives_at_its_own_delay() {
        let delays = [300.3, 360.8];
        let mut fan = fan_of(&delays);
        let mut line = DelayLine::with_max_delay(512);
        let out: Vec<f32> = (0..512)
            .map(|n| {
                line.push(if n == 0 { 1.0 } else { 0.0 });
                fan.read(&line, false, false)
            })
            .collect();
        for delay in delays {
            // The sample just pushed is one sample back, so a delay of `d`
            // arrives `d - 1` samples after it went in.
            let want = delay - 1.0;
            let near = (want as usize - 20)..(want as usize + 20);
            let peak = near
                .max_by(|&a, &b| out[a].abs().total_cmp(&out[b].abs()))
                .unwrap();
            assert!(
                (peak as f32 - want).abs() <= 1.0,
                "ray of {delay} samples peaked at {peak}, not near {want}"
            );
        }
    }

    #[test]
    fn only_a_ray_that_starts_or_jumps_takes_its_state_afresh() {
        let fs = 48_000.0;
        let aperture = Aperture::new([0.0, 1.5, 0.6], 0.003, [0.0, -1.0, 0.0]);
        let mut shadow = Shadow::new(CarBody::default(), aperture, false, fs);
        let line = DelayLine::with_max_delay(4_096);
        // Behind the car and below its roof, so the engine bay is in shadow.
        let mut solve_and_read = |x: f32, y: f32| {
            let ears = [[x - 0.1, y, 0.8], [x + 0.1, y, 0.8]];
            shadow.solve(aperture.position, ears, true, fs, 0.0, [4_000.0; 2]);
            let fan = &mut shadow.fans[0][0];
            assert!(!fan.free && fan.count > 0);
            let unsettled: Vec<bool> = fan.rays[..fan.count].iter().map(|r| r.unsettled).collect();
            fan.read(&line, false, false);
            unsettled
        };
        assert!(solve_and_read(0.3, -4.0).iter().all(|&u| u), "new rays");
        // A millimetre is 0.14 of a sample.
        assert!(solve_and_read(0.3, -4.001).iter().all(|&u| !u), "crept");
        // A metre is 140 samples.
        assert!(solve_and_read(0.3, -5.0).iter().all(|&u| u), "jumped");
    }

    /// 1 kHz at 48 kHz, `n` samples in.
    fn tone(n: f64) -> f32 {
        (std::f64::consts::TAU * n / 48.0).sin() as f32
    }

    /// Pushes the tone up to sample `last`, going on from `next`.
    fn push_tone(line: &mut DelayLine, next: &mut u32, last: u32) {
        while *next <= last {
            line.push(tone(f64::from(*next)));
            *next += 1;
        }
    }

    /// How far a fan's read of the tone at sample `now` is from what the exact
    /// delayed tone gives through the same filters, as a share of what a read
    /// wrong by the whole tone would give.
    fn miss(fan: &mut Fan, line: &DelayLine, now: u32) -> f32 {
        let (mut exact, mut whole) = (0.0, 0.0);
        for ray in &fan.rays[..fan.count] {
            let (mut air, mut body) = (ray.air, ray.body);
            // The sample just pushed is one sample back.
            let x = tone(f64::from(now) - f64::from(ray.delay) + 1.0);
            exact += body.process(air.process(x)) * ray.gain;
            air.reset();
            body.reset();
            whole += (body.process(air.process(1.0)) * ray.gain).abs();
        }
        (fan.read(line, false, false) - exact).abs() / whole
    }

    /// A settled read is out by .0007 of a 1 kHz tone at most (the linear
    /// read's (2 pi / 48)^2 / 8 = .0021, times the allpass coefficient's third),
    /// and a state left over or cleared by about the tone's own size.
    const SETTLED: f32 = 0.01;

    #[test]
    fn a_ray_that_jumps_or_appears_reads_the_delayed_tone_at_once() {
        let mut fan = fan_of(&[100.3]);
        let mut line = DelayLine::with_max_delay(512);
        let mut next = 0;
        for now in 0..1_000 {
            push_tone(&mut line, &mut next, now);
            fan.read(&line, false, false);
        }
        // Both reads fall near a crest of the delayed tone, where a cleared
        // state is furthest out.
        fan.rays[0].delay = 151.3;
        fan.rays[0].unsettled = true;
        push_tone(&mut line, &mut next, 1_170);
        let jumped = miss(&mut fan, &line, 1_170);
        assert!(jumped < SETTLED, "jumped: {jumped}");
        fan.rays[1].delay = 220.8;
        fan.rays[1].gain = 1.0;
        fan.count = 2;
        push_tone(&mut line, &mut next, 1_218);
        let appeared = miss(&mut fan, &line, 1_218);
        assert!(appeared < SETTLED, "appeared: {appeared}");
    }

    #[test]
    fn a_ray_back_in_its_slot_does_not_keep_its_old_state() {
        let fs = 48_000.0;
        let aperture = Aperture::new([0.0, 1.5, 0.6], 0.003, [0.0, -1.0, 0.0]);
        let mut shadow = Shadow::new(CarBody::default(), aperture, false, fs);
        let mut line = DelayLine::with_max_delay(4_096);
        let mut next = 0;
        let solve = |shadow: &mut Shadow, y: f32| {
            let ears = [[0.2, y, 0.8], [0.4, y, 0.8]];
            shadow.solve(aperture.position, ears, true, fs, 0.0, [4_000.0; 2]);
        };
        solve(&mut shadow, -4.0);
        for now in 0..2_000 {
            push_tone(&mut line, &mut next, now);
            shadow.fans[0][0].read(&line, false, false);
        }
        let used = shadow.fans[0][0].count;
        // Inside the car there are no rays; back at the same place they have
        // the same delays as before.
        solve(&mut shadow, 0.0);
        assert_eq!(shadow.fans[0][0].count, 0);
        solve(&mut shadow, -4.0);
        assert_eq!(shadow.fans[0][0].count, used);
        // Half a period on from the last read.
        let now = 1_999 + 24 + 20 * 48;
        push_tone(&mut line, &mut next, now);
        let back = miss(&mut shadow.fans[0][0], &line, now);
        assert!(back < SETTLED, "back: {back}");
    }

    #[test]
    fn the_straight_and_road_reads_stay_current_behind_the_body() {
        let fs = 48_000.0;
        let aperture = Aperture::new([0.0, 1.5, 0.6], 0.003, [0.0, -1.0, 0.0]);
        let mut path = AperturePath::new(aperture, fs).with_body(Some(CarBody::default()), false);
        let listener = Listener::new([0.3, -4.0, 0.8]);
        // Direct left and right, then off the road left and right.
        let mut twins = vec![DelayLine::with_max_delay(8_192); 4];
        let mut delays = [1.0; 4];
        for n in 0..2_000 {
            let x = (n as f32 * 0.9).sin();
            path.step_propagated(x, &listener);
            let g = path.geometry.unwrap();
            delays = [g.delay[0], g.delay[1], g.ground_delay[0], g.ground_delay[1]];
            for (twin, delay) in twins.iter_mut().zip(delays) {
                twin.push(x);
                twin.read(delay);
            }
        }
        let fans = &path.shadow.as_ref().unwrap().fans;
        assert!(fans.iter().flatten().all(|fan| !fan.free));
        // One more read from copies of each pair: the same only if the states are.
        let lines = [
            &path.left_delay,
            &path.right_delay,
            &path.left_ground,
            &path.right_ground,
        ];
        for (i, ((line, twin), delay)) in lines.into_iter().zip(&mut twins).zip(delays).enumerate()
        {
            assert_eq!(line.clone().read(delay), twin.read(delay), "line {i}");
        }
    }

    #[test]
    fn a_fan_is_the_sum_of_its_rays_each_on_its_own_line() {
        let delays = [40.3, 61.8, 97.1, 150.6, 233.4];
        let mut fan = fan_of(&delays);
        let mut line = DelayLine::with_max_delay(512);
        let mut alone: Vec<(Fan, DelayLine)> = delays
            .iter()
            .map(|&d| (fan_of(&[d]), DelayLine::with_max_delay(512)))
            .collect();
        for n in 0..4_000 {
            let t = n as f32;
            let x = (t * 0.37).sin() + 0.5 * (t * 1.91).sin();
            line.push(x);
            // Both add the rays in the same order from zero, so the sums are
            // the same to the last bit.
            let mut want = 0.0;
            for (i, (single, own)) in alone.iter_mut().enumerate() {
                let delay = delays[i] + 3.0 * (t * 0.003 * (i + 1) as f32).sin();
                fan.rays[i].delay = delay;
                single.rays[0].delay = delay;
                own.push(x);
                want += single.read(own, false, false);
            }
            let got = fan.read(&line, false, false);
            assert_eq!(got, want, "sample {n}");
        }
    }
}
