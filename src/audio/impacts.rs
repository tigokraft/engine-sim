//! Valve seating impacts.
//!
//! A valve ends its event by running into its seat. The speed it does that at
//! is set by the closing ramp of the cam times the speed of the camshaft, and
//! what the casting receives is the impulse that stops the moving mass:
//! `J = m v (1 + e)`, delivered over a half-sine contact of length
//! `pi sqrt(m / k)`. Nothing here is a level: every number is a mass, a
//! stiffness, a speed or a tolerance.
//!
//! The lift profile of [`ValveEvent`](crate::physics::thermodynamics::ValveEvent)
//! is a raised cosine whose velocity is zero at the seat, so it has no closing
//! ramp to read a speed from. A real cam has one, ground so the lash is taken
//! up at a fixed, low velocity; [`CLOSING_RAMP`] stands for it.

use crate::audio::filters::Noise;
use crate::physics::cylinder::CYCLE_ANGLE;
use crate::physics::thermodynamics::{ValveEvent, ValveTrain};
use std::f64::consts::{PI, TAU};

/// Lift per cam degree on the closing ramp [m]. An estimate: production ramps
/// are ground for 0.015 to 0.04 mm per cam degree.
pub const CLOSING_RAMP: f64 = 0.025e-3;

/// Stiffness of the valve against its seat [N/m]. An estimate.
pub const SEAT_STIFFNESS: f64 = 4.0e7;

/// Coefficient of restitution of a seating valve [-]. An estimate.
pub const RESTITUTION: f64 = 0.3;

/// Standard deviation of seating speed from valve to valve [-]. An estimate:
/// lash, seat and spring tolerances, fixed for the life of the engine.
pub const SPEED_BUILD_SPREAD: f32 = 0.10;

/// Standard deviation of seating speed from cycle to cycle [-]. An estimate:
/// oil film and lifter rotation.
pub const SPEED_CYCLE_SPREAD: f32 = 0.05;

/// Standard deviation of closing angle from valve to valve [cam rad]. An
/// estimate: 0.015 mm of lash on the closing ramp is 0.6 cam degrees.
pub const ANGLE_BUILD_SPREAD: f64 = 0.6 * PI / 180.0;

/// Standard deviation of closing angle from cycle to cycle [cam rad]. An
/// estimate, a quarter of the build spread.
pub const ANGLE_CYCLE_SPREAD: f64 = 0.15 * PI / 180.0;

/// Density of valve steel [kg/m^3].
pub const STEEL_DENSITY: f64 = 7_850.0;

/// Follower plus a third of the valve spring, per cubed valve diameter
/// [kg/m^3]. An estimate: 26 g for a 35 mm valve.
pub const FOLLOWER_MASS_PER_DIAMETER_CUBED: f64 = 600.0;

/// Mass that stops when one valve seats [kg], from its head diameter [m].
///
/// The head is a disc a tenth of the diameter thick and the stem a rod 0.17
/// diameters thick and three long, both of `density`; the follower and a third
/// of the spring ride on top. All estimates.
pub fn moving_mass(diameter: f64, density: f64) -> f64 {
    let head = PI / 4.0 * diameter * diameter * (0.1 * diameter);
    let stem = PI / 4.0 * (0.17 * diameter).powi(2) * (3.0 * diameter);
    density * (head + stem) + FOLLOWER_MASS_PER_DIAMETER_CUBED * diameter.powi(3)
}

/// Seating speed at `cycle_hz` engine cycles a second [m/s]. The camshaft
/// turns once a cycle.
pub fn seating_speed(cycle_hz: f64) -> f64 {
    CLOSING_RAMP * (180.0 / PI) * TAU * cycle_hz
}

/// Length of the contact of a mass on the seat [s].
pub fn contact_time(mass: f64) -> f64 {
    PI * (mass / SEAT_STIFFNESS).sqrt()
}

/// One valve: when it closes and how hard it lands.
#[derive(Debug, Clone)]
struct SeatedValve {
    /// Master-cycle phase of its mean closing, `0..1`.
    at: f32,
    /// Phase still to turn before it next seats.
    remaining: f32,
    /// This cycle's offset from `at`.
    jitter: f32,
    /// Impulse per unit of nominal seating speed: `m (1 + e)` with the
    /// valve's own build spread [kg].
    momentum: f32,
    /// Contact length [samples].
    contact: f32,
    noise: Noise,
}

/// The seating impacts of every valve of an engine, as one force on the
/// casting.
#[derive(Debug, Clone)]
pub struct ValveImpacts {
    valves: Vec<SeatedValve>,
    /// Force still to be delivered, one entry a sample [N].
    pending: Vec<f32>,
    head: usize,
    sample_rate: f32,
    /// What cold clearances and valve float do to the seating speed [-].
    speed_factor: f32,
}

impl ValveImpacts {
    /// Builds the valves of an engine whose cylinders reach exhaust valve
    /// opening at the master-cycle phases `evo_phases`. The seed of each valve
    /// is its place in that list, so a run repeats.
    pub fn new(sample_rate: f32, train: &ValveTrain, evo_phases: &[f32]) -> Self {
        let mut valves = Vec::new();
        let mut longest = 1.0f32;
        for (cylinder, &evo) in evo_phases.iter().enumerate() {
            for (side, event) in [&train.intake, &train.exhaust].into_iter().enumerate() {
                let after_evo = wrap(event.close_angle() - train.exhaust.open_angle) / CYCLE_ANGLE;
                for index in 0..event.count.max(1) {
                    let seed = 1 + (cylinder as u32 * 2 + side as u32) * 16 + index;
                    let valve = SeatedValve::new(sample_rate, event, evo + after_evo as f32, seed);
                    longest = longest.max(valve.contact);
                    valves.push(valve);
                }
            }
        }
        Self {
            valves,
            pending: vec![0.0; longest.ceil() as usize + 2],
            head: 0,
            sample_rate,
            speed_factor: 1.0,
        }
    }

    /// Sets the factor on every seating speed.
    pub fn set_speed_factor(&mut self, factor: f32) {
        self.speed_factor = factor.max(0.0);
    }

    /// Turns the crank by `increment` of a cycle, at `cycle_hz`, and returns
    /// the seating force on the casting over this sample [N].
    #[inline]
    pub fn step(&mut self, increment: f32, cycle_hz: f32) -> f32 {
        if increment > 0.0 && increment < 0.5 {
            let speed = seating_speed(f64::from(cycle_hz)) as f32 * self.speed_factor;
            let length = self.pending.len();
            for valve in &mut self.valves {
                valve.remaining -= increment;
                if valve.remaining > 0.0 {
                    continue;
                }
                // Samples since contact began.
                let late = (-valve.remaining / increment).clamp(0.0, 1.0);
                let spread = 1.0 + SPEED_CYCLE_SPREAD * valve.noise.next_gaussian();
                let impulse = valve.momentum * speed * spread.max(0.0);
                // A half-sine of area `J` peaks at `J pi / (2 tau)`.
                let tau = valve.contact / self.sample_rate;
                let peak = impulse * std::f32::consts::PI / (2.0 * tau);
                let mut t = late;
                let mut k = self.head;
                while t < valve.contact {
                    self.pending[k] += peak * (std::f32::consts::PI * t / valve.contact).sin();
                    t += 1.0;
                    k = (k + 1) % length;
                }
                let jitter = cycle_jitter(&mut valve.noise);
                valve.remaining += 1.0 + jitter - valve.jitter;
                valve.jitter = jitter;
            }
        }
        let force = std::mem::take(&mut self.pending[self.head]);
        self.head = (self.head + 1) % self.pending.len();
        force
    }

    /// Stops the force in flight and puts the crank back at phase zero.
    pub fn reset(&mut self) {
        for valve in &mut self.valves {
            valve.remaining = valve.at;
            valve.jitter = 0.0;
        }
        self.pending.fill(0.0);
        self.head = 0;
    }
}

impl SeatedValve {
    fn new(sample_rate: f32, event: &ValveEvent, nominal: f32, seed: u32) -> Self {
        let mut noise = Noise::new(seed.wrapping_mul(0x9E37_79B9));
        // A first few words out of xorshift follow the seed.
        for _ in 0..8 {
            noise.next_u32();
        }
        let mass = moving_mass(event.diameter, STEEL_DENSITY);
        let build = (1.0 + SPEED_BUILD_SPREAD * noise.next_gaussian()).max(0.0);
        // Cam angle to a fraction of the cycle, which is one cam turn.
        let offset = (ANGLE_BUILD_SPREAD / TAU) as f32 * noise.next_gaussian();
        let at = (nominal + offset).rem_euclid(1.0);
        Self {
            at,
            remaining: at,
            jitter: 0.0,
            momentum: (mass * (1.0 + RESTITUTION)) as f32 * build,
            contact: (contact_time(mass) as f32 * sample_rate).max(1.0),
            noise,
        }
    }
}

fn cycle_jitter(noise: &mut Noise) -> f32 {
    (ANGLE_CYCLE_SPREAD / TAU) as f32 * noise.next_gaussian()
}

fn wrap(angle: f64) -> f64 {
    angle.rem_euclid(CYCLE_ANGLE)
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f32 = 48_000.0;

    #[test]
    fn an_s65_intake_valve_moves_about_75_grams() {
        let mass = moving_mass(0.035, STEEL_DENSITY);
        assert!((mass - 0.075).abs() < 0.002, "{mass}");
        // Every length is a share of the diameter.
        let double = moving_mass(0.070, STEEL_DENSITY);
        assert!((double / mass - 8.0).abs() < 1e-9);
    }

    #[test]
    fn seating_speed_is_the_ramp_times_the_cam_speed() {
        // 7000 rpm: the cam turns 21 000 degrees a second.
        let speed = seating_speed(7000.0 / 120.0);
        assert!((speed - 0.025e-3 * 21_000.0).abs() < 1e-9, "{speed}");
    }

    #[test]
    fn each_valve_delivers_its_momentum_once_a_cycle() {
        let train = ValveTrain::default();
        let mut impacts = ValveImpacts::new(FS, &train, &[0.0, 0.25, 0.5, 0.75]);
        assert_eq!(impacts.valves.len(), 8 * train.intake.count.max(1) as usize);
        let cycle_hz = 25.0f32;
        let cycles = 200;
        let samples = (cycles as f32 * FS / cycle_hz) as usize;
        let mut total = 0.0f64;
        for _ in 0..samples {
            total += f64::from(impacts.step(cycle_hz / FS, cycle_hz)) / f64::from(FS);
        }
        let speed = seating_speed(f64::from(cycle_hz));
        let each: f64 = impacts.valves.iter().map(|v| f64::from(v.momentum)).sum();
        let want = f64::from(cycles) * speed * each;
        assert!((total / want - 1.0).abs() < 0.02, "{total} against {want}");
    }

    #[test]
    fn a_run_repeats_and_no_two_valves_are_alike() {
        let train = ValveTrain::default();
        let mut a = ValveImpacts::new(FS, &train, &[0.0]);
        let mut b = a.clone();
        for _ in 0..20_000 {
            assert_eq!(
                a.step(50.0 / FS, 50.0).to_bits(),
                b.step(50.0 / FS, 50.0).to_bits()
            );
        }
        let momenta: Vec<f32> = a.valves.iter().map(|v| v.momentum).collect();
        assert!(momenta
            .iter()
            .enumerate()
            .all(|(i, m)| !momenta[..i].contains(m)));
    }
}
