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
//!
//! # How the casting radiates them
//!
//! Above a few hundred hertz a casting has too many modes to say where each one
//! is, so the level comes from the energy balance of statistical energy
//! analysis. A force of mean square `F^2` in a band drives into a plate of
//! mobility `Y` the power `F^2 Y`; that stays in the structure until damping
//! takes it at the rate `omega eta`, moving the mass `M` with mean square
//! velocity `v^2 = F^2 Y / (omega eta M)`; and a surface `S` moving like that
//! radiates `W = rho c sigma S v^2`, which at `R` over a reflecting floor is
//! `p^2 = rho c W / (2 pi R^2)`. [`CastingRadiator`] is a bank of resonances
//! whose band levels are those, so it has the ring of a casting and the level
//! of the balance.
//!
//! Gas pressure does not go by the balance. It rings the same modes through the
//! same filters, at levels that carry the structure attenuation curve instead
//! (see [`crate::audio::gas_force`]).
//!
//! # Where each force lands
//!
//! A head is a plate over its bank's bores, and mode `(m, n)` of it has the
//! shape `cos(m pi x / L) cos(n pi y / W)`, `x` along the crank and `y` across
//! it. A force drives each mode by the shape at its own place, scaled so that
//! the mean of its square over the plate is one: a force at a random place
//! puts in what the balance says, and no two cylinders sound alike. Each bank
//! is its own casting with its own modes. What each mode's shape is at the
//! listener is not solved; it is a seeded sign.

use crate::audio::filters::{Biquad, BiquadCoeffs, Noise};
use crate::audio::gas_force::{crossover_hz, cylinder_share};
use crate::audio::structure::StructuralSpec;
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

/// Drive points of each cylinder on its head: intake valves, exhaust valves
/// and the bore centre, in that order.
pub const POINTS_PER_CYLINDER: usize = 3;

/// Which of a cylinder's points its combustion chamber acts on.
pub const BORE_CENTRE: usize = 2;

/// Distance of a cylinder's valves from its bore centre across the head, in
/// bore diameters [-]. An estimate.
pub const VALVE_OFFSET_BORES: f64 = 0.25;

/// A place on a head that forces act on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrivePoint {
    /// Which casting.
    pub bank: usize,
    /// Along the crank, as a share of the head's length [-].
    pub u: f64,
    /// Across it, as a share of the head's width [-].
    pub v: f64,
}

/// The drive points of an engine whose cylinders, in order, sit on `banks`
/// and follow one another along the crank.
pub fn drive_points(banks: &[usize]) -> Vec<DrivePoint> {
    let side = VALVE_OFFSET_BORES / HEAD_WIDTH_BORES;
    let mut points = Vec::with_capacity(banks.len() * POINTS_PER_CYLINDER);
    for (cylinder, &bank) in banks.iter().enumerate() {
        let along = banks[..cylinder].iter().filter(|&&b| b == bank).count();
        let of = banks.iter().filter(|&&b| b == bank).count();
        let u = (along as f64 + 0.5) / of as f64;
        for v in [0.5 + side, 0.5 - side, 0.5] {
            points.push(DrivePoint { bank, u, v });
        }
    }
    points
}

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
    /// Intake 0, exhaust 1.
    side: usize,
    /// Its drive point.
    point: usize,
    /// Master-cycle phase of its mean closing, `0..1`.
    at: f32,
    /// Phase still to turn before it next seats. In `f64`, so that it does
    /// not drift from the crank over a long run.
    remaining: f64,
    /// This cycle's offset from `at`.
    jitter: f32,
    /// Impulse per unit of a stock cam's seating speed: `m (1 + e)` with the
    /// valve's own build spread and its cam's ramp rate [kg].
    momentum: f32,
    /// Contact length [samples].
    contact: f32,
    noise: Noise,
}

/// The valves of one side of one cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ValveSize {
    /// Head diameter of one valve [m].
    pub diameter: f64,
    /// Number of valves.
    pub count: u32,
}

/// The seating impacts of every valve of an engine, as forces at their places
/// on the heads.
#[derive(Debug, Clone)]
pub struct ValveImpacts {
    /// Closing of each side after exhaust valve opening [cycle].
    closing: [f32; 2],
    valves: Vec<SeatedValve>,
    /// Force still to be delivered, a row a sample of one entry a drive
    /// point [N].
    pending: Vec<f32>,
    /// The row delivered by the last step [N].
    forces: Vec<f32>,
    head: usize,
    sample_rate: f32,
    /// What cold clearances and valve float do to the seating speed [-].
    speed_factor: f32,
}

impl ValveImpacts {
    /// Builds the valves of an engine whose cylinders reach exhaust valve
    /// opening at the master-cycle phases `evo_phases`, for the sides fitted. The seed of each valve
    /// is its place in that list, so a run repeats.
    /// `sizes` and `closing` are intake then exhaust; a side with no size is
    /// not fitted, and `closing` is in cycles after exhaust valve opening.
    pub fn new(
        sample_rate: f32,
        sizes: [Option<ValveSize>; 2],
        closing: [f32; 2],
        evo_phases: &[f32],
    ) -> Self {
        let mut valves = Vec::new();
        let mut longest = 1.0f32;
        for (cylinder, &evo) in evo_phases.iter().enumerate() {
            for (side, size) in sizes.iter().enumerate() {
                let Some(size) = size else { continue };
                for index in 0..size.count.max(1) {
                    let seed = 1 + (cylinder as u32 * 2 + side as u32) * 16 + index;
                    let nominal = evo + closing[side];
                    let mut valve =
                        SeatedValve::new(sample_rate, side, size.diameter, nominal, seed);
                    valve.point = cylinder * POINTS_PER_CYLINDER + side;
                    longest = longest.max(valve.contact);
                    valves.push(valve);
                }
            }
        }
        Self {
            closing,
            valves,
            pending: vec![
                0.0;
                (longest.ceil() as usize + 2) * evo_phases.len() * POINTS_PER_CYLINDER
            ],
            forces: vec![0.0; evo_phases.len() * POINTS_PER_CYLINDER],
            head: 0,
            sample_rate,
            speed_factor: 1.0,
        }
    }

    /// Lands each side's valves `rates` times as fast as a stock cam's ramp
    /// would, intake then exhaust.
    pub fn with_ramp_rates(mut self, rates: [f32; 2]) -> Self {
        for valve in &mut self.valves {
            valve.momentum *= rates[valve.side].max(0.0);
        }
        self
    }

    /// Moves each side's closing to where the cam now puts it.
    pub fn set_closing(&mut self, closing: [f32; 2]) {
        for (side, (&new, old)) in closing.iter().zip(&mut self.closing).enumerate() {
            // The short way round the cycle.
            let moved = (new - *old + 0.5).rem_euclid(1.0) - 0.5;
            if moved == 0.0 {
                continue;
            }
            *old = new;
            for valve in self.valves.iter_mut().filter(|v| v.side == side) {
                valve.at = (valve.at + moved).rem_euclid(1.0);
                valve.remaining += f64::from(moved);
            }
        }
    }

    /// Sets the factor on every seating speed.
    pub fn set_speed_factor(&mut self, factor: f32) {
        self.speed_factor = factor.max(0.0);
    }

    /// The force at each drive point over the last step [N].
    pub fn forces(&self) -> &[f32] {
        &self.forces
    }

    /// Turns the crank by `increment` of a cycle, at `cycle_hz`, and returns
    /// the seating force on all the heads together over this sample [N].
    #[inline]
    pub fn step(&mut self, increment: f64, cycle_hz: f32) -> f32 {
        if increment > 0.0 && increment < 0.5 {
            let speed = seating_speed(f64::from(cycle_hz)) as f32 * self.speed_factor;
            let row = self.forces.len().max(1);
            let length = self.pending.len() / row;
            for valve in &mut self.valves {
                valve.remaining -= increment;
                if valve.remaining > 0.0 {
                    continue;
                }
                // Samples since contact began.
                let late = (-valve.remaining / increment).clamp(0.0, 1.0) as f32;
                let spread = 1.0 + SPEED_CYCLE_SPREAD * valve.noise.next_gaussian();
                let impulse = valve.momentum * speed * spread.max(0.0);
                // A half-sine of area `J` peaks at `J pi / (2 tau)`.
                let tau = valve.contact / self.sample_rate;
                let peak = impulse * std::f32::consts::PI / (2.0 * tau);
                let mut t = late;
                let mut k = self.head;
                while t < valve.contact {
                    self.pending[k * row + valve.point] +=
                        peak * (std::f32::consts::PI * t / valve.contact).sin();
                    t += 1.0;
                    k = (k + 1) % length;
                }
                let jitter = cycle_jitter(&mut valve.noise);
                valve.remaining += 1.0 + f64::from(jitter - valve.jitter);
                valve.jitter = jitter;
            }
        }
        let row = self.forces.len().max(1);
        let length = self.pending.len() / row;
        let now = &mut self.pending[self.head * row..][..self.forces.len()];
        self.forces.copy_from_slice(now);
        now.fill(0.0);
        self.head = (self.head + 1) % length.max(1);
        self.forces.iter().sum()
    }

    /// Stops the force in flight and puts the crank back at phase zero.
    pub fn reset(&mut self) {
        for valve in &mut self.valves {
            valve.remaining = f64::from(valve.at);
            valve.jitter = 0.0;
        }
        self.pending.fill(0.0);
        self.forces.fill(0.0);
        self.head = 0;
    }
}

impl SeatedValve {
    fn new(sample_rate: f32, side: usize, diameter: f64, nominal: f32, seed: u32) -> Self {
        let mut noise = Noise::new(seed.wrapping_mul(0x9E37_79B9));
        // A first few words out of xorshift follow the seed.
        for _ in 0..8 {
            noise.next_u32();
        }
        let mass = moving_mass(diameter, STEEL_DENSITY);
        let build = (1.0 + SPEED_BUILD_SPREAD * noise.next_gaussian()).max(0.0);
        // Cam angle to a fraction of the cycle, which is one cam turn.
        let offset = (ANGLE_BUILD_SPREAD / TAU) as f32 * noise.next_gaussian();
        let at = (nominal + offset).rem_euclid(1.0);
        Self {
            side,
            point: 0,
            at,
            remaining: f64::from(at),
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

// ---------------------------------------------------------------------------
// The casting
// ---------------------------------------------------------------------------

/// Characteristic impedance of the air the casting radiates into [Pa s/m].
pub const AIR_IMPEDANCE: f64 = 415.0;

/// Speed of sound in that air [m/s].
pub const AIR_SOUND_SPEED: f64 = 343.0;

/// Young's modulus of the head's aluminium [Pa].
pub const HEAD_MODULUS: f64 = 70.0e9;

/// Density of the head's aluminium [kg/m^3].
pub const HEAD_DENSITY: f64 = 2_700.0;

/// Poisson's ratio of the head's aluminium [-].
pub const HEAD_POISSON: f64 = 0.33;

/// Effective wall thickness of a head casting [m]. An estimate.
pub const HEAD_THICKNESS: f64 = 0.018;

/// Width of a head in bore diameters [-]. An estimate.
pub const HEAD_WIDTH_BORES: f64 = 2.5;

/// Loss factor of the assembled casting [-]. An estimate.
pub const CASTING_LOSS_FACTOR: f64 = 0.04;

/// Radiating surface of a [`REFERENCE_MASS`] engine [m^2]. An estimate; other
/// engines scale it as mass to the two thirds, as similar solids do.
pub const REFERENCE_SURFACE: f64 = 1.8;

/// Engine mass [`REFERENCE_SURFACE`] is quoted for [kg].
pub const REFERENCE_MASS: f64 = 200.0;

/// Band the resolved modes cover [Hz].
pub const CASTING_BAND_HZ: (f64, f64) = (300.0, 12_000.0);

/// Most modes resolved; a casting with more gives each one's share to these.
pub const MAX_CASTING_MODES: usize = 96;

/// Distance the radiated pressure is given at [m].
const DISTANCE: f64 = 1.0;

/// What of an engine decides how its casting answers an impact.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Casting {
    /// Plate area of the heads together [m^2].
    pub head_area: f64,
    /// Wall thickness of the heads [m].
    pub thickness: f64,
    /// Surface of the whole engine [m^2].
    pub surface: f64,
    /// Mass of the whole engine [kg].
    pub mass: f64,
    /// Heads, each a casting of its own [-].
    pub banks: usize,
    /// Length of one head over its width [-].
    pub aspect: f64,
}

impl Casting {
    /// The casting of a block with `banks` heads.
    pub fn of(spec: &StructuralSpec, banks: usize) -> Self {
        let length = spec.cylinders_per_bank.max(1) as f64 * f64::from(spec.spacing());
        let mass = spec.dressed_mass.max(1.0);
        let width = HEAD_WIDTH_BORES * spec.bore.max(0.01);
        Self {
            head_area: banks.max(1) as f64 * length * width,
            banks: banks.max(1),
            aspect: length / width,
            thickness: HEAD_THICKNESS,
            surface: REFERENCE_SURFACE * (mass / REFERENCE_MASS).powf(2.0 / 3.0),
            mass,
        }
    }

    /// Mean spacing of the heads' bending modes, all together [Hz]:
    /// `h c_L / (sqrt(3) S)`.
    pub fn mode_spacing(&self) -> f64 {
        self.thickness * self.wave_speed() / (3f64.sqrt() * self.head_area)
    }

    /// Speed of a longitudinal wave in a plate of the head's metal [m/s].
    fn wave_speed(&self) -> f64 {
        (HEAD_MODULUS / (HEAD_DENSITY * (1.0 - HEAD_POISSON.powi(2)))).sqrt()
    }

    /// Natural frequency of mode `(m, n)` of one head, as a simply supported
    /// plate [Hz]: `(pi/2) h c_L / sqrt(12) (m^2/L^2 + n^2/W^2)`.
    pub fn plate_hz(&self, m: u32, n: u32) -> f64 {
        let area = self.head_area / self.banks.max(1) as f64;
        let length = (area * self.aspect).sqrt();
        let width = area / length;
        let across = (f64::from(m) / length).powi(2) + (f64::from(n) / width).powi(2);
        0.5 * PI * self.thickness * self.wave_speed() / 12f64.sqrt() * across
    }

    /// Mobility of an infinite plate of the head's thickness [m/(N s)]:
    /// `1 / (8 sqrt(D rho h))`.
    pub fn mobility(&self) -> f64 {
        let stiffness = HEAD_MODULUS * self.thickness.powi(3) / 12.0 / (1.0 - HEAD_POISSON.powi(2));
        1.0 / (8.0 * (stiffness * HEAD_DENSITY * self.thickness).sqrt())
    }

    /// Radiation efficiency at `hz` [-]: one above the critical frequency of
    /// the wall, falling with the square of frequency below it.
    pub fn radiation_efficiency(&self, hz: f64) -> f64 {
        let critical = AIR_SOUND_SPEED.powi(2) / (1.8 * self.thickness * self.wave_speed());
        if hz > critical {
            1.0
        } else {
            ((hz / critical).powi(2) + 0.05).min(1.0)
        }
    }

    /// Mean square pressure at one metre per mean square force at `hz`
    /// [(Pa/N)^2], by the energy balance.
    pub fn pressure_per_force_squared(&self, hz: f64) -> f64 {
        let radiated =
            AIR_IMPEDANCE * self.radiation_efficiency(hz) * self.surface * self.mobility()
                / (TAU * hz * CASTING_LOSS_FACTOR * self.mass);
        AIR_IMPEDANCE * radiated / (TAU * DISTANCE * DISTANCE)
    }
}

/// One resonance of one head.
#[derive(Debug, Clone)]
struct CastingMode {
    bank: usize,
    hz: f64,
    /// Half waves along and across the head.
    order: (u32, u32),
    filter: Biquad,
    /// Level and shape at the listener [Pa/N].
    gain: f32,
    /// Force on the mode that stands for one pascal of gas pressure [N/Pa]:
    /// the gain the gas wants over [`Self::gain`].
    gas: f32,
}

/// The heads as banks of resonances: forces in newtons and gas pressures in
/// pascals at places on them, pascals at one metre out. A mode has one filter
/// and two levels, the energy balance for a force and the structure
/// attenuation for a pressure.
#[derive(Debug, Clone)]
pub struct CastingRadiator {
    modes: Vec<CastingMode>,
    /// The shape of each mode at each drive point of its bank, a row a mode.
    shapes: Vec<f32>,
    points: usize,
}

impl CastingRadiator {
    /// Draws the modes of a casting and sets their gains. The draw is seeded,
    /// so an engine always has the same casting.
    pub fn new(sample_rate: f32, casting: &Casting, points: &[DrivePoint]) -> Self {
        let banks = casting.banks.max(1);
        let mut modes = Vec::new();
        for bank in 0..banks {
            draw_bank(sample_rate, casting, bank, &mut modes);
        }
        let mut shapes = vec![0.0; modes.len() * points.len()];
        for (row, mode) in shapes.chunks_mut(points.len().max(1)).zip(&modes) {
            for (value, point) in row.iter_mut().zip(points) {
                if point.bank % banks == mode.bank {
                    *value = mode_shape(mode.order, point.u, point.v) as f32;
                }
            }
        }
        Self {
            modes,
            shapes,
            points: points.len(),
        }
    }

    /// Natural frequencies of the resolved modes of all the heads, rising [Hz].
    pub fn frequencies(&self) -> Vec<f64> {
        let mut all: Vec<f64> = self.modes.iter().map(|m| m.hz).collect();
        all.sort_by(f64::total_cmp);
        all
    }

    /// Pressure at one metre over this sample for a force [N] and a gas
    /// pressure [Pa] at each drive point [Pa].
    #[inline]
    pub fn process(&mut self, forces: &[f32], pressures: &[f32]) -> f32 {
        let mut out = 0.0;
        for (mode, row) in self
            .modes
            .iter_mut()
            .zip(self.shapes.chunks(self.points.max(1)))
        {
            let drive: f32 = row
                .iter()
                .zip(forces)
                .zip(pressures)
                .map(|((s, f), p)| s * (f + mode.gas * p))
                .sum();
            out += mode.filter.process(drive) * mode.gain;
        }
        out
    }

    /// Stills the casting.
    pub fn reset(&mut self) {
        for mode in &mut self.modes {
            mode.filter.reset();
        }
    }
}

/// Shape of plate mode `order` at `(u, v)`, its mean square over the plate
/// one.
pub fn mode_shape(order: (u32, u32), u: f64, v: f64) -> f64 {
    let along = |n: u32, x: f64| {
        let scale = if n == 0 { 1.0 } else { 2f64.sqrt() };
        scale * (f64::from(n) * PI * x).cos()
    };
    along(order.0, u) * along(order.1, v)
}

/// Draws the modes of one head onto `modes`.
fn draw_bank(sample_rate: f32, casting: &Casting, bank: usize, modes: &mut Vec<CastingMode>) {
    let banks = casting.banks.max(1);
    let most = MAX_CASTING_MODES / banks;
    let (low, high) = CASTING_BAND_HZ;
    let high = high.min(0.45 * f64::from(sample_rate));
    let spacing = (casting.mode_spacing() * banks as f64).max((high - low) / most as f64);
    let mut noise =
        Noise::new(0x6A09_E667u32.wrapping_add((bank as u32).wrapping_mul(0x9E37_79B9)));
    let mut frequencies = Vec::new();
    let mut next = low + spacing * f64::from(noise.next_unit());
    while next < high && frequencies.len() < most {
        frequencies.push(next);
        next += spacing * (0.5 + f64::from(noise.next_unit()));
    }

    // Each drawn mode takes the plate shape whose own frequency is nearest it
    // and not taken. `(0, 0)` is the head moving whole, which does not ring.
    let mut orders: Vec<((u32, u32), f64)> = (0..=64)
        .flat_map(|m| (0..=64).map(move |n| (m, n)))
        .skip(1)
        .map(|(m, n)| ((m, n), casting.plate_hz(m, n)))
        .filter(|&(_, f)| f < 2.0 * high)
        .collect();
    let q = 1.0 / CASTING_LOSS_FACTOR;
    let coefficients: Vec<BiquadCoeffs> = frequencies
        .iter()
        .map(|&f| BiquadCoeffs::bandpass(sample_rate, f as f32, q as f32))
        .collect();
    let gains_for = |from: f64, target: &dyn Fn(f64) -> f64| {
        band_gains(
            sample_rate,
            spacing,
            &frequencies,
            &coefficients,
            from,
            target,
        )
    };
    let gains = gains_for(low, &|f| casting.pressure_per_force_squared(f));
    // The gas comes in only above its crossover.
    let gas_gains = gains_for(crossover_hz(casting), &cylinder_share);

    let drawn = frequencies.into_iter().zip(coefficients);
    for ((hz, c), (gain, gas_gain)) in drawn.zip(gains.into_iter().zip(gas_gains)) {
        let nearest = (0..orders.len()).min_by(|&a, &b| {
            (orders[a].1 - hz)
                .abs()
                .total_cmp(&(orders[b].1 - hz).abs())
        });
        let order = nearest.map_or((1, 0), |i| orders.swap_remove(i).0);
        // The mode shape at the listener has either sign.
        let sign = if noise.next_unit() < 0.5 { -1.0 } else { 1.0 };
        modes.push(CastingMode {
            bank,
            hz,
            order,
            filter: Biquad::new(c),
            gain: (sign * gain) as f32,
            gas: (gas_gain / gain) as f32,
        });
    }
}

/// The gain of each mode that makes the band about it carry `target` from
/// `from` [Hz] up, the mean square pressure at one metre per mean square drive,
/// for a drive anywhere on the plate. Mode shapes are orthogonal over it, so there the modes' powers
/// add.
fn band_gains(
    sample_rate: f32,
    spacing: f64,
    frequencies: &[f64],
    coefficients: &[BiquadCoeffs],
    from: f64,
    target: &dyn Fn(f64) -> f64,
) -> Vec<f64> {
    let (low, high) = CASTING_BAND_HZ;
    let high = high.min(0.45 * f64::from(sample_rate));
    // Each mode stands for the stretch of spectrum nearest it, and a bandpass
    // of unit peak passes `pi/2 eta f` of bandwidth.
    let count = frequencies.len();
    let mut gains: Vec<f64> = (0..count)
        .map(|i| {
            let below = if i == 0 {
                low
            } else {
                0.5 * (frequencies[i - 1] + frequencies[i])
            };
            let above = if i + 1 == count {
                high
            } else {
                0.5 * (frequencies[i] + frequencies[i + 1])
            };
            let f = frequencies[i];
            let power = target(f) * (above - below) / (0.5 * PI * CASTING_LOSS_FACTOR * f);
            power.sqrt()
        })
        .collect();
    level_bands(
        sample_rate,
        spacing,
        frequencies,
        coefficients,
        from,
        target,
        &mut gains,
    );
    gains
}

/// Trims the gains of the modes from `from` [Hz] up until the band about each
/// carries `target`, as much of it as lies above `from`.
fn level_bands(
    sample_rate: f32,
    spacing: f64,
    frequencies: &[f64],
    coefficients: &[BiquadCoeffs],
    from: f64,
    target: &dyn Fn(f64) -> f64,
    gains: &mut [f64],
) {
    const POINTS: usize = 1_600;
    let (low, high) = CASTING_BAND_HZ;
    let high = high.min(0.45 * f64::from(sample_rate));
    // A logarithmic grid, so a point stands for a width proportional to it.
    let grid: Vec<f64> = (0..POINTS)
        .map(|k| low * (high / low).powf((k as f64 + 0.5) / POINTS as f64))
        .collect();
    let responses: Vec<Vec<f64>> = coefficients
        .iter()
        .map(|c| {
            grid.iter()
                .map(|&f| {
                    let (re, im) = response(c, TAU * f / f64::from(sample_rate));
                    re * re + im * im
                })
                .collect()
        })
        .collect();
    for _ in 0..12 {
        let got: Vec<f64> = (0..POINTS)
            .map(|k| {
                let power: f64 = responses
                    .iter()
                    .zip(gains.iter())
                    .map(|(h, g)| g * g * h[k])
                    .sum();
                power * grid[k]
            })
            .collect();
        for (i, &centre) in frequencies.iter().enumerate() {
            // A mode under `from` keeps its own share: it has nothing to make
            // up for above it.
            if centre < from {
                continue;
            }
            let (mut want, mut have) = (0.0, 0.0);
            for (k, &f) in grid.iter().enumerate() {
                if f >= from && (f - centre).abs() <= (0.25 * centre).max(spacing) {
                    want += target(f) * f;
                    have += got[k];
                }
            }
            if have > 0.0 {
                gains[i] *= (want / have).powf(0.25);
            }
        }
    }
}

/// A biquad's response at `w` radians a sample, as real and imaginary parts.
fn response(c: &BiquadCoeffs, w: f64) -> (f64, f64) {
    let (s1, c1) = w.sin_cos();
    let (s2, c2) = (2.0 * w).sin_cos();
    let part = |a0: f32, a1: f32, a2: f32| {
        let (a0, a1, a2) = (f64::from(a0), f64::from(a1), f64::from(a2));
        (a0 + a1 * c1 + a2 * c2, -(a1 * s1 + a2 * s2))
    };
    let (nr, ni) = part(c.b0, c.b1, c.b2);
    let (dr, di) = part(1.0, c.a1, c.a2);
    let norm = dr * dr + di * di;
    ((nr * dr + ni * di) / norm, (ni * dr - nr * di) / norm)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::orders::fft;

    const FS: f32 = 48_000.0;
    const SIZE: ValveSize = ValveSize {
        diameter: 0.035,
        count: 2,
    };
    const CLOSING: [f32; 2] = [440.0 / 720.0, 240.0 / 720.0];

    fn impacts(phases: &[f32]) -> ValveImpacts {
        ValveImpacts::new(FS, [Some(SIZE); 2], CLOSING, phases)
    }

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
        let mut impacts = impacts(&[0.0, 0.25, 0.5, 0.75]);
        assert_eq!(impacts.valves.len(), 16);
        let cycle_hz = 25.0f32;
        let cycles = 200;
        let samples = (cycles as f32 * FS / cycle_hz) as usize;
        let mut total = 0.0f64;
        for _ in 0..samples {
            total += f64::from(impacts.step(f64::from(cycle_hz / FS), cycle_hz)) / f64::from(FS);
        }
        let speed = seating_speed(f64::from(cycle_hz));
        let each: f64 = impacts.valves.iter().map(|v| f64::from(v.momentum)).sum();
        let want = f64::from(cycles) * speed * each;
        assert!((total / want - 1.0).abs() < 0.02, "{total} against {want}");
    }

    #[test]
    fn a_steeper_ramp_lands_its_own_side_harder() {
        let stock = impacts(&[0.0]);
        let steep = impacts(&[0.0]).with_ramp_rates([3.0, 1.0]);
        for (a, b) in stock.valves.iter().zip(&steep.valves) {
            let want = if a.side == 0 { 3.0 } else { 1.0 };
            assert!((b.momentum / a.momentum - want).abs() < 1e-6);
        }
    }

    #[test]
    fn a_run_repeats_and_no_two_valves_are_alike() {
        let mut a = impacts(&[0.0]);
        let mut b = a.clone();
        for _ in 0..20_000 {
            assert_eq!(
                a.step(50.0 / 48_000.0, 50.0).to_bits(),
                b.step(50.0 / 48_000.0, 50.0).to_bits()
            );
        }
        let momenta: Vec<f32> = a.valves.iter().map(|v| v.momentum).collect();
        assert!(momenta
            .iter()
            .enumerate()
            .all(|(i, m)| !momenta[..i].contains(m)));
    }

    /// Places spread evenly over every head, over which the mode shapes are
    /// orthogonal up to eight half waves.
    fn spread(casting: &Casting) -> Vec<DrivePoint> {
        const ACROSS: usize = 8;
        let mut points = Vec::new();
        for bank in 0..casting.banks {
            for i in 0..ACROSS * ACROSS {
                points.push(DrivePoint {
                    bank,
                    u: ((i / ACROSS) as f64 + 0.5) / ACROSS as f64,
                    v: ((i % ACROSS) as f64 + 0.5) / ACROSS as f64,
                });
            }
        }
        points
    }

    /// Octave levels of the casting under a random train of equal impulses at
    /// random places, against the integral of the train's force spectrum through the energy
    /// balance [dB].
    fn octave_errors(casting: &Casting) -> Vec<f64> {
        const SIZE: usize = 1 << 19;
        let (impulse, mass, rate) = (0.05, 0.075, 500.0);
        let tau = contact_time(mass);
        let length = tau * f64::from(FS);
        let points = spread(casting);
        // One force a sample and where it is; two that overlap share a place.
        let mut force = vec![0.0f32; SIZE];
        let mut place = vec![0usize; SIZE];
        let mut noise = Noise::new(5);
        for _ in 0..(rate * SIZE as f64 / f64::from(FS)) as usize {
            let start = f64::from(noise.next_unit()) * SIZE as f64;
            let at = noise.next_u32() as usize % points.len();
            let mut n = start.ceil();
            while n - start < length {
                let shape = (PI * (n - start) / length).sin();
                force[n as usize % SIZE] += (impulse * PI / (2.0 * tau) * shape) as f32;
                place[n as usize % SIZE] = at;
                n += 1.0;
            }
        }
        let mut radiator = CastingRadiator::new(FS, casting, &points);
        let mut row = vec![0.0f32; points.len()];
        let silent = row.clone();
        let mut play = |x: f32, at: usize| {
            row[at] = x;
            let out = radiator.process(&row, &silent);
            row[at] = 0.0;
            f64::from(out)
        };
        // Once round to fill the casting, once to measure.
        for (&x, &at) in force.iter().zip(&place) {
            play(x, at);
        }
        let mut re: Vec<f64> = force
            .iter()
            .zip(&place)
            .map(|(&x, &at)| play(x, at))
            .collect();
        let mut im = vec![0.0; SIZE];
        let twiddle: Vec<(f64, f64)> = (0..SIZE / 2)
            .map(|k| {
                let (s, c) = (-TAU * k as f64 / SIZE as f64).sin_cos();
                (c, s)
            })
            .collect();
        fft(&mut re, &mut im, &twiddle);
        let bin = f64::from(FS) / SIZE as f64;
        [500.0, 1_000.0, 2_000.0, 4_000.0, 8_000.0]
            .iter()
            .map(|centre| {
                let first = (centre / 2f64.sqrt() / bin).ceil() as usize;
                let last = (centre * 2f64.sqrt() / bin) as usize;
                let (mut got, mut want) = (0.0, 0.0);
                for k in first..=last {
                    let f = k as f64 * bin;
                    let x = 2.0 * f * tau;
                    let shape = if (1.0 - x * x).abs() < 1e-3 {
                        PI / 4.0
                    } else {
                        (PI * f * tau).cos() / (1.0 - x * x)
                    };
                    got += 2.0 * (re[k] * re[k] + im[k] * im[k]) / (SIZE * SIZE) as f64;
                    want += 2.0
                        * rate
                        * (impulse * shape).powi(2)
                        * casting.pressure_per_force_squared(f)
                        * bin;
                }
                10.0 * (got / want).log10()
            })
            .collect()
    }

    #[test]
    fn an_impulse_train_radiates_the_energy_balance_in_every_octave() {
        let s65 = StructuralSpec::new(202.0, 0.092, 4).with_bore_spacing(0.098);
        // And a casting with more modes than are resolved.
        let mut broad = Casting::of(&s65, 2);
        broad.head_area = 1.8;
        assert!(CASTING_BAND_HZ.1 / broad.mode_spacing() > MAX_CASTING_MODES as f64);
        for casting in [Casting::of(&s65, 2), broad] {
            let errors = octave_errors(&casting);
            assert!(errors.iter().all(|e| e.abs() < 2.0), "{errors:?}");
        }
    }

    #[test]
    fn gas_pressure_leaves_what_a_force_does_alone() {
        let points = drive_points(&[0, 0, 0, 0, 1, 1, 1, 1]);
        let casting = Casting::of(
            &StructuralSpec::new(202.0, 0.092, 4).with_bore_spacing(0.098),
            2,
        );
        let play = |force: f32, pressure: f32| {
            let mut radiator = CastingRadiator::new(FS, &casting, &points);
            let mut forces = vec![0.0f32; points.len()];
            let mut pressures = vec![0.0f32; points.len()];
            (0..4_800)
                .map(|n| {
                    let hit = if n == 0 { 1.0 } else { 0.0 };
                    forces[0] = force * hit;
                    pressures[BORE_CENTRE] = pressure * hit;
                    radiator.process(&forces, &pressures)
                })
                .collect::<Vec<f32>>()
        };
        let both = play(1.0e3, 1.0e5);
        let (force, gas) = (play(1.0e3, 0.0), play(0.0, 1.0e5));
        let peak = both.iter().fold(0.0f32, |m, x| m.max(x.abs()));
        for ((both, force), gas) in both.iter().zip(&force).zip(&gas) {
            assert!((both - force - gas).abs() < 1e-4 * peak);
        }
    }

    #[test]
    fn a_force_drives_a_mode_by_its_shape_where_it_lands() {
        // Mean square one over the plate, whatever the orders.
        for order in [(1, 0), (0, 1), (3, 2)] {
            let mean: f64 = (0..10_000)
                .map(|i| {
                    let (u, v) = ((i / 100) as f64 + 0.5, (i % 100) as f64 + 0.5);
                    mode_shape(order, u / 100.0, v / 100.0).powi(2)
                })
                .sum::<f64>()
                / 10_000.0;
            assert!((mean - 1.0).abs() < 1e-9, "{order:?}: {mean}");
        }
        // A force on a node drives nothing, and each bank is its own casting.
        let casting = Casting::of(&StructuralSpec::new(202.0, 0.092, 4), 2);
        let points = drive_points(&[0, 0, 0, 0, 1, 1, 1, 1]);
        let radiator = CastingRadiator::new(FS, &casting, &points);
        for (mode, row) in radiator
            .modes
            .iter()
            .zip(radiator.shapes.chunks(points.len()))
        {
            for (&shape, point) in row.iter().zip(&points) {
                let want = if point.bank == mode.bank {
                    mode_shape(mode.order, point.u, point.v)
                } else {
                    0.0
                };
                assert!((f64::from(shape) - want).abs() < 1e-6);
            }
        }
        assert!(mode_shape((1, 0), 0.5, 0.3).abs() < 1e-12);
    }

    #[test]
    fn the_mode_spacing_is_that_of_a_plate() {
        let casting = Casting::of(&StructuralSpec::new(202.0, 0.092, 4), 2);
        // h c_L / (sqrt(3) S) with c_L 5394 m/s.
        let want = 0.018 * 5_394.0 / (3f64.sqrt() * casting.head_area);
        assert!((casting.mode_spacing() / want - 1.0).abs() < 1e-3);
        let radiator = CastingRadiator::new(FS, &casting, &[]);
        let modes = radiator.frequencies();
        let mean = (modes[modes.len() - 1] - modes[0]) / (modes.len() - 1) as f64;
        assert!((mean / want - 1.0).abs() < 0.15, "{mean} against {want}");
    }
}
