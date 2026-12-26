//! Engine control unit: fuelling, ignition timing, knock closed-loop control,
//! limiter modes, and per-cylinder health.
//!
//! In a real engine, air-fuel ratio and spark advance are not constants — they
//! are dynamic control schedules mapped against engine speed and manifold load.
//!
//! - **Fuelling schedule**: Stoichiometric at idle/part-load, WOT enrichment
//!   near 12.5:1 for peak torque and knock-suppressing charge cooling, lean
//!   cruise (~15.5:1) for economy, transient acceleration enrichment, and
//!   deceleration fuel cut-off (DFCO) on overrun.
//! - **Ignition schedule**: Spark advance mapped against speed and load, with
//!   closed-loop knock retard driving the Livengood–Wu integral back below 1.
//! - **Limiter modes**: Hard cut, soft progressive cut, rotating stutter, with
//!   selectable fuel-cut versus spark-cut behaviour.
//! - **Per-cylinder health**: Individual cylinder spark and fuel health, allowing
//!   a fouled plug or dead injector to produce a realistic hole in the firing
//!   pattern.

use crate::physics::cylinder::{deg, wrap_cycle};
use crate::physics::engine_block::{IDLE_AIR_MARGIN, IDLE_FILLING, INTAKE_VOLUME_RATIO};
use crate::physics::thermodynamics::STOICH_AFR;

/// Maximum number of cylinders supported by the control unit.
pub const MAX_CYLINDERS: usize = 16;

/// Starter stall torque per litre of displacement, against the engine's drag [N m / L].
///
/// The first half of the sizing rule in [`Starter::for_engine`]: enough motor
/// to overcome what the whole engine costs to turn at all. Sized so the crank
/// settles a few hundred rev/min on a cold engine and climbs as the oil thins.
pub const STARTER_TORQUE_PER_LITRE: f64 = 40.0;

/// Margin a starter is sized over the compression it must cross [-].
///
/// The other half of the rule. The compression it is sized against is the one
/// logged in a motored cycle, and the first one met from rest is deeper: the
/// manifold of a stopped engine is full of air, about a fifth more than the
/// log holds. The rest of the margin is what turns "holds" into "turns".
pub const STARTER_HUMP_MARGIN: f64 = 1.4;

/// Crank angle a compression stroke is resisted over [rad].
///
/// Half a revolution nominally, but the gas only pushes back over the part of
/// it where the pressure has risen, which is the last quarter — so a quarter
/// revolution is what the flywheel actually has to bridge, and what the
/// starter's torque is integrated over in [`Starter::for_engine`].
pub const COMPRESSION_ANGLE: f64 = std::f64::consts::FRAC_PI_2;

/// Cranking speed a starter is sized to reach [rev/min].
///
/// Where the flywheel's stored energy is evaluated when the motor is specified.
/// Not a speed anything is held at: the crank finds its own, and this only sets
/// how much help the flywheel is assumed to be when the motor is chosen.
pub const STARTER_DESIGN_CRANK_RPM: f64 = 250.0;

/// Crank speed a starter runs to with nothing on the pinion [rev/min].
///
/// The other end of the machine's speed-torque line, and also the speed its
/// one-way clutch gives up at: past this the ring gear is driving the pinion
/// instead of the other way round. See [`Starter::update`].
pub const STARTER_FREE_SPEED: f64 = 450.0;

/// Ring gear teeth, which is the starter whine's order at the crank [-].
pub const STARTER_WHINE_ORDER: f64 = 129.0;

/// How long the engine must outrun the pinion before it is withdrawn [s].
///
/// Not a debounce. A one-way clutch freewheels the instant the ring gear gets
/// ahead of the pinion, and an engine that has not fired at all does that
/// between compression strokes — a single-cylinder engine spends two whole
/// revolutions accelerating into nothing before its next compression, and
/// passes the motor's own free speed doing it. What actually pulls the pinion
/// out is the solenoid dropping, and what drops the solenoid is somebody
/// deciding the engine is running. About a fifth of a second of continuous
/// overrun is that decision, and it is the same one a driver makes by ear.
pub const STARTER_RELEASE_HOLD: f64 = 0.20;

/// Speed drop below free speed tolerated during overrun hold [rev/min].
///
/// An engine catching cold has intra-cycle ripple: firing pulses accelerate the
/// crank past [`STARTER_FREE_SPEED`], but compression strokes before the next
/// chamber fires decelerate the crank by a few rev/min. Once continuous overrun
/// has started, allowing this modest margin prevents cyclic compression ripple
/// from resetting the release hold timer every stroke.
pub const STARTER_OVERRUN_HYSTERESIS_RPM: f64 = 2.5;

/// Fraction of commanded fuel that lands on a stone-cold port wall [-].
///
/// Petrol sprayed at a port that is at ambient does not all stay airborne: most
/// of the droplet mass hits the back of the valve and the port floor and stays
/// there as a liquid film. It is not lost — it evaporates and goes in later —
/// but "later" is a different cycle from the one it was metered for.
pub const COLD_WALL_FILM_FRACTION: f64 = 0.80;

/// Evaporation time constant of the port wall film on a stone-cold engine [s].
///
/// How long the film takes to give back what landed on it. Scales down with
/// the block temperature: a hot port boils fuel off it as fast as it arrives,
/// which is why a warm engine has no film and no lag at all.
pub const COLD_WALL_FILM_TAU: f64 = 0.90;

/// How much richer a stone-cold engine is commanded than a warm one [-].
///
/// Choke, by another name. The calibration knows the film is about to swallow
/// half of what it meters, so it meters more — and the two do not cancel,
/// because the enrichment is instant and the film is not.
pub const COLD_ENRICHMENT: f64 = 0.45;

/// Air-fuel ratio past which a homogeneous charge will not light [-].
///
/// The lean flammability limit of a petrol-air mixture in a cylinder, near
/// enough. Past it the spark makes a kernel and the kernel goes out, which
/// leaves a cylinder full of fuel and air going out of the exhaust valve
/// unburnt — the misfire that makes a cold engine stumble on its first few
/// firings, and the fuel that makes it pop once the pipe has warmed up.
pub const LEAN_MISFIRE_AFR: f64 = 20.5;

/// Crank travel from rest before the ECU knows where the crank is [deg].
///
/// Until then it injects nothing and fires nothing, and the cylinders are pure
/// gas springs. A 60-2 wheel with a cam sensor places the crank (US7624712B1),
/// and does so within one turn (CN106499532B).
pub const SYNC_DEGREES: f64 = 360.0;

/// Limiter cut mechanism.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LimiterCut {
    /// No cut active.
    None,
    /// Fuel cut: injectors disabled. No fuel reaches the exhaust, preventing backfires.
    Fuel,
    /// Spark cut: ignition disabled. Unburnt fuel enters the exhaust, enabling backfires.
    Spark,
}

/// Rev limiter intervention strategy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LimiterMode {
    /// Hard cut: all cylinders cut simultaneously at or above redline.
    HardCut,
    /// Soft progressive cut: ignition retard and partial cutting in a margin below redline.
    SoftCut,
    /// Rotating per-cylinder stutter: cuts cylinders in round-robin sequence.
    RotatingStutter,
}

/// Individual cylinder operating health.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderHealth {
    /// Whether spark ignition occurs normally.
    pub spark_ok: bool,
    /// Whether fuel injection occurs normally.
    pub fuel_ok: bool,
}

impl Default for CylinderHealth {
    fn default() -> Self {
        Self::healthy()
    }
}

impl CylinderHealth {
    /// A fully operational cylinder.
    pub fn healthy() -> Self {
        Self {
            spark_ok: true,
            fuel_ok: true,
        }
    }

    /// A fouled or disconnected spark plug: fuel is injected but never ignites.
    pub fn dead_plug() -> Self {
        Self {
            spark_ok: false,
            fuel_ok: true,
        }
    }

    /// A clogged or failed injector: no fuel delivered.
    pub fn dead_injector() -> Self {
        Self {
            spark_ok: true,
            fuel_ok: false,
        }
    }

    /// Completely dead cylinder: no fuel and no spark.
    pub fn dead() -> Self {
        Self {
            spark_ok: false,
            fuel_ok: false,
        }
    }

    /// Relative combustion power factor `[0.0, 1.0]`.
    pub fn combustion_factor(&self) -> f32 {
        if self.spark_ok && self.fuel_ok {
            1.0
        } else {
            0.0
        }
    }
}

/// The starter motor: the only thing that turns an engine which is not running.
///
/// A series-wound machine on a one-way clutch, described by the two numbers
/// that are its own — the torque it makes held still, and the speed it runs to
/// with nothing on the pinion. Between them the torque falls linearly, which is
/// close enough to a series motor's curve over the narrow part of it a starter
/// ever visits, and it is the *slope* that matters here rather than the shape:
/// a motor that makes more torque the harder it is held is a motor that cannot
/// be stalled by one compression stroke, only slowed by it.
///
/// # Nothing here shapes a cranking sound
///
/// There is no envelope in this struct and no chug in it. The chug is what
/// comes out when this torque meets
/// [`EngineBlock::instantaneous_indicated_torque`](crate::physics::engine_block::EngineBlock::instantaneous_indicated_torque):
/// the crank slows going up every compression stroke, the motor's torque rises
/// as it slows, and it drags the engine over the top and is given most of it
/// back down the other side. That is one chug per firing interval, at a rate
/// nobody wrote down, and it speeds up on a warm engine on its own because
/// thin oil is less friction for the same motor to work against.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Starter {
    /// Torque at the crankshaft with the pinion held still [N m].
    pub stall_torque: f64,
    /// Crankshaft speed the motor runs to with nothing to turn [rev/min].
    pub free_speed: f64,
    /// Tooth-mesh order of the pinion against the ring gear [per crank rev].
    pub whine_order: f64,
    /// Whether the pinion is meshed with the ring gear.
    pub engaged: bool,
    /// How long the engine has been continuously outrunning the pinion [s].
    pub overrun_time: f64,
    /// Whether the engine has fired since the starter went in.
    pub caught: bool,
}

impl Default for Starter {
    fn default() -> Self {
        Self {
            stall_torque: STARTER_TORQUE_PER_LITRE * 2.0,
            free_speed: STARTER_FREE_SPEED,
            whine_order: STARTER_WHINE_ORDER,
            engaged: false,
            overrun_time: 0.0,
            caught: false,
        }
    }
}

// ---------------------------------------------------------------------------
// Idle governor
// ---------------------------------------------------------------------------

/// Indicated mean pressure a whole swept volume of charge makes [Pa].
///
/// What the idle valve's travel is worth in torque, the one thing the governor
/// has to know about combustion. Typical of a spark-ignition engine at full
/// filling.
pub const IDLE_MEAN_PRESSURE_PER_FILLING: f64 = 1.2e6;

/// Four-stroke cycles between air passing the valve and its torque being felt,
/// past the manifold filling [-].
///
/// Charge is trapped once a cycle and its work arrives over the next one.
pub const IDLE_TORQUE_DELAY_CYCLES: f64 = 1.5;

/// Where a warm idle sits on the valve, before the integrator has learnt it [-].
pub const IDLE_FEED_FORWARD: f64 = 0.5 / IDLE_AIR_MARGIN;

/// Speed over the target past which the integrator is frozen [-].
///
/// An engine up here is coming down from the pedal, not idling, and what it
/// does says nothing about how much air the idle needs.
pub const IDLE_CLOSED_LOOP_LIMIT: f64 = 2.0;

/// Largest overspeed the integrator is shown, as a fraction of the target [-].
///
/// Anti-windup for the way down: a fall from high speed is transient, and the
/// valve should still be open when the engine arrives.
pub const IDLE_OVERSPEED_LIMIT: f64 = 0.3;

/// Largest overspeed the proportional term is shown, as a fraction of the
/// target [-].
///
/// Just past the band a warm idle moves in. An engine falling from the pedal
/// would otherwise arrive with the valve wound nearly shut, and dive through
/// its idle while the manifold filled again.
pub const IDLE_PROPORTIONAL_OVERSPEED_LIMIT: f64 = 0.1;

/// Idle spark correction for a speed error as large as the target [deg].
///
/// Spark is the fast half of an idle controller: it moves torque on the very
/// next firing, long before air can get through the manifold.
pub const IDLE_SPARK_GAIN: f64 = 40.0;

/// Most the idle controller takes out of or adds to idle advance [deg].
pub const IDLE_SPARK_AUTHORITY: (f64, f64) = (12.0, 12.0);

/// Time constant of the idle valve [s].
///
/// A stepper takes about a tenth of a second to move. The manifold filling and
/// the cylinder's own delay are not in here: the block solves those.
pub const IDLE_ACTUATOR_LAG: f64 = 0.10;

/// A PI idle governor on an air bypass, with an actuator that lags.
///
/// The thing a lopey idle was missing. The speed an engine idles at is the
/// speed at which the air the governor is letting past the throttle plate
/// makes exactly the torque the engine's own drag is taking away, and a
/// governor holds that point by measuring the error and moving a valve. Both
/// of those take time: the valve has mass, the manifold behind it has volume,
/// and the cylinder that fills from it is two strokes away from making the
/// torque that answers. Feed a controller with integral action through that
/// much phase lag into a torque curve steep enough and it does not settle —
/// it overshoots, is corrected, and overshoots the other way, for ever. That
/// is a lope, and it is why an engine with a cam too big for its idle hunts
/// while a stock one does not.
///
/// It is a controller and not a clamp: with too much gain for the manifold it
/// is feeding, it hunts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IdleGovernor {
    /// Proportional gain [bypass travel per rev/min].
    pub proportional: f64,
    /// Integral gain [bypass travel per rev/min per second].
    pub integral: f64,
    /// Actuator and air-path time constant [s].
    pub actuator_lag: f64,
    /// Most bypass travel the governor is allowed to command [-].
    ///
    /// A real idle valve runs out of travel, and an engine that needs more air
    /// than it has travel for does not idle. That is a correct outcome and the
    /// clamp is how it happens.
    pub authority: f64,
    /// Opening held with no speed error and nothing learnt [-].
    pub feed_forward: f64,
    /// Whether the driver is on the pedal, which freezes what has been learnt.
    pub held: bool,
    /// Accumulated speed error [rev/min s].
    pub error_integral: f64,
    /// Where the controller is asking the valve to be [-].
    pub command: f64,
    /// Where the valve actually is, one lag behind the command [-].
    pub position: f64,
}

impl Default for IdleGovernor {
    fn default() -> Self {
        Self {
            proportional: 0.0,
            integral: 0.0,
            actuator_lag: IDLE_ACTUATOR_LAG,
            authority: 1.0,
            feed_forward: 0.0,
            held: false,
            error_integral: 0.0,
            command: 0.0,
            position: 0.0,
        }
    }
}

impl IdleGovernor {
    /// A governor for a valve with this lag [s] and travel [-]. It has no
    /// gains until [`IdleGovernor::for_engine`] fits it to an engine.
    pub fn with_valve(actuator_lag: f64, authority: f64) -> Self {
        Self {
            actuator_lag,
            authority,
            ..Self::default()
        }
    }

    /// This valve on an engine of a given flywheel [kg m^2], swept volume
    /// [m^3] and idle speed [rev/min], with its gains worked out from them and
    /// the valve already at a warm idle's opening.
    ///
    /// The loop is a flywheel integrating torque behind three lags: the valve,
    /// the manifold filling and the wait for the next charge to burn. Their sum
    /// sets the gains by the symmetric optimum, `kp = 1 / (2 K sum)` and a
    /// reset time of `4 sum`, where `K` is the acceleration a full travel of
    /// the valve is worth. That holds about 37 degrees of phase margin with no
    /// help from the engine's own damping, which only adds to it.
    pub fn for_engine(self, inertia: f64, displacement: f64, idle_rpm: f64) -> Self {
        let cycle = 120.0 / idle_rpm.max(1.0);
        let lag = self.actuator_lag + (INTAKE_VOLUME_RATIO + IDLE_TORQUE_DELAY_CYCLES) * cycle;
        let torque_per_travel = IDLE_MEAN_PRESSURE_PER_FILLING * displacement.max(1e-6)
            / (4.0 * std::f64::consts::PI)
            * IDLE_AIR_MARGIN
            * IDLE_FILLING;
        let rpm_per_second = torque_per_travel / inertia.max(1e-3) * 30.0 / std::f64::consts::PI;
        let proportional = 1.0 / (2.0 * rpm_per_second * lag);
        Self {
            proportional,
            integral: proportional / (4.0 * lag),
            feed_forward: IDLE_FEED_FORWARD,
            command: IDLE_FEED_FORWARD,
            position: IDLE_FEED_FORWARD,
            ..self
        }
    }
}

impl Starter {
    /// The motor this engine would be fitted with.
    ///
    /// Two requirements, and the motor has to meet both. It has to turn the
    /// engine against its steady drag at all, which scales with `displacement`
    /// [m^3]; and it has to get the crank over `peak_hump` [N m], the deepest
    /// the gas torque goes anywhere in a motored cycle. The second is where
    /// `inertia` [kg m^2] comes in: a flywheel arrives at a compression with
    /// energy already in it and gives all of that back on the way up, so the
    /// motor only has to find what is left over. That is why a six-litre V12
    /// is cranked by a modest motor and a single-cylinder thumper is not — the
    /// V12's compressions overlap and its flywheel is heavy, and the thumper's
    /// hump arrives once every two revolutions with nothing behind it.
    ///
    /// Both terms, and the larger wins. Sizing on drag alone leaves an engine
    /// the motor cannot get over TDC; sizing on the hump alone bolts a crane
    /// motor to a V12 that never needed one.
    pub fn for_engine(displacement: f64, peak_hump: f64, inertia: f64) -> Self {
        let drag_sized = STARTER_TORQUE_PER_LITRE * (displacement * 1_000.0).max(0.1);
        let design_omega = STARTER_DESIGN_CRANK_RPM * std::f64::consts::PI / 30.0;
        let flywheel = 0.5 * inertia.max(0.0) * design_omega * design_omega / COMPRESSION_ANGLE;
        let hump_sized = STARTER_HUMP_MARGIN * peak_hump.max(0.0) - flywheel;
        Self {
            stall_torque: drag_sized.max(hump_sized),
            ..Self::default()
        }
    }

    /// Torque the motor is putting into the crankshaft at this speed [N m].
    ///
    /// Zero when the pinion is out, and zero past [`Self::free_speed`] — a
    /// motor cannot drive a shaft that is already turning faster than it wants
    /// to, and the one-way clutch means it cannot be driven by one either.
    pub fn torque(&self, rpm: f64) -> f64 {
        if !self.engaged {
            return 0.0;
        }
        (self.stall_torque * (1.0 - rpm.max(0.0) / self.free_speed.max(1.0))).max(0.0)
    }

    /// Meshes the pinion: the key going to START.
    pub fn engage(&mut self) {
        self.engaged = true;
        self.overrun_time = 0.0;
        self.caught = false;
    }

    /// Throws the pinion out once the engine is plainly running on its own.
    ///
    /// The condition is the machine's own, not a flag set by whatever decided
    /// the engine had caught: the engine has to be outrunning the motor, and it
    /// has to keep doing it for [`STARTER_RELEASE_HOLD`]. An engine that has
    /// fired holds that for as long as anyone cares to watch, because it is
    /// accelerating away; an engine merely coasting between compression strokes
    /// gives it back on the next one and the motor stays in, which is what a
    /// real one does to an engine that will not start.
    pub fn update(&mut self, rpm: f64, dt: f64) {
        if !self.engaged {
            return;
        }
        // Speed ripple between firing strokes dips slightly below free speed on
        // compression; once overrun has been established, allow a modest margin
        // so intra-cycle ripple on an engine that has caught does not reset the
        // release timer every stroke.
        let threshold = if self.overrun_time > 0.0 {
            self.free_speed - STARTER_OVERRUN_HYSTERESIS_RPM
        } else {
            self.free_speed
        };
        if rpm > threshold {
            self.overrun_time += dt;
            if self.overrun_time >= STARTER_RELEASE_HOLD && rpm >= self.free_speed {
                self.engaged = false;
            }
        } else {
            self.overrun_time = 0.0;
        }
    }

    /// Tooth-mesh frequency of the pinion against the ring gear [Hz].
    ///
    /// Zero with the pinion out, which is what silences the whine: the starter
    /// is not faded down on release, it stops being meshed with anything.
    pub fn whine_hz(&self, rpm: f64) -> f64 {
        if !self.engaged {
            return 0.0;
        }
        self.whine_order * rpm.max(0.0) / 60.0
    }
}

impl IdleGovernor {
    /// Advances the controller and its actuator one frame, returning the
    /// bypass position the engine will actually breathe through [-].
    ///
    /// The integrator is held whenever the command is against its own stop, so
    /// an engine being driven well over its idle by the pedal does not spend
    /// that time winding the integral down into a hole it has to climb back
    /// out of before it can catch the engine on the way down.
    pub fn update(&mut self, target_rpm: f64, rpm: f64, dt: f64) -> f64 {
        if !(dt.is_finite() && dt > 0.0) {
            return self.position;
        }
        let error = target_rpm - rpm;
        let learning = !self.held && rpm < target_rpm * IDLE_CLOSED_LOOP_LIMIT;
        let trim = if learning {
            let proposed = self.error_integral + error.max(-IDLE_OVERSPEED_LIMIT * target_rpm) * dt;
            let unclamped =
                self.feed_forward + self.proportional * error + self.integral * proposed;
            // Conditional integration: only accumulate if doing so would not
            // drive the command further past a limit it has already reached.
            if (unclamped > 0.0 || proposed > self.error_integral)
                && (unclamped < self.authority || proposed < self.error_integral)
            {
                self.error_integral = proposed;
            }
            self.proportional * error.max(-IDLE_PROPORTIONAL_OVERSPEED_LIMIT * target_rpm)
        } else {
            // Held at the learnt opening: the dashpot.
            0.0
        };
        self.command = (self.feed_forward + trim + self.integral * self.error_integral)
            .clamp(0.0, self.authority);

        // First-order lag towards the command. Exponential rather than a fixed
        // step so the lag is a time and not a frame count.
        let alpha = 1.0 - (-dt / self.actuator_lag.max(1e-4)).exp();
        self.position += (self.command - self.position) * alpha;
        self.position
    }

    /// Resets the controller to its feed-forward opening and no history.
    pub fn reset(&mut self) {
        self.error_integral = 0.0;
        self.command = self.feed_forward;
        self.position = self.feed_forward;
    }
}

/// Time constant of the mean the hunt is measured against [s].
///
/// Slower than any lope worth the name and faster than a warm-up, so the mean
/// follows the idle the engine is settling towards without following the
/// swing about it.
pub const IDLE_HUNT_MEAN_TAU: f64 = 4.0;

/// Longest gap between crossings still counted as a hunt [s].
///
/// Past this the engine is not oscillating, it is drifting, and reporting a
/// six second "period" would be worse than reporting none.
pub const IDLE_HUNT_TIMEOUT: f64 = 6.0;

/// Smallest speed swing counted as a hunt rather than as combustion roughness
/// [rev/min].
///
/// Every engine's speed ripples at firing rate; a lope is something a listener
/// hears as a *rate*, and under a few rev either side of the mean there is no
/// rate to hear.
pub const IDLE_HUNT_FLOOR_RPM: f64 = 3.0;

/// Fraction of the last swing a crossing has to clear to count [-].
///
/// The trigger is a Schmitt, not a comparator. Speed crosses its own mean
/// several times per cycle on the firing ripple alone, and timing between
/// those gives the ripple's period rather than the lope's — which is how a
/// hundred-rev hunt comes back reported as a seven-rev one.
pub const IDLE_HUNT_HYSTERESIS: f64 = 0.25;

/// Measures the period and depth of an idle that will not settle.
///
/// A lope is a limit cycle, so it has a period, and a period is a number — the
/// point of this is that the chop can be measured rather than argued about.
/// Engine speed is compared against its own slow mean through a Schmitt
/// trigger, and the time from one rise through the upper threshold to the next
/// is the period; the extremes between them are the depth.
///
/// Both come back zero on an engine that has converged, which is the honest
/// answer for one: there is no period, not a very long one.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct IdleHunt {
    /// Slow mean of engine speed, the line the swing is measured about [rev/min].
    pub mean: f64,
    /// Time since the speed last rose through the upper threshold [s].
    seconds_since_crossing: f64,
    /// Whether the trigger is currently latched high.
    latched_high: bool,
    /// Extremes seen since that crossing [rev/min].
    peak: f64,
    trough: f64,
    /// Whether a first crossing has happened, so an interval can be timed.
    started: bool,
    /// Period of the limit cycle, or `0` when the idle has settled [s].
    pub period: f64,
    /// Peak-to-peak speed swing over that period [rev/min].
    pub amplitude: f64,
}

impl IdleHunt {
    /// Feeds one frame of engine speed to the detector.
    pub fn observe(&mut self, rpm: f64, dt: f64) {
        if !(dt.is_finite() && dt > 0.0 && rpm.is_finite()) {
            return;
        }
        if self.mean <= 0.0 {
            self.mean = rpm;
            self.peak = rpm;
            self.trough = rpm;
            return;
        }
        self.mean += (rpm - self.mean) * (1.0 - (-dt / IDLE_HUNT_MEAN_TAU).exp());
        self.peak = self.peak.max(rpm);
        self.trough = self.trough.min(rpm);
        self.seconds_since_crossing += dt;

        // Sized from the swing already measured, so the trigger widens with
        // the lope it is following and stays narrow on an engine that is only
        // rippling.
        let band = (IDLE_HUNT_HYSTERESIS * self.amplitude).max(IDLE_HUNT_FLOOR_RPM);
        if self.latched_high {
            if rpm < self.mean - band {
                self.latched_high = false;
            }
        } else if rpm > self.mean + band {
            self.latched_high = true;
            if self.started {
                // One-pole over successive cycles: a limit cycle in a system
                // this nonlinear is periodic on average rather than exactly,
                // and a figure that jumps every cycle is not a measurement.
                let blend = 0.35;
                self.period += (self.seconds_since_crossing - self.period) * blend;
                self.amplitude += (self.peak - self.trough - self.amplitude) * blend;
            } else {
                self.period = self.seconds_since_crossing;
                self.amplitude = self.peak - self.trough;
                self.started = true;
            }
            self.seconds_since_crossing = 0.0;
            self.peak = rpm;
            self.trough = rpm;
        }

        // Checked outside the trigger, not inside its idle arm: a latch that
        // is stuck high because the band grew wider than the swing still has
        // to time out, and that is exactly the state an engine lands in when
        // it stops hunting.
        if self.seconds_since_crossing > IDLE_HUNT_TIMEOUT {
            // Nothing has crossed in long enough that whatever it is, it is
            // not a limit cycle.
            self.period = 0.0;
            self.amplitude = 0.0;
            self.started = false;
            self.latched_high = false;
            self.seconds_since_crossing = 0.0;
            self.peak = rpm;
            self.trough = rpm;
        }
    }

    /// Forgets everything, for a driveline leaving idle.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Rate of the limit cycle, or `0` when the idle has settled [Hz].
    pub fn hunt_hz(&self) -> f64 {
        if self.period > 0.0 {
            1.0 / self.period
        } else {
            0.0
        }
    }
}

/// Complete engine control unit managing fuelling, timing, knock, and limiters.
#[derive(Debug, Clone, PartialEq)]
pub struct EngineControlUnit {
    // --- Fuelling calibration ---
    /// Stoichiometric air-fuel ratio [-].
    pub stoich_afr: f64,
    /// Wide-open-throttle enriched target air-fuel ratio [-].
    pub wot_afr: f64,
    /// Lean cruise target air-fuel ratio [-].
    pub cruise_afr: f64,
    /// Idle target air-fuel ratio [-].
    pub idle_afr: f64,
    /// Transient acceleration enrichment gain [-].
    pub accel_enrichment_gain: f64,
    /// Acceleration enrichment decay time constant [s].
    pub accel_enrichment_decay: f64,
    /// Whether deceleration fuel cut-off is enabled.
    pub dfco_enabled: bool,
    /// Minimum engine speed for DFCO engagement [rev/min].
    pub dfco_rpm_threshold: f64,
    /// Recovery engine speed below which DFCO disengages to maintain idle [rev/min].
    pub dfco_recover_threshold: f64,
    /// Speed the idle spark control is holding [rev/min], or `0` for none.
    pub idle_target_rpm: f64,
    /// Closed-throttle threshold under which pedal is considered lifted [-].
    pub dfco_throttle_threshold: f64,
    /// Current state of DFCO.
    pub dfco_active: bool,
    /// Whether a throttle tip-in event occurred after DFCO.
    pub dfco_tip_in: bool,
    /// Unburnt fuel mass injected during a tip-in transient [kg].
    pub tip_in_fuel_mass: f64,
    /// Current acceleration enrichment offset on AFR [-].
    pub accel_enrichment: f64,
    /// Previous throttle position for derivative calculation [-].
    pub prev_throttle: f64,

    // --- Anti-lag calibration ---
    /// Whether anti-lag is enabled on lift/overrun.
    pub anti_lag: bool,
    /// Minimum engine speed to engage anti-lag [rev/min].
    pub anti_lag_rpm_threshold: f64,
    /// Spark retard angle past TDC applied during anti-lag [deg].
    pub anti_lag_retard: f64,
    /// Target air-fuel ratio during anti-lag overrun fuelling.
    pub anti_lag_afr: f64,

    // --- Ignition calibration ---
    /// Nominal base spark advance [deg BTDC].
    pub base_spark_advance: f64,
    /// Spark advance at idle [deg BTDC].
    pub idle_advance: f64,
    /// Maximum allowable spark advance [deg BTDC].
    pub max_advance: f64,
    /// Spark retard under wide-open-throttle load [deg].
    pub wot_retard: f64,

    // --- Knock closed-loop control ---
    /// Cumulative knock retard angle [deg].
    pub knock_retard: f64,
    /// Each solved cylinder's own retard, where cylinders are solved [deg];
    /// `knock_retard` is then their mean, the timing of the one cylinder that
    /// stands for all.
    pub cylinder_knock_retard: [f64; MAX_CYLINDERS],
    /// Retard step per knock event [deg].
    pub knock_step: f64,
    /// Advance recovery rate [deg/s].
    pub knock_decay: f64,
    /// Maximum knock retard clamp [deg].
    pub max_knock_retard: f64,

    /// Manual spark advance trim from test console [deg BTDC].
    pub spark_trim: f64,
    /// Manual air-fuel ratio trim from test console [-].
    pub afr_trim: f64,

    /// Base Wiebe burn duration [rad].
    pub base_wiebe_duration: f64,

    // --- Limiter calibration ---
    /// Rev limiter speed ceiling [rev/min].
    pub redline: f64,
    /// Intervention pattern mode.
    pub limiter_mode: LimiterMode,
    /// Cut mechanism (fuel vs spark).
    pub limiter_cut_type: LimiterCut,
    /// Speed margin below redline for soft cut engagement [rev/min].
    pub limiter_soft_margin: f64,
    /// Step counter for rotating cylinder stutter.
    pub stutter_counter: usize,
    /// Currently active limiter cut state.
    pub active_cut: LimiterCut,

    // --- Cylinder health ---
    /// Per-cylinder operational health.
    pub cylinder_health: [CylinderHealth; MAX_CYLINDERS],

    // --- Port wall film ---
    /// Fuel on the port walls, as a multiple of one cycle's commanded mass [-].
    pub wall_film: f64,
    /// Fuel reaching the cylinder, as a fraction of what was commanded [-].
    pub fuel_delivery: f64,
    /// Whether the charge this cycle is too lean to light.
    pub misfiring: bool,

    // --- Cranking ---
    /// Whether the engine is being turned by the starter rather than running.
    ///
    /// An engine on its starter is never cut for overrun.
    pub cranking: bool,
    /// Crank travel counted since it last stood still [deg], up to
    /// [`SYNC_DEGREES`].
    pub turned_deg: f64,
    /// Whether the engine is being turned with the fuel deliberately off.
    ///
    /// What a compression test is, and what
    /// [`EngineBlock::prime_ring`](crate::physics::engine_block::EngineBlock::prime_ring)
    /// needs: a cycle of real gas with no combustion anywhere in it. Overrides
    /// the schedule outright rather than going through it.
    pub motoring: bool,
}

impl Default for EngineControlUnit {
    fn default() -> Self {
        Self::new(8_000.0)
    }
}

/// Flame speed multiplier relative to stoichiometric [-].
///
/// Gasoline flame speed peaks slightly rich at equivalence ratio phi ≈ 1.1
/// (AFR ≈ 13.3:1). At lean mixtures (phi < 1.0) or very rich mixtures (phi > 1.3),
/// flame speed falls and burn duration lengthens.
pub fn afr_flame_speed_factor(afr: f64) -> f64 {
    let phi = STOICH_AFR / afr.clamp(8.0, 25.0);
    // Normalized so phi = 1.0 (stoichiometric) gives 1.0, peaks near phi = 1.1
    (1.0 + 0.5 * (phi - 1.0) - 2.5 * (phi - 1.1).powi(2) + 0.025).clamp(0.4, 1.15)
}

impl EngineControlUnit {
    /// Builds an ECU with default calibrations for a given redline.
    pub fn new(redline: f64) -> Self {
        Self {
            stoich_afr: STOICH_AFR,
            wot_afr: 12.5,
            cruise_afr: 15.5,
            idle_afr: 14.7,
            accel_enrichment_gain: 1.5,
            accel_enrichment_decay: 0.15,
            dfco_enabled: true,
            dfco_rpm_threshold: 1_400.0,
            dfco_recover_threshold: 1_200.0,
            idle_target_rpm: 0.0,
            dfco_throttle_threshold: 0.03,
            dfco_active: false,
            dfco_tip_in: false,
            tip_in_fuel_mass: 30e-6,
            accel_enrichment: 0.0,
            prev_throttle: 0.0,

            anti_lag: false,
            anti_lag_rpm_threshold: 2_200.0,
            anti_lag_retard: 30.0,
            anti_lag_afr: 12.0,

            base_spark_advance: 25.0,
            idle_advance: 12.0,
            max_advance: 36.0,
            wot_retard: 6.0,

            knock_retard: 0.0,
            cylinder_knock_retard: [0.0; MAX_CYLINDERS],
            knock_step: 2.0,
            knock_decay: 1.0,
            max_knock_retard: 15.0,

            spark_trim: 0.0,
            afr_trim: 0.0,

            base_wiebe_duration: 1.0471975511965976, // 60 deg

            redline,
            limiter_mode: LimiterMode::HardCut,
            limiter_cut_type: LimiterCut::Spark,
            limiter_soft_margin: 200.0,
            stutter_counter: 0,
            active_cut: LimiterCut::None,

            cylinder_health: [CylinderHealth::healthy(); MAX_CYLINDERS],
            wall_film: 0.0,
            fuel_delivery: 1.0,
            misfiring: false,
            cranking: false,
            // A new ECU is one that is running.
            turned_deg: SYNC_DEGREES,
            motoring: false,
        }
    }

    /// The crank has stood still: its position is to be found again.
    pub fn lose_sync(&mut self) {
        self.turned_deg = 0.0;
    }

    /// Counts the crank's travel over `dt` seconds at `rpm`, and says whether
    /// the ECU knows where the crank is. Once it does, only standing still
    /// makes it forget.
    pub fn update_sync(&mut self, rpm: f64, dt: f64) -> bool {
        if rpm == 0.0 {
            self.lose_sync();
        } else {
            self.turned_deg = (self.turned_deg + 6.0 * rpm.abs() * dt).min(SYNC_DEGREES);
        }
        self.turned_deg >= SYNC_DEGREES
    }

    /// Trims the spark advance by delta degrees, clamped to +/- 15 deg.
    pub fn nudge_spark_trim(&mut self, delta: f64) {
        self.spark_trim = (self.spark_trim + delta).clamp(-15.0, 15.0);
    }

    /// Trims the target AFR by delta, clamped to +/- 3.0.
    pub fn nudge_afr_trim(&mut self, delta: f64) {
        self.afr_trim = (self.afr_trim + delta).clamp(-3.0, 3.0);
    }

    /// Resets live calibration trims to nominal factory values.
    pub fn reset_trims(&mut self) {
        self.spark_trim = 0.0;
        self.afr_trim = 0.0;
        self.cylinder_health = [CylinderHealth::healthy(); MAX_CYLINDERS];
    }

    /// Cycles through the available rev limiter modes.
    pub fn cycle_limiter_mode(&mut self) {
        self.limiter_mode = match self.limiter_mode {
            LimiterMode::HardCut => LimiterMode::SoftCut,
            LimiterMode::SoftCut => LimiterMode::RotatingStutter,
            LimiterMode::RotatingStutter => LimiterMode::HardCut,
        };
    }

    /// Cycles through the available rev limiter cut mechanisms (Spark vs Fuel vs None).
    pub fn cycle_limiter_cut(&mut self) {
        self.limiter_cut_type = match self.limiter_cut_type {
            LimiterCut::Spark => LimiterCut::Fuel,
            LimiterCut::Fuel => LimiterCut::None,
            LimiterCut::None => LimiterCut::Spark,
        };
    }

    /// Builder enabling or disabling anti-lag system.
    pub fn with_anti_lag(mut self, enabled: bool) -> Self {
        self.anti_lag = enabled;
        self
    }

    /// Builder setting the rev limiter mode (HardCut, SoftCut, RotatingStutter).
    pub fn with_limiter_mode(mut self, mode: LimiterMode) -> Self {
        self.limiter_mode = mode;
        self
    }

    /// Builder setting the rev limiter cut type (Spark, Fuel, None).
    pub fn with_limiter_cut_type(mut self, cut_type: LimiterCut) -> Self {
        self.limiter_cut_type = cut_type;
        self
    }

    /// Returns whether anti-lag is currently engaging (enabled, throttle closed, rpm above threshold).
    pub fn is_anti_lag_active(&self, throttle: f64, rpm: f64) -> bool {
        self.anti_lag
            && throttle <= self.dfco_throttle_threshold
            && rpm >= self.anti_lag_rpm_threshold
    }

    /// Tells the ECU the speed the engine is meant to idle at [rev/min].
    ///
    /// Fuel cut is placed above it, with enough hysteresis that the fuel comes
    /// back while there is still speed to catch the engine with.
    pub fn set_idle_target(&mut self, rpm: f64) {
        self.idle_target_rpm = rpm;
        self.dfco_rpm_threshold = rpm * 1.5 + 500.0;
        self.dfco_recover_threshold = rpm * 1.25 + 300.0;
    }

    /// Returns the operational health of cylinder `i`.
    pub fn cylinder_health(&self, cylinder: usize) -> CylinderHealth {
        self.cylinder_health
            .get(cylinder)
            .copied()
            .unwrap_or_else(CylinderHealth::healthy)
    }

    /// Sets the operational health of cylinder `i`.
    pub fn set_cylinder_health(&mut self, cylinder: usize, health: CylinderHealth) {
        if cylinder < MAX_CYLINDERS {
            self.cylinder_health[cylinder] = health;
        }
    }

    /// Cycles cylinder operational health (Healthy -> DeadPlug -> DeadInjector -> Dead -> Healthy).
    pub fn toggle_cylinder_health(&mut self, cylinder: usize) {
        if cylinder < MAX_CYLINDERS {
            let current = self.cylinder_health[cylinder];
            self.cylinder_health[cylinder] = if current.spark_ok && current.fuel_ok {
                CylinderHealth::dead_plug()
            } else if !current.spark_ok && current.fuel_ok {
                CylinderHealth::dead_injector()
            } else if current.spark_ok && !current.fuel_ok {
                CylinderHealth::dead()
            } else {
                CylinderHealth::healthy()
            };
        }
    }

    /// Returns whether cylinder `i` has working spark.
    pub fn is_spark_ok(&self, cylinder: usize) -> bool {
        self.cylinder_health
            .get(cylinder)
            .is_none_or(|h| h.spark_ok)
    }

    /// Returns whether cylinder `i` has working fuel injection.
    pub fn is_fuel_ok(&self, cylinder: usize) -> bool {
        self.cylinder_health.get(cylinder).is_none_or(|h| h.fuel_ok)
    }

    /// Returns the combustion factor `[0.0, 1.0]` for cylinder `i`.
    pub fn cylinder_combustion_factor(&self, cylinder: usize) -> f32 {
        self.cylinder_health
            .get(cylinder)
            .map_or(1.0, |h| h.combustion_factor())
    }

    /// The mixture a cold engine is commanded, given the warm schedule's target.
    ///
    /// Exactly `afr` on a warm engine, by construction rather than by
    /// calibration: at `cold_fraction == 0` the divisor is one.
    pub fn cold_enriched_afr(&self, afr: f64, cold_fraction: f64) -> f64 {
        afr / (1.0 + COLD_ENRICHMENT * cold_fraction.clamp(0.0, 1.0))
    }

    /// Advances the port wall film and returns delivered over commanded fuel [-].
    ///
    /// The standard two-parameter film: a fraction `x` of what the injector
    /// meters lands on the wall instead of going in, and what is already on the
    /// wall evaporates with a time constant `tau`. Both scale with how cold the
    /// port is, so both vanish together on a warm engine — and at
    /// `cold_fraction == 0` this returns `commanded` itself, bit for bit, which
    /// is what keeps every fingerprint measured warm still valid.
    ///
    /// # It is a lag, not a loss
    ///
    /// In the steady state the film gives back exactly what it takes, so what
    /// reaches the cylinder is exactly what was metered however cold the engine
    /// is. Everything this costs is transient — and a start is the largest
    /// transient there is, because the film begins empty and the first cycles'
    /// fuel goes almost entirely onto the wall. That is why a cold engine
    /// cranks lean, stumbles, and catches a second later than the fuel says it
    /// should.
    ///
    /// The statement of that is the arithmetic itself: **what goes into the
    /// cylinder is what was metered, less whatever the wall is taking on this
    /// step**. Fuel is conserved by construction, so the steady state needs no
    /// cancellation to come out at one.
    ///
    /// # Why the film is integrated exactly
    ///
    /// `tau` goes to zero with the block temperature, and an explicit step of a
    /// lag shorter than the step itself does not converge — it oscillates, and
    /// it does so hardest at the temperatures where the film should be doing
    /// nothing at all. The closed form has no such limit and costs one
    /// exponential.
    pub fn update_wall_film(&mut self, commanded: f64, cold_fraction: f64, dt: f64) -> f64 {
        let cold = cold_fraction.clamp(0.0, 1.0);
        let deposited = COLD_WALL_FILM_FRACTION * cold;
        if deposited <= 0.0 {
            // A hot port is a dry port. Nothing is held and nothing is owed.
            self.wall_film = 0.0;
            self.fuel_delivery = commanded;
            return commanded;
        }
        let tau = (COLD_WALL_FILM_TAU * cold).max(1e-6);
        let settled = deposited * commanded * tau;
        let was = self.wall_film;
        self.wall_film = settled + (was - settled) * (-dt / tau).exp();
        let onto_wall = if dt > 0.0 {
            (self.wall_film - was) / dt
        } else {
            0.0
        };
        self.fuel_delivery = (commanded - onto_wall).max(0.0);
        self.fuel_delivery
    }

    /// Calibrated Wiebe duration adjusted for flame speed at the given AFR [rad].
    pub fn wiebe_duration(&self, afr: f64) -> f64 {
        let speed_factor = afr_flame_speed_factor(afr);
        self.base_wiebe_duration / speed_factor
    }

    /// Evaluates the rev limiter intervention for the current speed.
    ///
    /// - `HardCut`: 100% intervention when RPM >= redline.
    /// - `SoftCut`: progressive cut duty cycle in the margin below redline.
    /// - `RotatingStutter`: alternating cylinder cuts producing a rapid stutter pattern.
    pub fn evaluate_limiter(&mut self, rpm: f64) -> LimiterCut {
        self.stutter_counter = self.stutter_counter.wrapping_add(1);
        if self.limiter_cut_type == LimiterCut::None {
            self.active_cut = LimiterCut::None;
            return LimiterCut::None;
        }

        let is_cut = match self.limiter_mode {
            LimiterMode::HardCut => rpm >= self.redline,
            LimiterMode::SoftCut => {
                let margin = self.limiter_soft_margin.max(50.0);
                let threshold = self.redline - margin;
                if rpm < threshold {
                    false
                } else if rpm >= self.redline {
                    true
                } else {
                    let progress = (rpm - threshold) / margin;
                    let slot = self.stutter_counter % 8;
                    let cut_slots = (progress * 8.0).round() as usize;
                    slot < cut_slots
                }
            }
            LimiterMode::RotatingStutter => {
                if rpm >= self.redline {
                    self.stutter_counter.is_multiple_of(2)
                } else {
                    false
                }
            }
        };

        self.active_cut = if is_cut {
            self.limiter_cut_type
        } else {
            LimiterCut::None
        };
        self.active_cut
    }

    /// Evaluates deceleration fuel cut-off (DFCO) and tip-in states.
    ///
    /// When throttle is released (<= 0.03) at speeds above `dfco_rpm_threshold`,
    /// injectors are shut off entirely. As the engine slows below `dfco_recover_threshold`,
    /// or when throttle is reapplied, fuel is restored. Throttle reapplication triggers
    /// a tip-in unburnt fuel spike into the exhaust.
    pub fn update_dfco(&mut self, throttle: f64, rpm: f64) -> bool {
        if !self.dfco_enabled || self.is_anti_lag_active(throttle, rpm) {
            self.dfco_active = false;
            self.dfco_tip_in = false;
            return false;
        }

        if self.dfco_active {
            if throttle > self.dfco_throttle_threshold || rpm < self.dfco_recover_threshold {
                self.dfco_active = false;
                if throttle > self.dfco_throttle_threshold {
                    self.dfco_tip_in = true;
                }
            }
        } else {
            if throttle <= self.dfco_throttle_threshold && rpm > self.dfco_rpm_threshold {
                self.dfco_active = true;
                self.dfco_tip_in = false;
            } else if throttle > self.dfco_throttle_threshold {
                self.dfco_tip_in = false;
            }
        }

        self.dfco_active
    }

    /// Evaluates net spark advance [deg BTDC] against load and speed, including knock retard.
    ///
    /// Advance increases with engine speed to allow time for flame propagation at higher
    /// piston speeds. Light load adds vacuum advance for efficiency, while heavy load
    /// (high cylinder pressure/temperature) retards timing to protect against detonation.
    pub fn schedule_spark_advance(&self, load: f64, rpm: f64) -> f64 {
        self.schedule_spark_advance_with_throttle(load, rpm, self.prev_throttle)
    }

    /// Evaluates net spark advance [deg BTDC] against load, speed and throttle,
    /// deeply retarding past TDC when anti-lag is active.
    pub fn schedule_spark_advance_with_throttle(&self, load: f64, rpm: f64, throttle: f64) -> f64 {
        self.advance_with_retard(load, rpm, throttle, self.knock_retard)
    }

    /// [`Self::schedule_spark_advance_with_throttle`] with `retard` degrees of
    /// knock retard.
    fn advance_with_retard(&self, load: f64, rpm: f64, throttle: f64, retard: f64) -> f64 {
        if self.is_anti_lag_active(throttle, rpm) {
            return -self.anti_lag_retard;
        }

        // At idle the load reading is noise and spark is a control input.
        let idle = self.idle_target_rpm;
        if idle > 0.0
            && !self.cranking
            && throttle <= self.dfco_throttle_threshold
            && rpm < self.dfco_rpm_threshold
        {
            let correction = (IDLE_SPARK_GAIN * (idle - rpm) / idle)
                .clamp(-IDLE_SPARK_AUTHORITY.0, IDLE_SPARK_AUTHORITY.1);
            let total = self.idle_advance + correction - retard + self.spark_trim;
            return total.clamp(-10.0, self.max_advance);
        }

        let rpm_frac = ((rpm - 800.0) / 5_200.0).clamp(0.0, 1.0);
        let speed_advance =
            self.idle_advance + rpm_frac * (self.base_spark_advance - self.idle_advance);

        let load_offset = if load < 0.5 {
            (0.5 - load) / 0.5 * 6.0
        } else if load > 0.7 {
            -((load - 0.7) / 0.3).min(1.0) * self.wot_retard
        } else {
            0.0
        };

        let total = speed_advance + load_offset - retard + self.spark_trim;
        total.clamp(-10.0, self.max_advance)
    }

    /// Evaluates Wiebe spark angle [rad, cycle coords] from load and speed.
    pub fn spark_angle(&self, load: f64, rpm: f64) -> f64 {
        self.spark_angle_with_throttle(load, rpm, self.prev_throttle)
    }

    /// Evaluates Wiebe spark angle [rad, cycle coords] from load, speed, and throttle.
    pub fn spark_angle_with_throttle(&self, load: f64, rpm: f64, throttle: f64) -> f64 {
        let advance = self.schedule_spark_advance_with_throttle(load, rpm, throttle);
        wrap_cycle(deg(360.0 - advance))
    }

    /// The spark angle [rad, cycle coords] of solved cylinder `cylinder`, on
    /// its own knock retard.
    pub fn cylinder_spark_angle(&self, cylinder: usize, load: f64, rpm: f64, throttle: f64) -> f64 {
        let retard = self.cylinder_knock_retard[cylinder];
        wrap_cycle(deg(
            360.0 - self.advance_with_retard(load, rpm, throttle, retard)
        ))
    }

    /// [`Self::update_knock_retard`] for solved cylinders: `knocked_cycles`
    /// has one entry a cylinder, and each cylinder steps and recovers on its
    /// own.
    pub fn update_cylinder_knock_retard(&mut self, knocked_cycles: &[u32], dt: f64) {
        let mut sum = 0.0;
        for (retard, &cycles) in self.cylinder_knock_retard.iter_mut().zip(knocked_cycles) {
            *retard = (*retard - self.knock_decay * dt.max(0.0)).max(0.0);
            let stepped = *retard + f64::from(cycles) * self.knock_step;
            *retard = stepped.min(self.max_knock_retard);
            sum += *retard;
        }
        self.knock_retard = sum / knocked_cycles.len().max(1) as f64;
    }

    /// Updates closed-loop knock retard from the engine cycles that knocked.
    ///
    /// Timing steps back by `knock_step` degrees for each cycle that
    /// autoignited (knock integral >= 1.0), and creeps back towards the base
    /// map at `knock_decay` degrees per second the whole time. `knocked_cycles`
    /// is how many such cycles there were in `dt`; a `bool` does for a caller
    /// that looks once a cycle. Counting cycles and not calls, and recovering
    /// by the second, keeps the loop independent of how often it is called.
    pub fn update_knock_retard(&mut self, knocked_cycles: impl Into<u32>, dt: f64) {
        if dt > 0.0 {
            self.knock_retard = (self.knock_retard - self.knock_decay * dt).max(0.0);
        }
        let cycles: u32 = knocked_cycles.into();
        if cycles > 0 {
            let stepped = self.knock_retard + f64::from(cycles) * self.knock_step;
            self.knock_retard = stepped.min(self.max_knock_retard);
        }
    }

    /// Evaluates target AFR from load and speed, applying WOT enrichment,
    /// lean cruise, and transient acceleration enrichment.
    pub fn schedule_afr(&mut self, load: f64, rpm: f64, throttle: f64, dt: f64) -> f64 {
        if dt > 1e-6 {
            let throttle_rate = (throttle - self.prev_throttle) / dt;
            if throttle_rate > 0.2 {
                self.accel_enrichment = (self.accel_enrichment
                    + self.accel_enrichment_gain * throttle_rate * dt)
                    .min(2.5);
            } else {
                let decay = (-dt / self.accel_enrichment_decay.max(1e-3)).exp();
                self.accel_enrichment *= decay;
            }
        }
        self.prev_throttle = throttle;

        let target = self.target_afr(load, rpm, throttle);
        (target - self.accel_enrichment).clamp(10.0, 20.0)
    }

    /// Base steady-state target AFR against load, speed and throttle.
    pub fn target_afr(&self, load: f64, rpm: f64, throttle: f64) -> f64 {
        // Anti-lag overrun fuelling: rich mixture into the exhaust manifold
        if self.is_anti_lag_active(throttle, rpm) {
            return (self.anti_lag_afr + self.afr_trim).clamp(9.0, 22.0);
        }

        // High load or wide throttle: WOT enrichment for peak power and charge cooling
        let base = if throttle >= 0.70 || load >= 0.85 {
            let t_blend = ((throttle - 0.70) / 0.25).clamp(0.0, 1.0);
            let l_blend = ((load - 0.70) / 0.25).clamp(0.0, 1.0);
            let wot_blend = t_blend.max(l_blend);
            self.stoich_afr + wot_blend * (self.wot_afr - self.stoich_afr)
        } else if throttle < 0.50
            && (1_500.0..=3_800.0).contains(&rpm)
            && (0.25..=0.65).contains(&load)
        {
            let rpm_factor = (1.0 - ((rpm - 2_650.0) / 1_150.0).abs()).clamp(0.0, 1.0);
            let load_factor = (1.0 - ((load - 0.45) / 0.20).abs()).clamp(0.0, 1.0);
            let cruise_blend = rpm_factor * load_factor;
            self.stoich_afr + cruise_blend * (self.cruise_afr - self.stoich_afr)
        } else {
            self.idle_afr
        };

        (base + self.afr_trim).clamp(9.0, 22.0)
    }
}

/// A discrete two-state exhaust valve that brings a second turbocharger
/// online, for a sequential or small-feeds-a-large-one layout — see
/// `docs/TURBO_PLAN.md`'s TB5.
///
/// Hysteresis between `open_above` and `close_below` keeps it from chattering
/// right at the threshold, and the first-order actuator lag (the same shape
/// [`crate::physics::turbine::BoostController::update`] already uses) is what
/// makes the changeover a bounded transient instead of a step: nothing about
/// shaft speed or torque should be discontinuous when this valve moves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SequentialValve {
    /// Rpm above which the valve starts driving open [rev/min].
    pub open_above: f64,
    /// Rpm at or below which the valve starts driving shut [rev/min]. Must
    /// not exceed `open_above`; the gap between them is the hysteresis band.
    pub close_below: f64,
    /// First-order response time of the actuator itself [s].
    pub actuator_lag: f64,
    /// Which side of the hysteresis band the actuator is currently driving
    /// toward.
    target_open: bool,
    /// Current open fraction, `0..=1`.
    fraction: f64,
}

impl SequentialValve {
    /// A valve at rest, fully shut.
    pub fn new(open_above: f64, close_below: f64, actuator_lag: f64) -> Self {
        Self {
            open_above,
            close_below,
            actuator_lag,
            target_open: false,
            fraction: 0.0,
        }
    }

    /// Current open fraction, `0..=1`.
    pub fn fraction(&self) -> f64 {
        self.fraction
    }

    /// Advances the actuator by `dt` toward whichever side of the hysteresis
    /// band `rpm` currently calls for, and returns the new open fraction.
    pub fn update(&mut self, dt: f64, rpm: f64) -> f64 {
        if rpm >= self.open_above {
            self.target_open = true;
        } else if rpm <= self.close_below {
            self.target_open = false;
        }
        let target = if self.target_open { 1.0 } else { 0.0 };
        let alpha = if self.actuator_lag > 1e-6 {
            1.0 - (-dt.max(0.0) / self.actuator_lag).exp()
        } else {
            1.0
        };
        self.fraction += (target - self.fraction) * alpha;
        self.fraction
    }
}

#[cfg(test)]
mod tests;
