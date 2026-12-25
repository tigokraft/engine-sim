//! Open-system thermodynamics: the RK4 solver that actually moves the cylinder
//! state vector forward in time.
//!
//! [`cylinder`](super::cylinder) supplies the geometry and the algebraic
//! pressure closure; this module supplies the derivatives and the integrator
//! that consumes them. The integrated vector is
//!
//! ```text
//! Y = [T, m, x_b, I_knock]^T
//! ```
//!
//! with crank angle carried analytically (`theta(t) = theta_0 + omega t`) rather
//! than integrated, so the phase can never drift away from the shaft.
//!
//! The temperature derivative is the open-system first law for a well-stirred
//! variable-volume control volume:
//!
//! ```text
//! m c_v dT/dt = Q_dot_comb - Q_dot_wall - P dV/dt + sum_j m_dot_j (h_j - u)
//!               - m (du/dx) dx/dt
//! dm/dt       = sum_j m_dot_j
//! dx/dt       = (1 - x_res) dx_wiebe/dt + sum_j m_dot_j (x_j - x) / m
//! ```
//!
//! where `u(T, x)` is the sensible internal energy of the cylinder contents and
//! `h_j` the sensible enthalpy of stream `j` evaluated at *its own* upstream
//! state, both from the one [`GasMixture`](super::gas_mixture::GasMixture), and
//! `x_res` the residual burnt fraction trapped at intake valve close. Writing
//! the flux term as `m_dot_j (h_j - u)` rather than `m_dot_j h_j` folds the
//! `u dm/dt` bookkeeping in, which is what keeps a pure blowdown (no heat, no
//! work) isentropic to round-off.
//!
//! Everything is SI: metres, kilograms, seconds, Kelvin, Pascals, radians.

use std::borrow::Cow;
use std::f64::consts::PI;

use crate::environment::Environment;
use crate::physics::cylinder::{
    deg, wrap_cycle, CylinderGeometry, CylinderState, GasProperties, CYCLE_ANGLE,
};
use crate::physics::gas_engine::cylinder::rings::PistonRings;
use crate::physics::gas_mixture::{heat_fraction, Fuel, GasMixture, DIESEL, GASOLINE};

/// Lower heating value of pump gasoline [J/kg].
pub const GASOLINE_LHV: f64 = 44.0e6;
/// Stoichiometric air/fuel mass ratio for gasoline [-].
pub const STOICH_AFR: f64 = 14.7;

/// Lower heating value of automotive diesel [J/kg].
///
/// Slightly below gasoline's per kilogram and well above it per litre, which is
/// most of why a diesel car goes further on a tank.
pub const DIESEL_LHV: f64 = 42.6e6;
/// Standard atmosphere, used to non-dimensionalise the knock correlation [Pa].
pub const ATMOSPHERE: f64 = 101_325.0;

/// Smallest mass we will divide by, so an emptied cylinder cannot produce an
/// infinite `dT/dt` [kg].
const MASS_FLOOR: f64 = 1e-9;

// ---------------------------------------------------------------------------
// Combustion: Wiebe heat release
// ---------------------------------------------------------------------------

/// Residual mass fraction at which a spark flame will not propagate [-].
///
/// Trapped exhaust gas dilutes the fresh charge without contributing to the
/// burn, and a homogeneous-charge spark flame gives up somewhere around a
/// third of the trapped mass being inert. Production engines schedule external
/// EGR to stay under roughly 0.25 for exactly this reason; a big-overlap cam
/// at idle, with no plenum pressure to stop the exhaust coming back through
/// the overlap, walks straight up to it. See [`WiebeProfile::diluted`].
pub const DILUTION_LIMIT: f64 = 0.35;

/// Normalised flame speed floor at and past [`DILUTION_LIMIT`] [-].
///
/// A flame speed of exactly zero is a burn of infinite duration and zero
/// completeness, which is a divide by zero rather than a misfire. This is what
/// a misfire is instead: a burn twenty times too slow that consumes five per
/// cent of the charge, which leaves the cycle with no useful work and a
/// cylinder full of fuel — the correct outcome, and a finite one.
pub const MISFIRE_FLAME_SPEED: f64 = 0.05;

/// Ramp fraction at which a lobe is exactly a raised cosine [-].
///
/// Half the event on each flank leaves no dwell between them, which is the
/// single raised cosine [`ValveEvent::lift`] was before it had flanks. It is
/// the default and the gentle end of the range: a stock hydraulic cam.
pub const RAISED_COSINE_RAMP: f64 = 0.5;

/// Steepest flank a valvetrain survives, as a fraction of the event [-].
///
/// A seventh of the duration on each flank is a little over three times the
/// raised cosine's peak velocity, which is about where a solid roller on a
/// serious spring sits. Past it the lifter leaves the lobe on the nose rather
/// than at the float speed and the cam is a component, not a profile.
///
/// This is a valvetrain limit, not a limit of the ramp shape itself: it is
/// enforced by [`ValveEvent::with_ramp_fraction`], the setter a poppet cam is
/// built through, not by [`ValveEvent::lift`]. A rotary port has no spring and
/// no lifter to survive, so [`ValveEvent::with_port_ramp_fraction`] is allowed
/// past it, down to [`PERIPHERAL_PORT_RAMP`].
pub const FASTEST_RAMP: f64 = 0.15;

/// Steepest flank a housing port's edge can present, as a fraction of the
/// event [-].
///
/// An apex seal crossing a peripheral port has no mass to accelerate against a
/// spring — it is a hard edge sweeping past a hole — so it is not bound by
/// [`FASTEST_RAMP`], which is a valvetrain survival limit. A fortieth of the
/// event is a few crank degrees out of a typical port duration, which is
/// "near-instantaneous" without being a literal discontinuity: the flank is
/// still the same C1-continuous raised-cosine shape, just compressed hard
/// against its own edge.
pub const PERIPHERAL_PORT_RAMP: f64 = 0.025;

/// Single-zone Wiebe burn profile.
///
/// ```text
/// x_b(theta) = 1 - exp[-a * ((theta - theta_0) / delta_theta)^(n + 1)]
/// ```
///
/// `a` sets how much of the charge is consumed by the end of the nominal
/// duration (`a = 5` leaves 0.7 % unburned, the usual convention) and `n` sets
/// the skew of the rate curve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WiebeProfile {
    /// Start of heat release (spark, plus flame development delay) [rad, cycle coords].
    pub spark_angle: f64,
    /// Nominal burn duration `delta_theta` [rad].
    pub duration: f64,
    /// Wiebe efficiency parameter `a` [-].
    pub efficiency_parameter: f64,
    /// Wiebe form factor `n` [-].
    pub form_factor: f64,
    /// Fraction of the fuel's chemical energy that actually shows up as heat [-].
    pub combustion_efficiency: f64,
}

impl Default for WiebeProfile {
    /// 20 degrees BTDC spark, 60 degree burn, `a = 5`, `n = 2`.
    ///
    /// Compression TDC sits at 360 degrees in cycle coordinates, so 20 BTDC is
    /// 340 degrees.
    fn default() -> Self {
        Self::new(deg(340.0), deg(60.0), 5.0, 2.0, 0.97)
    }
}

impl WiebeProfile {
    /// Builds a profile, clamping the shape parameters into the range where the
    /// exponent and its derivative are both finite and monotone.
    pub fn new(
        spark_angle: f64,
        duration: f64,
        efficiency_parameter: f64,
        form_factor: f64,
        combustion_efficiency: f64,
    ) -> Self {
        Self {
            spark_angle: wrap_cycle(spark_angle),
            // A burn shorter than a tenth of a degree is a delta function the
            // integrator cannot resolve at any usable substep.
            duration: duration.clamp(deg(0.1), CYCLE_ANGLE),
            efficiency_parameter: efficiency_parameter.clamp(0.1, 20.0),
            // n < 0 puts a singularity at theta_0; n > 6 is numerically inert.
            form_factor: form_factor.clamp(0.0, 6.0),
            combustion_efficiency: combustion_efficiency.clamp(0.0, 1.0),
        }
    }

    /// Angle since spark, wrapped into `[0, 720)` [rad].
    ///
    /// Beyond `duration` the burn is over; the caller decides what that means.
    fn phase(&self, theta: f64) -> f64 {
        wrap_cycle(theta - self.spark_angle)
    }

    /// True while heat release is actively happening.
    pub fn is_burning(&self, theta: f64) -> bool {
        self.phase(theta) < self.duration
    }

    /// Analytic burned mass fraction `x_b(theta)` [-].
    ///
    /// Only meaningful from spark to the end of the burn: the solver integrates
    /// `dx_b/dtheta` into the state vector instead of sampling this, because the
    /// state also has to survive dilution by fresh charge and the reset at IVC.
    /// Outside the burn window this reports a fully burned charge.
    pub fn burned_fraction(&self, theta: f64) -> f64 {
        let phase = self.phase(theta);
        if phase >= self.duration {
            return 1.0;
        }
        let tau = phase / self.duration;
        1.0 - (-self.efficiency_parameter * tau.powf(self.form_factor + 1.0)).exp()
    }

    /// The profile a charge diluted by `residual_fraction` of burned gas
    /// actually burns to.
    ///
    /// Residual exhaust gas trapped with the fresh charge is inert: it absorbs
    /// heat without releasing any, so it drops the flame temperature and with
    /// it the laminar flame speed. Taking that fall as linear in residual
    /// fraction, towards zero at [`DILUTION_LIMIT`], gives a single normalised
    /// flame speed `f` that both of the Wiebe's shape parameters hang off:
    ///
    /// ```text
    /// f          = 1 - x_res / DILUTION_LIMIT
    /// dtheta_eff = dtheta / sqrt(f)     a slower flame takes longer
    /// a_eff      = a * f                and quenches before it finishes
    /// ```
    ///
    /// The two exponents are different because the two effects are. What sets
    /// the *duration* is the turbulent burning velocity, and Damkoehler's
    /// scaling makes that go as `sqrt(S_L u')` — the turbulence the piston
    /// stirred up does not care what is in the charge, so halving the laminar
    /// flame speed lengthens the burn by only the square root of two. What
    /// sets the *completeness* is the laminar flame alone, in the crevices and
    /// the cold boundary layer where turbulence has died away and only `S_L`
    /// decides whether the flame gets there before it is quenched.
    ///
    /// The second line is the one this stage exists for. `a` is by definition
    /// how much of the charge is consumed by the end of the burn — `x_b(1) =
    /// 1 - exp(-a)` — so lowering it is *partial burn*, not merely slow burn:
    /// the cycle ends with `exp(-a_eff)` of its fuel never lit, and that fuel
    /// leaves through the exhaust valve. It is the same quantity the backfire
    /// voice keys off, which is why an engine lopey enough to partial-burn
    /// crackles at idle without anything being told to make it crackle.
    ///
    /// Exactly the identity at zero residual, so a cylinder that scavenged
    /// cleanly burns precisely as it did before this existed.
    pub fn diluted(&self, residual_fraction: f64) -> Self {
        let saturation = (residual_fraction.max(0.0) / DILUTION_LIMIT).min(1.0);
        let flame_speed = (1.0 - saturation * saturation).clamp(MISFIRE_FLAME_SPEED, 1.0);
        Self {
            duration: (self.duration / flame_speed.sqrt()).min(CYCLE_ANGLE),
            efficiency_parameter: self.efficiency_parameter * flame_speed,
            ..*self
        }
    }

    /// Fraction burned between `from` and `from + dtheta` [-], from the
    /// analytic profile. The step must not run across the end of the burn.
    fn increment(&self, from: f64, dtheta: f64) -> f64 {
        // Placed by its midpoint, so a step starting or ending on a corner
        // does not depend on which side rounding puts that corner.
        let middle = self.phase(from + 0.5 * dtheta);
        if middle >= self.duration {
            return 0.0;
        }
        let released = |phase: f64| {
            let tau = (phase / self.duration).clamp(0.0, 1.0);
            -(-self.efficiency_parameter * tau.powf(self.form_factor + 1.0)).exp()
        };
        released(middle + 0.5 * dtheta) - released(middle - 0.5 * dtheta)
    }

    /// Burn rate with respect to crank angle [1/rad].
    ///
    /// ```text
    /// dx_b/dtheta = a (n+1) / dtheta * tau^n * exp(-a tau^(n+1)),  tau = (theta - theta_0)/dtheta
    /// ```
    pub fn dburned_dtheta(&self, theta: f64) -> f64 {
        let phase = self.phase(theta);
        if phase >= self.duration {
            return 0.0;
        }
        let tau = phase / self.duration;
        let a = self.efficiency_parameter;
        let np1 = self.form_factor + 1.0;
        a * np1 / self.duration * tau.powf(self.form_factor) * (-a * tau.powf(np1)).exp()
    }
}

// ---------------------------------------------------------------------------
// Knock: Livengood-Wu autoignition integral
// ---------------------------------------------------------------------------

/// Fraction of the fresh charge burnt at which no end gas is left to
/// autoignite [-].
///
/// A modelling convention, not a measured limit, and not checked against a
/// published source: 0.95 is taken as the end of the burn. It has to be below
/// one, because a Wiebe curve approaches complete combustion and never gets
/// there, and the integral would otherwise run on to exhaust valve opening.
const END_GAS_SPENT: f64 = 0.95;

/// Livengood-Wu autoignition accumulator.
///
/// ```text
/// I_knock = integral( dt / tau(P, T_end) )
/// ```
///
/// The charge is taken to autoignite when `I_knock` reaches 1. The ignition
/// delay `tau` comes from the Douaud-Eyzat fit for gasoline,
///
/// ```text
/// tau = 17.68 ms * (ON/100)^3.402 * (P/1 atm)^-1.7 * exp(3800 K / T_end)
/// ```
///
/// evaluated on the *unburned* end gas, not the bulk mixture: the end gas is
/// the pocket that actually detonates, and it is several hundred Kelvin cooler
/// than the mass-averaged temperature once the flame is running.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KnockModel {
    /// Research octane number of the fuel [-].
    pub octane_number: f64,
    /// Pre-exponential time constant [s].
    pub time_constant: f64,
    /// Octane exponent [-].
    pub octane_exponent: f64,
    /// Pressure exponent (negative: pressure shortens the delay) [-].
    pub pressure_exponent: f64,
    /// Reduced activation temperature `E_a / R_u` [K].
    pub activation_temperature: f64,
}

impl Default for KnockModel {
    /// 95 RON pump fuel with the published Douaud-Eyzat coefficients.
    fn default() -> Self {
        Self {
            octane_number: 95.0,
            time_constant: 17.68e-3,
            octane_exponent: 3.402,
            pressure_exponent: -1.7,
            activation_temperature: 3800.0,
        }
    }
}

impl KnockModel {
    /// Ignition delay of the end gas at a given pressure and temperature [s].
    pub fn ignition_delay(&self, pressure: f64, end_gas_temperature: f64) -> f64 {
        let p_atm = (pressure / ATMOSPHERE).max(1e-3);
        let t = end_gas_temperature.clamp(200.0, 4000.0);
        let tau = self.time_constant
            * (self.octane_number / 100.0).powf(self.octane_exponent)
            * p_atm.powf(self.pressure_exponent)
            * (self.activation_temperature / t).exp();
        // Below ~600 K the exponential overflows into absurd delays; cap both
        // ends so `1/tau` stays a finite, well-scaled derivative.
        tau.clamp(1e-6, 1e9)
    }

    /// Rate of the Livengood-Wu integral, `dI/dt = 1 / tau` [1/s].
    pub fn dknock_dt(&self, pressure: f64, end_gas_temperature: f64) -> f64 {
        1.0 / self.ignition_delay(pressure, end_gas_temperature)
    }
}

// ---------------------------------------------------------------------------
// Compression ignition: the Arrhenius delay of a diesel spray
// ---------------------------------------------------------------------------

/// Arrhenius ignition delay of diesel fuel sprayed into hot compressed air.
///
/// ```text
/// tau = A * ((CN_ref - CN_0) / (CN - CN_0))^b * (P / 1 bar)^-n * exp(T_a / T)
/// ```
///
/// The same law as [`KnockModel`], and deliberately so: autoignition is one
/// chemical process, and whether it is a catastrophe or the entire operating
/// principle depends only on which engine it happens in. A petrol engine is
/// built so the Livengood-Wu integral never reaches one before the flame gets
/// there; a diesel is built so it always does, a few crank degrees after the
/// injector opens. Both are `tau = A P^-n exp(E_a / R T)` with a fuel-quality
/// prefactor in front, and the only real difference is the direction the rating
/// pulls: octane resists ignition, cetane promotes it.
///
/// The coefficients are Wolfer's, which is the fit every diesel delay
/// correlation since is measured against, with the cetane term from
/// Hardenberg and Hase normalised to [`REFERENCE_CETANE`] so that the
/// pre-exponential stays Wolfer's own number.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IgnitionDelay {
    /// Cetane number of the fuel [-].
    pub cetane_number: f64,
    /// Pre-exponential time constant [s].
    pub time_constant: f64,
    /// Cetane exponent (positive: more cetane shortens the delay) [-].
    pub cetane_exponent: f64,
    /// Pressure exponent (negative: pressure shortens the delay) [-].
    pub pressure_exponent: f64,
    /// Reduced activation temperature `E_a / R_u` [K].
    pub activation_temperature: f64,
}

/// Cetane number the pre-exponential is quoted at [-].
///
/// Pump diesel in Europe is 51 minimum and in North America 40 to 45; fifty is
/// the middle of that and the number the reference delay belongs to.
pub const REFERENCE_CETANE: f64 = 50.0;

/// Cetane number at which Hardenberg and Hase's delay term goes singular [-].
///
/// Their fit divides by `CN - 17.2`, which says that a fuel below roughly
/// cetane 17 will not compression-ignite at all. It is a real edge of the
/// correlation rather than a numerical one, and it is why the cetane number is
/// clamped above it rather than floored at zero.
pub const CETANE_FLOOR: f64 = 17.2;

/// One bar, the unit Wolfer's pressure term is quoted in [Pa].
pub const BAR: f64 = 1.0e5;

impl Default for IgnitionDelay {
    /// Cetane 50 pump diesel on Wolfer's coefficients.
    fn default() -> Self {
        Self {
            cetane_number: REFERENCE_CETANE,
            time_constant: 0.44e-3,
            cetane_exponent: 0.63,
            pressure_exponent: -1.19,
            activation_temperature: 4_650.0,
        }
    }
}

impl IgnitionDelay {
    /// Ignition delay of the spray at a given charge pressure and temperature [s].
    pub fn delay(&self, pressure: f64, temperature: f64) -> f64 {
        let p_bar = (pressure / BAR).max(1e-3);
        let t = temperature.clamp(200.0, 4000.0);
        let cn = self.cetane_number.max(CETANE_FLOOR + 1.0);
        let cetane =
            ((REFERENCE_CETANE - CETANE_FLOOR) / (cn - CETANE_FLOOR)).powf(self.cetane_exponent);
        let tau = self.time_constant
            * cetane
            * p_bar.powf(self.pressure_exponent)
            * (self.activation_temperature / t).exp();
        // The same guard `KnockModel` needs and for the same reason: below
        // ~500 K the exponential runs away, and `1/tau` has to stay a finite,
        // well-scaled rate at both ends.
        tau.clamp(1e-6, 1e9)
    }

    /// Rate of the Livengood-Wu integral, `dI/dt = 1 / tau` [1/s].
    pub fn rate(&self, pressure: f64, temperature: f64) -> f64 {
        1.0 / self.delay(pressure, temperature)
    }
}

/// Where and how hard this cycle's charge lit itself.
///
/// Solved once per cycle, at the latch, because none of it is a function of the
/// integrated state: the charge is pure air on a known isentrope from intake
/// valve close until the moment it ignites, so where that moment falls is
/// decided entirely by what was trapped. See
/// [`DieselCombustion::autoignition`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Autoignition {
    /// Crank angle at which the Livengood-Wu integral reached one [rad, cycle coords].
    pub angle: f64,
    /// Ignition delay measured from the start of injection [s].
    pub delay: f64,
    /// Fraction of the charge injected before ignition, and so burned premixed [-].
    pub premixed_fraction: f64,
}

/// Crank-angle step the autoignition march takes [rad].
///
/// A quarter of a degree. The integrand is `1/tau` on a charge whose
/// temperature is climbing through the steepest part of the compression, so it
/// varies by a factor of ten over the last ten degrees before top dead centre;
/// a quarter degree resolves that to well under a tenth of a degree of ignition
/// angle, which is finer than the burn it decides.
const AUTOIGNITION_STEP: f64 = PI / 720.0;

/// How far past the start of injection the march looks before giving up [rad].
///
/// Sixty degrees. A charge that has not lit by then is on the expansion stroke
/// with a falling temperature and is not going to: the cycle misfires, which is
/// what a diesel cranking on a winter morning actually does.
const AUTOIGNITION_WINDOW: f64 = PI / 3.0;

/// Two-stage Wiebe heat release for a compression-ignition engine.
///
/// ```text
/// x_b(theta) = f * wiebe(theta - theta_ign; delta_p, n_p)
///            + (1 - f) * wiebe(theta - theta_ign; delta_d, n_d)
/// ```
///
/// Two burns, not one, because a diesel really does burn twice. Fuel sprayed
/// into air that is not yet hot enough to light it just sits there evaporating
/// and mixing; when the air finally does reach the temperature, everything that
/// arrived in the meantime goes off at once, in a *premixed* spike a few crank
/// degrees wide. Only after that does the engine settle into the burn it is
/// named for — *diffusion*, where the rate is set by how fast the spray can
/// find oxygen, and which runs on for most of the expansion stroke.
///
/// The split `f` between them is not a parameter. It is the fraction of the
/// charge the injector managed to deliver before ignition, so it falls straight
/// out of the delay:
///
/// ```text
/// f = (theta_ign - theta_inj) / delta_inj
/// ```
///
/// which is why a cold diesel clatters and a hot one does not. A long delay
/// piles up fuel; the pile goes off in one piece; `dP/dtheta` goes through the
/// roof and the block is hit with it. Nothing about that is voiced. It is the
/// arithmetic above and [`crate::audio::structure`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DieselCombustion {
    /// Crank angle at which the injector opens [rad, cycle coords].
    pub injection_angle: f64,
    /// Crank angle over which the injector delivers the charge [rad].
    pub injection_duration: f64,
    /// Nominal duration of the premixed spike [rad].
    pub premixed_duration: f64,
    /// Nominal duration of the diffusion burn [rad].
    pub diffusion_duration: f64,
    /// Wiebe form factor of the premixed spike [-].
    pub premixed_form_factor: f64,
    /// Wiebe form factor of the diffusion burn [-].
    pub diffusion_form_factor: f64,
    /// Wiebe efficiency parameter `a`, shared by both stages [-].
    pub efficiency_parameter: f64,
    /// Fraction of the fuel's chemical energy that shows up as heat [-].
    pub combustion_efficiency: f64,
    /// The Arrhenius delay correlation the ignition angle is solved from.
    pub delay: IgnitionDelay,
}

impl Default for DieselCombustion {
    /// A direct-injection passenger diesel: injection 8 degrees before top dead
    /// centre over 25 degrees, a 9-degree premixed spike and a 65-degree
    /// diffusion tail.
    fn default() -> Self {
        Self {
            injection_angle: deg(352.0),
            injection_duration: deg(25.0),
            premixed_duration: deg(9.0),
            diffusion_duration: deg(65.0),
            // Below one the Wiebe rate peaks almost at its own start, which is
            // what a premixed spike is: everything already mixed, lighting at
            // once. Above one it has to build, which is what diffusion is.
            premixed_form_factor: 0.6,
            diffusion_form_factor: 1.2,
            efficiency_parameter: 5.0,
            // A diesel runs lean and sooty: less of the fuel finds oxygen in
            // time than in a homogeneous petrol charge.
            combustion_efficiency: 0.95,
            delay: IgnitionDelay::default(),
        }
    }
}

impl DieselCombustion {
    /// Solves the ignition point for a charge trapped as `latch` describes.
    ///
    /// Marches the Livengood-Wu integral forward from the start of injection
    /// along the motored compression isentrope — which is what the charge
    /// genuinely rides, since nothing has burned yet — and stops where it
    /// reaches one:
    ///
    /// ```text
    /// I = integral_{theta_inj}^{theta_ign} dtheta / (omega tau(P_mot, T_mot)) = 1
    /// ```
    ///
    /// Returns `None` when the integral never gets there inside
    /// [`AUTOIGNITION_WINDOW`]: the charge was too cold to light and the cycle
    /// misfires.
    ///
    /// `omega` is in the integrand, not decoration — the delay is a *time*, and
    /// the faster the crank turns the more degrees of it go by. That is the
    /// whole reason a diesel's ignition retards with speed without anyone
    /// scheduling it.
    pub fn autoignition(
        &self,
        latch: &CycleLatch,
        geometry: &CylinderGeometry,
        omega: f64,
    ) -> Option<Autoignition> {
        let omega = omega.abs().max(1e-3);
        let mut integral = 0.0;
        let mut travelled = 0.0;
        while travelled < AUTOIGNITION_WINDOW {
            // Midpoint of the step: second order, and it keeps the first
            // sample off the injection angle itself where nothing has mixed.
            let theta = self.injection_angle + travelled + 0.5 * AUTOIGNITION_STEP;
            let pressure = latch.motored_pressure(geometry.safe_volume(theta));
            let temperature = latch.end_gas_temperature(pressure);
            integral += AUTOIGNITION_STEP / omega * self.delay.rate(pressure, temperature);
            travelled += AUTOIGNITION_STEP;
            if integral >= 1.0 {
                return Some(Autoignition {
                    angle: wrap_cycle(self.injection_angle + travelled),
                    delay: travelled / omega,
                    premixed_fraction: self.premixed_fraction(travelled),
                });
            }
        }
        None
    }

    /// Fraction of the charge delivered during a delay of `travelled` radians [-].
    ///
    /// Floored rather than allowed to reach zero because an injector that has
    /// only just cracked open still has a spray cone in the chamber, and capped
    /// short of one because the tail of the delivery is still arriving into a
    /// fire however long the delay was.
    pub fn premixed_fraction(&self, travelled: f64) -> f64 {
        (travelled / self.injection_duration.max(1e-6)).clamp(0.02, 0.9)
    }

    /// True while either stage is still releasing heat.
    pub fn is_burning(&self, theta: f64, ignition: &Autoignition) -> bool {
        wrap_cycle(theta - ignition.angle) < self.premixed_duration.max(self.diffusion_duration)
    }

    /// Burned mass fraction of the two stages summed [-].
    pub fn burned_fraction(&self, theta: f64, ignition: &Autoignition) -> f64 {
        let phase = wrap_cycle(theta - ignition.angle);
        let f = ignition.premixed_fraction;
        f * self.stage_fraction(phase, self.premixed_duration, self.premixed_form_factor)
            + (1.0 - f)
                * self.stage_fraction(phase, self.diffusion_duration, self.diffusion_form_factor)
    }

    /// Burn rate of the two stages summed [1/rad].
    pub fn dburned_dtheta(&self, theta: f64, ignition: &Autoignition) -> f64 {
        let phase = wrap_cycle(theta - ignition.angle);
        let f = ignition.premixed_fraction;
        f * self.stage_rate(phase, self.premixed_duration, self.premixed_form_factor)
            + (1.0 - f)
                * self.stage_rate(phase, self.diffusion_duration, self.diffusion_form_factor)
    }

    /// One stage's Wiebe fraction at a phase past ignition [-].
    fn stage_fraction(&self, phase: f64, duration: f64, form_factor: f64) -> f64 {
        if phase >= duration {
            return 1.0;
        }
        let tau = (phase / duration.max(1e-9)).max(0.0);
        1.0 - (-self.efficiency_parameter * tau.powf(form_factor + 1.0)).exp()
    }

    /// One stage's Wiebe rate at a phase past ignition [1/rad].
    fn stage_rate(&self, phase: f64, duration: f64, form_factor: f64) -> f64 {
        if phase >= duration || phase < 0.0 {
            return 0.0;
        }
        let duration = duration.max(1e-9);
        let tau = phase / duration;
        let a = self.efficiency_parameter;
        let np1 = form_factor + 1.0;
        a * np1 / duration * tau.powf(form_factor) * (-a * tau.powf(np1)).exp()
    }
}

/// What lights the charge, and therefore what shape the heat release has.
///
/// The two topologies are not a parameter of one model. A spark engine's burn
/// starts when the coil fires, at an angle the ECU chooses, and proceeds as one
/// flame front through a charge that was mixed long before; a compression
/// engine's starts when the air gets hot enough, at an angle nobody chooses,
/// and proceeds in two stages because the fuel arrives in the middle of it.
/// Every consumer of a heat release has to know which it is holding, which is
/// what an enum is for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HeatRelease {
    /// Spark ignition: one Wiebe from the spark.
    Spark(WiebeProfile),
    /// Compression ignition: two Wiebes from a solved autoignition point.
    Compression(DieselCombustion),
    /// Two-plug spark ignition: a leading and a trailing Wiebe, each from its
    /// own plug.
    TwoPlug(TwoPlugCombustion),
}

impl Default for HeatRelease {
    fn default() -> Self {
        Self::Spark(WiebeProfile::default())
    }
}

impl HeatRelease {
    /// The Wiebes this cycle burns through, each with its share of the charge.
    ///
    /// Their weighted rates sum to [`Self::dburned_dtheta`]; the integrator
    /// needs them apart to find where each one starts and ends.
    fn burn_stages(&self, latch: &CycleLatch) -> [Option<(f64, WiebeProfile)>; 2] {
        match self {
            Self::Spark(wiebe) => [Some((1.0, wiebe.diluted(latch.dilution))), None],
            Self::TwoPlug(two_plug) => [
                Some((
                    1.0 - two_plug.trailing_share,
                    two_plug.leading.diluted(latch.dilution),
                )),
                Some((
                    two_plug.trailing_share,
                    two_plug.trailing.diluted(latch.dilution),
                )),
            ],
            Self::Compression(diesel) => match &latch.autoignition {
                Some(ignition) => {
                    let stage = |duration: f64, form_factor: f64| WiebeProfile {
                        spark_angle: ignition.angle,
                        duration: duration.max(1e-9),
                        efficiency_parameter: diesel.efficiency_parameter,
                        form_factor,
                        combustion_efficiency: diesel.combustion_efficiency,
                    };
                    let f = ignition.premixed_fraction;
                    [
                        Some((
                            f,
                            stage(diesel.premixed_duration, diesel.premixed_form_factor),
                        )),
                        Some((
                            1.0 - f,
                            stage(diesel.diffusion_duration, diesel.diffusion_form_factor),
                        )),
                    ]
                }
                None => [None, None],
            },
        }
    }

    /// Burn rate with respect to crank angle [1/rad].
    ///
    /// A compression-ignition cycle whose charge never autoignited releases no
    /// heat at all: that is a misfire, and it is the honest answer rather than
    /// a fallback.
    pub fn dburned_dtheta(&self, theta: f64, latch: &CycleLatch) -> f64 {
        match self {
            // A spark flame has to cross a chamber, so what is in the way of
            // it matters; a diesel's heat release is rate-limited by
            // injection and mixing instead, and it is unthrottled, so it
            // never sees the residual fraction a throttled idle does. Only
            // the spark engines are diluted here, and that is why.
            Self::Spark(wiebe) => wiebe.diluted(latch.dilution).dburned_dtheta(theta),
            Self::TwoPlug(two_plug) => two_plug.dburned_dtheta(theta, latch.dilution),
            Self::Compression(diesel) => match &latch.autoignition {
                Some(ignition) => diesel.dburned_dtheta(theta, ignition),
                None => 0.0,
            },
        }
    }

    /// True while heat release is actively happening.
    pub fn is_burning(&self, theta: f64, latch: &CycleLatch) -> bool {
        match self {
            Self::Spark(wiebe) => wiebe.diluted(latch.dilution).is_burning(theta),
            Self::TwoPlug(two_plug) => two_plug.is_burning(theta, latch.dilution),
            Self::Compression(diesel) => match &latch.autoignition {
                Some(ignition) => diesel.is_burning(theta, ignition),
                None => false,
            },
        }
    }

    /// Fraction of the fuel's chemical energy that shows up as heat [-].
    pub fn combustion_efficiency(&self) -> f64 {
        match self {
            Self::Spark(wiebe) => wiebe.combustion_efficiency,
            Self::TwoPlug(two_plug) => two_plug.combustion_efficiency(),
            Self::Compression(diesel) => diesel.combustion_efficiency,
        }
    }

    /// Where heat release is commanded from: the spark, or the injector opening
    /// [rad, cycle coords].
    ///
    /// Not where it starts on a diesel — that is
    /// [`Autoignition::angle`], and it is solved rather than commanded. On a
    /// two-plug engine this is the leading plug; the trailing plug follows it
    /// at [`TwoPlugCombustion::trailing_delay`].
    pub fn commanded_angle(&self) -> f64 {
        match self {
            Self::Spark(wiebe) => wiebe.spark_angle,
            Self::TwoPlug(two_plug) => two_plug.leading.spark_angle,
            Self::Compression(diesel) => diesel.injection_angle,
        }
    }

    /// Nominal angular extent of the burn [rad].
    pub fn duration(&self) -> f64 {
        match self {
            Self::Spark(wiebe) => wiebe.duration,
            Self::TwoPlug(two_plug) => two_plug.leading.duration,
            Self::Compression(diesel) => diesel.diffusion_duration,
        }
    }

    /// Whether a coil can cut this engine's ignition.
    ///
    /// True for both spark topologies and false for compression ignition,
    /// which has no coil for anything to cut — the only way to stop a diesel
    /// firing is to stop fuelling it. See [`HeatRelease::set_spark_timing`]
    /// for the ECU write path this mirrors.
    pub fn is_spark_ignited(&self) -> bool {
        match self {
            Self::Spark(_) | Self::TwoPlug(_) => true,
            Self::Compression(_) => false,
        }
    }

    /// Retimes the spark for the ECU, on either spark topology; a no-op on
    /// compression ignition.
    ///
    /// On a two-plug engine the trailing plug follows the leading plug at
    /// its own fixed delay, and its duration is scaled by the same ratio the
    /// leading plug's just moved by, so retiming preserves the split between
    /// the two plugs rather than collapsing them onto one duration.
    pub fn set_spark_timing(&mut self, angle: f64, duration: f64) {
        match self {
            Self::Spark(wiebe) => {
                wiebe.spark_angle = angle;
                wiebe.duration = duration;
            }
            Self::TwoPlug(two_plug) => two_plug.set_spark_timing(angle, duration),
            Self::Compression(_) => {}
        }
    }

    /// The spark profile, on an engine that has exactly one spark plug.
    pub fn spark(&self) -> Option<&WiebeProfile> {
        match self {
            Self::Spark(wiebe) => Some(wiebe),
            Self::TwoPlug(_) | Self::Compression(_) => None,
        }
    }

    /// The spark profile for the ECU to retime, on an engine that has
    /// exactly one spark plug. A two-plug engine has two profiles to move
    /// together, which is what [`HeatRelease::set_spark_timing`] is for.
    pub fn spark_mut(&mut self) -> Option<&mut WiebeProfile> {
        match self {
            Self::Spark(wiebe) => Some(wiebe),
            Self::TwoPlug(_) | Self::Compression(_) => None,
        }
    }

    /// The two-plug profile, on an engine that has a leading and a trailing plug.
    pub fn two_plug(&self) -> Option<&TwoPlugCombustion> {
        match self {
            Self::TwoPlug(two_plug) => Some(two_plug),
            Self::Spark(_) | Self::Compression(_) => None,
        }
    }

    /// The compression-ignition profile, on an engine that has no spark plug.
    pub fn compression(&self) -> Option<&DieselCombustion> {
        match self {
            Self::Spark(_) | Self::TwoPlug(_) => None,
            Self::Compression(diesel) => Some(diesel),
        }
    }
}

/// Two-plug spark heat release, for a rotary's long, thin chamber.
///
/// ```text
/// x_b(theta) = (1 - f) * wiebe_leading(theta) + f * wiebe_trailing(theta)
/// ```
///
/// A single flame front from one plug cannot cross a Wankel chamber before
/// the chamber has moved past it, so production rotaries light a second
/// kernel — the trailing plug — closer to the exhaust port, ten to fifteen
/// degrees after the leading one. Heat release is two overlapping events
/// rather than one, and the trailing plug's is the smaller of the two: it
/// lights a charge the leading flame is already consuming, so it has less
/// left to burn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TwoPlugCombustion {
    /// Leading plug's burn profile; its `spark_angle` is what the ECU moves.
    pub leading: WiebeProfile,
    /// Trailing plug's burn profile; its `spark_angle` trails the leading
    /// plug's by a fixed delay that [`TwoPlugCombustion::set_spark_timing`]
    /// preserves.
    pub trailing: WiebeProfile,
    /// Fraction of the charge the trailing plug's kernel accounts for [-].
    ///
    /// Below one half: the trailing plug lights second, into a chamber the
    /// leading flame has already started consuming, so it never gets the
    /// majority share.
    pub trailing_share: f64,
}

impl TwoPlugCombustion {
    /// Builds a two-plug profile from a leading Wiebe, a trailing delay and
    /// the trailing plug's share of the charge.
    pub fn new(leading: WiebeProfile, trailing_delay: f64, trailing_share: f64) -> Self {
        let mut trailing = leading;
        trailing.spark_angle = wrap_cycle(leading.spark_angle + trailing_delay);
        Self {
            leading,
            trailing,
            trailing_share: trailing_share.clamp(0.0, 0.5),
        }
    }

    /// Crank angle from the leading plug's spark to the trailing plug's [rad].
    pub fn trailing_delay(&self) -> f64 {
        wrap_cycle(self.trailing.spark_angle - self.leading.spark_angle)
    }

    /// Burn rate of the two plugs summed [1/rad].
    pub fn dburned_dtheta(&self, theta: f64, dilution: f64) -> f64 {
        let leading = self.leading.diluted(dilution);
        let trailing = self.trailing.diluted(dilution);
        (1.0 - self.trailing_share) * leading.dburned_dtheta(theta)
            + self.trailing_share * trailing.dburned_dtheta(theta)
    }

    /// True while either plug's flame is still releasing heat.
    pub fn is_burning(&self, theta: f64, dilution: f64) -> bool {
        self.leading.diluted(dilution).is_burning(theta)
            || self.trailing.diluted(dilution).is_burning(theta)
    }

    /// Fraction of the fuel's chemical energy that shows up as heat [-],
    /// weighted by each plug's share of the charge.
    pub fn combustion_efficiency(&self) -> f64 {
        (1.0 - self.trailing_share) * self.leading.combustion_efficiency
            + self.trailing_share * self.trailing.combustion_efficiency
    }

    /// Retimes both plugs together, preserving the delay and duration ratio
    /// between them.
    ///
    /// The leading plug moves to `angle` with `duration` exactly, the way a
    /// single-plug engine's spark does; the trailing plug keeps its own
    /// fixed delay behind the leading plug and has its duration scaled by
    /// the same ratio the leading plug's just changed by, so a schedule that
    /// shortens the burn shortens both kernels together rather than only one
    /// of them.
    pub fn set_spark_timing(&mut self, angle: f64, duration: f64) {
        let delay = self.trailing_delay();
        let ratio = if self.leading.duration > 1e-9 {
            duration / self.leading.duration
        } else {
            1.0
        };
        self.leading.spark_angle = angle;
        self.leading.duration = duration;
        self.trailing.spark_angle = wrap_cycle(angle + delay);
        self.trailing.duration = (self.trailing.duration * ratio).clamp(deg(0.1), CYCLE_ANGLE);
    }
}

// ---------------------------------------------------------------------------
// Wall heat transfer: Woschni
// ---------------------------------------------------------------------------

/// Woschni convective wall heat transfer correlation.
///
/// ```text
/// h_c = 3.26 * B^-0.2 * P_kPa^0.8 * T^-0.55 * w^0.8      [W/(m^2 K)]
/// w   = C1 * S_p_mean + C2 * (V_d T_r)/(P_r V_r) * (P - P_motored)
/// ```
///
/// `C2` is only switched on once combustion starts: it is the term that models
/// the extra charge motion the expanding flame produces, and leaving it live
/// during gas exchange badly over-predicts the loss.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WoschniModel {
    /// Mean combustion-chamber wall temperature [K].
    ///
    /// State, not a setting: [`crate::physics::thermal`] integrates the block it
    /// belongs to and writes this every frame, so a cold engine has a cold
    /// chamber and takes less heat out of its charge. The value a model is built
    /// with is only what it runs on until the first frame has been solved.
    pub wall_temperature: f64,
    /// Velocity coefficient during gas exchange [-].
    pub c1_gas_exchange: f64,
    /// Velocity coefficient during the closed period [-].
    pub c1_closed: f64,
    /// Combustion-driven velocity coefficient [m/(s K)].
    pub c2_combustion: f64,
    /// Global multiplier for tuning against measured heat rejection [-].
    pub scaling: f64,
}

impl Default for WoschniModel {
    /// A liquid-cooled aluminium head running a ~450 K mean wall.
    fn default() -> Self {
        Self {
            wall_temperature: 450.0,
            c1_gas_exchange: 6.18,
            c1_closed: 2.28,
            c2_combustion: 3.24e-3,
            scaling: 1.0,
        }
    }
}

impl WoschniModel {
    /// Heat transfer coefficient [W/(m^2 K)].
    pub fn coefficient(
        &self,
        geometry: &CylinderGeometry,
        pressure: f64,
        temperature: f64,
        gas_velocity: f64,
    ) -> f64 {
        let p_kpa = (pressure / 1000.0).max(1e-6);
        let t = temperature.max(1.0);
        let w = gas_velocity.max(0.1);
        self.scaling
            * 3.26
            * geometry.bore.powf(-0.2)
            * p_kpa.powf(0.8)
            * t.powf(-0.55)
            * w.powf(0.8)
    }

    /// Instantaneous wetted area: crown + head + exposed liner [m^2].
    pub fn surface_area(&self, geometry: &CylinderGeometry, theta: f64) -> f64 {
        2.0 * geometry.piston_area() + PI * geometry.bore * geometry.piston_position(theta)
    }

    /// Cycle-mean wetted area [m^2].
    ///
    /// The instantaneous area swings between the crown and head alone at TDC and
    /// the whole exposed liner at BDC. What the path from the chamber surface
    /// into the block metal sees over a cycle is the mean of that, and the mean
    /// of the slider-crank displacement is the crank radius plus a small
    /// second-order term from the rod obliquity: expanding the radical gives
    /// `<x> = r + r^2 / (4 l)`, since the cosine averages away over a full
    /// revolution and `<sin^2> = 1/2`.
    pub fn mean_surface_area(&self, geometry: &CylinderGeometry) -> f64 {
        let r = geometry.crank_radius();
        let mean_position = r + r * r / (4.0 * geometry.rod_length.max(1e-6));
        2.0 * geometry.piston_area() + PI * geometry.bore * mean_position
    }
}

// ---------------------------------------------------------------------------
// Valves and compressible port flow
// ---------------------------------------------------------------------------

/// One poppet valve: when it opens, how far it lifts, and how well it flows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ValveEvent {
    /// Opening angle in cycle coordinates [rad].
    pub open_angle: f64,
    /// Angular duration from open to close [rad].
    pub duration: f64,
    /// Peak lift [m].
    pub max_lift: f64,
    /// Head diameter of one valve [m].
    pub diameter: f64,
    /// Valves of this size that open together in each cylinder [-].
    pub count: u32,
    /// Discharge coefficient at the reference area [-].
    pub discharge_coefficient: f64,
    /// Fraction of the open period spent on each flank [-].
    ///
    /// How aggressive the lobe is, expressed as the only thing about a cam
    /// that can be aggressive: how much of the event it spends getting the
    /// valve off and back onto its seat, as against holding it open. A half
    /// is [`RAISED_COSINE_RAMP`] — the two flanks meet at the peak and the
    /// lift curve is exactly the raised cosine this was before there was a
    /// parameter. Smaller is a solid roller: the same duration and the same
    /// lift, reached faster, held longer, and landed harder. See
    /// [`ValveEvent::lift`] and [`ValveEvent::ramp_rate`].
    pub ramp_fraction: f64,
}

impl ValveEvent {
    /// Builds an event, clamping to a physical envelope.
    pub fn new(
        open_angle: f64,
        duration: f64,
        max_lift: f64,
        diameter: f64,
        discharge_coefficient: f64,
    ) -> Self {
        Self {
            open_angle: wrap_cycle(open_angle),
            duration: duration.clamp(0.0, CYCLE_ANGLE),
            max_lift: max_lift.max(0.0),
            diameter: diameter.max(1e-4),
            count: 1,
            discharge_coefficient: discharge_coefficient.clamp(0.0, 1.0),
            ramp_fraction: RAISED_COSINE_RAMP,
        }
    }

    /// Fits `count` valves of this size where there was one.
    pub fn with_count(mut self, count: u32) -> Self {
        self.count = count.max(1);
        self
    }

    /// Head area of all the valves together [m^2].
    pub fn seat_area(&self) -> f64 {
        f64::from(self.count) * PI * self.diameter * self.diameter / 4.0
    }

    /// Re-grinds the flanks, keeping the duration, the lift and the timing.
    ///
    /// Clamped at the fast end by what a valvetrain can survive: a flank
    /// steeper than [`FASTEST_RAMP`] is an acceleration no spring holds a
    /// lifter against, and at the slow end by the raised cosine, which is the
    /// gentlest profile that still gets the valve open at all.
    pub fn with_ramp_fraction(mut self, ramp_fraction: f64) -> Self {
        self.ramp_fraction = ramp_fraction.clamp(FASTEST_RAMP, RAISED_COSINE_RAMP);
        self
    }

    /// Re-grinds the flanks past what a valvetrain survives.
    ///
    /// The port equivalent of [`ValveEvent::with_ramp_fraction`], for a
    /// rotary housing port or an apex seal edge: nothing here is a lifter
    /// riding a spring, so the floor is [`PERIPHERAL_PORT_RAMP`] rather than
    /// [`FASTEST_RAMP`]. Everything else — the C1-continuous flank shape, the
    /// duration and lift untouched — is exactly [`ValveEvent::lift`].
    pub fn with_port_ramp_fraction(mut self, ramp_fraction: f64) -> Self {
        self.ramp_fraction = ramp_fraction.clamp(PERIPHERAL_PORT_RAMP, RAISED_COSINE_RAMP);
        self
    }

    /// Peak opening velocity against a raised cosine of the same duration and
    /// lift [-].
    ///
    /// ```text
    /// dL/du|max = pi L / (2 r)     so the ratio to r = 1/2 is 1 / (2 r)
    /// ```
    ///
    /// One for a stock hydraulic profile and up over three for a solid roller,
    /// which is why the two sound so different for the same duration on paper:
    /// the valve arrives at its seat with that much more velocity, and the
    /// seat is what you hear, and it is what
    /// [`EnginePreset::synth_config`](crate::bench::EnginePreset::synth_config)
    /// scales the valve voices with.
    pub fn ramp_rate(&self) -> f64 {
        RAISED_COSINE_RAMP
            / self
                .ramp_fraction
                .clamp(PERIPHERAL_PORT_RAMP, RAISED_COSINE_RAMP)
    }

    /// Fraction of the event elapsed at a crank angle; `None` while shut.
    fn progress(&self, theta: f64) -> Option<f64> {
        if self.duration <= 0.0 {
            return None;
        }
        let phase = wrap_cycle(theta - self.open_angle);
        (phase < self.duration).then(|| phase / self.duration)
    }

    /// Valve lift [m].
    ///
    /// Two raised-cosine flanks with a dwell between them. Lift *and* lift
    /// velocity both vanish at the seat whatever the ramp fraction is, so the
    /// flow area the integrator sees stays C1-continuous: a trapezoidal or
    /// purely linear ramp puts a kink in `dm/dt` that costs RK4 its fourth
    /// order right where the flow is fastest, and that is as true of an
    /// aggressive cam as of a gentle one. What the ramp fraction changes is
    /// how much of the event each flank gets:
    ///
    /// ```text
    /// L(u) = L_max/2 * (1 - cos(pi u / r))          u < r
    ///      = L_max                                  r <= u <= 1 - r
    ///      = L_max/2 * (1 - cos(pi (1-u) / r))      u > 1 - r
    /// ```
    ///
    /// At `r = 1/2` the dwell has no width and the two flanks are one raised
    /// cosine over the whole event — arithmetically identical to what this was
    /// before the parameter existed, not merely close to it. Below that the
    /// valve gets off its seat faster and stays up longer, which is more area
    /// under the curve for the same duration, and that is what a fast cam buys.
    pub fn lift(&self, theta: f64) -> f64 {
        let Some(u) = self.progress(theta) else {
            return 0.0;
        };
        let r = self
            .ramp_fraction
            .clamp(PERIPHERAL_PORT_RAMP, RAISED_COSINE_RAMP);
        // Formed as `(PI / r) * u` rather than `PI * (u / r)` so that the
        // default half ramp divides exactly by two and lands on the same
        // `2 PI u` the single raised cosine used, to the last bit.
        let ramp_angle = PI / r;
        let flank = if u < r {
            u
        } else if u > 1.0 - r {
            1.0 - u
        } else {
            return self.max_lift;
        };
        0.5 * self.max_lift * (1.0 - (ramp_angle * flank).cos())
    }

    /// Effective flow area `C_d * A_ref` [m^2].
    ///
    /// The reference area is the curtain `pi * D * L`, capped at the seat area
    /// `pi/4 * D^2`: past `L = D/4` the curtain stops being the restriction.
    /// Both are summed over the [`Self::count`] valves.
    pub fn effective_area(&self, theta: f64) -> f64 {
        let lift = self.lift(theta);
        if lift <= 0.0 {
            return 0.0;
        }
        let curtain = PI * self.diameter * lift;
        let seat = PI * self.diameter * self.diameter / 4.0;
        self.discharge_coefficient * curtain.min(seat) * f64::from(self.count)
    }

    /// Closing angle in cycle coordinates [rad].
    pub fn close_angle(&self) -> f64 {
        wrap_cycle(self.open_angle + self.duration)
    }

    /// Whether the valve is off its seat at this angle.
    pub fn is_open(&self, theta: f64) -> bool {
        self.progress(theta).is_some()
    }
}

/// The intake and exhaust events of one cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ValveTrain {
    /// Intake valve event.
    pub intake: ValveEvent,
    /// Exhaust valve event.
    pub exhaust: ValveEvent,
}

impl Default for ValveTrain {
    /// A mild performance cam: 240 degrees duration a side, 40 degrees overlap.
    ///
    /// IVO 20 BTDC (700), IVC 40 ABDC (220); EVO 40 BBDC (500), EVC 20 ATDC (20).
    fn default() -> Self {
        Self {
            intake: ValveEvent::new(deg(700.0), deg(240.0), 0.010, 0.037, 0.65),
            exhaust: ValveEvent::new(deg(500.0), deg(240.0), 0.009, 0.031, 0.60),
        }
    }
}

impl ValveTrain {
    /// True if either valve is off its seat: the cylinder is an open system.
    pub fn in_gas_exchange(&self, theta: f64) -> bool {
        self.intake.is_open(theta) || self.exhaust.is_open(theta)
    }

    /// Intake lobe centreline, as crank angle after gas-exchange TDC [rad].
    ///
    /// Half a duration past the opening point, which is where a cam card
    /// measures it from: the lobe is symmetric about its own peak, so the
    /// centreline is the one timing figure that does not move when the
    /// duration is re-specified at a different checking height.
    pub fn intake_centreline(&self) -> f64 {
        wrap_cycle(self.intake.open_angle + self.intake.duration / 2.0)
    }

    /// Exhaust lobe centreline, as crank angle *before* gas-exchange TDC [rad].
    ///
    /// Measured backwards for the same reason a cam card does: the exhaust
    /// lobe sits before TDC and the intake lobe after it, so quoting both as
    /// distances from TDC makes them two positive numbers that straddle it.
    pub fn exhaust_centreline(&self) -> f64 {
        wrap_cycle(-(self.exhaust.open_angle + self.exhaust.duration / 2.0))
    }

    /// Lobe separation angle: the mean of the two centrelines [rad].
    ///
    /// ```text
    /// LSA = (ICL + ECL) / 2
    /// ```
    ///
    /// This is how a camshaft is actually specified, and it is a property of
    /// the billet: the angle between the two lobes is ground in and cannot be
    /// changed by turning the cam in its drive. It is quoted in camshaft
    /// degrees, which is why it comes out as the *mean* of two crank angles
    /// rather than their sum — the cam turns at half crank speed. A tight
    /// separation puts the two lobes close together and is what buys overlap;
    /// see [`ValveTrain::overlap`].
    pub fn lobe_separation(&self) -> f64 {
        (self.intake_centreline() + self.exhaust_centreline()) / 2.0
    }

    /// Cam advance: half the difference of the two centrelines [rad, crank].
    ///
    /// ```text
    /// advance = (ECL - ICL) / 2
    /// ```
    ///
    /// The one timing figure that *is* adjustable after the cam is ground —
    /// turning the whole cam ahead of the crank moves both lobes earlier by
    /// the same crank angle, which raises `ECL` and lowers `ICL` without
    /// touching their mean. Positive is advanced: cylinder pressure peaks
    /// earlier, low-speed torque rises and the top end gives up.
    pub fn advance(&self) -> f64 {
        (self.exhaust_centreline() - self.intake_centreline()) / 2.0
    }

    /// Crank angle with both valves off their seats [rad].
    ///
    /// ```text
    /// overlap = (duration_i + duration_e) / 2 - 2 * LSA
    /// ```
    ///
    /// Never specified directly on a cam card, because it is not a free
    /// parameter: it falls out of the two durations and the separation. That
    /// is the whole reason this stage re-specified the cam — overlap is the
    /// term the reversion, the residual and therefore the idle all key off,
    /// and it was previously only reachable by moving two absolute angles in
    /// opposite directions and hoping.
    pub fn overlap(&self) -> f64 {
        (self.intake.duration + self.exhaust.duration) / 2.0 - 2.0 * self.lobe_separation()
    }

    /// Re-grinds both lobes' flanks without touching their timing or lift.
    ///
    /// `0` is a stock hydraulic cam — the raised cosine, exactly — and `1` is
    /// the fastest flank a valvetrain survives. Everything between is a real
    /// cam: the duration on the card does not change, the lift does not
    /// change, and what does change is how much of that duration the valve
    /// spends actually open. Two cams with the same numbers on the card and
    /// different flanks are two different engines to listen to, which is the
    /// whole reason this is a parameter.
    pub fn with_aggressiveness(mut self, aggressiveness: f64) -> Self {
        let a = aggressiveness.clamp(0.0, 1.0);
        let ramp = RAISED_COSINE_RAMP + (FASTEST_RAMP - RAISED_COSINE_RAMP) * a;
        self.intake = self.intake.with_ramp_fraction(ramp);
        self.exhaust = self.exhaust.with_ramp_fraction(ramp);
        self
    }

    /// How aggressive the flanks are, as [`ValveTrain::with_aggressiveness`]
    /// would have been asked for [-].
    pub fn aggressiveness(&self) -> f64 {
        let ramp = 0.5 * (self.intake.ramp_fraction + self.exhaust.ramp_fraction);
        ((RAISED_COSINE_RAMP - ramp) / (RAISED_COSINE_RAMP - FASTEST_RAMP)).clamp(0.0, 1.0)
    }

    /// Re-times both lobes onto a lobe separation and an advance [rad].
    ///
    /// The inverse of [`ValveTrain::lobe_separation`] and
    /// [`ValveTrain::advance`]: durations, lifts, diameters and discharge
    /// coefficients are the lobe's own and are carried through untouched, and
    /// only the two opening angles move. Handing it a train's own separation
    /// and advance therefore returns that train.
    pub fn with_cam_timing(mut self, lobe_separation: f64, advance: f64) -> Self {
        let intake_centreline = lobe_separation - advance;
        let exhaust_centreline = lobe_separation + advance;
        self.intake.open_angle = wrap_cycle(intake_centreline - self.intake.duration / 2.0);
        self.exhaust.open_angle = wrap_cycle(-exhaust_centreline - self.exhaust.duration / 2.0);
        self
    }
}

/// Subsonic/choked isentropic orifice flow function.
///
/// ```text
/// Phi(P_r) = P_r^(1/g) sqrt( 2g/(g-1) * (1 - P_r^((g-1)/g)) )     P_r >  P_crit
///          = sqrt(g) * (2/(g+1))^((g+1)/(2(g-1)))                 P_r <= P_crit
/// ```
///
/// so that `m_dot = C_d A P_up / sqrt(R T_up) * Phi(P_down / P_up)`.
pub fn flow_function(pressure_ratio: f64, gamma: f64) -> f64 {
    let g = gamma.clamp(1.01, 1.99);
    let critical = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
    let pr = pressure_ratio.clamp(0.0, 1.0);
    if pr <= critical {
        g.sqrt() * (2.0 / (g + 1.0)).powf((g + 1.0) / (2.0 * (g - 1.0)))
    } else {
        let term = (1.0 - pr.powf((g - 1.0) / g)).max(0.0);
        pr.powf(1.0 / g) * (2.0 * g / (g - 1.0) * term).sqrt()
    }
}

/// Static conditions in the port on the far side of a valve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PortState {
    /// Static pressure [Pa].
    pub pressure: f64,
    /// Static temperature [K].
    pub temperature: f64,
    /// Specific gas constant of the port gas [J/(kg K)].
    pub gas_constant: f64,
    /// Ratio of specific heats of the port gas [-].
    pub gamma: f64,
    /// Burned mass fraction the port would push back in [-].
    pub burned_fraction: f64,
}

impl PortState {
    /// Specific heat at constant pressure of the port gas [J/(kg K)].
    pub fn cp(&self) -> f64 {
        self.gamma * self.gas_constant / (self.gamma - 1.0)
    }
}

/// Both port boundary conditions seen by a cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PortConditions {
    /// Intake runner, just upstream of the intake valve.
    pub intake: PortState,
    /// Exhaust runner, just downstream of the exhaust valve.
    pub exhaust: PortState,
}

impl PortConditions {
    /// Naturally aspirated ports at ambient, with a hot exhaust runner.
    pub fn from_environment(env: &Environment, gas: &GasProperties) -> Self {
        Self {
            intake: PortState {
                pressure: env.pressure,
                temperature: env.temperature,
                gas_constant: gas.r_unburned,
                gamma: gas.gamma_unburned,
                burned_fraction: 0.0,
            },
            exhaust: PortState {
                // A stock exhaust sits slightly above ambient from its own
                // back pressure even before any tuning wave arrives.
                pressure: env.pressure * 1.03,
                temperature: 900.0,
                gas_constant: gas.r_burned,
                gamma: gas.gamma_burned,
                burned_fraction: 1.0,
            },
        }
    }
}

/// One stream crossing the control surface, signed positive *into* the cylinder.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PortFlux {
    /// Mass flow rate [kg/s].
    pub mass_flow: f64,
    /// Specific enthalpy carried by the stream [J/kg].
    pub enthalpy: f64,
    /// Burned mass fraction carried by the stream [-].
    pub burned_fraction: f64,
}

/// The cylinder side of a port solve, gathered so it is evaluated once per
/// derivative rather than once per valve.
#[derive(Debug, Clone, Copy, PartialEq)]
struct CylinderGas {
    pressure: f64,
    temperature: f64,
    gas_constant: f64,
    gamma: f64,
    enthalpy: f64,
    burned_fraction: f64,
}

impl CylinderGas {
    /// Reads the gas state off a cylinder at its current burned fraction.
    fn of(state: &CylinderState, geometry: &CylinderGeometry, mixture: &GasMixture) -> Self {
        let x = state.burned_fraction;
        let temperature = state.temperature.max(1.0);
        Self {
            pressure: pressure_of(state, geometry, mixture),
            temperature,
            gas_constant: mixture.r(x),
            gamma: mixture.gamma(temperature, x),
            enthalpy: mixture.enthalpy(temperature, x),
            burned_fraction: x,
        }
    }
}

/// Cylinder pressure of a state under a given mixture [Pa].
fn pressure_of(state: &CylinderState, geometry: &CylinderGeometry, mixture: &GasMixture) -> f64 {
    state.mass.max(0.0) * mixture.r(state.burned_fraction) * state.temperature
        / geometry.safe_volume(state.theta)
}

/// Solves one valve as a compressible orifice.
///
/// Direction falls out of the pressure difference, and the upstream state is
/// whichever side is at the higher pressure, so backflow and reverse blowdown
/// come out of the same expression as forward flow.
///
/// Of the port only its pressure, temperature and burnt fraction are read: the
/// properties of the gas come from `mixture`, as the cylinder's do.
fn port_flux(
    effective_area: f64,
    port: &PortState,
    cylinder: &CylinderGas,
    mixture: &GasMixture,
) -> PortFlux {
    if effective_area <= 0.0 {
        return PortFlux::default();
    }
    let p_cyl = cylinder.pressure.max(1.0);
    let p_port = port.pressure.max(1.0);

    if p_port >= p_cyl {
        let temperature = port.temperature.max(1.0);
        let x = port.burned_fraction;
        let mass_flow = effective_area * p_port / (mixture.r(x) * temperature).sqrt()
            * flow_function(p_cyl / p_port, mixture.gamma(temperature, x));
        PortFlux {
            mass_flow,
            enthalpy: mixture.enthalpy(temperature, x),
            burned_fraction: port.burned_fraction,
        }
    } else {
        let mass_flow = effective_area * p_cyl
            / (cylinder.gas_constant * cylinder.temperature).sqrt()
            * flow_function(p_port / p_cyl, cylinder.gamma);
        PortFlux {
            mass_flow: -mass_flow,
            enthalpy: cylinder.enthalpy,
            burned_fraction: cylinder.burned_fraction,
        }
    }
}

// ---------------------------------------------------------------------------
// State vector, per-cycle latch, derivatives
// ---------------------------------------------------------------------------

/// What defines one cycle's combustion, fixed when the charge is trapped.
///
/// The ECU retimes and remeters the engine once a frame. A flame that has
/// already started does not move, and gas whose properties changed under it
/// would gain or lose energy from nowhere, so the cylinder reads these and
/// whatever changes meanwhile applies from the next intake valve close.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleCombustion {
    mixture: GasMixture,
    /// Each Wiebe of the cycle, dilution applied, with its share of the charge.
    stages: [Option<(f64, WiebeProfile)>; 2],
    air_fuel_ratio: f64,
    /// Heat released per unit of the trapped fuel's heating value burned.
    efficiency: f64,
}

impl CycleCombustion {
    /// Air/fuel mass ratio the trapped charge was metered to [-].
    pub fn air_fuel_ratio(&self) -> f64 {
        self.air_fuel_ratio
    }

    /// Gas properties of the trapped charge.
    pub fn mixture(&self) -> &GasMixture {
        &self.mixture
    }

    /// The same burn as one cycle of a scattering engine has it: every stage
    /// half burned `shift` radians later and `stretch` times as long, and
    /// `size` times the heat released.
    pub(crate) fn scattered(mut self, shift: f64, stretch: f64, size: f64) -> Self {
        for (_, stage) in self.stages.iter_mut().flatten() {
            // Where a Wiebe is half burned, after its spark.
            let half = stage.duration
                * (std::f64::consts::LN_2 / stage.efficiency_parameter)
                    .powf(1.0 / (stage.form_factor + 1.0));
            stage.spark_angle = wrap_cycle(stage.spark_angle + shift - (stretch - 1.0) * half);
            stage.duration *= stretch;
        }
        self.efficiency *= size;
        self
    }

    /// Heat released as `burned` more of the trapped charge's fresh part
    /// burns, a fraction or a rate of it [J, or W].
    pub(super) fn heat(&self, latch: &CycleLatch, lhv: f64, burned: f64) -> f64 {
        latch.fuel_mass * lhv * self.efficiency * burned
    }

    fn stages(&self) -> impl Iterator<Item = &(f64, WiebeProfile)> {
        self.stages.iter().flatten()
    }

    /// Burn rate of all stages with respect to crank angle [1/rad].
    fn dburned_dtheta(&self, theta: f64) -> f64 {
        self.stages()
            .map(|(share, stage)| share * stage.dburned_dtheta(theta))
            .sum()
    }

    /// Fraction burned between `from` and `from + dtheta` [-].
    pub(super) fn increment(&self, from: f64, dtheta: f64) -> f64 {
        self.stages()
            .map(|(share, stage)| share * stage.increment(from, dtheta))
            .sum()
    }

    fn is_burning(&self, theta: f64) -> bool {
        self.stages().any(|(_, stage)| stage.is_burning(theta))
    }
}

/// Quantities latched once per cycle at intake valve close.
///
/// Woschni needs a motored-pressure reference and the knock model needs an
/// end-gas isentrope; both are anchored to the trapped condition at IVC. They
/// are latched rather than integrated because they define the *reference* the
/// integrated state is measured against.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleLatch {
    /// Trapped fuel mass for this cycle [kg].
    pub fuel_mass: f64,
    /// Residual mass fraction of the trapped charge [-].
    ///
    /// What fraction of what the cylinder sealed at IVC is burned gas rather
    /// than fresh mixture — the exhaust it failed to scavenge, plus whatever
    /// came back up the port during overlap. Latched with the rest of the
    /// cycle references because it is a property of the trapped charge and
    /// must not move between RK4 stages, and read by
    /// [`WiebeProfile::diluted`], which is where it costs the burn.
    pub dilution: f64,
    /// Cylinder pressure at IVC [Pa].
    pub pressure: f64,
    /// Cylinder temperature at IVC [K].
    pub temperature: f64,
    /// Cylinder volume at IVC [m^3].
    pub volume: f64,
    /// Ratio of specific heats of the trapped charge at IVC [-].
    pub gamma: f64,
    /// Where this cycle's charge lit itself, on a compression-ignition engine.
    ///
    /// `None` on a spark engine — there is nothing to solve, the coil decides —
    /// and also on a compression engine whose charge was too cold to light,
    /// which is a misfire. See [`DieselCombustion::autoignition`].
    pub autoignition: Option<Autoignition>,
    /// The combustion this cycle was latched with.
    ///
    /// `None` on a latch nothing has trapped, in which case the cylinder reads
    /// the model's settings of the moment.
    pub burn: Option<CycleCombustion>,
}

impl CycleLatch {
    /// A latch for an unfuelled cylinder full of ambient air.
    pub fn ambient(geometry: &CylinderGeometry, gas: &GasProperties, env: &Environment) -> Self {
        Self {
            fuel_mass: 0.0,
            dilution: 0.0,
            pressure: env.pressure,
            temperature: env.temperature,
            volume: geometry.max_volume(),
            gamma: gas.gamma_unburned,
            autoignition: None,
            burn: None,
        }
    }

    /// Motored (no-combustion) pressure at the current volume [Pa].
    ///
    /// `P_mot = P_ivc (V_ivc / V)^gamma` — the isentrope the charge would have
    /// followed had the spark never fired.
    pub fn motored_pressure(&self, volume: f64) -> f64 {
        self.pressure * (self.volume / volume.max(1e-12)).powf(self.gamma)
    }

    /// Share of a step, over which the burnt fraction went from `from` to
    /// `to`, that still had end gas to autoignite [-].
    ///
    /// The residual is burnt gas already, so [`END_GAS_SPENT`] is of the fresh
    /// charge alone. A step that reaches it counts only the part before it,
    /// taking the burn as linear across one step: all or nothing would leave
    /// the integral hanging on where the substeps happen to fall.
    pub(super) fn end_gas_share(&self, from: f64, to: f64) -> f64 {
        let spent = self.dilution + (1.0 - self.dilution) * END_GAS_SPENT;
        if to <= spent {
            1.0
        } else if from >= spent {
            0.0
        } else {
            (spent - from) / (to - from)
        }
    }

    /// Unburned end-gas temperature at the current pressure [K].
    ///
    /// The end gas is compressed isentropically by the flame ahead of it, so it
    /// rides `T_u = T_ivc (P / P_ivc)^((gamma-1)/gamma)` while the bulk average
    /// runs away with the burned products.
    pub fn end_gas_temperature(&self, pressure: f64) -> f64 {
        let exponent = (self.gamma - 1.0) / self.gamma;
        self.temperature * (pressure.max(1.0) / self.pressure.max(1.0)).powf(exponent)
    }

    /// [`Self::end_gas_temperature`] with the specific heats the cylinder
    /// compresses by, which fall as the gas heats:
    /// `d(ln T) = (R/c_p) d(ln P)`, integrated from IVC in midpoint steps. In
    /// logarithms the steps are exact for a constant `c_p`, so their error is
    /// only what `c_p` changes by across one.
    pub fn knock_end_gas_temperature(&self, pressure: f64, mixture: &GasMixture) -> f64 {
        const STEPS: usize = 4;
        let x = self.dilution;
        let step = (pressure.max(1.0) / self.pressure.max(1.0)).ln() / STEPS as f64;
        let exponent = |t: f64| mixture.r(x) / mixture.cp(t, x);
        (0..STEPS).fold(self.temperature, |t, _| {
            let middle = t * (0.5 * step * exponent(t)).exp();
            t * (step * exponent(middle)).exp()
        })
    }
}

/// Full solver state: the cylinder vector plus the knock integral and the latch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermoState {
    /// `[theta, T, m, x_b]`.
    pub cylinder: CylinderState,
    /// Livengood-Wu autoignition integral; knock at `>= 1` [-].
    pub knock_integral: f64,
    /// Per-cycle reference conditions.
    pub latch: CycleLatch,
}

impl ThermoState {
    /// Seeds a cylinder at intake TDC with ambient charge and a cleared integral.
    pub fn at_ambient(geometry: &CylinderGeometry, gas: &GasProperties, env: &Environment) -> Self {
        Self {
            cylinder: CylinderState::at_ambient(geometry, gas, env.pressure, env.temperature),
            knock_integral: 0.0,
            latch: CycleLatch::ambient(geometry, gas, env),
        }
    }

    /// Whether the charge has autoignited ahead of the flame.
    pub fn is_knocking(&self) -> bool {
        self.knock_integral >= 1.0
    }

    /// True if any component of the state vector has gone non-finite.
    pub fn is_corrupt(&self) -> bool {
        !(self.cylinder.theta.is_finite()
            && self.cylinder.temperature.is_finite()
            && self.cylinder.mass.is_finite()
            && self.cylinder.burned_fraction.is_finite()
            && self.knock_integral.is_finite())
    }
}

/// Mass flux through a cylinder's two valves, positive into it [kg/s].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PortFlows {
    /// Intake valve.
    pub intake: f64,
    /// Exhaust valve.
    pub exhaust: f64,
}

/// Time derivatives of the integrated vector.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Derivatives {
    /// `dT/dt` [K/s].
    pub dtemperature: f64,
    /// `dm/dt` [kg/s].
    pub dmass: f64,
    /// `dx_b/dt` [1/s].
    pub dburned: f64,
    /// `dI/dt` [1/s].
    pub dknock: f64,
    /// Mass flux through each valve, positive into the cylinder [kg/s].
    pub ports: PortFlows,
}

/// Instantaneous energy and mass audit at one crank angle, for instrumentation.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ThermoFlows {
    /// Combustion heat release rate [W].
    pub heat_release: f64,
    /// Wall heat loss rate, positive out of the gas [W].
    pub wall_loss: f64,
    /// Piston work rate `P dV/dt`, positive done by the gas [W].
    pub piston_power: f64,
    /// Intake port flux, positive into the cylinder [kg/s].
    pub intake_flow: f64,
    /// Exhaust port flux, positive into the cylinder [kg/s].
    pub exhaust_flow: f64,
}

// ---------------------------------------------------------------------------
// The cylinder model
// ---------------------------------------------------------------------------

/// Everything needed to evaluate the derivatives of one cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderModel {
    /// Slider-crank geometry.
    pub geometry: CylinderGeometry,
    /// Working-gas properties.
    pub gas: GasProperties,
    /// Heat release: a spark engine's single Wiebe or a diesel's two.
    pub combustion: HeatRelease,
    /// Woschni wall heat transfer.
    pub heat: WoschniModel,
    /// Valve events.
    pub valves: ValveTrain,
    /// Autoignition model.
    pub knock: KnockModel,
    /// Fuel lower heating value [J/kg].
    pub fuel_lhv: f64,
    /// Air/fuel mass ratio the charge is metered to [-].
    pub air_fuel_ratio: f64,
    /// Whether fuel delivery is cut this cycle (DFCO or fuel-cut limiter).
    pub fuel_cut: bool,
    /// Whether the charge this cycle is fuelled but will not light.
    ///
    /// Different from [`Self::fuel_cut`], and the difference is the whole
    /// point: a cut cylinder has nothing in it, while a misfiring one is full
    /// of a mixture that a spark could not propagate through. The first is
    /// silent and the second pushes a cylinder of raw fuel down the exhaust —
    /// which is what a cold engine does on its first few firings, and what the
    /// backfire voice is waiting for.
    pub misfire: bool,
    /// Crevices and ring pack, which only the coupled engine solves; `None` is
    /// [`PistonRings::for_bore`].
    pub rings: Option<PistonRings>,
}

impl Default for CylinderModel {
    fn default() -> Self {
        Self {
            geometry: CylinderGeometry::default(),
            gas: GasProperties::default(),
            combustion: HeatRelease::default(),
            heat: WoschniModel::default(),
            valves: ValveTrain::default(),
            knock: KnockModel::default(),
            fuel_lhv: GASOLINE_LHV,
            air_fuel_ratio: STOICH_AFR,
            fuel_cut: false,
            misfire: false,
            rings: None,
        }
    }
}

impl CylinderModel {
    /// The fuel this cylinder burns, which its ignition system decides.
    pub fn fuel(&self) -> &'static Fuel {
        if self.combustion.is_spark_ignited() {
            &GASOLINE
        } else {
            &DIESEL
        }
    }

    /// The combustion a charge trapped as `latch` describes would have if it
    /// were latched now.
    fn cycle_combustion(&self, latch: &CycleLatch) -> CycleCombustion {
        let phi = STOICH_AFR / self.air_fuel_ratio.max(1e-3);
        let richness_efficiency = if phi > 1.0 {
            (1.0 / phi) * (1.0 - 0.15 * (phi - 1.0)).max(0.7)
        } else {
            1.0
        };
        CycleCombustion {
            mixture: self.gas.mixture,
            stages: self.combustion.burn_stages(latch),
            air_fuel_ratio: self.air_fuel_ratio,
            efficiency: self.combustion.combustion_efficiency() * richness_efficiency,
        }
    }

    /// Puts a charge just latched on the heat of its products,
    /// [`heat_fraction`], in place of the empirical rich factor the one-way
    /// solver still runs on. The coupled engine's cylinder does this.
    pub(crate) fn heat_from_products(&self, latch: &mut CycleLatch) {
        if let Some(burn) = &mut latch.burn {
            let phi = STOICH_AFR / burn.air_fuel_ratio.max(1e-3);
            burn.efficiency = self.combustion.combustion_efficiency()
                * heat_fraction(self.fuel(), phi, self.fuel_lhv);
        }
    }

    /// The combustion the cylinder is running on under `latch`.
    pub(super) fn combustion_of<'a>(&self, latch: &'a CycleLatch) -> Cow<'a, CycleCombustion> {
        match &latch.burn {
            Some(burn) => Cow::Borrowed(burn),
            None => Cow::Owned(self.cycle_combustion(latch)),
        }
    }

    /// Cylinder pressure under the mixture the cylinder is running on [Pa].
    pub fn pressure(&self, st: &ThermoState) -> f64 {
        let burn = self.combustion_of(&st.latch);
        pressure_of(&st.cylinder, &self.geometry, &burn.mixture)
    }

    /// Evaluates every flux at the current state, without integrating.
    pub fn flows(&self, st: &ThermoState, omega: f64, ports: &PortConditions) -> ThermoFlows {
        let cyl = &st.cylinder;
        let theta = cyl.theta;
        let burn = self.combustion_of(&st.latch);
        let gas = CylinderGas::of(cyl, &self.geometry, &burn.mixture);
        let pressure = gas.pressure;

        let intake = port_flux(
            self.valves.intake.effective_area(theta),
            &ports.intake,
            &gas,
            &burn.mixture,
        );
        let exhaust = port_flux(
            self.valves.exhaust.effective_area(theta),
            &ports.exhaust,
            &gas,
            &burn.mixture,
        );

        let dxb_dt = if st.latch.fuel_mass > 0.0 {
            burn.dburned_dtheta(theta) * omega
        } else {
            0.0
        };
        let heat_release = burn.heat(&st.latch, self.fuel_lhv, dxb_dt);
        let wall_loss = self.wall_loss(st, &burn, omega, pressure, cyl.temperature);

        ThermoFlows {
            heat_release,
            wall_loss,
            piston_power: pressure * self.geometry.dvolume_dtheta(theta) * omega,
            intake_flow: intake.mass_flow,
            exhaust_flow: exhaust.mass_flow,
        }
    }

    /// Wall heat loss rate at a state whose pressure and temperature are
    /// given, positive out of the gas [W].
    pub(super) fn wall_loss(
        &self,
        st: &ThermoState,
        burn: &CycleCombustion,
        omega: f64,
        pressure: f64,
        temperature: f64,
    ) -> f64 {
        let theta = st.cylinder.theta;
        let motored = st.latch.motored_pressure(self.geometry.safe_volume(theta));
        let w = self.woschni_velocity(theta, pressure, motored, omega, st, burn);
        let h_c = self
            .heat
            .coefficient(&self.geometry, pressure, temperature, w);
        h_c * self.heat.surface_area(&self.geometry, theta)
            * (temperature - self.heat.wall_temperature)
    }

    /// Woschni characteristic gas velocity `w` [m/s].
    fn woschni_velocity(
        &self,
        theta: f64,
        pressure: f64,
        motored_pressure: f64,
        omega: f64,
        st: &ThermoState,
        burn: &CycleCombustion,
    ) -> f64 {
        let rpm = omega * 60.0 / (2.0 * PI);
        let mean_piston_speed = self.geometry.mean_piston_speed(rpm.abs());

        if self.valves.in_gas_exchange(theta) {
            // Open period: scavenging swirl dominates, no combustion term.
            return self.heat.c1_gas_exchange * mean_piston_speed;
        }

        let mut w = self.heat.c1_closed * mean_piston_speed;
        // The combustion term only exists once there are products to expand.
        if st.cylinder.burned_fraction > 1e-6 || burn.is_burning(theta) {
            let reference = st.latch.pressure * st.latch.volume;
            if reference > 1e-12 {
                w += self.heat.c2_combustion * self.geometry.displacement() * st.latch.temperature
                    / reference
                    * (pressure - motored_pressure).max(0.0);
            }
        }
        w
    }

    /// The right-hand side of the ODE system at a given state.
    pub fn derivatives(&self, st: &ThermoState, omega: f64, ports: &PortConditions) -> Derivatives {
        // No fuel, no flame: a motored or fuel-cut cylinder must keep unburned
        // gas properties, not just skip the heat release.
        let burn = self.combustion_of(&st.latch);
        let dxb_chem = if st.latch.fuel_mass > 0.0 {
            burn.dburned_dtheta(st.cylinder.theta) * omega
        } else {
            0.0
        };
        self.derivatives_burning(st, &burn, omega, ports, dxb_chem)
    }

    /// [`Self::derivatives`] with the burn rate [1/s] chosen by the caller.
    fn derivatives_burning(
        &self,
        st: &ThermoState,
        burn: &CycleCombustion,
        omega: f64,
        ports: &PortConditions,
        dxb_chem: f64,
    ) -> Derivatives {
        let cyl = &st.cylinder;
        let theta = cyl.theta;
        let mass = cyl.mass.max(MASS_FLOOR);
        let temperature = cyl.temperature.max(1.0);

        let volume = self.geometry.safe_volume(theta);
        let mixture = &burn.mixture;
        let x = cyl.burned_fraction;
        // Built from the floored mass and temperature rather than read straight
        // off the state, so an RK4 stage that has driven the cylinder to
        // near-vacuum still yields a finite pressure to flow against.
        let gas = CylinderGas {
            pressure: mass * mixture.r(x) * temperature / volume,
            temperature,
            gas_constant: mixture.r(x),
            gamma: mixture.gamma(temperature, x),
            enthalpy: mixture.enthalpy(temperature, x),
            burned_fraction: x,
        };
        let pressure = gas.pressure;

        // --- mass fluxes ---------------------------------------------------
        let intake = port_flux(
            self.valves.intake.effective_area(theta),
            &ports.intake,
            &gas,
            mixture,
        );
        let exhaust = port_flux(
            self.valves.exhaust.effective_area(theta),
            &ports.exhaust,
            &gas,
            mixture,
        );
        let dmass = intake.mass_flow + exhaust.mass_flow;

        // --- heat release ---------------------------------------------------
        let heat_release = burn.heat(&st.latch, self.fuel_lhv, dxb_chem);

        // --- wall loss -------------------------------------------------------
        let wall_loss = self.wall_loss(st, burn, omega, pressure, temperature);

        // --- piston work -----------------------------------------------------
        let piston_power = pressure * self.geometry.dvolume_dtheta(theta) * omega;

        // --- burned fraction transport ---------------------------------------
        // d(m x)/dt = m (1 - x_res) x_wiebe + sum_j m_dot_j x_j, so
        // dx/dt = (1 - x_res) x_wiebe + sum_j m_dot_j (x_j - x)/m. The flame
        // only has the fresh part of the trapped charge to burn. Outflow
        // carries x_j = x and drops out; fresh charge dilutes, exhaust backflow
        // enriches.
        let dburned = (1.0 - st.latch.dilution) * dxb_chem
            + (intake.mass_flow * (intake.burned_fraction - x)
                + exhaust.mass_flow * (exhaust.burned_fraction - x))
                / mass;

        // --- first law -------------------------------------------------------
        // m c_v dT = Q - Q_wall - p dV + sum_j m_dot_j (h_j - u) - m (du/dx) dx.
        // The last term is what keeps m u(T, x) the thing being conserved as
        // the composition moves under it.
        let internal_energy = mixture.internal_energy(temperature, x);
        let flux_energy = intake.mass_flow * (intake.enthalpy - internal_energy)
            + exhaust.mass_flow * (exhaust.enthalpy - internal_energy);
        let composition = mass * mixture.du_dx(temperature) * dburned;

        let dtemperature = (heat_release - wall_loss - piston_power + flux_energy - composition)
            / (mass * mixture.cv(temperature, x));

        // --- autoignition -----------------------------------------------------
        // Only the unburned pocket can autoignite, and only while the cylinder
        // is sealed: once the exhaust cracks open the end gas is gone.
        let dknock = if st.latch.fuel_mass > 0.0 && !self.valves.in_gas_exchange(theta) {
            self.knock.dknock_dt(
                pressure,
                st.latch.knock_end_gas_temperature(pressure, mixture),
            )
        } else {
            0.0
        };

        Derivatives {
            dtemperature,
            dmass,
            dburned,
            dknock,
            ports: PortFlows {
                intake: intake.mass_flow,
                exhaust: exhaust.mass_flow,
            },
        }
    }

    /// How far into a step of `dtheta` from `from` the first corner of the
    /// right-hand side lies [rad]: a valve leaving or meeting its seat, or a
    /// burn stage starting or ending. `None` if the step is smooth inside.
    pub(super) fn next_corner(&self, latch: &CycleLatch, from: f64, dtheta: f64) -> Option<f64> {
        let mut first: Option<f64> = None;
        let mut consider = |angle: f64| {
            let distance = wrap_cycle(angle - from);
            if distance > CORNER_TOLERANCE
                && distance < dtheta - CORNER_TOLERANCE
                && first.is_none_or(|nearest| distance < nearest)
            {
                first = Some(distance);
            }
        };
        for valve in [&self.valves.intake, &self.valves.exhaust] {
            if valve.duration > 0.0 {
                consider(valve.open_angle);
                consider(valve.close_angle());
            }
        }
        if latch.fuel_mass > 0.0 {
            for (_, stage) in self.combustion_of(latch).stages() {
                consider(stage.spark_angle);
                consider(stage.spark_angle + stage.duration);
            }
        }
        first
    }

    /// Burn rate [1/rad] at the start, middle and end of a corner-free step.
    ///
    /// The instantaneous rates, shifted together so that RK4's weighting of
    /// them (Simpson's rule) adds up to the analytic increment. Sampling alone
    /// misses it where a Wiebe starts as `tau^n` with `n < 4`.
    fn burn_rates(&self, latch: &CycleLatch, angles: [f64; 3], from: f64, dtheta: f64) -> [f64; 3] {
        if latch.fuel_mass <= 0.0 {
            return [0.0; 3];
        }
        let burn = self.combustion_of(latch);
        let mut rates = angles.map(|theta| burn.dburned_dtheta(theta));
        let shift =
            burn.increment(from, dtheta) / dtheta - (rates[0] + 4.0 * rates[1] + rates[2]) / 6.0;
        for rate in &mut rates {
            *rate += shift;
        }
        rates
    }

    /// The per-cycle references implied by the charge trapped in `cylinder`.
    ///
    /// On a compression-ignition engine this is also where the cycle's ignition
    /// point is solved, because this is the moment everything it depends on is
    /// known: the charge is sealed, nothing has burned, and the isentrope it
    /// will ride to the injector opening is fixed. Solving it once here rather
    /// than inside the derivative is not an optimisation — the derivative is
    /// evaluated four times per substep at angles the crank has not reached,
    /// and an ignition angle that moved between RK4 stages would not be one.
    pub fn latch(&self, cylinder: &CylinderState, omega: f64) -> CycleLatch {
        let mut latch = CycleLatch {
            // A misfire leaves the fuel in the cylinder and takes the heat
            // release away, which is not the same as taking the fuel away:
            // [`Self::trapped_fuel_mass`] still reports the whole charge, and
            // that is what leaves through the exhaust valve unburnt.
            fuel_mass: if self.misfire {
                0.0
            } else {
                self.trapped_fuel_mass(cylinder.mass, cylinder.burned_fraction)
            },
            dilution: cylinder.burned_fraction.clamp(0.0, 1.0),
            pressure: cylinder.pressure(&self.geometry, &self.gas),
            temperature: cylinder.temperature,
            volume: self.geometry.safe_volume(cylinder.theta),
            gamma: self.gas.gamma(cylinder.burned_fraction),
            autoignition: None,
            burn: None,
        };
        if latch.fuel_mass > 0.0 {
            if let HeatRelease::Compression(diesel) = &self.combustion {
                latch.autoignition = diesel.autoignition(&latch, &self.geometry, omega);
            }
        }
        // Last, because the stages depend on what was just solved.
        latch.burn = Some(self.cycle_combustion(&latch));
        latch
    }

    /// Trapped fuel mass implied by a charge mass and its residual fraction [kg].
    ///
    /// Only the *fresh* part of the trapped mass carries fuel, and it arrives as
    /// a metered mixture, so `m_fuel = m (1 - x_b) / (1 + AFR)`.
    pub fn trapped_fuel_mass(&self, mass: f64, burned_fraction: f64) -> f64 {
        if self.fuel_cut {
            return 0.0;
        }
        let fresh = mass.max(0.0) * (1.0 - burned_fraction.clamp(0.0, 1.0));
        fresh / (1.0 + self.air_fuel_ratio.max(1e-3))
    }
}

// ---------------------------------------------------------------------------
// Guardrails: watchdog and adaptive angular budget
// ---------------------------------------------------------------------------

/// NaN/Inf watchdog.
///
/// A single non-finite value in a state vector is contagious: it propagates
/// through the pressure closure into every downstream consumer and, in the audio
/// path, straight into the speaker as a full-scale click. The watchdog checks
/// after every macro step and resets a corrupted cylinder to ambient rather than
/// letting it poison the rest of the block.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Watchdog {
    /// How many times a corrupt state has been reset since construction.
    pub resets: u64,
    /// Whether the most recent step tripped the watchdog.
    pub tripped: bool,
}

impl Watchdog {
    /// Inspects a state, resetting it to ambient if it has gone non-finite.
    ///
    /// Returns `true` when a reset happened.
    pub fn guard(
        &mut self,
        st: &mut ThermoState,
        geometry: &CylinderGeometry,
        gas: &GasProperties,
        env: &Environment,
    ) -> bool {
        self.tripped = false;
        if !st.is_corrupt() {
            // Still enforce the physical envelope: clamping a merely extreme
            // state is much cheaper than letting it reach the NaN that follows.
            st.cylinder.sanitize();
            st.knock_integral = st.knock_integral.clamp(0.0, 1e6);
            return false;
        }

        // Keep the crank phase if it is the one thing still intact: the firing
        // order stays coherent and the reset is inaudible rather than a jump.
        let theta = if st.cylinder.theta.is_finite() {
            wrap_cycle(st.cylinder.theta)
        } else {
            0.0
        };
        let mut fresh = ThermoState::at_ambient(geometry, gas, env);
        fresh.cylinder.theta = theta;
        *st = fresh;

        self.resets = self.resets.saturating_add(1);
        self.tripped = true;
        true
    }
}

/// How a wall-clock frame is turned into crank-angle substeps.
///
/// Two separate jobs:
///
/// 1. Clamp the frame delta so a stalled frame (an alt-tab, a GC pause) cannot
///    ask the solver to advance a second of engine time in one call.
/// 2. Cap the substep count. When the clamped frame still needs more substeps
///    than the budget allows, `delta_theta` is stretched — up to `max_dtheta` —
///    so CPU load stays flat during a lag spike instead of spiralling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdaptiveBudget {
    /// Longest frame the solver will honour [s]. Anything past this is dropped.
    pub max_frame_dt: f64,
    /// Preferred angular substep [rad].
    pub base_dtheta: f64,
    /// Coarsest angular substep the accuracy floor allows [rad].
    pub max_dtheta: f64,
    /// Substep count above which `delta_theta` starts stretching.
    pub target_substeps: usize,
    /// Hard ceiling on substeps per frame, whatever the budget says.
    pub max_substeps: usize,
}

impl Default for AdaptiveBudget {
    /// 1 degree nominal, 4 degrees under load, frames clamped to 1/30 s.
    fn default() -> Self {
        Self {
            max_frame_dt: 1.0 / 30.0,
            base_dtheta: deg(1.0),
            max_dtheta: deg(4.0),
            target_substeps: 768,
            max_substeps: 4096,
        }
    }
}

/// The substep schedule chosen for one frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepPlan {
    /// Frame delta after clamping [s].
    pub dt: f64,
    /// Angular substep actually used [rad].
    pub dtheta: f64,
    /// Number of RK4 substeps.
    pub substeps: usize,
    /// True if the frame delta was clamped (a lag spike was absorbed).
    pub clamped: bool,
    /// True if `dtheta` had to be stretched past `base_dtheta`.
    pub stretched: bool,
}

impl AdaptiveBudget {
    /// Plans the substeps for a frame at a given shaft speed.
    pub fn plan(&self, frame_dt: f64, omega: f64) -> StepPlan {
        // A non-finite or negative dt is treated as a dropped frame.
        let raw = if frame_dt.is_finite() {
            frame_dt.max(0.0)
        } else {
            0.0
        };
        let clamped = raw > self.max_frame_dt;
        let dt = raw.min(self.max_frame_dt);

        let travel = omega.abs() * dt;
        if travel <= 0.0 || dt <= 0.0 {
            return StepPlan {
                dt,
                dtheta: self.base_dtheta,
                substeps: 0,
                clamped,
                stretched: false,
            };
        }

        let mut dtheta = self.base_dtheta;
        let mut substeps = (travel / dtheta).ceil() as usize;
        let mut stretched = false;

        if substeps > self.target_substeps {
            // Spread the same travel over the budget, but never coarser than the
            // accuracy floor: past ~4 degrees the Wiebe peak is under-resolved.
            dtheta = (travel / self.target_substeps as f64).min(self.max_dtheta);
            substeps = (travel / dtheta).ceil() as usize;
            stretched = true;
        }

        substeps = substeps.clamp(1, self.max_substeps);
        // Land exactly on the requested travel rather than overshooting on the
        // final substep.
        dtheta = travel / substeps as f64;

        StepPlan {
            dt,
            dtheta,
            substeps,
            clamped,
            stretched,
        }
    }
}

/// Corners closer than this to either end of a step count as on it [rad].
const CORNER_TOLERANCE: f64 = 1e-7;

/// How far inside a step its end stages are evaluated [rad].
const CORNER_NUDGE: f64 = 1e-9;

/// Diagonal coefficient of the two-stage L-stable SDIRK, `1 - 1/sqrt(2)`.
const SDIRK_GAMMA: f64 = 1.0 - std::f64::consts::FRAC_1_SQRT_2;

/// Largest distance of a gas exchange step's first stage from the straight
/// line across the step that is let stand: of the trapped mass and temperature,
/// relative, and of the burnt fraction [-].
///
/// A numerical accuracy setting. With no refinement at all the closed-throttle
/// residual of the two-rotor at one-degree substeps is a quarter from its
/// converged value, at `1e-3` under 2 %.
const STEP_TOLERANCE: f64 = 1e-3;

/// Deepest a gas exchange step is halved, a safety stop.
const MAX_HALVINGS: u32 = 10;

/// Relative error in pressure at which a stage is solved [-].
const CLOSURE_TOLERANCE: f64 = 1e-8;

/// What the valves conserve: the gas in the cylinder.
#[derive(Debug, Clone, Copy)]
pub(super) struct Holdings {
    /// [kg]
    pub(super) mass: f64,
    /// Burnt mass [kg].
    pub(super) burned: f64,
    /// Sensible internal energy [J].
    pub(super) energy: f64,
}

impl Holdings {
    pub(super) fn of(state: &CylinderState, mixture: &GasMixture) -> Self {
        let (mass, x) = (state.mass, state.burned_fraction);
        Self {
            mass,
            burned: mass * x,
            energy: mass * mixture.internal_energy(state.temperature, x),
        }
    }

    /// `self + factor (other - self)`.
    fn towards(&self, other: &Self, factor: f64) -> Self {
        let step = |a: f64, b: f64| a + factor * (b - a);
        Self {
            mass: step(self.mass, other.mass),
            burned: step(self.burned, other.burned),
            energy: step(self.energy, other.energy),
        }
    }

    /// How far apart two holdings are, as the largest of the differences in
    /// mass and temperature, relative, and in burnt fraction, linearised about
    /// the stage `at` [-].
    fn distance(&self, other: &Self, at: &Solved, mixture: &GasMixture) -> f64 {
        let mass = at.holdings.mass;
        let x = at.holdings.burned / mass;
        let u = at.holdings.energy / mass;
        let dm = other.mass - self.mass;
        let heat = mass * mixture.cv(at.temperature, x);
        let temperature = (other.energy - self.energy - u * dm) / (heat * at.temperature);
        let burned = (other.burned - self.burned - x * dm) / mass;
        (dm / mass).abs().max(temperature.abs()).max(burned.abs())
    }
}

/// A solved implicit stage.
struct Solved {
    holdings: Holdings,
    temperature: f64,
    /// Flux through each valve at the stage [kg/s].
    ports: PortFlows,
}

/// The geometry of a stage, which no trial pressure moves.
struct Fixed {
    theta: f64,
    /// `dV/dt` [m^3/s].
    swept: f64,
    intake_area: f64,
    exhaust_area: f64,
    /// Wetted wall area [m^2].
    wall_area: f64,
    motored_pressure: f64,
}

/// Everything an implicit stage holds fixed.
struct StageFlow<'a> {
    model: &'a CylinderModel,
    burn: &'a CycleCombustion,
    latch: &'a CycleLatch,
    omega: f64,
    ports: &'a PortConditions,
    /// Burnt fraction released by combustion per second.
    burn_rate: f64,
}

impl StageFlow<'_> {
    /// Solves `y = base + a F(y)` at the angle of `guess`.
    ///
    /// The unknown is the cylinder pressure alone. At a trial pressure the
    /// flows are known, so mass, burnt mass and energy follow, and the gas law
    /// is left to close. More pressure means less flows in and more flows out,
    /// so the residual rises with it and a bracket always finds the one root,
    /// however steep the flow function is. `None` if there is no bracket.
    fn solve(&self, base: &Holdings, a: f64, guess: CylinderState) -> Option<Solved> {
        let mixture = &self.burn.mixture;
        let theta = guess.theta;
        let model = self.model;
        let volume = model.geometry.safe_volume(theta);
        let fixed = Fixed {
            theta,
            swept: model.geometry.dvolume_dtheta(theta) * self.omega,
            intake_area: model.valves.intake.effective_area(theta),
            exhaust_area: model.valves.exhaust.effective_area(theta),
            wall_area: model.heat.surface_area(&model.geometry, theta),
            motored_pressure: self.latch.motored_pressure(volume),
        };

        let mut temperature = guess.temperature.max(1.0);
        let mut x = guess.burned_fraction;
        let mut residual = |pressure: f64| -> (f64, Solved) {
            let (mass, ports) = self.balance(base, a, pressure, &fixed, &mut temperature, &mut x);
            let r = pressure * volume - mass * mixture.r(x) * temperature;
            let solved = Solved {
                holdings: Holdings {
                    mass,
                    burned: mass * x,
                    energy: mass * mixture.internal_energy(temperature, x),
                },
                temperature,
                ports,
            };
            (r, solved)
        };

        // The gas law closed to this part of `p V` is a solution.
        let closed = |pressure: f64, r: f64| r.abs() <= CLOSURE_TOLERANCE * pressure * volume;
        let start = (guess.mass * mixture.r(guess.burned_fraction) * guess.temperature / volume)
            .clamp(1.0, 1e9);
        let (mut p1, (mut r1, mut solved)) = (start, residual(start));
        // The residual rises with pressure at least as fast as `p V` does, so
        // `r / V` steps past the root and brackets it. The floor on the step
        // is for the rare stage where the pressure work makes that not so.
        let (mut p0, mut r0) = (p1, r1);
        let mut floor = 0.0;
        while r1.signum() == r0.signum() && !closed(p1, r1) {
            if !(1e-3..=1e11).contains(&p1) || !r1.is_finite() {
                return None;
            }
            (p0, r0) = (p1, r1);
            let step = (r0.abs() / volume).max(floor).min(0.5 * p0);
            p1 = if r0 > 0.0 { p0 - step } else { p0 + step };
            floor = 4.0 * step;
            (r1, solved) = residual(p1);
        }

        // Regula falsi with the Illinois correction.
        for _ in 0..100 {
            if closed(p1, r1) || (p1 - p0).abs() <= CLOSURE_TOLERANCE * p1.abs() {
                break;
            }
            let mut p = p1 - r1 * (p1 - p0) / (r1 - r0);
            if !(p > p0.min(p1) && p < p0.max(p1)) {
                p = 0.5 * (p0 + p1);
            }
            let (r, at_p) = residual(p);
            if r.signum() != r1.signum() {
                (p0, r0) = (p1, r1);
            } else {
                r0 *= 0.5;
            }
            (p1, r1, solved) = (p, r, at_p);
        }
        (solved.holdings.mass > 0.0).then_some(solved)
    }

    /// The mass the balances leave at a trial pressure, updating the
    /// temperature and burnt fraction that go with it.
    fn balance(
        &self,
        base: &Holdings,
        a: f64,
        pressure: f64,
        fixed: &Fixed,
        temperature: &mut f64,
        x: &mut f64,
    ) -> (f64, PortFlows) {
        let model = self.model;
        let mixture = &self.burn.mixture;
        let mut mass = base.mass;
        let mut ports = PortFlows::default();
        for _ in 0..20 {
            let gas = CylinderGas {
                pressure,
                temperature: *temperature,
                gas_constant: mixture.r(*x),
                gamma: mixture.gamma(*temperature, *x),
                enthalpy: mixture.enthalpy(*temperature, *x),
                burned_fraction: *x,
            };
            let intake = port_flux(fixed.intake_area, &self.ports.intake, &gas, mixture);
            let exhaust = port_flux(fixed.exhaust_area, &self.ports.exhaust, &gas, mixture);
            ports = PortFlows {
                intake: intake.mass_flow,
                exhaust: exhaust.mass_flow,
            };

            // Inflow brings the port's gas; outflow takes the cylinder's own.
            let (mut entering, mut burnt, mut heat, mut leaving) = (0.0, 0.0, 0.0, 0.0);
            for flux in [&intake, &exhaust] {
                if flux.mass_flow > 0.0 {
                    entering += flux.mass_flow;
                    burnt += flux.mass_flow * flux.burned_fraction;
                    heat += flux.mass_flow * flux.enthalpy;
                } else {
                    leaving -= flux.mass_flow;
                }
            }
            let held = base.mass + a * entering;
            let gone = a * leaving;
            mass = held - gone;
            if held <= 0.0 {
                break;
            }
            let released = mass.max(0.0) * (1.0 - self.latch.dilution) * self.burn_rate;
            let next_x = ((base.burned + a * (burnt + released)) / held).clamp(0.0, 1.0);

            let mut trial = CylinderState {
                theta: fixed.theta,
                temperature: *temperature,
                mass: mass.max(MASS_FLOOR),
                burned_fraction: next_x,
            };
            trial.sanitize();
            let state = ThermoState {
                cylinder: trial,
                knock_integral: 0.0,
                latch: *self.latch,
            };
            let w = model.woschni_velocity(
                fixed.theta,
                pressure,
                fixed.motored_pressure,
                self.omega,
                &state,
                self.burn,
            );
            let wall = model
                .heat
                .coefficient(&model.geometry, pressure, *temperature, w)
                * fixed.wall_area
                * (*temperature - model.heat.wall_temperature);
            let chemical =
                self.latch.fuel_mass * model.fuel_lhv * self.burn.efficiency * self.burn_rate;
            let supplied = base.energy + a * (heat + chemical - wall - pressure * fixed.swept);

            let r = mixture.r(next_x);
            let error = held * mixture.internal_energy(*temperature, next_x)
                + gone * r * *temperature
                - supplied;
            let change = error / (held * mixture.cv(*temperature, next_x) + gone * r);
            let settled = change.abs() <= 1e-9 * *temperature && (next_x - *x).abs() <= 1e-10;
            *temperature = (*temperature - change).clamp(1.0, 6000.0);
            *x = next_x;
            if settled {
                break;
            }
        }
        (mass, ports)
    }
}

// ---------------------------------------------------------------------------
// The RK4 solver
// ---------------------------------------------------------------------------

/// What one frame of integration did.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepReport {
    /// The schedule that was used.
    pub plan: StepPlan,
    /// Crank angle actually covered [rad].
    pub advanced: f64,
    /// True if the watchdog fired during the frame.
    pub watchdog_tripped: bool,
    /// True if the charge autoignited during the frame.
    pub knocked: bool,
    /// Peak cylinder pressure seen during the frame [Pa].
    pub peak_pressure: f64,
}

/// Explicit fourth-order Runge-Kutta integrator over crank-angle substeps.
///
/// Classic RK4 on `Y = [T, m, x_b, I]`:
///
/// ```text
/// k1 = f(t,        Y)
/// k2 = f(t + h/2,  Y + h/2 k1)
/// k3 = f(t + h/2,  Y + h/2 k2)
/// k4 = f(t + h,    Y + h k3)
/// Y' = Y + h/6 (k1 + 2 k2 + 2 k3 + k4)
/// ```
///
/// with `h = delta_theta / omega` and the stage angles advanced analytically.
/// Explicit RK4 is chosen over an implicit scheme deliberately: the stiffest
/// term here is the Wiebe peak, which a 1-degree step resolves comfortably, and
/// a fixed four-evaluation cost per substep is what makes the per-frame budget
/// in [`AdaptiveBudget`] predictable enough to be worth having.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Rk4Solver {
    /// Angular budget policy.
    pub budget: AdaptiveBudget,
    /// NaN/Inf watchdog.
    pub watchdog: Watchdog,
}

impl Rk4Solver {
    /// Builds a solver with a specific angular budget.
    pub fn new(budget: AdaptiveBudget) -> Self {
        Self {
            budget,
            watchdog: Watchdog::default(),
        }
    }

    /// Advances `dtheta` at shaft speed `omega`.
    ///
    /// The step is cut at every corner of the right-hand side inside it (see
    /// [`CylinderModel`]'s valve events and burn stages), so that no RK4 step
    /// straddles one. The latch is not re-read here; [`Self::step_frame`]
    /// does that at intake valve close.
    ///
    /// The crank angle is carried analytically, so this only integrates the four
    /// genuinely dynamic components.
    pub fn substep(
        &self,
        model: &CylinderModel,
        st: &ThermoState,
        omega: f64,
        dtheta: f64,
        ports: &PortConditions,
    ) -> ThermoState {
        self.advance(model, st, omega, dtheta, ports).0
    }

    /// [`Self::substep`], also returning the mass that crossed each valve [kg].
    fn advance(
        &self,
        model: &CylinderModel,
        st: &ThermoState,
        omega: f64,
        dtheta: f64,
        ports: &PortConditions,
    ) -> (ThermoState, PortFlows) {
        let mut moved = PortFlows::default();
        if omega.abs() < 1e-9 || dtheta == 0.0 {
            return (*st, moved);
        }
        let mut state = *st;
        let mut remaining = dtheta;
        loop {
            let corner = model.next_corner(&state.latch, state.cylinder.theta, remaining);
            let piece = corner.unwrap_or(remaining);
            // Pieces end on valve events, so a valve open at the middle of
            // one is open throughout it.
            let middle = wrap_cycle(state.cylinder.theta + 0.5 * piece);
            let breathing = model.valves.intake.effective_area(middle) > 0.0
                || model.valves.exhaust.effective_area(middle) > 0.0;
            let (next, mass) = if breathing {
                self.controlled_step(model, &state, omega, piece, ports, 0)
            } else {
                self.rk4_step(model, &state, omega, piece, ports)
            };
            state = next;
            moved.intake += mass.intake;
            moved.exhaust += mass.exhaust;
            if corner.is_none() {
                return (state, moved);
            }
            remaining -= piece;
        }
    }

    /// [`Self::implicit_step`], halved where the step is not resolved.
    ///
    /// Where the first stage lies further than [`STEP_TOLERANCE`] off the line
    /// across the step, which is just after a port pressure has moved with
    /// little gas in the cylinder, each half is treated the same way.
    #[allow(clippy::too_many_arguments)]
    fn controlled_step(
        &self,
        model: &CylinderModel,
        st: &ThermoState,
        omega: f64,
        dtheta: f64,
        ports: &PortConditions,
        depth: u32,
    ) -> (ThermoState, PortFlows) {
        let (next, moved, error) = self.implicit_step(model, st, omega, dtheta, ports);
        // A state gone non-finite has a NaN error and ends here too.
        if !(error > STEP_TOLERANCE && depth < MAX_HALVINGS) {
            return (next, moved);
        }
        let half = 0.5 * dtheta;
        let left = self.controlled_step(model, st, omega, half, ports, depth + 1);
        let right = self.controlled_step(model, &left.0, omega, half, ports, depth + 1);
        let moved = PortFlows {
            intake: left.1.intake + right.1.intake,
            exhaust: left.1.exhaust + right.1.exhaust,
        };
        (right.0, moved)
    }

    /// One step over an interval with a valve open, with no corner inside it.
    ///
    /// The flow through an orifice goes as the square root of the pressure
    /// across it, so near equal pressures its slope is unbounded, and with the
    /// piston near top dead centre the little gas there levels with the port in
    /// less than a substep. No explicit step is stable through that. This is
    /// Alexander's two-stage diagonally implicit Runge-Kutta (second order,
    /// L-stable) on the quantities the valves conserve: mass, burnt mass and
    /// internal energy. What crosses each valve is exactly the change in them.
    ///
    /// The third value is the step's error, for [`Self::controlled_step`]: how
    /// far the first stage lies from where a straight line from start to end
    /// puts it. It costs nothing, and like the method it is blind to a jump the
    /// L-stable step has already damped.
    fn implicit_step(
        &self,
        model: &CylinderModel,
        st: &ThermoState,
        omega: f64,
        dtheta: f64,
        ports: &PortConditions,
    ) -> (ThermoState, PortFlows, f64) {
        let h = dtheta / omega;
        let from = st.cylinder.theta;
        let burn = model.combustion_of(&st.latch);
        let burn_rate = if st.latch.fuel_mass > 0.0 {
            burn.increment(from, dtheta) / h
        } else {
            0.0
        };
        let flow = StageFlow {
            model,
            burn: &burn,
            latch: &st.latch,
            omega,
            ports,
            burn_rate,
        };
        let start = Holdings::of(&st.cylinder, &burn.mixture);
        let at = |fraction: f64| {
            let mut guess = st.cylinder;
            // The end of the step is read just inside it, as RK4's is.
            guess.theta = wrap_cycle(from + fraction * dtheta - CORNER_NUDGE.copysign(dtheta));
            guess
        };

        let gamma = SDIRK_GAMMA;
        let two_stages = || {
            let first = flow.solve(&start, gamma * h, at(gamma))?;
            // `y0 + (1 - gamma) h F(first)`, written without the fluxes.
            let base = start.towards(&first.holdings, (1.0 - gamma) / gamma);
            let second = flow.solve(&base, gamma * h, at(1.0))?;
            let moved = PortFlows {
                intake: h * ((1.0 - gamma) * first.ports.intake + gamma * second.ports.intake),
                exhaust: h * ((1.0 - gamma) * first.ports.exhaust + gamma * second.ports.exhaust),
            };
            let line = start.towards(&second.holdings, gamma);
            let error = first.holdings.distance(&line, &second, &burn.mixture);
            Some((second, moved, error))
        };
        // The second stage starts from an extrapolation, which can ask for more
        // gas than the ports could put back. Backward Euler cannot.
        let solved = two_stages().or_else(|| {
            let only = flow.solve(&start, h, at(1.0))?;
            let moved = PortFlows {
                intake: h * only.ports.intake,
                exhaust: h * only.ports.exhaust,
            };
            // With no second stage there is nothing to judge it by.
            Some((only, moved, f64::INFINITY))
        });

        let mut out = *st;
        out.cylinder.theta = wrap_cycle(from + dtheta);
        let Some((end, moved, error)) = solved else {
            // Nothing solves a non-finite state; the watchdog will see to it.
            out.cylinder.temperature = f64::NAN;
            return (out, PortFlows::default(), 0.0);
        };
        out.cylinder.mass = end.holdings.mass;
        out.cylinder.temperature = end.temperature;
        out.cylinder.burned_fraction = end.holdings.burned / end.holdings.mass.max(MASS_FLOOR);
        out.cylinder.sanitize();
        (out, moved, error)
    }

    /// One RK4 step over a sealed interval with no corner inside it.
    fn rk4_step(
        &self,
        model: &CylinderModel,
        st: &ThermoState,
        omega: f64,
        dtheta: f64,
        ports: &PortConditions,
    ) -> (ThermoState, PortFlows) {
        let h = dtheta / omega;
        // The end stages are taken a hair inside the step, so that each reads
        // its own side of a corner the step starts or ends on.
        let nudge = CORNER_NUDGE.copysign(dtheta);
        let from = st.cylinder.theta;
        let angles = [
            wrap_cycle(from + nudge),
            wrap_cycle(from + 0.5 * dtheta),
            wrap_cycle(from + dtheta - nudge),
        ];
        let combustion = model.combustion_of(&st.latch);
        let burn = model
            .burn_rates(&st.latch, angles, from, dtheta)
            .map(|rate| rate * omega);

        let stage = |base: &ThermoState, k: &Derivatives, frac: f64, theta: f64| -> ThermoState {
            let mut next = *base;
            next.cylinder.theta = theta;
            next.cylinder.temperature =
                (base.cylinder.temperature + frac * h * k.dtemperature).max(1.0);
            next.cylinder.mass = (base.cylinder.mass + frac * h * k.dmass).max(MASS_FLOOR);
            next.cylinder.burned_fraction =
                (base.cylinder.burned_fraction + frac * h * k.dburned).clamp(0.0, 1.0);
            next.knock_integral = (base.knock_integral + frac * h * k.dknock).max(0.0);
            next
        };

        let mut first = *st;
        first.cylinder.theta = angles[0];
        let k1 = model.derivatives_burning(&first, &combustion, omega, ports, burn[0]);
        let s2 = stage(st, &k1, 0.5, angles[1]);
        let k2 = model.derivatives_burning(&s2, &combustion, omega, ports, burn[1]);
        let s3 = stage(st, &k2, 0.5, angles[1]);
        let k3 = model.derivatives_burning(&s3, &combustion, omega, ports, burn[1]);
        let s4 = stage(st, &k3, 1.0, angles[2]);
        let k4 = model.derivatives_burning(&s4, &combustion, omega, ports, burn[2]);

        let weight = |a: f64, b: f64, c: f64, d: f64| h / 6.0 * (a + 2.0 * b + 2.0 * c + d);

        let mut out = *st;
        out.cylinder.theta = wrap_cycle(st.cylinder.theta + dtheta);
        out.cylinder.temperature += weight(
            k1.dtemperature,
            k2.dtemperature,
            k3.dtemperature,
            k4.dtemperature,
        );
        out.cylinder.mass += weight(k1.dmass, k2.dmass, k3.dmass, k4.dmass);
        out.cylinder.burned_fraction += weight(k1.dburned, k2.dburned, k3.dburned, k4.dburned);
        out.knock_integral += st
            .latch
            .end_gas_share(st.cylinder.burned_fraction, out.cylinder.burned_fraction)
            * weight(k1.dknock, k2.dknock, k3.dknock, k4.dknock);

        out.cylinder.sanitize();
        out.knock_integral = out.knock_integral.max(0.0);
        let moved = PortFlows {
            intake: weight(
                k1.ports.intake,
                k2.ports.intake,
                k3.ports.intake,
                k4.ports.intake,
            ),
            exhaust: weight(
                k1.ports.exhaust,
                k2.ports.exhaust,
                k3.ports.exhaust,
                k4.ports.exhaust,
            ),
        };
        (out, moved)
    }

    /// Advances one wall-clock frame, latching the cycle references and running
    /// the watchdog.
    ///
    /// `observer` is called after every substep with the freshly advanced state,
    /// the angle it started from and the mean flow through each valve over it,
    /// which is the mass the cylinder actually exchanged and not a sample of
    /// the flux,
    /// which is how the phase ring in
    /// [`engine_block`](super::engine_block) gets a crank-angle-resolved trace
    /// without the solver knowing anything about the ring.
    #[allow(clippy::too_many_arguments)]
    pub fn step_frame<F>(
        &mut self,
        model: &CylinderModel,
        st: &mut ThermoState,
        omega: f64,
        frame_dt: f64,
        ports: &PortConditions,
        env: &Environment,
        mut observer: F,
    ) -> StepReport
    where
        F: FnMut(&ThermoState, f64, PortFlows),
    {
        let plan = self.budget.plan(frame_dt, omega);
        let mut knocked = false;
        let mut peak_pressure = model.pressure(st);
        let mut tripped = false;

        for _ in 0..plan.substeps {
            let previous_theta = st.cylinder.theta;
            // The references are read from the charge as it stands at intake
            // valve close, part way through the substep that reaches it.
            let ivc = model.valves.intake.close_angle();
            let moved;
            if crossed(previous_theta, plan.dtheta, ivc) {
                let distance = wrap_cycle(ivc - previous_theta);
                // A hair behind the start wraps to nearly a whole cycle.
                let before = if distance < plan.dtheta {
                    distance
                } else {
                    0.0
                };
                let (reached, first) = self.advance(model, st, omega, before, ports);
                *st = reached;
                self.latch_cycle(model, st, omega);
                let (next, rest) = self.advance(model, st, omega, plan.dtheta - before, ports);
                *st = next;
                moved = PortFlows {
                    intake: first.intake + rest.intake,
                    exhaust: first.exhaust + rest.exhaust,
                };
            } else {
                (*st, moved) = self.advance(model, st, omega, plan.dtheta, ports);
            }

            // The exhaust valve cracking open ends the cycle's knock window.
            if crossed(previous_theta, plan.dtheta, model.valves.exhaust.open_angle) {
                st.knock_integral = 0.0;
            }

            if self.watchdog.guard(st, &model.geometry, &model.gas, env) {
                tripped = true;
            }

            let pressure = model.pressure(st);
            if pressure > peak_pressure {
                peak_pressure = pressure;
            }
            knocked |= st.is_knocking();

            let seconds = plan.dtheta / omega.abs();
            let mean = PortFlows {
                intake: moved.intake / seconds,
                exhaust: moved.exhaust / seconds,
            };
            observer(st, previous_theta, mean);
        }

        StepReport {
            plan,
            advanced: plan.dtheta * plan.substeps as f64,
            watchdog_tripped: tripped,
            knocked,
            peak_pressure,
        }
    }

    /// Latches the per-cycle references from the state trapped at IVC.
    fn latch_cycle(&self, model: &CylinderModel, st: &mut ThermoState, omega: f64) {
        st.latch = model.latch(&st.cylinder, omega);
        st.knock_integral = 0.0;
    }
}

/// Whether a step of `dtheta` starting at `from` passed through `target`.
///
/// Wrap-aware: the whole cycle is a circle, so "did we cross 20 degrees" has to
/// hold for a step running from 710 to 730 (= 10) degrees just as well.
pub fn crossed(from: f64, dtheta: f64, target: f64) -> bool {
    if dtheta <= 0.0 || dtheta >= CYCLE_ANGLE {
        return dtheta >= CYCLE_ANGLE;
    }
    // Half-open in `[from, from + dtheta)`, so consecutive steps tile the cycle
    // and a target trips exactly once per revolution.
    //
    // The tolerance is what makes that hold in floating point. A target sitting
    // a hair *behind* `from` wraps round to nearly a full cycle rather than to
    // the zero it really is, so it has to be folded back; and a target a hair
    // *under* `from + dtheta` must not fire on both this step and the next. One
    // band handles both: `eps` is scaled to the step so it stays meaningful
    // whether the solver is running 0.25-degree or 4-degree substeps.
    let phase = wrap_cycle(target - from);
    let eps = dtheta * 1e-9;
    phase < dtheta - eps || phase > CYCLE_ANGLE - eps
}

#[cfg(test)]
mod tests;
