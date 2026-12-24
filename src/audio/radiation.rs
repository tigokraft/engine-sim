//! What leaves the pipe: reflection, end correction and the radiated field.
//!
//! Every open end in an exhaust or intake system does three things at once, and
//! all three follow from one number — the mouth radius $a$.
//!
//! 1. **It reflects.** Long waves cannot see a hole a few centimetres across, so
//!    almost all of a low-frequency wave turns around and goes back down the
//!    pipe, inverted, because the mouth is very nearly a pressure release. Short
//!    waves walk straight out. The changeover sits at $ka = 1$, that is
//!    $$f_c = \frac{c}{2 \pi a}$$
//! 2. **It is longer than it looks.** The air just outside the mouth is dragged
//!    along by the wave inside it, so the pipe resonates as though it were
//!    $\delta$ metres longer: [`UNFLANGED_END_CORRECTION`] times the radius for
//!    a plain cut pipe, [`FLANGED_END_CORRECTION`] for one ending in a baffle.
//! 3. **It radiates.** What is not reflected leaves as sound, and a mouth small
//!    against the wavelength is a monopole: the far field goes as the *rate of
//!    change* of the volume it is pumping, so the radiated spectrum rises at
//!    +6 dB/octave below $f_c$ and flattens above it.
//!
//! The third point is the one that a lowpass on the tailpipe gets exactly
//! backwards. Inside the pipe the low end dominates; outside, it is the part
//! that never got out. Tilting the wrong way is the loudest single tell that a
//! note was synthesised rather than recorded, and it costs one filter to fix.

use crate::audio::filters::{speed_of_sound, OnePole};
use crate::physics::gas_duct::mouth_load::MouthLoad;

/// End correction of a plain, unbaffled open pipe, as a multiple of the radius [-].
///
/// Levine and Schwinger's exact result for the unflanged circular pipe in the
/// long-wave limit.
pub const UNFLANGED_END_CORRECTION: f64 = 0.6133;

/// End correction of a pipe ending in an infinite baffle, as a multiple of the
/// radius [-].
///
/// $8 / (3 \pi)$. A flanged mouth loads more air, so it is acoustically longer
/// than an unflanged one of the same bore — a tailpipe cut flush into a
/// bumper valance sits flat rather than sharp against one hanging free.
pub const FLANGED_END_CORRECTION: f64 = 0.8216;

/// First cross-mode cut-on of a circular duct, in units of the mouth corner [-].
///
/// A duct carries a plane wave alone only up to $ka = 1.8412$, the first zero of
/// $J_1'$; above it the (1,0) mode propagates, the field across the bore stops
/// being uniform, and a one-dimensional waveguide has nothing left to say. That
/// ceiling is $1.8412 / (2 \pi a) \cdot c$ — the mouth corner times this
/// number, since both are the same $ka$ measured at different values.
///
/// The radiated path is rolled off there. Not as a tone control: it is the edge
/// of the model's own validity, and above it the excitation the synth is
/// carrying — broadband noise generated at the port — is an extrapolation
/// rather than a prediction. Leaving it flat to Nyquist puts white noise
/// straight out of the tailpipe, which is neither what a pipe does nor what one
/// sounds like.
pub const DUCT_CUT_ON: f32 = 1.8412;

/// Fraction of a reflection that survives vortex shedding at a jet-forming
/// open end, for mean-flow Mach number `M` [-]:
///
/// ```text
/// |R| / |R_0| = (1 - M) / (1 + M)
/// ```
///
/// A pipe with gas *leaving* it does not reflect the way the same pipe at rest
/// does. The flow separates at the lip, and a wave arriving there does work on
/// the shear layer: it perturbs the point at which the jet sheds, the
/// perturbation rolls up into vorticity, and the vortex is convected away down
/// the jet and never comes back. The energy is gone from the acoustic field
/// without being radiated — Bechert's result, and the low-frequency limit of
/// Munt's solution for the jet-forming pipe.
///
/// The size of it is the whole reason an exhaust system does not ring. At rest
/// an open pipe reflects essentially everything below its radiation corner,
/// $|R| \to 1$, and a loop closed on two such ends is very nearly lossless: the
/// 0.008 dB a 60 mm mouth takes out of a 200 Hz wave leaves a ringdown measured
/// in seconds. At $M = 0.2$, which is what a tailpipe carries at full throttle,
/// the same bounce costs 3.5 dB. That is a ringdown of tens of milliseconds,
/// which is what a running engine actually sounds like, and it is why a pipe
/// with no flow through it sounds like a drainpipe and the same pipe with an
/// engine behind it does not.
///
/// The asymmetry is real and it is one-sided: it is *outflow* that sheds. Air
/// drawn *into* a bellmouth arrives without a shear layer to perturb, and an
/// intake keeps its reflection — which is why an induction system stays a
/// resonator at every throttle opening while the exhaust behind it does not.
#[inline]
pub fn vortex_reflection_factor(mach: f32) -> f32 {
    let m = mach.clamp(0.0, 1.0);
    (1.0 - m) / (1.0 + m)
}

/// Frequency above which vortex shedding stops absorbing [Hz]:
///
/// ```text
/// f_s = u / (2 pi a) = M c / (2 pi a) = M f_c
/// ```
///
/// The jet absorbs a wave by moving its separation point, and it can only do
/// that while the wave is slow against the time a disturbance takes to travel
/// the lip — Strouhal number $\omega a / u \lesssim 1$. Above that the shear
/// layer cannot follow, the shedding stops being coherent with the sound, and
/// the end goes back to reflecting the way a quiescent one does.
///
/// Written out, the corner is the mouth's own radiation corner
/// [`corner_hz`] scaled by the Mach number, because both are the same length
/// over the same radius — which is why this needs no constant of its own. It
/// also says the right thing about load: an engine on the throttle damps its
/// exhaust up into the midrange, and the same engine at idle damps only the
/// bottom of it and keeps some of the hollowness a pipe has at rest.
#[inline]
pub fn shear_corner_hz(mach: f32, corner_hz: f32) -> f32 {
    (mach.clamp(0.0, 1.0) * corner_hz).max(1.0)
}

/// Mouth radius the radiated level is expressed against [m].
///
/// A 60 mm tailpipe. The synth carries pressure normalised to
/// [`REFERENCE_BLOWDOWN`](crate::audio::dsp::REFERENCE_BLOWDOWN) rather than in
/// Pascals, so the geometric part of the radiation gain is likewise quoted
/// relative to a reference mouth at [`REFERENCE_DISTANCE`]: a wider pipe or a
/// closer listener is louder in the same proportion the monopole law says, and
/// the reference case comes out at unity instead of at some number of
/// microbars.
pub const REFERENCE_MOUTH_RADIUS: f32 = 0.030;

/// Distance from the mouth the radiated level is expressed at [m].
pub const REFERENCE_DISTANCE: f32 = 1.0;

/// Frequency the radiated level is expressed at [Hz].
///
/// The geometric part of the gain is not the whole normalisation, because the
/// transmission $(1 + R)$ is itself a function of frequency: it is unity above
/// the corner and falls at 6 dB/octave below it. Quoting the reference case at
/// the corner therefore quotes it an octave-count away from anywhere an engine
/// puts its energy — a 60 mm tailpipe corners near 3 kHz, and a four-cylinder
/// at idle fires at 28 Hz, seven octaves down and 42 dB into the tilt.
///
/// So the reference is taken at 100 Hz instead: the middle of the band an
/// exhaust actually occupies, low enough to be a firing order on a real engine
/// and high enough not to be a subsonic artefact. What it buys is that the
/// numbers leaving this module mean the same thing they did before the tilt
/// existed — a reference blowdown through a reference tailpipe still arrives
/// at unity — so every level calibrated against the exhaust elsewhere in the
/// synth still holds. Without it the whole exhaust path sits some 30 dB below
/// everything that does not pass through a mouth, and the note disappears
/// under the mechanical floor.
pub const REFERENCE_RADIATED_HZ: f32 = 100.0;

/// Gas the reference radiated level is quoted in: ratio of specific heats [-],
/// specific gas constant [J/(kg K)] and temperature [K].
///
/// Warm exhaust rather than ambient air, because the corner the reference is
/// measured against moves with the speed of sound and the reference ought to
/// describe a running engine. These fix the normalisation as a constant; they
/// do not constrain what any actual mouth is tuned to.
pub const REFERENCE_EXHAUST_GAS: (f32, f32, f32) = (1.33, 287.0, 900.0);

/// Transmitted fraction the reference mouth passes at [`REFERENCE_RADIATED_HZ`] [-].
///
/// $(1 + R)$ for the reference mouth in reference gas, which is what
/// [`radiation_gain`] divides out so the reference case comes to unity.
#[inline]
pub fn reference_transmission() -> f32 {
    let (gamma, gas_constant, temperature) = REFERENCE_EXHAUST_GAS;
    let corner = corner_hz(
        REFERENCE_MOUTH_RADIUS,
        speed_of_sound(gamma, gas_constant, temperature),
    );
    let x = REFERENCE_RADIATED_HZ / corner;
    x / (1.0 + x * x).sqrt()
}

/// Acoustic end correction $\delta$ of an open pipe [m].
///
/// Add it to the physical length before the transit delay is computed: a pipe
/// of length $L$ resonates at $c / (4 (L + \delta))$, not at $c / 4L$.
#[inline]
pub fn end_correction(radius: f64, flanged: bool) -> f64 {
    let factor = if flanged {
        FLANGED_END_CORRECTION
    } else {
        UNFLANGED_END_CORRECTION
    };
    factor * radius.max(0.0)
}

/// Frequency at which the mouth stops reflecting and starts radiating [Hz]:
///
/// ```text
/// f_c = c / (2 pi a)      (ka = 1)
/// ```
///
/// Below it the mouth is a mirror, above it a window. Note that it moves with
/// the gas: a hot pipe radiates from a corner a third higher than a cold one,
/// which is part of why an exhaust brightens as it warms.
#[inline]
pub fn corner_hz(radius: f32, speed_of_sound: f32) -> f32 {
    speed_of_sound / (std::f32::consts::TAU * radius.max(1e-4))
}

/// Geometric part of the radiation gain, relative to a reference mouth [-].
///
/// A source small against the wavelength radiates the rate of change of the
/// volume it pumps, $p(r) = \rho \dot{U} / (4 \pi r)$, and at an open end
/// $U = 2 A p^+ / (\rho c)$. The differentiation is already carried by the
/// transmission — see [`Mouth::step`] — which brings a factor $\omega_c = c/a$
/// with it, so what is left of the geometry is
///
/// ```text
/// A * omega_c / (2 pi r c) = (pi a^2) / (2 pi r a) = a / (2 r)
/// ```
///
/// Radius over distance, and nothing else: the area is in there, divided by the
/// radius the corner frequency brought along. Quoted against
/// [`REFERENCE_MOUTH_RADIUS`] at [`REFERENCE_DISTANCE`], for the reason given
/// there.
///
/// The geometry is only half of the normalisation. The transmission this gain
/// multiplies is itself frequency-dependent, so the reference is closed out at
/// [`REFERENCE_RADIATED_HZ`] as well — see there for why the corner is the
/// wrong place to quote it — by dividing through
/// [`reference_transmission`]. A reference blowdown through a reference
/// tailpipe then radiates at unity, which is what the rest of the synth is
/// levelled against.
#[inline]
pub fn radiation_gain(radius: f32, distance: f32) -> f32 {
    (radius.max(0.0) / distance.max(1e-3)) * (REFERENCE_DISTANCE / REFERENCE_MOUTH_RADIUS)
        / reference_transmission()
}

// ---------------------------------------------------------------------------
// The field of a solved mouth
// ---------------------------------------------------------------------------

/// `s (g1 + g2 s) / (1 + d1 s + d2 s^2)` with `s` in units of `c / a`, stepped
/// by the bilinear transform.
#[derive(Debug, Clone, Copy, Default)]
struct Field {
    b: [f32; 3],
    a: [f32; 2],
    x: [f32; 2],
    y: [f32; 2],
}

impl Field {
    /// Coefficients for `rate` samples in the time `a / c`, keeping the state.
    fn set(&mut self, rate: f64, [g1, g2]: [f64; 2], [d1, d2]: [f64; 2]) {
        let k = 2.0 * rate;
        let a0 = 1.0 + d1 * k + d2 * k * k;
        self.b =
            [g1 * k + g2 * k * k, -2.0 * g2 * k * k, g2 * k * k - g1 * k].map(|b| (b / a0) as f32);
        self.a = [2.0 - 2.0 * d2 * k * k, 1.0 - d1 * k + d2 * k * k].map(|a| (a / a0) as f32);
    }

    #[inline(always)]
    fn process(&mut self, x: f32) -> f32 {
        let y = self.b[0] * x + self.b[1] * self.x[0] + self.b[2] * self.x[1]
            - self.a[0] * self.y[0]
            - self.a[1] * self.y[1];
        self.x = [x, self.x[0]];
        self.y = [y, self.y[0]];
        y
    }
}

/// What a mouth with the [`MouthLoad`] radiates, per `a / r` of what drives it.
///
/// The load's real part is `x^2 (kappa + b a2 x^2)` over the square of its
/// denominator, `x = ka`, which is the square of the size of
///
/// ```text
/// H(s) = s (sqrt(kappa) + sqrt(b a2) s) / (1 + a1 s + a2 s^2)
/// ```
///
/// With `rho c` of the gas at the lip and `rho0 c0` of the air outside,
/// `p = sqrt(rho0 c0 rho c) (a / 2r) H u`, spread over a sphere of that air,
/// carries exactly the power `Re(Z) |U|^2` the load takes from the pipe. In cold
/// gas its long waves are the monopole `rho0 dU/dt / (4 pi r)` of an unflanged
/// mouth; in hot gas they are `(rho c0 / (rho0 c))^(1/2) m^(1/2)` of that, the
/// `m` of [`MouthLoad::heated`]. Given the wave arriving
/// instead of the velocity, `u = 2 p+ / (rho c (1 + zeta))`, the same field is
/// `H / (1 + zeta)`, a filter of the same order.
///
/// Returns the two filters' numerators and denominators, for the velocity and
/// for the arriving wave.
fn field_of(load: MouthLoad) -> ([f64; 2], [[f64; 2]; 2]) {
    let zeros = [load.kappa.sqrt(), (load.b() * load.a2).sqrt()];
    let flow = [load.a1, load.a2];
    let incident = [load.a1 + load.delta, load.a2 + load.b()];
    (zeros, [flow, incident])
}

// ---------------------------------------------------------------------------
// The mouth
// ---------------------------------------------------------------------------

/// An open end: the reflection back down the pipe and the sound that escapes.
///
/// # The reflection
///
/// The Levine–Schwinger result for an unflanged pipe is a transcendental
/// function of $ka$, and no one has to evaluate it per sample to get its
/// behaviour: $|R| \to 1$ below $ka = 1$, falling monotonically to zero above
/// it, with a phase that lags. A first-order fit does all of that,
///
/// ```text
/// R(s) = -1 / (1 + s / omega_c)
/// ```
///
/// a one-pole lowpass with the sign of the pressure-release boundary in front
/// of it. At DC it is exactly $-1$, which is what makes a pipe open at one end
/// resonate at a quarter wave rather than a half; by $f_c$ it is down 3 dB, and
/// an octave above that the mouth is letting most of the wave out instead of
/// sending it back.
///
/// Being exactly unity at DC, the mouth alone is not a contraction: a loop
/// closed on nothing but this would ring forever at zero frequency. Every
/// caller must supply the wall loss and the junction's own reflection
/// magnitude, both of which are strictly below one — see
/// [`ExhaustRunner`](crate::audio::filters::ExhaustRunner), which does.
///
/// # What escapes
///
/// Whatever does not come back has left, so the pressure handed to the outside
/// world is the transmitted part $(1 + R) p^+$. Written out, that fit is
///
/// ```text
/// 1 + R(s) = (s / omega_c) / (1 + s / omega_c)
/// ```
///
/// — a differentiator below the corner and unity above it. This is not a
/// coincidence to be improved on by differentiating a second time: the monopole
/// $\mathrm{d}/\mathrm{d}t$ and the mouth's transmission are the same filter,
/// because the same $ka$ that decides how much gets out decides how efficiently
/// what got out couples to the air. Hence +6 dB/octave below $f_c$, flat above,
/// and a low end that is weak *outside* the pipe however strong it is inside.
#[derive(Debug, Clone, Copy)]
pub struct Mouth {
    radius: f32,
    flanged: bool,
    /// Temperature of the gas in the mouth over the air's [K].
    excess: f64,
    sample_rate: f32,
    corner_hz: f32,
    gain: f32,
    reflection: OnePole,
    plane_wave: OnePole,
    /// Mean-flow Mach number of gas leaving the mouth [-].
    mach: f32,
    /// Reflection surviving vortex shedding below the shear corner [-].
    vortex: f32,
    /// Shelf state putting the shedding loss below the shear corner and not above.
    shear: OnePole,
    /// The radiated field, from the flow through the mouth and from a wave
    /// arriving at it.
    from_flow: Field,
    from_incident: Field,
}

impl Mouth {
    /// A mouth of radius `radius` [m] in gas carrying sound at `speed_of_sound`
    /// [m/s].
    ///
    /// `flanged` says whether the end is baffled, which changes nothing but how
    /// much air it drags along — see [`Mouth::end_correction`].
    pub fn new(sample_rate: f32, radius: f32, flanged: bool, speed_of_sound: f32) -> Self {
        let radius = radius.max(1e-4);
        let corner = corner_hz(radius, speed_of_sound);
        let mut mouth = Self {
            radius,
            flanged,
            excess: 0.0,
            sample_rate,
            corner_hz: corner,
            gain: radiation_gain(radius, REFERENCE_DISTANCE),
            reflection: OnePole::new(sample_rate, corner),
            plane_wave: OnePole::new(sample_rate, DUCT_CUT_ON * corner),
            mach: 0.0,
            vortex: 1.0,
            shear: OnePole::new(sample_rate, shear_corner_hz(0.0, corner)),
            from_flow: Field::default(),
            from_incident: Field::default(),
        };
        mouth.set_field();
        mouth
    }

    fn set_field(&mut self) {
        // Samples in `a / c`, which is `1 / (2 pi f_c)`.
        let rate = f64::from(self.sample_rate / self.corner_hz) / std::f64::consts::TAU;
        let load = MouthLoad::of(self.flanged).heated(self.excess);
        let (zeros, [flow, incident]) = field_of(load);
        self.from_flow.set(rate, zeros, flow);
        self.from_incident.set(rate, zeros, incident);
    }

    /// Gives the solved field the load of gas `excess` kelvin hotter than the
    /// air outside, keeping the filters' state. Call with [`Mouth::tune`].
    pub fn heat(&mut self, excess: f64) {
        self.excess = excess;
        self.set_field();
    }

    /// The pressure at [`REFERENCE_DISTANCE`] of a solved mouth [Pa], given
    /// its volume flow `Q` as `sqrt(rho0 c0 rho c) Q / 2A`, the air's `rho0 c0`
    /// and the lip's `rho c`: in cold gas the wave a pressure release would
    /// have had arriving [Pa]. The solver has already loaded the flow.
    #[inline(always)]
    pub(crate) fn radiate_flow(&mut self, wave: f32) -> f32 {
        self.from_flow.process(wave) * self.radius / REFERENCE_DISTANCE
    }

    /// The same for a wave [Pa] arriving at the mouth, which the load turns
    /// part of back. A wave in hot gas is given `sqrt(rho0 c0 / (rho c))` times
    /// over.
    #[inline(always)]
    pub(crate) fn radiate_incident(&mut self, incident: f32) -> f32 {
        self.from_incident.process(incident) * self.radius / REFERENCE_DISTANCE
    }

    /// The same mouth heard from `distance` metres away instead of from
    /// [`REFERENCE_DISTANCE`].
    pub fn at_distance(mut self, distance: f32) -> Self {
        self.gain = radiation_gain(self.radius, distance);
        self
    }

    /// Retunes the corner for the current speed of sound [m/s].
    ///
    /// Called at the control rate alongside every other gas-dependent
    /// coefficient. Click-free: a one-pole's state is its output, so moving the
    /// coefficient changes how fast it travels, never where it is.
    pub fn tune(&mut self, speed_of_sound: f32) {
        self.corner_hz = corner_hz(self.radius, speed_of_sound);
        self.reflection.set_cutoff(self.sample_rate, self.corner_hz);
        self.plane_wave
            .set_cutoff(self.sample_rate, DUCT_CUT_ON * self.corner_hz);
        self.shear
            .set_cutoff(self.sample_rate, shear_corner_hz(self.mach, self.corner_hz));
        self.set_field();
    }

    /// Sets the mean-flow Mach number of the gas leaving the mouth [-].
    ///
    /// Only outflow sheds, so a negative Mach — an intake drawing in — is
    /// clamped away and leaves the reflection where it found it. See
    /// [`vortex_reflection_factor`].
    pub fn set_mach(&mut self, mach: f32) {
        self.mach = mach.clamp(0.0, 1.0);
        self.vortex = vortex_reflection_factor(self.mach);
        self.shear
            .set_cutoff(self.sample_rate, shear_corner_hz(self.mach, self.corner_hz));
    }

    /// Mean-flow Mach number currently leaving the mouth [-].
    pub fn mach(&self) -> f32 {
        self.mach
    }

    /// Reflection magnitude surviving vortex shedding, below the shear corner [-].
    pub fn vortex_factor(&self) -> f32 {
        self.vortex
    }

    /// Frequency above which the shedding loss has fallen away [Hz].
    pub fn shear_corner_hz(&self) -> f32 {
        shear_corner_hz(self.mach, self.corner_hz)
    }

    /// Mouth radius [m].
    pub fn radius(&self) -> f32 {
        self.radius
    }

    /// Radiation corner as currently tuned [Hz].
    pub fn corner_hz(&self) -> f32 {
        self.corner_hz
    }

    /// Frequency above which the duct is no longer one-dimensional [Hz].
    pub fn cut_on_hz(&self) -> f32 {
        DUCT_CUT_ON * self.corner_hz
    }

    /// Length the pipe has to be lengthened by to account for this mouth [m].
    ///
    /// The air outside the mouth moves with the wave inside it, and that slug
    /// of air is part of the resonator: a pipe of length $L$ open at one end
    /// stands its fundamental at $c / (4 (L + \delta))$. On a 45 mm primary
    /// that is 14 mm, which is a percent of the length and therefore a percent
    /// of the pitch — small, but it is a systematic flat, and it is free.
    pub fn end_correction(&self) -> f32 {
        end_correction(self.radius as f64, self.flanged) as f32
    }

    /// Delay the reflection filter adds to a wave turning around here
    /// [samples].
    ///
    /// [`end_correction`](Self::end_correction) says how much longer than its
    /// machined length the pipe behaves; this says how much of that lengthening
    /// the reflection filter has already supplied on its own, because a
    /// one-pole lags as well as attenuates. A waveguide that adds the end
    /// correction to its length has to subtract this from its delay, or the
    /// mouth is counted twice and the pipe plays flat.
    pub fn phase_delay_samples(&self) -> f32 {
        self.reflection.phase_delay_samples()
    }

    /// Mouth area [m^2].
    pub fn area(&self) -> f32 {
        std::f32::consts::PI * self.radius * self.radius
    }

    /// Radiation gain currently in effect [-].
    pub fn gain(&self) -> f32 {
        self.gain
    }

    /// The wave that turns around and goes back down the pipe, given the one
    /// arriving at the mouth.
    #[inline(always)]
    pub fn reflect(&mut self, incident: f32) -> f32 {
        let acoustic = self.radiation_reflect(incident);
        self.shed(acoustic)
    }

    /// The reflection the radiation impedance alone would give, before the jet
    /// takes its share.
    #[inline(always)]
    fn radiation_reflect(&mut self, incident: f32) -> f32 {
        -self.reflection.process(incident)
    }

    /// Takes the vortex's share out of a reflection, below the shear corner.
    ///
    /// A shelf rather than a gain: `1 + (v - 1) H_lp(s)` is `v` at DC and unity
    /// well above the corner, which is the frequency dependence the Strouhal
    /// argument at [`shear_corner_hz`] demands.
    #[inline(always)]
    fn shed(&mut self, reflected: f32) -> f32 {
        reflected + (self.vortex - 1.0) * self.shear.process(reflected)
    }

    /// Both sides of the mouth at once, given the wave arriving at it.
    ///
    /// Returns `(reflected, radiated)`: the wave sent back down the pipe, and
    /// the sound that leaves it. The second is the first added to the incident
    /// wave — the transmission $(1 + R) p^+$ of the type docs — scaled by
    /// [`radiation_gain`] and rolled off above the duct's own cut-on, for the
    /// reason given at [`DUCT_CUT_ON`].
    #[inline(always)]
    pub fn step(&mut self, incident: f32) -> (f32, f32) {
        // The transmission is taken from the radiation reflection alone. What
        // the jet absorbs turns into vorticity and then into heat somewhere
        // downstream; it does not leave as sound, so it has no business in the
        // radiated term. Keeping it out is also what keeps `1 + R` the exact
        // highpass the monopole tilt is built on — fold the shedding loss in
        // and it stops being zero at DC, and the mouth starts radiating a
        // rumble that no open end produces.
        let acoustic = self.radiation_reflect(incident);
        let transmitted = (incident + acoustic) * self.gain;
        (self.shed(acoustic), self.plane_wave.process(transmitted))
    }

    /// Clears the filter state.
    pub fn reset(&mut self) {
        self.reflection.reset();
        self.plane_wave.reset();
        self.shear.reset();
        for field in [&mut self.from_flow, &mut self.from_incident] {
            (field.x, field.y) = ([0.0; 2], [0.0; 2]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::audio::filters::DelayLine;
    use std::f32::consts::TAU;

    const FS: f32 = 48_000.0;

    /// Ambient air, for tests that care about a number rather than about hot
    /// gas [m/s].
    const C: f32 = 343.0;

    /// Steady-state magnitude of a system driven by a sine at `hz` [-].
    ///
    /// Settles for a quarter of a second before it starts correlating, so what
    /// comes back is the response and not the transient on the way to it.
    fn magnitude_at(
        hz: f32,
        settle: usize,
        measure: usize,
        mut step: impl FnMut(f32) -> f32,
    ) -> f32 {
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for i in 0..settle + measure {
            let phase = TAU * hz * i as f32 / FS;
            let y = step(phase.sin());
            if i >= settle {
                re += y as f64 * phase.sin() as f64;
                im += y as f64 * phase.cos() as f64;
            }
        }
        (2.0 * (re * re + im * im).sqrt() / measure as f64) as f32
    }

    /// Over a sphere, a solved mouth radiates the power its load takes: of the
    /// flow through it `Re(Z) |U|^2`, of a wave arriving `1 - |R|^2`.
    #[test]
    fn the_radiated_power_is_what_the_load_takes() {
        let (radius, rate) = (0.053f32, 192_000.0f32);
        for flanged in [false, true] {
            for ka in [0.25f32, 0.5, 1.0, 2.0] {
                let hz = ka * C / (TAU * radius);
                let mut mouth = Mouth::new(rate, radius, flanged, C);
                let (mut flow, mut incident) = (0.0f64, 0.0f64);
                let n = 192_000;
                for i in 0..n {
                    let x = (std::f64::consts::TAU * f64::from(hz) * i as f64 / f64::from(rate))
                        .sin() as f32;
                    let (a, b) = (mouth.radiate_flow(x), mouth.radiate_incident(x));
                    if i >= n / 2 {
                        flow += f64::from(a * a) / f64::from(n / 2);
                        incident += f64::from(b * b) / f64::from(n / 2);
                    }
                }
                // Of an amplitude of one, `a / r` squared over two taken out.
                let unit = 0.5 * f64::from(radius * radius);
                let (re, im) = MouthLoad::of(flanged).impedance(f64::from(ka));
                let taken = 4.0 * re / ((1.0 + re).powi(2) + im * im);
                assert!(
                    (flow / (unit * re) - 1.0).abs() < 0.01,
                    "flanged {flanged}, ka {ka}: {} against {re}",
                    flow / unit
                );
                // `4 pi r^2 <p^2>` over `pi a^2 <p+^2>` of a unit wave.
                let share = 4.0 * incident / unit;
                assert!(
                    (share - taken).abs() < 0.01,
                    "flanged {flanged}, ka {ka}: {share} against {taken}"
                );
            }
        }
    }

    fn db(ratio: f32) -> f32 {
        20.0 * ratio.max(1e-12).log10()
    }

    #[test]
    fn reflection_falls_monotonically_through_ka_one() {
        let radius = 0.030;
        let corner = corner_hz(radius, C);
        let mut previous = f32::MAX;
        for octave in [-3i32, -2, -1, 0, 1, 2, 3] {
            let f = corner * 2.0f32.powi(octave);
            let mut mouth = Mouth::new(FS, radius, false, C);
            let magnitude = magnitude_at(f, 4_000, 8_000, |x| mouth.reflect(x));
            assert!(
                magnitude < previous,
                "|R| rose at {f:.0} Hz: {magnitude:.4} after {previous:.4}"
            );
            previous = magnitude;
            // Three octaves below the corner the mouth is a mirror; three
            // above, a window.
            match octave {
                -3 => assert!(magnitude > 0.98, "leaky at ka = 1/8: {magnitude:.4}"),
                0 => approx(magnitude, 1.0 / 2.0f32.sqrt(), 0.02),
                3 => assert!(
                    magnitude < 0.15,
                    "still reflecting at ka = 8: {magnitude:.4}"
                ),
                _ => {}
            }
        }
    }

    #[test]
    fn end_correction_lowers_the_pipe_fundamental() {
        // A pipe closed at one end and open at the other, built from nothing
        // but a round-trip delay and the mouth: no wall loss, no collector, so
        // the only thing that can move the resonance is the end condition.
        // The 0.95 is that missing wall loss, flat with frequency so it cannot
        // shift the peak, present so the loop settles inside the measurement.
        let length = 0.60;
        let radius = 0.020;
        let delta = end_correction(radius as f64, false) as f32;
        let round_trip = |acoustic: f32| 2.0 * acoustic / C * FS;

        let mut mouth = Mouth::new(FS, radius, false, C);
        let mut line = DelayLine::with_max_delay(round_trip(length + delta).ceil() as usize + 8);
        let delay = round_trip(length + delta);
        let mut resonance = |hz: f32| {
            mouth.reset();
            line.reset();
            magnitude_at(hz, 24_000, 24_000, |x| {
                let out = line.read(delay);
                line.push(x + 0.95 * mouth.reflect(out));
                out
            })
        };

        let uncorrected = C / (4.0 * length);
        let corrected = C / (4.0 * (length + delta));
        let mut peak = (0.0f32, 0.0f32);
        let mut hz = uncorrected * 0.85;
        while hz <= uncorrected * 1.05 {
            let m = resonance(hz);
            if m > peak.1 {
                peak = (hz, m);
            }
            hz += 0.1;
        }
        let measured = peak.0;

        // The claim: the pipe stands its fundamental where the corrected length
        // says, not where a tape measure says. Measured against both, the
        // corrected prediction is the better fit — and it must be, because the
        // air outside the mouth is part of the resonator.
        assert!(
            (measured - corrected).abs() < (measured - uncorrected).abs(),
            "measured {measured:.2} Hz is nearer c/4L ({uncorrected:.2}) than \
             c/4(L+delta) ({corrected:.2})"
        );
        // Within two percent of the corrected prediction. It sits a shade
        // below even that: the reflection fit lags as well as attenuates, and
        // that lag is more length again.
        assert!(
            (measured - corrected).abs() / corrected < 0.02,
            "measured {measured:.2} Hz against {corrected:.2} Hz"
        );
    }

    #[test]
    fn radiated_tilt_is_six_db_per_octave() {
        let radius = 0.030;
        let corner = corner_hz(radius, C);
        let radiated = |hz: f32| {
            let mut mouth = Mouth::new(FS, radius, false, C);
            magnitude_at(hz, 4_000, 8_000, |x| mouth.step(x).1)
        };

        // Well below the corner the mouth is a differentiator: an octave up is
        // 6 dB up, because a monopole radiates the rate of change of what it
        // pumps and not the amount.
        let low = radiated(corner / 32.0);
        let low_octave_up = radiated(corner / 16.0);
        approx(db(low_octave_up) - db(low), 6.02, 0.3);

        // Above it, everything gets out and the tilt is gone. Measured
        // between the corner and the duct's cut-on, which is where the flat
        // stretch lives: 0.58 of an octave, over which a differentiator would
        // still be climbing 3.5 dB.
        let flat_low = radiated(corner * 1.2);
        let flat_high = radiated(corner * 1.8);
        assert!(
            (db(flat_high) - db(flat_low)).abs() < 1.0,
            "still tilting above the corner: {:.2} dB",
            db(flat_high) - db(flat_low)
        );
    }

    #[test]
    fn a_wider_mouth_radiates_more_low_end() {
        let narrow = 0.025;
        let wide = 2.0 * narrow;
        // Doubling the radius drops the corner by an octave: ka = 1 arrives at
        // half the frequency.
        approx(corner_hz(wide, C), corner_hz(narrow, C) / 2.0, 1e-3);

        // A decade below either corner, where both are still mirrors, the wide
        // mouth is 12 dB louder: 6 dB for a corner an octave lower, and 6 dB
        // again for a mouth twice the size.
        //
        // To within a decibel, not to within a tenth. The reflection is a
        // sampled one-pole placed by its pole rather than by its -3 dB point,
        // and that costs a fraction of a decibel of transmission at the bottom
        // — more for the narrow mouth, whose corner is a larger fraction of the
        // sample rate, which is why the measured difference runs a little over
        // the analytic one.
        let hz = corner_hz(wide, C) / 10.0;
        let level = |radius: f32| {
            let mut mouth = Mouth::new(FS, radius, false, C);
            magnitude_at(hz, 4_000, 8_000, |x| mouth.step(x).1)
        };
        approx(db(level(wide)) - db(level(narrow)), 12.04, 1.0);
    }

    #[test]
    fn outflow_sheds_the_reflection_by_one_minus_m_over_one_plus_m() {
        // Bechert's result at the jet-forming end: a wave arriving where the
        // flow separates does work on the shear layer and gets (1-M)/(1+M) of
        // itself back. Measured well below the shear corner, where the
        // absorption is fully in effect.
        let radius = 0.030;
        for mach in [0.0f32, 0.05, 0.1, 0.2, 0.4] {
            let mut quiescent = Mouth::new(FS, radius, false, C);
            let mut flowing = Mouth::new(FS, radius, false, C);
            flowing.set_mach(mach);
            // A tenth of the shear corner, or of the radiation corner when the
            // flow is stopped and there is no shear corner to speak of.
            let hz = (0.1 * flowing.shear_corner_hz()).max(5.0);
            let still = magnitude_at(hz, 24_000, 24_000, |x| quiescent.reflect(x));
            let shed = magnitude_at(hz, 24_000, 24_000, |x| flowing.reflect(x));
            let expected = vortex_reflection_factor(mach);
            approx(shed / still, expected, 0.03);
        }
    }

    #[test]
    fn the_shedding_stops_above_the_shear_corner() {
        // The jet can only absorb while the wave is slow against the time a
        // disturbance takes to cross the lip. Two octaves above `u / 2 pi a`
        // the end reflects the way a quiescent one does.
        let mut mouth = Mouth::new(FS, 0.030, false, C);
        mouth.set_mach(0.2);
        let corner = mouth.shear_corner_hz();
        let mut quiescent = Mouth::new(FS, 0.030, false, C);

        let ratio_at = |hz: f32, flowing: &mut Mouth, still: &mut Mouth| {
            let a = magnitude_at(hz, 24_000, 24_000, |x| flowing.reflect(x));
            let b = magnitude_at(hz, 24_000, 24_000, |x| still.reflect(x));
            a / b
        };
        let low = ratio_at(corner / 8.0, &mut mouth, &mut quiescent);
        let high = ratio_at(corner * 8.0, &mut mouth, &mut quiescent);
        assert!(
            (low - vortex_reflection_factor(0.2)).abs() < 0.03,
            "below the corner the jet should take its full share: {low:.3}"
        );
        assert!(
            high > 0.9,
            "above the corner the jet is still absorbing: {high:.3}"
        );
    }

    #[test]
    fn what_the_jet_absorbs_does_not_leave_as_sound() {
        // The shedding loss is heat, not radiation. It belongs on the wave that
        // goes back down the pipe and nowhere else — put it on the transmitted
        // side as well and `1 + R` stops being zero at DC, and the mouth starts
        // radiating a rumble no open end produces.
        let radiated = |mach: f32| {
            let mut mouth = Mouth::new(FS, 0.030, false, C);
            mouth.set_mach(mach);
            magnitude_at(20.0, 24_000, 24_000, |x| mouth.step(x).1)
        };
        let still = radiated(0.0);
        let flowing = radiated(0.4);
        approx(flowing / still, 1.0, 1e-3);
    }

    fn approx(value: f32, expected: f32, tolerance: f32) {
        assert!(
            (value - expected).abs() <= tolerance,
            "{value} is not within {tolerance} of {expected}"
        );
    }
}
