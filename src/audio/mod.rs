//! Real-time procedural engine audio.
//!
//! The engine note here is not sampled, looped, or crossfaded between recorded
//! layers. Every sample is synthesised from the state of the thermodynamic
//! solver in [`crate::physics`], which means the sound is a consequence of the
//! simulation rather than an illustration of it: a lean cylinder, a cold pipe,
//! or a shift cut change the waveform because they change the physics that
//! produced it.
//!
//! - [`dsp`] — the synthesis voice, and the [`dsp::EngineSnapshot`] contract
//!   between the two threads.
//! - [`gas_live`] — the gas solver's exhaust on a thread of its own.
//! - [`filters`] — biquads, delay lines and the gas-dynamic formulas that tune
//!   them.
//! - [`radiation`] — what an open end does: reflect, lengthen, and radiate.
//! - [`stream`] — the `cpal` output stream and the lock-free queue feeding it.
//! - [`structure`] — the block as a radiating body, not as an EQ on the bus.
//!
//! # Wiring it up
//!
//! ```no_run
//! use rust_engine_sim::audio::{EngineAudio, EngineControls, SnapshotSource, SynthConfig};
//! use rust_engine_sim::environment::Environment;
//! use rust_engine_sim::physics::engine_block::EngineBlock;
//!
//! let mut block = EngineBlock::cross_plane_v8(Environment::default());
//! // The stream replaces `sample_rate` with whatever the device negotiates.
//! let mut config = SynthConfig::from_block(&block, 48_000.0);
//! // Heard from outside, so the car stands round the engine.
//! config.car_around_engine = true;
//! let mut audio = EngineAudio::start(config)?;
//! let mut source = SnapshotSource::new(&block);
//!
//! let (dt, rpm) = (1.0 / 240.0, 3_000.0);
//! loop {
//!     block.update(dt, rpm);
//!     audio.push(source.sample(&block, rpm, dt, EngineControls::wide_open()));
//!     std::thread::sleep(std::time::Duration::from_secs_f64(dt));
//! }
//! # Ok::<(), anyhow::Error>(())
//! ```
//!
//! # Forced induction
//!
//! A fitted turbo is real physics — see
//! [`crate::physics::intake::ForcedInduction`] and `docs/TURBO_PLAN.md`'s
//! TB3 through TB6 — solved on [`EngineBlock::forced_induction`] the same way
//! every other station in the block is. [`SnapshotSource::sample`] reads the
//! shaft speed, blade count, compressor work, surge state, blow-off flow and
//! wastegate movement straight off it each frame; [`Induction`] carries only
//! what is left to choose — the mix level and colour of each layer — and is
//! what a caller passes to both [`SnapshotSource::with_induction`] and
//! [`SynthConfig::with_induction`]. Leave it out, as the example above does,
//! and the engine is naturally aspirated and silent between firings; fit
//! [`Induction::Turbocharged`] with no hardware on the block and it is a
//! silent turbo — voiced, but with nothing driving the voice.
//!
//! # Where the split falls
//!
//! The physics thread owns *what the engine is doing*; the audio thread owns
//! *when each event lands*. [`SnapshotSource`] is the seam. It reads the block's
//! phase ring at the exhaust valve opening angle — which is available regardless
//! of where the master cylinder currently sits, because the ring stores a whole
//! cycle — and packages the handful of scalars the synth needs.

pub mod car_body;
pub mod dsp;
pub mod filters;
pub mod gas_force;
pub mod gas_live;
pub mod gas_path;
pub(crate) mod gas_source;
pub mod ground;
pub mod impacts;
pub mod intake_voice;
pub mod listening;
pub mod propagation;
pub mod radiation;
pub mod reflections;
pub mod room;
pub mod stream;
pub mod structure;
pub mod wall_noise;
pub mod waveguide;

pub use dsp::{
    BlowOffVoicing, CentrifugalVoicing, CylinderTap, EngineSnapshot, EngineSynth, ImpulsiveSpec,
    MechanicalSpec, RootsVoicing, SourceRate, SynthConfig, TurboVoicing, WastegateVoicing,
    MAX_CYLINDERS,
};
pub use filters::MufflerGeometry;
pub use propagation::{
    Aperture, AperturePath, AperturePositions, Listener, PropagationModel, PropagationSource,
    SourceOverride,
};
pub use stream::{
    AudioScope, AudioSettings, AudioStats, EngineAudio, StreamInfo, PREFERRED_SAMPLE_RATE,
};
pub use structure::StructuralSpec;

use crate::audio::impacts::ValveSize;
use crate::physics::compressor::MapRegion;
use crate::physics::cylinder::{wrap_cycle, CYCLE_ANGLE};
use crate::physics::engine_block::EngineBlock;

// ---------------------------------------------------------------------------
// Driver inputs
// ---------------------------------------------------------------------------

/// What the driver is asking for, as far as the audio path is concerned.
///
/// The 0D block does not model a throttle plate or an ignition cut — it is given
/// a speed and solves the cycle. These are the two inputs the *sound* needs that
/// the solver does not currently carry, so they are supplied alongside it rather
/// than inferred from it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineControls {
    /// Throttle position, `0..=1` [-].
    pub throttle: f64,
    /// Whether ignition is cut this frame (upshift cut, launch limiter, overrun).
    pub spark_cut: bool,
    /// Whether the active exhaust cutout flap is open.
    pub exhaust_cutout: bool,
    /// Whether anti-lag is active.
    pub anti_lag: bool,
    /// Tooth-mesh frequency of the starter pinion against the ring gear [Hz].
    ///
    /// Zero whenever the pinion is out, which is every frame of every engine
    /// that is running — so this is the only field here that is normally zero
    /// and occasionally not, rather than the other way round. It carries both
    /// the pitch and the fact that there is anything to hear:
    /// [`Starter::whine_hz`](crate::physics::control::Starter::whine_hz)
    /// returns zero for a pinion out of mesh rather than a frequency nobody is
    /// listening to, because a starter is not faded out when the engine
    /// catches. It is physically thrown out of the gear it was singing with.
    pub starter_hz: f64,
}

impl Default for EngineControls {
    /// Closed throttle, ignition live.
    fn default() -> Self {
        Self {
            throttle: 0.0,
            spark_cut: false,
            exhaust_cutout: false,
            anti_lag: false,
            starter_hz: 0.0,
        }
    }
}

impl EngineControls {
    /// Full throttle, ignition live.
    pub fn wide_open() -> Self {
        Self {
            throttle: 1.0,
            spark_cut: false,
            exhaust_cutout: false,
            anti_lag: false,
            starter_hz: 0.0,
        }
    }

    /// Throttle held open with the spark cut — the condition that makes pops.
    pub fn on_the_limiter(throttle: f64) -> Self {
        Self {
            throttle: throttle.clamp(0.0, 1.0),
            spark_cut: true,
            exhaust_cutout: false,
            anti_lag: false,
            starter_hz: 0.0,
        }
    }

    /// Sets whether the active exhaust cutout flap is open.
    pub fn with_exhaust_cutout(mut self, open: bool) -> Self {
        self.exhaust_cutout = open;
        self
    }

    /// Sets whether anti-lag is active.
    pub fn with_anti_lag(mut self, enabled: bool) -> Self {
        self.anti_lag = enabled;
        self
    }
}

// ---------------------------------------------------------------------------
// Turbocharger
// ---------------------------------------------------------------------------

// `Induction` now lives in `crate::physics::intake`: it describes hardware
// (TB3 gives the physics its own real compressor and turbine), not a sound,
// and the voicing types below hang off it rather than the other way round.
// Re-exported here so every existing `audio::Induction` caller keeps
// compiling — see `docs/TURBO_PLAN.md`'s TB3.
pub use crate::physics::intake::Induction;

// ---------------------------------------------------------------------------
// Physics to snapshot
// ---------------------------------------------------------------------------

/// Turns an [`EngineBlock`] into the snapshots the audio thread consumes.
///
/// Stateless: every value, including the turbo's, is read straight out of the
/// block each frame — see `docs/TURBO_PLAN.md`'s TB6, which retired the
/// standalone audio-side shaft this used to carry.
#[derive(Debug, Clone)]
pub struct SnapshotSource {
    /// Exhaust valve opening angle in cycle coordinates [rad].
    evo_angle: f64,
    /// Rotating assembly inertia [kg m^2].
    inertia: f64,
}

impl SnapshotSource {
    /// Builds a source for a naturally aspirated block, reading its valve timing.
    pub fn new(block: &EngineBlock) -> Self {
        Self::with_induction(block, Induction::NaturallyAspirated)
    }

    /// Builds a source for a block breathing a particular way.
    ///
    /// `induction` no longer feeds the turbo — that state now comes straight
    /// off `block.forced_induction` each [`Self::sample`] — but is still
    /// taken here for symmetry with [`SynthConfig::with_induction`], which a
    /// caller pairs this with, and in case a future induction carries other
    /// snapshot-shaping state.
    pub fn with_induction(block: &EngineBlock, _induction: Induction) -> Self {
        Self {
            evo_angle: block.table_origin(),
            inertia: 0.25,
        }
    }

    /// Sets the rotating assembly inertia [kg m^2].
    pub fn with_inertia(mut self, inertia: f64) -> Self {
        self.inertia = inertia.max(1e-3);
        self
    }

    /// Rotating assembly inertia [kg m^2].
    pub fn inertia(&self) -> f64 {
        self.inertia
    }

    /// The exhaust valve opening angle this source samples at [rad].
    pub fn evo_angle(&self) -> f64 {
        self.evo_angle
    }

    /// The real hardware behind the audio voice, if the block carries any —
    /// whichever unit is drawing the most compressor work this instant, so a
    /// spun-down unit on a multi-turbo engine cannot silence one that is
    /// genuinely spooled. There is only one whistle voice regardless of how
    /// many turbos are fitted; see `docs/TURBO_PLAN.md`'s TB6.
    fn primary_turbo(block: &EngineBlock) -> Option<&crate::physics::intake::ForcedInduction> {
        block
            .forced_induction
            .iter()
            .map(|unit| &unit.hardware)
            .max_by(|a, b| a.compressor_power().total_cmp(&b.compressor_power()))
    }

    /// Whether a turbo is fitted.
    pub fn has_turbo(&self, block: &EngineBlock) -> bool {
        !block.forced_induction.is_empty()
    }

    /// Current shaft speed [rev/min], or zero with no turbo fitted.
    pub fn turbo_shaft_rpm(&self, block: &EngineBlock) -> f64 {
        Self::primary_turbo(block).map_or(0.0, |hardware| hardware.shaft.shaft_rpm())
    }

    /// How far past the surge line the compressor is sitting, or zero with
    /// none fitted or none surging.
    pub fn turbo_surge(&self, block: &EngineBlock) -> f64 {
        Self::primary_turbo(block).map_or(0.0, |hardware| hardware.surge_severity())
    }

    /// Reads one frame of state.
    ///
    /// `dt`, the wall-clock frame length the block was just advanced by, is
    /// no longer used here — the turbo shaft it used to drive is now real
    /// physics, integrated at the block's own `dt` inside
    /// [`EngineBlock::update`] rather than a second time in the audio path
    /// (see `docs/TURBO_PLAN.md`'s TB6) — but it stays in the signature
    /// rather than rippling a parameter's removal through every caller.
    pub fn sample(
        &mut self,
        block: &EngineBlock,
        rpm: f64,
        _dt: f64,
        controls: EngineControls,
    ) -> EngineSnapshot {
        // The state at EVO, not the state right now. The phase ring holds a full
        // cycle, so the conditions at the exhaust valve's opening are available
        // no matter where the master cylinder happens to be in its stroke — and
        // that is the pressure that actually drives the blowdown pulse.
        let at_evo = block.ring.sample(self.evo_angle);

        let banks = block.exhaust_banks.len().max(1) as f64;
        let mut manifold_pressure = 0.0;
        let mut manifold_temperature = 0.0;
        for bank in &block.exhaust_banks {
            manifold_pressure += bank.port_pressure();
            manifold_temperature += bank.plenum.temperature;
        }
        manifold_pressure /= banks;
        manifold_temperature /= banks;

        // Fuel that reaches the exhaust unburnt.
        //
        // The solver has no ignition switch: its Wiebe profile fires on every
        // cycle, and the charge is fully burned (`x_b = 1`) by the time the
        // exhaust valve opens, so a snapshot taken straight from the ring always
        // reports zero unburnt fuel. A spark cut therefore has to be applied
        // here, at the boundary, by reading the same trapped charge as though it
        // had never lit — which is exactly what a cut does to it. The mass and
        // its timing are still the solver's; only the burn fraction is
        // overridden.
        //
        let tip_in = if block.ecu.dfco_tip_in {
            block.ecu.tip_in_fuel_mass
        } else {
            0.0
        };
        let limiter_spark = block.ecu.active_cut == crate::physics::control::LimiterCut::Spark;
        let limiter_fuel = block.ecu.active_cut == crate::physics::control::LimiterCut::Fuel;
        // A compression-ignition engine has no coil, so nothing can cut its
        // spark — not the limiter, not the driver holding the two-step. The
        // only way to stop it firing is to stop fuelling it, and a cylinder
        // that never got any fuel has none to send out unburnt. That is why a
        // diesel does not pop on a lift and does not bang off its limiter.
        // A cold misfire arrives here the same way a cut does, and for the same
        // reason: the solver's charge is fuelled, the ECU knows the flame never
        // propagated, and what leaves the exhaust valve is the whole of it.
        let has_spark = block.model.combustion.is_spark_ignited();
        let spark_cut = has_spark
            && (controls.spark_cut
                || block.ecu.dfco_tip_in
                || limiter_spark
                || block.ecu.misfiring)
            && !limiter_fuel;

        // The blowdown driver per cylinder, off the solved pressure: a cylinder
        // that did not burn already reads low. Clamped at zero because a
        // negative difference means the manifold is momentarily above the
        // cylinder — reverse flow, which is a scavenging event, not an acoustic
        // excitation.
        let mut blowdown_delta = [0.0f32; MAX_CYLINDERS];
        for (i, cyl) in block
            .firing
            .cylinders
            .iter()
            .enumerate()
            .take(MAX_CYLINDERS)
        {
            let bank = (cyl.bank as usize) % block.exhaust_banks.len().max(1);
            let manifold_p = block
                .exhaust_banks
                .get(bank)
                .map_or(manifold_pressure, |b| b.port_pressure());
            let evo_p = block.cylinder_evo_pressure(i);
            blowdown_delta[i] = (evo_p - manifold_p).max(0.0) as f32;
        }

        // Instantaneous induction flux summed over the cylinders that are
        // actually drawing. This is a *sum of instants*, not a cycle average:
        // the intake roar is made by the individual gulps, so the value that
        // drives it has to keep their peaks.
        let mut cylinder_intake_flow = [0.0f32; MAX_CYLINDERS];
        let mut intake_mass_flow = 0.0f64;
        for (i, slot) in cylinder_intake_flow
            .iter_mut()
            .take(block.firing.len())
            .enumerate()
        {
            let flow = block.sample_of(i).intake_flow.max(0.0);
            *slot = flow as f32;
            intake_mass_flow += flow;
        }

        // Heat stops where the exhaust valve opens now, which a turned or
        // switched cam moves off the angle the cycle tables are cut at.
        let at_opening = block.ring.sample(block.model.valves.exhaust.open_angle);
        let burned_at_evo = if spark_cut {
            0.0
        } else {
            at_opening.burned_fraction
        };
        let dead_plug_count = (0..block.firing.len())
            .filter(|&i| !block.ecu.is_spark_ok(i) && block.ecu.is_fuel_ok(i))
            .count();
        let dead_plug_fuel = if spark_cut || limiter_fuel {
            0.0
        } else {
            let total = block.firing.len().max(1);
            let unburnt_charge = block.model.trapped_fuel_mass(at_evo.mass, 0.0);
            (unburnt_charge / total as f64) * dead_plug_count as f64
        };
        let anti_lag_active = (controls.anti_lag
            || block.ecu.is_anti_lag_active(controls.throttle, rpm))
            && controls.throttle < 0.20
            && rpm >= 2_000.0;
        let anti_lag_fuel = if anti_lag_active { 25.0e-6 } else { 0.0 };
        let unburnt_fuel_mass = block
            .model
            .trapped_fuel_mass(at_opening.mass, burned_at_evo)
            + tip_in
            + dead_plug_fuel
            + anti_lag_fuel;
        let manifold_temperature = if anti_lag_active {
            manifold_temperature.max(1_050.0)
        } else {
            manifold_temperature
        };

        let (gamma, gas_constant) = block
            .exhaust_banks
            .first()
            .map(|bank| (bank.plenum.gamma, bank.plenum.gas_constant))
            .unwrap_or((1.33, 287.0));

        // Friction mean effective pressure, straight off the same Chen-Flynn
        // correlation the solver bills the crankshaft for. It is the block's own
        // estimate of what it is spending on itself, and every term in it —
        // bearing shear, ring drag, windage, the valvetrain — is also a noise
        // source, which is what the audio thread uses it for.
        let peak_pressure = block.ring.peak_pressure();
        let friction_mep = block.friction.fmep(
            peak_pressure,
            block.model.geometry.mean_piston_speed(rpm.abs()),
            block.thermal.oil_temperature(),
        );

        // An atmospheric engine, or one with every unit idle, reports a dead
        // shaft, which is what silences the whistle and the flutter
        // downstream. Real state throughout — see `docs/TURBO_PLAN.md`'s TB6.
        let turbo = Self::primary_turbo(block);
        let turbo_rpm = turbo.map_or(0.0, |hardware| hardware.shaft.shaft_rpm());
        let turbo_blade_count = turbo.map_or(0, |hardware| hardware.compressor_map.blade_count());
        let turbo_compressor_power = turbo.map_or(0.0, |hardware| hardware.compressor_power());
        let turbo_surging =
            turbo.is_some_and(|hardware| hardware.last_map_region() == MapRegion::Surge);
        let turbo_surge_severity = turbo.map_or(0.0, |hardware| hardware.surge_severity());
        let turbo_blow_off_flow = turbo.map_or(0.0, |hardware| hardware.last_blow_off_flow());
        let turbo_wastegate_open_fraction =
            turbo.map_or(0.0, |hardware| hardware.wastegate_open_fraction());

        // Only a spark engine knocks: a diesel's charge is meant to light
        // itself, and the integral passing one there is its combustion starting.
        let knock_intensity = if block.model.combustion.is_spark_ignited() {
            (block.master.knock_integral - 1.0).max(0.0) as f32
        } else {
            0.0
        };
        let bore = block.model.geometry.bore as f32;
        let peak_cylinder_pressure = if controls.spark_cut {
            0.0
        } else {
            peak_pressure as f32
        };

        // The cycle itself, downsampled off the phase ring and cut at EVO. This
        // is what the audio thread plays back at crank rate instead of
        // synthesising a pulse shape: the blowdown edge, the exhaust stroke and
        // the induction gulp are the solver's own curves, so an engine with a
        // different cam sounds different without a constant anywhere saying so.
        let cylinder_pressure = block.ring.downsample_from(self.evo_angle, |s| s.pressure);
        // The ring carries port flux positive *into* the cylinder. The exhaust
        // side is flipped so that positive means "leaving through the port",
        // which is the direction the runner sees, and left signed: gas pushed
        // back through an open valve is a real event, not a shut port.
        let exhaust_port_flow = block
            .ring
            .downsample_from(self.evo_angle, |s| -s.exhaust_flow);
        let intake_port_flow = block
            .ring
            .downsample_from(self.evo_angle, |s| s.intake_flow.max(0.0));
        // Valve lift is a pure function of crank angle, so it needs no ring —
        // but it needs the *same* cut and the same box average as the tables
        // that do, or the port opens at a different instant from the pulse that
        // leaves through it. These are the boundary conditions at the head of
        // every runner in both networks; without them a runner is a pipe with a
        // rigid plug in the end of it, which reflects everything and rings.
        let valves = block.model.valves;
        let exhaust_valve_area = crate::physics::engine_block::PhaseRing::downsample_angles_from(
            self.evo_angle,
            |theta| valves.exhaust.effective_area(theta),
        );
        let intake_valve_area = crate::physics::engine_block::PhaseRing::downsample_angles_from(
            self.evo_angle,
            |theta| valves.intake.effective_area(theta),
        );
        // What is behind those valves when they open. Also a pure function of
        // crank angle, cut and averaged the same way, because a boundary
        // condition made of two tables that disagree about where the cycle
        // starts is worse than either of them alone.
        let geometry = block.model.geometry;
        let cylinder_volume = crate::physics::engine_block::PhaseRing::downsample_angles_from(
            self.evo_angle,
            |theta| geometry.safe_volume(theta),
        );

        // The exhaust section by section. Each primary is at the temperature its
        // own wall has let its gas reach, so an engine whose header is still
        // cold resonates low and climbs as it warms — and the collector and the
        // tailpipe, further down the gradient, are cooler again.
        let mut primary_temperature = [0.0f32; MAX_CYLINDERS];
        for (i, slot) in primary_temperature.iter_mut().enumerate() {
            *slot = block.thermal.exhaust.primary_gas(i) as f32;
        }

        let n_cylinders = block.firing.len().max(1) as f64;
        let cycle_work =
            block.cylinder_mean(|ring| ring.indicated_work(block.crankcase_pressure)) * n_cylinders;
        let mean_indicated_torque = cycle_work / crate::physics::cylinder::CYCLE_ANGLE;

        let mut burn_shift = [0.0f32; MAX_CYLINDERS];
        let mut burn_scale = [1.0f32; MAX_CYLINDERS];
        for i in 0..block.firing.len().min(MAX_CYLINDERS) {
            // A disabled cylinder has no burn to move.
            if !block.is_cylinder_live(i) {
                continue;
            }
            burn_shift[i] = (block.scatter.burn_shift(i) / CYCLE_ANGLE) as f32;
            burn_scale[i] = block.scatter.burn_scale(i) as f32;
        }

        EngineSnapshot {
            rpm: rpm as f32,
            burn_shift,
            burn_scale,
            blowdown_delta,
            exhaust_temperature: manifold_temperature as f32,
            exhaust_wall_temperature: block.thermal.exhaust.header_wall() as f32,
            primary_temperature,
            collector_temperature: block.thermal.exhaust.collector_gas() as f32,
            tailpipe_temperature: block.thermal.exhaust.tailpipe_gas() as f32,
            exhaust_gamma: gamma as f32,
            exhaust_gas_constant: gas_constant as f32,
            intake_mass_flow: intake_mass_flow as f32,
            cylinder_intake_flow,
            throttle: controls.throttle as f32,
            turbo_rpm: turbo_rpm as f32,
            turbo_blade_count,
            turbo_compressor_power: turbo_compressor_power as f32,
            turbo_surging,
            turbo_surge_severity: turbo_surge_severity as f32,
            turbo_blow_off_flow: turbo_blow_off_flow as f32,
            turbo_wastegate_open_fraction: turbo_wastegate_open_fraction as f32,
            unburnt_fuel_mass: unburnt_fuel_mass as f32,
            friction_mep: friction_mep as f32,
            cold_fraction: block.thermal.cold_fraction() as f32,
            starter_hz: controls.starter_hz as f32,
            spark_cut,
            knock_intensity,
            bore,
            peak_cylinder_pressure,
            indicated_torque: mean_indicated_torque as f32,
            inertia: self.inertia as f32,
            valve_closing_phase: [valves.intake, valves.exhaust].map(|v| {
                ((v.close_angle() - self.evo_angle).rem_euclid(CYCLE_ANGLE) / CYCLE_ANGLE) as f32
            }),
            cylinder_pressure,
            exhaust_port_flow,
            intake_port_flow,
            exhaust_valve_area,
            intake_valve_area,
            cylinder_volume,
            exhaust_manifold_pressure: manifold_pressure as f32,
            exhaust_cutout: controls.exhaust_cutout,
            anti_lag: anti_lag_active,
        }
        .sanitized()
    }
}

impl SynthConfig {
    /// Builds a synth configuration from a block's firing order and banks.
    ///
    /// Each cylinder's trigger phase is where the *master* crank has to be for
    /// that cylinder to reach EVO. The block runs one master cylinder and reads
    /// the others out of the phase ring at an offset, so cylinder `i` sees angle
    /// `theta_master - firing_offset_i`; it therefore reaches EVO when the
    /// master is at `theta_EVO + firing_offset_i`.
    pub fn from_block(block: &EngineBlock, sample_rate: f32) -> Self {
        let evo = block.table_origin();
        let bank_count = block.firing.bank_count().max(1);
        // A block is as long as its longest bank, whatever the other one does.
        let cylinders_per_bank = (0..bank_count)
            .map(|bank| block.firing.cylinders_on_bank(bank as u8).len())
            .max()
            .unwrap_or(1);

        let cylinders = block
            .firing
            .cylinders
            .iter()
            .map(|cylinder| CylinderTap {
                evo_phase: (wrap_cycle(evo + cylinder.firing_offset) / CYCLE_ANGLE) as f32,
                bank: (cylinder.bank as usize) % bank_count,
            })
            .collect();

        let mut uniform = Self::uniform(sample_rate, block.firing.len().max(1), bank_count);
        uniform.mechanical.float_rpm =
            Some(crate::physics::cylinder::default_float_rpm(block.ecu.redline) as f32);
        Self {
            cylinders,
            bank_count,
            exhaust: block.exhaust.clone(),
            intake: block.intake_system.clone(),
            structure: StructuralSpec::new(
                block.block_mass,
                block.model.geometry.bore,
                cylinders_per_bank,
            ),
            reciprocating: block.model.geometry,
            valve_sizes: [block.model.valves.intake, block.model.valves.exhaust].map(|v| {
                ValveSize {
                    diameter: v.diameter,
                    count: v.count,
                }
            }),
            exhaust_valve_count: block.model.valves.exhaust.count,
            ..uniform
        }
    }

    /// Fits — or removes — a turbo.
    ///
    /// The counterpart of [`SnapshotSource::with_induction`]: that one decides
    /// whether a shaft spins, this one decides whether anything is listening to
    /// it. Both have to agree, which is why a caller normally sets them from
    /// the same [`Induction`].
    pub fn with_induction(mut self, induction: Induction) -> Self {
        self.turbo = induction.voice();
        self.roots = induction.roots_voice();
        self.centrifugal = induction.centrifugal_voice();
        self.blow_off = induction.blow_off_voice();
        self.wastegate = induction.wastegate_voice();
        self
    }

    /// Fits an atmospheric blow-off / dump valve.
    pub fn with_blow_off(mut self, blow_off: BlowOffVoicing) -> Self {
        self.blow_off = Some(blow_off);
        self
    }

    /// Fits wastegate chatter.
    pub fn with_wastegate(mut self, wastegate: WastegateVoicing) -> Self {
        self.wastegate = Some(wastegate);
        self
    }
}

#[cfg(test)]
mod tests;
