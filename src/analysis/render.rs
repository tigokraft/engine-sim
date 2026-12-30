//! Offline rendering: the physics and the synth against a virtual clock.
//!
//! The same block, the same snapshots and the same synth the audio device
//! drives, stepped by a script instead of by a wall clock. Nothing here needs
//! audio hardware, which is what lets a measurement run in CI, and nothing here
//! reads the time except to report what the render cost.

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::time::Instant;

use anyhow::{bail, Context, Result};

use crate::analysis::orders::RpmCurve;
use crate::analysis::script::RenderScript;
use crate::audio::dsp::EngineSynth;
use crate::audio::gas_path::{CycleSpeed, EnginePath, GasPath, IntakePath};
use crate::audio::propagation::distance;
use crate::audio::{EngineControls, Induction, SnapshotSource};
use crate::bench::{Driveline, EnginePreset, STALL_RPM};
use crate::compiled::format::{self, Compiled, FormatError};
use crate::compiled::key::key;
use crate::environment::Environment;
use crate::physics::control::Starter;
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_engine::cylinder::CycleTally;
use crate::physics::gas_engine::{GasEngine, GasEngineError};
use crate::physics::pipework::build::Grid;

/// Physics updates per second.
///
/// The rate the interactive simulator runs its solver at, kept here so an
/// offline render is stepped exactly as a live one is.
pub const PHYSICS_HZ: f64 = 240.0;

/// Sample rate an offline render works at [Hz].
///
/// Fixed rather than negotiated: a device that would only take 44.1 kHz would
/// move every resonance by 8 % relative to the analysis bins, and two
/// measurements taken on two machines have to be comparable.
pub const OFFLINE_RATE: f32 = 48_000.0;

/// Channels an offline render produces.
pub const CHANNELS: usize = 2;

/// Physics steps run before the first sample is taken.
///
/// The phase ring holds a whole cycle and starts full of ambient air, so a
/// snapshot taken immediately describes a cylinder that has never fired.
pub const PRIME_STEPS: usize = 600;

/// How much of the start of a render the continuity check ignores [s].
///
/// The synth fades in over 15 ms and the engine is legitimately near-silent
/// while it idles into the first analysis, so the opening half-second would
/// otherwise read as a dropout.
const CONTINUITY_LEAD_IN: f64 = 0.5;

/// Speed sound is taken to travel at when saying how soon a key can be heard
/// [m/s], and the time allowed on top of its flight [s].
const HEARD: (f64, f64) = (340.0, 0.05);

// ---------------------------------------------------------------------------
// What to render
// ---------------------------------------------------------------------------

/// An engine, how it breathes, and what it is asked to do.
#[derive(Debug, Clone)]
pub struct RenderPlan<'a> {
    /// The engine out of the catalogue.
    pub preset: &'a EnginePreset,
    /// The drive cycle it is put through.
    pub script: &'a RenderScript,
    /// The induction fitted for this render.
    ///
    /// Defaults to the preset's own. It is separate because forced induction
    /// lives only in the audio path — the block is solved atmospherically
    /// either way — so a render can bolt a pair of turbos onto an atmospheric
    /// engine without the solver knowing.
    pub induction: Induction,
    /// Multiplier on the synth's master gain.
    pub gain: f64,
    /// Sample rate [Hz].
    pub sample_rate: f32,
    /// Ambient conditions the block is solved in.
    pub environment: Environment,
    /// The grid of the gas solver's exhaust, or `None` for the waveguide's.
    pub gas_exhaust: Option<Grid>,
    /// Whether the solved exhaust's walls are heard beside its mouths.
    pub walls: bool,
    /// Multipliers on the exhaust and on the block's radiation, for hearing
    /// one of them or the intake alone.
    pub mix: (f64, f64),
    /// Whether the car's body stands around the engine, as a listener beside
    /// the car has it. A comparison of sources renders without.
    pub car_around_engine: bool,
    /// Whether to capture per-source pre-nonlinear stems alongside the mix.
    pub stems: bool,
    /// A compiled file and the point of it that stands in for the gas solver,
    /// or `None` to solve. The script is still what drives the synth: a file
    /// holds one speed and load, so it should ask for those.
    pub compiled: Option<(&'a Compiled, usize)>,
}

/// The compiled file at `path`, refused unless it was made from `preset` as it
/// now is, in the air of `environment`, by this solver.
///
/// # Errors
///
/// For a file that is stale, damaged, of another engine or air, or not a
/// compiled file at all.
pub fn read_compiled(
    path: &Path,
    preset: &EnginePreset,
    environment: &Environment,
) -> Result<Compiled, FormatError> {
    format::read(path, |settings| key(preset, environment, settings))
}

/// What the engine's cylinders did in one physics step of a render.
#[derive(Debug, Clone, Copy)]
pub struct Firing {
    /// The commanded spark, the mean of the cylinders [deg before firing top
    /// dead centre]; `None` where there is no solved engine to command it.
    pub spark: Option<f64>,
    /// Knocks counted by all cylinders since the path was built.
    pub knocks: u64,
}

impl<'a> RenderPlan<'a> {
    /// A plan to run `preset` through `script` exactly as the catalogue has it.
    pub fn new(preset: &'a EnginePreset, script: &'a RenderScript) -> Self {
        Self {
            preset,
            script,
            induction: preset.induction,
            gain: 1.0,
            sample_rate: OFFLINE_RATE,
            environment: Environment::default(),
            gas_exhaust: None,
            walls: true,
            mix: (1.0, 1.0),
            car_around_engine: true,
            stems: false,
            compiled: None,
        }
    }

    /// Plays the exhaust and the intake from the gas solver on `grid`: the
    /// coupled engine ([`EnginePath`]), every cylinder its own, with the intake
    /// of a boosted one still the linear model's.
    ///
    /// A rotary engine ([`EngineBlock::rotary`](crate::physics::engine_block::EngineBlock::rotary))
    /// has no cylinders to couple and falls back on the one-way paths,
    /// [`GasPath`] and, unboosted, [`IntakePath`].
    pub fn with_gas_exhaust(mut self, grid: Grid) -> Self {
        self.gas_exhaust = Some(grid);
        self
    }

    /// Plays the exhaust, the intake and the walls from point `point` of
    /// `file`, under the radiators [`Self::with_gas_exhaust`] solves for, which
    /// this takes the place of.
    pub fn with_compiled(mut self, file: &'a Compiled, point: usize) -> Self {
        self.compiled = Some((file, point));
        self
    }

    /// Mutes the sound through the walls of a solved exhaust.
    pub fn without_walls(mut self) -> Self {
        self.walls = false;
        self
    }

    /// Fits — or removes — an induction, overriding the preset's.
    pub fn with_induction(mut self, induction: Induction) -> Self {
        self.induction = induction;
        self
    }

    /// Scales the synth's master gain.
    pub fn with_gain(mut self, gain: f64) -> Self {
        self.gain = gain;
        self
    }

    /// Scales the exhaust and the block's radiation; `(0.0, 0.0)` leaves the
    /// intake, and any compressor, alone.
    pub fn with_mix(mut self, exhaust: f64, block: f64) -> Self {
        self.mix = (exhaust, block);
        self
    }

    /// Renders the engine on the bench, with no car around it.
    pub fn without_car_body(mut self) -> Self {
        self.car_around_engine = false;
        self
    }

    /// Captures per-source stereo stems and the summed pre-nonlinear bus.
    pub fn with_stems(mut self, enabled: bool) -> Self {
        self.stems = enabled;
        self
    }

    /// The synth of `block`, its gas paths fitted and primed at `rpm`.
    fn synth_at(&self, block: &EngineBlock, rpm: f64) -> Result<(EngineSynth, f64)> {
        let mut config = self
            .preset
            .synth_config(block, self.sample_rate)
            .with_induction(self.induction);
        config.master_gain *= self.gain;
        config.exhaust_level *= self.mix.0;
        config.structure_level *= self.mix.1;
        config.car_around_engine = self.car_around_engine;
        let master_gain = config.master_gain;
        let mut synth = EngineSynth::new(config);
        if let Some((file, point)) = self.compiled {
            let mut path = EnginePath::compiled(block, self.sample_rate, file, point)?;
            path.set_walls(self.walls);
            path.prime(rpm);
            synth.set_engine_path(path);
        } else if let Some(grid) = self.gas_exhaust {
            match EnginePath::new(block, self.sample_rate, grid) {
                Ok(mut path) => {
                    path.set_walls(self.walls);
                    path.prime(rpm);
                    synth.set_engine_path(path);
                }
                Err(GasEngineError::Rotary) => {
                    let mut path = GasPath::new(block, self.sample_rate, grid);
                    path.set_walls(self.walls);
                    synth.set_gas_exhaust(path);
                    // The solved intake with it, where the engine has a mouth
                    // to solve for; live play keeps the linear one.
                    if let Some(intake) = IntakePath::new(block, self.sample_rate, grid) {
                        synth.set_gas_intake(intake);
                    }
                }
            }
        }
        synth.validate_sources().map_err(anyhow::Error::msg)?;
        Ok((synth, master_gain))
    }

    /// Runs the physics and the synth through the whole script.
    ///
    /// Deterministic end to end: the block is primed for a fixed number of
    /// steps, the script is a function of elapsed time alone, and the synth's
    /// stochastic layers run off a fixed seed. Two calls with the same plan
    /// return the same samples, bit for bit.
    ///
    /// # Errors
    ///
    /// If the preset's `[sources]` names a source the engine does not have, or
    /// gives one a geometry that cannot be.
    pub fn render(&self) -> Result<Render> {
        Ok(self.render_with_block()?.0)
    }

    /// [`Self::render`], and what the cylinders did in each physics step of it,
    /// empty without a coupled engine.
    ///
    /// # Errors
    ///
    /// As [`Self::render`].
    pub fn render_firing(&self) -> Result<(Render, Vec<Firing>)> {
        let (render, _, firing) = self.render_with_block()?;
        Ok((render, firing))
    }

    /// [`Self::render`], and the block it drove, as the script left it.
    fn render_with_block(&self) -> Result<(Render, EngineBlock, Vec<Firing>)> {
        let dt = 1.0 / PHYSICS_HZ;
        let mut block = self.preset.block(self.environment);

        // Prime the phase ring so the first snapshot describes a running engine
        // rather than a cylinder full of ambient air.
        let idle = self.script.start_rpm();
        block.throttle = self.script.at(0.0).1.throttle;
        // The idle valve is the live driveline's. The script imposes the speed,
        // so the governor can set the air but not close its loop on it.
        let mut driveline = Driveline::new(self.preset);
        driveline.rpm = idle;
        driveline.throttle = block.throttle;
        for _ in 0..PRIME_STEPS {
            driveline.govern_idle(&mut block, dt);
            block.update(dt, idle);
        }

        let (mut synth, master_gain) = self.synth_at(&block, idle)?;
        // Built from the same induction the synth was, not from the preset's:
        // this one decides whether a shaft turns and that one decides whether
        // anything is listening to it, and they have to agree.
        let mut source = SnapshotSource::with_induction(&block, self.induction);

        let frames_per_step = (self.sample_rate as f64 / PHYSICS_HZ).round() as usize;
        // Rounded, not truncated: a script whose legs are scaled to a total
        // lands a hair either side of it in floating point, and truncating
        // would silently drop a whole physics step off the end of one render
        // and not off another it is supposed to be compared with.
        let steps = (self.script.seconds() * PHYSICS_HZ).round() as usize;
        let mut samples = Vec::with_capacity(steps * frames_per_step * CHANNELS);
        let mut chunk = vec![0.0f32; frames_per_step * CHANNELS];
        let mut speeds = Vec::with_capacity(steps + 1);
        let stem_names: Vec<String> = if self.stems {
            synth
                .source_names()
                .into_iter()
                .map(str::to_string)
                .collect()
        } else {
            Vec::new()
        };
        let mut stem_buffers: Vec<Vec<f32>> = (0..stem_names.len())
            .map(|_| Vec::with_capacity(steps * frames_per_step * CHANNELS))
            .collect();
        let mut pre_nonlinear_mix: Vec<f32> = if self.stems {
            Vec::with_capacity(steps * frames_per_step * CHANNELS)
        } else {
            Vec::new()
        };

        let started = Instant::now();
        let mut synth_seconds = 0.0f64;
        let mut firing = Vec::new();

        for step in 0..steps {
            let (rpm, controls) = self.script.at(step as f64 * dt);
            speeds.push(rpm);

            block.throttle = controls.throttle;
            block.ignition_cut = controls.spark_cut;
            driveline.rpm = rpm;
            driveline.throttle = controls.throttle;
            driveline.govern_idle(&mut block, dt);
            // Solved cylinders are judged by their own knocks.
            if let Some(knocks) = synth.solved_knocks() {
                block.report_cylinder_knocks(&knocks);
            }
            block.update(dt, rpm);
            synth.set_snapshot(&source.sample(&block, rpm, dt, controls));
            synth.update_gas_exhaust(&block);

            let entered = Instant::now();
            if self.stems {
                synth.render_with_stems(
                    &mut chunk,
                    CHANNELS,
                    &mut stem_buffers,
                    &mut pre_nonlinear_mix,
                );
            } else {
                synth.render(&mut chunk, CHANNELS);
            }
            synth_seconds += entered.elapsed().as_secs_f64();

            samples.extend_from_slice(&chunk);
            if let Some(path) = synth.engine_path() {
                firing.push(Firing {
                    spark: path.engine().map(mean_spark),
                    knocks: path.knocks().iter().sum(),
                });
            }
        }
        let wall_seconds = started.elapsed().as_secs_f64();
        if let Some(error) = synth.gas_exhaust_failure() {
            // Silence in a measurement would read as a result.
            panic!("the gas exhaust failed: {error}");
        }

        let sample_rate = self.sample_rate as f64;
        let audio_seconds = samples.len() as f64 / (CHANNELS as f64 * sample_rate);
        let render = Render {
            master_gain,
            samples,
            channels: CHANNELS,
            sample_rate,
            rpm: RpmCurve::new(speeds, dt),
            cost: RenderCost {
                audio_seconds,
                wall_seconds,
                synth_seconds,
            },
            stems: stem_names.into_iter().zip(stem_buffers).collect(),
            pre_nonlinear_mix,
        };
        Ok((render, block, firing))
    }
}

/// The commanded spark of `engine`'s cylinders [deg before firing top dead
/// centre].
fn mean_spark(engine: &GasEngine) -> f64 {
    let cylinders = engine.cylinders();
    let sum: f64 = cylinders
        .iter()
        .map(|c| 360.0 - c.model().combustion.commanded_angle().to_degrees())
        .sum();
    sum / cylinders.len() as f64
}

// ---------------------------------------------------------------------------
// What comes back
// ---------------------------------------------------------------------------

/// What a render cost in wall clock.
///
/// Recorded now, before Stage 5 puts seventeen delay lines in the exhaust and
/// Stage 10d oversamples the nonlinear stages, so there is a number to compare
/// the cost of every later stage against.
#[derive(Debug, Clone, Copy)]
pub struct RenderCost {
    /// Audio produced [s].
    pub audio_seconds: f64,
    /// Wall clock for the physics and the synth together [s].
    pub wall_seconds: f64,
    /// Of which, inside the synth [s].
    pub synth_seconds: f64,
}

impl RenderCost {
    /// Audio seconds produced per second of wall clock, physics included.
    pub fn realtime_multiple(&self) -> f64 {
        self.audio_seconds / self.wall_seconds.max(1e-12)
    }

    /// The same figure for the synth alone.
    pub fn synth_realtime_multiple(&self) -> f64 {
        self.audio_seconds / self.synth_seconds.max(1e-12)
    }

    /// Fraction of one core the synth alone would need to keep up in real time.
    ///
    /// This is the figure with a 5 % budget for the largest preset: what the
    /// audio callback costs, with the solver that feeds it left out, because
    /// the solver runs on its own thread and has its own budget.
    pub fn synth_core_load(&self) -> f64 {
        self.synth_seconds / self.audio_seconds.max(1e-12)
    }
}

/// One offline render: the audio, the speed that produced it, and its cost.
#[derive(Debug, Clone)]
pub struct Render {
    /// What the synth multiplied its mix by ahead of the clipper, the plan's
    /// gain included.
    pub master_gain: f64,
    /// Interleaved output, [`Self::channels`] samples per frame.
    pub samples: Vec<f32>,
    /// Channels in the interleave.
    pub channels: usize,
    /// Sample rate [Hz].
    pub sample_rate: f64,
    /// Speed the block was driven at, on the physics grid.
    pub rpm: RpmCurve,
    /// What the render cost.
    pub cost: RenderCost,
    /// Per-source pre-nonlinear stereo stems, empty unless `RenderPlan::stems` was set.
    pub stems: Vec<(String, Vec<f32>)>,
    /// Summed stereo mix before DC blocking, master gain, and clipping.
    pub pre_nonlinear_mix: Vec<f32>,
}

impl Render {
    /// Levels a render made at `rendered_at` times the normal master gain: the
    /// samples go back to the normal gain and through [`set_level`], whose
    /// answer is returned, and the stems, captured ahead of the master gain,
    /// are brought to the level of the samples.
    pub fn level(&mut self, rendered_at: f64, gain_db: Option<f64>) -> f64 {
        for sample in &mut self.samples {
            *sample *= rendered_at.recip() as f32;
        }
        let applied = set_level(&mut self.samples, gain_db);
        let gain = (self.master_gain / rendered_at * 10f64.powf(applied / 20.0)) as f32;
        let stems = self.stems.iter_mut().map(|(_, buffer)| buffer);
        for buffer in stems.chain([&mut self.pre_nonlinear_mix]) {
            for sample in buffer {
                *sample *= gain;
            }
        }
        applied
    }

    /// Length of the audio [s].
    pub fn seconds(&self) -> f64 {
        self.samples.len() as f64 / (self.channels.max(1) as f64 * self.sample_rate)
    }

    /// The channels summed to mono, which is what the analysis reads.
    ///
    /// A mean rather than a sum: the exhaust is panned and the induction is
    /// centred, and summing would put 6 dB on whatever happens to be in both
    /// channels.
    pub fn mono(&self) -> Vec<f32> {
        let channels = self.channels.max(1);
        self.samples
            .chunks(channels)
            .map(|frame| frame.iter().sum::<f32>() / channels as f32)
            .collect()
    }

    /// Writes the render to a 32-bit float WAV.
    pub fn write_wav(&self, path: &Path) -> Result<()> {
        write_wav(
            path,
            &self.samples,
            self.channels as u16,
            self.sample_rate as u32,
        )
    }

    /// Writes each captured stem and `pre_nonlinear_mix.wav` into `dir`.
    pub fn write_stems(&self, dir: &Path) -> Result<()> {
        fs::create_dir_all(dir)
            .with_context(|| format!("creating stem directory {}", dir.display()))?;
        for (name, buf) in &self.stems {
            write_wav(
                &dir.join(format!("{name}.wav")),
                buf,
                CHANNELS as u16,
                self.sample_rate as u32,
            )?;
        }
        if !self.pre_nonlinear_mix.is_empty() {
            write_wav(
                &dir.join("pre_nonlinear_mix.wav"),
                &self.pre_nonlinear_mix,
                CHANNELS as u16,
                self.sample_rate as u32,
            )?;
        }
        Ok(())
    }

    /// Measures what distinguishes clean output from a glitchy one.
    pub fn continuity(&self) -> Continuity {
        analyse(&self.samples, self.channels, self.sample_rate)
    }

    /// [`Self::continuity`], with silent blocks counted from `from` seconds.
    pub fn continuity_from(&self, from: f64) -> Continuity {
        analyse_from(&self.samples, self.channels, self.sample_rate, from)
    }
}

// ---------------------------------------------------------------------------
// Level
// ---------------------------------------------------------------------------

/// Peak a file that would not fit is turned down to [dBFS].
const CEILING_DBFS: f64 = -1.0;

/// Sets the level of a finished buffer that no clipper has shaped, and returns
/// the gain applied [dB], one gain for the whole buffer.
///
/// With no gain asked for, a buffer whose peak is over -1 dBFS is turned down to
/// it and any other is left alone. A gain asked for is applied as it is, unless
/// it would put the peak over full scale: then the largest gain that fits, to
/// the hundredth of a decibel below, is applied and returned instead.
pub fn set_level(samples: &mut [f32], gain_db: Option<f64>) -> f64 {
    let peak = samples
        .iter()
        .filter(|s| s.is_finite())
        .fold(0.0f32, |peak, s| peak.max(s.abs())) as f64;
    // Gain that brings the peak to `dbfs`; infinite for a silent buffer.
    let up_to = |dbfs: f64| dbfs - 20.0 * peak.log10();
    let applied = match gain_db {
        Some(asked) => asked.min((up_to(0.0) * 100.0).floor() / 100.0),
        None => up_to(CEILING_DBFS).min(0.0),
    };
    let gain = 10.0f64.powf(applied / 20.0) as f32;
    for s in samples {
        *s *= gain;
    }
    applied
}

// ---------------------------------------------------------------------------
// Continuity
// ---------------------------------------------------------------------------

/// Continuity report for a rendered buffer.
#[derive(Debug, Clone, Copy)]
pub struct Continuity {
    /// Largest absolute sample [full scale].
    pub peak: f32,
    /// Root-mean-square level [full scale].
    pub rms: f32,
    /// Largest step between consecutive samples of one channel.
    pub max_slew: f32,
    /// Blocks of 256 frames that came out silent after the lead-in.
    pub silent_blocks: usize,
    /// Samples that were not finite.
    pub non_finite: usize,
}

impl Continuity {
    /// Whether the buffer is free of dropouts, clipping and discontinuities.
    pub fn is_clean(&self) -> bool {
        self.non_finite == 0 && self.silent_blocks == 0 && self.peak <= 1.0 && self.max_slew < 0.5
    }
}

/// Measures the things that distinguish clean output from a glitchy one.
pub fn analyse(samples: &[f32], channels: usize, sample_rate: f64) -> Continuity {
    analyse_from(samples, channels, sample_rate, CONTINUITY_LEAD_IN)
}

/// [`analyse`], with silent blocks counted from `from` seconds. Everything else
/// is measured over the whole buffer.
pub fn analyse_from(samples: &[f32], channels: usize, sample_rate: f64, from: f64) -> Continuity {
    let channels = channels.max(1);
    let mut peak = 0.0f32;
    let mut energy = 0.0f64;
    let mut non_finite = 0;
    for s in samples {
        if !s.is_finite() {
            non_finite += 1;
            continue;
        }
        peak = peak.max(s.abs());
        energy += (*s as f64) * (*s as f64);
    }

    // A pop is a step discontinuity, so measure the largest jump between
    // consecutive samples of the same channel.
    let mut max_slew = 0.0f32;
    for channel in 0..channels {
        let mut previous = 0.0f32;
        for (i, frame) in samples.chunks(channels).enumerate() {
            let value = frame[channel];
            if i > 0 && value.is_finite() && previous.is_finite() {
                max_slew = max_slew.max((value - previous).abs());
            }
            previous = value;
        }
    }

    // A dropout is a run of samples the synth failed to fill.
    let block = 256 * channels;
    let skip = (from * sample_rate) as usize * channels;
    let silent_blocks = samples[skip.min(samples.len())..]
        .chunks(block)
        .filter(|c| c.len() == block && c.iter().all(|s| s.abs() < 1e-7))
        .count();

    Continuity {
        peak,
        rms: (energy / samples.len().max(1) as f64).sqrt() as f32,
        max_slew,
        silent_blocks,
        non_finite,
    }
}

/// Writes 32-bit IEEE-float WAV, which keeps the signal bit-exact for analysis.
///
/// Float rather than the usual 16-bit integer because the point of the file is
/// to be measured: quantising to 16 bits would put a dither floor at -96 dBFS
/// over the top of the quiet orders these tables are supposed to be able to see.
pub fn write_wav(path: &Path, samples: &[f32], channels: u16, sample_rate: u32) -> Result<()> {
    let mut file =
        BufWriter::new(File::create(path).with_context(|| format!("creating {}", path.display()))?);
    let data_bytes = (samples.len() * 4) as u32;
    let block_align = channels * 4;

    file.write_all(b"RIFF")?;
    // 4 ("WAVE") + 8+18 (fmt) + 8+4 (fact) + 8+data
    file.write_all(&(4 + 26 + 12 + 8 + data_bytes).to_le_bytes())?;
    file.write_all(b"WAVE")?;

    // WAVE_FORMAT_IEEE_FLOAT requires the 18-byte fmt chunk and a fact chunk.
    file.write_all(b"fmt ")?;
    file.write_all(&18u32.to_le_bytes())?;
    file.write_all(&3u16.to_le_bytes())?; // IEEE float
    file.write_all(&channels.to_le_bytes())?;
    file.write_all(&sample_rate.to_le_bytes())?;
    file.write_all(&(sample_rate * block_align as u32).to_le_bytes())?;
    file.write_all(&block_align.to_le_bytes())?;
    file.write_all(&32u16.to_le_bytes())?;
    file.write_all(&0u16.to_le_bytes())?; // cbSize

    file.write_all(b"fact")?;
    file.write_all(&4u32.to_le_bytes())?;
    file.write_all(&(samples.len() as u32 / channels.max(1) as u32).to_le_bytes())?;

    file.write_all(b"data")?;
    file.write_all(&data_bytes.to_le_bytes())?;
    for sample in samples {
        file.write_all(&sample.to_le_bytes())?;
    }
    file.flush()?;
    Ok(())
}

// ---------------------------------------------------------------------------
// Reading a recording back in
// ---------------------------------------------------------------------------

/// Audio read off disk: a reference recording, or a render written earlier.
///
/// The counterpart of [`write_wav`], and the only way a measurement gets at
/// something this crate did not synthesise. A reference keeps the rate it was
/// recorded at rather than being resampled to [`OFFLINE_RATE`]: the analysis
/// takes a rate as an argument, and resampling a reference would put an
/// interpolation filter's own rolloff over the top of the noise-floor tilt the
/// comparison is trying to read.
#[derive(Debug, Clone)]
pub struct Recording {
    /// Interleaved samples, [`Self::channels`] per frame, full scale ±1.
    pub samples: Vec<f32>,
    /// Channels in the interleave.
    pub channels: usize,
    /// Sample rate [Hz].
    pub sample_rate: f64,
}

impl Recording {
    /// Frames in the recording.
    pub fn frames(&self) -> usize {
        self.samples.len() / self.channels.max(1)
    }

    /// Length of the recording [s].
    pub fn seconds(&self) -> f64 {
        self.frames() as f64 / self.sample_rate.max(f64::MIN_POSITIVE)
    }

    /// The channels averaged to mono, as [`Render::mono`] does it.
    ///
    /// The same convention on both sides of a comparison matters more than
    /// which convention it is: a sum would put 6 dB on whatever a recording
    /// happens to have in both channels and nothing on what it has in one.
    pub fn mono(&self) -> Vec<f32> {
        let channels = self.channels.max(1);
        self.samples
            .chunks(channels)
            .map(|frame| frame.iter().sum::<f32>() / channels as f32)
            .collect()
    }
}

/// Reads a WAV file: 8/16/24/32-bit PCM or 32/64-bit float, any rate.
///
/// Every one of those is something a reference recording actually arrives as —
/// a phone records 16-bit, a field recorder 24-bit, and anything that has been
/// through an editor comes back 32-bit float. Chunks are walked rather than
/// assumed to be in a fixed place, because a file out of a real editor carries
/// `LIST`, `id3 ` and `bext` chunks ahead of the audio.
pub fn read_wav(path: &Path) -> Result<Recording> {
    let bytes = fs::read(path).with_context(|| format!("reading {}", path.display()))?;
    if bytes.len() < 12 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        anyhow::bail!("{} is not a RIFF/WAVE file", path.display());
    }

    let u16_at = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
    let u32_at =
        |i: usize| u32::from_le_bytes([bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]]);

    let mut format: Option<(u16, usize, f64, u16)> = None;
    let mut audio: Option<(usize, usize)> = None;

    // Chunks are `id[4] size[4] payload[size]`, each payload padded to an even
    // length. A truncated final chunk is taken for what is there rather than
    // rejected: a recording that stopped mid-write is still measurable.
    let mut at = 12usize;
    while at + 8 <= bytes.len() {
        let id = &bytes[at..at + 4];
        let size = u32_at(at + 4) as usize;
        let start = at + 8;
        let end = (start + size).min(bytes.len());

        if id == b"fmt " && end - start >= 16 {
            let mut tag = u16_at(start);
            let channels = u16_at(start + 2) as usize;
            let rate = u32_at(start + 4) as f64;
            let bits = u16_at(start + 14);
            // WAVE_FORMAT_EXTENSIBLE keeps the real format tag in the first two
            // bytes of its sub-format GUID.
            if tag == 0xFFFE && end - start >= 26 {
                tag = u16_at(start + 24);
            }
            format = Some((tag, channels, rate, bits));
        } else if id == b"data" {
            audio = Some((start, end));
        }

        at = start + size + (size & 1);
    }

    let (tag, channels, sample_rate, bits) =
        format.with_context(|| format!("{} has no fmt chunk", path.display()))?;
    let (start, end) = audio.with_context(|| format!("{} has no data chunk", path.display()))?;
    if channels == 0 || sample_rate <= 0.0 {
        anyhow::bail!(
            "{} declares {channels} channels at {sample_rate} Hz",
            path.display()
        );
    }

    let payload = &bytes[start..end];
    let samples: Vec<f32> = match (tag, bits) {
        // Unsigned, centred on 128, and the only PCM format that is.
        (1, 8) => payload
            .iter()
            .map(|&b| (b as f32 - 128.0) / 128.0)
            .collect(),
        (1, 16) => payload
            .chunks_exact(2)
            .map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32_768.0)
            .collect(),
        // Sign-extended into the top three bytes of an i32, then scaled by the
        // 24-bit full scale.
        (1, 24) => payload
            .chunks_exact(3)
            .map(|c| i32::from_le_bytes([0, c[0], c[1], c[2]]) as f32 / 2_147_483_648.0)
            .collect(),
        (1, 32) => payload
            .chunks_exact(4)
            .map(|c| i32::from_le_bytes([c[0], c[1], c[2], c[3]]) as f32 / 2_147_483_648.0)
            .collect(),
        (3, 32) => payload
            .chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect(),
        (3, 64) => payload
            .chunks_exact(8)
            .map(|c| f64::from_le_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]) as f32)
            .collect(),
        _ => anyhow::bail!(
            "{} is format {tag} at {bits} bits, which this harness cannot read",
            path.display()
        ),
    };

    // Whole frames only: half a frame at the end of a file is not a sample of
    // anything, and leaving it in would put the channels out of step.
    let frames = samples.len() / channels;
    Ok(Recording {
        samples: samples[..frames * channels].to_vec(),
        channels,
        sample_rate,
    })
}

// ---------------------------------------------------------------------------
// An engine idling by itself
// ---------------------------------------------------------------------------

/// Seconds of each window the idle's mean speed is compared over, and the most
/// that is run before it is recorded as not settled.
const IDLE_WINDOW: f64 = 10.0;
const IDLE_SETTLE_MOST: f64 = 60.0;
/// The share two successive windows' means may differ by.
const IDLE_SETTLED: f64 = 0.01;

/// An engine idling: the solved gas turns the crank, and the block, its
/// governor and the synth follow. Advanced a physics frame at a time.
struct Idle {
    block: EngineBlock,
    synth: EngineSynth,
    source: SnapshotSource,
    driveline: Driveline,
    load: (f64, f64, f64),
    /// Torque on the shaft beyond the engine's own [N m].
    extra_load: f64,
    /// The pedal, and where it is being moved to [-].
    throttle: f64,
    pedal: f64,
    /// Out of mesh but in a [`RenderPlan::render_start`].
    starter: Starter,
    /// One frame of audio.
    chunk: Vec<f32>,
    /// What the synth multiplies its mix by.
    master_gain: f64,
    /// Whether the frames' stems are kept, and what has been: one buffer a
    /// source, and their sum.
    capture: bool,
    stems: Vec<Vec<f32>>,
    pre_nonlinear_mix: Vec<f32>,
}

impl Idle {
    /// Primed at the preset's idle speed and then set free. The plan's script
    /// is not looked at.
    fn new(plan: &RenderPlan) -> Result<Self> {
        let preset = plan.preset;
        let dt = 1.0 / PHYSICS_HZ;
        let mut block = preset.block(plan.environment);
        block.throttle = 0.0;
        let mut driveline = Driveline::new(preset);
        for _ in 0..PRIME_STEPS {
            driveline.govern_idle(&mut block, dt);
            block.update(dt, preset.idle);
        }
        Self::fit(plan, block, driveline, preset.idle)
    }

    /// Stood overnight and at rest, the starter out of mesh.
    fn cold(plan: &RenderPlan) -> Result<Self> {
        let mut block = plan.preset.block(plan.environment);
        block.throttle = 0.0;
        block.cold_start();
        let driveline = Driveline::cranking(plan.preset, &mut block);
        // The walls take their cold temperatures in an update.
        block.ecu.cranking = true;
        block.update(1.0 / PHYSICS_HZ, 0.0);
        let starter = Starter {
            engaged: false,
            ..driveline.starter
        };
        let mut idle = Self::fit(plan, block, driveline, 0.0)?;
        idle.starter = starter;
        Ok(idle)
    }

    /// The solved engine of `block`, turning at `rpm`, its crank set free.
    fn fit(plan: &RenderPlan, block: EngineBlock, driveline: Driveline, rpm: f64) -> Result<Self> {
        let preset = plan.preset;
        // A rotary has no solved cylinders to turn it.
        if block.rotary {
            return Err(GasEngineError::Rotary.into());
        }
        let plan = RenderPlan {
            gas_exhaust: Some(plan.gas_exhaust.unwrap_or_default()),
            ..plan.clone()
        };
        let (mut synth, master_gain) = plan.synth_at(&block, rpm)?;
        synth
            .engine_path_mut()
            .expect("an engine with cylinders has the coupled path")
            .set_free(preset.inertia)
            .expect("the render's path is solved");
        let source = SnapshotSource::with_induction(&block, plan.induction);
        let frames = (f64::from(plan.sample_rate) / PHYSICS_HZ).round() as usize;
        Ok(Self {
            block,
            synth,
            source,
            driveline,
            load: preset.load,
            extra_load: 0.0,
            throttle: 0.0,
            pedal: 0.0,
            starter: Starter::default(),
            chunk: vec![0.0; frames * CHANNELS],
            master_gain,
            capture: false,
            stems: Vec::new(),
            pre_nonlinear_mix: Vec::new(),
        })
    }

    fn engine(&self) -> &GasEngine {
        let path = self.synth.engine_path().expect("fitted");
        path.engine().expect("the render's path is solved")
    }

    /// The solved speed [rev/min].
    fn rpm(&self) -> f64 {
        self.engine().rpm()
    }

    /// The mean over the cylinders of `of` their last cycles, or `before` one.
    fn cylinder_mean(&self, of: impl Fn(&CycleTally) -> f64, before: f64) -> f64 {
        let cylinders = self.engine().cylinders();
        let sum: f64 = cylinders
            .iter()
            .map(|c| c.last_cycle().map_or(before, &of))
            .sum();
        sum / cylinders.len() as f64
    }

    /// One physics frame.
    fn frame(&mut self) {
        let dt = 1.0 / PHYSICS_HZ;
        let rpm = self.rpm();
        self.throttle += (self.pedal - self.throttle) * (1.0 - (-dt / PEDAL_LAG).exp());
        let controls = EngineControls {
            throttle: self.throttle,
            starter_hz: self.starter.whine_hz(rpm),
            ..EngineControls::default()
        };
        self.block.throttle = self.throttle;
        self.block.ecu.cranking = self.starter.engaged;
        self.driveline.rpm = rpm;
        self.driveline.throttle = self.throttle;
        if self.starter.engaged {
            // The idle valve is opened for the catch, as the live driveline
            // opens it.
            let governor = self.driveline.idle_governor;
            self.block.idle_bypass = (governor.position
                * (1.0 + self.block.thermal.cold_fraction()))
            .min(governor.authority);
        } else {
            self.driveline.govern_idle(&mut self.block, dt);
        }
        // Solved cylinders are judged by their own knocks.
        if let Some(knocks) = self.synth.solved_knocks() {
            self.block.report_cylinder_knocks(&knocks);
        }
        self.block.update(dt, rpm);
        self.synth
            .set_snapshot(&self.source.sample(&self.block, rpm, dt, controls));
        self.synth.update_gas_exhaust(&self.block);
        let peak = self.cylinder_mean(|c| c.peak_pressure, self.block.environment.pressure);
        let torque = self.block.resisting_torque(peak, rpm, self.load) + self.extra_load
            - self.starter.torque(rpm);
        // The engine runs by itself once every cylinder has lit and it holds a
        // speed the motor cannot give it. Until then no speed counts, however
        // it was come by.
        let lit = self
            .engine()
            .cylinders()
            .iter()
            .enumerate()
            .all(|(i, c)| !self.block.is_cylinder_live(i) || c.totals().heat > 0.0);
        if lit {
            self.starter.update(rpm, dt);
        }
        if let Some(engine) = self
            .synth
            .engine_path_mut()
            .and_then(EnginePath::engine_mut)
        {
            engine.set_resisting_torque(torque);
        }
        if self.capture {
            self.synth.render_with_stems(
                &mut self.chunk,
                CHANNELS,
                &mut self.stems,
                &mut self.pre_nonlinear_mix,
            );
        } else {
            self.synth.render(&mut self.chunk, CHANNELS);
        }
        if let Some(error) = self.synth.gas_exhaust_failure() {
            panic!("the gas exhaust failed: {error}");
        }
    }

    fn stalled(&self) -> bool {
        self.rpm() < STALL_RPM
    }

    /// Runs until the mean speeds of two successive windows agree, the engine
    /// stalls or [`IDLE_SETTLE_MOST`] has passed. The seconds run, whether it
    /// settled, and the last whole window's mean [rev/min].
    fn settle(&mut self) -> (f64, bool, f64) {
        let window = (IDLE_WINDOW * PHYSICS_HZ) as usize;
        let mut before: Option<f64> = None;
        let mut frames = 0;
        while (frames as f64) < IDLE_SETTLE_MOST * PHYSICS_HZ {
            let mut sum = 0.0;
            for _ in 0..window {
                self.frame();
                frames += 1;
                if self.stalled() {
                    let last = before.unwrap_or(0.0);
                    return (frames as f64 / PHYSICS_HZ, false, last);
                }
                sum += self.rpm();
            }
            let mean = sum / window as f64;
            if before.is_some_and(|before| (mean - before).abs() <= IDLE_SETTLED * before) {
                return (frames as f64 / PHYSICS_HZ, true, mean);
            }
            before = Some(mean);
        }
        (frames as f64 / PHYSICS_HZ, false, before.unwrap_or(0.0))
    }
}

/// An idle and what the engine did over it.
#[derive(Debug, Clone)]
pub struct IdleRender {
    /// The audio and the solved speed of each frame. It ends early at a stall.
    pub render: Render,
    /// The speed the governor holds [rev/min].
    pub target: f64,
    /// Seconds run before recording, and whether the mean speed had settled.
    pub settle_seconds: f64,
    pub settled: bool,
    /// Seconds from the start, settling included, at which the engine stalled.
    pub stalled_at: Option<f64>,
    /// The speed over each engine cycle completed while recording.
    pub cycles: Vec<CycleSpeed>,
    /// Means over the recording: idle valve position [-], spark advance
    /// [deg BTDC] and residual burnt mass fraction [-].
    pub bypass: f64,
    pub spark: f64,
    pub residual: f64,
    /// Each cylinder over the recording.
    pub cylinders: Vec<IdleCylinder>,
}

/// What one cylinder did over an idle's recording.
#[derive(Debug, Clone, Copy, Default)]
pub struct IdleCylinder {
    /// Mean knock retard [deg] and spark advance [deg BTDC].
    pub retard: f64,
    pub spark: f64,
    /// Cycles that knocked, and the farthest past one their integral went.
    pub knocks: u64,
    pub knock_intensity: f64,
    /// Standard deviation of its cycles' net work over their mean [-].
    pub work_cov: f64,
}

/// One cylinder's recording as it is gathered.
#[derive(Debug, Clone, Default)]
struct Gathered {
    retard: f64,
    spark: f64,
    knocks_before: u64,
    knock_intensity: f64,
    /// Each cycle's work [J].
    works: Vec<f64>,
}

impl Gathered {
    fn finish(&self, knocks: u64, frames: f64) -> IdleCylinder {
        // The first is the cycle that had closed before the recording.
        let works = self.works.get(1..).unwrap_or_default();
        let count = works.len().max(1) as f64;
        let mean = works.iter().sum::<f64>() / count;
        let variance = works.iter().map(|w| (w - mean).powi(2)).sum::<f64>() / count;
        IdleCylinder {
            retard: self.retard / frames,
            spark: self.spark / frames,
            knocks: knocks - self.knocks_before,
            knock_intensity: self.knock_intensity,
            work_cov: variance.sqrt() / mean.abs(),
        }
    }
}

impl RenderPlan<'_> {
    /// Idles the engine by itself and records `seconds` of it, once its speed
    /// has settled. The script is not looked at, and the exhaust is always the
    /// gas solver's.
    ///
    /// # Errors
    ///
    /// For a rotary engine, which has no cylinders to turn it, and for the
    /// `[sources]` that [`Self::render`] refuses.
    pub fn render_idle(&self, seconds: f64) -> Result<IdleRender> {
        self.render_idle_loaded(seconds, 0.0)
    }

    /// [`Self::render_idle`] with `extra_load` on the shaft throughout [N m].
    fn render_idle_loaded(&self, seconds: f64, extra_load: f64) -> Result<IdleRender> {
        let started = Instant::now();
        let mut idle = Idle::new(self)?;
        idle.extra_load = extra_load;
        let target = idle.driveline.idle_target(&idle.block);
        let (settle_seconds, settled, _) = idle.settle();
        let mut stalled_at = idle.stalled().then_some(settle_seconds);
        idle.synth
            .engine_path_mut()
            .expect("fitted")
            .take_cycle_speeds();

        let frames = if stalled_at.is_some() {
            0
        } else {
            (seconds * PHYSICS_HZ).round() as usize
        };
        let stem_names: Vec<String> = if self.stems {
            let names = idle.synth.source_names();
            names.into_iter().map(str::to_string).collect()
        } else {
            Vec::new()
        };
        idle.stems = vec![Vec::new(); stem_names.len()];
        idle.capture = self.stems;
        let mut samples = Vec::with_capacity(frames * idle.chunk.len());
        let mut speeds = Vec::with_capacity(frames);
        let (mut bypass, mut residual) = (0.0, 0.0);
        let mut gathered: Vec<Gathered> = idle
            .engine()
            .cylinders()
            .iter()
            .map(|c| Gathered {
                knocks_before: c.knocks(),
                ..Gathered::default()
            })
            .collect();
        for frame in 0..frames {
            idle.frame();
            samples.extend_from_slice(&idle.chunk);
            speeds.push(idle.rpm());
            bypass += idle.block.idle_bypass;
            let engine = idle.engine();
            for (i, (into, cylinder)) in gathered.iter_mut().zip(engine.cylinders()).enumerate() {
                into.retard += idle.block.ecu.cylinder_knock_retard[i];
                let angle = cylinder.model().combustion.commanded_angle();
                into.spark += 360.0 - angle.to_degrees();
                into.knock_intensity = into.knock_intensity.max(cylinder.knock_intensity());
                let work = cylinder.last_cycle().map_or(0.0, |c| c.work);
                if into.works.last() != Some(&work) {
                    into.works.push(work);
                }
            }
            residual += idle.cylinder_mean(|c| c.residual, 0.0);
            if idle.stalled() {
                stalled_at = Some(settle_seconds + (frame + 1) as f64 / PHYSICS_HZ);
                break;
            }
        }
        let cycles = idle
            .synth
            .engine_path_mut()
            .expect("fitted")
            .take_cycle_speeds();
        let count = speeds.len().max(1) as f64;
        let cylinders: Vec<IdleCylinder> = gathered
            .iter()
            .zip(idle.engine().cylinders())
            .map(|(gathered, c)| gathered.finish(c.knocks(), count))
            .collect();
        let spark = cylinders.iter().map(|c| c.spark).sum::<f64>() / cylinders.len() as f64;
        let wall_seconds = started.elapsed().as_secs_f64();
        let sample_rate = f64::from(self.sample_rate);
        let audio_seconds = samples.len() as f64 / (CHANNELS as f64 * sample_rate);
        Ok(IdleRender {
            render: Render {
                master_gain: idle.master_gain,
                stems: stem_names.into_iter().zip(idle.stems).collect(),
                pre_nonlinear_mix: idle.pre_nonlinear_mix,
                samples,
                channels: CHANNELS,
                sample_rate,
                rpm: RpmCurve::new(speeds, 1.0 / PHYSICS_HZ),
                cost: RenderCost {
                    audio_seconds,
                    wall_seconds,
                    synth_seconds: wall_seconds,
                },
            },
            target,
            settle_seconds,
            settled,
            stalled_at,
            cycles,
            bypass: bypass / count,
            spark,
            residual: residual / count,
            cylinders,
        })
    }
}

/// Lag of the pedal's travel [s], the live driveline's.
const PEDAL_LAG: f64 = 0.12;

/// Longest the starter may take over one engine cycle of the crank before the
/// engine is given up on [s]. A starter that can turn its engine does it in
/// under a second.
const STARTER_GIVES_UP: f64 = 5.0;

/// Time a cold engine is run at rest before it is recorded [s]: its gas and
/// the filters behind it are built at rest but not quite settled there.
const REST_SECONDS: f64 = 1.0;

/// A blip of the pedal in a [`StartTimeline`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blip {
    /// When the foot goes down [s], and how long it stays [s].
    pub at: f64,
    pub seconds: f64,
    /// How far [-].
    pub throttle: f64,
}

/// What is done to an engine that has stood overnight: the key, then the pedal.
#[derive(Debug, Clone, PartialEq)]
pub struct StartTimeline {
    /// Length of the whole [s].
    pub seconds: f64,
    /// When the starter goes in [s]. It comes out by itself.
    pub key_on: f64,
    pub blips: Vec<Blip>,
}

impl StartTimeline {
    /// Refuses a blip that could not be played as written.
    fn check(&self) -> Result<()> {
        let mut blips = self.blips.clone();
        blips.sort_by(|a, b| a.at.total_cmp(&b.at));
        // Sums of seconds land a hair either side of where they were meant.
        let slack = 1e-9;
        for blip in &blips {
            let (at, end) = (blip.at, blip.at + blip.seconds);
            if at < self.key_on {
                bail!("the blip at {at} s is before the key at {} s", self.key_on);
            }
            if end > self.seconds + slack {
                bail!("the blip at {at} s runs past the end at {} s", self.seconds);
            }
        }
        for pair in blips.windows(2) {
            if pair[0].at + pair[0].seconds > pair[1].at + slack {
                bail!("the blips at {} s and {} s overlap", pair[0].at, pair[1].at);
            }
        }
        Ok(())
    }
}

/// A frame of a [`RenderPlan::render_start`].
#[derive(Debug, Clone, Copy)]
pub struct StartFrame {
    pub rpm: f64,
    /// Where the pedal is [-].
    pub throttle: f64,
    /// Whether the pinion is in mesh.
    pub cranking: bool,
}

/// What to tell the user of a start that ends with `engine` not running by
/// itself: the pinion still in mesh, or the crank below [`STALL_RPM`] after it
/// came out. `None` of one that runs.
#[must_use]
pub fn start_failure(engine: &str, frames: &[StartFrame]) -> Option<String> {
    let last = frames.last()?;
    let seconds = |count: usize| count as f64 / PHYSICS_HZ;
    let happened = if last.cranking {
        format!("still cranking at {:.1} s", seconds(frames.len()))
    } else if last.rpm < STALL_RPM {
        let ran = frames
            .iter()
            .rposition(|f| f.rpm >= STALL_RPM)
            .map_or(0, |i| i + 1);
        format!("stopped after {:.1} s", seconds(ran))
    } else {
        return None;
    };
    Some(format!(
        "{engine} did not start: {happened}; the files written hold a failed start"
    ))
}

/// A start from cold, and what followed.
#[derive(Debug, Clone)]
pub struct StartRender {
    pub render: Render,
    /// One a physics frame, [`PHYSICS_HZ`] a second.
    pub frames: Vec<StartFrame>,
    /// Time before which the listener cannot have heard the key [s], so that
    /// silence is no dropout.
    pub heard_from: f64,
}

impl RenderPlan<'_> {
    /// Time the first sound of a key turned at `key_on` can have reached the
    /// listener by [s].
    fn heard_from(&self, key_on: f64) -> f64 {
        let apertures = &self.preset.aperture_positions;
        let ears = self.preset.listening.position.point(apertures);
        let nearest = apertures
            .tailpipes
            .iter()
            .chain([&apertures.intake, &apertures.block])
            .map(|p| distance(ears, p.map(|v| v as f32)))
            .fold(f32::INFINITY, f32::min);
        key_on + f64::from(nearest) / HEARD.0 + HEARD.1
    }

    /// Cranks the cold engine from rest and records everything `timeline` says.
    /// The crank is free throughout, so every speed is the solved engine's; the
    /// block model meters fuel, spark and idle air, and says what the friction
    /// is. The script is not looked at.
    ///
    /// # Errors
    ///
    /// As [`Self::render_idle`], for a blip before the key, past the end or
    /// over another, and for an engine the starter cannot turn.
    pub fn render_start(&self, timeline: &StartTimeline) -> Result<StartRender> {
        timeline.check()?;
        let started = Instant::now();
        let mut idle = Idle::cold(self)?;
        for _ in 0..(REST_SECONDS * PHYSICS_HZ) as usize {
            idle.frame();
        }
        let stem_names: Vec<String> = if self.stems {
            let names = idle.synth.source_names();
            names.into_iter().map(str::to_string).collect()
        } else {
            Vec::new()
        };
        idle.stems = vec![Vec::new(); stem_names.len()];
        idle.capture = self.stems;
        let count = (timeline.seconds * PHYSICS_HZ).round() as usize;
        let key_on = (timeline.key_on * PHYSICS_HZ).round() as usize;
        let mut samples = Vec::with_capacity(count * idle.chunk.len());
        let mut frames = Vec::with_capacity(count);
        // Crank travel towards the next whole cycle under the starter [deg],
        // and the frames it has taken.
        let (mut travel, mut taken) = (0.0, 0);
        for frame in 0..count {
            let time = frame as f64 / PHYSICS_HZ;
            if frame == key_on {
                idle.starter.engage();
            }
            idle.pedal = timeline
                .blips
                .iter()
                .find(|b| time >= b.at && time < b.at + b.seconds)
                .map_or(0.0, |b| b.throttle);
            idle.frame();
            if idle.starter.engaged {
                travel += 6.0 * idle.rpm() / PHYSICS_HZ;
                taken += 1;
                if travel >= 720.0 {
                    (travel, taken) = (0.0, 0);
                } else if f64::from(taken) > STARTER_GIVES_UP * PHYSICS_HZ {
                    bail!(
                        "the starter cannot turn this engine: {travel:.0} degrees in \
                         {STARTER_GIVES_UP} s, at {time:.1} s"
                    );
                }
            }
            samples.extend_from_slice(&idle.chunk);
            frames.push(StartFrame {
                rpm: idle.rpm(),
                throttle: idle.throttle,
                cranking: idle.starter.engaged,
            });
        }
        let wall_seconds = started.elapsed().as_secs_f64();
        let sample_rate = f64::from(self.sample_rate);
        let audio_seconds = samples.len() as f64 / (CHANNELS as f64 * sample_rate);
        let speeds = frames.iter().map(|f| f.rpm).collect();
        Ok(StartRender {
            render: Render {
                master_gain: idle.master_gain,
                stems: stem_names.into_iter().zip(idle.stems).collect(),
                pre_nonlinear_mix: idle.pre_nonlinear_mix,
                samples,
                channels: CHANNELS,
                sample_rate,
                rpm: RpmCurve::new(speeds, 1.0 / PHYSICS_HZ),
                cost: RenderCost {
                    audio_seconds,
                    wall_seconds,
                    synth_seconds: wall_seconds,
                },
            },
            frames,
            heard_from: self.heard_from(timeline.key_on),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::script;
    use crate::analysis::script::Segment;
    use crate::audio::dsp::MAX_CYLINDERS;

    /// The claim the whole harness rests on: a rerun is the same run.
    ///
    /// If this ever fails, every order table the `measure` example writes under
    /// `target/` becomes a record of the machine it was taken on rather than of
    /// the build.
    #[test]
    fn a_level_is_turned_down_only_when_it_does_not_fit() {
        let peak = |s: &[f32]| analyse(s, 1, 48_000.0).peak;

        // 2.0 is +6.0206 dBFS, so reaching -1 dBFS takes 7.0206 dB off.
        let mut loud = [0.5f32, -2.0, 1.0];
        let applied = set_level(&mut loud, None);
        assert!((applied + 7.0206).abs() < 1e-4, "{applied}");
        assert!((peak(&loud) - 0.8913).abs() < 1e-4);

        let mut quiet = [0.25f32, -0.5];
        assert_eq!(set_level(&mut quiet, None), 0.0);
        assert_eq!(quiet, [0.25, -0.5]);

        // Asked for more than fits: -6.0206 dB is the most, floored to -6.03.
        let mut asked = [0.5f32, -2.0];
        assert_eq!(set_level(&mut asked, Some(0.0)), -6.03);
        assert!(peak(&asked) <= 1.0);
    }

    #[test]
    fn two_renders_of_one_script_are_bit_identical() {
        let preset = EnginePreset::inline_four();
        let script = script::sweep_up(&preset).scaled_to(1.5);

        let first = RenderPlan::new(&preset, &script).render().unwrap();
        let second = RenderPlan::new(&preset, &script).render().unwrap();

        assert_eq!(first.samples.len(), second.samples.len());
        assert!(!first.samples.is_empty(), "the render produced nothing");

        // Bit-for-bit, not within a tolerance: a difference of one ulp means
        // something in the chain is reading state it should not have.
        let differing = first
            .samples
            .iter()
            .zip(&second.samples)
            .position(|(a, b)| a.to_bits() != b.to_bits());
        assert_eq!(
            differing, None,
            "two renders diverged at sample {differing:?}"
        );
    }

    /// Every engine in the catalogue renders, and renders cleanly.
    #[test]
    fn every_preset_renders_without_a_dropout() {
        for preset in EnginePreset::catalogue() {
            let script = script::idle_hold(&preset).scaled_to(1.0);
            let render = RenderPlan::new(&preset, &script).render().unwrap();
            let report = render.continuity();
            assert!(report.is_clean(), "{} rendered {report:?}", preset.name);
            assert!(report.rms > 0.0, "{} rendered silence", preset.name);
        }
    }

    /// A render is as long as the script says, and its speed curve with it.
    #[test]
    fn a_render_is_as_long_as_its_script() {
        let preset = EnginePreset::inline_four();
        let script = script::tip_in(&preset).scaled_to(2.0);
        let render = RenderPlan::new(&preset, &script).render().unwrap();

        assert!((render.seconds() - 2.0).abs() < 1e-3);
        assert!((render.rpm.seconds() - 2.0).abs() < 0.01);
        assert!((render.rpm.at(0.0) - preset.idle).abs() < 1.0);
    }

    /// What the harness writes, the harness reads: a render survives the trip
    /// through a file with every sample bit-exact.
    ///
    /// The float WAV exists so that a measurement taken off a file is the same
    /// measurement as one taken off the buffer it came from. If this ever
    /// fails, every reading taken from a written WAV is a reading of the file
    /// format.
    #[test]
    fn a_float_wav_round_trips_bit_for_bit() {
        let dir = std::env::temp_dir().join("engine-sim-wav-round-trip");
        let _ = fs::create_dir_all(&dir);
        let path = dir.join("float.wav");

        let written: Vec<f32> = (0..2_000)
            .map(|i| (i as f32 * 0.01).sin() * 0.9 * if i % 2 == 0 { 1.0 } else { -0.5 })
            .collect();
        write_wav(&path, &written, 2, 48_000).expect("writing");

        let read = read_wav(&path).expect("reading");
        assert_eq!(read.channels, 2);
        assert_eq!(read.sample_rate, 48_000.0);
        assert_eq!(read.frames(), 1_000);
        let differing = read
            .samples
            .iter()
            .zip(&written)
            .position(|(a, b)| a.to_bits() != b.to_bits());
        assert_eq!(differing, None, "the file changed sample {differing:?}");
        let _ = fs::remove_file(&path);
    }

    /// A reference recording arrives as 16-bit PCM at 44.1 kHz far more often
    /// than as anything else, and it has to read at the right level and rate.
    #[test]
    fn a_sixteen_bit_recording_reads_at_the_right_level() {
        let dir = std::env::temp_dir().join("engine-sim-wav-round-trip");
        let _ = fs::create_dir_all(&dir);
        let path = dir.join("pcm16.wav");

        // Hand-built, because the harness cannot write this format: one mono
        // frame at half scale, one at minus half scale, at 44.1 kHz.
        let mut file = Vec::new();
        file.extend_from_slice(b"RIFF");
        file.extend_from_slice(&(4u32 + 24 + 8 + 4).to_le_bytes());
        file.extend_from_slice(b"WAVE");
        file.extend_from_slice(b"fmt ");
        file.extend_from_slice(&16u32.to_le_bytes());
        file.extend_from_slice(&1u16.to_le_bytes()); // PCM
        file.extend_from_slice(&1u16.to_le_bytes()); // mono
        file.extend_from_slice(&44_100u32.to_le_bytes());
        file.extend_from_slice(&88_200u32.to_le_bytes());
        file.extend_from_slice(&2u16.to_le_bytes());
        file.extend_from_slice(&16u16.to_le_bytes());
        file.extend_from_slice(b"data");
        file.extend_from_slice(&4u32.to_le_bytes());
        file.extend_from_slice(&16_384i16.to_le_bytes());
        file.extend_from_slice(&(-16_384i16).to_le_bytes());
        fs::write(&path, &file).expect("writing");

        let read = read_wav(&path).expect("reading");
        assert_eq!(read.channels, 1);
        assert_eq!(read.sample_rate, 44_100.0);
        assert_eq!(read.samples, vec![0.5, -0.5]);
        let _ = fs::remove_file(&path);
    }

    /// Something that is not a WAV at all is refused, not read as noise.
    #[test]
    fn a_file_that_is_not_a_wav_is_refused() {
        let dir = std::env::temp_dir().join("engine-sim-wav-round-trip");
        let _ = fs::create_dir_all(&dir);
        let path = dir.join("not-a-wav.txt");
        fs::write(&path, b"this is not a recording of anything").expect("writing");
        assert!(read_wav(&path).is_err());
        let _ = fs::remove_file(&path);
    }

    /// Mono is the mean of the channels, not their sum.
    #[test]
    fn mono_averages_the_channels() {
        let render = Render {
            master_gain: 1.0,
            samples: vec![1.0, 0.0, 0.5, 0.5],
            channels: 2,
            sample_rate: OFFLINE_RATE as f64,
            rpm: RpmCurve::constant(1_000.0),
            cost: RenderCost {
                audio_seconds: 1.0,
                wall_seconds: 1.0,
                synth_seconds: 0.5,
            },
            stems: Vec::new(),
            pre_nonlinear_mix: Vec::new(),
        };
        assert_eq!(render.mono(), vec![0.5, 0.5]);
        assert!((render.cost.synth_core_load() - 0.5).abs() < 1e-12);
    }

    /// A shut plate takes charge out of the cylinder, so the exhaust is quieter.
    #[test]
    fn a_throttled_block_renders_quieter_than_a_wide_open_one() {
        let preset = EnginePreset::cross_plane_v8();
        let rms = |throttle| {
            let script =
                RenderScript::new("idle", "idle", vec![Segment::hold(1.0, 800.0, throttle)]);
            RenderPlan::new(&preset, &script)
                .with_induction(Induction::NaturallyAspirated)
                .render()
                .unwrap()
                .continuity()
                .rms
        };
        let (open, shut) = (rms(1.0), rms(0.06));
        assert!(shut < 0.8 * open, "throttled {shut} against open {open}");
    }

    #[test]
    fn a_rendered_idle_draws_idle_air() {
        let preset = EnginePreset::inline_four();
        let mut block = preset.block(Environment::default());
        let mut driveline = Driveline::new(&preset);
        for _ in 0..PRIME_STEPS {
            driveline.govern_idle(&mut block, 1.0 / PHYSICS_HZ);
            block.update(1.0 / PHYSICS_HZ, preset.idle);
        }
        assert!(block.idle_bypass > 0.0);
        assert!(
            block.intake.pressure() > 25_000.0,
            "{}",
            block.intake.pressure()
        );
    }

    /// A stock engine on cells coarse enough to idle it for minutes.
    fn idling<'a>(preset: &'a EnginePreset, script: &'a RenderScript) -> RenderPlan<'a> {
        RenderPlan::new(preset, script).with_gas_exhaust(Grid {
            cell_length: 0.08,
            cfl: 0.8,
        })
    }

    /// The big-cam LS7, which its starter turns briskly.
    fn ls7() -> EnginePreset {
        EnginePreset::from_file("engines/ls7_big_cam.toml").unwrap()
    }

    /// The LS7 started from cold, the key at 0.5 s.
    fn started(seconds: f64, blips: Vec<Blip>) -> StartRender {
        let preset = ls7();
        let script = script::idle_hold(&preset);
        idling(&preset, &script)
            .render_start(&StartTimeline {
                seconds,
                key_on: 0.5,
                blips,
            })
            .unwrap()
    }

    /// The mean speed from `from` to `to` seconds of a start [rev/min].
    fn mean_between(start: &StartRender, from: f64, to: f64) -> f64 {
        let frames = &start.frames[(from * PHYSICS_HZ) as usize..(to * PHYSICS_HZ) as usize];
        frames.iter().map(|f| f.rpm).sum::<f64>() / frames.len() as f64
    }

    #[test]
    fn no_fuel_is_injected_until_the_crank_has_turned_once() {
        use crate::physics::control::SYNC_DEGREES;
        let preset = ls7();
        let script = script::idle_hold(&preset);
        let mut idle = Idle::cold(&idling(&preset, &script)).unwrap();
        let dry = |idle: &Idle| {
            assert!(idle.block.model.fuel_cut);
            assert_eq!(idle.block.ecu.wall_film, 0.0);
            assert_eq!(idle.block.ecu.fuel_delivery, 0.0);
        };
        for _ in 0..(1.5 * PHYSICS_HZ) as usize {
            idle.frame();
            dry(&idle);
        }
        idle.starter.engage();
        let mut turned = 0.0;
        for _ in 0..(3.0 * PHYSICS_HZ) as usize {
            let step = 6.0 * idle.rpm() / PHYSICS_HZ;
            // A crank that stops against a compression is to be found again.
            turned = if step == 0.0 { 0.0 } else { turned + step };
            idle.frame();
            if idle.block.ecu.wall_film > 0.0 {
                // On the frame the turn was completed in, give or take
                // rounding.
                let past = turned - SYNC_DEGREES;
                assert!((-1e-6..=step).contains(&past), "fuelled at {turned}");
                return;
            }
            dry(&idle);
        }
        panic!("the crank never turned {SYNC_DEGREES} degrees");
    }

    #[test]
    fn silence_is_counted_from_when_the_key_can_be_heard() {
        let rate = 48_000.0;
        let mut tone: Vec<f32> = (0..48_000)
            .map(|i| 0.5 * (std::f32::consts::TAU * 1000.0 * i as f32 / 48_000.0).sin())
            .collect();
        // Silent up to 0.6 s, as before a key, and from 0.7 to 0.8 s: of the
        // blocks of 256 counted from 0.6 s the gap fills the 19th to the 36th.
        tone[..28_800].fill(0.0);
        tone[33_600..38_400].fill(0.0);
        assert_eq!(analyse_from(&tone, 1, rate, 0.6).silent_blocks, 18);
    }

    #[test]
    fn a_start_that_ends_without_a_running_engine_says_so() {
        // Over before any starter has had time to start anything.
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let start = idling(&preset, &script)
            .render_start(&StartTimeline {
                seconds: 1.0,
                key_on: 0.5,
                blips: Vec::new(),
            })
            .unwrap();
        assert_eq!(
            start_failure("four", &start.frames).unwrap(),
            "four did not start: still cranking at 1.0 s; the files written hold a failed start"
        );
        // Let go by the starter, a second of running, then at rest.
        let frame = |rpm| StartFrame {
            rpm,
            throttle: 0.0,
            cranking: false,
        };
        let second = PHYSICS_HZ as usize;
        let mut frames = vec![frame(900.0); second];
        assert_eq!(start_failure("four", &frames), None);
        frames.resize(2 * second, frame(0.0));
        let said = start_failure("four", &frames).unwrap();
        assert!(
            said.contains("four did not start: stopped after 1.0 s"),
            "{said}"
        );
    }

    #[test]
    fn a_starter_that_cannot_move_the_crank_does_not_creep_it() {
        let mut preset = EnginePreset::inline_four();
        // Friction no motor gets past.
        preset.load.0 = 10_000.0;
        let script = script::idle_hold(&preset);
        let mut idle = Idle::cold(&idling(&preset, &script)).unwrap();
        idle.starter.engage();
        let rest = idle.engine().angle();
        for _ in 0..(0.5 * PHYSICS_HZ) as usize {
            idle.frame();
            assert_eq!(idle.rpm(), 0.0);
            assert_eq!(idle.engine().angle(), rest);
        }
    }

    #[test]
    fn an_engine_its_starter_cannot_turn_is_an_error() {
        let mut preset = EnginePreset::inline_four();
        // Friction no motor gets past.
        preset.load.0 = 10_000.0;
        let script = script::idle_hold(&preset);
        let timeline = StartTimeline {
            seconds: 7.0,
            key_on: 0.5,
            blips: Vec::new(),
        };
        let error = idling(&preset, &script)
            .render_start(&timeline)
            .expect_err("accepted")
            .to_string();
        assert!(
            error.contains("the starter cannot turn this engine"),
            "{error}"
        );
    }

    #[test]
    fn a_blip_that_cannot_be_played_is_refused() {
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let blip = |at, seconds| Blip {
            at,
            seconds,
            throttle: 0.2,
        };
        for (blips, says) in [
            (vec![blip(0.2, 0.2)], "before the key"),
            (vec![blip(2.0, 0.5), blip(1.0, 1.2)], "overlap"),
            (vec![blip(2.9, 0.2)], "past the end"),
        ] {
            let timeline = StartTimeline {
                seconds: 3.0,
                key_on: 0.5,
                blips,
            };
            let error = idling(&preset, &script)
                .render_start(&timeline)
                .err()
                .unwrap_or_else(|| panic!("{says}: accepted"))
                .to_string();
            assert!(error.contains(says), "{error}");
        }
        // Blips that touch each other, the key and the end can be played.
        let timeline = StartTimeline {
            seconds: 3.0,
            key_on: 0.5,
            blips: vec![blip(0.5, 0.2), blip(0.7, 0.1), blip(2.8, 0.2)],
        };
        timeline.check().unwrap();
    }

    #[test]
    fn the_key_is_turned_on_an_engine_at_ambient() {
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let mut idle = Idle::cold(&idling(&preset, &script)).unwrap();
        for _ in 0..(REST_SECONDS * PHYSICS_HZ) as usize {
            idle.frame();
        }
        let ambient = idle.block.environment.temperature;
        let thermal = &idle.block.thermal;
        let walls = thermal
            .exhaust
            .primaries
            .iter()
            .chain(&thermal.exhaust.secondaries)
            .chain([&thermal.exhaust.tailpipe])
            .map(|section| section.wall.temperature);
        let solved = idle
            .engine()
            .cylinders()
            .iter()
            .map(|c| c.model().heat.wall_temperature);
        for temperature in [thermal.coolant_temperature(), thermal.oil_temperature()]
            .into_iter()
            .chain(walls)
            .chain(solved)
        {
            assert!(
                (temperature - ambient).abs() < 0.1,
                "{temperature} K in {ambient} K air"
            );
        }
    }

    #[test]
    fn the_starter_stays_in_until_the_cylinders_have_lit() {
        use crate::physics::control::STARTER_RELEASE_HOLD;
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let mut idle = Idle::cold(&idling(&preset, &script)).unwrap();
        // No spark, and something else turning the shaft faster than the
        // motor can.
        idle.block.ignition_cut = true;
        idle.extra_load = -60.0;
        idle.starter.engage();
        // Longer over the motor's free speed than it takes to be thrown out.
        let long = (2.0 * STARTER_RELEASE_HOLD * PHYSICS_HZ) as usize;
        let mut over = 0;
        for _ in 0..(10.0 * PHYSICS_HZ) as usize {
            idle.frame();
            assert!(idle.starter.engaged, "out at {} rpm", idle.rpm());
            over = if idle.rpm() > idle.starter.free_speed {
                over + 1
            } else {
                0
            };
            if over == long {
                return;
            }
        }
        panic!("never held over {} rpm", idle.starter.free_speed);
    }

    #[test]
    fn a_cold_engine_starts_from_rest_and_idles() {
        let start = started(6.0, Vec::new());
        let before = &start.frames[..(0.5 * PHYSICS_HZ) as usize];
        assert!(before.iter().all(|f| f.rpm == 0.0 && !f.cranking));
        // And nothing is heard of it: under -80 dB of full scale.
        let heard = (0.5 * f64::from(OFFLINE_RATE)) as usize * CHANNELS;
        let loudest = start.render.samples[..heard]
            .iter()
            .fold(0.0f32, |a, s| a.max(s.abs()));
        assert!(loudest < 1e-4, "{loudest}");
        // The pinion comes out by itself, and only once the engine has
        // outrun the motor.
        let released = start
            .frames
            .iter()
            .skip(before.len())
            .position(|f| !f.cranking)
            .expect("still cranking")
            + before.len();
        // The speed it was judged by is the one the frame began at.
        assert!(start.frames[released - 1].rpm >= crate::physics::control::STARTER_FREE_SPEED);
        assert!(start.frames[released..].iter().all(|f| !f.cranking));
        // It may sag as the motor leaves it, but from a second on it runs.
        let slowest = start.frames[released + PHYSICS_HZ as usize..]
            .iter()
            .map(|f| f.rpm)
            .fold(f64::INFINITY, f64::min);
        let idle = mean_between(&start, 4.0, 6.0);
        println!("released at {released}, slowest {slowest:.0}, then {idle:.0} rpm");
        assert!(slowest > STALL_RPM, "{slowest} rpm");
        assert!(start.render.samples.iter().all(|s| s.is_finite()));
        assert_eq!(start_failure("LS7", &start.frames), None);
    }

    #[test]
    fn a_blip_raises_the_speed_and_lets_it_go_again() {
        let blip = Blip {
            at: 6.0,
            seconds: 0.4,
            throttle: 0.3,
        };
        let start = started(10.0, vec![blip]);
        let before = mean_between(&start, 5.0, 6.0);
        let peak = start.frames[(6.0 * PHYSICS_HZ) as usize..(8.0 * PHYSICS_HZ) as usize]
            .iter()
            .map(|f| f.rpm)
            .fold(0.0, f64::max);
        let after = mean_between(&start, 9.0, 10.0);
        println!("{before:.0} rpm, up to {peak:.0}, then {after:.0}");
        assert!(peak > before + 500.0, "{before} to {peak} rpm");
        assert!(
            (after - before).abs() < 0.2 * before,
            "{before} then {after}"
        );
    }

    #[test]
    fn the_synth_and_the_block_follow_a_free_crank() {
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let mut idle = Idle::new(&idling(&preset, &script)).unwrap();
        let (mut worst, mut slowest, mut fastest) = (0.0f64, f64::INFINITY, 0.0f64);
        for _ in 0..(5.0 * PHYSICS_HZ) as usize {
            let rpm = idle.rpm();
            idle.frame();
            // The block is given the solved speed and has none of its own.
            assert_eq!(idle.block.omega, rpm * 2.0 * std::f64::consts::PI / 60.0);
            let (crank, path) = idle.synth.crank_and_path();
            let off = f64::from(crank) - path.unwrap().crank_phase();
            worst = worst.max((off - off.round()).abs() * 720.0);
            (slowest, fastest) = (slowest.min(rpm), fastest.max(rpm));
        }
        println!("{slowest:.1} to {fastest:.1} rpm, farthest apart {worst:.4} deg");
        assert!(fastest - slowest > 5.0, "the crank was held");
        assert!(worst < 0.5, "{worst} deg");
    }

    /// The mean and the slowest speed over the next `seconds` [rev/min].
    fn speeds_over(idle: &mut Idle, seconds: f64) -> (f64, f64) {
        let frames = (seconds * PHYSICS_HZ) as usize;
        let (mut sum, mut slowest) = (0.0, f64::INFINITY);
        for _ in 0..frames {
            idle.frame();
            sum += idle.rpm();
            slowest = slowest.min(idle.rpm());
        }
        (sum / frames as f64, slowest)
    }

    #[test]
    fn a_free_idle_settles_and_holds_its_speed() {
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let mut idle = Idle::new(&idling(&preset, &script)).unwrap();
        let target = idle.driveline.idle_target(&idle.block);
        let (seconds, settled, before) = idle.settle();
        assert!(settled, "not settled after {seconds} s");
        let (mean, _) = speeds_over(&mut idle, 10.0);
        println!("target {target:.0}, means {before:.1} and {mean:.1} rpm, {seconds} s");
        assert!((mean - target).abs() < 0.05 * target, "{mean} rpm");
        assert!(
            (mean - before).abs() < 0.01 * before,
            "{before} then {mean}"
        );
    }

    // The V8: the untuned governor lets 20 Nm stall the four.
    #[test]
    fn a_free_idle_recovers_from_a_load_step() {
        let preset = EnginePreset::cross_plane_v8();
        let script = script::idle_hold(&preset);
        let mut idle = Idle::new(&idling(&preset, &script)).unwrap();
        let target = idle.driveline.idle_target(&idle.block);
        speeds_over(&mut idle, 6.0);
        let (before, slowest) = speeds_over(&mut idle, 2.0);
        idle.extra_load = 20.0;
        let (_, dipped) = speeds_over(&mut idle, 12.0);
        let (after, _) = speeds_over(&mut idle, 2.0);
        println!(
            "target {target:.0}, {before:.1}; 20 Nm: down to {dipped:.1} from {slowest:.1}, \
             back to {after:.1} rpm"
        );
        assert!(dipped < slowest - 50.0, "the load was not felt");
        assert!((after - target).abs() < 0.05 * target, "{after} rpm");
        assert!(!idle.stalled());
    }

    #[test]
    fn a_solved_cylinders_knock_retards_that_cylinder_alone() {
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let mut idle = Idle::new(&idling(&preset, &script)).unwrap();
        for _ in 0..24 {
            idle.frame();
        }
        assert!(
            idle.block.cylinder_spark_angle(0).is_some(),
            "no knock reported"
        );
        assert_eq!(idle.block.ecu.cylinder_knock_retard, [0.0; MAX_CYLINDERS]);
        // One knock in the third cylinder, as if solved.
        let mut knocks = idle.synth.solved_knocks().unwrap();
        knocks[2] += 1;
        idle.block.report_cylinder_knocks(&knocks);
        // The frame that acts on it, and after the assertions on the retard
        // the next one, whose spark it sets.
        idle.frame();

        let retard = idle.block.ecu.cylinder_knock_retard;
        assert!(retard[2] > 1.9 && retard[2] <= 2.0, "{retard:?}");
        assert!(retard.iter().enumerate().all(|(i, &r)| i == 2 || r == 0.0));
        idle.frame();
        let spark: Vec<f64> = idle
            .engine()
            .cylinders()
            .iter()
            .map(|c| c.model().combustion.commanded_angle().to_degrees())
            .collect();
        for i in [0, 1, 3] {
            // Retarded is nearer top dead centre, a later angle.
            assert!((spark[2] - spark[i] - retard[2]).abs() < 1e-9, "{spark:?}");
        }
    }

    #[test]
    fn an_idles_stems_add_up_to_its_mix() {
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let plan = idling(&preset, &script).with_stems(true);
        let mut idle = Idle::new(&plan).unwrap();
        idle.stems = vec![Vec::new(); idle.synth.source_names().len()];
        idle.capture = true;
        let mut heard = 0.0f32;
        for _ in 0..24 {
            idle.frame();
        }
        assert_eq!(idle.pre_nonlinear_mix.len(), 24 * idle.chunk.len());
        for (i, &mix) in idle.pre_nonlinear_mix.iter().enumerate() {
            let sum: f32 = idle.stems.iter().map(|buffer| buffer[i]).sum();
            assert!((sum - mix).abs() < 1e-5, "{sum} against {mix}");
            heard = heard.max(mix.abs());
        }
        assert!(heard > 0.0, "silence");
    }

    #[test]
    fn a_solved_render_reports_its_cylinders_knocks() {
        let mut preset = EnginePreset::inline_four();
        preset.model.knock.octane_number = 40.0;
        let script = RenderScript::new("knock", "knock", vec![Segment::hold(0.5, 4000.0, 1.0)]);
        let (_, block, _) = idling(&preset, &script).render_with_block().unwrap();
        // Only a report puts a cylinder on a spark of its own.
        assert!(block.cylinder_spark_angle(0).is_some(), "no knock reported");
        let retard = block.ecu.cylinder_knock_retard;
        assert!(retard[..4].iter().all(|&r| r > 0.0), "{retard:?}");
        assert!(retard[4..].iter().all(|&r| r == 0.0), "{retard:?}");
    }

    #[test]
    fn a_load_far_too_high_is_reported_as_a_stall() {
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset);
        let idled = idling(&preset, &script)
            .render_idle_loaded(1.0, 500.0)
            .unwrap();
        let at = idled.stalled_at.expect("no stall reported");
        assert!(at < 5.0 && !idled.settled, "stalled after {at} s");
        assert!(idled.render.samples.is_empty());
    }

    #[test]
    fn stems_sum_to_pre_nonlinear_mix_in_open_air_and_room() {
        use crate::audio::listening::{AcousticEnvironment, Listening, ListeningPosition};
        for env_name in ["asphalt", "garage"] {
            let mut preset = EnginePreset::inline_four();
            preset.listening = Listening {
                position: ListeningPosition::Beside,
                environment: AcousticEnvironment::load(env_name).unwrap(),
            };
            let script = script::idle_hold(&preset).scaled_to(0.2);
            let render = RenderPlan::new(&preset, &script)
                .with_stems(true)
                .render()
                .unwrap();
            assert!(!render.stems.is_empty(), "{env_name}: no stems");
            assert_eq!(
                render.stems.iter().any(|(n, _)| n == "surroundings"),
                env_name == "garage",
                "{env_name}: surroundings stem presence mismatch"
            );
            let mix = &render.pre_nonlinear_mix;
            let mut max_diff = 0.0f32;
            for i in 0..mix.len() {
                let sum: f32 = render.stems.iter().map(|(_, buf)| buf[i]).sum();
                max_diff = max_diff.max((sum - mix[i]).abs());
            }
            assert!(
                max_diff < 1.0e-5,
                "{env_name}: stems diverged from pre_nonlinear_mix by {max_diff}"
            );
        }
    }

    /// A `[sources]` table naming nothing the engine has is refused, from the
    /// file and from a plan, naming the source; it used to panic in the render.
    #[test]
    fn an_unknown_source_name_is_an_error_not_a_panic() {
        use crate::audio::SourceOverride;
        let shipped = concat!(env!("CARGO_MANIFEST_DIR"), "/engines/inline_4.toml");
        let text = std::fs::read_to_string(shipped).unwrap();
        let path = std::env::temp_dir().join(format!(
            "engine_sim_unknown_source_{}.toml",
            std::process::id()
        ));
        let load = |name: &str| {
            let with = format!("{text}\n[sources.{name}]\narea = 0.01\n");
            std::fs::write(&path, with).unwrap();
            EnginePreset::from_file(&path).map_err(|why| why.to_string())
        };
        let refused = load("not_a_source").unwrap_err();
        assert!(refused.contains(&path.display().to_string()), "{refused}");
        assert!(refused.contains("sources.not_a_source"), "{refused}");
        // Grouped away in live play, or fitted only with a solved exhaust.
        for name in ["timing_chain", "wall_0"] {
            assert!(load(name).is_ok(), "{name} was refused");
        }
        let _ = std::fs::remove_file(&path);

        let mut preset = EnginePreset::inline_four();
        preset
            .sources
            .insert("not_a_source".to_string(), SourceOverride::default());
        let script = script::idle_hold(&preset).scaled_to(0.1);
        let refused = RenderPlan::new(&preset, &script).render().err().unwrap();
        assert!(
            refused.to_string().contains("sources.not_a_source"),
            "{refused}"
        );
    }

    /// A source moved through a wall is refused in the room it left, and only
    /// there.
    #[test]
    fn a_source_outside_the_room_is_refused() {
        use crate::audio::listening::{AcousticEnvironment, Listening};
        use crate::audio::SourceOverride;
        let mut preset = EnginePreset::inline_four();
        preset.sources.insert(
            "starter".to_string(),
            SourceOverride {
                position: Some([0.0, 0.8, 3.0]),
                ..SourceOverride::default()
            },
        );
        let script = script::idle_hold(&preset).scaled_to(0.1);
        assert!(RenderPlan::new(&preset, &script).render().is_ok());
        preset.listening = Listening {
            environment: AcousticEnvironment::load("garage").unwrap(),
            ..Listening::default()
        };
        let refused = RenderPlan::new(&preset, &script)
            .render()
            .err()
            .unwrap()
            .to_string();
        assert!(refused.contains("sources.starter"), "{refused}");
        assert!(refused.contains("outside"), "{refused}");
        assert_eq!(preset.check_sources().unwrap_err(), refused);
    }

    /// The stems of a levelled pull add up to the file once their sum is put
    /// through what stands between them in the synth: the DC blocker and the
    /// output stage, whose filters shift phase even where it does not clip.
    #[test]
    fn levelled_stems_add_up_to_the_file() {
        const RENDERED_AT: f64 = 1e-4;
        let preset = EnginePreset::inline_four();
        let script = script::idle_hold(&preset).scaled_to(1.0);
        let mut render = RenderPlan::new(&preset, &script)
            .with_gain(RENDERED_AT)
            .with_stems(true)
            .render()
            .unwrap();
        let applied = render.level(RENDERED_AT, Some(-6.0));
        use crate::audio::filters::{DcBlocker, OversampledClipper};
        let mut blockers = [DcBlocker::default(); CHANNELS];
        let mut stages = [OversampledClipper::new(), OversampledClipper::new()];
        // What the levelled stems are times what went into the output stage.
        let gain = (10f64.powf(applied / 20.0) / RENDERED_AT) as f32;
        let (mut left_over, mut whole) = (0.0f64, 0.0f64);
        for (i, &written) in render.samples.iter().enumerate() {
            let sum: f32 = render.stems.iter().map(|(_, buffer)| buffer[i]).sum();
            let ear = i % CHANNELS;
            let heard = stages[ear].process(blockers[ear].process(sum) / gain) * gain;
            // Past the fade-in and what the blocker remembers of it.
            if i >= render.samples.len() / 2 {
                left_over += f64::from(written - heard).powi(2);
                whole += f64::from(written).powi(2);
            }
        }
        assert!(whole > 0.0);
        let ratio = (left_over / whole).sqrt();
        assert!(ratio < 1e-3, "stems are {ratio} of the file away from it");
    }
}
