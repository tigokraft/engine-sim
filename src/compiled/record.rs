//! The recorder: a tap on [`EnginePath`], not a second solve. It keeps what
//! the path hands over sample by sample and makes a [`Point`] of it, by crank
//! angle. The channels and the angle convention are in [`super`].
//!
//! [`compile`] drives a path at one speed and throttle and records it.

use std::f64::consts::PI;
use std::fmt;
use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::Path;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

use super::format::{
    encode, Channel, Compiled, EnvironmentRecord, FormatError, Header, Knock, Point, Rate,
    SampleType, Samples, Settings, WallRecord, MAX_CYCLES, SAMPLES_PER_CYCLE,
};
use super::key::key;
use super::settings::SettingsError;
use crate::analysis::render::{PHYSICS_HZ, PRIME_STEPS};
use crate::audio::gas_path::{EnginePath, NotSolved};
use crate::bench::{Driveline, EnginePreset};
use crate::environment::Environment;
use crate::physics::gas_duct::DuctError;
use crate::physics::gas_engine::cylinder::CycleTally;
use crate::physics::gas_engine::{GasEngine, GasEngineError};
use crate::physics::gas_exhaust::walls::Part;
use crate::physics::pipework::build::Grid;

/// The sample rate the recorded path is built at [Hz]; a cycle's `rpm` is
/// worked out with it.
pub const SAMPLE_RATE: u32 = 48_000;

/// Samples kept beyond both ends of what is resampled.
const MARGIN: usize = 32;
/// Taps of the resampler, half of them each side.
const TAPS: usize = 32;
/// The Kaiser window's shape.
const BETA: f64 = 8.0;
/// Values in each cycle of a `fixed64` channel.
const FIXED: usize = 64;
/// How near a whole time index is taken to be that sample.
const WHOLE: f64 = 1e-9;

/// Why no point was made of what was pushed.
#[derive(Debug, Clone, PartialEq)]
pub enum CaptureError {
    /// A `turned` that is zero, negative or not finite.
    Turned(f64),
    /// A cycle of this many samples, which the format does not hold.
    SamplesPerCycle(f64),
    /// The gas solver stopped.
    Solver(DuctError),
    /// Fewer complete cycles than asked for, or none asked for.
    Short { have: u32, want: u32 },
    /// A cycle ended before every cylinder had closed one of its own.
    NoCycle,
    /// A channel that could not be quantised.
    Sample(FormatError),
    /// A path with no solved engine to record.
    NotSolved,
}

impl fmt::Display for CaptureError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Turned(x) => write!(f, "the crank turned {x} of a cycle in one sample"),
            Self::SamplesPerCycle(n) => write!(f, "{n} samples in a cycle"),
            Self::Solver(why) => write!(f, "the gas solver stopped: {why}"),
            Self::Short { have, want } => write!(f, "{have} cycles recorded, {want} asked for"),
            Self::NoCycle => write!(f, "a cylinder had not closed a cycle"),
            Self::Sample(why) => write!(f, "{why}"),
            Self::NotSolved => write!(f, "{}", NotSolved),
        }
    }
}

impl std::error::Error for CaptureError {}

/// Samples in a cycle whose smallest `turned` is this, rounding aside.
fn samples_in(turned: f64) -> f64 {
    (1.0 / turned * (1.0 - 1e-12)).ceil()
}

/// [`samples_in`], if the format holds that many.
fn checked_samples_in(turned: f64) -> Result<u32, CaptureError> {
    let n = samples_in(turned);
    let range = f64::from(*SAMPLES_PER_CYCLE.start())..=f64::from(*SAMPLES_PER_CYCLE.end());
    if range.contains(&n) {
        Ok(n as u32)
    } else {
        Err(CaptureError::SamplesPerCycle(n))
    }
}

/// The channels of a recording of `path`, in the order a point holds them.
/// [`Capture::push`] fills them in this order.
fn channels(path: &EnginePath, engine: &GasEngine) -> Vec<Channel> {
    let channel = |name: String, unit: &str, rate: Rate| Channel {
        name,
        unit: unit.to_owned(),
        sample: SampleType::F32,
        rate,
    };
    let (intakes, exhausts) = path.mouths();
    let cylinders = engine.cylinders().len();
    let mut out = Vec::new();
    for (side, mouths) in [("exhaust", exhausts), ("intake", intakes)] {
        for i in 0..mouths {
            out.push(channel(
                format!("{side}{i}.volume_flow"),
                "m^3/s",
                Rate::Angle,
            ));
            for (what, unit) in [
                ("density", "kg/m^3"),
                ("sound_speed", "m/s"),
                ("excess", "K"),
            ] {
                out.push(channel(format!("{side}{i}.{what}"), unit, Rate::Fixed64));
            }
        }
    }
    for i in 0..cylinders {
        out.push(Channel {
            sample: SampleType::I16,
            ..channel(format!("cylinder{i}.pressure"), "Pa", Rate::Angle)
        });
    }
    for j in 0..engine.wall_groups().len() {
        out.push(channel(format!("wall{j}.pressure"), "Pa", Rate::Angle));
        out.push(channel(
            format!("wall{j}.sound_speed"),
            "m/s",
            Rate::Fixed64,
        ));
        out.push(channel(format!("wall{j}.density"), "kg/m^3", Rate::Fixed64));
    }
    out.push(channel("rpm".to_owned(), "rpm", Rate::Cycle));
    out.push(channel("throttle".to_owned(), "1", Rate::Cycle));
    if engine.intake_chamber_pressure().is_some() {
        out.push(channel(
            "intake_chamber_pressure".to_owned(),
            "Pa",
            Rate::Cycle,
        ));
    }
    for i in 0..cylinders {
        for (what, unit) in [
            ("work", "J"),
            ("air", "kg"),
            ("fuel", "kg"),
            ("residual", "1"),
            ("peak_pressure", "Pa"),
            ("spark", "rad"),
        ] {
            out.push(channel(format!("cylinder{i}.{what}"), unit, Rate::Cycle));
        }
    }
    out
}

/// What is taken at the end of a cycle.
#[derive(Debug, Clone)]
struct CycleEnd {
    throttle: f64,
    chamber: Option<f64>,
    /// Each cylinder's last closed cycle, and its spark [rad before firing
    /// TDC].
    cylinders: Vec<(Option<CycleTally>, f64)>,
}

/// A recording of an [`EnginePath`] built at [`SAMPLE_RATE`].
#[derive(Debug, Clone)]
pub struct Capture {
    channels: Vec<Channel>,
    /// Each sample's angle [cycles].
    angles: Vec<f64>,
    turned: Vec<f64>,
    /// The `angle` and `fixed64` channels, sample by sample; empty for the
    /// `cycle` ones.
    series: Vec<Vec<f64>>,
    ends: Vec<CycleEnd>,
    /// Each knock's angle, cylinder and intensity.
    knocks: Vec<(f64, u32, f64)>,
    /// Each cylinder's knock count at the last sample.
    counted: Vec<u64>,
    angle: f64,
    origin: Option<f64>,
    error: Option<CaptureError>,
}

impl Capture {
    /// Starts at the path's present angle, [`EnginePath::crank_phase`].
    /// Refuses a path with no solved engine.
    pub fn new(path: &EnginePath) -> Result<Self, CaptureError> {
        let engine = path.engine().ok_or(CaptureError::NotSolved)?;
        let channels = channels(path, engine);
        Ok(Self {
            series: vec![Vec::new(); channels.len()],
            channels,
            angles: Vec::new(),
            turned: Vec::new(),
            ends: Vec::new(),
            knocks: Vec::new(),
            counted: engine.cylinders().iter().map(|c| c.knocks()).collect(),
            angle: path.crank_phase(),
            origin: None,
            error: None,
        })
    }

    /// Takes the sample the path has just made by `step(turned, ..)`, with the
    /// block's `throttle` of then. After a `turned` that cannot be or a solver
    /// that stopped, nothing more is taken and [`Self::point`] says why.
    pub fn push(&mut self, path: &EnginePath, turned: f64, throttle: f64) {
        if self.error.is_some() {
            return;
        }
        if let Some(why) = path.failure() {
            self.error = Some(CaptureError::Solver(why));
            return;
        }
        if !(turned > 0.0 && turned.is_finite()) {
            self.error = Some(CaptureError::Turned(turned));
            return;
        }
        // A whole cycle or more in one sample: no cycle it crosses can be
        // held, and there may be any number of them.
        if turned >= 1.0 {
            self.error = Some(CaptureError::SamplesPerCycle(samples_in(turned)));
            return;
        }
        let Some(engine) = path.engine() else {
            self.error = Some(CaptureError::NotSolved);
            return;
        };
        self.angle += turned;
        self.angles.push(self.angle);
        self.turned.push(turned);

        let (intakes, exhausts) = path.mouths();
        let mut series = self.series.iter_mut();
        let mut keep = |value: f64| {
            if let Some(series) = series.next() {
                series.push(value);
            }
        };
        for i in 0..exhausts {
            let mouth = engine.exhaust_mouth(i);
            keep(mouth.volume_flow);
            keep(mouth.gas.density);
            keep(mouth.gas.sound_speed);
            keep(mouth.gas.excess);
        }
        for i in 0..intakes {
            let mouth = engine.intake_mouth(i);
            keep(mouth.volume_flow);
            keep(mouth.gas.density);
            keep(mouth.gas.sound_speed);
            keep(mouth.gas.excess);
        }
        for &pressure in path.cylinder_pressures() {
            keep(pressure);
        }
        let mut pressures = engine.wall_pressures().iter();
        for group in engine.wall_groups() {
            let (mut pressure, mut sound_speed, mut density) = (0.0, 0.0, 0.0);
            for (tap, &p) in group.taps.iter().zip(&mut pressures) {
                pressure += tap.weight * p;
                let (c, rho) = engine.wall_gas(tap);
                sound_speed += c;
                density += rho;
            }
            let taps = group.taps.len() as f64;
            keep(pressure);
            keep(sound_speed / taps);
            keep(density / taps);
        }

        for (i, (cylinder, counted)) in engine.cylinders().iter().zip(&mut self.counted).enumerate()
        {
            if cylinder.knocks() > *counted {
                *counted = cylinder.knocks();
                self.knocks
                    .push((self.angle, i as u32, cylinder.knock_intensity()));
            }
        }

        if self.origin.is_none() && self.angles.len() == MARGIN {
            self.origin = Some(self.angle.ceil());
        }
        let Some(origin) = self.origin else {
            return;
        };
        while self.angle >= origin + (self.ends.len() + 1) as f64 {
            self.ends.push(CycleEnd {
                throttle,
                chamber: engine.intake_chamber_pressure(),
                cylinders: engine
                    .cylinders()
                    .iter()
                    .map(|c| {
                        let spark = 2.0 * PI - c.model().combustion.commanded_angle();
                        (c.last_cycle().copied(), spark)
                    })
                    .collect(),
            });
        }
    }

    /// The angle of the last pushed sample [cycles].
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// The whole angle where cycle 0 starts: the first after 32 samples.
    pub fn origin(&self) -> Option<f64> {
        self.origin
    }

    /// The complete cycles, each with 32 samples beyond its end.
    pub fn cycles(&self) -> u32 {
        let (Some(origin), Some(last)) = (self.origin, self.angles.len().checked_sub(MARGIN + 1))
        else {
            return 0;
        };
        // Past the margin the first sample at or beyond a cycle's end is at
        // least 32 samples before the last one.
        (self.angles[last] - origin).floor().max(0.0) as u32
    }

    /// The first `cycles` cycles as a point, labelled with `rpm` and
    /// `throttle`.
    pub fn point(&self, cycles: u32, rpm: f64, throttle: f64) -> Result<Point, CaptureError> {
        if let Some(why) = &self.error {
            return Err(why.clone());
        }
        let have = self.cycles();
        let short = CaptureError::Short { have, want: cycles };
        let Some(origin) = self.origin else {
            return Err(short);
        };
        if cycles == 0 || cycles > have {
            return Err(short);
        }
        let count = cycles as usize;

        // Each cycle's samples, from the smallest step the crank took in it.
        let mut smallest = vec![f64::INFINITY; count];
        for (&angle, &turned) in self.angles.iter().zip(&self.turned) {
            let j = (angle - origin).floor();
            if j >= 0.0 && j < count as f64 {
                let s = &mut smallest[j as usize];
                *s = s.min(turned);
            }
        }
        let n = smallest
            .into_iter()
            .map(checked_samples_in)
            .collect::<Result<Vec<_>, _>>()?;

        let at_angles: Vec<f64> = n
            .iter()
            .enumerate()
            .flat_map(|(j, &n)| {
                (0..n).map(move |i| {
                    time_of(
                        &self.angles,
                        origin + j as f64 + f64::from(i) / f64::from(n),
                    )
                })
            })
            .collect();
        let fixed: Vec<f64> = (0..count * FIXED)
            .map(|k| time_of(&self.angles, origin + k as f64 / FIXED as f64))
            .collect();
        // The samples each cycle took, and so its speed.
        let speeds: Vec<f64> = (0..count)
            .map(|j| {
                let start = time_of(&self.angles, origin + j as f64);
                let end = time_of(&self.angles, origin + (j + 1) as f64);
                120.0 * f64::from(SAMPLE_RATE) / (end - start)
            })
            .collect();

        let sinc = Sinc::new();
        let mut cycle = self.cycle_values(count, &speeds)?.into_iter();
        let mut data = Vec::with_capacity(self.channels.len());
        for (channel, series) in self.channels.iter().zip(&self.series) {
            let values: Vec<f64> = match channel.rate {
                Rate::Angle => at_angles.iter().map(|&t| sinc.at(series, t)).collect(),
                Rate::Fixed64 => fixed.iter().map(|&t| linear(series, t)).collect(),
                Rate::Cycle => cycle.next().unwrap_or_default(),
            };
            data.push(match channel.sample {
                SampleType::F32 => Samples::F32(values.iter().map(|&v| v as f32).collect()),
                SampleType::I16 => Samples::quantise(&values).map_err(CaptureError::Sample)?,
            });
        }

        let knocks = self
            .knocks
            .iter()
            .filter_map(|&(angle, cylinder, intensity)| {
                let after = angle - origin;
                let j = after.floor();
                (j >= 0.0 && j < count as f64).then(|| {
                    let n = n[j as usize];
                    Knock {
                        cycle: j as u32,
                        sample: (((after - j) * f64::from(n)) as u32).min(n - 1),
                        cylinder,
                        intensity: intensity as f32,
                    }
                })
            })
            .collect();

        Ok(Point {
            rpm,
            throttle,
            n,
            knocks,
            channels: data,
        })
    }

    /// The `cycle` channels of the first `count` cycles, in their order.
    fn cycle_values(&self, count: usize, speeds: &[f64]) -> Result<Vec<Vec<f64>>, CaptureError> {
        let ends = &self.ends[..count];
        let mut out = vec![
            speeds.to_vec(),
            ends.iter().map(|end| end.throttle).collect(),
        ];
        if ends.iter().all(|end| end.chamber.is_some()) {
            out.push(ends.iter().filter_map(|end| end.chamber).collect());
        }
        for i in 0..self.counted.len() {
            let tallies = ends
                .iter()
                .map(|end| end.cylinders[i].0.ok_or(CaptureError::NoCycle))
                .collect::<Result<Vec<_>, _>>()?;
            for read in [
                |t: &CycleTally| t.work,
                |t: &CycleTally| t.trapped_air,
                |t: &CycleTally| t.trapped_fuel,
                |t: &CycleTally| t.residual,
                |t: &CycleTally| t.peak_pressure,
            ] {
                out.push(tallies.iter().map(read).collect());
            }
            out.push(ends.iter().map(|end| end.cylinders[i].1).collect());
        }
        Ok(out)
    }
}

/// The fractional sample index at which the crank was at `target`, linear
/// between the two angles that bracket it. `angles` rise, and `target` lies
/// among them.
fn time_of(angles: &[f64], target: f64) -> f64 {
    let after = angles
        .partition_point(|&a| a <= target)
        .clamp(1, angles.len() - 1);
    let (a, b) = (angles[after - 1], angles[after]);
    (after - 1) as f64 + (target - a) / (b - a)
}

/// `series` between its samples, on a straight line.
fn linear(series: &[f64], t: f64) -> f64 {
    let k = (t.floor() as usize).min(series.len() - 2);
    series[k] + (t - k as f64) * (series[k + 1] - series[k])
}

/// The band-limited reader of a series: a sinc under a Kaiser window.
struct Sinc {
    /// `I0(BETA)`.
    whole: f64,
}

impl Sinc {
    fn new() -> Self {
        Self { whole: i0(BETA) }
    }

    /// `series` at the fractional index `t`, which has [`TAPS`] / 2 samples on
    /// each side. The taps are scaled to add to one, so that a level comes
    /// through exactly.
    fn at(&self, series: &[f64], t: f64) -> f64 {
        if (t - t.round()).abs() < WHOLE {
            return series[t.round() as usize];
        }
        let half = TAPS / 2;
        let first = t.floor() as usize + 1 - half;
        let (mut sum, mut weights) = (0.0, 0.0);
        for (m, &x) in series.iter().enumerate().skip(first).take(TAPS) {
            let from = t - m as f64;
            let inside = (1.0 - (from / half as f64).powi(2)).max(0.0);
            let weight = (PI * from).sin() / (PI * from) * i0(BETA * inside.sqrt()) / self.whole;
            sum += weight * x;
            weights += weight;
        }
        sum / weights
    }
}

/// The modified Bessel function of the first kind, order zero.
fn i0(x: f64) -> f64 {
    let (mut term, mut sum) = (1.0, 1.0);
    let mut k = 1.0;
    while term > sum * 1e-17 {
        term *= (x / (2.0 * k)).powi(2);
        sum += term;
        k += 1.0;
    }
    sum
}

/// The head of a file of recordings of `path`, without its points. Refuses a
/// path with no solved engine.
pub fn header(
    engine: &str,
    environment: &Environment,
    settings: &Settings,
    sample_rate: u32,
    path: &EnginePath,
) -> Result<Header, CaptureError> {
    let solved = path.engine().ok_or(CaptureError::NotSolved)?;
    let (intakes, exhausts) = path.mouths();
    let walls = solved
        .wall_groups()
        .iter()
        .map(|group| {
            let (part, silencer) = match group.part {
                Part::Header => ("header", 0),
                Part::Collector => ("collector", 0),
                Part::Pipe => ("pipe", 0),
                Part::Catalyst => ("catalyst", 0),
                Part::Silencer(i) => ("silencer", i as u32),
                Part::Tail => ("tail", 0),
            };
            WallRecord {
                part: part.to_owned(),
                silencer,
                branch: group.branch as u32,
                metal: group.wall.metal.name.to_owned(),
                density: group.wall.metal.density,
                youngs_modulus: group.wall.metal.youngs_modulus,
                poisson_ratio: group.wall.metal.poisson_ratio,
                thickness: group.wall.thickness,
                diameter: group.diameter,
                length: group.length,
                area: group.area,
                along: group.along,
            }
        })
        .collect();
    Ok(Header {
        engine: engine.to_owned(),
        required: Vec::new(),
        sample_rate,
        cylinders: solved.cylinders().len() as u32,
        settings: settings.clone(),
        environment: EnvironmentRecord {
            pressure: environment.pressure,
            temperature: environment.temperature,
            relative_humidity: environment.relative_humidity,
        },
        exhaust_mouths: (0..exhausts)
            .map(|i| solved.exhaust_mouth(i).area)
            .collect(),
        intake_mouths: (0..intakes).map(|i| solved.intake_mouth(i).area).collect(),
        walls,
        channels: channels(path, solved),
        points: Vec::new(),
    })
}

/// The bytes of a point of `stored_cycles` cycles at a held `rpm` in a file of
/// `header`, its knock records aside, of which there are 16 bytes each.
pub fn payload_bytes(header: &Header, stored_cycles: u32, rpm: f64) -> u64 {
    let n = samples_in(rpm / 120.0 / f64::from(header.sample_rate)) as u64;
    let cycles = u64::from(stored_cycles);
    let data: u64 = header
        .channels
        .iter()
        .map(|channel| {
            let values = match channel.rate {
                Rate::Angle => n * cycles,
                Rate::Fixed64 => FIXED as u64 * cycles,
                Rate::Cycle => cycles,
            };
            let width = match channel.sample {
                SampleType::F32 => 4,
                SampleType::I16 => 2,
            };
            values * width
        })
        .sum();
    // The samples in each cycle, and the number of knocks.
    4 * cycles + 4 + data
}

/// Writes `bytes` to `path` so that it holds either what it held before or all
/// of them: by way of a new file beside it, renamed over it.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    static WRITES: AtomicU32 = AtomicU32::new(0);
    let name = path
        .file_name()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "not a file's path"))?;
    let mut temporary = std::ffi::OsString::from(".");
    temporary.push(name);
    temporary.push(format!(
        ".{}-{}.tmp",
        std::process::id(),
        WRITES.fetch_add(1, Ordering::Relaxed)
    ));
    let temporary = path.with_file_name(temporary);

    let mut file = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&temporary)?;
    let done = file
        .write_all(bytes)
        .and_then(|()| file.sync_all())
        .and_then(|()| fs::rename(&temporary, path));
    if done.is_err() {
        // The first error is the one to report.
        let _ = fs::remove_file(&temporary);
    }
    done
}

/// What [`compile`] says as it goes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Progress {
    /// Before anything is solved: what the point will be.
    Size {
        stored_cycles: u32,
        samples_per_cycle: u32,
        /// See [`payload_bytes`].
        payload_bytes: u64,
    },
    /// Once the engine is primed and one more cycle is run: how long that
    /// cycle took, and about how many are left.
    Time {
        per_cycle: Duration,
        cycles_left: u32,
        /// The threads the engine says it is being solved on.
        threads: usize,
    },
}

/// Why [`compile`] made nothing.
#[derive(Debug, Clone, PartialEq)]
pub enum CompileError {
    Settings(SettingsError),
    /// A speed or throttle that cannot be, or too long a point.
    Argument(&'static str),
    Engine(GasEngineError),
    Capture(CaptureError),
    /// Where [`compile_file`] cannot write its file.
    Write(String),
}

impl fmt::Display for CompileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Settings(why) => write!(f, "{why}"),
            Self::Argument(what) => write!(f, "refused: {what}"),
            Self::Engine(why) => write!(f, "{why}"),
            Self::Capture(why) => write!(f, "{why}"),
            Self::Write(why) => write!(f, "{why}"),
        }
    }
}

impl std::error::Error for CompileError {}

impl From<CaptureError> for CompileError {
    fn from(why: CaptureError) -> Self {
        Self::Capture(why)
    }
}

/// [`compile`] written to `out`, and the length of what was written. A folder
/// that is not there is refused before anything is solved, not after.
///
/// # Errors
///
/// As [`compile`], and for a file that cannot be written.
#[allow(clippy::too_many_arguments)]
pub fn compile_file(
    preset: &EnginePreset,
    environment: Environment,
    settings: &Settings,
    rpm: f64,
    throttle: f64,
    threads: usize,
    out: &Path,
    progress: impl FnMut(Progress),
) -> Result<usize, CompileError> {
    let folder = match out.parent() {
        Some(folder) if !folder.as_os_str().is_empty() => folder,
        _ => Path::new("."),
    };
    if !folder.is_dir() {
        return Err(CompileError::Write(format!(
            "there is no folder {} to write {} in",
            folder.display(),
            out.display()
        )));
    }
    let compiled = compile(
        preset,
        environment,
        settings,
        rpm,
        throttle,
        threads,
        progress,
    )?;
    let failed = |why: String| CompileError::Write(format!("writing {}: {why}", out.display()));
    let bytes = encode(&compiled, key(preset, &environment, settings))
        .map_err(|why| failed(why.to_string()))?;
    write_atomic(out, &bytes).map_err(|why| failed(why.to_string()))?;
    Ok(bytes.len())
}

/// `preset` solved at `rpm` and `throttle` and recorded as a file of one point
/// of [`Settings::cycles`] cycles and the run-on.
///
/// `threads` is the total number of solver threads, the calling one included,
/// and at least 1. Both pipe networks share them. The number changes the time
/// taken, never the file, so it is not one of the [`Settings`]. Helpers keep
/// their cores busy even while they wait: ask for no more than the spare cores.
/// More threads can be slower than 1. They help one point; for many points,
/// several compiles of one thread each, side by side, are the better use.
pub fn compile(
    preset: &EnginePreset,
    environment: Environment,
    settings: &Settings,
    rpm: f64,
    throttle: f64,
    threads: usize,
    mut progress: impl FnMut(Progress),
) -> Result<Compiled, CompileError> {
    settings.check().map_err(CompileError::Settings)?;
    if !(rpm > 0.0 && rpm.is_finite()) {
        return Err(CompileError::Argument("rpm must be above 0"));
    }
    if !(0.0..=1.0).contains(&throttle) {
        return Err(CompileError::Argument("throttle must be 0 to 1"));
    }
    if threads == 0 {
        return Err(CompileError::Argument("threads must be at least 1"));
    }
    let turned = rpm / 120.0 / f64::from(SAMPLE_RATE);
    let samples_per_cycle = checked_samples_in(turned)?;
    let stored = settings.cycles(rpm).saturating_add(1);
    if stored as usize > MAX_CYCLES {
        return Err(CompileError::Argument("more cycles than a point holds"));
    }

    // The block, primed as a render primes it.
    let dt = 1.0 / PHYSICS_HZ;
    let mut block = preset.block(environment);
    block.throttle = throttle;
    let mut driveline = Driveline::new(preset);
    driveline.rpm = rpm;
    driveline.throttle = throttle;
    for _ in 0..PRIME_STEPS {
        driveline.govern_idle(&mut block, dt);
        block.update(dt, rpm);
    }

    let grid = Grid {
        cell_length: settings.cell_length,
        cfl: settings.cfl,
    };
    let mut path =
        EnginePath::new(&block, SAMPLE_RATE as f32, grid).map_err(CompileError::Engine)?;
    let engine = path.engine_mut().ok_or(CaptureError::NotSolved)?;
    engine.set_threads(threads);
    let head = header(preset.name, &environment, settings, SAMPLE_RATE, &path)?;
    progress(Progress::Size {
        stored_cycles: stored,
        samples_per_cycle,
        payload_bytes: payload_bytes(&head, stored, rpm),
    });
    path.prime(rpm);
    if let Some(why) = path.failure() {
        return Err(CaptureError::Solver(why).into());
    }

    let (intakes, exhausts) = path.mouths();
    let mut intake = vec![0.0; intakes];
    let mut exhaust = vec![0.0; exhausts];
    let control = (f64::from(SAMPLE_RATE) / PHYSICS_HZ).round() as u64;
    let settling = settings.settling(rpm);
    let settle = (f64::from(settling) / turned).round() as u64;
    let one_cycle = u64::from(samples_per_cycle);
    let started = Instant::now();
    let mut capture = None;
    let mut k = 0_u64;
    while capture
        .as_ref()
        .is_none_or(|c: &Capture| c.cycles() < stored)
    {
        if k == settle {
            capture = Some(Capture::new(&path)?);
        }
        if k.is_multiple_of(control) {
            driveline.govern_idle(&mut block, dt);
            block.report_cylinder_knocks(&path.knocks());
            block.update(dt, rpm);
            path.update(&block);
        }
        path.step(turned, &mut exhaust, &mut intake);
        if let Some(why) = path.failure() {
            return Err(CaptureError::Solver(why).into());
        }
        if let Some(capture) = &mut capture {
            capture.push(&path, turned, block.throttle);
        }
        k += 1;
        if k == one_cycle {
            let engine = path.engine().ok_or(CaptureError::NotSolved)?;
            // The settling, the cycles stored and the part of one before them,
            // less the one just run.
            progress(Progress::Time {
                per_cycle: started.elapsed(),
                cycles_left: settling.saturating_add(stored),
                threads: engine.threads(),
            });
        }
    }
    // The loop ends only with a capture made.
    let point = match capture {
        Some(capture) => capture.point(stored, rpm, throttle)?,
        None => {
            return Err(CaptureError::Short {
                have: 0,
                want: stored,
            }
            .into())
        }
    };
    Ok(Compiled {
        header: head,
        points: vec![point],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_resampler_reads_a_sine_between_its_samples() {
        let sinc = Sinc::new();
        for hz in [100.0, 1000.0, 6000.0, 12000.0, 18000.0] {
            let omega = 2.0 * PI * hz / f64::from(SAMPLE_RATE);
            let series: Vec<f64> = (0..96).map(|k| (omega * k as f64).sin()).collect();
            let worst = (0..64)
                .map(|offset| {
                    let t = 40.0 + f64::from(offset) / 64.0;
                    (sinc.at(&series, t) - (omega * t).sin()).abs()
                })
                .fold(0.0, f64::max);
            let db = 20.0 * worst.log10();
            println!("{hz} Hz: {db:.1} dB");
            assert!(db <= -70.0, "{hz} Hz: {db:.1} dB");
        }
    }
}
