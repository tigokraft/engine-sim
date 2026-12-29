//! One point of a compiled engine played as a source of gas signals: the
//! recorded cycles looped at any pace the synth's crank sets.
//!
//! A position, in cycles, moves on with the crank. Cycle `j`'s sample `i` was
//! taken at `j + i / n_j`, `n_j` being the samples of that cycle. Of the `S`
//! stored cycles `L = S - 1` are looped and the last is a run-on: after the
//! first pass, the first eighth of each pass fades from the run-on, which
//! carries on from where the loop ended, into the first cycle.
//!
//! Channels at the angle's rate are read through a windowed sinc, those at 64
//! values a cycle linearly. Both run on into the neighbouring stored cycle and
//! stop at the two ends of the data. There is no blending between points.
//!
//! Everything is decoded, checked and allocated when the source is built;
//! playing it allocates nothing, locks nothing and cannot fail.

use std::f64::consts::PI;
use std::fmt;
use std::sync::Arc;

use super::format::{Compiled, Point, Rate, WallRecord};
use crate::audio::gas_source::GasSource;
use crate::audio::wall_noise::WallVoice;
use crate::materials::{self, Metal, Wall};
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_duct::DuctError;
use crate::physics::gas_engine::MouthState;
use crate::physics::gas_exhaust::walls::{Part, WallGroup};
use crate::physics::gas_exhaust::MouthGas;

/// Taps of the sinc, and the samples of it before the one at or under the
/// place read.
const TAPS: usize = 32;
const BEFORE: usize = TAPS / 2 - 1;
/// Phases the sinc is tabulated at, linear between them.
const PHASES: usize = 256;
/// Shape of the sinc's Kaiser window.
const BETA: f64 = 8.0;
/// Values in each cycle of a `fixed64` channel.
const FIXED: usize = 64;
/// Share of the loop's first cycle over which the run-on fades out.
const FADE: f64 = 0.125;

/// Why a compiled file cannot be played.
#[derive(Debug, Clone, PartialEq)]
pub enum PlayError {
    /// The file was compiled at another sample rate.
    SampleRate { file: u32, asked: f32 },
    /// The file has no such point.
    Point { point: usize, points: usize },
    /// Too few stored cycles to loop one and have one to run on into.
    Cycles(usize),
    /// The file's engine has another number of cylinders than the block's.
    Cylinders { file: u32, engine: usize },
    /// A channel is missing, or not of the rate and length it is read at.
    Channel(String),
    /// A wall is of a part there is none of.
    Wall(String),
    /// A cycle of no samples, or a knock outside the point. A file that was
    /// read has neither.
    Layout(&'static str),
    /// A value a mouth's radiator is built or tuned from that is none: an
    /// area that is not above 0 and finite, or a density or sound speed that
    /// is not above 0.
    Mouth(String),
    /// A channel with a value that is not finite.
    NotFinite(String),
}

impl fmt::Display for PlayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SampleRate { file, asked } => {
                write!(f, "compiled at {file} Hz, asked to play at {asked} Hz")
            }
            Self::Point { point, points } => write!(f, "no point {point} among {points}"),
            Self::Cycles(n) => write!(f, "{n} stored cycles, at least 2 are needed"),
            Self::Cylinders { file, engine } => {
                write!(f, "compiled for {file} cylinders, the engine has {engine}")
            }
            Self::Channel(name) => write!(f, "channel {name:?} is missing or of the wrong size"),
            Self::Wall(part) => write!(f, "unknown wall part {part:?}"),
            Self::Layout(what) => write!(f, "{what}"),
            Self::Mouth(what) => write!(f, "{what} cannot be a mouth's"),
            Self::NotFinite(name) => write!(f, "channel {name:?} has a value that is not finite"),
        }
    }
}

impl std::error::Error for PlayError {}

/// The stretch of exhaust a record is of, without its taps: the file has the
/// weighted sum of their pressures.
fn wall_group(record: &WallRecord) -> Result<WallGroup, PlayError> {
    let part = match record.part.as_str() {
        "header" => Part::Header,
        "collector" => Part::Collector,
        "pipe" => Part::Pipe,
        "catalyst" => Part::Catalyst,
        "silencer" => Part::Silencer(record.silencer as usize),
        "tail" => Part::Tail,
        other => return Err(PlayError::Wall(other.to_string())),
    };
    Ok(WallGroup {
        part,
        branch: record.branch as usize,
        wall: Wall {
            thickness: record.thickness,
            metal: Metal {
                name: materials::intern(&record.metal),
                density: record.density,
                youngs_modulus: record.youngs_modulus,
                poisson_ratio: record.poisson_ratio,
            },
        },
        diameter: record.diameter,
        length: record.length,
        area: record.area,
        along: record.along,
        taps: Vec::new(),
    })
}

/// A mouth's signals. The volume flow is at the angle's rate, the gas at its
/// lip at 64 values a cycle.
#[derive(Debug)]
struct Mouth {
    area: f64,
    volume_flow: Vec<f32>,
    density: Vec<f32>,
    sound_speed: Vec<f32>,
    excess: Vec<f32>,
}

/// A wall's signals: the pressure at the angle's rate, the gas behind it at 64
/// values a cycle.
#[derive(Debug)]
struct Behind {
    pressure: Vec<f32>,
    sound_speed: Vec<f32>,
    density: Vec<f32>,
}

/// One point, decoded.
#[derive(Debug)]
struct Data {
    /// Samples of each stored cycle, and where each cycle begins among them.
    n: Vec<u32>,
    start: Vec<usize>,
    /// Cycles looped.
    looped: usize,
    intake: Vec<Mouth>,
    exhaust: Vec<Mouth>,
    cylinders: Vec<Vec<f32>>,
    walls: Vec<Behind>,
    groups: Vec<WallGroup>,
    /// The looped cycles' knocks in order: position [cycles], cylinder,
    /// intensity.
    knocks: Vec<(f64, usize, f64)>,
    kernel: Vec<[f64; TAPS]>,
    rpm: f64,
}

/// Modified Bessel function of the first kind, order zero.
fn bessel_i0(x: f64) -> f64 {
    let (mut term, mut sum) = (1.0, 1.0);
    for k in 1..40 {
        term *= (0.5 * x / f64::from(k)).powi(2);
        sum += term;
    }
    sum
}

/// The windowed sinc for each phase from 0 to 1 inclusive, each of unit sum.
fn kernel() -> Vec<[f64; TAPS]> {
    (0..=PHASES)
        .map(|row| {
            let phase = row as f64 / PHASES as f64;
            let mut taps: [f64; TAPS] = std::array::from_fn(|m| {
                let x = m as f64 - BEFORE as f64 - phase;
                let sinc = if x == 0.0 {
                    1.0
                } else if x == x.round() {
                    0.0
                } else {
                    (PI * x).sin() / (PI * x)
                };
                let edge = x / (TAPS / 2) as f64;
                sinc * bessel_i0(BETA * (1.0 - edge * edge).max(0.0).sqrt())
            });
            let sum: f64 = taps.iter().sum();
            for tap in &mut taps {
                *tap /= sum;
            }
            taps
        })
        .collect()
}

/// Where one position falls among the samples of both rates.
#[derive(Clone, Copy)]
struct Place {
    at: [usize; TAPS],
    weight: [f64; TAPS],
    /// The two values of a `fixed64` channel and the way from one to the other.
    fixed: (usize, usize, f64),
}

/// A position as it is read: one place, or two with the share of the second.
struct Reading {
    first: Place,
    second: Option<(Place, f64)>,
}

impl Reading {
    fn mix(&self, read: impl Fn(&Place) -> f64) -> f64 {
        let first = read(&self.first);
        match &self.second {
            Some((second, share)) => (1.0 - share) * first + share * read(second),
            None => first,
        }
    }

    /// A channel at the angle's rate.
    fn angle(&self, channel: &[f32]) -> f64 {
        self.mix(|place| {
            let taps = place.at.iter().zip(&place.weight);
            taps.map(|(&i, &w)| w * f64::from(channel[i])).sum()
        })
    }

    /// A channel of 64 values a cycle.
    fn fixed(&self, channel: &[f32]) -> f64 {
        self.mix(|place| {
            let (a, b, t) = place.fixed;
            (1.0 - t) * f64::from(channel[a]) + t * f64::from(channel[b])
        })
    }
}

impl Data {
    /// The place `frac` of the way through stored cycle `cycle`.
    fn place(&self, cycle: usize, frac: f64) -> Place {
        let samples = self.start[self.n.len()];
        let x = frac * f64::from(self.n[cycle]);
        let whole = x as usize;
        let phase = (x - whole as f64) * PHASES as f64;
        let row = (phase as usize).min(PHASES - 1);
        let t = phase - row as f64;
        let (under, over) = (&self.kernel[row], &self.kernel[row + 1]);
        let first = self.start[cycle] + whole;
        let fixed = (cycle as f64 + frac) * FIXED as f64;
        let a = fixed as usize;
        let last = FIXED * self.n.len() - 1;
        Place {
            at: std::array::from_fn(|m| (first + m).saturating_sub(BEFORE).min(samples - 1)),
            weight: std::array::from_fn(|m| (1.0 - t) * under[m] + t * over[m]),
            fixed: (a.min(last), (a + 1).min(last), fixed - a as f64),
        }
    }

    fn reading(&self, position: f64) -> Reading {
        let whole = position as u64;
        let frac = position - whole as f64;
        let cycle = (whole % self.looped as u64) as usize;
        let later = whole >= self.looped as u64;
        if later && cycle == 0 && frac < FADE {
            Reading {
                first: self.place(self.looped, frac),
                second: Some((self.place(0, frac), frac / FADE)),
            }
        } else {
            Reading {
                first: self.place(cycle, frac),
                second: None,
            }
        }
    }
}

/// A compiled point as a [`GasSource`].
#[derive(Debug, Clone)]
pub struct CompiledSource {
    data: Arc<Data>,
    /// [cycles]; never negative.
    position: f64,
    /// The next knock, and the position its pass began at.
    next_knock: usize,
    pass: u64,
    /// Each cylinder's knocks so far and the last one's intensity.
    knocked: Vec<(u64, f64)>,
    intake: Vec<MouthState>,
    exhaust: Vec<MouthState>,
    pressures: Vec<f64>,
    /// Each wall's pressure sum, and the sound speed and density behind it.
    sums: Vec<f64>,
    gas: Vec<(f64, f64)>,
}

/// The signals of `point` of `file`, each found and of its right size.
struct Channels<'a> {
    file: &'a Compiled,
    point: &'a Point,
    samples: usize,
}

impl Channels<'_> {
    fn take(&self, name: String, rate: Rate) -> Result<Vec<f32>, PlayError> {
        let count = match rate {
            Rate::Angle => self.samples,
            Rate::Fixed64 => FIXED * self.point.n.len(),
            Rate::Cycle => self.point.n.len(),
        };
        let channels = &self.file.header.channels;
        let values: Vec<f32> = channels
            .iter()
            .position(|c| c.name == name && c.rate == rate)
            .and_then(|i| self.point.channels.get(i))
            .filter(|values| values.len() == count)
            .map(|values| (0..count).map(|i| values.value(i) as f32).collect())
            .ok_or_else(|| PlayError::Channel(name.clone()))?;
        // Every channel played comes through here: none is checked again.
        if values.iter().all(|x| x.is_finite()) {
            Ok(values)
        } else {
            Err(PlayError::NotFinite(name))
        }
    }

    fn mouths(&self, side: &str, areas: &[f64]) -> Result<Vec<Mouth>, PlayError> {
        areas
            .iter()
            .enumerate()
            .map(|(i, &area)| {
                let take = |signal: &str, rate| self.take(format!("{side}{i}.{signal}"), rate);
                // As the radiators take them, in `f32`.
                let above = |x: f32| x > 0.0 && x.is_finite();
                if !above(area as f32) {
                    return Err(PlayError::Mouth(format!("{side}{i}.area")));
                }
                let gas = |signal: &str, ok: &dyn Fn(f32) -> bool| {
                    let values = take(signal, Rate::Fixed64)?;
                    if values.iter().all(|&x| ok(x)) {
                        Ok(values)
                    } else {
                        Err(PlayError::Mouth(format!("{side}{i}.{signal}")))
                    }
                };
                Ok(Mouth {
                    area,
                    volume_flow: take("volume_flow", Rate::Angle)?,
                    density: gas("density", &above)?,
                    sound_speed: gas("sound_speed", &above)?,
                    // Nothing or less where the mouth draws the air outside.
                    excess: take("excess", Rate::Fixed64)?,
                })
            })
            .collect()
    }
}

impl CompiledSource {
    /// Point `point` of `file`, at its start, for the engine of `block` heard
    /// at `sample_rate`. The file is not read again.
    pub fn new(
        block: &EngineBlock,
        sample_rate: f32,
        file: &Compiled,
        point: usize,
    ) -> Result<Self, PlayError> {
        let header = &file.header;
        if header.sample_rate as f32 != sample_rate {
            return Err(PlayError::SampleRate {
                file: header.sample_rate,
                asked: sample_rate,
            });
        }
        let stored = file.points.get(point).ok_or(PlayError::Point {
            point,
            points: file.points.len(),
        })?;
        let cycles = stored.n.len();
        if cycles < 2 {
            return Err(PlayError::Cycles(cycles));
        }
        let cylinders = block.firing.len();
        if header.cylinders as usize != cylinders {
            return Err(PlayError::Cylinders {
                file: header.cylinders,
                engine: cylinders,
            });
        }
        if stored.n.contains(&0) {
            return Err(PlayError::Layout("a cycle of no samples"));
        }
        let mut start = vec![0];
        for &n in &stored.n {
            start.push(start[start.len() - 1] + n as usize);
        }
        let looped = cycles - 1;
        let mut knocks = Vec::new();
        for knock in &stored.knocks {
            let (cycle, cylinder) = (knock.cycle as usize, knock.cylinder as usize);
            let n = stored.n.get(cycle).copied().unwrap_or(0);
            if knock.sample >= n || cylinder >= cylinders {
                return Err(PlayError::Layout("a knock outside the point"));
            }
            if cycle < looped {
                let at = cycle as f64 + f64::from(knock.sample) / f64::from(n);
                knocks.push((at, cylinder, f64::from(knock.intensity)));
            }
        }
        knocks.sort_by(|a, b| a.0.total_cmp(&b.0));

        let channels = Channels {
            file,
            point: stored,
            samples: start[cycles],
        };
        let data = Data {
            intake: channels.mouths("intake", &header.intake_mouths)?,
            exhaust: channels.mouths("exhaust", &header.exhaust_mouths)?,
            cylinders: (0..cylinders)
                .map(|i| channels.take(format!("cylinder{i}.pressure"), Rate::Angle))
                .collect::<Result<_, _>>()?,
            walls: (0..header.walls.len())
                .map(|i| {
                    let take =
                        |signal: &str, rate| channels.take(format!("wall{i}.{signal}"), rate);
                    Ok(Behind {
                        pressure: take("pressure", Rate::Angle)?,
                        sound_speed: take("sound_speed", Rate::Fixed64)?,
                        density: take("density", Rate::Fixed64)?,
                    })
                })
                .collect::<Result<_, _>>()?,
            groups: header
                .walls
                .iter()
                .map(wall_group)
                .collect::<Result<_, _>>()?,
            n: stored.n.clone(),
            start,
            looped,
            knocks,
            kernel: kernel(),
            rpm: stored.rpm,
        };

        let silent = |mouth: &Mouth| MouthState {
            area: mouth.area,
            gas: MouthGas {
                density: 0.0,
                sound_speed: 0.0,
                excess: 0.0,
            },
            volume_flow: 0.0,
        };
        let mut source = Self {
            position: 0.0,
            next_knock: 0,
            pass: 0,
            knocked: vec![(0, 0.0); cylinders],
            intake: data.intake.iter().map(silent).collect(),
            exhaust: data.exhaust.iter().map(silent).collect(),
            pressures: vec![0.0; cylinders],
            sums: vec![0.0; data.walls.len()],
            gas: vec![(0.0, 0.0); data.walls.len()],
            data: Arc::new(data),
        };
        // The mouths' gas is asked for before the first sample.
        source.read();
        Ok(source)
    }

    /// Takes every signal at the present position.
    fn read(&mut self) {
        let data = &*self.data;
        let reading = data.reading(self.position);
        let intake = self.intake.iter_mut().zip(&data.intake);
        let exhaust = self.exhaust.iter_mut().zip(&data.exhaust);
        for (state, mouth) in intake.chain(exhaust) {
            state.gas = MouthGas {
                density: reading.fixed(&mouth.density),
                sound_speed: reading.fixed(&mouth.sound_speed),
                excess: reading.fixed(&mouth.excess),
            };
            state.volume_flow = reading.angle(&mouth.volume_flow);
        }
        for (out, channel) in self.pressures.iter_mut().zip(&data.cylinders) {
            *out = reading.angle(channel);
        }
        let walls = self.sums.iter_mut().zip(&mut self.gas);
        for ((sum, gas), wall) in walls.zip(&data.walls) {
            *sum = reading.angle(&wall.pressure);
            *gas = (
                reading.fixed(&wall.sound_speed),
                reading.fixed(&wall.density),
            );
        }
    }

    /// Goes to the start of the last looped cycle, and gives how far one
    /// sample turns there at the point's pace.
    pub(crate) fn rewind(&mut self) -> f64 {
        let last = self.data.looped - 1;
        self.position = last as f64;
        (self.next_knock, self.pass) = (0, 0);
        1.0 / f64::from(self.data.n[last])
    }

    /// Whether the first pass is over.
    pub(crate) fn has_looped(&self) -> bool {
        self.position >= self.data.looped as f64
    }

    /// Counts knocks from here.
    pub(crate) fn forget_knocks(&mut self) {
        self.knocked.fill((0, 0.0));
    }

    /// Goes to `position` [cycles] as one that has counted `knocked` by
    /// then.
    #[cfg(test)]
    pub(crate) fn continue_from(&mut self, position: f64, knocked: &[(u64, f64)]) {
        self.position = position;
        (self.next_knock, self.pass) = (0, 0);
        self.knock_to_here();
        self.knocked.copy_from_slice(knocked);
        self.read();
    }

    /// Counts the knocks the position has reached.
    fn knock_to_here(&mut self) {
        while let Some(&(at, cylinder, intensity)) = self.data.knocks.get(self.next_knock) {
            if self.position < self.pass as f64 + at {
                break;
            }
            if let Some((count, last)) = self.knocked.get_mut(cylinder) {
                *count += 1;
                *last = intensity;
            }
            self.next_knock += 1;
            if self.next_knock == self.data.knocks.len() {
                self.next_knock = 0;
                self.pass += self.data.looped as u64;
            }
        }
    }
}

impl GasSource for CompiledSource {
    fn mouths(&self) -> (usize, usize) {
        (self.intake.len(), self.exhaust.len())
    }

    /// Moves on by `turned`. A crank that stands, goes back or gives no number
    /// does not move it, and it moves at most a cycle at once.
    fn turn(&mut self, turned: f64) {
        if turned > 0.0 {
            self.position += turned.min(1.0);
        }
    }

    fn next_sample(&mut self, intake: &mut [f64], exhaust: &mut [f64]) -> Result<(), DuctError> {
        self.read();
        self.knock_to_here();
        let flows = |out: &mut [f64], mouths: &[MouthState]| {
            for (out, mouth) in out.iter_mut().zip(mouths) {
                *out = mouth.gas.density * mouth.volume_flow;
            }
        };
        flows(intake, &self.intake);
        flows(exhaust, &self.exhaust);
        Ok(())
    }

    fn intake_mouth(&self, mouth: usize) -> MouthState {
        self.intake[mouth]
    }

    fn exhaust_mouth(&self, mouth: usize) -> MouthState {
        self.exhaust[mouth]
    }

    fn cylinder_pressures(&self) -> &[f64] {
        &self.pressures
    }

    fn wall_groups(&self) -> &[WallGroup] {
        &self.data.groups
    }

    fn drive_walls(&self, walls: &mut WallVoice) {
        walls.step_groups(&self.sums, |i| self.gas.get(i).copied().unwrap_or_default());
    }

    fn knock(&self, cylinder: usize) -> (u64, f64) {
        self.knocked.get(cylinder).copied().unwrap_or_default()
    }

    fn crank_phase(&self) -> f64 {
        self.position.rem_euclid(1.0)
    }

    /// The synth's crank leads.
    fn next_phase(&self) -> Option<f64> {
        None
    }

    fn rpm(&self) -> f64 {
        self.data.rpm
    }
}

#[cfg(test)]
mod direct;

#[cfg(test)]
mod tests {
    use super::super::format::{
        Channel, EnvironmentRecord, Header, Knock, SampleType, Samples, Settings,
    };
    use super::*;
    use crate::audio::gas_path::{EnginePath, NotSolved};
    use crate::audio::MAX_CYLINDERS;
    use crate::bench::EnginePreset;
    use crate::environment::Environment;
    use crate::physics::gas_engine::GasEngine;
    use crate::physics::pipework::build::Grid;
    use std::f64::consts::TAU;

    const FS: f32 = 48_000.0;
    /// Samples of the stored cycles: four looped and a run-on.
    const N: [u32; 5] = [1400, 1403, 1398, 1405, 1401];

    fn s65() -> EngineBlock {
        let preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
        preset.block(Environment::default())
    }

    /// Every channel the player reads, at its rate.
    fn channels() -> Vec<(String, Rate)> {
        let mut out = Vec::new();
        for mouth in ["exhaust0", "exhaust1", "intake0"] {
            out.push((format!("{mouth}.volume_flow"), Rate::Angle));
            for signal in ["density", "sound_speed", "excess"] {
                out.push((format!("{mouth}.{signal}"), Rate::Fixed64));
            }
        }
        for i in 0..8 {
            out.push((format!("cylinder{i}.pressure"), Rate::Angle));
        }
        for i in 0..2 {
            out.push((format!("wall{i}.pressure"), Rate::Angle));
            out.push((format!("wall{i}.sound_speed"), Rate::Fixed64));
            out.push((format!("wall{i}.density"), Rate::Fixed64));
        }
        out
    }

    fn wall(part: &str) -> WallRecord {
        WallRecord {
            part: part.to_string(),
            silencer: 0,
            branch: 0,
            metal: "steel".to_string(),
            density: 7_800.0,
            youngs_modulus: 2.0e11,
            poisson_ratio: 0.3,
            thickness: 0.0015,
            diameter: 0.06,
            length: 1.0,
            area: 0.2,
            along: 0.5,
        }
    }

    /// Eight cylinders, two tailpipes, an intake mouth and two walls, stored
    /// cycles of `n` samples; `signal` of a channel, its cycle and the share
    /// of the cycle gone.
    fn compiled(n: &[u32], signal: impl Fn(&str, usize, f64) -> f64) -> Compiled {
        let data = channels()
            .iter()
            .map(|(name, rate)| {
                let values = n.iter().enumerate().flat_map(|(j, &n)| {
                    let count = if *rate == Rate::Angle {
                        n as usize
                    } else {
                        FIXED
                    };
                    let signal = &signal;
                    (0..count).map(move |i| signal(name, j, i as f64 / count as f64) as f32)
                });
                Samples::F32(values.collect())
            })
            .collect();
        Compiled {
            header: Header {
                engine: "test".to_string(),
                required: Vec::new(),
                sample_rate: FS as u32,
                cylinders: 8,
                settings: Settings {
                    cell_length: 0.08,
                    cfl: 0.9,
                    settle_cycles: 20,
                    settle_seconds: 0.0,
                    min_cycles: 5,
                    seconds: 1.0,
                },
                environment: EnvironmentRecord {
                    pressure: 101_325.0,
                    temperature: 293.0,
                    relative_humidity: 0.5,
                },
                exhaust_mouths: vec![0.003, 0.003],
                intake_mouths: vec![0.005],
                walls: vec![wall("header"), wall("tail")],
                channels: channels()
                    .into_iter()
                    .map(|(name, rate)| Channel {
                        name,
                        unit: String::new(),
                        sample: SampleType::F32,
                        rate,
                    })
                    .collect(),
                points: Vec::new(),
            },
            points: vec![Point {
                rpm: 4_100.0,
                throttle: 1.0,
                n: n.to_vec(),
                knocks: Vec::new(),
                channels: data,
            }],
        }
    }

    fn source(file: &Compiled) -> CompiledSource {
        CompiledSource::new(&s65(), FS, file, 0).unwrap()
    }

    fn step(source: &mut CompiledSource, turned: f64) {
        source.turn(turned);
        source.next_sample(&mut [0.0], &mut [0.0, 0.0]).unwrap();
    }

    /// Whether a channel is of the gas at a mouth's lip, which must be that of
    /// a gas.
    fn is_gas(name: &str) -> bool {
        let mouth = name.starts_with("exhaust") || name.starts_with("intake");
        mouth && !name.ends_with("volume_flow")
    }

    /// Stored cycles' amplitudes drift by a few percent, continuous from each
    /// cycle into the next, as a solve is.
    const SIZE: [f64; 6] = [1.0, 1.03, 0.98, 1.04, 1.08, 1.05];

    fn wave(k: usize, j: usize, frac: f64) -> f64 {
        let size = SIZE[j] + (SIZE[j + 1] - SIZE[j]) * frac;
        size * ((TAU * 3.0 * frac + 0.3 + 0.015 * k as f64).cos() + 0.3)
    }

    /// The channels at the angle's rate, the `k`th of them holding wave `k`.
    fn angle_names() -> Vec<String> {
        channels()
            .into_iter()
            .filter(|(_, rate)| *rate == Rate::Angle)
            .map(|(name, _)| name)
            .collect()
    }

    fn drifting() -> Compiled {
        let names = angle_names();
        compiled(&N, |name, j, frac| {
            names
                .iter()
                .position(|n| n == name)
                .map_or(1.0, |k| wave(k, j, frac))
        })
    }

    /// Every channel at the angle's rate as it now stands, in their order.
    fn outputs(source: &CompiledSource) -> Vec<f64> {
        let mut out = vec![
            source.exhaust_mouth(0).volume_flow,
            source.exhaust_mouth(1).volume_flow,
            source.intake_mouth(0).volume_flow,
        ];
        // In the order of `channels`: intake after the tailpipes.
        out.extend_from_slice(source.cylinder_pressures());
        out.extend_from_slice(&source.sums);
        out
    }

    /// The largest step of any channel from `before` to `after`, `turned` of a
    /// cycle from `position`, over the largest the stored cycles take at that
    /// crank angle.
    fn step_ratio(before: &[f64], after: &[f64], position: f64, turned: f64) -> f64 {
        let from = position.rem_euclid(1.0);
        before
            .iter()
            .zip(after)
            .enumerate()
            .map(|(k, (a, b))| {
                let largest = (0..5)
                    .map(|j| (wave(k, j, from + turned) - wave(k, j, from)).abs())
                    .fold(0.0, f64::max);
                (b - a).abs() / largest
            })
            .fold(0.0, f64::max)
    }

    /// A harmonic of the cycle stored at `i / n_j` comes back at any pace, to
    /// within 1e-3 of its peak.
    #[test]
    fn a_harmonic_is_read_at_the_angle_turned() {
        let harmonic = |angle: f64| (TAU * 40.0 * angle).sin();
        let file = compiled(
            &N,
            |name, _, frac| {
                if is_gas(name) {
                    1.2
                } else {
                    harmonic(frac)
                }
            },
        );
        for ripple in [0.0, 0.5] {
            let mut source = source(&file);
            let (mut angle, mut worst, mut k) = (0.0, 0.0f64, 0);
            while angle < 10.0 {
                let turned = (1.0 + ripple * (0.01 * f64::from(k)).sin()) / 1405.3;
                k += 1;
                angle += turned;
                source.turn(turned);
                let (mut intake, mut exhaust) = ([0.0], [0.0; 2]);
                source.next_sample(&mut intake, &mut exhaust).unwrap();
                // The data begin at angle 0: nothing for the sinc before it.
                if angle * f64::from(N[0]) < TAPS as f64 / 2.0 {
                    continue;
                }
                let want = harmonic(angle);
                let density = f64::from(1.2f32);
                for (got, flow) in [
                    (source.exhaust_mouth(1).volume_flow, exhaust[1]),
                    (source.intake_mouth(0).volume_flow, intake[0]),
                ] {
                    worst = worst.max((got - want).abs());
                    assert!((flow - density * got).abs() < 1e-12);
                }
                assert!((source.cylinder_pressures()[7] - want).abs() < 1e-3);
            }
            println!("ripple {ripple}: worst error {worst:.2e}");
            assert!(worst < 1e-3, "ripple {ripple}: {worst}");
        }
    }

    /// Each signal is taken from its own channel.
    #[test]
    fn every_signal_comes_from_its_own_channel() {
        let names = channels();
        let value = |name: &str| names.iter().position(|(n, _)| n == name).unwrap() as f64 + 1.0;
        let file = compiled(&N, |name, _, _| value(name));
        let mut source = source(&file);
        step(&mut source, 0.3);
        let near = |got: f64, name: &str| {
            assert!((got - value(name)).abs() < 1e-9, "{name}: {got}");
        };
        for (side, i, mouth) in [
            ("exhaust", 0, source.exhaust_mouth(0)),
            ("exhaust", 1, source.exhaust_mouth(1)),
            ("intake", 0, source.intake_mouth(0)),
        ] {
            near(mouth.volume_flow, &format!("{side}{i}.volume_flow"));
            near(mouth.gas.density, &format!("{side}{i}.density"));
            near(mouth.gas.sound_speed, &format!("{side}{i}.sound_speed"));
            near(mouth.gas.excess, &format!("{side}{i}.excess"));
        }
        assert_eq!(source.exhaust_mouth(0).area, 0.003);
        assert_eq!(source.intake_mouth(0).area, 0.005);
        for (i, &p) in source.cylinder_pressures().iter().enumerate() {
            near(p, &format!("cylinder{i}.pressure"));
        }
        for i in 0..2 {
            near(source.sums[i], &format!("wall{i}.pressure"));
            near(source.gas[i].0, &format!("wall{i}.sound_speed"));
            near(source.gas[i].1, &format!("wall{i}.density"));
        }
        assert_eq!(source.mouths(), (1, 2));
        assert_eq!(source.rpm(), 4_100.0);
        assert!((source.crank_phase() - 0.3).abs() < 1e-12);
        assert_eq!(source.next_phase(), None);
    }

    /// Stored cycles whose amplitude drifts by a few percent: the first pass
    /// is the data as it is, and no wrap of the loop steps more than twice as
    /// far as the stored cycles do at that crank angle.
    #[test]
    fn the_loop_wraps_without_a_step() {
        let file = drifting();
        assert_eq!(angle_names().len(), 13);

        let mut data = source(&file);
        for (j, &n) in N.iter().enumerate().take(4) {
            for i in (0..n).step_by(7) {
                data.position = j as f64 + f64::from(i) / f64::from(n);
                data.read();
                for (k, got) in outputs(&data).into_iter().enumerate() {
                    let want = f64::from(wave(k, j, f64::from(i) / f64::from(n)) as f32);
                    assert!((got - want).abs() < 1e-6, "{j} {i} {k}: {got}, {want}");
                }
            }
        }

        let mut source = source(&file);
        let turned = 1.0 / 1401.7;
        let (mut position, mut last) = (0.0, outputs(&source));
        let (mut worst, mut wraps) = (0.0f64, [false; 3]);
        while position < 12.2 {
            position += turned;
            step(&mut source, turned);
            let now = outputs(&source);
            let pass = (position / 4.0).round() as usize;
            let off = position - 4.0 * pass as f64;
            if (1..=3).contains(&pass) && (-0.02..0.14).contains(&off) {
                wraps[pass - 1] = true;
                let ratio = step_ratio(&last, &now, position - turned, turned);
                worst = worst.max(ratio);
                assert!(ratio <= 2.0, "at {position}: {ratio}");
            }
            last = now;
        }
        assert_eq!(wraps, [true; 3]);
        println!("largest step over the stored cycles': {worst:.3}");
    }

    /// The knocks of the looped cycles are counted again on every pass, and
    /// one of the run-on never. Passes are counted from the first one's end.
    #[test]
    fn each_pass_knocks_again() {
        let mut file = compiled(&N, |_, _, _| 1.0);
        let knock = |cycle, sample, cylinder, intensity| Knock {
            cycle,
            sample,
            cylinder,
            intensity,
        };
        file.points[0].knocks = vec![
            knock(4, 100, 7, 1.0),
            knock(2, 10, 5, 0.75),
            knock(0, 700, 2, 0.5),
        ];
        let mut source = source(&file);
        let mut position = 0.0;
        let mut turn_to = |source: &mut CompiledSource, to: f64| {
            while position < to {
                position += 1.0 / 1401.7;
                step(source, 1.0 / 1401.7);
            }
        };
        let counts =
            |source: &CompiledSource| -> Vec<u64> { (0..8).map(|c| source.knock(c).0).collect() };
        turn_to(&mut source, 4.0);
        let before = counts(&source);
        assert_eq!(before, [0, 0, 1, 0, 0, 1, 0, 0]);
        // Each is counted as its own angle goes by, and no sooner.
        let at = [(0.0 + 700.0 / 1400.0, 2), (2.0 + 10.0 / 1398.0, 5)];
        let mut want = before.clone();
        for pass in 1..=2 {
            for (angle, cylinder) in at {
                let angle = 4.0 * f64::from(pass) + angle;
                turn_to(&mut source, angle - 0.002);
                assert_eq!(counts(&source), want, "before {angle}");
                turn_to(&mut source, angle + 0.002);
                want[cylinder] += 1;
                assert_eq!(counts(&source), want, "after {angle}");
            }
        }
        turn_to(&mut source, 12.0);
        assert_eq!(counts(&source), want);
        assert_eq!(source.knock(2).1, 0.5);
        assert_eq!(source.knock(5).1, 0.75);
        assert_eq!(source.knock(7), (0, 0.0));
    }

    #[test]
    fn a_file_that_cannot_be_played_is_refused() {
        let block = s65();
        let good = compiled(&N, |_, _, _| 1.0);
        let refused = |file: &Compiled, rate, point| {
            CompiledSource::new(&block, rate, file, point)
                .map(|_| ())
                .unwrap_err()
        };
        let changed = |change: &dyn Fn(&mut Compiled)| {
            let mut file = good.clone();
            change(&mut file);
            refused(&file, FS, 0)
        };
        assert_eq!(
            refused(&good, 44_100.0, 0),
            PlayError::SampleRate {
                file: 48_000,
                asked: 44_100.0
            }
        );
        assert_eq!(
            refused(&good, FS, 1),
            PlayError::Point {
                point: 1,
                points: 1
            }
        );
        assert_eq!(
            refused(&compiled(&N[..1], |_, _, _| 1.0), FS, 0),
            PlayError::Cycles(1)
        );
        assert_eq!(
            changed(&|f| f.header.cylinders = 6),
            PlayError::Cylinders { file: 6, engine: 8 }
        );
        assert_eq!(
            changed(&|f| f.header.channels[0].name = "other".to_string()),
            PlayError::Channel("exhaust0.volume_flow".to_string())
        );
        assert_eq!(
            changed(&|f| f.header.channels[1].rate = Rate::Cycle),
            PlayError::Channel("exhaust0.density".to_string())
        );
        assert_eq!(
            changed(&|f| f.points[0].channels[12] = Samples::F32(vec![0.0; 3])),
            PlayError::Channel("cylinder0.pressure".to_string())
        );
        assert_eq!(
            changed(&|f| f.points[0].channels.truncate(20)),
            PlayError::Channel("wall0.pressure".to_string())
        );
        assert_eq!(
            changed(&|f| f.header.walls[1].part = "hose".to_string()),
            PlayError::Wall("hose".to_string())
        );
        assert_eq!(
            changed(&|f| f.points[0].n[2] = 0),
            PlayError::Layout("a cycle of no samples")
        );
        assert_eq!(
            changed(&|f| f.points[0].knocks = vec![Knock {
                cycle: 0,
                sample: 1400,
                cylinder: 0,
                intensity: 1.0
            }]),
            PlayError::Layout("a knock outside the point")
        );
    }

    /// What the radiators are built and tuned from has to be a mouth's, in
    /// every sample.
    #[test]
    fn a_mouth_that_cannot_be_is_refused() {
        let block = s65();
        let good = compiled(&N, |_, _, _| 1.0);
        let changed = |change: &dyn Fn(&mut Compiled)| {
            let mut file = good.clone();
            change(&mut file);
            EnginePath::compiled(&block, FS, &file, 0).map(|_| ())
        };
        let refused = |what: &str| Err(PlayError::Mouth(what.to_string()));
        let set = |file: &mut Compiled, name: &str, value: f32| {
            let at = channels().iter().position(|(n, _)| n == name).unwrap();
            let Samples::F32(values) = &mut file.points[0].channels[at] else {
                panic!("an f32 channel");
            };
            values[200] = value;
        };
        for bad in [f64::NAN, 0.0, -0.003, f64::INFINITY] {
            assert_eq!(
                changed(&|f| f.header.exhaust_mouths[1] = bad),
                refused("exhaust1.area")
            );
            assert_eq!(
                changed(&|f| f.header.intake_mouths[0] = bad),
                refused("intake0.area")
            );
            for name in ["exhaust0.density", "intake0.sound_speed"] {
                let why = if bad.is_finite() {
                    refused(name)
                } else {
                    Err(PlayError::NotFinite(name.to_string()))
                };
                assert_eq!(changed(&|f| set(f, name, bad as f32)), why);
            }
        }
        // Air drawn in.
        assert_eq!(changed(&|f| set(f, "exhaust1.volume_flow", -0.5)), Ok(()));
        // Gas as cold as the air outside, or colder.
        for excess in [0.0, -5.0] {
            assert_eq!(changed(&|f| set(f, "intake0.excess", excess)), Ok(()));
        }
    }

    /// Whatever the player reads is refused if a value of it is no number: a
    /// mouth's, a cylinder's or a wall's.
    #[test]
    fn a_value_that_is_not_finite_is_refused_in_every_channel() {
        let block = s65();
        let good = compiled(&N, |_, _, _| 1.0);
        let refused = |file: &Compiled| CompiledSource::new(&block, FS, file, 0).map(|_| ());
        assert_eq!(refused(&good), Ok(()));
        for (at, (name, _)) in channels().into_iter().enumerate() {
            let why = Err(PlayError::NotFinite(name));
            for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
                let mut file = good.clone();
                let Samples::F32(values) = &mut file.points[0].channels[at] else {
                    panic!("an f32 channel");
                };
                values[100] = bad;
                assert_eq!(refused(&file), why);
            }
            // Stored as codes, the scale or the zero makes the value.
            let mut file = good.clone();
            let count = file.points[0].channels[at].len();
            for (scale, zero) in [(f64::NAN, 0.0), (1.0, f64::INFINITY), (1.0e300, 0.0)] {
                file.points[0].channels[at] = Samples::I16 {
                    scale,
                    zero,
                    codes: vec![1; count],
                };
                assert_eq!(refused(&file), why);
            }
        }
    }

    #[test]
    fn a_compiled_path_refuses_what_needs_a_solved_engine() {
        let mut path = EnginePath::compiled(&s65(), FS, &drifting(), 0).unwrap();
        assert!(path.engine().is_none());
        assert!(path.engine_mut().is_none());
        assert_eq!(path.set_free(0.2), Err(NotSolved));
        assert_eq!(path.next_phase(), None);
        assert!(path.take_cycle_speeds().is_empty());
        assert_eq!(path.mouths(), (1, 2));
    }

    /// Priming ends just past a cycle's start with no knock counted, and no
    /// step over its end is more than twice the stored cycles'.
    #[test]
    fn priming_runs_into_the_loop_without_a_step() {
        let mut file = drifting();
        file.points[0].knocks = [(3, 700, 1), (0, 700, 2)]
            .map(|(cycle, sample, cylinder)| Knock {
                cycle,
                sample,
                cylinder,
                intensity: 1.0,
            })
            .to_vec();
        let turned = 1.0 / f64::from(N[3]);
        let mut path = EnginePath::compiled(&s65(), FS, &file, 0).unwrap();
        path.prime(0.0);
        assert_eq!(path.knocks(), [0; MAX_CYLINDERS]);
        assert!(path.crank_phase() <= turned, "{}", path.crank_phase());

        // The same source, watched from where priming starts it.
        let mut source = source(&file);
        assert_eq!(source.rewind(), turned);
        let mut position = 3.0;
        let mut last = Vec::new();
        let mut worst = 0.0f64;
        let mut check = |source: &CompiledSource, position: f64, last: &mut Vec<f64>| {
            let now = outputs(source);
            if (3.98..4.14).contains(&position) {
                let ratio = step_ratio(last, &now, position - turned, turned);
                worst = worst.max(ratio);
                assert!(ratio <= 2.0, "at {position}: {ratio}");
            }
            *last = now;
        };
        while !source.has_looped() {
            position += turned;
            step(&mut source, turned);
            check(&source, position, &mut last);
        }
        // The path stands where the watched source does, and goes on as it.
        assert_eq!(path.cylinder_pressures(), source.cylinder_pressures());
        let (mut exhaust, mut intake) = ([0.0; 2], [0.0; 1]);
        while position < 4.6 {
            position += turned;
            step(&mut source, turned);
            path.step(turned, &mut exhaust, &mut intake);
            assert_eq!(path.cylinder_pressures(), source.cylinder_pressures());
            check(&source, position, &mut last);
        }
        println!("largest step over the end of priming: {worst:.3}");
        assert_eq!(path.knocks()[2], 1);
        assert_eq!(path.knocks()[1], 0);
        assert!(path.failure().is_none());
    }

    /// The groups of a solved exhaust, recorded and rebuilt, are the same but
    /// for their taps.
    #[test]
    fn the_walls_are_rebuilt_from_their_records() {
        let grid = Grid {
            cell_length: 0.08,
            ..Grid::default()
        };
        let engine = GasEngine::new(&s65(), f64::from(FS), grid).unwrap();
        assert!(!engine.wall_groups().is_empty());
        for group in engine.wall_groups() {
            let (part, silencer) = match group.part {
                Part::Header => ("header", 0),
                Part::Collector => ("collector", 0),
                Part::Pipe => ("pipe", 0),
                Part::Catalyst => ("catalyst", 0),
                Part::Silencer(i) => ("silencer", i),
                Part::Tail => ("tail", 0),
            };
            let rebuilt = wall_group(&WallRecord {
                part: part.to_string(),
                silencer: silencer as u32,
                branch: group.branch as u32,
                metal: group.wall.metal.name.to_string(),
                density: group.wall.metal.density,
                youngs_modulus: group.wall.metal.youngs_modulus,
                poisson_ratio: group.wall.metal.poisson_ratio,
                thickness: group.wall.thickness,
                diameter: group.diameter,
                length: group.length,
                area: group.area,
                along: group.along,
            })
            .unwrap();
            let want = WallGroup {
                taps: Vec::new(),
                ..group.clone()
            };
            assert_eq!(rebuilt, want);
        }
    }

    /// Values no solve gives, in a file of the shortest cycles a file may
    /// have, and a crank that does anything: the source plays on.
    #[test]
    fn nonsense_in_a_file_stops_nothing() {
        for bad in [f64::NAN, f64::INFINITY, -1.0e38, 0.0] {
            // A channel's values are numbers, however odd: others are refused.
            let odd = if bad.is_finite() {
                bad
            } else {
                -f64::from(f32::MAX)
            };
            let mut file = compiled(&[16, 16], |name, _, _| if is_gas(name) { 1.0 } else { odd });
            file.points[0].rpm = bad;
            file.points[0].knocks = vec![Knock {
                cycle: 0,
                sample: 15,
                cylinder: 7,
                intensity: bad as f32,
            }];
            for wall in &mut file.header.walls {
                (wall.thickness, wall.diameter) = (bad, bad);
            }
            let mut source = source(&file);
            let mut walls = WallVoice::new(source.wall_groups(), f64::from(FS), 101_325.0);
            for k in 0..5_000 {
                let turned = [f64::NAN, f64::INFINITY, -1.0, 1.0e300, 0.3][k % 5];
                step(&mut source, turned);
                source.drive_walls(&mut walls);
                assert!((0.0..1.0).contains(&source.crank_phase()));
            }
            // 1 cycle each for infinity and 1e300, and 0.3, of every five.
            assert_eq!(source.knock(7).0, 2_300);
        }
    }
}
