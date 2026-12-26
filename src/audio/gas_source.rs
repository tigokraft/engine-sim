//! What [`EnginePath`](crate::audio::gas_path::EnginePath) takes its signals
//! from: the mouths' flows, the cylinders' pressures, the walls and the crank.
//! The solved engine is one such source.

use crate::audio::gas_path::CycleSpeed;
use crate::audio::wall_noise::WallVoice;
use crate::compiled::player::CompiledSource;
use crate::physics::cylinder::CYCLE_ANGLE;
use crate::physics::gas_duct::DuctError;
use crate::physics::gas_engine::{GasEngine, MouthState};
use crate::physics::gas_exhaust::walls::WallGroup;

pub(crate) trait GasSource {
    /// Intake mouths and tailpipes.
    fn mouths(&self) -> (usize, usize);
    /// Before each heard sample: the synth's crank turned `turned` of a cycle.
    fn turn(&mut self, turned: f64);
    /// Takes the next sample; mass flows [kg/s], positive outward.
    fn next_sample(&mut self, intake: &mut [f64], exhaust: &mut [f64]) -> Result<(), DuctError>;
    fn intake_mouth(&self, mouth: usize) -> MouthState;
    fn exhaust_mouth(&self, mouth: usize) -> MouthState;
    /// Above ambient [Pa], cylinder order.
    fn cylinder_pressures(&self) -> &[f64];
    fn wall_groups(&self) -> &[WallGroup];
    /// Advances `walls` by the sample last taken.
    fn drive_walls(&self, walls: &mut WallVoice);
    /// Knocks so far and the last intensity of a cylinder.
    fn knock(&self, cylinder: usize) -> (u64, f64);
    /// Crank phase of the sample last heard, 0..1.
    fn crank_phase(&self) -> f64;
    /// Phase of the next sample of a free crank; `None` when the synth leads.
    fn next_phase(&self) -> Option<f64>;
    fn rpm(&self) -> f64;
}

/// What a path takes its signals from.
#[derive(Debug, Clone)]
pub(crate) enum Source {
    Solved(Box<SolvedSource>),
    Compiled(Box<CompiledSource>),
}

/// The same call to whichever source it is.
macro_rules! either {
    ($of:expr, $source:ident => $call:expr) => {
        match $of {
            Source::Solved($source) => $call,
            Source::Compiled($source) => $call,
        }
    };
}

impl GasSource for Source {
    fn mouths(&self) -> (usize, usize) {
        either!(self, s => s.mouths())
    }

    fn turn(&mut self, turned: f64) {
        either!(self, s => s.turn(turned))
    }

    fn next_sample(&mut self, intake: &mut [f64], exhaust: &mut [f64]) -> Result<(), DuctError> {
        either!(self, s => s.next_sample(intake, exhaust))
    }

    fn intake_mouth(&self, mouth: usize) -> MouthState {
        either!(self, s => s.intake_mouth(mouth))
    }

    fn exhaust_mouth(&self, mouth: usize) -> MouthState {
        either!(self, s => s.exhaust_mouth(mouth))
    }

    fn cylinder_pressures(&self) -> &[f64] {
        either!(self, s => s.cylinder_pressures())
    }

    fn wall_groups(&self) -> &[WallGroup] {
        either!(self, s => s.wall_groups())
    }

    fn drive_walls(&self, walls: &mut WallVoice) {
        either!(self, s => s.drive_walls(walls))
    }

    fn knock(&self, cylinder: usize) -> (u64, f64) {
        either!(self, s => s.knock(cylinder))
    }

    fn crank_phase(&self) -> f64 {
        either!(self, s => s.crank_phase())
    }

    fn next_phase(&self) -> Option<f64> {
        either!(self, s => s.next_phase())
    }

    fn rpm(&self) -> f64 {
        either!(self, s => s.rpm())
    }
}

/// Samples over which the solved crank closes on the synth's.
const CRANK_SERVO: f64 = 32.0;

/// The speeds of a free crank, cycle by cycle.
#[derive(Debug, Clone)]
struct Speeds {
    /// Cycles the engine had completed at the last sample.
    cycles: u64,
    /// Angle [rad] and time [s] the present cycle was first seen at; `None`
    /// until one has been seen to begin.
    begun: Option<(f64, f64)>,
    slowest: f64,
    fastest: f64,
    done: Vec<CycleSpeed>,
}

impl Speeds {
    fn new(cycles: u64) -> Self {
        Self {
            cycles,
            begun: None,
            slowest: f64::INFINITY,
            fastest: 0.0,
            done: Vec::new(),
        }
    }

    /// Takes the engine as it is after one more sample.
    fn push(&mut self, engine: &GasEngine) {
        if engine.cycles() != self.cycles {
            self.cycles = engine.cycles();
            if let Some((angle, time)) = self.begun {
                let omega = (engine.angle() - angle) / (engine.time() - time);
                self.done.push(CycleSpeed {
                    mean_rpm: omega * 30.0 / std::f64::consts::PI,
                    min_rpm: self.slowest,
                    max_rpm: self.fastest,
                });
            }
            self.begun = Some((engine.angle(), engine.time()));
            (self.slowest, self.fastest) = (f64::INFINITY, 0.0);
        }
        self.slowest = self.slowest.min(engine.rpm());
        self.fastest = self.fastest.max(engine.rpm());
    }
}

/// The engine solved as it is heard.
#[derive(Debug, Clone)]
pub(crate) struct SolvedSource {
    pub(super) engine: GasEngine,
    /// Seconds a sample.
    period: f64,
    /// Samples taken from the engine, and the crank angle of the last one as
    /// the synth has it [rad].
    pub(super) taken: u64,
    pub(super) target: f64,
    /// `None` while the synth's crank is the master.
    free: Option<Speeds>,
}

impl SolvedSource {
    /// `engine`, not yet turning, heard at `sample_rate`.
    pub(super) fn new(engine: GasEngine, sample_rate: f32) -> Self {
        Self {
            engine,
            period: 1.0 / f64::from(sample_rate),
            taken: 0,
            target: 0.0,
            free: None,
        }
    }

    /// Frees the solved crank; see [`GasEngine::set_free`].
    pub(super) fn set_free(&mut self, inertia: f64) {
        self.engine.set_free(inertia);
        self.free = Some(Speeds::new(self.engine.cycles()));
    }

    /// A free crank's cycles completed since the last call.
    pub(super) fn take_cycle_speeds(&mut self) -> Vec<CycleSpeed> {
        self.free
            .as_mut()
            .map_or_else(Vec::new, |free| std::mem::take(&mut free.done))
    }

    /// The solved crank angle of the sample last taken [rad].
    pub(super) fn heard_angle(&self) -> f64 {
        self.angle_at(self.heard_time(self.taken.saturating_sub(1)))
    }

    /// When the engine's sample `k` falls [s].
    fn heard_time(&self, k: u64) -> f64 {
        k as f64 * self.period - self.engine.delay()
    }

    /// The solved crank angle at `time` [rad], at the speed it now has.
    fn angle_at(&self, time: f64) -> f64 {
        let omega = self.engine.rpm() * std::f64::consts::PI / 30.0;
        self.engine.angle() - omega * (self.engine.time() - time)
    }
}

impl GasSource for SolvedSource {
    fn mouths(&self) -> (usize, usize) {
        self.engine.mouths()
    }

    fn turn(&mut self, turned: f64) {
        if self.free.is_none() {
            let turned = turned * CYCLE_ANGLE;
            self.target += turned;
            // The speed the synth has, and what closes what the solved crank
            // is off by, taking it on from the sample to be heard to where it
            // is now.
            let omega = turned / self.period;
            let ahead = self.engine.time() - self.heard_time(self.taken);
            let off = self.target + omega * ahead - self.engine.angle();
            let omega = omega + off / (CRANK_SERVO * self.period);
            self.engine.set_rpm(omega * 30.0 / std::f64::consts::PI);
        }
    }

    fn next_sample(&mut self, intake: &mut [f64], exhaust: &mut [f64]) -> Result<(), DuctError> {
        self.engine.next_sample(intake, exhaust)?;
        self.taken += 1;
        if let Some(free) = &mut self.free {
            free.push(&self.engine);
        }
        Ok(())
    }

    fn intake_mouth(&self, mouth: usize) -> MouthState {
        self.engine.intake_mouth(mouth)
    }

    fn exhaust_mouth(&self, mouth: usize) -> MouthState {
        self.engine.exhaust_mouth(mouth)
    }

    fn cylinder_pressures(&self) -> &[f64] {
        self.engine.cylinder_pressures()
    }

    fn wall_groups(&self) -> &[WallGroup] {
        self.engine.wall_groups()
    }

    fn drive_walls(&self, walls: &mut WallVoice) {
        let engine = &self.engine;
        walls.step(engine.wall_pressures(), |tap| engine.wall_gas(tap));
    }

    fn knock(&self, cylinder: usize) -> (u64, f64) {
        let cylinder = &self.engine.cylinders()[cylinder];
        (cylinder.knocks(), cylinder.knock_intensity())
    }

    fn crank_phase(&self) -> f64 {
        (self.heard_angle() / CYCLE_ANGLE).rem_euclid(1.0)
    }

    fn next_phase(&self) -> Option<f64> {
        self.free.as_ref()?;
        let angle = self.angle_at(self.heard_time(self.taken));
        Some((angle / CYCLE_ANGLE).rem_euclid(1.0))
    }

    fn rpm(&self) -> f64 {
        self.engine.rpm()
    }
}
