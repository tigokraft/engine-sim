//! The gas exhaust while the engine runs.
//!
//! ```text
//!   physics thread            solver thread (+ helpers)        audio callback
//!   GasFeed::update() ──frame──▶ GasPath::step() ──[rtrb]──▶ GasTap::mix()
//! ```
//!
//! The solver keeps the ring [`MARGIN`] samples ahead of one callback's worth,
//! about 26 ms in all, and sleeps while it is full, so the engine's state is
//! heard that much later than through the waveguide. The callback only reads.
//!
//! The waveguide keeps running underneath. It is what plays until the gas is
//! ready, when the ring runs dry and when the user asks for it, and every
//! change between the two is a crossfade.
//!
//! A machine too slow for the finest grid is moved to the next coarser one; on
//! one too slow for all of them the ring keeps running dry and the waveguide is
//! what plays.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rtrb::{Consumer, Producer, RingBuffer};

use crate::audio::gas_path::{radiate, GasPath, PASCALS_PER_UNIT};
use crate::audio::radiation::Mouth;
use crate::physics::engine_block::EngineBlock;
use crate::physics::gas_exhaust::frame::ExhaustFrame;
use crate::physics::pipework::build::Grid;

/// Most tailpipes a live exhaust carries.
pub const MAX_BANKS: usize = 4;

/// The grids a live exhaust can run on, best first. In third octaves up to
/// 4 kHz at idle and 3000 rpm the first is about 1 dB from the 20 mm offline
/// grid (1.4 dB in one weak band); the second is coarser than the 30 mm grid
/// measured at up to 3 dB low around 2 kHz, for about a sixth less time.
pub const LIVE_GRIDS: [Grid; 2] = [
    Grid {
        cell_length: 0.025,
        cfl: 0.9,
    },
    Grid {
        cell_length: 0.032,
        cfl: 0.9,
    },
];

/// Seconds in which a difference between the gas's crank angle and the
/// synth's is closed, while [`LOCK_LIMIT`] allows.
const LOCK_SECONDS: f64 = 0.5;
/// Most the gas's speed is bent to close it, as a fraction of the speed: half a
/// semitone, so it cannot be heard as anything but the engine.
const LOCK_LIMIT: f64 = 0.03;
/// Seconds over which the difference is smoothed before it is acted on.
const LOCK_SMOOTHING: f32 = 0.1;
/// Seconds over which the two exhausts' levels are compared, how long they must
/// have played together before the comparison is used, and the seconds over
/// which a change in it is taken up.
const LEVEL_SECONDS: f32 = 1.0;
const LEVEL_HEARD: f32 = 0.25;
const LEVEL_GLIDE: f32 = 0.05;
/// Furthest the waveguide is turned up or down to match, as a ratio.
const LEVEL_RANGE: f32 = 8.0;
/// How far ahead of one callback the solver runs [samples].
const MARGIN: usize = 720;
/// Samples solved between looks at the engine's state.
const CHUNK: usize = 32;
/// Room in the ring [samples].
const CAPACITY: usize = 8_192;
/// Samples solved and thrown away when a grid starts from gas at rest.
const WARM_UP: usize = 2_400;
/// Samples over which a measurement of the solver's speed is taken.
const WINDOW: usize = 12_000;
/// A grid is given up when it runs slower than this against real time, twice
/// running, or at all slower than real time.
const COMFORT: f64 = 1.15;
/// Seconds over which a change between the two exhausts is faded.
const FADE_SECONDS: f32 = 0.02;
/// Seconds over which a held sample is faded out when the ring runs dry.
const DRY_SECONDS: f32 = 0.005;
/// This many dry spells inside [`STRIKE_SECONDS`] keep the waveguide on.
const STRIKES: u32 = 3;
const STRIKE_SECONDS: f32 = 5.0;
/// How long it is then kept on before the gas is tried again [s].
const LOCKOUT_SECONDS: f32 = 10.0;

/// How a live exhaust is run.
#[derive(Debug, Clone)]
pub struct LiveOptions {
    /// Threads for the solver, its own included.
    pub threads: usize,
    /// Grids to fall back through, best first.
    pub grids: Vec<Grid>,
}

impl Default for LiveOptions {
    /// As many threads as [`default_threads`] gives this machine's cores.
    /// `ENGINE_SIM_GAS_THREADS` overrides it.
    fn default() -> Self {
        let threads = std::env::var("ENGINE_SIM_GAS_THREADS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| default_threads(physical_cores()));
        Self {
            threads,
            grids: LIVE_GRIDS.to_vec(),
        }
    }
}

/// Solver threads for a machine of `cores` physical ones. The helpers spin, so
/// they must leave the physics, the callback and the rest of the machine room:
/// half the cores and at most three of them up to eight, and four beyond that,
/// past which the hand-offs cost more than the work saved.
pub fn default_threads(cores: usize) -> usize {
    if cores > 8 {
        4
    } else {
        (cores / 2).clamp(1, 3)
    }
}

/// Physical cores this process may run on, as near as can be told.
fn physical_cores() -> usize {
    let logical = thread::available_parallelism().map_or(1, usize::from);
    let topology = |cpu: usize, name: &str| {
        let path = format!("/sys/devices/system/cpu/cpu{cpu}/topology/{name}");
        std::fs::read_to_string(path).ok()
    };
    let cores: std::collections::HashSet<_> = (0..1_024)
        .map_while(|cpu| {
            Some((
                topology(cpu, "physical_package_id")?,
                topology(cpu, "core_id")?,
            ))
        })
        .collect();
    match cores.len() {
        // Where the system does not say, a large count is taken to be two to
        // a core.
        0 if logical > 6 => logical / 2,
        0 => logical,
        n => n.min(logical),
    }
}

/// What the three threads tell each other and the rest of the program.
#[derive(Debug)]
pub struct GasStats {
    /// The user wants the gas exhaust.
    enabled: AtomicBool,
    /// The gas exhaust is what is being heard.
    playing: AtomicBool,
    underruns: AtomicU64,
    /// Nothing is being solved because nothing is turning.
    idle: AtomicBool,
    /// No grid can be solved any more.
    failed: AtomicBool,
    /// Solver speed against real time, as `f32` bits; zero until measured.
    speed_bits: AtomicU32,
    /// Index into the grids of the one being solved.
    grid: AtomicUsize,
    threads: AtomicUsize,
    /// How far the synth's crank is ahead of the gas being heard, in cycles,
    /// as `f32` bits; zero while none is.
    lock_bits: AtomicU32,
    /// Largest callback seen [frames].
    callback: AtomicUsize,
    /// Samples solved and samples the callback has taken.
    solved: AtomicU64,
    played: AtomicU64,
}

impl GasStats {
    pub fn enabled(&self) -> bool {
        self.enabled.load(Ordering::Relaxed)
    }

    /// Chooses the gas exhaust or the waveguide.
    pub fn set_enabled(&self, on: bool) {
        self.enabled.store(on, Ordering::Relaxed);
    }

    /// Whether the gas exhaust is what is being heard.
    pub fn playing(&self) -> bool {
        self.playing.load(Ordering::Relaxed)
    }

    /// Times the ring has run dry while playing.
    pub fn underruns(&self) -> u64 {
        self.underruns.load(Ordering::Relaxed)
    }

    pub fn failed(&self) -> bool {
        self.failed.load(Ordering::Relaxed)
    }

    /// Solver speed as a multiple of real time over the last half second, or
    /// zero before it has been measured.
    pub fn speed(&self) -> f32 {
        f32::from_bits(self.speed_bits.load(Ordering::Relaxed))
    }

    /// Which of the grids is being solved.
    /// How far the synth's crank angle is ahead of that of the gas being
    /// heard, in cycles of 720 degrees, `-0.5..0.5`.
    pub fn crank_error(&self) -> f32 {
        f32::from_bits(self.lock_bits.load(Ordering::Relaxed))
    }

    pub fn grid(&self) -> usize {
        self.grid.load(Ordering::Relaxed)
    }

    pub fn threads(&self) -> usize {
        self.threads.load(Ordering::Relaxed)
    }

    pub fn solved_samples(&self) -> u64 {
        self.solved.load(Ordering::Relaxed)
    }

    pub fn played_samples(&self) -> u64 {
        self.played.load(Ordering::Relaxed)
    }

    /// Samples solved and not yet taken.
    pub fn ahead(&self) -> u64 {
        self.solved_samples().saturating_sub(self.played_samples())
    }

    /// Samples the solver tries to stay ahead by.
    pub fn target(&self) -> usize {
        (self.callback.load(Ordering::Relaxed) + MARGIN).min(CAPACITY)
    }
}

/// What the physics thread last said.
#[derive(Debug)]
struct State {
    frame: ExhaustFrame,
    cycle_hz: f64,
    cutout: bool,
    version: u64,
}

#[derive(Debug)]
struct Shared {
    state: Mutex<State>,
    /// The solver's exhausts hold it too, so that it ends a sample half done.
    stop: Arc<AtomicBool>,
}

/// One sample from the solver.
#[derive(Debug, Clone, Copy, Default)]
struct Sample {
    mouths: [f32; MAX_BANKS],
    /// Where the gas's master crank was as it was made, `0..1` of a cycle.
    crank: f32,
}

/// `x` cycles as the nearest way round, `-0.5..0.5`.
fn nearest(x: f32) -> f32 {
    x - (x + 0.5).floor()
}

/// The physics thread's end. Dropping it stops the solver.
#[derive(Debug)]
pub struct GasFeed {
    shared: Arc<Shared>,
    stats: Arc<GasStats>,
    solver: Option<JoinHandle<()>>,
}

impl GasFeed {
    /// Takes the block's state as it now stands.
    ///
    /// Does nothing until the block has solved a whole cycle: before that there
    /// is no state to hand a cylinder.
    pub fn update(&mut self, block: &EngineBlock, rpm: f64, cutout: bool) {
        if !block.ring.is_primed() {
            return;
        }
        let Ok(mut state) = self.shared.state.lock() else {
            return;
        };
        state.frame.update(block);
        state.cycle_hz = if rpm.is_finite() {
            rpm.clamp(0.0, 30_000.0) / 120.0
        } else {
            0.0
        };
        state.cutout = cutout;
        state.version += 1;
    }

    pub fn stats(&self) -> &Arc<GasStats> {
        &self.stats
    }

    /// Whether the solver thread has ended while it is still wanted.
    pub fn dead(&self) -> bool {
        self.solver.as_ref().is_some_and(JoinHandle::is_finished)
            && !self.shared.stop.load(Ordering::SeqCst)
    }
}

impl Drop for GasFeed {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        if let Some(solver) = self.solver.take() {
            solver.thread().unpark();
            let _ = solver.join();
        }
    }
}

/// Starts a solver for `block`'s exhaust at `sample_rate`.
///
/// # Errors
///
/// If the thread cannot be started, or the exhaust has more than [`MAX_BANKS`]
/// tailpipes.
pub fn start(
    block: &EngineBlock,
    sample_rate: f32,
    options: &LiveOptions,
) -> std::io::Result<(GasFeed, GasTap)> {
    let stop = Arc::new(AtomicBool::new(false));
    let cutouts = if block.exhaust.cutout_fitted { 2 } else { 1 };
    // Every grid, with the cutout shut and open: built here, where the block
    // is, so that changing over later needs nothing from it.
    let paths: Vec<Vec<GasPath>> = options
        .grids
        .iter()
        .map(|&grid| {
            (0..cutouts)
                .map(|open| {
                    let mut path = GasPath::with_cutout(block, sample_rate, grid, open == 1);
                    path.set_stop(Arc::clone(&stop));
                    path
                })
                .collect()
        })
        .collect();
    let banks = paths
        .first()
        .and_then(|p| p.first())
        .map_or(0, GasPath::mouths);
    if banks == 0 || banks > MAX_BANKS {
        return Err(std::io::Error::other(
            "no live exhaust for this many mouths",
        ));
    }
    let mouths = paths[0][0].mouth_radiators();

    let shared = Arc::new(Shared {
        state: Mutex::new(State {
            frame: ExhaustFrame::new(block),
            cycle_hz: 0.0,
            cutout: false,
            version: 0,
        }),
        stop,
    });
    let stats = Arc::new(GasStats {
        enabled: AtomicBool::new(true),
        playing: AtomicBool::new(false),
        underruns: AtomicU64::new(0),
        idle: AtomicBool::new(true),
        failed: AtomicBool::new(false),
        speed_bits: AtomicU32::new(0),
        lock_bits: AtomicU32::new(0),
        grid: AtomicUsize::new(0),
        threads: AtomicUsize::new(options.threads.max(1)),
        callback: AtomicUsize::new(512),
        solved: AtomicU64::new(0),
        played: AtomicU64::new(0),
    });
    let (producer, consumer) = RingBuffer::new(CAPACITY);
    let solver = Solver {
        shared: Arc::clone(&shared),
        stats: Arc::clone(&stats),
        ring: producer,
        paths,
        threads: options.threads.max(1),
        sample_rate: f64::from(sample_rate),
    };
    let solver = thread::Builder::new()
        .name("gas-solver".into())
        .spawn(move || solver.run())?;
    Ok((
        GasFeed {
            shared,
            stats: Arc::clone(&stats),
            solver: Some(solver),
        },
        GasTap::new(consumer, stats, mouths, sample_rate),
    ))
}

struct Solver {
    shared: Arc<Shared>,
    stats: Arc<GasStats>,
    ring: Producer<Sample>,
    /// By grid, then by whether the cutout is open.
    paths: Vec<Vec<GasPath>>,
    threads: usize,
    sample_rate: f64,
}

impl Solver {
    fn run(mut self) {
        let mut frame = None;
        let mut seen = 0;
        let (mut target_hz, mut cycle_hz, mut cutout) = (0.0, 0.0, false);
        let mut grid = 0;
        let mut threads = self.threads;
        let mut stepped_down = false;
        let coarsest = self.paths.len() - 1;
        // The path being solved, by grid and cutout.
        let mut current: Option<(usize, usize)> = None;
        let (mut busy, mut measured, mut slow) = (Duration::ZERO, 0usize, 0);
        let mut still = 0usize;
        let mut warming = 0usize;
        let mut out = [0.0f32; MAX_BANKS];
        // Underruns already counted when this grid was taken up.
        let mut late = 0;

        while !self.shared.stop.load(Ordering::Relaxed) {
            if let Ok(state) = self.shared.state.try_lock() {
                if state.version != seen {
                    seen = state.version;
                    match &mut frame {
                        Some(frame) => ExhaustFrame::clone_from(frame, &state.frame),
                        None => frame = Some(state.frame.clone()),
                    }
                    target_hz = state.cycle_hz;
                    cutout = state.cutout;
                }
            }
            // A second of standstill lets the pipes ring down.
            let stopped = target_hz <= 0.0 && still as f64 > self.sample_rate;
            let Some(frame) = frame.as_ref().filter(|_| !stopped && self.stats.enabled()) else {
                self.stats.idle.store(true, Ordering::Relaxed);
                thread::park_timeout(Duration::from_millis(5));
                continue;
            };
            if CAPACITY - self.ring.slots() >= self.stats.target() {
                thread::park_timeout(Duration::from_micros(700));
                continue;
            }

            let wanted = (grid, usize::from(cutout).min(self.paths[grid].len() - 1));
            if current != Some(wanted) {
                if let Some((g, c)) = current {
                    // Lets the helpers of the path left behind go.
                    self.paths[g][c].set_threads(1);
                }
                self.paths[wanted.0][wanted.1].set_threads(threads);
                self.stats.grid.store(grid, Ordering::Relaxed);
                current = Some(wanted);
                warming = WARM_UP;
                late = self.stats.underruns();
                cycle_hz = target_hz;
                (busy, measured, slow) = (Duration::ZERO, 0, 0);
            }
            // A ring that runs dry while a grid warms up is nobody's fault.
            self.stats.idle.store(warming > 0, Ordering::Relaxed);
            let path = &mut self.paths[wanted.0][wanted.1];
            path.set_frame(frame);
            path.tune();

            // The exhaust has to fire in time with the block and the intake,
            // which the synth turns: run a shade fast or slow until it does.
            let limit = LOCK_LIMIT * cycle_hz;
            let correction =
                (f64::from(self.stats.crank_error()) / LOCK_SECONDS).clamp(-limit, limit);

            let started = Instant::now();
            for _ in 0..CHUNK {
                // Whoever drops the feed waits for this thread.
                if self.shared.stop.load(Ordering::Relaxed) {
                    break;
                }
                // Speed glides over some 10 ms, as it does in the synth.
                cycle_hz += (target_hz - cycle_hz) * 0.002;
                if target_hz <= 0.0 && cycle_hz < 0.05 {
                    cycle_hz = 0.0;
                }
                path.step((cycle_hz + correction) as f32, &mut out);
                if warming > 0 {
                    warming -= 1;
                } else if self
                    .ring
                    .push(Sample {
                        mouths: out,
                        crank: path.crank_phase(),
                    })
                    .is_ok()
                {
                    self.stats.solved.fetch_add(1, Ordering::Relaxed);
                }
            }
            busy += started.elapsed();
            measured += CHUNK;
            still = if target_hz <= 0.0 { still + CHUNK } else { 0 };

            if path.failure().is_some() {
                // A state the solver cannot step: try the next grid from rest.
                current = None;
                if grid + 1 < self.paths.len() {
                    grid += 1;
                    continue;
                }
                self.stats.failed.store(true, Ordering::Relaxed);
                self.stats.idle.store(true, Ordering::Relaxed);
                return;
            }
            if measured >= WINDOW {
                let speed = measured as f64 / self.sample_rate / busy.as_secs_f64().max(1e-9);
                self.stats
                    .speed_bits
                    .store((speed as f32).to_bits(), Ordering::Relaxed);
                slow = match speed {
                    s if s < 1.0 => 2,
                    s if s < COMFORT => slow + 1,
                    _ => 0,
                };
                if slow >= 2 && grid < coarsest {
                    grid += 1;
                }
                (busy, measured) = (Duration::ZERO, 0);
            }
            // Late however fast on average: a coarser grid buys room, and on
            // the coarsest one of the cores is given back, once, in case it is
            // what something else was waiting for.
            if self.stats.underruns() >= late + 2 {
                if grid < coarsest {
                    grid += 1;
                } else if !stepped_down && threads > 1 {
                    stepped_down = true;
                    threads -= 1;
                    late = self.stats.underruns();
                    path.set_threads(threads);
                    self.stats.threads.store(threads, Ordering::Relaxed);
                }
            }
        }
    }
}

/// The audio callback's end: it allocates nothing, locks nothing and cannot
/// panic.
#[derive(Debug)]
pub struct GasTap {
    ring: Consumer<Sample>,
    stats: Arc<GasStats>,
    /// Radiates what is put in at the mouths from outside the solver.
    mouths: Vec<Mouth>,
    sample_rate: f32,
    /// The sample last taken.
    held: [f32; MAX_BANKS],
    /// The synth's crank angle, `0..1` of a cycle.
    crank: f32,
    /// Smoothed difference from the gas's, once there is one.
    error: Option<f32>,
    /// Share of the gas in the mix, `0..=1`.
    share: f32,
    /// Running mean squares of the gas and of the waveguide, over the mouths,
    /// samples compared so far, and the gain that brings the waveguide to the
    /// gas's level. The gas keeps its pascals.
    energy: [f32; 2],
    compared: f32,
    gain: f32,
    /// See [`Self::pascals`].
    pascals: f32,
    /// Taking samples, as against waiting for the ring to fill.
    flowing: bool,
    /// Dry spells counted, samples since the first of them, and samples left of
    /// the lockout they led to.
    strikes: u32,
    since_strike: u32,
    lockout: u32,
}

impl GasTap {
    fn new(
        ring: Consumer<Sample>,
        stats: Arc<GasStats>,
        mouths: Vec<Mouth>,
        sample_rate: f32,
    ) -> Self {
        Self {
            ring,
            stats,
            mouths,
            sample_rate,
            held: [0.0; MAX_BANKS],
            crank: 0.0,
            error: None,
            share: 0.0,
            energy: [0.0; 2],
            compared: 0.0,
            gain: 1.0,
            pascals: 0.0,
            flowing: false,
            strikes: 0,
            since_strike: 0,
            lockout: 0,
        }
    }

    pub fn stats(&self) -> &Arc<GasStats> {
        &self.stats
    }

    /// How far the rest of the mix should have moved to pascals, `0..=1`: it
    /// rises over [`LEVEL_SECONDS`] once the gas has been heard and never falls.
    #[inline]
    pub fn pascals(&self) -> f32 {
        self.pascals
    }

    /// Called at the head of each callback with its length in frames.
    pub fn begin(&mut self, frames: usize) {
        if frames > self.stats.callback.load(Ordering::Relaxed) {
            self.stats
                .callback
                .store(frames.min(CAPACITY / 2), Ordering::Relaxed);
        }
        self.stats
            .playing
            .store(self.share > 0.5, Ordering::Relaxed);
        self.stats
            .lock_bits
            .store(self.error.unwrap_or(0.0).to_bits(), Ordering::Relaxed);
    }

    /// Where the synth's crank is in its cycle, `0..1`, for the sample about to
    /// be mixed.
    #[inline]
    pub fn set_crank(&mut self, phase: f32) {
        self.crank = phase;
    }

    /// One sample. `mouths` holds the waveguide's on entry and the mix of the
    /// two on return; `level` is the exhaust's mix level and `pops` the
    /// pressure that backfire and anti-lag put into each pipe [Pa], which the
    /// gas solver does not have and which is radiated straight from the mouth.
    #[inline]
    pub fn mix(&mut self, mouths: &mut [f32], level: f32, pops: &[f32]) {
        let wanted = self.stats.enabled();
        self.lockout = self.lockout.saturating_sub(1);
        self.since_strike = self.since_strike.saturating_add(1);

        if !wanted {
            // What is left in the ring would be stale by the time it is wanted.
            self.flowing = false;
            if self.share <= 0.0 && self.ring.pop().is_ok() {
                self.stats.played.fetch_add(1, Ordering::Relaxed);
            }
        } else if self.lockout > 0 {
            // Taken and dropped, so that the solver goes on running and its
            // speed goes on being measured.
            if self.share <= 0.0 && self.ring.pop().is_ok() {
                self.stats.played.fetch_add(1, Ordering::Relaxed);
            }
        } else if !self.flowing && self.ring.slots() >= self.stats.target().saturating_sub(CHUNK) {
            self.flowing = true;
        }

        let mut fade = FADE_SECONDS;
        if self.flowing {
            match self.ring.pop() {
                Ok(sample) => {
                    self.held = sample.mouths;
                    let now = nearest(self.crank - sample.crank);
                    let a = 1.0 / (LOCK_SMOOTHING * self.sample_rate);
                    self.error = Some(
                        self.error
                            .map_or(now, |e| nearest(e + a * nearest(now - e))),
                    );
                    self.stats.played.fetch_add(1, Ordering::Relaxed);
                }
                Err(_) => {
                    self.flowing = false;
                    // A solver that stopped because the engine did is not late.
                    if !self.stats.idle.load(Ordering::Relaxed) {
                        self.strike();
                    }
                }
            }
        }
        if !self.flowing {
            fade = DRY_SECONDS;
            self.error = None;
        }
        let toward = if self.flowing && wanted { 1.0 } else { 0.0 };
        let step = 1.0 / (fade * self.sample_rate);
        self.share += (toward - self.share).clamp(-step, step);

        let mut square = [0.0f32; 2];
        for (bank, out) in mouths.iter_mut().enumerate() {
            let Some(mouth) = self.mouths.get_mut(bank) else {
                continue;
            };
            let pop = pops.get(bank).copied().unwrap_or(0.0);
            let pop = radiate(mouth, self.sample_rate, pop) / PASCALS_PER_UNIT;
            let held = self.held[bank.min(MAX_BANKS - 1)];
            square[0] += (held * level).powi(2);
            square[1] += out.powi(2);
            let waveguide = *out * self.gain;
            let gas = (held + pop) * level;
            *out = waveguide + (gas - waveguide) * self.share;
        }
        if self.flowing {
            self.compare(square);
        }
        if self.share >= 1.0 || self.pascals > 0.0 {
            self.pascals = (self.pascals + 1.0 / (LEVEL_SECONDS * self.sample_rate)).min(1.0);
        }
    }

    /// Follows how loud the two exhausts are while both are running.
    #[inline]
    fn compare(&mut self, square: [f32; 2]) {
        let a = 1.0 / (LEVEL_SECONDS * self.sample_rate);
        for (energy, square) in self.energy.iter_mut().zip(square) {
            *energy += a * (square - *energy);
        }
        self.compared += 1.0;
        let [gas, waveguide] = self.energy;
        // Silence on either side says nothing about the other.
        if self.compared < LEVEL_HEARD * self.sample_rate || gas < 1e-9 || waveguide < 1e-9 {
            return;
        }
        let wanted = (gas / waveguide)
            .sqrt()
            .clamp(1.0 / LEVEL_RANGE, LEVEL_RANGE);
        self.gain += (wanted - self.gain) / (LEVEL_GLIDE * self.sample_rate);
    }

    fn strike(&mut self) {
        self.stats.underruns.fetch_add(1, Ordering::Relaxed);
        if self.since_strike as f32 > STRIKE_SECONDS * self.sample_rate {
            self.strikes = 0;
        }
        if self.strikes == 0 {
            self.since_strike = 0;
        }
        self.strikes += 1;
        if self.strikes >= STRIKES {
            self.strikes = 0;
            self.lockout = (LOCKOUT_SECONDS * self.sample_rate) as u32;
        }
    }
}

/// Where a synth keeps its tap. A tap reads a queue that has one reader, so a
/// copy of a synth has none and plays the waveguide.
#[derive(Debug, Default)]
pub(crate) struct Slot(pub Option<GasTap>);

impl Clone for Slot {
    fn clone(&self) -> Self {
        Self(None)
    }
}

#[cfg(test)]
mod dead_tests;

#[cfg(test)]
mod tests {
    use super::*;

    fn tap() -> (Producer<Sample>, GasTap) {
        let (producer, consumer) = RingBuffer::new(CAPACITY);
        let stats = Arc::new(GasStats {
            enabled: AtomicBool::new(true),
            playing: AtomicBool::new(false),
            underruns: AtomicU64::new(0),
            idle: AtomicBool::new(false),
            failed: AtomicBool::new(false),
            speed_bits: AtomicU32::new(0),
            lock_bits: AtomicU32::new(0),
            grid: AtomicUsize::new(0),
            threads: AtomicUsize::new(1),
            callback: AtomicUsize::new(512),
            solved: AtomicU64::new(0),
            played: AtomicU64::new(0),
        });
        let mouth = Mouth::new(48_000.0, 0.03, false, 500.0);
        (
            producer,
            GasTap::new(consumer, stats, vec![mouth], 48_000.0),
        )
    }

    fn sample(value: f32) -> Sample {
        Sample {
            mouths: [value; MAX_BANKS],
            crank: 0.0,
        }
    }

    /// A dry ring is counted once, and the held sample and the change back to
    /// the waveguide are both faded, not stepped.
    #[test]
    fn a_dry_ring_fades_without_a_step() {
        let (mut ring, mut tap) = tap();
        let gas = 0.8;
        for _ in 0..4_000 {
            ring.push(sample(gas)).unwrap();
        }
        let waveguide = -0.3;
        let mut previous = waveguide;
        let mut largest = 0.0f32;
        let mut peak_share = 0.0f32;
        for _ in 0..10_000 {
            let mut out = [waveguide];
            tap.mix(&mut out, 1.0, &[0.0]);
            largest = largest.max((out[0] - previous).abs());
            previous = out[0];
            peak_share = peak_share.max(tap.share);
        }
        assert_eq!(tap.stats.underruns(), 1);
        assert_eq!(peak_share, 1.0);
        assert_eq!(previous, waveguide);
        // The whole swing over the shorter fade.
        assert!(largest < 1.1 / (DRY_SECONDS * 48_000.0) * 1.5, "{largest}");
    }

    #[test]
    fn repeated_dry_spells_keep_the_waveguide_on() {
        let (mut ring, mut tap) = tap();
        for _ in 0..STRIKES {
            for _ in 0..2_000 {
                ring.push(sample(0.5)).unwrap();
            }
            for _ in 0..3_000 {
                tap.mix(&mut [0.0], 1.0, &[0.0]);
            }
        }
        assert_eq!(tap.stats.underruns(), u64::from(STRIKES));
        for _ in 0..1_000 {
            ring.push(sample(0.5)).unwrap();
        }
        let mut out = [0.0];
        for _ in 0..1_000 {
            out = [0.0];
            tap.mix(&mut out, 1.0, &[0.0]);
        }
        assert_eq!(out, [0.0], "played while locked out");
    }

    #[test]
    fn the_crank_error_is_the_shorter_way_round() {
        let (mut ring, mut tap) = tap();
        for _ in 0..4_000 {
            ring.push(sample(0.0)).unwrap();
        }
        // The gas at 0.0 and the synth at 0.9: the gas is a tenth ahead.
        for _ in 0..2_000 {
            tap.set_crank(0.9);
            tap.mix(&mut [0.0], 1.0, &[0.0]);
        }
        tap.begin(512);
        let error = tap.stats.crank_error();
        assert!((error + 0.1).abs() < 1e-4, "{error}");
    }

    /// After playing beside a gas exhaust four times as loud, the waveguide
    /// takes over at the gas's level.
    #[test]
    fn the_waveguide_takes_over_at_the_gas_level() {
        let (mut ring, mut tap) = tap();
        let tone = |i: usize, size: f32| size * (i as f32 * 0.05).sin();
        let mut played = |tap: &mut GasTap, samples: std::ops::Range<usize>| {
            let mut peak = 0.0f32;
            for i in samples {
                let _ = ring.push(sample(tone(i, 0.4)));
                let mut out = [tone(i, 0.1)];
                tap.mix(&mut out, 1.0, &[0.0]);
                peak = peak.max(out[0].abs());
            }
            peak
        };
        // The ring fills before it flows.
        played(&mut tap, 0..96_000);
        tap.stats.set_enabled(false);
        played(&mut tap, 96_000..98_000);
        let after = played(&mut tap, 98_000..100_000);
        assert!((after / 0.4 - 1.0).abs() < 0.05, "{after}");
    }

    #[test]
    fn a_pop_is_heard_from_the_mouth() {
        let (mut ring, mut tap) = tap();
        for _ in 0..4_000 {
            ring.push(sample(0.0)).unwrap();
        }
        for _ in 0..2_000 {
            tap.mix(&mut [0.0], 1.0, &[0.0]);
        }
        let mut peak = 0.0f32;
        for i in 0..200 {
            let mut out = [0.0];
            let pop = if i < 20 { 5_000.0 } else { 0.0 };
            tap.mix(&mut out, 1.0, &[pop]);
            peak = peak.max(out[0].abs());
        }
        assert!(peak > 0.1, "{peak}");
    }
}
