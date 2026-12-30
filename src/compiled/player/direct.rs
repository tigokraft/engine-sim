//! Compiled playback against the solve it was recorded from, over the same
//! cycles, under copies of the same radiators and synth.

use std::f64::consts::PI;

use super::CompiledSource;
use crate::analysis::orders::fft;
use crate::analysis::render::{PHYSICS_HZ, PRIME_STEPS};
use crate::audio::gas_path::EnginePath;
use crate::audio::{EngineControls, EngineSynth, SnapshotSource};
use crate::bench::{Driveline, EnginePreset};
use crate::compiled::format::{Compiled, Settings};
use crate::compiled::record::{self, Capture, SAMPLE_RATE};
use crate::environment::Environment;
use crate::physics::engine_block::EngineBlock;
use crate::physics::pipework::build::Grid;

const RPM: f64 = 4_100.0;
const CYCLES: u32 = 15;
/// Frames compared, from the start of cycle 1: inside the first pass.
const WINDOW: usize = 16_384;
/// Octaves within this of a signal's loudest are judged [dB].
const AUDIBLE: f64 = 60.0;
/// The error has to be this far under each of them [dB].
const MARGIN: f64 = 30.0;

/// Everything that makes the next sample, the control step included.
#[derive(Clone)]
struct Rig {
    block: EngineBlock,
    driveline: Driveline,
    source: SnapshotSource,
    synth: EngineSynth,
    /// Frames rendered.
    frames: usize,
}

/// The mix and each stem, stereo interleaved.
struct Heard(Vec<Vec<f32>>);

impl Rig {
    fn new(preset: &'static EnginePreset) -> Self {
        let mut block = preset.block(Environment::default());
        block.throttle = 1.0;
        let mut driveline = Driveline::new(preset);
        driveline.rpm = RPM;
        driveline.throttle = 1.0;
        for _ in 0..PRIME_STEPS {
            driveline.govern_idle(&mut block, 1.0 / PHYSICS_HZ);
            block.update(1.0 / PHYSICS_HZ, RPM);
        }
        let rate = SAMPLE_RATE as f32;
        let config = preset
            .synth_config(&block, rate)
            .with_induction(preset.induction);
        let mut synth = EngineSynth::new(config);
        let grid = Grid {
            cell_length: 0.08,
            ..Grid::default()
        };
        let mut path = EnginePath::new(&block, rate, grid).unwrap();
        path.prime(RPM);
        synth.set_engine_path(path);
        let source = SnapshotSource::with_induction(&block, preset.induction);
        Self {
            block,
            driveline,
            source,
            synth,
            frames: 0,
        }
    }

    fn path(&self) -> &EnginePath {
        self.synth.engine_path().unwrap()
    }

    /// One frame into `heard`, and how far the crank turned in it.
    fn frame(&mut self, heard: &mut Heard) -> f64 {
        let dt = 1.0 / PHYSICS_HZ;
        let every = (f64::from(SAMPLE_RATE) / PHYSICS_HZ).round() as usize;
        if self.frames.is_multiple_of(every) {
            self.driveline.govern_idle(&mut self.block, dt);
            if let Some(knocks) = self.synth.solved_knocks() {
                self.block.report_cylinder_knocks(&knocks);
            }
            self.block.update(dt, RPM);
            let controls = EngineControls {
                throttle: 1.0,
                ..EngineControls::default()
            };
            self.synth
                .set_snapshot(&self.source.sample(&self.block, RPM, dt, controls));
            self.synth.update_gas_exhaust(&self.block);
        }
        self.frames += 1;
        let before = self.synth.crank_and_path().0;
        let mut mix = [0.0f32; 2];
        let mut stems = vec![Vec::new(); heard.0.len() - 1];
        self.synth
            .render_with_stems(&mut mix, 2, &mut stems, &mut Vec::new());
        heard.0[0].extend_from_slice(&mix);
        for (out, stem) in heard.0[1..].iter_mut().zip(stems) {
            out.extend(stem);
        }
        f64::from(self.synth.crank_and_path().0 - before).rem_euclid(1.0)
    }
}

/// The power of `x`, Hann windowed, in each octave from 31.5 Hz to 16 kHz.
fn octaves(x: impl Iterator<Item = f64>, into: &mut [f64; 10]) {
    let mut re: Vec<f64> = x
        .enumerate()
        .map(|(i, x)| x * (0.5 - 0.5 * (2.0 * PI * i as f64 / WINDOW as f64).cos()))
        .collect();
    assert_eq!(re.len(), WINDOW);
    let mut im = vec![0.0; WINDOW];
    let twiddle: Vec<(f64, f64)> = (0..WINDOW / 2)
        .map(|k| {
            let angle = -2.0 * PI * k as f64 / WINDOW as f64;
            (angle.cos(), angle.sin())
        })
        .collect();
    fft(&mut re, &mut im, &twiddle);
    for (band, into) in into.iter_mut().enumerate() {
        let centre = 1_000.0 * 2.0_f64.powi(band as i32 - 5);
        let bin = |hz: f64| (hz * WINDOW as f64 / f64::from(SAMPLE_RATE)).ceil() as usize;
        let (from, to) = (bin(centre / 2.0_f64.sqrt()), bin(centre * 2.0_f64.sqrt()));
        *into += (from..to)
            .map(|k| re[k] * re[k] + im[k] * im[k])
            .sum::<f64>();
    }
}

#[test]
fn compiled_playback_is_within_30_db_of_the_direct_solve() {
    let preset: &'static EnginePreset = Box::leak(Box::new(
        EnginePreset::from_file("engines/bmw_s65.toml").unwrap(),
    ));
    let mut direct = Rig::new(preset);
    let names: Vec<String> = std::iter::once("mix")
        .chain(direct.synth.source_names())
        .map(str::to_string)
        .collect();
    let silence = || Heard(vec![Vec::new(); names.len()]);

    // Recorded until the crank reaches the first whole cycle: state A.
    let mut capture = Capture::new(direct.path()).unwrap();
    let mut settling = silence();
    let record = |rig: &mut Rig, capture: &mut Capture, heard: &mut Heard| {
        let turned = rig.frame(heard);
        capture.push(rig.path(), turned, rig.block.throttle);
    };
    while capture.origin().is_none_or(|o| capture.angle() < o) {
        record(&mut direct, &mut capture, &mut settling);
    }
    let origin = capture.origin().unwrap();
    let position = capture.angle() - origin;
    let mut compiled = direct.clone();

    let mut heard = silence();
    let mut start = None;
    // The knocks after each frame of the cycles the loop holds: past them the
    // player is round again and the solve is not.
    let mut knocks = Vec::new();
    while capture.cycles() < CYCLES {
        record(&mut direct, &mut capture, &mut heard);
        if capture.angle() - origin < f64::from(CYCLES - 1) {
            if start.is_none() && capture.angle() - origin >= 1.0 {
                start = Some(knocks.len());
            }
            knocks.push(direct.path().knocks());
        }
    }
    let start = start.unwrap();
    assert!(start + WINDOW <= knocks.len());

    let point = capture.point(CYCLES, RPM, 1.0).unwrap();
    let settings = Settings {
        cell_length: 0.08,
        cfl: Grid::default().cfl,
        settle_cycles: 20,
        settle_seconds: 0.0,
        min_cycles: CYCLES - 1,
        seconds: 0.0,
    };
    let header = record::header(
        preset.name,
        &Environment::default(),
        &settings,
        SAMPLE_RATE,
        direct.path(),
    )
    .unwrap();
    let file = Compiled {
        header,
        points: vec![point],
    };
    let source = CompiledSource::new(&compiled.block, SAMPLE_RATE as f32, &file, 0).unwrap();
    compiled
        .synth
        .engine_path_mut()
        .unwrap()
        .replace_source(source, position);
    assert!(compiled.path().engine().is_none());
    let mut played = silence();
    let before = compiled.path().knocks();
    for (frame, &solved) in knocks.iter().enumerate() {
        compiled.frame(&mut played);
        assert_eq!(compiled.path().knocks(), solved, "frame {frame}");
    }
    assert_ne!(
        before,
        compiled.path().knocks(),
        "no knock to carry on from"
    );

    let mut failed = Vec::new();
    println!("octave margins [dB]; 31.5 Hz .. 16 kHz, `-` 60 dB under the loudest");
    for ((name, direct), played) in names.iter().zip(&heard.0).zip(&played.0) {
        let (mut signal, mut error, mut other) = ([0.0; 10], [0.0; 10], [0.0; 10]);
        for side in 0..2 {
            let take = |x: &[f32]| {
                let frames = x[2 * start..2 * (start + WINDOW)].iter().skip(side);
                frames.step_by(2).map(|&x| f64::from(x)).collect::<Vec<_>>()
            };
            let (a, b) = (take(direct), take(played));
            octaves(a.iter().copied(), &mut signal);
            octaves(b.iter().copied(), &mut other);
            octaves(a.iter().zip(&b).map(|(a, b)| a - b), &mut error);
        }
        let loudest = signal.iter().copied().fold(0.0, f64::max);
        if loudest == 0.0 {
            if other.iter().any(|&p| p > 0.0) {
                failed.push(format!("{name}: silent in the direct solve only"));
            }
            continue;
        }
        let mut row = String::new();
        let mut worst = f64::INFINITY;
        for (&signal, &error) in signal.iter().zip(&error) {
            if signal > loudest * 10.0_f64.powf(-AUDIBLE / 10.0) {
                let margin = 10.0 * (signal / error).log10();
                worst = worst.min(margin);
                row.push_str(&format!(" {margin:5.1}"));
            } else {
                row.push_str("     -");
            }
        }
        println!("{name:>20}:{row}  worst {worst:.1}");
        if worst < MARGIN {
            failed.push(format!("{name}: {worst:.1} dB"));
        }
    }
    assert!(failed.is_empty(), "{failed:#?}");
}
