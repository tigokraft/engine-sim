//! Finds the full-load cam positions of an engine with cam phasing the way a
//! dyno engineer does: at each speed, the lobe centres that give the most brake
//! torque, the cylinders and pipes solved together and settled.
//!
//! ```text
//! cargo run --release --example cam_map
//! cargo run --release --example cam_map -- --preset engines/bmw_s65.toml --rpm 3000,6000 --jobs 8
//! ```
//!
//! A grid of 6 by 6 over both phasers' whole ranges, then 5 by 5 around the
//! best at a quarter of the grid's spacing. Spark and mixture are what the
//! control unit sets at each point. No published torque or power enters.
//! Valve-to-piston clearance is not modelled, so a position found here is not
//! shown to be one the engine could be run at.
//!
//! It also prints the torque with the cams where the preset's opening angles
//! put them, and with each cam 10 degrees either side of the best.

use std::env;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use anyhow::{Context, Result};

use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::gas_engine::GasEngine;
use rust_engine_sim::physics::gas_exhaust::build::Grid;
use rust_engine_sim::physics::thermodynamics::HeatRelease;

/// Points of the first grid along each cam, and of the second.
const COARSE: usize = 6;
const FINE: i32 = 2;
/// How far either side of the best the flatness is read [deg].
const AWAY: f64 = 10.0;
/// Engine cycles at most, and the change of every cylinder's IMEP from one
/// cycle to the next at which it counts as settled.
const MOST_CYCLES: u64 = 40;
const SETTLED: f64 = 0.001;

/// Intake and exhaust lobe centres [deg; after and before gas-exchange TDC].
type Centres = [f64; 2];

#[derive(Debug, Clone, Copy)]
struct Point {
    at: Centres,
    /// Brake torque [N m].
    torque: f64,
    filling: f64,
    /// Burned share of the trapped charge [-].
    residual: f64,
    /// Spark advance [deg BTDC].
    spark: f64,
}

fn solve(preset: &EnginePreset, rpm: f64, at: Centres) -> Result<Point> {
    let mut preset = preset.clone();
    preset.cam_phasing = None;
    let [intake, exhaust] = at.map(f64::to_radians);
    preset.model.valves = preset
        .model
        .valves
        .with_cam_timing(0.5 * (intake + exhaust), 0.5 * (exhaust - intake));
    // The control unit and the thermal model come from the simple block.
    let mut block = preset.block(Environment::default());
    for _ in 0..600 {
        block.update(1.0 / 240.0, rpm);
    }
    let mut engine = GasEngine::new(&block, 48_000.0, Grid::default())?;
    engine.set_rpm(rpm);
    let (intake, exhaust) = engine.mouths();
    let (mut intake, mut exhaust) = (vec![0.0; intake], vec![0.0; exhaust]);
    let mut before: Vec<f64> = Vec::new();
    let mut steady = 0;
    while engine.cycles() < MOST_CYCLES && steady < 3 {
        let cycle = engine.cycles() + 1;
        while engine.cycles() < cycle {
            engine.next_sample(&mut intake, &mut exhaust)?;
        }
        let imep: Vec<f64> = engine
            .cylinders()
            .iter()
            .filter_map(|c| c.last_cycle().map(|l| l.imep))
            .collect();
        if imep.len() == before.len() {
            let settled = imep
                .iter()
                .zip(&before)
                .all(|(a, b)| (a / b - 1.0).abs() < SETTLED);
            steady = if settled { steady + 1 } else { 0 };
        }
        before = imep;
    }

    let geometry = block.model.geometry;
    let count = engine.cylinders().len() as f64;
    let (mut air, mut residual, mut peak) = (0.0, 0.0, 0.0_f64);
    for cylinder in engine.cylinders() {
        let last = cylinder.last_cycle().context("no cycle closed")?;
        air += last.trapped_air / count;
        residual += last.residual / count;
        peak = peak.max(last.peak_pressure);
    }
    let friction = block.friction.torque(
        peak,
        geometry.mean_piston_speed(rpm),
        block.total_displacement(),
        block.thermal.oil_temperature(),
    );
    let ambient = Environment::default();
    let density = ambient.pressure / (block.model.gas.mixture.r(0.0) * ambient.temperature);
    let spark = match block.model.combustion {
        HeatRelease::Spark(wiebe) => 360.0 - wiebe.spark_angle.to_degrees(),
        _ => f64::NAN,
    };
    Ok(Point {
        at,
        torque: engine.mean_torque() - friction,
        filling: air / (density * geometry.displacement()),
        residual,
        spark,
    })
}

/// Solves every one of `jobs`, `threads` at a time, in their order. A point the
/// gas solver gives up on is said so and has no torque to be chosen for.
fn solve_all(preset: &EnginePreset, jobs: &[(f64, Centres)], threads: usize) -> Vec<Point> {
    let next = AtomicUsize::new(0);
    let done: Mutex<Vec<(usize, Point)>> = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(&(rpm, at)) = jobs.get(i) else {
                    break;
                };
                let point = solve(preset, rpm, at).unwrap_or_else(|e| {
                    println!("{rpm:>5.0} FAILED in {:.1} ex {:.1}: {e:#}", at[0], at[1]);
                    Point {
                        at,
                        torque: f64::NEG_INFINITY,
                        filling: f64::NAN,
                        residual: f64::NAN,
                        spark: f64::NAN,
                    }
                });
                done.lock().expect("a solver panicked").push((i, point));
            });
        }
    });
    let mut done = done.into_inner().expect("a solver panicked");
    done.sort_by_key(|d| d.0);
    done.into_iter().map(|d| d.1).collect()
}

fn best(points: &[Point]) -> Point {
    *points
        .iter()
        .max_by(|a, b| a.torque.total_cmp(&b.torque))
        .expect("no points")
}

fn line(rpm: f64, what: &str, p: &Point) {
    println!(
        "{rpm:>5.0} {what:<6} in {:>6.1} ex {:>6.1}  brake {:>6.1} Nm {:>6.1} kW  \
         filling {:.3}  residual {:>5.2} %  spark {:>4.1}",
        p.at[0],
        p.at[1],
        p.torque,
        p.torque * rpm * std::f64::consts::PI / 30.0 / 1000.0,
        p.filling,
        100.0 * p.residual,
        p.spark,
    );
}

fn main() -> Result<()> {
    let mut path = "engines/bmw_s65.toml".to_string();
    let mut speeds = vec![
        1000.0, 2000.0, 3000.0, 3900.0, 5000.0, 6000.0, 7000.0, 8300.0,
    ];
    let mut threads = std::thread::available_parallelism().map_or(1, |n| n.get().min(24));
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        let value = args.next().context("every option takes a value")?;
        match arg.as_str() {
            "--preset" => path = value,
            "--rpm" => {
                speeds = value.split(',').map(str::parse).collect::<Result<_, _>>()?;
            }
            "--jobs" => threads = value.parse()?,
            _ => anyhow::bail!("usage: cam_map [--preset FILE] [--rpm R,R] [--jobs N]"),
        }
    }
    let preset = EnginePreset::from_file(&path).map_err(|e| anyhow::anyhow!("{path}: {e}"))?;
    let cam = preset
        .cam_phasing
        .as_ref()
        .context("this engine has no cam phasing")?;
    let ranges = cam.ranges().map(|r| r.map(f64::to_degrees));
    let spacing = ranges.map(|[low, high]| (high - low) / (COARSE - 1) as f64);
    let inside = |at: Centres| -> Centres {
        [0, 1].map(|side| at[side].clamp(ranges[side][0], ranges[side][1]))
    };
    let parked = [
        preset.model.valves.intake_centreline().to_degrees(),
        preset.model.valves.exhaust_centreline().to_degrees(),
    ];

    let mut jobs = Vec::new();
    for &rpm in &speeds {
        jobs.push((rpm, parked));
        for i in 0..COARSE {
            for j in 0..COARSE {
                let at = [
                    ranges[0][0] + i as f64 * spacing[0],
                    ranges[1][0] + j as f64 * spacing[1],
                ];
                jobs.push((rpm, inside(at)));
            }
        }
    }
    let coarse = solve_all(&preset, &jobs, threads);
    let per_speed = 1 + COARSE * COARSE;

    let mut fine_jobs = Vec::new();
    for (&rpm, points) in speeds.iter().zip(coarse.chunks(per_speed)) {
        let centre = best(&points[1..]).at;
        for i in -FINE..=FINE {
            for j in -FINE..=FINE {
                if (i, j) != (0, 0) {
                    let at = [
                        centre[0] + f64::from(i) * spacing[0] / 4.0,
                        centre[1] + f64::from(j) * spacing[1] / 4.0,
                    ];
                    fine_jobs.push((rpm, inside(at)));
                }
            }
        }
    }
    let fine = solve_all(&preset, &fine_jobs, threads);
    let per_fine = fine.len() / speeds.len();

    let optima: Vec<Point> = coarse
        .chunks(per_speed)
        .zip(fine.chunks(per_fine))
        .map(|(a, b)| best(&[best(&a[1..]), best(b)]))
        .collect();
    let around: Vec<(f64, Centres)> = speeds
        .iter()
        .zip(&optima)
        .flat_map(|(&rpm, o)| {
            let [i, e] = o.at;
            [[i - AWAY, e], [i + AWAY, e], [i, e - AWAY], [i, e + AWAY]].map(|at| (rpm, inside(at)))
        })
        .collect();
    let around = solve_all(&preset, &around, threads);

    println!("every point of the search:");
    for (&(rpm, _), p) in jobs.iter().zip(&coarse).chain(fine_jobs.iter().zip(&fine)) {
        line(rpm, "tried", p);
    }
    println!("\nbefore, best and {AWAY} degrees either side of the best:");
    for (k, &rpm) in speeds.iter().enumerate() {
        line(rpm, "parked", &coarse[k * per_speed]);
        line(rpm, "best", &optima[k]);
        for (name, p) in ["in -", "in +", "ex -", "ex +"]
            .iter()
            .zip(&around[4 * k..])
        {
            line(rpm, name, p);
        }
    }
    let row = |side: usize| {
        let values: Vec<String> = optima
            .iter()
            .map(|o| format!("{:.1}", o.at[side]))
            .collect();
        format!("[{}]", values.join(", "))
    };
    println!("\nfull load rows:\nintake  {}\nexhaust {}", row(0), row(1));
    Ok(())
}
