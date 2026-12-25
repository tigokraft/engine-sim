//! Solves a whole engine, cylinders and pipes together, at full load and held
//! speeds, and prints what each cylinder filled and made.
//!
//! ```text
//! cargo run --release --example gas_engine
//! cargo run --release --example gas_engine -- --preset engines/v12.toml --rpm 3000,6000
//! ```
//!
//! `--rate HZ` sets the rate of the mouth flows.

use std::env;

use anyhow::{Context, Result};

use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::gas_engine::GasEngine;
use rust_engine_sim::physics::gas_exhaust::build::Grid;

/// Engine cycles at most, and the change of every cylinder's IMEP from one
/// cycle to the next at which it counts as settled.
const MOST_CYCLES: u64 = 40;
const SETTLED: f64 = 0.001;

/// Processor seconds this thread has used, where Linux says.
fn processor_seconds() -> f64 {
    std::fs::read_to_string("/proc/thread-self/schedstat")
        .ok()
        .and_then(|s| s.split_whitespace().next()?.parse::<f64>().ok())
        .map_or(f64::NAN, |nanoseconds| 1e-9 * nanoseconds)
}

fn main() -> Result<()> {
    let mut path = "engines/bmw_s65.toml".to_string();
    let mut speeds = vec![2000.0, 3900.0, 6000.0, 8300.0];
    let mut rate = 48_000.0;
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        let value = args.next().context("every option takes a value")?;
        match arg.as_str() {
            "--preset" => path = value,
            "--rpm" => {
                speeds = value.split(',').map(str::parse).collect::<Result<_, _>>()?;
            }
            "--rate" => rate = value.parse()?,
            _ => anyhow::bail!("usage: gas_engine [--preset FILE] [--rpm R,R] [--rate HZ]"),
        }
    }
    let preset = EnginePreset::from_file(&path).map_err(|e| anyhow::anyhow!("{path}: {e}"))?;
    for rpm in speeds {
        solve(&preset, rpm, rate)?;
    }
    Ok(())
}

fn solve(preset: &EnginePreset, rpm: f64, rate: f64) -> Result<()> {
    // The control unit and the thermal model come from the simple block.
    let mut block = preset.block(Environment::default());
    for _ in 0..600 {
        block.update(1.0 / 240.0, rpm);
    }
    let mut engine = GasEngine::new(&block, rate, Grid::default())?;
    engine.set_rpm(rpm);
    let (intake, exhaust) = engine.mouths();
    let (mut intake, mut exhaust) = (vec![0.0; intake], vec![0.0; exhaust]);

    let started = processor_seconds();
    let mut before: Vec<f64> = Vec::new();
    let (mut steady, mut change) = (0, f64::INFINITY);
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
            change = imep
                .iter()
                .zip(&before)
                .fold(0.0, |worst, (a, b)| f64::max(worst, (a / b - 1.0).abs()));
            steady = if change < SETTLED { steady + 1 } else { 0 };
        }
        before = imep;
    }
    let cost = (processor_seconds() - started) / engine.time();

    let geometry = block.model.geometry;
    let swept = geometry.displacement();
    println!(
        "\n{} at {rpm:.0} rpm, {} cycles, last change of IMEP {:.3} %",
        preset.name,
        engine.cycles(),
        100.0 * change
    );
    println!(
        "cyl  air mg  residual %  IMEP bar  pumping bar  peak bar  at deg ATDC  EVO bar  EVO K"
    );
    let mut peak: f64 = 0.0;
    let count = engine.cylinders().len() as f64;
    let (mut air, mut imep, mut pumping) = (0.0, 0.0, 0.0);
    let (mut work, mut pumped, mut fuel) = (0.0, 0.0, 0.0);
    let (mut unburnt, mut oxidised) = (0.0, 0.0);
    for (i, cylinder) in engine.cylinders().iter().enumerate() {
        let last = cylinder.last_cycle().context("no cycle closed")?;
        let evo = last.exhaust_opening.context("no exhaust opening")?;
        peak = peak.max(last.peak_pressure);
        air += last.trapped_air / count;
        let model = cylinder.model();
        work += last.work;
        pumped += last.pumping_work;
        fuel += last.trapped_fuel * model.fuel_lhv;
        unburnt += last.crevice_unburnt_share(model.air_fuel_ratio) / count;
        oxidised += last.oxidised / (1.0 + model.air_fuel_ratio) / last.trapped_fuel / count;
        imep += last.imep / count;
        pumping += last.pumping_work / swept / count;
        println!(
            "{:>3}  {:>6.1}  {:>10.2}  {:>8.2}  {:>11.2}  {:>8.1}  {:>11.1}  {:>7.2}  {:>5.0}",
            i + 1,
            1e6 * last.trapped_air,
            100.0 * last.residual,
            1e-5 * last.imep,
            1e-5 * last.pumping_work / swept,
            1e-5 * last.peak_pressure,
            last.peak_angle.to_degrees() - 360.0,
            1e-5 * evo.pressure,
            evo.temperature,
        );
    }
    let torque = engine.mean_torque();
    let friction = block.friction.torque(
        peak,
        geometry.mean_piston_speed(rpm),
        block.total_displacement(),
        block.thermal.oil_temperature(),
    );
    let brake = torque - friction;
    println!(
        "mean: air {:.1} mg, IMEP {:.2} bar, pumping {:.2} bar",
        1e6 * air,
        1e-5 * imep,
        1e-5 * pumping
    );
    println!(
        "torque: indicated {torque:.1} Nm, friction {friction:.1} Nm, brake {brake:.1} Nm, \
         {:.1} kW",
        brake * rpm * std::f64::consts::PI / 30.0 / 1000.0
    );
    let ambient = Environment::default();
    let density = ambient.pressure / (block.model.gas.mixture.r(0.0) * ambient.temperature);
    println!(
        "filling {:.3}, efficiency net {:.2} %, gross {:.2} %, unburnt by the crevices {:.3} % of fuel, \
         oxidised after the flame {:.3} %",
        air / (density * swept),
        100.0 * work / fuel,
        100.0 * (work - pumped) / fuel,
        100.0 * unburnt,
        100.0 * oxidised
    );
    println!(
        "cost: {cost:.1} CPU seconds per engine second, clamped {}",
        engine.clamped()
    );
    Ok(())
}
