use super::build::*;
use crate::physics::gas_duct::{End, Ideal};
use crate::physics::gas_valve::ValveCylinder;
use crate::physics::plumbing::*;

const GAS: Ideal = Ideal {
    gamma: 1.33,
    gas_constant: 287.0,
};

const AMBIENT: Ambient = Ambient {
    pressure: 101_325.0,
    temperature: 300.0,
};

const COARSE: Grid = Grid {
    cell_length: 0.04,
    cfl: 0.8,
};

const AREA: f64 = 3.0e-4;

fn twin_bank() -> ExhaustSystem {
    let mut exhaust = ExhaustSystem::default_for_cylinders(4, 2);
    exhaust.cutout_fitted = true;
    exhaust
}

const BANKS: [usize; 4] = [0, 1, 0, 1];

fn blow(ducts: &mut ExhaustDucts, open: &[usize]) {
    for (cylinder, &valve) in ducts.valves.iter().enumerate() {
        ducts.network.set_cylinder(
            valve,
            ValveCylinder {
                pressure: 4.0e5,
                temperature: 1_100.0,
                burned_fraction: 1.0,
            },
        );
        let area = if open.contains(&cylinder) { AREA } else { 0.0 };
        ducts.network.set_valve_area(valve, area);
    }
}

/// Steps for `seconds` and returns the mass and energy that entered through the
/// valves and left through each mouth.
fn run(ducts: &mut ExhaustDucts, seconds: f64) -> (f64, f64, Vec<[f64; 2]>) {
    let (mut mass, mut energy) = (0.0, 0.0);
    let mut out = vec![[0.0; 2]; ducts.tailpipes.len()];
    let mut time = 0.0;
    while time < seconds {
        let h = ducts.network.advance(seconds - time).unwrap();
        time += h;
        for &valve in &ducts.valves {
            let flow = ducts.network.valve_flow(valve);
            mass += h * flow.mass;
            energy += h * flow.energy;
        }
        for (sum, &tail) in out.iter_mut().zip(&ducts.tailpipes) {
            let flux = ducts.network.end_flux((tail, End::Right));
            sum[0] += h * flux.mass;
            sum[1] += h * flux.energy;
        }
    }
    (mass, energy, out)
}

/// Runs a few blowdowns and checks that what the network holds is what went in
/// less what came out, and that gas reached every mouth.
fn check_balance(exhaust: &ExhaustSystem, banks: &[usize], open_cutout: bool) {
    let mut ducts = build(exhaust, banks, GAS, AMBIENT, COARSE, open_cutout);
    let (mass, energy) = (ducts.network.total_mass(), ducts.network.total_energy());
    let (mut into, mut heat) = (0.0, 0.0);
    let mut out = vec![[0.0; 2]; ducts.tailpipes.len()];
    for cycle in 0..3 * banks.len() {
        blow(&mut ducts, &[cycle % banks.len()]);
        for open in [true, false] {
            if !open {
                blow(&mut ducts, &[]);
            }
            let (m, e, o) = run(&mut ducts, 0.004);
            into += m;
            heat += e;
            for (sum, o) in out.iter_mut().zip(o) {
                sum[0] += o[0];
                sum[1] += o[1];
            }
        }
    }
    let left: f64 = out.iter().map(|o| o[0]).sum();
    let carried: f64 = out.iter().map(|o| o[1]).sum();
    assert!(into > 1e-4, "no gas went in: {into}");
    for (bank, o) in out.iter().enumerate() {
        assert!(o[0] > 0.05 * into / out.len() as f64, "mouth {bank}: {o:?}");
    }
    let mass_error = ducts.network.total_mass() - mass - (into - left);
    assert!(
        mass_error.abs() < 1e-9 * into,
        "mass {mass_error} of {into}"
    );
    let energy_error = ducts.network.total_energy() - energy - (heat - carried);
    assert!(
        energy_error.abs() < 1e-9 * heat,
        "energy {energy_error} of {heat}"
    );
}

#[test]
fn mass_and_energy_are_conserved_over_cycles() {
    check_balance(&twin_bank(), &BANKS, false);
}

#[test]
fn every_crossover_builds_and_passes_gas() {
    for crossover in [
        Crossover::None,
        Crossover::HPipe {
            position: 0.8,
            area: 1.5e-3,
        },
        Crossover::XPipe { position: 0.6 },
        Crossover::Balance180,
    ] {
        let mut exhaust = twin_bank();
        exhaust.crossover = crossover;
        check_balance(&exhaust, &BANKS, false);
    }
}

#[test]
fn every_silencer_builds_and_passes_gas() {
    let silencers = [
        Silencer::Straight,
        Silencer::Helmholtz(MufflerGeometry::default()),
        Silencer::ExpansionChamber {
            length: 0.3,
            area_ratio: 6.0,
            stages: 2,
        },
        Silencer::Absorptive {
            length: 0.4,
            area: 2.8e-3,
            packing_thickness: 0.05,
            packing_absorption: 0.8,
        },
        Silencer::QuarterWaveStub {
            length: 0.5,
            area: 2.0e-3,
        },
    ];
    for silencer in &silencers {
        let mut exhaust = twin_bank();
        exhaust.silencers = vec![silencer.clone()];
        check_balance(&exhaust, &BANKS, false);
    }
    let mut exhaust = twin_bank();
    exhaust.silencers = silencers.to_vec();
    check_balance(&exhaust, &BANKS, false);
    check_balance(&exhaust, &BANKS, true);
}

#[test]
fn turbine_secondary_open_header_and_single_builds_pass_gas() {
    let mut exhaust = twin_bank();
    exhaust.turbine = Some(TurbineGeometry {
        housing_ar: 0.8,
        blade_count: 11,
        scrolls: TurbineScrolls::Twin,
    });
    exhaust.secondary = vec![PipeSection::from_diameter(0.4, 0.055, 700.0)];
    check_balance(&exhaust, &BANKS, false);
    check_balance(&twin_bank().into_open_headers(), &BANKS, false);
    check_balance(&ExhaustSystem::default_for_cylinders(1, 1), &[0], false);
    check_balance(&ExhaustSystem::default_for_cylinders(4, 1), &[0; 4], false);
}

#[test]
fn equal_banks_blown_together_leave_equally() {
    let mut ducts = build(&twin_bank(), &BANKS, GAS, AMBIENT, COARSE, false);
    let mut out = [[0.0; 2]; 2];
    for pair in [[0, 1], [2, 3], [0, 1]] {
        blow(&mut ducts, &pair);
        let (_, _, o) = run(&mut ducts, 0.006);
        for (sum, o) in out.iter_mut().zip(o) {
            sum[0] += o[0];
            sum[1] += o[1];
        }
    }
    assert!(out[0][0] > 1e-4);
    assert!(
        (out[0][0] - out[1][0]).abs() < 1e-9 * out[0][0],
        "banks {out:?}"
    );
}

mod engine {
    use super::super::*;
    use crate::bench::EnginePreset;
    use crate::environment::Environment;

    const RATE: f64 = 48_000.0;

    fn warmed(rpm: f64) -> EngineBlock {
        let mut preset = EnginePreset::cross_plane_v8();
        preset.forced_induction.clear();
        let mut block = preset.block(Environment::default());
        for _ in 0..600 {
            block.update(1.0 / 240.0, rpm);
        }
        block
    }

    fn coarse() -> Grid {
        Grid {
            cell_length: 0.04,
            cfl: 0.8,
        }
    }

    fn render(block: &EngineBlock, rpm: f64, samples: usize, chunk: usize) -> Vec<f64> {
        let mut exhaust = GasExhaust::new(block, RATE, coarse(), false);
        exhaust.set_cycle_hz(rpm / 120.0);
        exhaust.set_variation(0.05);
        let mut out = Vec::with_capacity(samples);
        let mut flow = vec![0.0; exhaust.mouths()];
        while out.len() < samples {
            for _ in 0..chunk.min(samples - out.len()) {
                exhaust.next_sample(&mut flow).unwrap();
                out.push(flow.iter().sum());
            }
        }
        out
    }

    #[test]
    fn output_does_not_depend_on_the_block_size() {
        let block = warmed(3_000.0);
        let one = render(&block, 3_000.0, 3_000, 1);
        let many = render(&block, 3_000.0, 3_000, 512);
        assert!(one.iter().any(|x| x.abs() > 1e-4));
        assert_eq!(one, many);
    }

    /// The valve area is the curtain or seat area of the cam at that angle, and
    /// the volume is the slider-crank's.
    #[test]
    fn the_valve_and_volume_functions_are_the_analytic_ones() {
        let block = warmed(2_000.0);
        let valve = block.model.valves.exhaust;
        let mid = valve.open_angle + 0.5 * valve.duration;
        let seat = std::f64::consts::PI * valve.diameter * valve.diameter / 4.0;
        let curtain = std::f64::consts::PI * valve.diameter * valve.max_lift;
        let area = valve.discharge_coefficient * curtain.min(seat);
        assert!((valve.effective_area(mid) - area).abs() < 1e-12);
        let quarter = valve.open_angle + 0.25 * valve.duration;
        assert!((valve.lift(quarter) - 0.5 * valve.max_lift).abs() < 1e-12);
        let g = block.model.geometry;
        assert!((g.safe_volume(0.0) - g.clearance_volume()).abs() < 1e-12);
        let bottom = std::f64::consts::PI;
        assert!((g.safe_volume(bottom) - g.max_volume()).abs() < 1e-12);
    }

    /// Against the solver's own exhaust port flow, integrated over its ring.
    #[test]
    fn blowdown_mass_per_cycle_agrees_with_the_cylinder_solver() {
        for rpm in [800.0, 3_000.0] {
            let block = warmed(rpm);
            let cell_seconds =
                CYCLE_ANGLE / PHASE_CELLS as f64 / (rpm / 60.0 * std::f64::consts::TAU);
            let solver: f64 = block
                .ring
                .cells()
                .iter()
                .map(|s| -s.exhaust_flow * cell_seconds)
                .sum();
            let mut exhaust = GasExhaust::new(&block, RATE, coarse(), false);
            exhaust.set_cycle_hz(rpm / 120.0);
            let mut flow = vec![0.0; exhaust.mouths()];
            let samples = (RATE * 8.0 * 120.0 / rpm) as usize;
            for _ in 0..samples {
                exhaust.next_sample(&mut flow).unwrap();
            }
            let n = block.firing.len();
            let network: f64 = (0..n)
                .map(|i| exhaust.cycle_record(i).unwrap().expelled)
                .sum::<f64>()
                / n as f64;
            println!("{rpm} rpm: network {network:.4e} kg, solver {solver:.4e} kg");
            assert!(
                (network - solver).abs() < TOLERANCE * solver,
                "{rpm} rpm: network {network:e} kg, solver {solver:e} kg"
            );
        }
    }

    const TOLERANCE: f64 = 0.05;
}
