use super::ducts::ExhaustDucts;
use super::layout::chamber_volume;
use crate::physics::gas_duct::{End, Ideal};
use crate::physics::gas_valve::ValveCylinder;
use crate::physics::pipework::build::{Ambient, Grid};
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

/// The exhaust of an engine whose cylinders fire in the order they are numbered.
fn build(
    exhaust: &ExhaustSystem,
    banks: &[usize],
    gas: Ideal,
    ambient: Ambient,
    grid: Grid,
    open_cutout: bool,
) -> ExhaustDucts {
    let positions: Vec<usize> = (0..banks.len()).collect();
    super::layout::build(exhaust, banks, &positions, gas, ambient, grid, open_cutout)
        .expect("an exhaust")
}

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
            after_silencers: 0,
        },
        Crossover::XPipe {
            position: 0.6,
            window_area: None,
            after_silencers: 0,
        },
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

    /// What leaves a hot pipe pushes aside its own volume of the air outside,
    /// which is far more than the same mass of that air would fill.
    #[test]
    fn hot_exhaust_leaves_with_more_volume_than_its_mass_of_ambient_air() {
        let mut block = warmed(5_000.0);
        block.throttle = 1.0;
        let ambient = block.environment.air_density();
        let mut exhaust = GasExhaust::new(&block, RATE, coarse(), false);
        exhaust.set_cycle_hz(5_000.0 / 120.0);
        let mut flow = vec![0.0; exhaust.mouths()];
        let (mut mass, mut volume) = (0.0, 0.0);
        for n in 0..12_000 {
            exhaust.next_sample(&mut flow).unwrap();
            if n >= 6_000 {
                mass += flow[0];
                volume += exhaust.volume_flow(0);
            }
        }
        let ratio = volume / (mass / ambient);
        assert!(mass > 0.0 && ratio > 1.5, "volume ratio {ratio:.2}");
    }

    /// A pipe of a tenth of a micrometre asks for steps so short that a sample
    /// would never come. The first is there after a few steps, with the filter
    /// still empty.
    /// On a thread, so that a missing cap fails and does not hang.
    #[test]
    fn a_sample_that_takes_too_many_substeps_is_an_error() {
        let (done, result) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut preset = EnginePreset::inline_four();
            preset.exhaust.tailpipe.length = 1e-7;
            let mut block = preset.block(Environment::default());
            block.prime_ring(3_000.0);
            let mut exhaust = GasExhaust::new(&block, RATE, coarse(), false);
            exhaust.set_cycle_hz(3_000.0 / 120.0);
            let mut flow = vec![0.0; exhaust.mouths()];
            done.send((0..100).find_map(|_| exhaust.next_sample(&mut flow).err()))
        });
        let error = result
            .recv_timeout(std::time::Duration::from_secs(60))
            .expect("every sample ends");
        assert_eq!(error, Some(DuctError::TooManySubsteps));
    }

    /// The cap leaves room for a sample that is merely slow. A tailpipe of
    /// 7e-6 m is two cells of 3.5e-6 m, which gas at about 500 m/s crosses in
    /// steps of 0.8 * 3.5e-6 / 500 = 5.6e-9 s: some 3700 to a sample of
    /// 1/48000 s, each costing the network's 71 cells and the overhead of 1000,
    /// 4 million work in all. The first two samples take less, with the filter
    /// still filling.
    #[test]
    fn a_sample_that_takes_four_million_work_succeeds() {
        let mut preset = EnginePreset::inline_four();
        preset.exhaust.tailpipe.length = 7e-6;
        let mut block = preset.block(Environment::default());
        block.prime_ring(3_000.0);
        let mut exhaust = GasExhaust::new(&block, RATE, coarse(), false);
        exhaust.set_cycle_hz(3_000.0 / 120.0);
        let mut flow = vec![0.0; exhaust.mouths()];
        for _ in 0..2 {
            assert_eq!(exhaust.next_sample(&mut flow), Ok(()));
        }
        let before = exhaust.time;
        assert_eq!(exhaust.next_sample(&mut flow), Ok(()));
        let substeps = (exhaust.time - before) / exhaust.last;
        let work = substeps * (exhaust.ducts.network.cells() + SUBSTEP_OVERHEAD) as f64;
        assert!((3e6..5e6).contains(&work), "the sample took {work:.0} work");
    }

    /// Whoever lets go of the solver does not wait for a sample. A flag that is
    /// stored and never read fails here. Each run starts at rest, as a sample
    /// already waiting in the queue takes no substep.
    #[test]
    fn a_raised_stop_flag_ends_the_sample() {
        let mut block = EnginePreset::inline_four().block(Environment::default());
        block.prime_ring(3_000.0);
        let first = |stop| {
            let mut exhaust = GasExhaust::new(&block, RATE, coarse(), false);
            exhaust.set_cycle_hz(3_000.0 / 120.0);
            exhaust.set_stop(Arc::new(AtomicBool::new(stop)));
            exhaust.next_sample(&mut vec![0.0; exhaust.mouths()])
        };
        assert_eq!(first(false), Ok(()));
        assert_eq!(first(true), Err(DuctError::Stopped));
    }

    #[test]
    fn output_does_not_depend_on_the_thread_count() {
        let block = warmed(3_000.0);
        let run = |threads| {
            let mut exhaust = GasExhaust::new(&block, RATE, coarse(), false);
            exhaust.set_threads(threads);
            exhaust.set_cycle_hz(3_000.0 / 120.0);
            exhaust.set_variation(0.05);
            let mut flow = vec![0.0; exhaust.mouths()];
            let mut out = Vec::new();
            for _ in 0..3_000 {
                exhaust.next_sample(&mut flow).unwrap();
                out.extend(flow.iter().map(|v| v.to_bits()));
            }
            out
        };
        let one = run(1);
        assert!(one == run(2), "two threads differ from one");
        assert!(one == run(4), "four threads differ from one");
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

mod jets {
    use super::super::jet::*;
    use crate::analysis::orders::fft;

    const R: f64 = 290.0;
    const G: f64 = 1.33;

    fn at(p1: f64, mass_flow: f64) -> Jet {
        valve_jet(p1, 1_100.0, 101_325.0, G, R, mass_flow, 0.003)
    }

    #[test]
    fn no_flow_makes_no_sound() {
        assert_eq!(at(3.0e5, 0.0), Jet::default());
        assert_eq!(at(101_325.0, 0.01), Jet::default());
        assert_eq!(free_jet(0.0, 0.0, 0.06, 343.0).power, 0.0);
        let mut noise = JetNoise::new(48_000.0, 7);
        assert!((0..1_000).all(|_| noise.next(0.0, 1_000.0) == 0.0));
    }

    /// Power in proportion to the flow, and to the standard's efficiency of the
    /// pressure ratio.
    #[test]
    fn power_follows_the_formula() {
        let one = at(2.5e5, 0.01).power;
        assert!((at(2.5e5, 0.02).power / one - 2.0).abs() < 1e-9);
        // Choked, below a jet Mach number of root two:
        // eta = 1e-4 M^(6.6 F_L^2) of mdot c^2 / 2.
        let (p1, p2): (f64, f64) = (2.5e5, 101_325.0);
        let critical = (2.0 / (G + 1.0)).powf(G / (G - 1.0));
        let choking = p1 * (1.0 - 0.81 * (1.0 - critical));
        let ratio = p1 / (critical * p1 / choking * p2);
        let mach = (2.0 / (G - 1.0) * (ratio.powf((G - 1.0) / G) - 1.0)).sqrt();
        assert!(mach > 1.0 && mach < std::f64::consts::SQRT_2, "{mach}");
        let sonic = 2.0 * G * R * 1_100.0 / (G + 1.0);
        let expected = 1e-4 * mach.powf(6.6 * 0.81) * 0.5 * 0.01 * sonic;
        assert!(
            (one / expected - 1.0).abs() < 1e-9,
            "{one} against {expected}"
        );
        // Subsonic efficiency goes as M^3, so a small drop is far quieter.
        assert!(at(1.1e5, 0.01).power < 0.05 * one);
        // And the two regimes meet.
        let meet = p2 / (1.0 - 0.81 * (1.0 - critical));
        let below = at(meet * 0.999_999, 0.01).power;
        let above = at(meet * 1.000_001, 0.01).power;
        assert!((below / above - 1.0).abs() < 1e-3, "{below} {above}");
        // Lighthill: the eighth power of speed with the flow in proportion.
        let slow = free_jet(0.05, 50.0, 0.06, 343.0).power;
        let fast = free_jet(0.10, 100.0, 0.06, 343.0).power;
        assert!((fast / slow - 256.0).abs() < 1e-6);
    }

    /// Past a jet Mach number of root two the peak falls as
    /// `1.4 / sqrt(M^2 - 1)` of the sonic speed over the width, meeting the
    /// branch below, and past a pressure ratio of 22 / alpha nothing changes
    /// but the stream.
    #[test]
    fn a_strongly_choked_jet_follows_the_shock_cells() {
        let p2: f64 = 101_325.0;
        let critical = (2.0 / (G + 1.0)).powf(G / (G - 1.0));
        let alpha = critical / (1.0 - 0.81 * (1.0 - critical));
        let sonic = (2.0 * G * R * 1_100.0 / (G + 1.0)).sqrt();
        // M = sqrt(2) where p1 / (alpha p2) = G^(G / (G - 1)).
        let meet = alpha * p2 * G.powf(G / (G - 1.0));
        let below = at(meet * 0.999_999, 0.01).peak_hz;
        let above = at(meet * 1.000_001, 0.01).peak_hz;
        assert!((below / above - 1.0).abs() < 0.02, "{below} {above}");
        let p1 = 8.0e5;
        let mach = (2.0 / (G - 1.0) * ((p1 / (alpha * p2)).powf((G - 1.0) / G) - 1.0)).sqrt();
        assert!(mach > std::f64::consts::SQRT_2);
        let expected = 0.2 * 1.4 * sonic / (mach * mach - 1.0).sqrt() / 0.006;
        assert!((at(p1, 0.01).peak_hz / expected - 1.0).abs() < 1e-9);
        let cap = 22.0 * alpha * p2;
        assert_eq!(at(1.1 * cap, 0.01), at(2.0 * cap, 0.01));
    }

    /// The bands together hold what the standard's spectrum holds from 90 Hz to
    /// 22 kHz, within what their overlap adds.
    #[test]
    fn the_noise_has_the_power_it_is_given_and_repeats_from_its_seed() {
        let run = || {
            let mut noise = JetNoise::new(48_000.0, 3);
            (0..96_000)
                .map(|_| noise.next(4.0, 2_000.0))
                .collect::<Vec<_>>()
        };
        let x = run();
        assert_eq!(x, run());
        let square = x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64;
        assert!((2.0..8.0).contains(&square), "{square} against about 4");
    }

    /// Mean square of `x` in the octave about each of `octaves`, from
    /// Hann-windowed spectra half overlapping.
    fn octave_squares(x: &[f64], rate: f64, octaves: &[f64]) -> Vec<f64> {
        const SIZE: usize = 8_192;
        let turn = |i: usize| std::f64::consts::TAU * i as f64 / SIZE as f64;
        let twiddle: Vec<_> = (0..SIZE / 2)
            .map(|k| (turn(k).cos(), -turn(k).sin()))
            .collect();
        let window: Vec<_> = (0..SIZE).map(|i| 0.5 - 0.5 * turn(i).cos()).collect();
        let weight: f64 = window.iter().map(|w| w * w).sum();
        let mut power = vec![0.0; SIZE / 2];
        let mut blocks = 0;
        for block in x.windows(SIZE).step_by(SIZE / 2) {
            let mut re: Vec<_> = block.iter().zip(&window).map(|(x, w)| x * w).collect();
            let mut im = vec![0.0; SIZE];
            fft(&mut re, &mut im, &twiddle);
            for (k, p) in power.iter_mut().enumerate() {
                *p += 2.0 * (re[k] * re[k] + im[k] * im[k]) / (SIZE as f64 * weight);
            }
            blocks += 1;
        }
        let width = rate / SIZE as f64;
        octaves
            .iter()
            .map(|centre| {
                let edge = std::f64::consts::SQRT_2;
                let from = (centre / edge / width).ceil() as usize;
                let to = (centre * edge / width).ceil() as usize;
                power[from..to].iter().sum::<f64>() / f64::from(blocks)
            })
            .collect()
    }

    /// Every octave from 125 Hz to 8 kHz holds what the separation source's
    /// formula and the jet's give it, wherever their peak or knee is.
    #[test]
    fn the_noise_follows_both_spectra_in_every_octave() {
        let octaves: [f64; 7] = std::array::from_fn(|i| 125.0 * f64::from(1u32 << i));
        // The standard's shape and its integral over `dx / x`.
        let shape = |x: f64| 1.0 / ((1.0 + (0.5 * x).powf(2.5)) * (1.0 + (0.5 / x).powf(1.7)));
        let integral: f64 = (-1_500..1_500)
            .map(|i| shape((f64::from(i) * 0.01).exp()) * 0.01)
            .sum();
        // Level per third octave to the knee, 28 dB a decade down above it.
        let separation = |f: f64, knee: f64| (f / knee).max(1.0).powf(-2.8);
        for rate in [44_100.0, 48_000.0] {
            for peak in [100.0, 180.0, 420.0, 1_000.0, 2_400.0, 5_700.0, 10_000.0] {
                for jet in [false, true] {
                    let expected = |f: f64| {
                        if jet {
                            std::f64::consts::LN_2 / integral * shape(f / peak)
                        } else {
                            separation(f, peak)
                        }
                    };
                    let mut noise = JetNoise::new(rate, 5);
                    let x: Vec<f64> = (0..1 << 19)
                        .map(|_| {
                            if jet {
                                noise.next(1.0, peak)
                            } else {
                                noise.next_by_band(expected)
                            }
                        })
                        .collect();
                    for (&f, found) in octaves.iter().zip(octave_squares(&x, rate, &octaves)) {
                        let db = 10.0 * (found / expected(f)).log10();
                        assert!(
                            db.abs() < 1.5,
                            "jet {jet}, peak {peak} Hz at {rate}: {db:+.2} dB at {f} Hz"
                        );
                    }
                }
            }
        }
    }
}

fn shared_muffler() -> Silencer {
    let tube = MufflerTube {
        length: 0.25,
        diameter: 0.05,
        packing_thickness: 0.03,
    };
    Silencer::SharedMuffler(Muffler {
        volume: 0.035,
        length: 0.5,
        inlet: tube,
        outlets: 4,
        outlet: tube,
    })
}

/// Two banks end in one muffler with four ways out, and what one bank blows
/// leaves by all four alike, the gas accounted for throughout.
#[test]
fn a_shared_muffler_joins_the_banks_and_conserves() {
    let mut exhaust = twin_bank();
    exhaust.silencers = vec![shared_muffler()];
    check_balance(&exhaust, &BANKS, false);
    let mut ducts = build(&exhaust, &BANKS, GAS, AMBIENT, COARSE, false);
    assert_eq!(ducts.tailpipes.len(), 4);
    blow(&mut ducts, &[0, 1]);
    ducts.network.step(0.02).unwrap();
    let out: Vec<f64> = ducts
        .tailpipes
        .iter()
        .map(|&t| ducts.network.end_flux((t, End::Right)).mass)
        .collect();
    assert!(out[0].abs() > 0.0);
    for flow in &out[1..] {
        assert!((flow - out[0]).abs() < 1e-9 * out[0].abs(), "{out:?}");
    }
}

/// The chamber is what the tubes and their packing leave of the shell.
#[test]
fn a_muffler_chamber_is_what_its_tubes_leave() {
    let Silencer::SharedMuffler(muffler) = shared_muffler() else {
        unreachable!()
    };
    let tube = std::f64::consts::FRAC_PI_4 * 0.11 * 0.11 * 0.25;
    let left = 0.035 - 6.0 * tube;
    assert!((chamber_volume(&muffler, 2) - left.max(0.007)).abs() < 1e-12);
}

/// Two banks of one long pipe each, so that nothing reflected is back at a mouth
/// within the run, crossing through `crossover`.
fn long_banks(crossover: Crossover) -> ExhaustDucts {
    let mut exhaust = twin_bank();
    exhaust.primaries = vec![PipeSection::from_diameter(6.0, 0.063, 600.0)];
    exhaust.collector = Collector::from_diameter(1, 0.063, 0.04);
    exhaust.crossover = crossover;
    exhaust.silencers.clear();
    exhaust.tailpipe = PipeSection::from_diameter(6.0, 0.063, 600.0);
    let grid = Grid {
        cell_length: 0.02,
        cfl: 0.8,
    };
    build(&exhaust, &[0, 1], GAS, AMBIENT, grid, false)
}

/// The amplitude of `x`, sampled every `dt`, at `hz`.
fn amplitude(x: &[f64], dt: f64, hz: f64) -> f64 {
    let (re, im) = x.iter().enumerate().fold((0.0, 0.0), |(re, im), (i, v)| {
        let phase = std::f64::consts::TAU * hz * dt * i as f64;
        (re + v * phase.cos(), im + v * phase.sin())
    });
    f64::hypot(re, im)
}

#[test]
fn an_x_pipe_window_passes_low_frequencies_and_keeps_high_ones_on_their_side() {
    let mut ducts = long_banks(Crossover::XPipe {
        position: 0.0,
        window_area: None,
        after_silencers: 0,
    });
    let dt = 1.0 / 48_000.0;
    let mut mouths = [Vec::new(), Vec::new()];
    for (cylinder, &valve) in ducts.valves.iter().enumerate() {
        ducts.network.set_cylinder(
            valve,
            ValveCylinder {
                // Weak: the tees' chambers lose the velocity head of what
                // enters them, which is not the acoustics under test.
                pressure: if cylinder == 0 {
                    1.03e5
                } else {
                    AMBIENT.pressure
                },
                temperature: 600.0,
                burned_fraction: 1.0,
            },
        );
    }
    // 35 ms: the pulse is at the mouths after about 25, its first echo after 49.
    for sample in 0..1_680 {
        let area = if sample < 24 { AREA } else { 0.0 };
        ducts.network.set_valve_area(ducts.valves[0], area);
        ducts.network.step(dt).unwrap();
        for (x, &tail) in mouths.iter_mut().zip(&ducts.tailpipes) {
            x.push(ducts.network.end_flux((tail, End::Right)).mass);
        }
    }
    let energy = |hz| mouths.each_ref().map(|x| amplitude(x, dt, hz).powi(2));
    let [near, far] = energy(1_000.0);
    let [low_near, low_far] = energy(50.0);
    let (share, low) = (far / (near + far), low_far / (low_near + low_far));
    assert!(far < 0.9 * near, "1 kHz: {far} across, {near} straight on");
    assert!(low > share + 0.05, "{low} at 50 Hz, {share} at 1 kHz");
    assert!(low > 0.4, "{low} at 50 Hz");
}

/// The half-order energy of each mouth, and of the two summed, for a
/// cross-plane V8 blowing gently through `crossover`. The valves stay choked, so
/// the pipes are linear and what symmetry cancels, cancels.
fn half_orders(crossover: Crossover) -> [f64; 3] {
    // Cylinders in firing order, and the bank of each.
    const BANK: [usize; 8] = [0, 1, 0, 0, 1, 0, 1, 1];
    const CYCLE: usize = 720;
    let mut exhaust = twin_bank();
    exhaust.crossover = crossover;
    exhaust.silencers.clear();
    let mut ducts = build(&exhaust, &BANK, GAS, AMBIENT, COARSE, false);
    // 7000 rpm, a sample a degree of crank.
    let dt = 1.0 / (7_000.0 / 120.0 * CYCLE as f64);
    for &valve in &ducts.valves {
        ducts.network.set_cylinder(
            valve,
            ValveCylinder {
                pressure: 4.0e5,
                temperature: 800.0,
                burned_fraction: 1.0,
            },
        );
    }
    let mut mouths = [Vec::new(), Vec::new()];
    // Opened over the first cycles, so that the pipes' own resonances, which
    // nothing but the wall damps, are not set ringing.
    let (cycles, ramp, heard) = (60, 30, 16);
    for sample in 0..cycles * CYCLE {
        for (slot, &valve) in ducts.valves.iter().enumerate() {
            let open = (sample + CYCLE - slot * CYCLE / 8) % CYCLE < 180;
            let rise = (sample as f64 / (ramp * CYCLE) as f64).min(1.0);
            let level = (std::f64::consts::FRAC_PI_2 * rise).sin().powi(2);
            let area = if open { 0.01 * AREA * level } else { 0.0 };
            ducts.network.set_valve_area(valve, area);
        }
        ducts.network.step(dt).unwrap();
        if sample >= (cycles - heard) * CYCLE {
            for (x, &tail) in mouths.iter_mut().zip(&ducts.tailpipes) {
                x.push(ducts.network.end_flux((tail, End::Right)).mass);
            }
        }
    }
    let sum: Vec<f64> = mouths[0]
        .iter()
        .zip(&mouths[1])
        .map(|(a, b)| a + b)
        .collect();
    let cycle_hz = 1.0 / (dt * CYCLE as f64);
    [&mouths[0], &mouths[1], &sum].map(|x| {
        // The half orders of the crank are the odd harmonics of the cycle.
        let n = x.len() as f64;
        let hann: Vec<f64> = x
            .iter()
            .enumerate()
            .map(|(i, v)| v * (std::f64::consts::PI * i as f64 / n).sin().powi(2))
            .collect();
        let energy = |k: usize| amplitude(&hann, dt, k as f64 * cycle_hz).powi(2);
        (1..16).step_by(2).map(energy).sum::<f64>()
    })
}

#[test]
fn a_cross_plane_v8_keeps_its_half_orders_at_each_x_pipe_outlet() {
    let [left, right, sum] = half_orders(Crossover::XPipe {
        position: 0.06,
        window_area: None,
        after_silencers: 0,
    });
    assert!(sum < 1e-3 * left.min(right), "{left} {right}, summed {sum}");
    // A chamber that mixes the banks completely gives each mouth half the sum.
    let [mixed, ..] = half_orders(Crossover::Balance180);
    assert!(
        mixed < 1e-3 * left.min(right),
        "{left} {right}, mixed {mixed}"
    );
}

#[test]
fn a_crossover_sits_behind_the_silencers_it_is_told_to() {
    let can = |length, diameter: f64| Silencer::Absorptive {
        length,
        area: std::f64::consts::FRAC_PI_4 * diameter * diameter,
        packing_thickness: 0.0,
        packing_absorption: 0.0,
    };
    let mut exhaust = twin_bank();
    exhaust.silencers = vec![can(0.52, 0.08), can(0.72, 0.09)];
    for behind in 0..=2 {
        exhaust.crossover = Crossover::XPipe {
            position: 0.32,
            window_area: None,
            after_silencers: behind,
        };
        let ducts = build(&exhaust, &BANKS, GAS, AMBIENT, COARSE, false);
        // Ducts are made in the order the gas meets them.
        let at = |length: f64| -> Vec<usize> {
            ducts
                .ducts
                .iter()
                .enumerate()
                .filter(|(_, info)| {
                    let duct = ducts.network.duct(info.duct);
                    (duct.dx() * duct.cells() as f64 - length).abs() < 1e-9
                })
                .map(|(i, _)| i)
                .collect()
        };
        let (run, first, second) = (at(0.32), at(0.52), at(0.72));
        assert_eq!((run.len(), first.len(), second.len()), (2, 2, 2));
        let cans = [first, second];
        for (i, can) in cans.iter().enumerate() {
            if i < behind {
                assert!(can[1] < run[0], "{behind}: {can:?} {run:?}");
            } else {
                assert!(can[0] > run[1], "{behind}: {can:?} {run:?}");
            }
        }
        check_balance(&exhaust, &BANKS, false);
    }
}

/// The valve and its cylinder, on their own: one cylinder, its valve held open
/// on a pipe closed at the far end, no walls and no second valve.
mod coupling {
    use super::super::*;
    use crate::bench::EnginePreset;
    use crate::environment::Environment;
    use crate::physics::gas_duct::{GasDuct, Primitive};
    use crate::physics::gas_junction::GasNetwork;

    const PRESSURE: f64 = 101_325.0;
    const TEMPERATURE: f64 = 300.0;

    /// A pipe `length` long in `cells` cells behind a valve of effective area
    /// `area`, the cylinder full of the pipe's gas at `crank`, turning at
    /// `omega`.
    fn rig(
        length: f64,
        cells: usize,
        area: f64,
        geometry: CylinderGeometry,
        crank: f64,
        omega: f64,
    ) -> GasExhaust {
        let block = EnginePreset::cross_plane_v8().block(Environment::default());
        let coarse = Grid {
            cell_length: 0.04,
            cfl: 0.8,
        };
        let mut rig = GasExhaust::new(&block, 48_000.0, coarse, false);
        let pipe = std::f64::consts::PI * 0.02 * 0.02;
        let mut network = GasNetwork::new(rig.gas);
        let duct = network.add_duct(GasDuct::new(length, &vec![pipe; cells + 1], rig.gas));
        let valve = network.add_valve((duct, End::Left));
        rig.ducts = ExhaustDucts {
            shells: Vec::new(),
            network,
            valves: vec![valve],
            primaries: vec![duct],
            tailpipes: Vec::new(),
            ducts: Vec::new(),
            entries: Vec::new(),
        };
        // The walls of the ducts just dropped go with them.
        rig.walls.clear();
        rig.taps = walls::WallTaps::new(&[], 48_000.0);
        // Seat-limited, so the area is the same all the time it is open.
        rig.valve.open_angle = 0.1;
        rig.valve.duration = CYCLE_ANGLE - 0.2;
        rig.valve.max_lift = 100.0;
        rig.valve.diameter = (4.0 * area / std::f64::consts::PI).sqrt();
        rig.valve.count = 1;
        rig.valve.discharge_coefficient = 1.0;
        rig.geometry = geometry;
        rig.frame.intake_flow.fill(0.0);
        rig.frame.motored_intake_flow.fill(0.0);
        rig.frame.wall_loss.fill(0.0);
        rig.frame.motored_wall_loss.fill(0.0);
        rig.jet_noise = false;
        rig.crank = crank;
        rig.omega = omega;
        let volume = geometry.safe_volume(crank);
        let mass = PRESSURE * volume / (rig.gas.r(0.0) * TEMPERATURE);
        rig.cylinders = vec![Reservoir {
            open: true,
            mass,
            energy: mass * rig.gas.internal_energy(TEMPERATURE, 0.0),
            angle: crank,
            volume,
            ..Reservoir::default()
        }];
        rig
    }

    /// With the piston still, no wave can gain: the cylinder and pipe are a
    /// closed box. The acoustic energy is quadratic in disturbances of 200 Pa
    /// on 101 kPa, so what that form leaves out is of order 0.2 %, and the
    /// half substep between the pressure and velocity samples is smaller; 1 %
    /// covers both. The lag made it grow severalfold in the half second.
    #[test]
    fn a_held_open_valve_does_not_feed_the_waves() {
        const PULSE: f64 = 200.0;
        for volume in [0.06e-3, 0.35e-3, 0.65e-3] {
            for area in [2.0e-4, 4.0e-4, 8.0e-4] {
                // At bottom dead centre with a compression ratio of 2, the
                // cylinder holds its bore times its stroke, taken twice.
                let side = (volume * 2.0 / std::f64::consts::PI).cbrt();
                let geometry = CylinderGeometry::new(side, side, 2.0 * side, 2.0);
                // Half a metre of pipe in the 20 mm cells the engines run.
                let (length, cells) = (0.5, 25);
                let mut rig = rig(length, cells, area, geometry, std::f64::consts::PI, 0.0);
                let volume = geometry.safe_volume(std::f64::consts::PI);
                let duct = rig.ducts.primaries[0];
                let gas = rig.gas;
                let gamma = gas.gamma(TEMPERATURE, 0.0);
                let density = gas.density(PRESSURE, TEMPERATURE, 0.0);
                for i in 0..cells {
                    let x = (i as f64 + 0.5) / cells as f64;
                    let p = PRESSURE + PULSE * (0.5 * std::f64::consts::PI * x).sin().powi(2);
                    rig.ducts.network.duct_mut(duct).set_cell(
                        i,
                        Primitive {
                            density: density * (p / PRESSURE).powf(1.0 / gamma),
                            velocity: 0.0,
                            pressure: p,
                            burned_fraction: 0.0,
                        },
                    );
                }
                let stiffness = gamma * PRESSURE;
                let energy = |rig: &GasExhaust| {
                    let pipe = rig.ducts.network.duct(duct);
                    let waves: f64 = (0..cells)
                        .map(|i| {
                            let w = pipe.cell(i);
                            let p = w.pressure - PRESSURE;
                            pipe.cell_area(i)
                                * pipe.dx()
                                * (0.5 * p * p / stiffness
                                    + 0.5 * density * w.velocity * w.velocity)
                        })
                        .sum();
                    let p = rig.state(&rig.cylinders[0]).pressure - PRESSURE;
                    waves + 0.5 * p * p * volume / stiffness
                };
                let totals = |rig: &GasExhaust| {
                    let c = rig.cylinders[0];
                    [
                        c.mass + rig.ducts.network.total_mass(),
                        c.energy + rig.ducts.network.total_energy(),
                    ]
                };
                let (start, held) = (energy(&rig), totals(&rig));
                let mut most: f64 = 0.0;
                while rig.time < 0.5 {
                    rig.substep().unwrap();
                    most = most.max(energy(&rig));
                }
                println!(
                    "{:.2} L, {:.0} cm2: at most {:.3}, at the end {:.3}",
                    volume * 1e3,
                    area * 1e4,
                    most / start,
                    energy(&rig) / start
                );
                assert!(
                    most < 1.01 * start,
                    "{volume:e} m3, {area:e} m2: {}",
                    most / start
                );
                for (now, was) in totals(&rig).iter().zip(held) {
                    assert!((now / was - 1.0).abs() < 1e-9, "{now} from {was}");
                }
            }
        }
    }

    /// The pressure of the cylinder at `times`, the piston going once round
    /// from bottom dead centre, its pipe in `cells` cells.
    fn turned(rpm: f64, cells: usize, times: &[f64]) -> Vec<f64> {
        let geometry = CylinderGeometry::new(0.092, 0.0752, 0.141, 12.0);
        let omega = rpm / 60.0 * std::f64::consts::TAU;
        let mut rig = rig(0.1, cells, 8.0e-4, geometry, std::f64::consts::PI, omega);
        let mut record = vec![(0.0, PRESSURE)];
        while rig.time < times[times.len() - 1] || record.len() < 4 {
            rig.substep().unwrap();
            record.push((rig.time, rig.state(&rig.cylinders[0]).pressure));
        }
        // Cubic between substeps, far finer than what is being compared.
        times
            .iter()
            .map(|&t| {
                let after = record.partition_point(|r| r.0 < t);
                let first = after.saturating_sub(2).min(record.len() - 4);
                let four = &record[first..first + 4];
                four.iter()
                    .enumerate()
                    .map(|(i, &(ti, p))| {
                        four.iter()
                            .enumerate()
                            .filter(|&(j, _)| j != i)
                            .fold(p, |p, (_, &(tj, _))| p * (t - tj) / (ti - tj))
                    })
                    .sum()
            })
            .collect()
    }

    /// The substep follows the cells, so halving both quarters the error of a
    /// second-order solve and only halves that of one with a lag. Halving the
    /// substep on fixed cells would not do: the pipe scheme's own error then
    /// falls at first order, however the valve is coupled. Three is between
    /// two and four, below four by what the orifice's kink where the flow
    /// turns can cost.
    #[test]
    fn a_moving_piston_is_followed_at_second_order() {
        for rpm in [3_000.0, 7_000.0] {
            let turn = 60.0 / rpm;
            let times: Vec<f64> = (1..=200).map(|i| turn * f64::from(i) / 200.0).collect();
            let [full, half, quarter] = [10, 20, 40].map(|cells| turned(rpm, cells, &times));
            let apart = |a: &[f64], b: &[f64]| {
                a.iter()
                    .zip(b)
                    .map(|(a, b)| (a - b).powi(2))
                    .sum::<f64>()
                    .sqrt()
            };
            let (coarse, fine) = (apart(&full, &half), apart(&half, &quarter));
            println!(
                "{rpm} rpm: ratio {:.2}, {coarse:.3e} to {fine:.3e}",
                coarse / fine
            );
            assert!(coarse / fine > 3.0, "{rpm} rpm: ratio {}", coarse / fine);
        }
    }
}

mod sections {
    use super::*;

    fn straight(length: f64, diameter: f64) -> Section {
        Section::Straight { length, diameter }
    }

    fn pipe(sections: Vec<Section>) -> PipeSection {
        PipeSection::from_sections(sections, 700.0).expect("a pipe")
    }

    /// Every duct's cells as `(length, area)`, after three cylinders' blowdowns,
    /// and the gas in them.
    fn blown(exhaust: &ExhaustSystem) -> (Vec<(f64, f64)>, Vec<f64>) {
        let mut ducts = build(exhaust, &BANKS, GAS, AMBIENT, COARSE, false);
        for cylinder in 0..3 {
            blow(&mut ducts, &[cylinder]);
            run(&mut ducts, 0.003);
        }
        let mut shape = Vec::new();
        let mut gas = Vec::new();
        for info in &ducts.ducts {
            let duct = ducts.network.duct(info.duct);
            for i in 0..duct.cells() {
                shape.push((duct.dx(), duct.cell_area(i)));
                gas.push(duct.cell(i).pressure);
            }
        }
        (shape, gas)
    }

    fn with_pipes(primary: PipeSection, tail: PipeSection) -> ExhaustSystem {
        let mut exhaust = twin_bank();
        exhaust.primaries = vec![primary; 4];
        exhaust.tailpipe = tail;
        exhaust
    }

    fn assert_same(a: &ExhaustSystem, b: &ExhaustSystem) {
        let ((shape_a, gas_a), (shape_b, gas_b)) = (blown(a), blown(b));
        assert_eq!(shape_a.len(), shape_b.len(), "cells");
        for (a, b) in shape_a.iter().zip(&shape_b) {
            assert!((a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12 * a.1);
        }
        for (a, b) in gas_a.iter().zip(&gas_b) {
            assert!((a - b).abs() < 1e-6 * a, "{a} against {b}");
        }
    }

    #[test]
    fn many_straight_sections_are_one_straight_pipe() {
        let one = |length| PipeSection::from_diameter(length, 0.040, 700.0);
        let many = |parts: &[f64]| {
            pipe(
                parts
                    .iter()
                    .map(|&length| straight(length, 0.040))
                    .collect(),
            )
        };
        assert_same(
            &with_pipes(one(0.52), one(1.0)),
            &with_pipes(many(&[0.1, 0.13, 0.07, 0.22]), many(&[0.3, 0.3, 0.3, 0.1])),
        );
    }

    #[test]
    fn a_bend_of_no_angle_is_a_straight_pipe() {
        let one = |length| PipeSection::from_diameter(length, 0.040, 700.0);
        let bend = Section::Bend {
            diameter: 0.040,
            radius: 0.08,
            angle_deg: 0.0,
            plane_deg: None,
        };
        let with_bend = |a, b| pipe(vec![straight(a, 0.040), bend, straight(b, 0.040)]);
        let bent = with_pipes(with_bend(0.2, 0.32), with_bend(0.5, 0.5));
        assert!(bent.tailpipe.bends().is_empty());
        assert_same(&with_pipes(one(0.52), one(1.0)), &bent);
    }

    #[test]
    fn a_cone_runs_linearly_in_bore_and_keeps_its_volume() {
        let cone = pipe(vec![
            straight(0.1, 0.040),
            Section::Cone {
                length: 0.2,
                inlet: 0.040,
                outlet: 0.060,
            },
            straight(0.1, 0.060),
        ]);
        let areas = cone.face_areas(8);
        let bore = |i: usize| 2.0 * (areas[i] / std::f64::consts::PI).sqrt();
        for (i, expected) in [0.040, 0.040, 0.040, 0.045, 0.050, 0.055, 0.060]
            .into_iter()
            .enumerate()
        {
            assert!((bore(i) - expected).abs() < 1e-12, "face {i}: {}", bore(i));
        }
        let volume = std::f64::consts::PI
            * (0.1 * 0.02 * 0.02
                + 0.1 * 0.03 * 0.03
                + 0.2 / 3.0 * (0.02 * 0.02 + 0.02 * 0.03 + 0.03 * 0.03));
        assert!((cone.volume() - volume).abs() < 1e-12);
        assert!((cone.length - 0.4).abs() < 1e-12);
        check_balance(&with_pipes(cone, cone), &BANKS, false);
    }

    #[test]
    fn a_bend_is_as_long_as_its_arc() {
        let bend = Section::Bend {
            diameter: 0.05,
            radius: 0.1,
            angle_deg: 90.0,
            plane_deg: Some(30.0),
        };
        assert!((bend.length() - 0.1 * std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    }

    #[test]
    fn impossible_pipes_are_refused_by_section() {
        let bend = |radius, angle_deg| Section::Bend {
            diameter: 0.040,
            radius,
            angle_deg,
            plane_deg: None,
        };
        let good = straight(0.2, 0.040);
        for (sections, word) in [
            (vec![good, straight(0.2, 0.045)], "section 2: starts at"),
            (vec![good, straight(0.0, 0.040)], "section 2: length"),
            (vec![straight(0.2, -0.040)], "section 1: diameter"),
            (vec![good, bend(0.019, 45.0)], "section 2: bend radius"),
            (vec![good, bend(0.1, -10.0)], "section 2: angle_deg"),
            (vec![bend(0.1, 0.0)], "no length"),
            (Vec::new(), "no length"),
        ] {
            let why = PipeSection::from_sections(sections, 700.0).unwrap_err();
            assert!(why.contains(word), "{why}");
        }
        assert!(PipeSection::from_sections(vec![good, bend(0.020, 45.0)], 700.0).is_ok());
    }

    #[test]
    fn a_run_between_silencers_builds_and_passes_gas() {
        let bend = Section::Bend {
            diameter: 0.05,
            radius: 0.1,
            angle_deg: 45.0,
            plane_deg: None,
        };
        let mut exhaust = twin_bank();
        exhaust.silencers = vec![Silencer::Pipe(pipe(vec![
            straight(0.3, 0.05),
            bend,
            straight(0.3, 0.05),
        ]))];
        check_balance(&exhaust, &BANKS, false);
    }
}
