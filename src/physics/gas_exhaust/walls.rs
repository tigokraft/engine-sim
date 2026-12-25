//! Where the exhaust has a wall with gas behind it, and the solved pressure
//! there.
//!
//! [`layout`](super::layout) notes every duct that has a shell of its own,
//! and each is a [`ShellRun`] of the built exhaust. [`groups`] puts them together into a few
//! [`WallGroup`]s along each bank, each heard from one place through one wall,
//! and [`WallTaps`] takes the pressure at each group's middle at the output
//! rate, band-limited and late as the mouth flows are.
//!
//! The tubes inside a shared muffler's shell have no wall of their own: the
//! shell is the chamber's. Behind packing the pressure at the shell is that of
//! the outer ring, not the bore's.

use std::collections::VecDeque;

use crate::materials::Wall;
use crate::physics::gas_junction::GasNetwork;
use crate::physics::gas_outlet::OutletResampler;

/// What a shell is round.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    /// The primaries, side by side.
    Header,
    /// The collector's taper, and a turbine's throat.
    Collector,
    /// Plain pipe: secondaries, silencer pipes and the crossover.
    Pipe,
    /// The catalysts' cans and cones.
    Catalyst,
    /// The silencer at this place of the list.
    Silencer(usize),
    Tail,
}

/// One duct and the shell round it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShellRun {
    pub duct: usize,
    pub part: Part,
    /// Which bank's line, or which tailpipe after a shared muffler.
    pub branch: usize,
    pub wall: Wall,
    /// Inside the shell, packing and all [m].
    pub diameter: f64,
    /// [m].
    pub length: f64,
    /// Of its start, along the exhaust from the port [m].
    pub from: f64,
}

/// A place the pressure is taken and how strongly it radiates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tap {
    pub duct: usize,
    pub cell: usize,
    /// Pressure at one metre of the group's source for each pascal just
    /// outside the wall, `sqrt(D L) / 2` of the outside diameter and length it
    /// stands for, which radiates the power of that surface [-].
    pub weight: f64,
}

/// A stretch of exhaust heard as one source.
#[derive(Debug, Clone, PartialEq)]
pub struct WallGroup {
    pub part: Part,
    pub branch: usize,
    pub wall: Wall,
    /// Bore of its shell, the mean along it [m].
    pub diameter: f64,
    /// Of pipe, side by side counted each [m].
    pub length: f64,
    /// Area of its outside [m^2].
    pub area: f64,
    /// Where its middle is from the port, as a share of the way to the far
    /// end of the exhaust, `0..=1`.
    pub along: f64,
    pub taps: Vec<Tap>,
}

/// The groups of `runs`, in the order the exhaust was built in.
pub fn groups(runs: &[ShellRun], network: &GasNetwork) -> Vec<WallGroup> {
    let end = runs
        .iter()
        .map(|run| run.from + run.length)
        .fold(f64::MIN_POSITIVE, f64::max);
    let mut members: Vec<Vec<ShellRun>> = Vec::new();
    for &run in runs {
        let alike = |group: &&mut Vec<ShellRun>| {
            let first = group[0];
            first.part == run.part && first.branch == run.branch && first.wall == run.wall
        };
        match members.iter_mut().find(alike) {
            Some(group) => group.push(run),
            None => members.push(vec![run]),
        }
    }
    members
        .into_iter()
        .map(|runs| {
            let first = runs[0];
            let outside = |run: &ShellRun| run.diameter + 2.0 * run.wall.thickness;
            let length: f64 = runs.iter().map(|run| run.length).sum();
            let area: f64 = runs
                .iter()
                .map(|run| std::f64::consts::PI * outside(run) * run.length)
                .sum();
            let weight = |area: f64| 0.5 * (area / std::f64::consts::PI).sqrt();
            let middle = |run: &ShellRun| run.from + 0.5 * run.length;
            let along = runs.iter().map(|r| middle(r) * r.length).sum::<f64>() / length / end;
            let tap = |run: &ShellRun, at: f64, weight: f64| {
                let cells = network.duct(run.duct).cells();
                let cell = ((at / run.length * cells as f64) as usize).min(cells - 1);
                Tap {
                    duct: run.duct,
                    cell,
                    weight,
                }
            };
            // Primaries are pipes side by side, each with its own pressure;
            // anything else is one run, heard at its middle.
            let taps = if first.part == Part::Header {
                runs.iter()
                    .map(|run| {
                        let surface = std::f64::consts::PI * outside(run) * run.length;
                        tap(run, 0.5 * run.length, weight(surface))
                    })
                    .collect()
            } else {
                let mut left = 0.5 * length;
                let mut middle = &runs[0];
                for run in &runs {
                    middle = run;
                    if left <= run.length {
                        break;
                    }
                    left -= run.length;
                }
                vec![tap(middle, left.min(middle.length), weight(area))]
            };
            WallGroup {
                part: first.part,
                branch: first.branch,
                wall: first.wall,
                diameter: runs.iter().map(|r| r.diameter * r.length).sum::<f64>() / length,
                length,
                area,
                along,
                taps,
            }
        })
        .collect()
}

/// The solved pressure at every tap of some groups, resampled to the output
/// rate.
#[derive(Debug, Clone)]
pub struct WallTaps {
    taps: Vec<Tap>,
    outlets: Vec<OutletResampler>,
    queues: Vec<VecDeque<f64>>,
    /// Each at the end of the last step, and at the last output sample [Pa
    /// above ambient].
    last: Vec<f64>,
    sample: Vec<f64>,
}

impl WallTaps {
    /// The taps of `groups`, in order, all at ambient.
    pub fn new(groups: &[WallGroup], sample_rate: f64) -> Self {
        let taps: Vec<Tap> = groups.iter().flat_map(|g| g.taps.clone()).collect();
        let count = taps.len();
        Self {
            taps,
            outlets: vec![OutletResampler::new(sample_rate); count],
            queues: (0..count).map(|_| VecDeque::with_capacity(64)).collect(),
            last: vec![0.0; count],
            sample: vec![0.0; count],
        }
    }

    /// Takes a step of `h` seconds that left `network` as it now is.
    pub fn push(&mut self, network: &GasNetwork, ambient: f64, h: f64) {
        for (i, tap) in self.taps.iter().enumerate() {
            let pressure = network.wall_pressure(tap.duct, tap.cell) - ambient;
            let mean = 0.5 * (self.last[i] + pressure);
            self.last[i] = pressure;
            let queue = &mut self.queues[i];
            self.outlets[i].push(h, mean, |x| queue.push_back(x));
        }
    }

    pub fn waiting(&self) -> bool {
        self.queues.iter().any(VecDeque::is_empty)
    }

    /// Takes the next output sample.
    pub fn pop(&mut self) {
        for (out, queue) in self.sample.iter_mut().zip(&mut self.queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
    }

    /// The last output sample: each tap's pressure above ambient [Pa].
    pub fn pressures(&self) -> &[f64] {
        &self.sample
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bench::EnginePreset;
    use crate::environment::Environment;
    use crate::physics::gas_engine::GasEngine;
    use crate::physics::gas_exhaust::GasExhaust;
    use crate::physics::pipework::build::Grid;
    use std::fs;
    use std::path::Path;

    const GRID: Grid = Grid {
        cell_length: 0.05,
        cfl: 0.8,
    };

    fn s65_text() -> String {
        fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("engines/bmw_s65.toml"))
            .unwrap()
    }

    fn engine(text: &str) -> GasEngine {
        let preset = EnginePreset::from_toml(text).unwrap();
        let block = preset.block(Environment::default());
        GasEngine::new(&block, 48_000.0, GRID).unwrap()
    }

    #[test]
    fn the_s65_has_its_walls_along_both_banks() {
        let engine = engine(&s65_text());
        let groups = engine.wall_groups();
        for g in groups {
            println!(
                "{:?} bank {}: D {:.0} mm, t {:.1} mm, {:.2} m, {:.3} m^2, along {:.2}",
                g.part,
                g.branch,
                g.diameter * 1e3,
                g.wall.thickness * 1e3,
                g.length,
                g.area,
                g.along
            );
        }
        assert!((8..=16).contains(&groups.len()), "{}", groups.len());
        for branch in 0..2 {
            let line: Vec<_> = groups.iter().filter(|g| g.branch == branch).collect();
            assert_eq!(line[0].part, Part::Header);
            assert_eq!(line[0].taps.len(), 4);
            assert!((line[0].wall.thickness - 0.0012).abs() < 1e-12);
            assert_eq!(line.last().unwrap().part, Part::Tail);
            assert!(line.windows(2).all(|w| w[0].along < w[1].along));
        }
        // The rear silencer's shell is outside its 74 mm of packing.
        assert!(groups.iter().any(|g| (g.diameter - 0.211).abs() < 1e-6));
    }

    /// A made-up light metal from a file of its own is what the solver's walls
    /// are made of.
    #[test]
    fn a_metal_from_a_test_file_reaches_the_solver() {
        let path = std::env::temp_dir().join(format!("light_{}.toml", std::process::id()));
        fs::write(
            &path,
            "density = 2700.0\nyoungs_modulus = 70.0e9\npoisson_ratio = 0.33\n",
        )
        .unwrap();
        let text = s65_text().replace("stainless_1.4301", path.to_str().unwrap());
        let engine = engine(&text);
        fs::remove_file(&path).unwrap();
        for group in engine.wall_groups() {
            assert_eq!(group.wall.metal.density, 2700.0, "{:?}", group.part);
        }
    }

    /// Running at speed, every tap moves, and behind packing the shell's
    /// pressure is its own and not the bore's.
    #[test]
    fn the_taps_follow_the_gas_and_the_packing_shields_the_shell() {
        let preset = EnginePreset::from_toml(&s65_text()).unwrap();
        let mut block = preset.block(Environment::default());
        block.throttle = 1.0;
        for _ in 0..2_000 {
            block.update(1.0 / 1_000.0, 5_000.0);
        }
        let mut exhaust = GasExhaust::new(&block, 48_000.0, GRID, false);
        exhaust.set_cycle_hz(5_000.0 / 120.0);
        let mut flow = vec![0.0; exhaust.mouths()];
        let count = exhaust.wall_pressures().len();
        let (mut low, mut high) = (vec![f64::MAX; count], vec![f64::MIN; count]);
        for n in 0..9_600 {
            exhaust.next_sample(&mut flow).unwrap();
            if n >= 4_800 {
                for (i, &p) in exhaust.wall_pressures().iter().enumerate() {
                    low[i] = low[i].min(p);
                    high[i] = high[i].max(p);
                }
            }
        }
        for i in 0..count {
            let swing = high[i] - low[i];
            assert!(swing > 10.0 && swing.is_finite(), "tap {i}: {swing} Pa");
        }
        let rear = exhaust
            .wall_groups()
            .iter()
            .find(|g| (g.diameter - 0.211).abs() < 1e-6)
            .unwrap()
            .taps[0];
        let network = &exhaust.ducts.network;
        let bore = network.duct(rear.duct).cell(rear.cell).pressure;
        assert_ne!(network.wall_pressure(rear.duct, rear.cell), bore);
    }
}
