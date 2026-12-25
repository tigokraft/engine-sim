//! Guards the move of both builders to the shared pipework builder, and is
//! deleted when that is finished. A case is one line of hashes: the built
//! network, the same after 600 steps, and the tables. The tests hold one hash
//! per group of lines, taken from the old builders; a failing one prints every
//! line, to compare with a print from before. The values are those of x86_64
//! Linux and of this compiler's `DefaultHasher`.

use std::hash::{Hash, Hasher};

use super::build::{build, Ambient, ExhaustDucts, Grid};
use crate::environment::Environment;
use crate::materials::Wall;
use crate::physics::engine_block::{EngineBlock, FiringOrder};
use crate::physics::gas_duct::Gas;
use crate::physics::gas_intake::build::IntakeDucts;
use crate::physics::gas_valve::ValveCylinder;
use crate::physics::plumbing::*;

pub(crate) struct ExhaustCase<'a> {
    pub group: &'a str,
    pub name: &'a str,
    pub exhaust: &'a ExhaustSystem,
    pub banks: &'a [usize],
    /// Each cylinder's place in the firing order, from 0.
    #[allow(dead_code)]
    pub positions: &'a [usize],
    pub gas: Gas,
    pub ambient: Ambient,
    pub grid: Grid,
    pub open: bool,
}

pub(crate) struct IntakeCase<'a> {
    pub group: &'a str,
    pub name: &'a str,
    pub intake: &'a IntakeSystem,
    pub firing: &'a FiringOrder,
    pub spacing: f64,
    pub gas: Gas,
    pub ambient: Ambient,
    pub grid: Grid,
    pub forced: bool,
}

fn hash(s: &str) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    s.hash(&mut h);
    h.finish()
}

pub(crate) fn exhaust_line(name: &str, open: bool, mut d: ExhaustDucts) -> String {
    let built = format!("{d:?}");
    let meta: Vec<_> = d
        .ducts
        .iter()
        .map(|i| (i.station, i.share.to_bits(), i.diameter.to_bits()))
        .collect();
    let shells: Vec<_> = d
        .shells
        .iter()
        .map(|s| (s.duct, s.part, s.branch, s.from.to_bits()))
        .collect();
    let n = d.valves.len();
    for step in 0..600 {
        let hot = (step / 100) % n;
        for (c, &v) in d.valves.iter().enumerate() {
            d.network.set_cylinder(
                v,
                ValveCylinder {
                    pressure: 4.0e5,
                    temperature: 1100.0,
                    burned_fraction: 1.0,
                },
            );
            d.network
                .set_valve_area(v, if c == hot { 3.0e-4 } else { 0.0 });
        }
        d.network.advance(1.0e-3).unwrap();
    }
    let ran = format!("{d:?}");
    format!(
        "FP {name} open={open} ducts={} mouths={} built={:016x} ran={:016x} meta={:016x} shells={:016x}",
        d.ducts.len(),
        d.tailpipes.len(),
        hash(&built),
        hash(&ran),
        hash(&format!("{meta:?}")),
        hash(&format!("{shells:?}"))
    )
}

pub(crate) fn intake_line(name: &str, forced: bool, mut d: IntakeDucts) -> String {
    let built = format!("{d:?}");
    let meta: Vec<_> = d
        .ducts
        .iter()
        .map(|i| {
            (
                i.share.to_bits(),
                i.diameter.to_bits(),
                i.wall_temperature.to_bits(),
            )
        })
        .collect();
    let n = d.valves.len();
    d.set_throttle(8.0e-4);
    for step in 0..600 {
        let hot = (step / 100) % n;
        for (c, &v) in d.valves.iter().enumerate() {
            d.network.set_cylinder(
                v,
                ValveCylinder {
                    pressure: 4.0e4,
                    temperature: 320.0,
                    burned_fraction: 0.0,
                },
            );
            d.network
                .set_valve_area(v, if c == hot { 3.0e-4 } else { 0.0 });
        }
        d.network.advance(1.0e-3).unwrap();
    }
    let ran = format!("{d:?}");
    format!(
        "FP {name} forced={forced} ducts={} mouths={} built={:016x} ran={:016x} meta={:016x}",
        d.ducts.len(),
        d.mouths.len(),
        hash(&built),
        hash(&ran),
        hash(&format!("{meta:?}"))
    )
}

/// Every engine file, by name.
fn engines() -> Vec<(String, EngineBlock)> {
    let mut paths: Vec<_> = std::fs::read_dir("engines")
        .unwrap()
        .map(|e| e.unwrap().path())
        .collect();
    paths.sort();
    paths
        .into_iter()
        .map(|path| {
            let text = std::fs::read_to_string(&path).unwrap();
            let preset = crate::bench::EnginePreset::from_toml(&text).unwrap();
            let name = path.file_stem().unwrap().to_string_lossy().into_owned();
            (name, preset.block(Environment::default()))
        })
        .collect()
}

fn ambient_of(block: &EngineBlock) -> Ambient {
    Ambient {
        pressure: block.environment.pressure,
        temperature: block.environment.temperature,
    }
}

const SYNTHETIC_AMBIENT: Ambient = Ambient {
    pressure: 101_325.0,
    temperature: 300.0,
};

const SYNTHETIC_GRID: Grid = Grid {
    cell_length: 0.04,
    cfl: 0.8,
};

pub(crate) fn exhaust_cases(mut case: impl FnMut(ExhaustCase)) {
    for (engine, block) in engines() {
        let count = block.firing.bank_count().max(1);
        let banks: Vec<usize> = block
            .firing
            .cylinders
            .iter()
            .map(|c| c.bank as usize % count)
            .collect();
        let positions: Vec<usize> = (1..=banks.len())
            .map(|number| {
                let at = |&n: &u8| usize::from(n) == number;
                block.firing.sequence.iter().position(at).unwrap()
            })
            .collect();
        for open in [false, true] {
            case(ExhaustCase {
                group: &engine,
                name: &format!("{engine} {banks:?}"),
                exhaust: &block.exhaust,
                banks: &banks,
                positions: &positions,
                gas: Gas::from(block.model.gas.mixture),
                ambient: ambient_of(&block),
                grid: Grid::default(),
                open,
            });
        }
    }
    synthetic_exhausts(case);
}

fn synthetic_exhausts(mut case: impl FnMut(ExhaustCase)) {
    let gas = Gas::from(crate::physics::gas_duct::Ideal {
        gamma: 1.33,
        gas_constant: 287.0,
    });
    let muffler = |outlets| {
        Silencer::SharedMuffler(Muffler {
            volume: 0.02,
            length: 0.5,
            inlet: MufflerTube {
                length: 0.3,
                diameter: 0.05,
                packing_thickness: 0.02,
            },
            outlets,
            outlet: MufflerTube {
                length: 0.25,
                diameter: 0.045,
                packing_thickness: 0.0,
            },
        })
    };
    let turbine = Some(TurbineGeometry {
        housing_ar: 0.8,
        blade_count: 11,
        scrolls: TurbineScrolls::Twin,
    });
    let cat = Silencer::Catalyst {
        length: 0.1,
        area: 8.0e-3,
        cells_per_square_inch: 300.0,
        open_area_ratio: 0.8,
    };
    let all = vec![
        Silencer::QuarterWaveStub {
            length: 0.5,
            area: 2.0e-3,
        },
        Silencer::Straight,
        cat,
        Silencer::Pipe(PipeSection::from_diameter(0.3, 0.05, 700.0)),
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
    ];
    let cross = |after: usize, position: f64| {
        [
            Crossover::None,
            Crossover::HPipe {
                position,
                area: 1.5e-3,
                after_silencers: after,
            },
            Crossover::XPipe {
                position,
                window_area: None,
                after_silencers: after,
            },
            Crossover::XPipe {
                position,
                window_area: Some(1.0e-3),
                after_silencers: after,
            },
            Crossover::Balance180,
        ]
    };
    let banksets: [&[usize]; 9] = [
        &[0],
        &[0, 0, 0, 0],
        &[0, 1],
        &[0, 1, 0, 1, 0, 1],
        &[0, 0, 0, 1],
        &[0, 1, 2, 0, 1, 2],
        &[0, 1, 2, 3],
        &[0, 0, 2, 2],
        &[1, 1],
    ];
    for banks in banksets {
        for variant in 0..8 {
            let group = format!("synthetic v{variant}");
            let positions: Vec<usize> = (0..banks.len()).collect();
            let mut e = ExhaustSystem::default_for_cylinders(banks.len(), 2);
            e.cutout_fitted = true;
            e.shells.collector = Some(Wall::standard());
            e.shells.silencers = vec![None, None, Some(Wall::standard())];
            match variant {
                0 => {}
                1 => e.primaries.clear(),
                2 => {
                    e.turbine = turbine;
                    e.secondary = vec![PipeSection::from_diameter(0.4, 0.055, 700.0)];
                }
                3 => e.silencers = all.clone(),
                4 => {
                    e.silencers = all.clone();
                    e.silencers.insert(2, muffler(1));
                }
                5 => {
                    e.silencers = vec![
                        muffler(2),
                        Silencer::QuarterWaveStub {
                            length: 0.5,
                            area: 2.0e-3,
                        },
                    ]
                }
                6 => {
                    e.silencers = vec![muffler(3)];
                    e.tailpipe_flanged = true;
                    e.primaries = vec![
                        PipeSection::from_diameter(0.45, 0.04, 900.0),
                        PipeSection::from_diameter(0.6, 0.036, 800.0),
                        PipeSection::from_diameter(0.5, 0.044, 850.0),
                    ];
                }
                _ => {
                    e.silencers = vec![];
                    e.collector.taper_length = 0.0;
                }
            }
            let afters: &[usize] = if variant == 3 || variant == 4 {
                &[0, 1, 3, 9]
            } else {
                &[0]
            };
            for &after in afters {
                for position in [0.0, 0.6] {
                    for (x, c) in cross(after, position).into_iter().enumerate() {
                        e.crossover = c;
                        let name =
                            format!("syn {banks:?} v{variant} x{x} after{after} pos{position}");
                        let cutouts: &[bool] = if variant == 3 && x == 1 {
                            &[false, true]
                        } else {
                            &[false]
                        };
                        for &open in cutouts {
                            case(ExhaustCase {
                                group: &group,
                                name: &name,
                                exhaust: &e,
                                banks,
                                positions: &positions,
                                gas,
                                ambient: SYNTHETIC_AMBIENT,
                                grid: SYNTHETIC_GRID,
                                open,
                            });
                        }
                    }
                }
            }
        }
    }
}

pub(crate) fn intake_cases(mut case: impl FnMut(IntakeCase)) {
    for (engine, block) in engines() {
        let gas = Gas::from(block.model.gas.mixture);
        let ambient = ambient_of(&block);
        let forced = !block.forced_induction.is_empty();
        case(IntakeCase {
            group: &engine,
            name: &engine,
            intake: &block.intake_system,
            firing: &block.firing,
            spacing: block.bore_spacing,
            gas,
            ambient,
            grid: Grid::default(),
            forced,
        });
        let s = |l, d, t| Some(PipeSection::from_diameter(l, d, t));
        let throttles = [
            ThrottleLayout::Single { bore: 0.06 },
            ThrottleLayout::IndividualBodies { bore: 0.045 },
        ];
        for (t, throttle) in throttles.into_iter().enumerate() {
            for mask in 0..16 {
                for (j, spacing) in [0.03, 0.1, 0.2].into_iter().enumerate() {
                    let mut i = block.intake_system.clone();
                    i.throttle = throttle;
                    i.airbox = if mask & 1 != 0 {
                        s(if j == 1 { 0.6 } else { 0.25 }, 0.12, 305.0)
                    } else {
                        None
                    };
                    i.snorkel = if mask & 2 != 0 {
                        s(0.35, 0.065, 300.0)
                    } else {
                        None
                    };
                    (i.filter_box, i.tube) = if mask & 4 != 0 {
                        (s(0.2, 0.15, 301.0), s(0.3, 0.07, 302.0))
                    } else {
                        (None, None)
                    };
                    i.trumpet_flanged = mask & 8 != 0;
                    if j == 2 {
                        i.runners.clear();
                    }
                    for forced in [false, true] {
                        case(IntakeCase {
                            group: &format!("synthetic t{t} s{j}"),
                            name: &format!("{engine} t{t} m{mask} s{j}"),
                            intake: &i,
                            firing: &block.firing,
                            spacing,
                            gas,
                            ambient,
                            grid: SYNTHETIC_GRID,
                            forced,
                        });
                    }
                }
            }
        }
    }
}

/// Each group's name, number of cases and hash, in order of first case.
fn groups(lines: &[(String, String)]) -> Vec<(&str, usize, u64)> {
    let mut groups: Vec<(&str, usize, String)> = Vec::new();
    for (group, line) in lines {
        println!("{line}");
        let at = groups.iter().position(|g| g.0 == group).unwrap_or_else(|| {
            groups.push((group, 0, String::new()));
            groups.len() - 1
        });
        groups[at].1 += 1;
        groups[at].2 += line;
    }
    groups
        .into_iter()
        .map(|(group, count, text)| (group, count, hash(&text)))
        .collect()
}

#[test]
fn exhaust_fingerprints() {
    let mut lines = Vec::new();
    exhaust_cases(|c| {
        let ducts = build(c.exhaust, c.banks, c.gas, c.ambient, c.grid, c.open);
        lines.push((c.group.to_string(), exhaust_line(c.name, c.open, ducts)));
    });
    assert_eq!(groups(&lines), EXHAUST);
}

#[test]
fn intake_fingerprints() {
    let mut lines = Vec::new();
    intake_cases(|c| {
        let ducts = crate::physics::gas_intake::build::build(
            c.intake, c.firing, c.spacing, c.gas, c.ambient, c.grid, c.forced,
        );
        lines.push((c.group.to_string(), intake_line(c.name, c.forced, ducts)));
    });
    assert_eq!(groups(&lines), INTAKE);
}

#[rustfmt::skip]
const EXHAUST: &[(&str, usize, u64)] = &[
    ("2_rotor_wankel", 2, 7939345783003502992),
    ("amg_gt3", 2, 4468648463337361704),
    ("big_cam_chopping_v8", 2, 10488060136968729657),
    ("big_single", 2, 14812807425488545710),
    ("bmw_s65", 2, 17849547878074075988),
    ("cross_plane_v8", 2, 1464815427548869076),
    ("ferrari_458_gt3", 2, 13822013710797599924),
    ("flat_plane_v8", 2, 756615694323357349),
    ("gt3_cup_992", 2, 2695626750530805417),
    ("gt3_cup_997", 2, 3323434170432993615),
    ("inline_4", 2, 2799844059726929969),
    ("r8_lms_gt3", 2, 8970223917344373683),
    ("turbo_inline_4", 2, 16340413195710369387),
    ("turbo_inline_6", 2, 1385795339133635036),
    ("turbodiesel_i4", 2, 3581544066072686366),
    ("twin_turbo_v8", 2, 8870078293109210981),
    ("v10", 2, 4998220359917202119),
    ("v12", 2, 3872702547492588409),
    ("synthetic v0", 90, 13858525447950353820),
    ("synthetic v1", 90, 7563394422487695942),
    ("synthetic v2", 90, 6641867326473329125),
    ("synthetic v3", 432, 10471649525466522335),
    ("synthetic v4", 360, 4634323603653974732),
    ("synthetic v5", 90, 6363040133817360749),
    ("synthetic v6", 90, 14978753732353323271),
    ("synthetic v7", 90, 6830704916911525764),
];

#[rustfmt::skip]
const INTAKE: &[(&str, usize, u64)] = &[
    ("2_rotor_wankel", 1, 225041851131162740),
    ("synthetic t0 s0", 576, 9561532312522098168),
    ("synthetic t0 s1", 576, 5905053534258743603),
    ("synthetic t0 s2", 576, 4475884094415000340),
    ("synthetic t1 s0", 576, 18138739008508417764),
    ("synthetic t1 s1", 576, 7724775061603115379),
    ("synthetic t1 s2", 576, 6350136624462304958),
    ("amg_gt3", 1, 12373909983828070583),
    ("big_cam_chopping_v8", 1, 2786995742520376841),
    ("big_single", 1, 10336687765267378234),
    ("bmw_s65", 1, 11851854980401334510),
    ("cross_plane_v8", 1, 6557711434307289901),
    ("ferrari_458_gt3", 1, 8916004640082988597),
    ("flat_plane_v8", 1, 1775121934165988818),
    ("gt3_cup_992", 1, 2365923245786896984),
    ("gt3_cup_997", 1, 14946612954504175587),
    ("inline_4", 1, 7818714872094662911),
    ("r8_lms_gt3", 1, 5420884290028027299),
    ("turbo_inline_4", 1, 3834618559121042336),
    ("turbo_inline_6", 1, 15636906010558669887),
    ("turbodiesel_i4", 1, 13765875252316481020),
    ("twin_turbo_v8", 1, 10496839620798610684),
    ("v10", 1, 12135289452746671826),
    ("v12", 1, 1155826307060801954),
];
