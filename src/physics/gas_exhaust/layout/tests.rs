//! Part, pipe and join order, and the old habits listed in `layout.rs` (stale
//! `from`, channel width from the unclamped ratio, `Silencer::Pipe` filled at
//! `cool`), are fixed only for the move and may change once the comparison is
//! deleted.
//!
//! Wrong bodies these must catch:
//!
//! - A valve numbered by cylinder number, not firing-order place:
//!   `collectors_and_valves`.
//! - `from` taken from where the chain has really got to, or a tee's lead pipe
//!   made before the stub: `stubs_take_a_stale_start`.
//! - A collector chamber for a single primary: `a_single_primary_is_a_plain_join`.
//! - A shell's silencer number counted without `Straight`:
//!   `stubs_take_a_stale_start`.
//! - The channel width from the clamped open ratio: `catalyst`.
//! - A plain silencer pipe filled at its own temperature:
//!   `packed_and_plain_silencer_pipes`.
//! - `ducts` handing out valves in the order the network has them:
//!   `ducts_go_by_the_table`.
//! - The outlet tubes' packing left off their pipes or their envelope:
//!   `shared_muffler`.
//! - A cone length without the absolute value: `catalyst`.
//! - Silencers dropped because a cut-out is fitted, though closed: `cutout`.

use std::f64::consts::PI;

use super::{ducts, layout, Row};
use crate::materials::Wall;
use crate::physics::gas_duct::{End, Gas, Ideal};
use crate::physics::gas_elements::channel_diameter;
use crate::physics::gas_exhaust::build::{self, Ambient, Grid, Station};
use crate::physics::gas_exhaust::fingerprint::{exhaust_cases, exhaust_line};
use crate::physics::gas_exhaust::walls::Part;
use crate::physics::pipework::{build::build, Fill, Kind, Layout, Mouth, Pipe, Profile, Side};
use crate::physics::plumbing::*;

const GRID: Grid = Grid {
    cell_length: 0.04,
    cfl: 0.8,
};
const OUTLET: f64 = 3.0e-3;
/// The tailpipe's wall temperature [K].
const COOL: f64 = 500.0;
/// The first primary's [K].
const WARM: f64 = 900.0;

fn bore(area: f64) -> f64 {
    2.0 * (area / PI).sqrt()
}

#[track_caller]
fn close(found: f64, expected: f64) {
    assert!(
        (found - expected).abs() <= 1e-12 * expected.abs().max(1.0),
        "{found} is not {expected}"
    );
}

fn wall(thickness: f64) -> Wall {
    Wall {
        thickness,
        ..Wall::standard()
    }
}

/// Two primaries that differ, taken in turn; no crossover, no silencer.
fn system(silencers: Vec<Silencer>) -> ExhaustSystem {
    let mut e = ExhaustSystem::default_for_cylinders(4, 2);
    e.primaries = vec![
        PipeSection {
            wall: Some(wall(0.0011)),
            ..PipeSection::new(0.40, 1.0e-3, WARM)
        },
        PipeSection::new(0.50, 1.2e-3, 800.0),
    ];
    e.collector = Collector::new(2, OUTLET, 0.10);
    e.crossover = Crossover::None;
    e.silencers = silencers;
    e.tailpipe = PipeSection {
        wall: Some(wall(0.0012)),
        ..PipeSection::new(1.0, 2.5e-3, COOL)
    };
    e.shells.collector = Some(wall(0.0013));
    e.shells.silencers = vec![Some(wall(0.0021)), Some(wall(0.0022)), None];
    e
}

/// A duct's end: the pipe's place among the pipes, and `a` or `b`.
type Spot = (usize, char);

fn a(n: usize) -> Spot {
    (n, 'a')
}

fn b(n: usize) -> Spot {
    (n, 'b')
}

/// A layout by duct numbers.
struct View {
    pipes: Vec<(Pipe, Row)>,
    chambers: Vec<(f64, Vec<Spot>)>,
    /// Pipe to pipe, as written.
    joins: Vec<[Spot; 2]>,
    valves: Vec<(Spot, usize, Side, usize, f64)>,
    mouths: Vec<(Spot, Mouth)>,
    closed: Vec<Spot>,
    positions: Vec<usize>,
}

fn view(e: &ExhaustSystem, banks: &[usize], positions: &[usize], open: bool) -> View {
    let (l, table) = layout(e, banks, positions, GRID, open);
    l.check(banks.len()).unwrap();
    assert_eq!(table.rows.len(), l.parts.len());
    let duct = |name: &str| {
        l.parts
            .iter()
            .filter(|p| matches!(p.kind, Kind::Pipe(_)))
            .position(|p| p.name == name)
    };
    let spot =
        |part: &str, port: &str| duct(part).map(|n| (n, if port == "a" { 'a' } else { 'b' }));
    // The pipe end joined to a port of a part that is no pipe.
    let on = |part: &str, port: &str| {
        let other = l.joins.iter().find_map(|[x, y]| {
            let is = |p: &crate::physics::pipework::Port| p.part == part && p.port == port;
            (is(x).then_some(y)).or(is(y).then_some(x))
        });
        let other = other.unwrap();
        spot(&other.part, &other.port).unwrap()
    };
    let mut v = View {
        pipes: Vec::new(),
        chambers: Vec::new(),
        joins: l
            .joins
            .iter()
            .filter_map(|[x, y]| Some([spot(&x.part, &x.port)?, spot(&y.part, &y.port)?]))
            .collect(),
        valves: Vec::new(),
        mouths: Vec::new(),
        closed: Vec::new(),
        positions: table.positions,
    };
    for (part, row) in l.parts.iter().zip(&table.rows) {
        let name = part.name.as_str();
        if !matches!(part.kind, Kind::Pipe(_)) {
            assert_eq!(*row, Row::default(), "{name} is no pipe");
        }
        match &part.kind {
            Kind::Pipe(pipe) => {
                if let Some(shell) = row.shell {
                    assert_eq!(pipe.wall.unwrap_or_else(Wall::standard), shell.wall);
                }
                v.pipes.push((*pipe, *row));
            }
            Kind::Chamber { volume, ports } => v.chambers.push((
                *volume,
                (1..=*ports).map(|i| on(name, &i.to_string())).collect(),
            )),
            Kind::Valve(x) => v
                .valves
                .push((on(name, "a"), x.cylinder, x.side, x.port, x.share)),
            Kind::Mouth(m) => v.mouths.push((on(name, "a"), *m)),
            Kind::Closed => v.closed.push(on(name, "a")),
            Kind::Restriction(_) | Kind::Supply(_) => panic!("{name} has no place in an exhaust"),
        }
    }
    v.closed.sort();
    v
}

/// A straight duct the old builder made from two areas.
fn taper(length: f64, area_a: f64, area_b: f64) -> Profile {
    Profile::Taper {
        length,
        area_a,
        area_b,
    }
}

fn flat(length: f64, area: f64) -> Profile {
    taper(length, area, area)
}

fn section(s: PipeSection) -> Profile {
    Profile::Section {
        length: s.length,
        area: s.area,
        shape: s.shape,
    }
}

impl View {
    /// Each pipe's profile and the temperature it is filled with and walled at.
    #[track_caller]
    fn pipes(&self, expected: &[(Profile, f64)]) {
        assert_eq!(self.pipes.len(), expected.len(), "number of pipes");
        for (n, ((pipe, _), (profile, t))) in self.pipes.iter().zip(expected).enumerate() {
            match (pipe.profile, *profile) {
                (
                    Profile::Taper {
                        length,
                        area_a,
                        area_b,
                    },
                    Profile::Taper {
                        length: l,
                        area_a: x,
                        area_b: y,
                    },
                ) => {
                    close(length, l);
                    close(area_a, x);
                    close(area_b, y);
                }
                (found, expected) => assert_eq!(found, expected, "pipe {n}"),
            }
            let fill = Fill {
                temperature: *t,
                burnt: 1.0,
            };
            assert_eq!(pipe.fill, fill, "pipe {n}");
            assert_eq!(pipe.wall_temperature, *t, "pipe {n}");
        }
    }

    #[track_caller]
    fn chambers(&self, expected: &[(f64, Vec<Spot>)]) {
        assert_eq!(self.chambers.len(), expected.len(), "number of chambers");
        for ((volume, ends), (v, e)) in self.chambers.iter().zip(expected) {
            close(*volume, *v);
            assert_eq!(ends, e);
        }
    }

    #[track_caller]
    fn stations(&self, expected: &[Option<Station>]) {
        let found: Vec<_> = self.pipes.iter().map(|(_, r)| r.station).collect();
        assert_eq!(found, expected);
    }

    #[track_caller]
    fn shares(&self, expected: &[f64]) {
        assert_eq!(self.pipes.len(), expected.len());
        for ((_, row), share) in self.pipes.iter().zip(expected) {
            close(row.share, *share);
        }
    }

    /// Each pipe's shell: part, branch, from.
    #[track_caller]
    fn shells(&self, expected: &[Option<(Part, usize, f64)>]) {
        assert_eq!(self.pipes.len(), expected.len());
        for (n, ((_, row), e)) in self.pipes.iter().zip(expected).enumerate() {
            let found = row.shell.map(|s| (s.part, s.branch, s.from));
            assert_eq!(found.map(|f| (f.0, f.1)), e.map(|e| (e.0, e.1)), "pipe {n}");
            if let (Some(f), Some(e)) = (found, e) {
                assert!(
                    (f.2 - e.2).abs() < 1e-12,
                    "pipe {n}: from {} not {}",
                    f.2,
                    e.2
                );
            }
        }
    }

    /// The shells that are not the duct's bore.
    #[track_caller]
    fn diameters(&self, expected: &[(usize, f64)]) {
        let found: Vec<_> = self
            .pipes
            .iter()
            .enumerate()
            .filter_map(|(n, (_, r))| Some((n, r.shell?.diameter?)))
            .collect();
        assert_eq!(found.len(), expected.len(), "{found:?}");
        for ((n, d), (m, e)) in found.into_iter().zip(expected) {
            assert_eq!(n, *m);
            close(d, *e);
        }
    }

    #[track_caller]
    fn walls(&self, expected: &[(usize, Wall)]) {
        for (n, wall) in expected {
            assert_eq!(self.pipes[*n].1.shell.unwrap().wall, *wall, "pipe {n}");
        }
    }

    #[track_caller]
    fn entries(&self, expected: &[(usize, End)]) {
        let found: Vec<_> = self
            .pipes
            .iter()
            .enumerate()
            .filter_map(|(n, (_, r))| Some((n, r.entry?)))
            .collect();
        assert_eq!(found, expected);
    }
}

const P0: Option<Station> = Some(Station::Primary(0));
const P1: Option<Station> = Some(Station::Primary(1));
const P2: Option<Station> = Some(Station::Primary(2));
const P3: Option<Station> = Some(Station::Primary(3));
const COL: Option<Station> = Some(Station::Collector);
const TAIL: Option<Station> = Some(Station::Tail);

fn mouth(flanged: bool) -> Mouth {
    Mouth {
        flanged,
        entry_loss: 0.0,
        radiates: true,
    }
}

// Temporary: it needs the old builder, and goes with it.
#[test]
fn every_case_builds_as_the_old_builder_does() {
    let mut cases = 0;
    let mut wrong = Vec::new();
    exhaust_cases(|c| {
        cases += 1;
        let old = build::build(c.exhaust, c.banks, c.gas, c.ambient, c.grid, c.open);
        let old = exhaust_line(c.name, c.open, old);
        let new = super::build(
            c.exhaust,
            c.banks,
            c.positions,
            c.gas,
            c.ambient,
            c.grid,
            c.open,
        );
        match new {
            Ok(new) => {
                let new = exhaust_line(c.name, c.open, new);
                if new != old {
                    wrong.push(format!("old {old}\nnew {new}"));
                }
            }
            Err(why) => wrong.push(format!("{}: {why}", c.name)),
        }
    });
    assert_eq!(cases, 1368);
    let first = &wrong[..wrong.len().min(5)];
    assert!(
        wrong.is_empty(),
        "{} differ:\n{}",
        wrong.len(),
        first.join("\n")
    );
}

// Valves by firing place, primaries taken in turn, collectors, mouths.
#[test]
fn collectors_and_valves() {
    let e = system(Vec::new());
    // Cylinder 2 fires third, cylinder 4 second.
    let v = view(&e, &[0, 1, 0, 1], &[0, 2, 3, 1], false);
    let [p, q] = [e.primaries[0], e.primaries[1]];
    // Bank 0 sums 2 x 1.0e-3, bank 1 sums 2 x 1.2e-3; each narrows to 3.0e-3.
    v.pipes(&[
        (section(p), 900.0),
        (section(q), 800.0),
        (section(p), 900.0),
        (section(q), 800.0),
        (taper(0.10, 2.0e-3, OUTLET), WARM),
        (taper(0.10, 2.4e-3, OUTLET), WARM),
        (section(e.tailpipe), COOL),
        (section(e.tailpipe), COOL),
    ]);
    let side = Side::Exhaust;
    assert_eq!(
        v.valves,
        [
            (a(0), 0, side, 0, 1.0),
            (a(1), 2, side, 0, 1.0),
            (a(2), 3, side, 0, 1.0),
            (a(3), 1, side, 0, 1.0),
        ]
    );
    assert_eq!(v.positions, [0, 2, 3, 1]);
    // Volume: summed area times the bore of one primary's share of it.
    v.chambers(&[
        (2.0e-3 * bore(1.0e-3), vec![b(0), b(2), a(4)]),
        (2.4e-3 * bore(1.2e-3), vec![b(1), b(3), a(5)]),
    ]);
    assert_eq!(v.joins, [[b(4), a(6)], [b(5), a(7)]]);
    assert_eq!(v.mouths, [(b(6), mouth(false)), (b(7), mouth(false))]);
    assert!(v.closed.is_empty());
    v.stations(&[P0, P1, P2, P3, COL, COL, TAIL, TAIL]);
    v.shares(&[0.5; 8]);
    let (header, collector, tail) = (Part::Header, Part::Collector, Part::Tail);
    // A collector starts at its longest primary; the tail 0.10 on.
    v.shells(&[
        Some((header, 0, 0.0)),
        Some((header, 1, 0.0)),
        Some((header, 0, 0.0)),
        Some((header, 1, 0.0)),
        Some((collector, 0, 0.40)),
        Some((collector, 1, 0.50)),
        Some((tail, 0, 0.50)),
        Some((tail, 1, 0.60)),
    ]);
    v.walls(&[
        (0, wall(0.0011)),
        (1, Wall::standard()),
        (4, wall(0.0013)),
        (6, wall(0.0012)),
    ]);
    v.diameters(&[]);
    v.entries(&[(6, End::Right), (7, End::Right)]);
}

// No primaries stated, a single primary, a short taper, an empty bank.
#[test]
fn a_single_primary_is_a_plain_join() {
    let mut e = system(Vec::new());
    e.primaries.clear();
    e.collector.taper_length = 0.0;
    e.tailpipe_flanged = true;
    e.shells.collector = None;
    // Bank 0 has no cylinder.
    let v = view(&e, &[1], &[0], false);
    let stock = PipeSection::from_diameter(0.45, 0.040, 850.0);
    v.pipes(&[
        (section(stock), 850.0),
        // From the outlet, one cell long, at the stock primary's temperature.
        (taper(0.04, OUTLET, OUTLET), 850.0),
        (section(e.tailpipe), COOL),
    ]);
    v.chambers(&[]);
    assert_eq!(v.joins, [[b(0), a(1)], [b(1), a(2)]]);
    assert_eq!(v.mouths, [(b(2), mouth(true))]);
    // Two banks are counted; one way out.
    v.shares(&[0.5, 0.5, 1.0]);
    v.shells(&[
        Some((Part::Header, 1, 0.0)),
        Some((Part::Collector, 1, 0.45)),
        Some((Part::Tail, 0, 0.49)),
    ]);
    v.walls(&[(1, Wall::standard())]);
}

// Stubs, Straight, the lead pipe before a second tee, stale starts.
#[test]
fn stubs_take_a_stale_start() {
    let stub = |length, area| Silencer::QuarterWaveStub { length, area };
    let e = system(vec![
        stub(0.5, 2.0e-3),
        Silencer::Straight,
        stub(0.3, 1.5e-3),
    ]);
    let v = view(&e, &[0, 0], &[1, 0], false);
    let lead = bore(OUTLET);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (section(e.primaries[1]), 800.0),
        (taper(0.10, 2.2e-3, OUTLET), WARM),
        (flat(0.5, 2.0e-3), COOL),
        // The second stub is made before the lead pipe its tee needs.
        (flat(0.3, 1.5e-3), COOL),
        (flat(lead, OUTLET), COOL),
        (section(e.tailpipe), COOL),
    ]);
    // Run in, branch, run on. A tee holds one bore of the run.
    let tee = OUTLET * lead;
    v.chambers(&[
        (2.2e-3 * bore(1.1e-3), vec![b(0), b(1), a(2)]),
        (tee, vec![b(2), a(3), a(5)]),
        (tee, vec![b(5), a(4), a(6)]),
    ]);
    assert!(v.joins.is_empty());
    assert_eq!(v.closed, [b(3), b(4)]);
    v.stations(&[P0, P1, COL, TAIL, TAIL, TAIL, TAIL]);
    // One bank: everything carries it all.
    v.shares(&[1.0; 7]);
    // The stubs start where the taper does, the last thing put in the chain.
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Header, 0, 0.0)),
        Some((Part::Collector, 0, 0.50)),
        Some((Part::Silencer(0), 0, 0.50)),
        Some((Part::Silencer(2), 0, 0.50)),
        Some((Part::Silencer(2), 0, 0.60)),
        Some((Part::Tail, 0, 0.60 + lead)),
    ]);
    v.walls(&[(3, wall(0.0021)), (4, Wall::standard())]);
    v.entries(&[(6, End::Right)]);
}

// Helmholtz neck and cavity; expansion chambers with their floors.
#[test]
fn resonators() {
    let expansion = |length, area_ratio, stages| Silencer::ExpansionChamber {
        length,
        area_ratio,
        stages,
    };
    let e = system(vec![
        Silencer::Helmholtz(MufflerGeometry {
            neck_area: 1.0e-3,
            chamber_volume: 8.0e-3,
            neck_length: 0.1,
            ..MufflerGeometry::default()
        }),
        // No stage and a narrowing: taken as one stage of the pipe's area.
        expansion(0.3, 0.5, 0),
        expansion(0.2, 4.0, 2),
    ]);
    let v = view(&e, &[0], &[0], false);
    let d = bore(OUTLET);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (taper(0.10, OUTLET, OUTLET), WARM),
        (flat(0.1, 1.0e-3), COOL),
        // Side cbrt(8.0e-3) = 0.2, area 8.0e-3 / 0.2 = 0.04.
        (flat(0.2, 0.04), COOL),
        (flat(0.3, OUTLET), COOL),
        (flat(d, OUTLET), COOL),
        (flat(0.2, 1.2e-2), COOL),
        (flat(d, OUTLET), COOL),
        (flat(0.2, 1.2e-2), COOL),
        (flat(d, OUTLET), COOL),
        (section(e.tailpipe), COOL),
    ]);
    v.chambers(&[(OUTLET * d, vec![b(1), a(2), a(4)])]);
    assert_eq!(
        v.joins,
        [
            [b(0), a(1)],
            [b(2), a(3)],
            [b(4), a(5)],
            [b(5), a(6)],
            [b(6), a(7)],
            [b(7), a(8)],
            [b(8), a(9)],
            [b(9), a(10)],
        ]
    );
    assert_eq!(v.closed, [b(3)]);
    let s = |i, from| Some((Part::Silencer(i), 0, from));
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Collector, 0, 0.40)),
        s(0, 0.40),
        s(0, 0.40),
        s(1, 0.50),
        s(1, 0.80),
        s(2, 0.80 + d),
        s(2, 1.00 + d),
        s(2, 1.00 + 2.0 * d),
        s(2, 1.20 + 2.0 * d),
        Some((Part::Tail, 0, 1.20 + 3.0 * d)),
    ]);
}

// Turbine and secondaries, packing, no packing, a plain bent pipe.
#[test]
fn packed_and_plain_silencer_pipes() {
    let bent = PipeSection {
        wall: Some(wall(0.0031)),
        ..PipeSection::from_sections(
            vec![
                Section::Straight {
                    length: 0.2,
                    diameter: 0.05,
                },
                Section::Bend {
                    diameter: 0.05,
                    radius: 0.1,
                    angle_deg: 90.0,
                    plane_deg: None,
                },
            ],
            700.0,
        )
        .unwrap()
    };
    let packed = |packing_thickness| Silencer::Absorptive {
        length: 0.4,
        area: 2.8e-3,
        packing_thickness,
        packing_absorption: 0.8,
    };
    let mut e = system(vec![packed(0.05), packed(0.0), Silencer::Pipe(bent)]);
    e.turbine = Some(TurbineGeometry {
        housing_ar: 0.7,
        blade_count: 11,
        scrolls: TurbineScrolls::Single,
    });
    let secondary = PipeSection {
        wall: Some(wall(0.0032)),
        ..PipeSection::new(0.3, 2.0e-3, 700.0)
    };
    e.secondary = vec![secondary];
    let v = view(&e, &[0], &[0], false);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (taper(0.10, OUTLET, OUTLET), WARM),
        // Two cells, at half the outlet for A/R 0.7.
        (flat(0.08, 0.5 * OUTLET), WARM),
        (section(secondary), 700.0),
        (flat(0.4, 2.8e-3), COOL),
        (flat(0.4, 2.8e-3), COOL),
        (section(bent), COOL),
        (section(e.tailpipe), COOL),
    ]);
    let packing: Vec<_> = v.pipes.iter().map(|(p, _)| p.packing_depth).collect();
    let mut expected = [None; 8];
    expected[4] = Some(0.05);
    assert_eq!(packing, expected);
    assert!(v.pipes.iter().all(|(p, _)| p.channel_diameter.is_none()));
    v.stations(&[P0, COL, COL, COL, TAIL, TAIL, TAIL, TAIL]);
    let after = 1.28 + bent.length;
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Collector, 0, 0.40)),
        Some((Part::Collector, 0, 0.50)),
        Some((Part::Pipe, 0, 0.58)),
        Some((Part::Silencer(0), 0, 0.88)),
        Some((Part::Silencer(1), 0, 1.28)),
        Some((Part::Pipe, 0, 1.68)),
        Some((Part::Tail, 0, after + 0.4)),
    ]);
    v.walls(&[
        (2, wall(0.0013)),
        (3, wall(0.0032)),
        (4, wall(0.0021)),
        (5, wall(0.0022)),
        (6, wall(0.0031)),
    ]);
    // The shell is outside the packing.
    v.diameters(&[(4, bore(2.8e-3) + 0.1)]);
}

// Cones, substrate, channels from the ratio as written.
#[test]
fn catalyst() {
    let cat = |area, open_area_ratio| Silencer::Catalyst {
        length: 0.1,
        area,
        cells_per_square_inch: 400.0,
        open_area_ratio,
    };
    let e = system(vec![cat(8.0e-3, 1.2), cat(OUTLET, 0.05), cat(1.0e-3, 0.7)]);
    let v = view(&e, &[0], &[0], false);
    // 15 degree cones: (0.100925 - 0.061804) / 0.536 = 0.07299 m.
    let cone = (bore(8.0e-3) - bore(OUTLET)) / (2.0 * 0.268);
    // A face narrower than the pipe: (0.061804 - 0.035682) / 0.536 = 0.04873 m.
    let narrowed = (bore(OUTLET) - bore(1.0e-3)) / (2.0 * 0.268);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (taper(0.10, OUTLET, OUTLET), WARM),
        (taper(cone, OUTLET, 8.0e-3), COOL),
        // The open area is clamped to the whole face.
        (flat(0.1, 8.0e-3), COOL),
        (taper(cone, 8.0e-3, OUTLET), COOL),
        // A face as wide as the pipe: one cell of cone.
        (taper(0.04, OUTLET, OUTLET), COOL),
        (flat(0.1, 0.1 * OUTLET), COOL),
        (taper(0.04, OUTLET, OUTLET), COOL),
        (taper(narrowed, OUTLET, 1.0e-3), COOL),
        (flat(0.1, 0.7 * 1.0e-3), COOL),
        (taper(narrowed, 1.0e-3, OUTLET), COOL),
        (section(e.tailpipe), COOL),
    ]);
    for (n, (pipe, _)) in v.pipes.iter().enumerate() {
        let ratio = match n {
            3 => Some(1.2),
            6 => Some(0.05),
            9 => Some(0.7),
            _ => None,
        };
        let expected = ratio.map(|r| channel_diameter(400.0, r));
        assert_eq!(pipe.channel_diameter, expected, "pipe {n}");
    }
    v.stations(&[
        P0, COL, TAIL, None, TAIL, TAIL, None, TAIL, TAIL, None, TAIL, TAIL,
    ]);
    v.shares(&[1.0; 12]);
    let c = |from| Some((Part::Catalyst, 0, from));
    let second = 0.60 + 2.0 * cone;
    let third = second + 0.18;
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Collector, 0, 0.40)),
        c(0.50),
        c(0.50 + cone),
        c(0.60 + cone),
        c(second),
        c(second + 0.04),
        c(second + 0.14),
        c(third),
        c(third + narrowed),
        c(third + narrowed + 0.1),
        Some((Part::Tail, 0, third + 2.0 * narrowed + 0.1)),
    ]);
    v.walls(&[(2, wall(0.0021)), (3, wall(0.0021)), (7, wall(0.0022))]);
    v.diameters(&[(3, bore(8.0e-3)), (6, bore(OUTLET)), (9, bore(1.0e-3))]);
}

fn one_each(crossover: Crossover) -> ExhaustSystem {
    let mut e = system(Vec::new());
    e.crossover = crossover;
    e
}

// Position pipes, H-pipe link and tees, all ahead of the turbine.
#[test]
fn h_pipe() {
    let mut e = one_each(Crossover::HPipe {
        position: 0.6,
        area: 1.5e-3,
        after_silencers: 0,
    });
    e.turbine = Some(TurbineGeometry {
        housing_ar: 0.7,
        blade_count: 11,
        scrolls: TurbineScrolls::Single,
    });
    let v = view(&e, &[0, 1], &[0, 1], false);
    let d = bore(OUTLET);
    let narrow = (taper(0.10, OUTLET, OUTLET), WARM);
    let run = (flat(0.6, OUTLET), WARM);
    let past = (flat(d, OUTLET), WARM);
    let turbine = (flat(0.08, 0.5 * OUTLET), WARM);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (section(e.primaries[1]), 800.0),
        narrow,
        narrow,
        run,
        run,
        (flat(0.25, 1.5e-3), WARM),
        past,
        past,
        turbine,
        turbine,
        (section(e.tailpipe), COOL),
        (section(e.tailpipe), COOL),
    ]);
    v.chambers(&[
        (OUTLET * d, vec![b(4), a(6), a(7)]),
        (OUTLET * d, vec![b(5), b(6), a(8)]),
    ]);
    assert_eq!(
        v.joins,
        [
            [b(0), a(2)],
            [b(1), a(3)],
            [b(2), a(4)],
            [b(3), a(5)],
            // Both banks' turbines before either tail.
            [b(7), a(9)],
            [b(8), a(10)],
            [b(9), a(11)],
            [b(10), a(12)],
        ]
    );
    v.stations(&[
        P0, P1, COL, COL, COL, COL, COL, COL, COL, COL, COL, TAIL, TAIL,
    ]);
    v.shares(&[0.5; 13]);
    let p = |branch, from| Some((Part::Pipe, branch, from));
    let t = |branch, from| Some((Part::Collector, branch, from));
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Header, 1, 0.0)),
        t(0, 0.40),
        t(1, 0.50),
        p(0, 0.50),
        p(1, 0.60),
        // The link keeps the start of the last pipe put in a chain.
        p(0, 0.60),
        p(0, 1.10),
        p(1, 1.20),
        t(0, 1.10 + d),
        t(1, 1.20 + d),
        Some((Part::Tail, 0, 1.18 + d)),
        Some((Part::Tail, 1, 1.28 + d)),
    ]);
    v.walls(&[(4, wall(0.0013)), (6, wall(0.0013)), (7, wall(0.0013))]);
}

// X-pipe behind a stub: cool, station Tail, link made before the lead pipes.
#[test]
fn x_pipe_behind_a_silencer() {
    let mut e = one_each(Crossover::XPipe {
        position: 0.0,
        window_area: None,
        // More than there are: behind all of them.
        after_silencers: 9,
    });
    e.silencers = vec![Silencer::QuarterWaveStub {
        length: 0.5,
        area: 2.0e-3,
    }];
    let v = view(&e, &[0, 1], &[0, 1], false);
    let d = bore(OUTLET);
    let narrow = (taper(0.10, OUTLET, OUTLET), WARM);
    let stub = (flat(0.5, 2.0e-3), COOL);
    let past = (flat(d, OUTLET), COOL);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (section(e.primaries[1]), 800.0),
        narrow,
        narrow,
        stub,
        stub,
        // 0.85 x 0.0618 = 0.0525 m is under two cells, 0.08 m.
        (flat(0.08, OUTLET), COOL),
        past,
        past,
        past,
        past,
        (section(e.tailpipe), COOL),
        (section(e.tailpipe), COOL),
    ]);
    v.chambers(&[
        (OUTLET * d, vec![b(2), a(4), a(7)]),
        (OUTLET * d, vec![b(7), a(6), a(8)]),
        (OUTLET * d, vec![b(3), a(5), a(9)]),
        (OUTLET * d, vec![b(9), b(6), a(10)]),
    ]);
    assert_eq!(v.closed, [b(4), b(5)]);
    v.stations(&[
        P0, P1, COL, COL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL,
    ]);
    let p = |branch, from| Some((Part::Pipe, branch, from));
    let s = |branch, from| Some((Part::Silencer(0), branch, from));
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Header, 1, 0.0)),
        Some((Part::Collector, 0, 0.40)),
        Some((Part::Collector, 1, 0.50)),
        // Both stubs and the link: the start of bank 1's taper.
        s(0, 0.50),
        s(1, 0.50),
        p(0, 0.50),
        p(0, 0.50),
        p(0, 0.50 + d),
        p(1, 0.60),
        p(1, 0.60 + d),
        Some((Part::Tail, 0, 0.50 + 2.0 * d)),
        Some((Part::Tail, 1, 0.60 + 2.0 * d)),
    ]);
}

// A window as wide as stated, long enough for its own inertia.
#[test]
fn x_pipe_window() {
    let e = one_each(Crossover::XPipe {
        position: 0.0,
        window_area: Some(1.0e-2),
        after_silencers: 0,
    });
    let v = view(&e, &[0, 1], &[0, 1], false);
    // 0.85 x bore(1.0e-2) = 0.0959 m.
    let (link, _) = v.pipes[4];
    assert_eq!(v.pipes.len(), 9);
    match link.profile {
        Profile::Taper {
            length,
            area_a,
            area_b,
        } => {
            close(length, 0.85 * bore(1.0e-2));
            assert_eq!((area_a, area_b), (1.0e-2, 1.0e-2));
        }
        other => panic!("{other:?}"),
    }
    assert_eq!(link.fill.temperature, WARM);
}

#[test]
fn balance_180() {
    let e = one_each(Crossover::Balance180);
    let v = view(&e, &[0, 1], &[0, 1], false);
    let d = bore(OUTLET);
    let narrow = (taper(0.10, OUTLET, OUTLET), WARM);
    let out = (flat(d, OUTLET), WARM);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (section(e.primaries[1]), 800.0),
        narrow,
        narrow,
        out,
        out,
        (section(e.tailpipe), COOL),
        (section(e.tailpipe), COOL),
    ]);
    v.chambers(&[(2.0 * OUTLET * d, vec![b(2), b(3), a(4), a(5)])]);
    assert_eq!(
        v.joins,
        [[b(0), a(2)], [b(1), a(3)], [b(4), a(6)], [b(5), a(7)]]
    );
    // Both start at the farther bank, 0.60.
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Header, 1, 0.0)),
        Some((Part::Collector, 0, 0.40)),
        Some((Part::Collector, 1, 0.50)),
        Some((Part::Pipe, 0, 0.60)),
        Some((Part::Pipe, 1, 0.60)),
        Some((Part::Tail, 0, 0.60 + d)),
        Some((Part::Tail, 1, 0.60 + d)),
    ]);
}

// The crossover pairs banks 0 and 1 only; an empty bank still counts.
#[test]
fn no_link_across_an_empty_bank() {
    let e = one_each(Crossover::HPipe {
        position: 0.6,
        area: 1.5e-3,
        after_silencers: 0,
    });
    let v = view(&e, &[0, 2], &[0, 1], false);
    assert_eq!(v.pipes.len(), 8);
    assert!(v.chambers.is_empty());
    let third = 1.0 / 3.0;
    v.shares(&[third, third, third, third, third, third, 0.5, 0.5]);
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Header, 2, 0.0)),
        Some((Part::Collector, 0, 0.40)),
        Some((Part::Collector, 2, 0.50)),
        Some((Part::Pipe, 0, 0.50)),
        Some((Part::Pipe, 2, 0.60)),
        // The way's place among the ways out.
        Some((Part::Tail, 0, 1.10)),
        Some((Part::Tail, 1, 1.20)),
    ]);
}

fn muffler(outlets: usize) -> Silencer {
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
            diameter: 0.04,
            packing_thickness: 0.01,
        },
    })
}

// The shared muffler and what follows on each way out.
#[test]
fn shared_muffler() {
    let e = system(vec![
        Silencer::QuarterWaveStub {
            length: 0.5,
            area: 2.0e-3,
        },
        muffler(3),
        Silencer::Absorptive {
            length: 0.4,
            area: 2.8e-3,
            packing_thickness: 0.0,
            packing_absorption: 0.8,
        },
    ]);
    let v = view(&e, &[0, 1], &[0, 1], false);
    // Envelopes: pi/4 x 0.09^2 x 0.3 in, pi/4 x 0.06^2 x 0.25 out.
    let volume = 0.02 - PI / 4.0 * (2.0 * 0.0081 * 0.3 + 3.0 * 0.0036 * 0.25);
    let inlet = (flat(0.3, PI / 4.0 * 0.05 * 0.05), COOL);
    let outlet = (flat(0.25, PI / 4.0 * 0.04 * 0.04), COOL);
    let after = (flat(0.4, 2.8e-3), COOL);
    let tail = (section(e.tailpipe), COOL);
    let narrow = (taper(0.10, OUTLET, OUTLET), WARM);
    let stub = (flat(0.5, 2.0e-3), COOL);
    v.pipes(&[
        (section(e.primaries[0]), 900.0),
        (section(e.primaries[1]), 800.0),
        narrow,
        narrow,
        stub,
        stub,
        inlet,
        inlet,
        (flat(0.5, volume * 0.7 / 0.5), COOL),
        outlet,
        outlet,
        outlet,
        after,
        tail,
        after,
        tail,
        after,
        tail,
    ]);
    let tee = OUTLET * bore(OUTLET);
    v.chambers(&[
        (tee, vec![b(2), a(4), a(6)]),
        (tee, vec![b(3), a(5), a(7)]),
        (0.15 * volume, vec![b(6), b(7), a(8)]),
        (0.15 * volume, vec![b(8), a(9), a(10), a(11)]),
    ]);
    assert_eq!(
        v.joins,
        [
            [b(0), a(2)],
            [b(1), a(3)],
            [b(9), a(12)],
            [b(12), a(13)],
            [b(10), a(14)],
            [b(14), a(15)],
            [b(11), a(16)],
            [b(16), a(17)],
        ]
    );
    assert_eq!(v.closed, [b(4), b(5)]);
    let open = mouth(false);
    assert_eq!(v.mouths, [(b(13), open), (b(15), open), (b(17), open)]);
    let packing: Vec<_> = v.pipes.iter().map(|(p, _)| p.packing_depth).collect();
    let mut expected = [None; 18];
    (expected[6], expected[7]) = (Some(0.02), Some(0.02));
    expected[9..12].fill(Some(0.01));
    assert_eq!(packing, expected);
    v.stations(&[
        P0, P1, COL, COL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL, TAIL,
        TAIL, TAIL,
    ]);
    let third = 1.0 / 3.0;
    let mut shares = [third; 18];
    shares[..8].fill(0.5);
    shares[8] = 1.0;
    v.shares(&shares);
    let s = |i, branch, from| Some((Part::Silencer(i), branch, from));
    let t = |branch| Some((Part::Tail, branch, 1.75));
    v.shells(&[
        Some((Part::Header, 0, 0.0)),
        Some((Part::Header, 1, 0.0)),
        Some((Part::Collector, 0, 0.40)),
        Some((Part::Collector, 1, 0.50)),
        s(0, 0, 0.50),
        s(0, 1, 0.50),
        None,
        None,
        // The farther bank.
        s(1, 0, 0.60),
        None,
        None,
        None,
        // 0.60 + 0.5 + 0.25.
        s(2, 0, 1.35),
        t(0),
        s(2, 1, 1.35),
        t(1),
        s(2, 2, 1.35),
        t(2),
    ]);
    v.walls(&[(8, wall(0.0022)), (12, Wall::standard())]);
    v.entries(&[
        (6, End::Right),
        (7, End::Right),
        (9, End::Left),
        (10, End::Left),
        (11, End::Left),
        (13, End::Right),
        (15, End::Right),
        (17, End::Right),
    ]);
}

// What follows a shared muffler keeps its own place in the list, and so its
// own shell.
#[test]
fn silencers_behind_a_shared_muffler_keep_their_shells() {
    let plain = |length| Silencer::Absorptive {
        length,
        area: 2.8e-3,
        packing_thickness: 0.0,
        packing_absorption: 0.8,
    };
    let mut e = system(vec![muffler(1), plain(0.4), plain(0.3)]);
    e.shells.silencers = vec![Some(wall(0.001)), Some(wall(0.002)), Some(wall(0.003))];
    let v = view(&e, &[0, 1], &[0, 1], false);
    let shells: Vec<_> = v
        .pipes
        .iter()
        .filter_map(|(_, row)| row.shell)
        .filter_map(|shell| match shell.part {
            Part::Silencer(i) => Some((i, shell.wall)),
            _ => None,
        })
        .collect();
    assert_eq!(
        shells,
        [(0, wall(0.001)), (1, wall(0.002)), (2, wall(0.003))]
    );
}

// A cut-out drops the silencers, and the crossover has nothing to sit behind.
#[test]
fn cutout() {
    let mut e = one_each(Crossover::XPipe {
        position: 0.0,
        window_area: None,
        after_silencers: 1,
    });
    e.silencers = vec![Silencer::Straight, muffler(0)];
    e.cutout_fitted = true;
    let v = view(&e, &[0, 1], &[0, 1], true);
    // Primaries, tapers, link, a pipe past each tee, tails.
    assert_eq!(v.pipes.len(), 9);
    assert_eq!(v.pipes[4].0.fill.temperature, WARM);
    assert_eq!(v.pipes[4].1.station, COL);
    assert_eq!(v.mouths.len(), 2);

    // Fitted but closed: the muffler stays.
    let v = view(&e, &[0, 1], &[0, 1], false);
    assert_eq!(v.pipes.len(), 12);

    // Open but not fitted: the muffler stays, and no outlet means one.
    e.cutout_fitted = false;
    let v = view(&e, &[0, 1], &[0, 1], true);
    // As above without tails, two inlet tubes, chamber, outlet tube, tail.
    assert_eq!(v.pipes.len(), 12);
    assert_eq!(v.pipes[4].0.fill.temperature, COOL);
    assert_eq!(v.pipes[4].1.station, TAIL);
    assert_eq!(v.mouths.len(), 1);
}

// `ducts`: valves by the table, the substrate left out, lists in duct order.
#[test]
fn ducts_go_by_the_table() {
    let cat = Silencer::Catalyst {
        length: 0.1,
        area: 8.0e-3,
        cells_per_square_inch: 400.0,
        open_area_ratio: 0.8,
    };
    let e = system(vec![cat]);
    let (mut l, mut table) = layout(&e, &[0, 1, 0, 1], &[0, 2, 3, 1], GRID, false);
    // The same layout with the first two valves listed the other way round, so
    // that the network numbers them so.
    let valves: Vec<_> = (0..l.parts.len())
        .filter(|&i| matches!(l.parts[i].kind, Kind::Valve(_)))
        .collect();
    l.parts.swap(valves[0], valves[1]);
    table.rows.swap(valves[0], valves[1]);
    let d = ducts(built(&l, 4), &table);
    assert_eq!(d.valves, [1, 0, 2, 3]);
    assert_eq!(d.primaries, [0, 1, 2, 3]);
    // Tapers 4 and 5; per bank cone, substrate, cone; tails 12 and 13.
    assert_eq!(d.tailpipes, [12, 13]);
    let listed: Vec<_> = d.ducts.iter().map(|i| i.duct).collect();
    assert_eq!(listed, [0, 1, 2, 3, 4, 5, 6, 8, 9, 11, 12, 13]);
    assert_eq!(d.ducts[4].station, Station::Collector);
    close(d.ducts[4].diameter, bore(0.5 * (2.0e-3 + OUTLET)));
    close(d.ducts[4].share, 0.5);
    let shells: Vec<_> = d.shells.iter().map(|s| s.duct).collect();
    assert_eq!(shells, (0..14).collect::<Vec<_>>());
    close(d.shells[7].diameter, bore(8.0e-3));
    close(d.shells[7].length, 0.1);
    close(d.shells[4].diameter, bore(0.5 * (2.0e-3 + OUTLET)));
    assert_eq!(d.shells[4].part, Part::Collector);
    assert_eq!(d.entries, [(12, End::Right), (13, End::Right)]);
}

fn built(l: &Layout, cylinders: usize) -> crate::physics::pipework::build::Built {
    let gas = Gas::from(Ideal {
        gamma: 1.33,
        gas_constant: 287.0,
    });
    let ambient = Ambient {
        pressure: 101_325.0,
        temperature: 300.0,
    };
    build(l, cylinders, gas, ambient, GRID).unwrap()
}
