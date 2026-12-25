//! Part, pipe and join order, and the old habits listed in `layout.rs` (intake
//! pipes always `Taper`), are fixed only for the move and may change once the
//! comparison is deleted.
//!
//! Wrong bodies these must catch:
//!
//! - A valve numbered by cylinder number, not firing-order place:
//!   `single_body_alone`.
//! - A filter with the area of the duct it is in, not of its box:
//!   `airbox_and_inlet_duct`.
//! - The join to a filter box's tract made before the tract's own joins:
//!   `filter_box_without_an_airbox`.
//! - Places ranked by firing order, or a box duct's share counted wrong:
//!   `runners_along_an_airbox`.
//! - A short end of the box built as a duct: `short_ends_go_to_the_chambers`.
//! - `ducts` listing the filter as a throttle, or the places in the order made:
//!   `ducts_go_by_the_table`.
//! - An individual body's plate with the runner's area, not the bore's:
//!   `open_trumpets`, `short_ends_go_to_the_chambers`.
//! - A supply pipe of the first runner's area times the cylinders:
//!   `boosted_individual_bodies`.
//! - A slice as wide as the first runner's bore, not the mean area's:
//!   `short_ends_go_to_the_chambers`.
//! - No filter, or the wrong one, on a filter box with no airbox:
//!   `filter_box_without_an_airbox`.
//! - An intake pipe given a wall: every test using `View::pipes`.

use std::f64::consts::PI;

use super::{ducts, layout, Role, Row};
use crate::physics::engine_block::FiringOrder;
use crate::physics::gas_duct::{Gas, Ideal};
use crate::physics::gas_exhaust::build::{Ambient, Grid};
use crate::physics::gas_exhaust::fingerprint::{intake_cases, intake_line};
use crate::physics::gas_intake::build;
use crate::physics::pipework::build::build as built;
use crate::physics::pipework::{
    Control, Fill, Kind, Mouth, Pipe, Port, Profile, Restriction, Side, Supply,
};
use crate::physics::plumbing::{IntakeSystem, PipeSection, ThrottleLayout};

const GRID: Grid = Grid {
    cell_length: 0.04,
    cfl: 0.8,
};
const AMBIENT: Ambient = Ambient {
    pressure: 101_325.0,
    temperature: 300.0,
};
/// Two cells [m].
const STUB: f64 = 0.08;
/// The full-open plate of one of [`individual`]'s bodies, 45 mm [m^2].
const BODY_PLATE: f64 = PI * 0.045 * 0.045 / 4.0;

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

// Length, area, wall temperature.
const R0: PipeSection = PipeSection::new(0.30, 1.4e-3, 310.0);
const R1: PipeSection = PipeSection::new(0.20, 1.2e-3, 320.0);
const AIRBOX: PipeSection = PipeSection::new(0.25, 1.0e-2, 305.0);
const SNORKEL: PipeSection = PipeSection::new(0.35, 3.0e-3, 296.0);
const FILTER_BOX: PipeSection = PipeSection::new(0.2, 2.0e-2, 301.0);
const TUBE: PipeSection = PipeSection::new(0.3, 4.0e-3, 302.0);

/// Cylinder 1 fires first, 2 last, 3 second, 4 third.
const POSITIONS: [usize; 4] = [0, 3, 1, 2];

fn inline_4() -> FiringOrder {
    FiringOrder::new(&[1, 3, 4, 2], &|_| 0)
}

/// Cylinders 1 and 3 on one bank, 2 and 4 on the other.
fn vee_4() -> FiringOrder {
    FiringOrder::new(&[1, 3, 4, 2], &|number| (number + 1) % 2)
}

fn bare(throttle: ThrottleLayout) -> IntakeSystem {
    IntakeSystem {
        runners: vec![R0],
        plenum_volume: 2.0e-3,
        throttle,
        airbox: None,
        snorkel: None,
        filter_box: None,
        tube: None,
        trumpet_flanged: false,
    }
}

fn single() -> IntakeSystem {
    bare(ThrottleLayout::Single { bore: 0.06 })
}

fn individual() -> IntakeSystem {
    bare(ThrottleLayout::IndividualBodies { bore: 0.045 })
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
    chambers: Vec<(f64, Vec<Spot>, Role)>,
    restrictions: Vec<([Spot; 2], Restriction)>,
    /// Pipe to pipe, as written.
    joins: Vec<[Spot; 2]>,
    valves: Vec<(Spot, usize, Side, usize, f64)>,
    mouths: Vec<(Spot, Mouth)>,
    supplies: Vec<(Spot, Supply)>,
    closed: Vec<Spot>,
    positions: Vec<usize>,
}

fn view(intake: &IntakeSystem, firing: &FiringOrder, spacing: f64, forced: bool) -> View {
    let (l, table) = layout(intake, firing, spacing, AMBIENT, GRID, forced);
    l.check(firing.len()).unwrap();
    assert_eq!(table.rows.len(), l.parts.len());
    let spot = |p: &Port| {
        let n = l
            .parts
            .iter()
            .filter(|x| matches!(x.kind, Kind::Pipe(_)))
            .position(|x| x.name == p.part)?;
        Some((n, if p.port == "a" { 'a' } else { 'b' }))
    };
    // The pipe end joined to a port of a part that is no pipe.
    let on = |part: &str, port: &str| {
        let is = |p: &Port| p.part == part && p.port == port;
        let other = l
            .joins
            .iter()
            .find_map(|[x, y]| (is(x).then_some(y)).or(is(y).then_some(x)));
        spot(other.unwrap()).unwrap()
    };
    let mut v = View {
        pipes: Vec::new(),
        chambers: Vec::new(),
        restrictions: Vec::new(),
        joins: l
            .joins
            .iter()
            .filter_map(|[x, y]| Some([spot(x)?, spot(y)?]))
            .collect(),
        valves: Vec::new(),
        mouths: Vec::new(),
        supplies: Vec::new(),
        closed: Vec::new(),
        positions: table.positions,
    };
    for (part, row) in l.parts.iter().zip(&table.rows) {
        let name = part.name.as_str();
        if !matches!(part.kind, Kind::Pipe(_)) {
            assert_eq!((row.share, row.wall_temperature), (0.0, 0.0), "{name}");
        }
        if !matches!(part.kind, Kind::Pipe(_) | Kind::Chamber { .. }) {
            assert_eq!(row.role, Role::Other, "{name}");
        }
        match &part.kind {
            Kind::Pipe(pipe) => v.pipes.push((*pipe, *row)),
            Kind::Chamber { volume, ports } => {
                let ends = (1..=*ports).map(|i| on(name, &i.to_string())).collect();
                v.chambers.push((*volume, ends, row.role));
            }
            Kind::Restriction(r) => v
                .restrictions
                .push(([on(name, "a"), on(name, "b")], r.clone())),
            Kind::Valve(x) => v
                .valves
                .push((on(name, "a"), x.cylinder, x.side, x.port, x.share)),
            Kind::Mouth(m) => v.mouths.push((on(name, "a"), *m)),
            Kind::Supply(s) => v.supplies.push((on(name, "a"), *s)),
            Kind::Closed => v.closed.push(on(name, "a")),
        }
    }
    v
}

impl View {
    /// Each pipe's length, area, share and wall temperature.
    #[track_caller]
    fn pipes(&self, expected: &[(f64, f64, f64, f64)]) {
        assert_eq!(self.pipes.len(), expected.len(), "number of pipes");
        for (n, ((pipe, row), e)) in self.pipes.iter().zip(expected).enumerate() {
            let Profile::Taper {
                length,
                area_a,
                area_b,
            } = pipe.profile
            else {
                panic!("pipe {n} is no taper");
            };
            close(length, e.0);
            close(area_a, e.1);
            assert_eq!(area_a, area_b, "pipe {n}");
            close(row.share, e.2);
            assert_eq!(row.wall_temperature, e.3, "pipe {n}");
            assert_eq!(pipe.wall_temperature, e.3, "pipe {n}");
            let fill = Fill {
                temperature: 300.0,
                burnt: 0.0,
            };
            assert_eq!(pipe.fill, fill, "pipe {n}");
            assert_eq!(pipe.wall, None, "pipe {n}");
            assert_eq!((pipe.packing_depth, pipe.channel_diameter), (None, None));
        }
    }

    /// The runners are these pipes, the box ducts those, the rest nothing.
    #[track_caller]
    fn roles(&self, runners: &[usize], box_ducts: &[usize]) {
        for (n, (_, row)) in self.pipes.iter().enumerate() {
            let expected = match runners.iter().position(|&r| r == n) {
                Some(cylinder) => Role::Runner(cylinder),
                None if box_ducts.contains(&n) => Role::BoxDuct,
                None => Role::Other,
            };
            assert_eq!(row.role, expected, "pipe {n}");
        }
    }

    #[track_caller]
    fn chambers(&self, expected: &[(f64, Vec<Spot>, Role)]) {
        assert_eq!(self.chambers.len(), expected.len(), "number of chambers");
        for (found, e) in self.chambers.iter().zip(expected) {
            close(found.0, e.0);
            assert_eq!((&found.1, found.2), (&e.1, e.2));
        }
    }

    /// Each one's ends, area and, for a filter, resistance; plates first.
    #[track_caller]
    fn restrictions(&self, plates: &[([Spot; 2], f64)], filter: Option<([Spot; 2], f64, f64)>) {
        let plates = plates
            .iter()
            .map(|&(ends, area)| (ends, area, 0.0, Control::Throttle));
        let filter = filter.map(|(ends, area, r)| (ends, area, r, Control::Fixed(1.0)));
        let expected: Vec<_> = plates.chain(filter).collect();
        assert_eq!(self.restrictions.len(), expected.len());
        for ((ends, found), e) in self.restrictions.iter().zip(expected) {
            assert_eq!((*ends, &found.control), (e.0, &e.3));
            close(found.area, e.1);
            close(found.resistance, e.2);
        }
    }

    /// One radiating mouth, here.
    #[track_caller]
    fn mouth(&self, at: Spot, flanged: bool) {
        assert_eq!(self.mouths, [(at, mouth(flanged))]);
    }
}

fn mouth(flanged: bool) -> Mouth {
    Mouth {
        flanged,
        entry_loss: if flanged { 0.05 } else { 0.5 },
        radiates: true,
    }
}

// Temporary: it needs the old builder, and goes with it.
#[test]
fn every_case_builds_as_the_old_builder_does() {
    let mut cases = 0;
    let mut wrong = Vec::new();
    intake_cases(|c| {
        cases += 1;
        let old = build::build(
            c.intake, c.firing, c.spacing, c.gas, c.ambient, c.grid, c.forced,
        );
        let old = intake_line(c.name, c.forced, old);
        let new = super::build(
            c.intake, c.firing, c.spacing, c.gas, c.ambient, c.grid, c.forced,
        );
        match new {
            Ok(new) => {
                let new = intake_line(c.name, c.forced, new);
                if new != old {
                    wrong.push(format!("old {old}\nnew {new}"));
                }
            }
            Err(why) => wrong.push(format!("{}: {why}", c.name)),
        }
    });
    assert_eq!(cases, 3474);
    let first = &wrong[..wrong.len().min(5)];
    assert!(
        wrong.is_empty(),
        "{} differ:\n{}",
        wrong.len(),
        first.join("\n")
    );
}

/// The four runners of a single body, ending in the plenum, with the plate's
/// two pipes behind it: pipes 0 to 5.
fn single_body(warm: f64) -> Vec<(f64, f64, f64, f64)> {
    // pi x 0.06^2 / 4 = 2.827e-3 m^2.
    let body = PI * 0.06 * 0.06 / 4.0;
    let mut pipes = vec![(0.30, 1.4e-3, 0.25, 310.0); 4];
    pipes.extend([(STUB, body, 1.0, warm); 2]);
    pipes
}

fn plate() -> ([Spot; 2], f64) {
    ([b(4), a(5)], PI * 0.06 * 0.06 / 4.0)
}

fn plenum(volume: f64) -> (f64, Vec<Spot>, Role) {
    (volume, vec![b(0), b(1), b(2), b(3), a(4)], Role::Plenum)
}

// Runners taken in turn, valves by firing place, the outer pipe as the inlet.
#[test]
fn single_body_alone() {
    let mut i = single();
    i.runners = vec![R0, R1];
    let v = view(&i, &inline_4(), 0.1, false);
    let body = PI * 0.06 * 0.06 / 4.0;
    let r0 = (0.30, 1.4e-3, 0.25, 310.0);
    let r1 = (0.20, 1.2e-3, 0.25, 320.0);
    // Nothing states a warm wall: the ambient 300 K.
    let stub = (STUB, body, 1.0, 300.0);
    v.pipes(&[r0, r1, r0, r1, stub, stub]);
    v.roles(&[0, 1, 2, 3], &[]);
    let side = Side::Intake;
    assert_eq!(
        v.valves,
        [
            (a(0), 0, side, 0, 1.0),
            (a(1), 3, side, 0, 1.0),
            (a(2), 1, side, 0, 1.0),
            (a(3), 2, side, 0, 1.0),
        ]
    );
    assert_eq!(v.positions, POSITIONS);
    v.chambers(&[plenum(2.0e-3)]);
    v.restrictions(&[plate()], None);
    v.mouth(b(5), false);
    assert!(v.joins.is_empty() && v.supplies.is_empty() && v.closed.is_empty());
}

// The stock runner and the least plenum.
#[test]
fn nothing_stated() {
    let mut i = single();
    i.runners.clear();
    i.plenum_volume = 0.0;
    i.trumpet_flanged = true;
    let v = view(&i, &inline_4(), 0.1, false);
    // 0.30 m of 42 mm at 310 K.
    let stock = (0.30, PI * 0.021 * 0.021, 0.25, 310.0);
    let stub = (STUB, PI * 0.06 * 0.06 / 4.0, 1.0, 300.0);
    v.pipes(&[stock, stock, stock, stock, stub, stub]);
    v.chambers(&[plenum(1.0e-5)]);
    v.mouth(b(5), true);
}

// An airbox alone is the duct to the open air, with the filter a stub along.
#[test]
fn airbox_alone_behind_a_single_body() {
    let mut i = single();
    i.airbox = Some(AIRBOX);
    let v = view(&i, &inline_4(), 0.1, false);
    let mut pipes = single_body(305.0);
    pipes.extend([(STUB, 1.0e-2, 1.0, 305.0), (0.17, 1.0e-2, 1.0, 305.0)]);
    v.pipes(&pipes);
    v.chambers(&[plenum(2.0e-3)]);
    // 1000 rayl / (10 x 1.0e-2 m^2).
    v.restrictions(&[plate()], Some(([b(6), a(7)], 1.0e-2, 1.0e4)));
    assert_eq!(v.joins, [[b(5), a(6)]]);
    v.mouth(b(7), false);

    // Too short for a whole stub: cut in half.
    i.airbox = Some(PipeSection::new(0.1, 1.0e-2, 305.0));
    let v = view(&i, &inline_4(), 0.1, false);
    let mut pipes = single_body(305.0);
    pipes.extend([(0.05, 1.0e-2, 1.0, 305.0); 2]);
    v.pipes(&pipes);
}

// Airbox as a volume, the inlet duct with the filter in it. A filter box with
// no tube is not fitted.
#[test]
fn airbox_and_inlet_duct() {
    let mut i = single();
    i.airbox = Some(AIRBOX);
    i.snorkel = Some(SNORKEL);
    for filter_box in [None, Some(FILTER_BOX)] {
        i.filter_box = filter_box;
        let v = view(&i, &inline_4(), 0.1, false);
        let mut pipes = single_body(305.0);
        pipes.extend([(STUB, 3.0e-3, 1.0, 296.0), (0.27, 3.0e-3, 1.0, 296.0)]);
        v.pipes(&pipes);
        // 1.0e-2 x 0.25 m^3, not named to anyone.
        v.chambers(&[plenum(2.0e-3), (2.5e-3, vec![b(5), a(6)], Role::Other)]);
        v.restrictions(&[plate()], Some(([b(6), a(7)], 1.0e-2, 1.0e4)));
        assert!(v.joins.is_empty());
        v.mouth(b(7), false);
    }
}

// An inlet duct alone: no filter.
#[test]
fn inlet_duct_alone() {
    let mut i = single();
    i.snorkel = Some(SNORKEL);
    let v = view(&i, &inline_4(), 0.1, false);
    let mut pipes = single_body(296.0);
    pipes.push((0.35, 3.0e-3, 1.0, 296.0));
    v.pipes(&pipes);
    v.chambers(&[plenum(2.0e-3)]);
    v.restrictions(&[plate()], None);
    assert_eq!(v.joins, [[b(5), a(6)]]);
    v.mouth(b(6), false);
}

// Mouth, inlet duct, half box, filter, half box, tube, airbox.
#[test]
fn filter_box_tract() {
    let mut i = single();
    i.airbox = Some(AIRBOX);
    i.snorkel = Some(SNORKEL);
    (i.filter_box, i.tube) = (Some(FILTER_BOX), Some(TUBE));
    let v = view(&i, &inline_4(), 0.1, false);
    let half = (0.1, 2.0e-2, 1.0, 301.0);
    let mut pipes = single_body(305.0);
    pipes.extend([
        (0.3, 4.0e-3, 1.0, 302.0),
        half,
        half,
        (0.35, 3.0e-3, 1.0, 296.0),
    ]);
    v.pipes(&pipes);
    v.chambers(&[plenum(2.0e-3), (2.5e-3, vec![b(5), a(6)], Role::Other)]);
    // At the filter box's section: 1000 / (10 x 2.0e-2).
    v.restrictions(&[plate()], Some(([b(7), a(8)], 2.0e-2, 5.0e3)));
    assert_eq!(v.joins, [[b(6), a(7)], [b(8), a(9)]]);
    v.mouth(b(9), false);

    // With no inlet duct the outer half opens on the air.
    i.snorkel = None;
    let v = view(&i, &inline_4(), 0.1, false);
    let mut pipes = single_body(305.0);
    pipes.extend([(0.3, 4.0e-3, 1.0, 302.0), half, half]);
    v.pipes(&pipes);
    v.restrictions(&[plate()], Some(([b(7), a(8)], 2.0e-2, 5.0e3)));
    assert_eq!(v.joins, [[b(6), a(7)]]);
    v.mouth(b(8), false);
}

#[test]
fn filter_box_without_an_airbox() {
    let mut i = single();
    i.snorkel = Some(SNORKEL);
    (i.filter_box, i.tube) = (Some(FILTER_BOX), Some(TUBE));
    let v = view(&i, &inline_4(), 0.1, false);
    assert_eq!(v.chambers.len(), 1);
    // The tract's own joins, then the one to it.
    assert_eq!(v.joins, [[b(6), a(7)], [b(8), a(9)], [b(5), a(6)]]);
    // At the filter box's section: 1000 / (10 x 2.0e-2).
    v.restrictions(&[plate()], Some(([b(7), a(8)], 2.0e-2, 5.0e3)));
    assert_eq!(v.pipes[4].1.wall_temperature, 296.0);
}

// A boosted single body draws from the compressor: nothing ahead is built.
#[test]
fn boosted_single_body() {
    let mut i = single();
    i.airbox = Some(AIRBOX);
    i.snorkel = Some(SNORKEL);
    (i.filter_box, i.tube) = (Some(FILTER_BOX), Some(TUBE));
    let v = view(&i, &inline_4(), 0.1, true);
    v.pipes(&single_body(305.0));
    v.chambers(&[plenum(2.0e-3)]);
    v.restrictions(&[plate()], None);
    let compressor = Supply {
        pressure: 101_325.0,
        temperature: 300.0,
    };
    assert_eq!(v.supplies, [(b(5), compressor)]);
    assert!(v.mouths.is_empty() && v.joins.is_empty());
}

// Each runner its own trumpet; the inlet duct feeds nothing and is left out.
#[test]
fn open_trumpets() {
    let short = PipeSection::new(0.1, 1.2e-3, 320.0);
    let mut i = individual();
    i.runners = vec![R0, R1, R0, short];
    i.snorkel = Some(SNORKEL);
    i.trumpet_flanged = true;
    let v = view(&i, &inline_4(), 0.1, false);
    v.pipes(&[
        (0.22, 1.4e-3, 0.25, 310.0),
        (STUB, 1.4e-3, 0.25, 310.0),
        (0.12, 1.2e-3, 0.25, 320.0),
        (STUB, 1.2e-3, 0.25, 320.0),
        (0.22, 1.4e-3, 0.25, 310.0),
        (STUB, 1.4e-3, 0.25, 310.0),
        (0.05, 1.2e-3, 0.25, 320.0),
        (0.05, 1.2e-3, 0.25, 320.0),
    ]);
    v.roles(&[0, 2, 4, 6], &[]);
    v.chambers(&[]);
    v.restrictions(
        &[
            ([b(0), a(1)], BODY_PLATE),
            ([b(2), a(3)], BODY_PLATE),
            ([b(4), a(5)], BODY_PLATE),
            ([b(6), a(7)], BODY_PLATE),
        ],
        None,
    );
    let open = mouth(true);
    assert_eq!(
        v.mouths,
        [(b(1), open), (b(3), open), (b(5), open), (b(7), open)]
    );
    assert!(v.joins.is_empty() && v.closed.is_empty());
}

/// The runners and stubs of four individual bodies, all [`R0`]: pipes 0 to 7.
fn bodies() -> Vec<(f64, f64, f64, f64)> {
    let pair = [(0.22, 1.4e-3, 0.25, 310.0), (STUB, 1.4e-3, 0.25, 310.0)];
    [pair; 4].concat()
}

fn plates() -> Vec<([Spot; 2], f64)> {
    (0..4)
        .map(|i| ([b(2 * i), a(2 * i + 1)], BODY_PLATE))
        .collect()
}

#[test]
fn boosted_individual_bodies() {
    let mut i = individual();
    i.runners = vec![R0, R1];
    i.airbox = Some(AIRBOX);
    i.snorkel = Some(SNORKEL);
    let v = view(&i, &inline_4(), 0.1, true);
    let pair = [
        (0.22, 1.4e-3, 0.25, 310.0),
        (STUB, 1.4e-3, 0.25, 310.0),
        (0.12, 1.2e-3, 0.25, 320.0),
        (STUB, 1.2e-3, 0.25, 320.0),
    ];
    let mut pipes = [pair; 2].concat();
    // Two cells of the runners' summed area: 2 x (1.4e-3 + 1.2e-3).
    pipes.push((STUB, 5.2e-3, 1.0, 305.0));
    v.pipes(&pipes);
    v.roles(&[0, 2, 4, 6], &[]);
    v.chambers(&[(2.0e-3, vec![b(1), b(3), b(5), b(7), a(8)], Role::Plenum)]);
    v.restrictions(&plates(), None);
    assert_eq!(v.supplies.len(), 1);
    assert_eq!(v.supplies[0].0, b(8));
    assert!(v.mouths.is_empty());
}

const LONG_BOX: PipeSection = PipeSection::new(0.6, 1.2e-2, 305.0);

/// Each end of [`LONG_BOX`] past the slice of the last place, two places 0.1 m
/// apart round its middle: 0.6 - 0.35 - slice / 2.
fn long_end() -> f64 {
    0.25 - 0.5 * bore(1.4e-3)
}

// Places by number along each bank; the open box's inlet end breathes.
#[test]
fn runners_along_an_airbox() {
    let mut i = individual();
    i.airbox = Some(LONG_BOX);
    i.trumpet_flanged = true;
    let v = view(&i, &vee_4(), 0.1, false);
    // One runner bore, 42.2 mm.
    let slice = bore(1.4e-3);
    let mut pipes = bodies();
    pipes.extend([
        (long_end(), 1.2e-2, 0.0, 305.0),
        // Two of the four cylinders are beyond the first place.
        (0.1 - slice, 1.2e-2, 0.5, 305.0),
        (STUB, 1.2e-2, 1.0, 305.0),
        (long_end() - STUB, 1.2e-2, 1.0, 305.0),
    ]);
    v.pipes(&pipes);
    v.roles(&[0, 2, 4, 6], &[8, 9]);
    // Cylinders 3 and 4 are second on their banks, away from the inlet.
    v.chambers(&[
        (1.2e-2 * slice, vec![b(8), b(5), b(7), a(9)], Role::Place),
        (1.2e-2 * slice, vec![b(9), b(1), b(3), a(10)], Role::Place),
    ]);
    // 1000 / (10 x 1.2e-2).
    v.restrictions(&plates(), Some(([b(10), a(11)], 1.2e-2, 1.0e3 / 0.12)));
    v.mouth(b(11), true);
    assert_eq!(v.closed, [a(8)]);
    assert!(v.joins.is_empty());

    // Places 50 mm apart: a slice is half of that.
    let v = view(&i, &vee_4(), 0.05, false);
    close(v.chambers[0].0, 1.2e-2 * 0.025);
}

// A box shorter than its row: places spread over it, both ends merged.
#[test]
fn short_ends_go_to_the_chambers() {
    let mut i = individual();
    i.runners = vec![R0, R1];
    i.airbox = Some(PipeSection::new(0.3, 1.2e-2, 305.0));
    i.snorkel = Some(SNORKEL);
    let firing = FiringOrder::new(&[1, 3, 2], &|_| 0);
    let v = view(&i, &firing, 0.2, false);
    assert_eq!(v.positions, [0, 2, 1]);
    // Pitch 0.3 / 3 = 0.1, places at 0.05, 0.15 and 0.25; each end is
    // 0.05 - slice / 2 = 0.029 m, under two cells. The slice is the bore of the
    // runners' mean area, (1.4 + 1.2 + 1.4)e-3 / 3.
    let slice = bore(4.0e-3 / 3.0);
    let end = 0.05 - 0.5 * slice;
    let third = 1.0 / 3.0;
    let runner = (0.22, 1.4e-3, third, 310.0);
    let stub = (STUB, 1.4e-3, third, 310.0);
    v.pipes(&[
        runner,
        stub,
        (0.12, 1.2e-3, third, 320.0),
        (STUB, 1.2e-3, third, 320.0),
        runner,
        stub,
        (0.1 - slice, 1.2e-2, third, 305.0),
        (0.1 - slice, 1.2e-2, 2.0 * third, 305.0),
        (STUB, 3.0e-3, 1.0, 296.0),
        (0.27, 3.0e-3, 1.0, 296.0),
    ]);
    v.roles(&[0, 2, 4], &[6, 7]);
    v.chambers(&[
        (1.2e-2 * (slice + end), vec![b(5), a(6)], Role::Place),
        (1.2e-2 * slice, vec![b(6), b(3), a(7)], Role::Place),
        (1.2e-2 * (slice + end), vec![b(7), b(1), a(8)], Role::Place),
    ]);
    let plates: Vec<_> = (0..3)
        .map(|i| ([b(2 * i), a(2 * i + 1)], BODY_PLATE))
        .collect();
    v.restrictions(&plates, Some(([b(8), a(9)], 1.2e-2, 1.0e3 / 0.12)));
    v.mouth(b(9), false);
    assert!(v.closed.is_empty() && v.joins.is_empty());
}

#[test]
fn filter_box_ahead_of_the_runners_airbox() {
    let mut i = individual();
    i.airbox = Some(LONG_BOX);
    i.snorkel = Some(SNORKEL);
    (i.filter_box, i.tube) = (Some(FILTER_BOX), Some(TUBE));
    let v = view(&i, &vee_4(), 0.1, false);
    let slice = bore(1.4e-3);
    let half = (0.1, 2.0e-2, 1.0, 301.0);
    let mut pipes = bodies();
    pipes.extend([
        (long_end(), 1.2e-2, 0.0, 305.0),
        (0.1 - slice, 1.2e-2, 0.5, 305.0),
        (long_end(), 1.2e-2, 1.0, 305.0),
        (0.3, 4.0e-3, 1.0, 302.0),
        half,
        half,
        (0.35, 3.0e-3, 1.0, 296.0),
    ]);
    v.pipes(&pipes);
    v.roles(&[0, 2, 4, 6], &[8, 9, 10]);
    v.chambers(&[
        (1.2e-2 * slice, vec![b(8), b(5), b(7), a(9)], Role::Place),
        (1.2e-2 * slice, vec![b(9), b(1), b(3), a(10)], Role::Place),
    ]);
    v.restrictions(&plates(), Some(([b(12), a(13)], 2.0e-2, 5.0e3)));
    assert_eq!(v.joins, [[b(11), a(12)], [b(13), a(14)], [b(10), a(11)]]);
    v.mouth(b(14), false);
}

// `ducts`: valves and runners by the table, lists as the old builder has them.
#[test]
fn ducts_go_by_the_table() {
    let gas = Gas::from(Ideal {
        gamma: 1.4,
        gas_constant: 287.0,
    });
    let made = |i: &IntakeSystem, forced, swap: bool| {
        let firing = vee_4();
        let (mut l, mut table) = layout(i, &firing, 0.1, AMBIENT, GRID, forced);
        if swap {
            // The first two valves listed the other way round, so that the
            // network numbers them so.
            let valves: Vec<_> = (0..l.parts.len())
                .filter(|&i| matches!(l.parts[i].kind, Kind::Valve(_)))
                .collect();
            l.parts.swap(valves[0], valves[1]);
            table.rows.swap(valves[0], valves[1]);
        }
        ducts(built(&l, 4, gas, AMBIENT, GRID).unwrap(), &table)
    };
    let mut i = individual();
    i.airbox = Some(LONG_BOX);
    let d = made(&i, false, true);
    assert_eq!(d.valves, [1, 0, 2, 3]);
    assert_eq!(d.runners, [0, 2, 4, 6]);
    // The filter is restriction 4, and no throttle.
    assert_eq!(d.throttles, [0, 1, 2, 3]);
    // All five wide open, the filter with them: nothing else ever sets it.
    let network = format!("{:?}", d.network);
    assert_eq!(network.matches("throat: inf").count(), 5);
    // Each keeps its resistance: none for the throttles, and for the filter
    // 1000 rayl of medium, ten times the airbox's 0.012 m^2 in pleats.
    let kept: Vec<f64> = network
        .split("throat: inf, resistance: ")
        .skip(1)
        .map(|rest| rest.split(',').next().unwrap().parse().unwrap())
        .collect();
    assert_eq!(kept[..4], [0.0; 4]);
    close(kept[4], 1.0e3 / 0.12);
    // Made from the far end, listed from the inlet.
    assert_eq!(d.places, [1, 0]);
    assert_eq!(d.chamber, Some(1));
    assert_eq!(d.box_ducts, [8, 9]);
    assert_eq!(d.mouths, [11]);
    assert_eq!(d.supply, None);
    let listed: Vec<_> = d.ducts.iter().map(|i| i.duct).collect();
    assert_eq!(listed, (0..12).collect::<Vec<_>>());
    close(d.ducts[9].share, 0.5);
    close(d.ducts[9].diameter, bore(1.2e-2));
    assert_eq!(d.ducts[9].wall_temperature, 305.0);

    let d = made(&i, true, false);
    assert_eq!(d.supply, Some(8));
    assert_eq!(d.chamber, Some(0));
    assert!(d.places.is_empty() && d.box_ducts.is_empty() && d.mouths.is_empty());

    // Behind a single body the airbox's chamber is not recorded.
    let mut i = single();
    i.airbox = Some(AIRBOX);
    i.snorkel = Some(SNORKEL);
    let d = made(&i, false, false);
    assert_eq!((d.chamber, d.throttles), (Some(0), vec![0]));
    assert!(d.places.is_empty());
    assert_eq!(d.mouths, [7]);
}
