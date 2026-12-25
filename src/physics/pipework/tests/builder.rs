//! The piece `builder`: the six bodies of `pipework/build.rs`. Expected values
//! are hand arithmetic, exact answers, conservation or a network made by hand.
//!
//! For each body, two wrong versions and the test that catches each:
//!
//! - `taper_areas`
//!   - the bore runs linearly (a cone): `a_taper_runs_linearly_in_area`
//!   - the bore is the mean of the end bores, not the bore of the mean area:
//!     `a_taper_runs_linearly_in_area`
//! - `fittings`
//!   - fits duct 0 whatever `id` is: `fittings_land_on_their_own_pipe`
//!   - adds only the first bend: `fittings_land_on_their_own_pipe`
//! - `chamber`
//!   - takes the ends in duct order, not port order:
//!     `a_chamber_takes_its_ends_in_port_order`
//!   - leaves it out of `chambers`: `a_chamber_takes_its_ends_in_port_order`
//!   - notes every id as 0: `a_loop_keeps_mass_and_a_shut_bypass_passes_nothing`
//! - `restriction`
//!   - a fixed one starts fully open:
//!     `a_restriction_starts_at_its_opening_from_a_to_b`
//!   - joins `b` then `a`: `a_restriction_starts_at_its_opening_from_a_to_b`
//!   - notes every id as 0: `a_loop_keeps_mass_and_a_shut_bypass_passes_nothing`
//! - `supply`
//!   - the reservoir has the ambient temperature:
//!     `a_supply_holds_its_state_without_radiation_or_loss`
//!   - made like a mouth, radiating with an entry loss:
//!     `a_supply_holds_its_state_without_radiation_or_loss`
//!   - is always on the left end:
//!     `a_supply_holds_its_state_without_radiation_or_loss`
//! - `join`
//!   - `b` first: `two_pipes_join_in_the_order_written`
//!   - joins nothing, leaving two walls: `two_pipes_join_in_the_order_written`

use std::f64::consts::PI;

use super::systems;
use crate::physics::gas_duct::{Boundary, End, Gas, GasDuct, Ideal, Primitive};
use crate::physics::gas_junction::{GasNetwork, Port as DuctEnd};
use crate::physics::gas_valve::ValveCylinder;
use crate::physics::pipework::build::{
    build, Ambient, Built, BuiltChamber, BuiltEnd, BuiltRestriction, Grid,
};
use crate::physics::pipework::{
    Control, Fill, Kind, Layout, Mouth, Pipe, Restriction, Side, Supply, Valve,
};
use crate::physics::plumbing::{PipeSection, Section};

const P0: f64 = 101_325.0;
const GAMMA: f64 = 1.33;
const R: f64 = 287.0;
const AMBIENT: Ambient = Ambient {
    pressure: P0,
    temperature: 300.0,
};
const HOT: Fill = Fill {
    temperature: 900.0,
    burnt: 1.0,
};
const WARM: Fill = Fill {
    temperature: 500.0,
    burnt: 0.5,
};
const COLD: Fill = Fill {
    temperature: 300.0,
    burnt: 0.0,
};
const CYLINDER: ValveCylinder = ValveCylinder {
    pressure: 3.0e5,
    temperature: 1100.0,
    burned_fraction: 1.0,
};

fn gas() -> Gas {
    Ideal {
        gamma: GAMMA,
        gas_constant: R,
    }
    .into()
}

fn built_on(layout: &Layout, cylinders: usize, grid: Grid) -> Built {
    build(layout, cylinders, gas(), AMBIENT, grid).unwrap()
}

fn built(layout: &Layout, cylinders: usize) -> Built {
    built_on(layout, cylinders, Grid::default())
}

fn part(l: &Layout, name: &str) -> usize {
    l.parts.iter().position(|p| p.name == name).unwrap()
}

fn section(length: f64, diameter: f64) -> PipeSection {
    PipeSection::from_diameter(length, diameter, 800.0)
}

fn pipe(length: f64, diameter: f64, fill: Fill) -> Pipe {
    Pipe::new(section(length, diameter), fill)
}

/// Adds the end `name` on the pipe end `at`.
fn end(l: &mut Layout, name: &str, kind: Kind, at: &str) {
    l.add(name, kind);
    l.join(&format!("{name}.a"), at);
}

fn closed(l: &mut Layout, at: &str) {
    end(l, &format!("wall {at}"), Kind::Closed, at);
}

fn mouth(l: &mut Layout, at: &str) {
    let mouth = Mouth {
        flanged: false,
        entry_loss: 0.0,
        radiates: true,
    };
    end(l, &format!("mouth {at}"), Kind::Mouth(mouth), at);
}

/// A valve of cylinder 0 on the pipe end `at`.
fn valve(l: &mut Layout, port: usize, share: f64, at: &str) {
    let valve = Valve {
        cylinder: 0,
        side: Side::Exhaust,
        port,
        share,
    };
    end(l, &format!("valve {port}"), Kind::Valve(valve), at);
}

fn restriction(l: &mut Layout, name: &str, control: Control, from: &str, to: &str) {
    l.add(
        name,
        Kind::Restriction(Restriction {
            area: 5e-4,
            resistance: 1.5e4,
            control,
        }),
    );
    l.join(from, &format!("{name}.a"));
    l.join(&format!("{name}.b"), to);
}

/// A duct as the builder should make it, from its face areas.
fn hand_duct(length: f64, areas: &[f64], fill: Fill) -> GasDuct {
    let mut duct = GasDuct::new(length, areas, gas());
    duct.set_cfl(0.8);
    duct.fill(Primitive {
        density: P0 / (R * fill.temperature),
        velocity: 0.0,
        pressure: P0,
        burned_fraction: fill.burnt,
    });
    duct
}

/// The cells of a `length` on the default grid of 20 mm.
fn cells(length: f64) -> usize {
    ((length / 0.020).round() as usize).max(2)
}

/// Adds to `network` the duct of a straight [`pipe`].
fn hand_pipe(network: &mut GasNetwork, length: f64, diameter: f64, fill: Fill) -> usize {
    let areas = section(length, diameter).face_areas(cells(length));
    network.add_duct(hand_duct(length, &areas, fill))
}

/// Every number of the two networks, not only what a run would show.
#[track_caller]
fn same(built: &GasNetwork, by_hand: &GasNetwork) {
    let (built, by_hand) = (format!("{built:?}"), format!("{by_hand:?}"));
    let at = built
        .bytes()
        .zip(by_hand.bytes())
        .position(|(a, b)| a != b)
        .unwrap_or(built.len().min(by_hand.len()));
    let near = |s: &str| s[at.saturating_sub(80)..(at + 40).min(s.len())].to_string();
    assert!(
        built == by_hand,
        "networks differ: built `{}`, by hand `{}`",
        near(&built),
        near(&by_hand)
    );
}

/// Steps `built` for `duration` seconds, calling `each` with the time and the
/// substep's length after every substep.
fn run(built: &mut Built, duration: f64, mut each: impl FnMut(&Built, f64, f64)) {
    let mut time = 0.0;
    while time < duration {
        let h = built.network.advance(1.0e-5).unwrap();
        time += h;
        each(built, time, h);
    }
}

/// Mass flow out of the duct at an end [kg/s].
fn outflow(built: &Built, at: DuctEnd) -> f64 {
    let sign = if at.1 == End::Left { -1.0 } else { 1.0 };
    sign * built.network.end_flux(at).mass
}

/// What crossed the valves, mouths and supplies of a run [kg].
struct Tally {
    into: f64,
    /// Out through all mouths and supplies, net.
    out: f64,
    /// The most any one mouth had passed out at any time.
    heard: f64,
    held: f64,
    /// All that crossed, to scale the round-off by.
    crossed: f64,
}

/// Opens every valve of cylinder 0 onto [`CYLINDER`] for 2 ms of `duration`.
fn pulse(built: &mut Built, duration: f64) -> Tally {
    let valves = built.valves.clone();
    for v in valves.iter().filter(|v| v.cylinder == 0) {
        built.network.set_cylinder(v.id, CYLINDER);
        built.network.set_valve_area(v.id, 3.0e-4 * v.share);
    }
    let start = built.network.total_mass();
    let (mut into, mut out, mut crossed, mut heard) = (0.0, 0.0, 0.0, 0.0_f64);
    let mut through = vec![0.0; built.mouths.len()];
    let mut shut = false;
    let mut time = 0.0;
    while time < duration {
        let h = built.network.advance(1.0e-5).unwrap();
        time += h;
        for v in &valves {
            let m = h * built.network.valve_flow(v.id).mass;
            into += m;
            crossed += m.abs();
        }
        for (sum, mouth) in through.iter_mut().zip(&built.mouths) {
            let m = h * outflow(built, mouth.at);
            *sum += m;
            out += m;
            crossed += m.abs();
            heard = heard.max(*sum);
        }
        for supply in &built.supplies {
            let m = h * outflow(built, supply.at);
            out += m;
            crossed += m.abs();
        }
        if !shut && time >= 2.0e-3 {
            shut = true;
            for v in &valves {
                built.network.set_valve_area(v.id, 0.0);
            }
        }
    }
    let held = built.network.total_mass() - start;
    Tally {
        into,
        out,
        heard,
        held,
        crossed,
    }
}

#[track_caller]
fn keeps_mass(t: &Tally) {
    let lost = t.held - (t.into - t.out);
    assert!(t.into > 0.0, "nothing came in");
    assert!(
        lost.abs() < 1e-9 * t.crossed,
        "lost {lost} of {}",
        t.crossed
    );
}

#[test]
fn a_chamber_takes_its_ends_in_port_order() {
    // Pipes in the order x, y, z; on ports 3, 1 and 2, joined in the order 2,
    // 3, 1; y reaches the chamber by its `a`.
    let mut l = Layout::default();
    l.pipe("x", pipe(0.2, 0.030, HOT));
    l.pipe("y", pipe(0.3, 0.040, WARM));
    l.pipe("z", pipe(0.4, 0.050, COLD));
    l.chamber("box", 5e-4, 3);
    l.join("z.b", "box.2");
    l.join("box.3", "x.b");
    l.join("y.a", "box.1");
    closed(&mut l, "x.a");
    closed(&mut l, "y.b");
    closed(&mut l, "z.a");
    let built = built(&l, 1);

    let mut by_hand = GasNetwork::new(gas());
    let x = hand_pipe(&mut by_hand, 0.2, 0.030, HOT);
    let y = hand_pipe(&mut by_hand, 0.3, 0.040, WARM);
    let z = hand_pipe(&mut by_hand, 0.4, 0.050, COLD);
    by_hand.add_junction(5e-4, &[(y, End::Left), (z, End::Right), (x, End::Right)]);
    same(&built.network, &by_hand);
    let noted = BuiltChamber {
        part: part(&l, "box"),
        id: 0,
    };
    assert_eq!(built.chambers, [noted]);
}

#[test]
fn fittings_land_on_their_own_pipe() {
    let bent = PipeSection::from_sections(
        vec![
            Section::Straight {
                length: 0.1,
                diameter: 0.04,
            },
            Section::Bend {
                diameter: 0.04,
                radius: 0.08,
                angle_deg: 90.0,
                plane_deg: None,
            },
            Section::Straight {
                length: 0.1,
                diameter: 0.04,
            },
            Section::Bend {
                diameter: 0.04,
                radius: 0.06,
                angle_deg: 45.0,
                plane_deg: None,
            },
        ],
        800.0,
    )
    .unwrap();
    let mut fitted = Pipe::new(bent, HOT);
    fitted.packing_depth = Some(0.03);
    fitted.channel_diameter = Some(2e-3);
    let mut core = pipe(0.1, 0.09, HOT);
    core.channel_diameter = Some(1.1e-3);
    let mut l = Layout::default();
    l.pipe("plain", pipe(0.2, 0.04, HOT));
    l.pipe("fitted", fitted);
    l.pipe("core", core);
    for name in ["plain", "fitted", "core"] {
        closed(&mut l, &format!("{name}.a"));
        closed(&mut l, &format!("{name}.b"));
    }
    let built = built(&l, 1);

    let mut by_hand = GasNetwork::new(gas());
    hand_pipe(&mut by_hand, 0.2, 0.04, HOT);
    let n = cells(bent.length);
    let id = by_hand.add_duct(hand_duct(bent.length, &bent.face_areas(n), HOT));
    assert_eq!(bent.bends().len(), 2);
    for bend in bent.bends() {
        by_hand.add_bend(id, bend);
    }
    by_hand.add_lining(id, 0.03);
    by_hand.add_monolith(id, 2e-3);
    let id = hand_pipe(&mut by_hand, 0.1, 0.09, HOT);
    by_hand.add_monolith(id, 1.1e-3);
    same(&built.network, &by_hand);
}

#[test]
fn a_taper_runs_linearly_in_area() {
    let (length, a, b) = (0.3, 3.1e-3, 0.7e-3);
    let mut l = Layout::default();
    l.pipe("taper", Pipe::taper(length, a, b, 800.0, HOT));
    closed(&mut l, "taper.a");
    closed(&mut l, "taper.b");
    let built = built(&l, 1);

    let n = cells(length);
    // In this order, to the last bit.
    let faces: Vec<f64> = (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect();
    let duct = built.network.duct(0);
    assert_eq!(duct.cells(), n);
    assert_eq!(duct.face_area(End::Left), faces[0]);
    assert_eq!(duct.face_area(End::Right), faces[n]);
    for i in 0..n {
        assert_eq!(
            duct.cell_area(i),
            0.5 * (faces[i] + faces[i + 1]),
            "cell {i}"
        );
    }
    // Area linear in x holds L (a + b) / 2; a cone would hold
    // L (a + sqrt(ab) + b) / 3, 8 % less here.
    let mass = P0 / (R * 900.0) * length * 0.5 * (a + b);
    let got = duct.total_mass();
    assert!((got - mass).abs() < 1e-12 * mass, "{got} not {mass}");
    let bore = 2.0 * (0.5 * (a + b) / PI).sqrt();
    let got = built.ducts[0].bore;
    assert!((got - bore).abs() < 1e-12 * bore, "bore {got} not {bore}");
    let mut by_hand = GasNetwork::new(gas());
    by_hand.add_duct(hand_duct(length, &faces, HOT));
    same(&built.network, &by_hand);
}

#[test]
fn a_restriction_starts_at_its_opening_from_a_to_b() {
    // The pipe on `a` is the second duct.
    let controls = [
        (Control::Fixed(0.25), 1.25e-4),
        (Control::Throttle, 5e-4),
        (Control::Signal("flap".into()), 5e-4),
    ];
    for (control, throat) in controls {
        let mut l = Layout::default();
        l.pipe("after", pipe(0.3, 0.050, COLD));
        l.pipe("before", pipe(0.2, 0.040, WARM));
        restriction(&mut l, "plate", control.clone(), "before.b", "after.a");
        closed(&mut l, "before.a");
        closed(&mut l, "after.b");
        let built = built(&l, 1);

        let mut by_hand = GasNetwork::new(gas());
        let after = hand_pipe(&mut by_hand, 0.3, 0.050, COLD);
        let before = hand_pipe(&mut by_hand, 0.2, 0.040, WARM);
        let id = by_hand.add_restriction((before, End::Right), (after, End::Left));
        by_hand.set_restriction(id, throat, 1.5e4);
        same(&built.network, &by_hand);
        let noted = BuiltRestriction {
            part: part(&l, "plate"),
            name: "plate".into(),
            control,
            area: 5e-4,
            resistance: 1.5e4,
            id: 0,
        };
        assert_eq!(built.restrictions, [noted]);
    }
}

#[test]
fn a_supply_holds_its_state_without_radiation_or_loss() {
    let supply = Supply {
        pressure: P0 + 1000.0,
        temperature: 390.0,
    };
    // The supply is on the right end of the second duct.
    let mut l = Layout::default();
    l.pipe("plain", pipe(0.2, 0.04, HOT));
    closed(&mut l, "plain.a");
    closed(&mut l, "plain.b");
    l.pipe("pipe", pipe(1.0, 0.04, COLD));
    end(&mut l, "compressor", Kind::Supply(supply), "pipe.b");
    closed(&mut l, "pipe.a");
    let mut built = built(&l, 1);

    let mut by_hand = GasNetwork::new(gas());
    hand_pipe(&mut by_hand, 0.2, 0.04, HOT);
    let id = hand_pipe(&mut by_hand, 1.0, 0.04, COLD);
    by_hand.duct_mut(id).set_boundary(
        End::Right,
        Boundary::Open {
            pressure: supply.pressure,
            temperature: supply.temperature,
            burned_fraction: 0.0,
        },
    );
    same(&built.network, &by_hand);
    let noted = BuiltEnd {
        part: part(&l, "compressor"),
        at: (1, End::Right),
    };
    assert_eq!(built.supplies, [noted]);
    assert!(built.mouths.is_empty());

    // A wave at the supply's pressure runs in. It is at the middle after
    // 1.5 ms (c = 338 m/s) and at the wall only after 3 ms. The velocity head
    // at 1000 Pa is 4 Pa.
    run(&mut built, 2.2e-3, |_, _, _| {});
    let got = built.network.duct(1).cell(3 * cells(1.0) / 4).pressure;
    assert!((got - supply.pressure).abs() < 20.0, "{got}");
}

#[test]
fn two_pipes_join_in_the_order_written() {
    let mut l = Layout::default();
    l.pipe("first", pipe(0.2, 0.040, HOT));
    l.pipe("second", pipe(0.3, 0.050, WARM));
    l.join("second.a", "first.b");
    closed(&mut l, "first.a");
    closed(&mut l, "second.b");
    let built = built(&l, 1);

    let mut by_hand = GasNetwork::new(gas());
    let first = hand_pipe(&mut by_hand, 0.2, 0.040, HOT);
    let second = hand_pipe(&mut by_hand, 0.3, 0.050, WARM);
    by_hand.join((second, End::Left), (first, End::Right));
    same(&built.network, &by_hand);
}

/// Sets a pressure bump `a exp(-((x - at) / width)^2)` at rest and isentropic
/// on the gas in duct `id`.
fn bump(built: &mut Built, id: usize, a: f64, at: f64, width: f64) {
    let duct = built.network.duct_mut(id);
    for i in 0..duct.cells() {
        let x = (i as f64 + 0.5) * duct.dx();
        let mut w = duct.cell(i);
        let p = P0 + a * (-((x - at) / width).powi(2)).exp();
        w.density *= (p / w.pressure).powf(1.0 / GAMMA);
        w.pressure = p;
        duct.set_cell(i, w);
    }
}

#[test]
fn mouths_and_the_step_size_are_as_asked() {
    let flanged = Mouth {
        flanged: true,
        entry_loss: 0.5,
        radiates: true,
    };
    let silent = Mouth {
        flanged: false,
        entry_loss: 0.0,
        radiates: false,
    };
    let mut l = Layout::default();
    l.pipe("pipe", pipe(0.3, 0.04, HOT));
    end(&mut l, "silent", Kind::Mouth(silent), "pipe.a");
    end(&mut l, "flanged", Kind::Mouth(flanged), "pipe.b");
    let grid = Grid {
        cfl: 0.5,
        ..Grid::default()
    };
    let built = built_on(&l, 1, grid);

    let mut by_hand = GasNetwork::new(gas());
    let id = hand_pipe(&mut by_hand, 0.3, 0.04, HOT);
    let duct = by_hand.duct_mut(id);
    duct.set_cfl(0.5);
    for (end, mouth) in [(End::Left, silent), (End::Right, flanged)] {
        duct.set_boundary(
            end,
            Boundary::Open {
                pressure: AMBIENT.pressure,
                temperature: AMBIENT.temperature,
                burned_fraction: 0.0,
            },
        );
        if mouth.radiates {
            duct.set_radiation(end, mouth.flanged);
        }
        duct.set_inflow_loss(end, mouth.entry_loss);
    }
    same(&built.network, &by_hand);
    let noted = [("silent", End::Left), ("flanged", End::Right)].map(|(name, end)| BuiltEnd {
        part: part(&l, name),
        at: (0, end),
    });
    assert_eq!(built.mouths, noted);
}

/// A valve, a main run with a restriction and a bypass round it from one tee to
/// the other, and a mouth.
fn loop_with_bypass(opening: f64) -> Layout {
    let mut l = Layout::default();
    l.pipe("feed", pipe(0.3, 0.04, HOT));
    valve(&mut l, 0, 1.0, "feed.a");
    l.chamber("split", 2e-4, 3);
    l.join("feed.b", "split.1");
    l.chamber("meet", 2e-4, 3);
    for (run, port, control) in [
        ("main", 2, Control::Fixed(0.5)),
        ("bypass", 3, Control::Fixed(opening)),
    ] {
        let (before, after) = (format!("{run} before"), format!("{run} after"));
        l.pipe(&before, pipe(0.2, 0.03, HOT));
        l.pipe(&after, pipe(0.2, 0.03, HOT));
        l.join(&format!("split.{port}"), &format!("{before}.a"));
        restriction(
            &mut l,
            run,
            control,
            &format!("{before}.b"),
            &format!("{after}.a"),
        );
        l.join(&format!("{after}.b"), &format!("meet.{port}"));
    }
    l.pipe("tail", pipe(0.5, 0.04, HOT));
    l.join("meet.1", "tail.a");
    mouth(&mut l, "tail.b");
    l
}

#[test]
fn a_loop_keeps_mass_and_a_shut_bypass_passes_nothing() {
    for opening in [0.0, 1.0] {
        let l = loop_with_bypass(opening);
        let mut built = built(&l, 1);
        let before = built.duct_of(part(&l, "bypass before")).unwrap();
        let after = built.duct_of(part(&l, "bypass after")).unwrap();
        let chambers = [("split", 0), ("meet", 1)].map(|(name, id)| BuiltChamber {
            part: part(&l, name),
            id,
        });
        assert_eq!(built.chambers, chambers);
        let restrictions =
            [("main", 0.5, 0), ("bypass", opening, 1)].map(|(name, fixed, id)| BuiltRestriction {
                part: part(&l, name),
                name: name.into(),
                control: Control::Fixed(fixed),
                area: 5e-4,
                resistance: 1.5e4,
                id,
            });
        assert_eq!(built.restrictions, restrictions);
        keeps_mass(&pulse(&mut built, 8.0e-3));
        for id in 0..built.ducts.len() {
            let duct = built.network.duct(id);
            for i in 0..duct.cells() {
                let w = duct.cell(i);
                assert!(w.pressure.is_finite() && w.pressure > 0.0, "{w:?}");
                assert!(w.velocity.is_finite(), "{w:?}");
            }
        }
        // Once more, watching the two faces of the restriction.
        let mut built = self::built(&l, 1);
        built.network.set_cylinder(built.valves[0].id, CYLINDER);
        built.network.set_valve_area(built.valves[0].id, 3.0e-4);
        let mut most = 0.0_f64;
        run(&mut built, 4.0e-3, |built, _, _| {
            for at in [(before, End::Right), (after, End::Left)] {
                most = most.max(built.network.end_flux(at).mass.abs());
            }
        });
        if opening == 0.0 {
            assert_eq!(most, 0.0);
        } else {
            assert!(most > 1e-3, "{most}");
        }
    }
}

/// Builds a system, gives cylinder 0 one pulse and runs it for 12 ms, longer
/// than any way through takes. A mouth at rest passes exactly nothing, so 2 %
/// of the pulse's mass out of one is the pulse arriving.
#[track_caller]
fn keeps_mass_and_is_heard((layout, cylinders): (Layout, usize)) {
    let mut built = built(&layout, cylinders);
    let t = pulse(&mut built, 12.0e-3);
    keeps_mass(&t);
    assert!(t.heard > 0.02 * t.into, "{} of {}", t.heard, t.into);
}

#[test]
fn the_k20a_header_runs() {
    keeps_mass_and_is_heard(systems::k20a());
}

#[test]
fn the_engine_with_flaps_runs() {
    keeps_mass_and_is_heard(systems::flaps());
}

#[test]
fn the_twin_scroll_turbo_runs() {
    keeps_mass_and_is_heard(systems::turbo());
}

#[test]
fn the_v8_with_an_x_link_runs() {
    keeps_mass_and_is_heard(systems::s65());
}

#[test]
fn the_engine_with_two_throttles_runs() {
    keeps_mass_and_is_heard(systems::throttles());
}

#[test]
fn the_engine_with_recirculation_runs() {
    keeps_mass_and_is_heard(systems::recirculation());
}

/// The first merge of the K20A header is L = 0.385 m from the valve, and it
/// opens into more area, so a pressure pulse comes back from it inverted at
///
///   t = 2 L / c,  c = sqrt(gamma R T) = sqrt(1.33 * 287 * 900) = 586.12 m/s,
///
/// that is 1.3137 ms. A pulse 12 mm wide is set against the shut valve; it is
/// short beside the merge's chamber (V / (c sum A) = 0.11 ms), so the trough
/// at the valve keeps its place. Tolerance 1 % (13 us, 8 mm of path): cells of
/// 1 mm, and the chamber and the taper behind it move the trough under 0.2 %.
///
/// Primary 2 shares that merge, so the pulse passes into it, about 80 Pa.
/// Primaries 1 and 3 are 1.81 m = 3.09 ms away, and the run ends at 1.97 ms.
#[test]
fn the_k20a_merge_answers_after_2l_over_c() {
    let (l, cylinders) = systems::k20a();
    let grid = Grid {
        cell_length: 0.001,
        ..Grid::default()
    };
    let mut built = built_on(&l, cylinders, grid);
    let [id, paired, one, three] = [0, 2, 1, 3].map(|cylinder| {
        let name = format!("primary {cylinder}");
        built.duct_of(part(&l, &name)).unwrap()
    });
    bump(&mut built, id, 500.0, 0.0, 0.012);
    let expected = 2.0 * 0.385 / (GAMMA * R * 900.0).sqrt();
    let (mut trough, mut at) = (0.0, 0.0);
    let (mut passed, mut early) = (0.0_f64, [0.0_f64; 2]);
    run(&mut built, 1.5 * expected, |built, time, _| {
        let p = built.network.duct(id).cell(0).pressure - P0;
        if time > 0.5 * expected && p < trough {
            (trough, at) = (p, time);
        }
        passed = passed.max(built.network.duct(paired).cell(0).pressure - P0);
        for (most, id) in early.iter_mut().zip([one, three]) {
            *most = most.max((built.network.duct(id).cell(0).pressure - P0).abs());
        }
    });
    // A merge reflects a good part of what arrives.
    assert!(trough < -250.0, "{trough}");
    assert!(passed > 20.0, "{passed}");
    assert!(early.iter().all(|&most| most < 1.0), "{early:?}");
    assert!(
        (at - expected).abs() < 0.01 * expected,
        "came back at {} ms, not {} ms",
        at * 1e3,
        expected * 1e3
    );
}

/// A pipe with a bend and nothing else to fit: 90 degrees at 2 bores radius
/// after 0.1 m of straight loses the same as the duct given that bend by hand.
#[test]
fn a_bare_bent_pipe_gets_its_bend() {
    let bent = PipeSection::from_sections(
        vec![
            Section::Straight {
                length: 0.1,
                diameter: 0.04,
            },
            Section::Bend {
                diameter: 0.04,
                radius: 0.08,
                angle_deg: 90.0,
                plane_deg: None,
            },
        ],
        800.0,
    )
    .unwrap();
    let mut l = Layout::default();
    l.pipe("bent", Pipe::new(bent, HOT));
    closed(&mut l, "bent.a");
    closed(&mut l, "bent.b");
    let built = built(&l, 1);

    // 0.1 + 0.08 * pi / 2 = 0.22566 m, 11.3 cells of 20 mm, so 11. The bend
    // runs from 0.1 m to the end.
    let mut by_hand = GasNetwork::new(gas());
    let id = by_hand.add_duct(hand_duct(bent.length, &bent.face_areas(11), HOT));
    let bends = bent.bends();
    assert_eq!(bends.len(), 1);
    assert_eq!((bends[0].from, bends[0].to), (0.1, bent.length));
    by_hand.add_bend(id, bends[0]);
    same(&built.network, &by_hand);
}

#[test]
fn a_pipe_is_cut_into_the_nearest_number_of_cells() {
    // 0.205 / 0.020 = 10.25, so 10 cells; 0.215 / 0.020 = 10.75, so 11.
    for (length, cells) in [(0.205, 10), (0.215, 11)] {
        let mut l = Layout::default();
        l.pipe("pipe", pipe(length, 0.04, HOT));
        closed(&mut l, "pipe.a");
        closed(&mut l, "pipe.b");
        let built = built(&l, 1);
        assert_eq!(built.network.duct(0).cells(), cells, "{length} m");
    }
}
