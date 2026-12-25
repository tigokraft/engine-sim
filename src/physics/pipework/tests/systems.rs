//! Real arrangements written out. Lengths, bores and volumes are test values
//! unless a test says where one is from.

use std::f64::consts::PI;

use crate::physics::pipework::{
    Control, Fill, Kind, Layout, Mouth, Pipe, Restriction, Side, Supply, Valve,
};
use crate::physics::plumbing::{PipeSection, Section};

const HOT: Fill = Fill {
    temperature: 900.0,
    burnt: 1.0,
};
const COLD: Fill = Fill {
    temperature: 300.0,
    burnt: 0.0,
};
/// Cylinders 1 to 4 as positions in the firing order 1-3-4-2.
const INLINE_FOUR: [usize; 4] = [0, 3, 1, 2];

fn area(diameter: f64) -> f64 {
    PI * 0.25 * diameter * diameter
}

fn hot(length: f64, diameter: f64) -> Pipe {
    Pipe::new(PipeSection::from_diameter(length, diameter, 800.0), HOT)
}

fn cold(length: f64, diameter: f64) -> Pipe {
    Pipe::new(PipeSection::from_diameter(length, diameter, 320.0), COLD)
}

/// A collector's taper from `inlets` pipes of bore `from` to one of bore `to`.
fn taper(inlets: usize, from: f64, to: f64) -> Pipe {
    Pipe::taper(0.1, inlets as f64 * area(from), area(to), 750.0, HOT)
}

/// A valve on the pipe end `at`.
fn valve(l: &mut Layout, cylinder: usize, side: Side, port: usize, share: f64, at: &str) {
    let name = format!("{side:?} valve {cylinder}.{port}");
    l.add(
        &name,
        Kind::Valve(Valve {
            cylinder,
            side,
            port,
            share,
        }),
    );
    l.join(&format!("{name}.a"), at);
}

/// An open end on the pipe end `at`.
fn mouth(l: &mut Layout, name: &str, at: &str) {
    l.add(
        name,
        Kind::Mouth(Mouth {
            flanged: false,
            entry_loss: 0.0,
            radiates: true,
        }),
    );
    l.join(&format!("{name}.a"), at);
}

/// A restriction between the pipe ends `from` and `to`.
fn restriction(l: &mut Layout, name: &str, area: f64, control: Control, from: &str, to: &str) {
    l.add(
        name,
        Kind::Restriction(Restriction {
            area,
            resistance: 0.0,
            control,
        }),
    );
    l.join(from, &format!("{name}.a"));
    l.join(&format!("{name}.b"), to);
}

/// A runner from each cylinder's one intake valve to `plenum`'s ports from
/// `first` up.
fn runners(l: &mut Layout, cylinders: usize, plenum: &str, first: usize) {
    for cylinder in 0..cylinders {
        let runner = format!("runner {cylinder}");
        l.pipe(&runner, cold(0.3, 0.045));
        valve(l, cylinder, Side::Intake, 0, 1.0, &format!("{runner}.a"));
        l.join(
            &format!("{runner}.b"),
            &format!("{plenum}.{}", first + cylinder),
        );
    }
}

/// A primary from each of `cylinders` into a merge of bore `to`. Returns the
/// merge's outlet.
fn header(l: &mut Layout, name: &str, cylinders: &[usize], length: f64, to: f64) -> String {
    let merge = taper(cylinders.len(), 0.045, to);
    let (inlets, out) = l.merge(name, cylinders.len(), 4e-4, merge);
    for (&cylinder, inlet) in cylinders.iter().zip(inlets) {
        let primary = format!("primary {cylinder}");
        l.pipe(&primary, hot(length, 0.045));
        valve(l, cylinder, Side::Exhaust, 0, 1.0, &format!("{primary}.a"));
        l.join(&format!("{primary}.b"), &inlet);
    }
    out
}

/// K20A 4-2-1: primaries 45 x 385 mm, cylinders 1+4 and 2+3 paired;
/// secondaries 50 x 420 mm; then 55 to 60 mm over 325 mm.
pub(super) fn k20a() -> (Layout, usize) {
    let mut l = Layout::default();
    let [one, two, three, four] = INLINE_FOUR;
    let (ends, last) = l.merge("2-1", 2, 4e-4, taper(2, 0.050, 0.055));
    for ((name, pair), end) in [("1-4", [one, four]), ("2-3", [two, three])]
        .into_iter()
        .zip(ends)
    {
        let out = header(&mut l, name, &pair, 0.385, 0.050);
        let secondary = format!("secondary {name}");
        l.pipe(&secondary, hot(0.420, 0.050));
        l.join(&out, &format!("{secondary}.a"));
        l.join(&format!("{secondary}.b"), &end);
    }
    let cone = Section::Cone {
        length: 0.325,
        inlet: 0.055,
        outlet: 0.060,
    };
    let section = PipeSection::from_sections(vec![cone], 600.0).unwrap();
    l.pipe("tail", Pipe::new(section, HOT));
    l.join(&last, "tail.a");
    mouth(&mut l, "mouth", "tail.b");
    (l, 4)
}

#[test]
fn k20a_header() {
    let (l, cylinders) = k20a();
    assert_eq!(l.check(cylinders), Ok(()));
}

/// 4A-GE: two runners a cylinder, one of each behind a flap.
pub(super) fn flaps() -> (Layout, usize) {
    let mut l = Layout::default();
    l.chamber("plenum", 3e-3, 9);
    for cylinder in 0..4 {
        let open = format!("open runner {cylinder}");
        l.pipe(&open, cold(0.4, 0.032));
        valve(&mut l, cylinder, Side::Intake, 0, 0.5, &format!("{open}.a"));
        l.join(
            &format!("{open}.b"),
            &format!("plenum.{}", 2 * cylinder + 1),
        );

        let (near, far) = (
            format!("flap runner {cylinder} low"),
            format!("flap runner {cylinder} high"),
        );
        l.pipe(&near, cold(0.1, 0.032));
        l.pipe(&far, cold(0.3, 0.032));
        valve(&mut l, cylinder, Side::Intake, 1, 0.5, &format!("{near}.a"));
        restriction(
            &mut l,
            &format!("flap {cylinder}"),
            area(0.032),
            Control::Signal("tvis".into()),
            &format!("{near}.b"),
            &format!("{far}.a"),
        );
        l.join(&format!("{far}.b"), &format!("plenum.{}", 2 * cylinder + 2));
    }
    l.pipe("inlet", cold(0.3, 0.060));
    l.pipe("neck", cold(0.1, 0.060));
    mouth(&mut l, "mouth", "inlet.a");
    restriction(
        &mut l,
        "throttle",
        area(0.055),
        Control::Throttle,
        "inlet.b",
        "neck.a",
    );
    l.join("neck.b", "plenum.9");
    (l, 4)
}

#[test]
fn two_runners_a_cylinder_with_flaps() {
    let (l, cylinders) = flaps();
    assert_eq!(l.check(cylinders), Ok(()));
}

/// A four on a twin-scroll turbine with a wastegate from each scroll, and its
/// charge side from the compressor through a cooler.
pub(super) fn turbo() -> (Layout, usize) {
    let mut l = Layout::default();
    let [one, two, three, four] = INLINE_FOUR;
    // Two throats, two bypasses and the downpipe.
    l.chamber("turbine out", 8e-4, 5);
    for (scroll, pair, port) in [(1, [one, four], 1), (2, [two, three], 2)] {
        let out = header(&mut l, &format!("scroll {scroll}"), &pair, 0.25, 0.045);
        let tee = format!("tee {scroll}");
        l.chamber(&tee, 1e-4, 3);
        l.join(&out, &format!("{tee}.1"));
        let [into, from] = l.throat(&format!("turbine {scroll}"), 0.04, 5e-4, 900.0, HOT);
        l.join(&format!("{tee}.2"), &into);
        l.join(&from, &format!("turbine out.{port}"));

        let (before, after) = (format!("bypass {scroll}"), format!("return {scroll}"));
        l.pipe(&before, hot(0.08, 0.035));
        l.pipe(&after, hot(0.08, 0.035));
        l.join(&format!("{tee}.3"), &format!("{before}.a"));
        restriction(
            &mut l,
            &format!("wastegate {scroll}"),
            area(0.030),
            Control::Signal("wastegate".into()),
            &format!("{before}.b"),
            &format!("{after}.a"),
        );
        l.join(&format!("{after}.b"), &format!("turbine out.{}", port + 2));
    }
    l.pipe("downpipe", hot(1.5, 0.070));
    l.join("turbine out.5", "downpipe.a");
    mouth(&mut l, "mouth", "downpipe.b");

    l.add(
        "compressor",
        Kind::Supply(Supply {
            pressure: 2.0e5,
            temperature: 390.0,
        }),
    );
    l.pipe("hot side", cold(0.6, 0.060));
    l.join("compressor.a", "hot side.a");
    let mut core = cold(0.25, 0.090);
    core.channel_diameter = Some(3e-3);
    let [into, from] = l.catalyst("cooler", area(0.060), 0.08, area(0.140), core);
    l.join("hot side.b", &into);
    l.pipe("cold side", cold(0.6, 0.060));
    l.join(&from, "cold side.a");
    l.chamber("plenum", 3e-3, 5);
    l.join("cold side.b", "plenum.1");
    runners(&mut l, 4, "plenum", 2);
    (l, 4)
}

#[test]
fn twin_scroll_turbo_four() {
    let (l, cylinders) = turbo();
    assert_eq!(l.check(cylinders), Ok(()));
}

/// S65: a V8 with an X link behind the catalysts and a packed silencer a bank.
pub(super) fn s65() -> (Layout, usize) {
    // Firing order 1-5-4-8-7-2-6-3: cylinders 1 to 4 and 5 to 8.
    let banks = [[0, 5, 7, 2], [1, 6, 4, 3]];
    let mut l = Layout::default();
    let runs = l.link("x", hot(0.08, 0.055), 2e-4);
    for (bank, (cylinders, [before, after])) in banks.iter().zip(runs).enumerate() {
        let out = header(&mut l, &format!("bank {bank}"), cylinders, 0.45, 0.065);
        let mut substrate = hot(0.12, 0.090);
        substrate.channel_diameter = Some(1.1e-3);
        let [into, from] = l.catalyst(
            &format!("catalyst {bank}"),
            area(0.065),
            0.07,
            area(0.110),
            substrate,
        );
        l.join(&out, &into);
        l.join(&from, &before);
        let mut silencer = hot(0.5, 0.065);
        silencer.packing_depth = Some(0.04);
        let (packed, tail) = (format!("silencer {bank}"), format!("tail {bank}"));
        l.pipe(&packed, silencer);
        l.pipe(&tail, hot(0.4, 0.065));
        l.join(&after, &format!("{packed}.a"));
        l.join(&format!("{packed}.b"), &format!("{tail}.a"));
        mouth(&mut l, &format!("mouth {bank}"), &format!("{tail}.b"));
    }
    (l, 8)
}

#[test]
fn s65_v8_with_x_link() {
    let (l, cylinders) = s65();
    assert_eq!(l.check(cylinders), Ok(()));
}

pub(super) fn throttles() -> (Layout, usize) {
    let mut l = Layout::default();
    l.chamber("plenum", 4e-3, 6);
    for (name, bore, port) in [("small", 0.040, 1), ("large", 0.065, 2)] {
        let (inlet, neck) = (format!("{name} inlet"), format!("{name} neck"));
        l.pipe(&inlet, cold(0.3, bore));
        l.pipe(&neck, cold(0.08, bore));
        mouth(&mut l, &format!("{name} mouth"), &format!("{inlet}.a"));
        restriction(
            &mut l,
            &format!("{name} throttle"),
            area(bore),
            Control::Throttle,
            &format!("{inlet}.b"),
            &format!("{neck}.a"),
        );
        l.join(&format!("{neck}.b"), &format!("plenum.{port}"));
    }
    runners(&mut l, 4, "plenum", 3);
    (l, 4)
}

#[test]
fn two_throttles_into_one_plenum() {
    let (l, cylinders) = throttles();
    assert_eq!(l.check(cylinders), Ok(()));
}

/// Both sides of a four, joined by a recirculation pipe with a valve.
pub(super) fn recirculation() -> (Layout, usize) {
    let mut l = Layout::default();
    let out = header(&mut l, "header", &INLINE_FOUR, 0.4, 0.055);
    l.chamber("tap", 2e-4, 3);
    l.join(&out, "tap.1");
    l.pipe("tail", hot(2.0, 0.055));
    l.join("tap.2", "tail.a");
    mouth(&mut l, "tail mouth", "tail.b");

    l.chamber("plenum", 3e-3, 6);
    l.pipe("inlet", cold(0.3, 0.060));
    l.pipe("neck", cold(0.1, 0.060));
    mouth(&mut l, "inlet mouth", "inlet.a");
    restriction(
        &mut l,
        "throttle",
        area(0.060),
        Control::Throttle,
        "inlet.b",
        "neck.a",
    );
    l.join("neck.b", "plenum.1");
    runners(&mut l, 4, "plenum", 3);

    l.pipe("egr take", hot(0.2, 0.025));
    l.pipe("egr feed", hot(0.2, 0.025));
    l.join("tap.3", "egr take.a");
    restriction(
        &mut l,
        "egr valve",
        area(0.022),
        Control::Signal("egr".into()),
        "egr take.b",
        "egr feed.a",
    );
    l.join("egr feed.b", "plenum.2");
    (l, 4)
}

#[test]
fn both_sides_joined_by_a_recirculation_pipe() {
    let (l, cylinders) = recirculation();
    assert_eq!(l.check(cylinders), Ok(()));
}
