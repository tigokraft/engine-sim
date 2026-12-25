use crate::physics::pipework::{
    Control, Fill, Kind, Layout, Mouth, Pipe, Profile, Restriction, Side, Supply, Valve,
};
use crate::physics::plumbing::{PipeSection, Section};

fn short() -> Pipe {
    let section = PipeSection::from_diameter(0.3, 0.04, 600.0);
    Pipe::new(
        section,
        Fill {
            temperature: 600.0,
            burnt: 1.0,
        },
    )
}

fn valve(cylinder: usize, side: Side, share: f64) -> Kind {
    Kind::Valve(Valve {
        cylinder,
        side,
        port: 0,
        share,
    })
}

fn mouth() -> Kind {
    Kind::Mouth(Mouth {
        flanged: false,
        entry_loss: 0.0,
        radiates: true,
    })
}

fn restriction(control: Control) -> Kind {
    Kind::Restriction(Restriction {
        area: 1e-3,
        resistance: 0.0,
        control,
    })
}

/// A valve, a pipe and a mouth.
fn plain() -> Layout {
    let mut l = Layout::default();
    l.add("valve", valve(0, Side::Exhaust, 1.0));
    l.pipe("pipe", short());
    l.add("mouth", mouth());
    l.join("valve.a", "pipe.a");
    l.join("pipe.b", "mouth.a");
    l
}

#[track_caller]
fn refused(l: &Layout, words: &str) {
    let why = l.check(1).unwrap_err();
    assert!(why.contains(words), "{why}");
}

fn with(name: &str, kind: Kind) -> Layout {
    let mut l = plain();
    let at = l.parts.iter().position(|p| p.name == name).unwrap();
    l.parts[at].kind = kind;
    l
}

#[test]
fn a_valve_a_pipe_and_a_mouth_pass() {
    assert_eq!(plain().check(1), Ok(()));
}

#[test]
fn a_port_joined_twice_is_refused() {
    let mut l = plain();
    l.pipe("other", short());
    l.join("other.a", "pipe.b");
    refused(&l, "pipe.b: joined twice");
}

#[test]
fn a_port_left_open_is_refused() {
    let mut l = plain();
    l.pipe("other", short());
    refused(&l, "other.a: left open");
}

#[test]
fn an_unknown_part_is_refused() {
    let mut l = plain();
    l.join("ghost.a", "pipe.b");
    refused(&l, "ghost.a: no such part");
}

#[test]
fn an_unknown_port_is_refused() {
    let mut l = plain();
    l.join("pipe.c", "mouth.a");
    refused(&l, "pipe.c: no such port");
}

#[test]
fn an_unknown_cylinder_is_refused() {
    refused(
        &with("valve", valve(1, Side::Exhaust, 1.0)),
        "valve: unknown cylinder 1",
    );
}

#[test]
fn an_empty_name_is_refused() {
    let mut l = plain();
    l.pipe("", short());
    refused(&l, "no name");
    refused(
        &with("pipe", restriction(Control::Signal(String::new()))),
        "no name",
    );
}

#[test]
fn a_duplicate_name_is_refused() {
    let mut l = plain();
    l.pipe("pipe", short());
    refused(&l, "pipe: two parts");
}

#[test]
fn a_size_that_is_not_above_zero_is_refused() {
    for length in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let mut bad = short();
        bad.profile = Profile::Taper {
            length,
            area_a: 1e-3,
            area_b: 1e-3,
        };
        refused(&with("pipe", Kind::Pipe(bad)), "pipe: length");
    }
    let mut bad = short();
    bad.packing_depth = Some(0.0);
    refused(&with("pipe", Kind::Pipe(bad)), "pipe: packing depth");
    let chamber = |volume, ports| Kind::Chamber { volume, ports };
    refused(&with("pipe", chamber(0.0, 2)), "pipe: volume");
    refused(&with("pipe", chamber(1e-3, 1)), "at least 2 ports");
    let supply = Kind::Supply(Supply {
        pressure: -1.0,
        temperature: 300.0,
    });
    refused(&with("mouth", supply), "mouth: pressure");
    refused(&with("valve", valve(0, Side::Exhaust, 0.0)), "valve: share");
}

#[test]
fn an_opening_outside_0_to_1_is_refused() {
    for opening in [-0.1, 1.1, f64::NAN] {
        let l = with("pipe", restriction(Control::Fixed(opening)));
        refused(&l, "pipe: opening");
    }
}

#[test]
fn a_loss_below_zero_is_refused() {
    let resistance = Kind::Restriction(Restriction {
        area: 1e-3,
        resistance: -1.0,
        control: Control::Fixed(1.0),
    });
    refused(&with("pipe", resistance), "resistance");
    let loss = Kind::Mouth(Mouth {
        flanged: false,
        entry_loss: -1.0,
        radiates: true,
    });
    refused(&with("mouth", loss), "entry loss");
    let unknown = Kind::Mouth(Mouth {
        flanged: false,
        entry_loss: f64::NAN,
        radiates: true,
    });
    refused(&with("mouth", unknown), "entry loss");
}

#[test]
fn a_chamber_with_two_ports_passes() {
    let mut l = Layout::default();
    l.add("valve", valve(0, Side::Exhaust, 1.0));
    l.pipe("pipe", short());
    l.add(
        "chamber",
        Kind::Chamber {
            volume: 1e-3,
            ports: 2,
        },
    );
    l.pipe("tail", short());
    l.add("mouth", mouth());
    l.join("valve.a", "pipe.a");
    l.join("pipe.b", "chamber.1");
    l.join("chamber.2", "tail.a");
    l.join("tail.b", "mouth.a");
    assert_eq!(l.check(1), Ok(()));
}

#[test]
fn valve_shares_that_do_not_add_to_1_are_refused() {
    refused(
        &with("valve", valve(0, Side::Exhaust, 0.5)),
        "add up to 0.5",
    );
}

#[test]
fn two_valve_ends_on_one_port_are_refused() {
    let mut l = plain();
    l.parts[0].kind = valve(0, Side::Exhaust, 0.5);
    l.add("twin", valve(0, Side::Exhaust, 0.5));
    l.pipe("other", short());
    l.add("out", mouth());
    l.join("twin.a", "other.a");
    l.join("other.b", "out.a");
    refused(&l, "twin: a second Exhaust valve 0 on cylinder 0");
}

#[test]
fn a_valve_with_no_way_out_is_refused() {
    refused(&with("mouth", Kind::Closed), "valve: no way");

    let mut shut = plain();
    shut.joins.pop();
    shut.add("flap", restriction(Control::Fixed(0.0)));
    shut.pipe("tail", short());
    shut.join("pipe.b", "flap.a");
    shut.join("flap.b", "tail.a");
    shut.join("tail.b", "mouth.a");
    refused(&shut, "valve: no way");
}

#[test]
fn two_parts_that_are_not_pipes_cannot_be_joined() {
    let mut l = plain();
    l.add("cap", Kind::Closed);
    l.add("flap", restriction(Control::Throttle));
    l.join("flap.a", "cap.a");
    refused(&l, "flap.a and cap.a: neither is a pipe");
}

#[test]
fn a_pipe_joined_to_itself_is_refused() {
    let mut l = plain();
    l.pipe("ring", short());
    l.join("ring.a", "ring.b");
    refused(&l, "ring: joined to itself");
}

#[test]
fn loops_pass() {
    let mut l = plain();
    l.joins.pop();
    l.chamber("split", 1e-4, 3);
    l.chamber("merge", 1e-4, 3);
    l.pipe("left", short());
    l.pipe("right", short());
    l.pipe("tail", short());
    l.join("pipe.b", "split.1");
    l.join("split.2", "left.a");
    l.join("split.3", "right.a");
    l.join("left.b", "merge.1");
    l.join("right.b", "merge.2");
    l.join("merge.3", "tail.a");
    l.join("tail.b", "mouth.a");
    assert_eq!(l.check(1), Ok(()));
}

#[test]
fn a_layout_without_cylinders_passes() {
    let mut l = Layout::default();
    l.add("in", mouth());
    l.pipe("pipe", short());
    l.add("end", Kind::Closed);
    l.join("in.a", "pipe.a");
    l.join("pipe.b", "end.a");
    assert_eq!(l.check(0), Ok(()));
}

#[test]
fn both_sides_in_one_layout_pass() {
    let mut l = plain();
    l.add("in valve", valve(0, Side::Intake, 1.0));
    l.pipe("runner", short());
    l.add("in mouth", mouth());
    l.join("in valve.a", "runner.a");
    l.join("runner.b", "in mouth.a");
    assert_eq!(l.check(1), Ok(()));
}

/// `b - a` for a = 1 and b = 1e-17 rounds to -1, since b is under half the
/// spacing of numbers just below 1 (5.6e-17), so the last face is 1 - 1 = 0.
/// At b = 1e-12 the same sum keeps 1e-12.
#[test]
fn a_taper_or_cone_that_closes_is_refused() {
    let taper = |area_b| {
        let mut pipe = short();
        pipe.profile = Profile::Taper {
            length: 0.3,
            area_a: 1.0,
            area_b,
        };
        with("pipe", Kind::Pipe(pipe))
    };
    refused(&taper(1e-17), "pipe: area at b");
    assert_eq!(taper(1e-12).check(1), Ok(()));
    // The same for the bores of a cone.
    let cone = PipeSection::from_sections(
        vec![Section::Cone {
            length: 0.3,
            inlet: 1.0,
            outlet: 1e-17,
        }],
        600.0,
    )
    .unwrap();
    let mut pipe = short();
    pipe.profile = Pipe::new(cone, pipe.fill).profile;
    refused(&with("pipe", Kind::Pipe(pipe)), "pipe: a cone");
}
