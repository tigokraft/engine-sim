use crate::materials::Wall;
use crate::physics::pipework::{Fill, Kind, Layout, Pipe, Profile};

const FILL: Fill = Fill {
    temperature: 600.0,
    burnt: 1.0,
};

/// A pipe told apart by its length.
fn pipe(length: f64) -> Pipe {
    Pipe::taper(length, 1e-3, 1e-3, 600.0, FILL)
}

/// Each part as its name and what it is.
fn parts(l: &Layout) -> Vec<String> {
    l.parts
        .iter()
        .map(|p| {
            let what = match &p.kind {
                Kind::Pipe(Pipe {
                    profile: Profile::Taper { length, .. },
                    ..
                }) => format!("pipe {length}"),
                Kind::Chamber { volume, ports } => format!("chamber {volume} of {ports}"),
                Kind::Closed => "closed".into(),
                other => format!("{other:?}"),
            };
            format!("{}: {what}", p.name)
        })
        .collect()
}

fn joins(l: &Layout) -> Vec<String> {
    l.joins
        .iter()
        .map(|[a, b]| format!("{}.{} {}.{}", a.part, a.port, b.part, b.port))
        .collect()
}

#[test]
fn a_merge_is_a_chamber_and_a_taper() {
    let mut l = Layout::default();
    let (inlets, outlet) = l.merge("m", 2, 0.5, pipe(0.1));
    assert_eq!(
        parts(&l),
        ["m/chamber: chamber 0.5 of 3", "m/taper: pipe 0.1"]
    );
    assert_eq!(joins(&l), ["m/chamber.3 m/taper.a"]);
    assert_eq!(inlets, ["m/chamber.1", "m/chamber.2"]);
    assert_eq!(outlet, "m/taper.b");
}

#[test]
fn a_link_is_two_tees_and_a_pipe() {
    let mut l = Layout::default();
    let runs = l.link("x", pipe(0.1), 0.5);
    assert_eq!(
        parts(&l),
        [
            "x/pipe: pipe 0.1",
            "x/tee1: chamber 0.5 of 3",
            "x/tee2: chamber 0.5 of 3"
        ]
    );
    assert_eq!(joins(&l), ["x/tee1.3 x/pipe.a", "x/tee2.3 x/pipe.b"]);
    assert_eq!(runs, [["x/tee1.1", "x/tee1.2"], ["x/tee2.1", "x/tee2.2"]]);
}

#[test]
fn an_expansion_chamber_is_a_wide_pipe_and_its_outlet() {
    let mut l = Layout::default();
    let ends = l.expansion_chamber("e", pipe(0.3), pipe(0.1));
    assert_eq!(parts(&l), ["e/chamber: pipe 0.3", "e/outlet: pipe 0.1"]);
    assert_eq!(joins(&l), ["e/chamber.b e/outlet.a"]);
    assert_eq!(ends, ["e/chamber.a", "e/outlet.b"]);
}

#[test]
fn a_side_stub_is_a_tee_a_pipe_and_a_closed_end() {
    let mut l = Layout::default();
    let run = l.side_stub("s", pipe(0.4), 0.5);
    assert_eq!(
        parts(&l),
        [
            "s/tee: chamber 0.5 of 3",
            "s/stub: pipe 0.4",
            "s/end: closed"
        ]
    );
    assert_eq!(joins(&l), ["s/tee.3 s/stub.a", "s/stub.b s/end.a"]);
    assert_eq!(run, ["s/tee.1", "s/tee.2"]);
}

#[test]
fn a_helmholtz_is_a_tee_a_neck_and_a_closed_cavity() {
    let mut l = Layout::default();
    let run = l.helmholtz("h", pipe(0.05), pipe(0.2), 0.5);
    assert_eq!(
        parts(&l),
        [
            "h/tee: chamber 0.5 of 3",
            "h/neck: pipe 0.05",
            "h/cavity: pipe 0.2",
            "h/end: closed"
        ]
    );
    assert_eq!(
        joins(&l),
        [
            "h/tee.3 h/neck.a",
            "h/neck.b h/cavity.a",
            "h/cavity.b h/end.a"
        ]
    );
    assert_eq!(run, ["h/tee.1", "h/tee.2"]);
}

#[test]
fn a_catalyst_is_a_substrate_between_two_cones() {
    let mut l = Layout::default();
    let mut substrate = pipe(0.1);
    substrate.channel_diameter = Some(1e-3);
    let wall = Some(Wall {
        thickness: 0.003,
        ..Wall::standard()
    });
    substrate.wall = wall;
    // Apart from the fill's 600 K, so that the cones cannot swap the two.
    substrate.wall_temperature = 700.0;
    let ends = l.catalyst("c", 2e-3, 0.08, 9e-3, substrate);
    assert_eq!(l.parts.len(), 3);
    let cone = |a, b| {
        Kind::Pipe(Pipe {
            wall,
            ..Pipe::taper(0.08, a, b, 700.0, FILL)
        })
    };
    assert_eq!(l.parts[0].kind, cone(2e-3, 9e-3));
    assert_eq!(l.parts[1].kind, Kind::Pipe(substrate));
    assert_eq!(l.parts[2].kind, cone(9e-3, 2e-3));
    assert_eq!(
        joins(&l),
        ["c/front.b c/substrate.a", "c/substrate.b c/back.a"]
    );
    assert_eq!(ends, ["c/front.a", "c/back.b"]);
}

#[test]
fn a_muffler_is_tubes_into_a_body_between_two_chambers() {
    let mut l = Layout::default();
    let (inlets, outlets) = l.muffler("m", (2, pipe(0.2)), pipe(0.5), (1, pipe(0.3)), 0.5);
    assert_eq!(
        parts(&l),
        [
            "m/body: pipe 0.5",
            "m/inlet end: chamber 0.5 of 3",
            "m/inlet1: pipe 0.2",
            "m/inlet2: pipe 0.2",
            "m/outlet end: chamber 0.5 of 2",
            "m/outlet1: pipe 0.3",
        ]
    );
    assert_eq!(
        joins(&l),
        [
            "m/inlet end.3 m/body.a",
            "m/inlet1.b m/inlet end.1",
            "m/inlet2.b m/inlet end.2",
            "m/outlet end.2 m/body.b",
            "m/outlet1.a m/outlet end.1",
        ]
    );
    assert_eq!(inlets, ["m/inlet1.a", "m/inlet2.a"]);
    assert_eq!(outlets, ["m/outlet1.b"]);
}

#[test]
fn a_throat_is_one_narrow_pipe() {
    let mut l = Layout::default();
    let ends = l.throat("t", 0.04, 6e-4, 900.0, FILL);
    assert_eq!(
        l.parts[0].kind,
        Kind::Pipe(Pipe::taper(0.04, 6e-4, 6e-4, 900.0, FILL))
    );
    assert_eq!((l.parts.len(), l.joins.len()), (1, 0));
    assert_eq!(ends, ["t/throat.a", "t/throat.b"]);
}
