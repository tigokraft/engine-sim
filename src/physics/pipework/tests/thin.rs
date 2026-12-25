//! A valve, one pipe and a mouth, from layout to running network.

use crate::physics::gas_duct::Ideal;
use crate::physics::gas_valve::ValveCylinder;
use crate::physics::pipework::build::{build, Ambient, Grid};
use crate::physics::pipework::{Fill, Kind, Layout, Mouth, Pipe, Side, Valve};
use crate::physics::plumbing::PipeSection;

#[test]
fn a_pulse_leaves_the_mouth_and_mass_is_kept() {
    let gas = Ideal {
        gamma: 1.33,
        gas_constant: 287.0,
    };
    let ambient = Ambient {
        pressure: 101_325.0,
        temperature: 300.0,
    };
    let fill = Fill {
        temperature: 900.0,
        burnt: 1.0,
    };
    let mut layout = Layout::default();
    layout.add(
        "valve",
        Kind::Valve(Valve {
            cylinder: 0,
            side: Side::Exhaust,
            port: 0,
            share: 1.0,
        }),
    );
    layout.pipe(
        "pipe",
        Pipe::new(PipeSection::from_diameter(1.0, 0.04, 800.0), fill),
    );
    layout.add(
        "mouth",
        Kind::Mouth(Mouth {
            flanged: false,
            entry_loss: 0.0,
            radiates: true,
        }),
    );
    layout.join("valve.a", "pipe.a");
    layout.join("pipe.b", "mouth.a");

    let mut built = build(&layout, 1, gas, ambient, Grid::default()).unwrap();
    let (valve, mouth) = (built.valves[0].id, built.mouths[0].at);
    let start = built.network.total_mass();
    let cylinder = ValveCylinder {
        pressure: 3.0e5,
        temperature: 1100.0,
        burned_fraction: 1.0,
    };
    built.network.set_cylinder(valve, cylinder);

    let (mut time, mut into, mut out, mut early) = (0.0, 0.0, 0.0, 0.0);
    while time < 6.0e-3 {
        let area = if time < 2.0e-3 { 3.0e-4 } else { 0.0 };
        built.network.set_valve_area(valve, area);
        let h = built.network.advance(1.0e-5).unwrap();
        time += h;
        into += h * built.network.valve_flow(valve).mass;
        out += h * built.network.end_flux(mouth).mass;
        // Sound at 900 K needs 1.7 ms for the metre.
        if time < 1.0e-3 {
            early = out;
        }
    }
    assert!(into > 0.0);
    assert!(
        early.abs() < 1e-3 * into,
        "left before it could arrive: {early}"
    );
    assert!(out > 0.3 * into, "out {out} of {into}");
    let held = built.network.total_mass() - start;
    assert!((held - (into - out)).abs() < 1e-9 * into, "{held}");
}
