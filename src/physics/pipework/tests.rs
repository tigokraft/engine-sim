mod builder;
mod check;
mod shorthand;
mod systems;
mod thin;

use crate::physics::pipework::*;
use crate::physics::plumbing::PipeSection;

#[test]
fn a_port_splits_at_its_last_dot() {
    let port = Port::from("x.y/pipe.a");
    assert_eq!((port.part.as_str(), port.port.as_str()), ("x.y/pipe", "a"));
}

#[test]
fn a_chamber_numbers_its_ports() {
    let chamber = Kind::Chamber {
        volume: 1e-3,
        ports: 3,
    };
    assert_eq!(chamber.ports(), ["1", "2", "3"]);
}

#[test]
fn a_pipe_keeps_its_section_wall_temperature() {
    let section = PipeSection::from_diameter(0.4, 0.045, 850.0);
    let pipe = Pipe::new(
        section,
        Fill {
            temperature: 900.0,
            burnt: 1.0,
        },
    );
    assert_eq!(pipe.wall_temperature, 850.0);
}
