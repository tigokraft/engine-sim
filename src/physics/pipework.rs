//! One network of pipes: named parts and the joins between their ports [SI].
//!
//! A join has no direction, and nothing here assumes which way the gas goes.
//! Loops are allowed. A pipe end joins a pipe end or a port of anything else;
//! two parts that are not pipes cannot be joined, since only duct ends can be
//! connected. A throttle body or a valve port has a length anyway.
//!
//! A port is written `part.port`. The ports of a pipe and of a restriction are
//! `a` and `b`, which only name the two ends (the duct's left and right). Those
//! of a chamber are `1`, `2` and up. An end has the one port `a`.

use crate::materials::Wall;
use crate::physics::plumbing::{PipeSection, Shape};

/// The gas a pipe starts filled with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fill {
    /// [K].
    pub temperature: f64,
    /// Burnt-gas mass fraction [-].
    pub burnt: f64,
}

/// How a pipe's flow area runs from `a` to `b`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Profile {
    /// The geometry of a [`PipeSection`]: its length, mean area and sections,
    /// the first section at `a`.
    Section {
        length: f64,
        area: f64,
        shape: Shape,
    },
    /// The area (not the bore, as in a cone) runs linearly between the two.
    Taper {
        length: f64,
        area_a: f64,
        area_b: f64,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pipe {
    pub profile: Profile,
    /// Radial depth of packing round a perforated wall [m].
    pub packing_depth: Option<f64>,
    /// Makes it a monolith of channels this wide [m].
    pub channel_diameter: Option<f64>,
    /// Its wall, where stated; else [`Wall::standard`].
    pub wall: Option<Wall>,
    /// [K].
    pub wall_temperature: f64,
    pub fill: Fill,
}

impl Pipe {
    /// A bare pipe of `section`'s geometry, wall and wall temperature.
    pub fn new(section: PipeSection, fill: Fill) -> Self {
        Self {
            profile: Profile::Section {
                length: section.length,
                area: section.area,
                shape: section.shape,
            },
            packing_depth: None,
            channel_diameter: None,
            wall: section.wall,
            wall_temperature: section.wall_temperature,
            fill,
        }
    }

    pub fn taper(length: f64, area_a: f64, area_b: f64, wall_temperature: f64, fill: Fill) -> Self {
        Self {
            profile: Profile::Taper {
                length,
                area_a,
                area_b,
            },
            packing_depth: None,
            channel_diameter: None,
            wall: None,
            wall_temperature,
            fill,
        }
    }
}

/// What sets how far a restriction is open.
#[derive(Debug, Clone, PartialEq)]
pub enum Control {
    /// Held at this opening, 0 shut to 1 fully open.
    Fixed(f64),
    /// The driver's throttle.
    Throttle,
    /// A named signal.
    Signal(String),
}

/// A narrowing that can move: throttle plate, flap, gate.
#[derive(Debug, Clone, PartialEq)]
pub struct Restriction {
    /// Flow area fully open [m^2].
    pub area: f64,
    /// Pressure dropped per volume flow [Pa s/m^3].
    pub resistance: f64,
    pub control: Control,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Side {
    Intake,
    Exhaust,
}

/// A pipe end at a cylinder's valve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Valve {
    /// The cylinder's position in the firing order, from 0: the first to fire
    /// is 0. Not the engine's cylinder number.
    pub cylinder: usize,
    pub side: Side,
    /// Which of that side's ports in the head, from 0.
    pub port: usize,
    /// Share of that side's valve area this port has; a cylinder side's shares
    /// add up to 1.
    pub share: f64,
}

/// A pipe end open to the air.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mouth {
    pub flanged: bool,
    /// Loss coefficient of flow coming in; 0 for none [-].
    pub entry_loss: f64,
    /// Whether it is heard outside.
    pub radiates: bool,
}

/// A pipe end held at a pressure and temperature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Supply {
    /// [Pa].
    pub pressure: f64,
    /// [K].
    pub temperature: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Kind {
    Pipe(Pipe),
    /// A volume where ports meet.
    Chamber {
        /// [m^3].
        volume: f64,
        ports: usize,
    },
    Restriction(Restriction),
    Valve(Valve),
    Mouth(Mouth),
    Supply(Supply),
    /// A rigid end.
    Closed,
}

impl Kind {
    /// The names of its ports.
    pub fn ports(&self) -> Vec<String> {
        match self {
            Kind::Pipe(_) | Kind::Restriction(_) => vec!["a".into(), "b".into()],
            Kind::Chamber { ports, .. } => (1..=*ports).map(|i| i.to_string()).collect(),
            _ => vec!["a".into()],
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    pub name: String,
    pub kind: Kind,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Port {
    pub part: String,
    pub port: String,
}

impl From<&str> for Port {
    /// `part.port`, split at the last dot.
    fn from(at: &str) -> Self {
        let (part, port) = at.rsplit_once('.').unwrap_or((at, ""));
        Self {
            part: part.into(),
            port: port.into(),
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Layout {
    pub parts: Vec<Part>,
    pub joins: Vec<[Port; 2]>,
}

impl Layout {
    pub fn add(&mut self, name: &str, kind: Kind) {
        self.parts.push(Part {
            name: name.into(),
            kind,
        });
    }

    pub fn pipe(&mut self, name: &str, pipe: Pipe) {
        self.add(name, Kind::Pipe(pipe));
    }

    pub fn chamber(&mut self, name: &str, volume: f64, ports: usize) {
        self.add(name, Kind::Chamber { volume, ports });
    }

    /// Joins two ports, each written `part.port`.
    pub fn join(&mut self, a: &str, b: &str) {
        self.joins.push([a.into(), b.into()]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
