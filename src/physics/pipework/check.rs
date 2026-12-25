//! What makes a [`Layout`] sound enough to build.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use super::{Control, Kind, Layout, Pipe, Port, Profile};
use crate::physics::plumbing::Shape;

/// How far a cylinder side's valve shares may miss 1 [-].
const SHARE_TOLERANCE: f64 = 1e-9;

fn positive(part: &str, what: &str, value: f64) -> Result<(), String> {
    if value > 0.0 && value.is_finite() {
        Ok(())
    } else {
        Err(format!("{part}: {what} must be above zero, not {value}"))
    }
}

fn not_negative(part: &str, what: &str, value: f64) -> Result<(), String> {
    if value >= 0.0 && value.is_finite() {
        Ok(())
    } else {
        Err(format!("{part}: {what} must be zero or more, not {value}"))
    }
}

fn fraction(part: &str, what: &str, value: f64) -> Result<(), String> {
    if (0.0..=1.0).contains(&value) {
        Ok(())
    } else {
        Err(format!("{part}: {what} must be in 0 to 1, not {value}"))
    }
}

/// Whether the face areas the builder makes of a taper from `area_a` to
/// `area_b` stay above zero, however many cells it is cut into. A far narrower
/// `b` is lost in the rounding of `area_a + (area_b - area_a) * i / cells`,
/// whose product and quotient miss the difference by less than two epsilons of
/// it at the last face.
fn taper_stays_open(area_a: f64, area_b: f64) -> bool {
    area_a + (area_b - area_a) * (1.0 + 2.0 * f64::EPSILON) > 0.0
}

/// Whether every section of `shape` keeps a bore to its outlet, where the
/// builder takes it as `inlet + (outlet - inlet)`.
fn sections_stay_open(shape: Shape) -> bool {
    let Shape::Sections(sections) = shape else {
        return true;
    };
    sections.iter().all(|section| {
        let (a, b) = (section.inlet_diameter(), section.outlet_diameter());
        a + (b - a) > 0.0
    })
}

fn pipe(name: &str, pipe: &Pipe) -> Result<(), String> {
    match pipe.profile {
        Profile::Section {
            length,
            area,
            shape,
        } => {
            positive(name, "length", length)?;
            positive(name, "area", area)?;
            if !sections_stay_open(shape) {
                return Err(format!("{name}: a cone narrows to nothing"));
            }
        }
        Profile::Taper {
            length,
            area_a,
            area_b,
        } => {
            positive(name, "length", length)?;
            positive(name, "area at a", area_a)?;
            positive(name, "area at b", area_b)?;
            if !taper_stays_open(area_a, area_b) {
                return Err(format!(
                    "{name}: area at b, {area_b}, is too small beside {area_a} at a: the taper closes"
                ));
            }
        }
    }
    if let Some(depth) = pipe.packing_depth {
        positive(name, "packing depth", depth)?;
    }
    if let Some(channel) = pipe.channel_diameter {
        positive(name, "channel diameter", channel)?;
    }
    if let Some(wall) = pipe.wall {
        positive(name, "wall thickness", wall.thickness)?;
    }
    positive(name, "wall temperature", pipe.wall_temperature)?;
    positive(name, "fill temperature", pipe.fill.temperature)?;
    fraction(name, "fill burnt fraction", pipe.fill.burnt)
}

fn part(name: &str, kind: &Kind, cylinders: usize) -> Result<(), String> {
    match kind {
        Kind::Pipe(p) => pipe(name, p),
        Kind::Chamber { volume, ports } => {
            positive(name, "volume", *volume)?;
            if *ports < 2 {
                return Err(format!(
                    "{name}: a chamber needs at least 2 ports, not {ports}"
                ));
            }
            Ok(())
        }
        Kind::Restriction(r) => {
            positive(name, "area", r.area)?;
            not_negative(name, "resistance", r.resistance)?;
            match &r.control {
                Control::Fixed(opening) => fraction(name, "opening", *opening),
                Control::Signal(signal) if signal.is_empty() => {
                    Err(format!("{name}: its signal has no name"))
                }
                _ => Ok(()),
            }
        }
        Kind::Valve(v) => {
            if v.cylinder >= cylinders {
                return Err(format!(
                    "{name}: unknown cylinder {}, there are {cylinders}",
                    v.cylinder
                ));
            }
            positive(name, "share", v.share)
        }
        Kind::Mouth(m) => not_negative(name, "entry loss", m.entry_loss),
        Kind::Supply(s) => {
            positive(name, "pressure", s.pressure)?;
            positive(name, "temperature", s.temperature)
        }
        Kind::Closed => Ok(()),
    }
}

fn written(port: &Port) -> String {
    format!("{}.{}", port.part, port.port)
}

impl Layout {
    /// Refuses what cannot be built for an engine of `cylinders` cylinders.
    /// The error names the part.
    pub fn check(&self, cylinders: usize) -> Result<(), String> {
        let mut index = HashMap::new();
        for (i, p) in self.parts.iter().enumerate() {
            if p.name.is_empty() {
                return Err(format!("part {}: it has no name", i + 1));
            }
            if index.insert(p.name.as_str(), i).is_some() {
                return Err(format!("{}: two parts have this name", p.name));
            }
            part(&p.name, &p.kind, cylinders)?;
        }
        let next = self.check_joins(&index)?;
        self.check_shares()?;
        self.check_paths(&next)
    }

    /// The parts each part is joined to.
    fn check_joins(&self, index: &HashMap<&str, usize>) -> Result<Vec<Vec<usize>>, String> {
        let mut taken = BTreeSet::new();
        let mut next = vec![Vec::new(); self.parts.len()];
        for join in &self.joins {
            let mut ends = [0; 2];
            for (end, port) in ends.iter_mut().zip(join) {
                *end = *index
                    .get(port.part.as_str())
                    .ok_or_else(|| format!("{}: no such part", written(port)))?;
                if !self.parts[*end].kind.ports().contains(&port.port) {
                    return Err(format!("{}: no such port", written(port)));
                }
            }
            let [a, b] = ends;
            let is_pipe = |i: usize| matches!(self.parts[i].kind, Kind::Pipe(_));
            if !is_pipe(a) && !is_pipe(b) {
                return Err(format!(
                    "{} and {}: neither is a pipe, put a pipe between them",
                    written(&join[0]),
                    written(&join[1])
                ));
            }
            if a == b {
                return Err(format!("{}: joined to itself", self.parts[a].name));
            }
            for (end, port) in ends.iter().zip(join) {
                if !taken.insert((*end, port.port.as_str())) {
                    return Err(format!("{}: joined twice", written(port)));
                }
            }
            next[a].push(b);
            next[b].push(a);
        }
        for (i, p) in self.parts.iter().enumerate() {
            for port in p.kind.ports() {
                if !taken.contains(&(i, port.as_str())) {
                    return Err(format!("{}.{port}: left open", p.name));
                }
            }
        }
        Ok(next)
    }

    fn check_shares(&self) -> Result<(), String> {
        let mut sums: BTreeMap<_, (f64, &str)> = BTreeMap::new();
        let mut ports = BTreeSet::new();
        for p in &self.parts {
            if let Kind::Valve(v) = p.kind {
                if !ports.insert((v.cylinder, v.side, v.port)) {
                    return Err(format!(
                        "{}: a second {:?} valve {} on cylinder {}",
                        p.name, v.side, v.port, v.cylinder
                    ));
                }
                let sum = sums.entry((v.cylinder, v.side)).or_insert((0.0, &p.name));
                sum.0 += v.share;
            }
        }
        for ((cylinder, side), (sum, name)) in sums {
            if (sum - 1.0).abs() > SHARE_TOLERANCE {
                return Err(format!(
                    "{name}: the {side:?} valve shares of cylinder {cylinder} add up to {sum}, not 1"
                ));
            }
        }
        Ok(())
    }

    /// Every valve reaches a mouth or a supply. A restriction fixed shut is no
    /// way through.
    fn check_paths(&self, next: &[Vec<usize>]) -> Result<(), String> {
        for (start, p) in self.parts.iter().enumerate() {
            if !matches!(p.kind, Kind::Valve(_)) {
                continue;
            }
            let mut seen = vec![false; self.parts.len()];
            let mut todo = vec![start];
            let mut out = false;
            while let Some(i) = todo.pop() {
                if std::mem::replace(&mut seen[i], true) {
                    continue;
                }
                match &self.parts[i].kind {
                    Kind::Mouth(_) | Kind::Supply(_) => {
                        out = true;
                        break;
                    }
                    Kind::Restriction(r) if r.control == Control::Fixed(0.0) => {}
                    _ => todo.extend(&next[i]),
                }
            }
            if !out {
                return Err(format!("{}: no way to a mouth or a supply", p.name));
            }
        }
        Ok(())
    }
}
