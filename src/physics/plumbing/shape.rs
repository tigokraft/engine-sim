//! A pipe as an ordered list of sections: straights, cones and bends.
//!
//! A [`PipeSection`] given in one line is one straight section. One given as
//! sections keeps the list, and its `length` and `area` are the centreline
//! length and the mean area (volume over length), which is what the lumped
//! models read. The gas solver builds from the list, so changing `length` or
//! `area` on such a pipe does not reach it.
//!
//! # Bend loss
//!
//! [`bend_loss`] is the local loss coefficient of a smooth circular bend,
//! `K = A1 B1 C1` of I. E. Idelchik, *Handbook of Hydraulic Resistance*,
//! diagram 6-1, with `C1 = 1` for a circular section:
//!
//! ```text
//! A1 = 0.9 sin(angle)          up to 70 degrees
//!      1.0                     at 90 degrees
//!      0.7 + 0.35 angle / 90   from 100 degrees
//! B1 = 0.21 / sqrt(R / D)      for R / D >= 1
//!      0.21 (R / D)^-2.5       for 0.5 <= R / D < 1
//! ```
//!
//! linear in the angle between 70 and 90 and between 90 and 100 degrees. **These
//! are written from memory of the handbook and have not been checked against a
//! copy of it.** Wall friction along the arc is not in `K`; the duct's own wall
//! takes it.
//!
//! Left out: a bend's acoustic length is a little shorter than its centreline.
//! The solver uses the centreline.

use std::borrow::Cow;
use std::f64::consts::PI;
use std::sync::Mutex;

use super::PipeSection;

/// Largest step in bore between neighbouring sections that is round-off [m].
const BORE_TOLERANCE: f64 = 1e-9;

/// One stretch of a pipe [SI, angles in degrees].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Section {
    Straight {
        length: f64,
        diameter: f64,
    },
    /// The bore runs linearly from `inlet` to `outlet`.
    Cone {
        length: f64,
        inlet: f64,
        outlet: f64,
    },
    Bend {
        diameter: f64,
        /// Of the centreline [m].
        radius: f64,
        angle_deg: f64,
        /// Which way it turns. Nothing in the gas depends on it.
        plane_deg: Option<f64>,
    },
}

impl Section {
    /// Length along the centreline [m].
    pub fn length(&self) -> f64 {
        match *self {
            Section::Straight { length, .. } | Section::Cone { length, .. } => length,
            Section::Bend {
                radius, angle_deg, ..
            } => radius * angle_deg.to_radians(),
        }
    }

    /// Bore where the gas goes in [m].
    pub fn inlet_diameter(&self) -> f64 {
        match *self {
            Section::Straight { diameter, .. } | Section::Bend { diameter, .. } => diameter,
            Section::Cone { inlet, .. } => inlet,
        }
    }

    /// Bore where it comes out [m].
    pub fn outlet_diameter(&self) -> f64 {
        match *self {
            Section::Straight { diameter, .. } | Section::Bend { diameter, .. } => diameter,
            Section::Cone { outlet, .. } => outlet,
        }
    }

    /// Internal volume [m^3].
    pub fn volume(&self) -> f64 {
        let (a, b) = (self.inlet_diameter(), self.outlet_diameter());
        if a == b {
            self.length() * circle(a)
        } else {
            self.length() * PI / 12.0 * (a * a + a * b + b * b)
        }
    }

    fn check(&self) -> Result<(), String> {
        let positive = |name: &str, value: f64| {
            if value > 0.0 && value.is_finite() {
                Ok(())
            } else {
                Err(format!("{name} must be above zero, not {value}"))
            }
        };
        match *self {
            Section::Straight { length, diameter } => {
                positive("length", length)?;
                positive("diameter", diameter)
            }
            Section::Cone {
                length,
                inlet,
                outlet,
            } => {
                positive("length", length)?;
                positive("diameter_in", inlet)?;
                positive("diameter_out", outlet)
            }
            Section::Bend {
                diameter,
                radius,
                angle_deg,
                plane_deg,
            } => {
                positive("diameter", diameter)?;
                positive("radius", radius)?;
                if radius < 0.5 * diameter {
                    return Err(format!(
                        "bend radius {radius} is under half the diameter {diameter}"
                    ));
                }
                if !(0.0..=180.0).contains(&angle_deg) {
                    return Err(format!("angle_deg must be in 0 to 180, not {angle_deg}"));
                }
                match plane_deg {
                    Some(plane) if !plane.is_finite() => {
                        Err(format!("plane_deg must be a number, not {plane}"))
                    }
                    _ => Ok(()),
                }
            }
        }
    }
}

/// A bend's place along a pipe and its loss coefficient.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BendSpan {
    /// Distances along the centreline from the pipe's inlet [m].
    pub from: f64,
    pub to: f64,
    /// On the pipe's dynamic head [-].
    pub loss: f64,
}

/// What a [`PipeSection`] is made of.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum Shape {
    /// One straight section of the pipe's own length and area.
    #[default]
    Straight,
    Sections(&'static [Section]),
}

/// One copy of each list of sections for the life of the program, so that a
/// pipe stays a small value that can be copied.
fn intern(sections: Vec<Section>) -> &'static [Section] {
    static LISTS: Mutex<Vec<&'static [Section]>> = Mutex::new(Vec::new());
    let mut lists = LISTS
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some(list) = lists.iter().find(|list| ***list == *sections) {
        return list;
    }
    let list: &'static [Section] = sections.leak();
    lists.push(list);
    list
}

fn circle(diameter: f64) -> f64 {
    PI * 0.25 * diameter * diameter
}

/// Local loss coefficient of a smooth circular bend of `angle_deg` degrees and
/// a centreline radius of `radius_ratio` bores; see the module's text.
pub fn bend_loss(angle_deg: f64, radius_ratio: f64) -> f64 {
    let at_70 = 0.9 * 70.0_f64.to_radians().sin();
    let from_100 = |angle: f64| 0.7 + 0.35 * angle / 90.0;
    let a = if angle_deg <= 70.0 {
        0.9 * angle_deg.max(0.0).to_radians().sin()
    } else if angle_deg <= 90.0 {
        at_70 + (1.0 - at_70) * (angle_deg - 70.0) / 20.0
    } else if angle_deg < 100.0 {
        1.0 + (from_100(100.0) - 1.0) * (angle_deg - 90.0) / 10.0
    } else {
        from_100(angle_deg)
    };
    let b = if radius_ratio >= 1.0 {
        0.21 / radius_ratio.sqrt()
    } else {
        0.21 * radius_ratio.powf(-2.5)
    };
    a * b
}

impl PipeSection {
    /// A pipe of `sections` in order from the inlet. The error names the
    /// section, counting from one.
    pub fn from_sections(sections: Vec<Section>, wall_temperature: f64) -> Result<Self, String> {
        for (i, section) in sections.iter().enumerate() {
            section
                .check()
                .map_err(|why| format!("section {}: {why}", i + 1))?;
        }
        for (i, pair) in sections.windows(2).enumerate() {
            let (end, start) = (pair[0].outlet_diameter(), pair[1].inlet_diameter());
            if (end - start).abs() > BORE_TOLERANCE {
                return Err(format!(
                    "section {}: starts at diameter {start}, but section {} ends at {end}",
                    i + 2,
                    i + 1
                ));
            }
        }
        let length: f64 = sections.iter().map(Section::length).sum();
        if length <= 0.0 {
            return Err("the pipe has no length".to_string());
        }
        let volume: f64 = sections.iter().map(Section::volume).sum();
        Ok(Self {
            length,
            area: volume / length,
            wall_temperature,
            shape: Shape::Sections(intern(sections)),
            wall: None,
        })
    }

    /// The pipe's sections, from the inlet.
    pub fn sections(&self) -> Cow<'static, [Section]> {
        match self.shape {
            Shape::Straight => Cow::Owned(vec![Section::Straight {
                length: self.length,
                diameter: self.diameter(),
            }]),
            Shape::Sections(sections) => Cow::Borrowed(sections),
        }
    }

    /// Area where the gas goes in [m^2].
    pub fn inlet_area(&self) -> f64 {
        match self.shape {
            Shape::Straight => self.area,
            Shape::Sections(s) => s.first().map_or(self.area, |s| circle(s.inlet_diameter())),
        }
    }

    /// Area where it comes out [m^2].
    pub fn outlet_area(&self) -> f64 {
        match self.shape {
            Shape::Straight => self.area,
            Shape::Sections(s) => s.last().map_or(self.area, |s| circle(s.outlet_diameter())),
        }
    }

    /// Areas at the faces of `cells` equal cells along the pipe [m^2].
    pub fn face_areas(&self, cells: usize) -> Vec<f64> {
        let Shape::Sections(sections) = self.shape else {
            return vec![self.area; cells + 1];
        };
        (0..=cells)
            .map(|i| {
                let x = self.length * i as f64 / cells as f64;
                let mut start = 0.0;
                for section in sections {
                    let length = section.length();
                    if length > 0.0 && x <= start + length {
                        let (a, b) = (section.inlet_diameter(), section.outlet_diameter());
                        return circle(a + (b - a) * ((x - start) / length).clamp(0.0, 1.0));
                    }
                    start += length;
                }
                self.outlet_area()
            })
            .collect()
    }

    /// Every bend that loses anything, from the inlet.
    pub fn bends(&self) -> Vec<BendSpan> {
        let Shape::Sections(sections) = self.shape else {
            return Vec::new();
        };
        let mut from = 0.0;
        let mut bends = Vec::new();
        for section in sections {
            let to = from + section.length();
            if let Section::Bend {
                diameter,
                radius,
                angle_deg,
                ..
            } = *section
            {
                let loss = bend_loss(angle_deg, radius / diameter);
                if loss > 0.0 && to > from {
                    bends.push(BendSpan { from, to, loss });
                }
            }
            from = to;
        }
        bends
    }
}
