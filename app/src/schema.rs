//! What an engine file may hold: each key's type, unit, range and whether it
//! must be there. A test holds this against the simulator's own types.
//!
//! Ranges state physical bounds only, never what is typical.

use rust_engine_sim::bench::path::Path;

/// The unit a value is shown in. The file is always SI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    /// A number with no unit, or not a number.
    None,
    /// Metres in the file.
    Millimetre,
    /// Square metres in the file.
    SquareMillimetre,
    /// Square metres in the file and as shown: an area a car's size.
    SquareMetre,
    /// Cubic metres in the file.
    CubicCentimetre,
    Metre,
    Degree,
    DegreePerSecond,
    Rpm,
    Kilogram,
    KilogramSquareMetre,
    Kelvin,
    Pascal,
    Second,
    Hertz,
    JoulePerKilogram,
    NewtonMetre,
}

impl Unit {
    /// What is written beside the value.
    pub fn label(self) -> &'static str {
        match self {
            Self::None => "",
            Self::Millimetre => "mm",
            Self::SquareMillimetre => "mm2",
            Self::SquareMetre => "m2",
            Self::CubicCentimetre => "cc",
            Self::Metre => "m",
            Self::Degree => "deg",
            Self::DegreePerSecond => "deg/s",
            Self::Rpm => "rpm",
            Self::Kilogram => "kg",
            Self::KilogramSquareMetre => "kg m2",
            Self::Kelvin => "K",
            Self::Pascal => "Pa",
            Self::Second => "s",
            Self::Hertz => "Hz",
            Self::JoulePerKilogram => "J/kg",
            Self::NewtonMetre => "N m",
        }
    }

    /// Places the decimal point moves right from the file's text to the shown
    /// one; see [`crate::units::shift`].
    pub fn places(self) -> i32 {
        match self {
            Self::Millimetre => 3,
            Self::SquareMillimetre | Self::CubicCentimetre => 6,
            _ => 0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Float,
    Integer,
    Bool,
    Text,
    Choice(&'static [&'static str]),
    /// A list, of this length where it is fixed. Its elements have their own
    /// entry, `<pattern>[]`.
    List(Option<usize>),
    /// A table that the file must or may have.
    Table,
}

/// The bounds of a number, or of each number of a list, in the file's units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Range {
    /// Any finite number.
    Any,
    /// Above zero.
    Positive,
    /// Above this, for a ratio that means nothing at or below it.
    Above(f64),
    NotNegative,
    /// Above zero and at most one.
    Fraction,
    /// Above zero and at most this: a bound that stops the solver allocating
    /// without end.
    UpTo(f64),
    /// From zero to at most this: a position along a pipe, which may be at
    /// its start and is a length the solver allocates for.
    ZeroUpTo(f64),
}

/// One key of a file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Field {
    /// [`Path::pattern`] of the key.
    pub pattern: &'static str,
    pub kind: Kind,
    pub unit: Unit,
    /// Must be there whenever the table holding it is.
    pub required: bool,
    pub range: Range,
    /// Belongs only where the sibling key `.0` is one of `.1`.
    pub when: Option<(&'static str, &'static [&'static str])>,
    pub help: &'static str,
}

/// What the table does not describe: shown read-only, never checked. A
/// pattern covers everything under it.
pub const EXCEPTIONS: [&str; 5] = [
    // The bench sets the listener itself; a later stage's.
    "listening",
    "sources",
    // An inline table where a gear is engaged.
    "driveline.gearbox.gear",
    // Two-dimensional maps.
    "cylinder.cam_phasing.intake_deg",
    "cylinder.cam_phasing.exhaust_deg",
];

/// Every key, in the order the forms show them.
pub const FIELDS: &[Field] = TABLE;

const TABLE: &[Field] = &[];

/// The entry for `path`. `sibling` gives the text of another key of the same
/// table, for entries that belong only to one `type`.
pub fn field(path: &Path, sibling: impl Fn(&str) -> Option<String>) -> Option<&'static Field> {
    let pattern = path.pattern();
    FIELDS.iter().find(|field| {
        field.pattern == pattern
            && field.when.is_none_or(|(key, values)| {
                sibling(key).is_some_and(|v| values.contains(&v.as_str()))
            })
    })
}

#[cfg(test)]
mod tests;
