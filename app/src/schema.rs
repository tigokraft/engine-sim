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
    /// Above the first, for a ratio that means nothing at or below it, and at
    /// most the second.
    Above(f64, f64),
    NotNegative,
    /// Above zero and at most one.
    Fraction,
    /// Above zero and at most this: a bound that stops the solver allocating
    /// without end.
    UpTo(f64),
    /// From zero to at most this: a position along a pipe, which may be at
    /// its start and is a length the solver allocates for.
    ZeroUpTo(f64),
    /// From the first to the second, both allowed.
    Between(f64, f64),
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

const TABLE: &[Field] = &join::<{ total(PARTS) }>(PARTS);

/// The number of entries in `parts`.
const fn total(parts: &[&[Field]]) -> usize {
    let (mut i, mut n) = (0, 0);
    while i < parts.len() {
        n += parts[i].len();
        i += 1;
    }
    n
}

/// `parts` one after another; `N` is their [`total`].
const fn join<const N: usize>(parts: &[&[Field]]) -> [Field; N] {
    let mut all = [parts[0][0]; N];
    let (mut i, mut n) = (0, 0);
    while i < parts.len() {
        let mut j = 0;
        while j < parts[i].len() {
            all[n] = parts[i][j];
            j += 1;
            n += 1;
        }
        i += 1;
    }
    all
}

/// A key that must be there.
const fn req(
    pattern: &'static str,
    kind: Kind,
    unit: Unit,
    range: Range,
    help: &'static str,
) -> Field {
    Field {
        pattern,
        kind,
        unit,
        required: true,
        range,
        when: None,
        help,
    }
}

/// A key that may be left out.
const fn opt(
    pattern: &'static str,
    kind: Kind,
    unit: Unit,
    range: Range,
    help: &'static str,
) -> Field {
    Field {
        required: false,
        ..req(pattern, kind, unit, range, help)
    }
}

/// `field`, of the variants `values` only.
const fn only(values: &'static [&'static str], field: Field) -> Field {
    Field {
        when: Some(("type", values)),
        ..field
    }
}

/// A table that must be there.
const fn table(pattern: &'static str, help: &'static str) -> Field {
    req(pattern, Kind::Table, Unit::None, Range::Any, help)
}

/// A table that may be left out.
const fn may_table(pattern: &'static str, help: &'static str) -> Field {
    opt(pattern, Kind::Table, Unit::None, Range::Any, help)
}

use Kind::{Bool, Choice, Float, Integer, List, Text};
use Range::{Above, Any, Between, Fraction, NotNegative, Positive, UpTo, ZeroUpTo};
use Unit::{
    CubicCentimetre, Degree, DegreePerSecond, Hertz, JoulePerKilogram, Kelvin, Kilogram,
    KilogramSquareMetre, Metre, Millimetre, NewtonMetre, Pascal, Rpm, Second, SquareMetre,
    SquareMillimetre,
};

const NONE: Unit = Unit::None;

/// A size no pipe's length follows from, in metres: far beyond any engine.
const SIZE: Range = UpTo(100.0);

/// A pipe's length: from a model engine's stub to one run of a ship's exhaust.
/// A pipe's cells are its length over the cell size, and its audio delay lines
/// are as long as its sizes say, neither with a cap. It is solved in two cells
/// at least, so a very short one asks for very short steps.
const LENGTH: Range = Between(0.001, 50.0);

/// A pipe's or valve's diameter: from a model engine's to a ship's.
const DIAMETER: Range = Between(0.001, 3.0);

/// A chamber's volume. A small one empties in a very short step.
const VOLUME: Range = Between(1e-6, 100.0);

/// Packing is solved in rings of 20 mm, so its depth sets how many there are.
const PACKING: Range = ZeroUpTo(0.5);

/// Metres from the middle of the car. The listener hears at most 40 m away.
const PLACE: Range = Between(-20.0, 20.0);

/// A count the solver or the voices repeat something for, held so that a typed
/// slip cannot ask for millions.
const COUNT: Range = UpTo(100.0);

/// The simulator refuses a wall of 0.05 m or more.
const WALL: Range = UpTo(0.049);

/// The banks the simulator has exhausts for, numbered from 0.
const BANK: Range = ZeroUpTo(3.0);

/// A cylinder's number is a byte in the file's type.
const BYTE: f64 = 255.0;

const SECTION_TYPES: &[&str] = &["Straight", "Cone", "Bend"];
const TIMINGS: &[&str] = &["per_cylinder", "crank_order"];

/// The keys of the sections listed under `$at`.
macro_rules! sections {
    ($at:literal) => {
        &[
            req(
                concat!($at, "[].type"),
                Choice(SECTION_TYPES),
                NONE,
                Any,
                "Shape of the section",
            ),
            only(
                &["Straight", "Cone"],
                req(
                    concat!($at, "[].length"),
                    Float,
                    Millimetre,
                    LENGTH,
                    "Length",
                ),
            ),
            only(
                &["Straight", "Bend"],
                req(
                    concat!($at, "[].diameter"),
                    Float,
                    Millimetre,
                    DIAMETER,
                    "Inner diameter",
                ),
            ),
            only(
                &["Cone"],
                req(
                    concat!($at, "[].diameter_in"),
                    Float,
                    Millimetre,
                    DIAMETER,
                    "Inlet diameter",
                ),
            ),
            only(
                &["Cone"],
                req(
                    concat!($at, "[].diameter_out"),
                    Float,
                    Millimetre,
                    DIAMETER,
                    "Outlet diameter",
                ),
            ),
            only(
                &["Bend"],
                req(
                    concat!($at, "[].radius"),
                    Float,
                    Millimetre,
                    UpTo(10.0),
                    "Centreline radius",
                ),
            ),
            only(
                &["Bend"],
                req(
                    concat!($at, "[].angle_deg"),
                    Float,
                    Degree,
                    ZeroUpTo(180.0),
                    "Angle turned",
                ),
            ),
            only(
                &["Bend"],
                opt(
                    concat!($at, "[].plane_deg"),
                    Float,
                    Degree,
                    Any,
                    "Plane of the bend",
                ),
            ),
        ]
    };
}

/// The keys of the pipe at `$at`, up to its sections.
macro_rules! pipe_start {
    ($at:literal) => {
        &[
            opt(
                concat!($at, ".length"),
                Float,
                Millimetre,
                LENGTH,
                "Length of a straight tube",
            ),
            opt(
                concat!($at, ".diameter"),
                Float,
                Millimetre,
                DIAMETER,
                "Diameter of a straight tube",
            ),
            req(
                concat!($at, ".temperature"),
                Float,
                Kelvin,
                Between(200.0, 2000.0),
                "Wall temperature",
            ),
            opt(
                concat!($at, ".sections"),
                List(None),
                NONE,
                Any,
                "Sections, from the inlet",
            ),
        ]
    };
}

/// The wall of the pipe or part at `$at`.
macro_rules! wall {
    ($at:literal) => {
        &[
            opt(
                concat!($at, ".wall_thickness"),
                Float,
                Millimetre,
                WALL,
                "Wall thickness",
            ),
            opt(
                concat!($at, ".wall_material"),
                Text,
                NONE,
                Any,
                "Name of the wall's metal",
            ),
        ]
    };
}

/// A tube inside a shared muffler.
macro_rules! tube {
    ($at:literal, $help:literal) => {
        &[
            only(&["SharedMuffler"], table($at, $help)),
            req(
                concat!($at, ".length"),
                Float,
                Millimetre,
                LENGTH,
                "Tube length",
            ),
            req(
                concat!($at, ".diameter"),
                Float,
                Millimetre,
                DIAMETER,
                "Tube diameter",
            ),
            opt(
                concat!($at, ".packing_thickness"),
                Float,
                Millimetre,
                PACKING,
                "Packing round the tube",
            ),
        ]
    };
}

/// A voice of the valve gear.
macro_rules! valve_voice {
    ($at:literal, $help:literal) => {
        &[
            may_table($at, $help),
            req(
                concat!($at, ".timing"),
                Choice(TIMINGS),
                NONE,
                Any,
                "What it repeats with",
            ),
            req(
                concat!($at, ".order"),
                Float,
                NONE,
                NotNegative,
                "Times per crank turn, read with crank_order only",
            ),
        ]
    };
}

/// A voice of an impact or a whine.
macro_rules! voice {
    ($at:literal, $help:literal) => {
        &[
            may_table($at, $help),
            req(
                concat!($at, ".timing"),
                Choice(TIMINGS),
                NONE,
                Any,
                "What it repeats with",
            ),
            req(
                concat!($at, ".order"),
                Float,
                NONE,
                NotNegative,
                "Times per crank turn, read with crank_order only",
            ),
            req(concat!($at, ".level"), Float, NONE, NotNegative, "Loudness"),
        ]
    };
}

/// A high-speed cam lobe.
macro_rules! lobe {
    ($at:literal, $help:literal) => {
        &[
            may_table($at, $help),
            req(
                concat!($at, ".open_deg"),
                Float,
                Degree,
                Any,
                "Opening angle",
            ),
            req(
                concat!($at, ".duration_deg"),
                Float,
                Degree,
                Any,
                "Opening to closing",
            ),
            req(
                concat!($at, ".lift"),
                Float,
                Millimetre,
                Positive,
                "Peak lift",
            ),
        ]
    };
}

const IDENTITY_AND_BLOCK: &[Field] = &[
    table("identity", "Name and description"),
    req("identity.name", Text, NONE, Any, "Engine name"),
    req("identity.note", Text, NONE, Any, "Description"),
    table("block", "Block and control unit"),
    req("block.mass", Float, Kilogram, Positive, "Engine mass"),
    req(
        "block.bore_spacing",
        Float,
        Millimetre,
        Positive,
        "Between bore centres",
    ),
    req(
        "block.inertia",
        Float,
        KilogramSquareMetre,
        Positive,
        "Rotating inertia",
    ),
    req("block.redline", Float, Rpm, UpTo(60_000.0), "Limiter speed"),
    req("block.idle", Float, Rpm, Positive, "Idle speed"),
    req(
        "block.load",
        List(Some(3)),
        NONE,
        NotNegative,
        "Drag torque in N m: a, b, c of a + b w + c w^2, w in rad/s",
    ),
    req(
        "block.load[]",
        Float,
        NONE,
        NotNegative,
        "Friction load coefficient",
    ),
    opt("block.anti_lag", Bool, NONE, Any, "Anti-lag fitted"),
    opt(
        "block.limiter_mode",
        Choice(&["HardCut", "SoftCut", "RotatingStutter"]),
        NONE,
        Any,
        "How the limiter cuts",
    ),
    opt(
        "block.limiter_cut",
        Choice(&["None", "Fuel", "Spark"]),
        NONE,
        Any,
        "What it cuts",
    ),
    opt("block.rotary", Bool, NONE, Any, "A Wankel"),
    opt("block.float_rpm", Float, Rpm, Positive, "Valve float speed"),
    may_table("block.governor", "Idle valve"),
    opt(
        "block.governor.actuator_lag",
        Float,
        Second,
        NotNegative,
        "Idle valve lag",
    ),
    opt(
        "block.governor.authority",
        Float,
        NONE,
        NotNegative,
        "Idle valve travel limit",
    ),
];

const CYLINDER: &[Field] = &[
    table("cylinder", "One cylinder and its valves"),
    req(
        "cylinder.bore",
        Float,
        Millimetre,
        Between(0.005, 1.2),
        "Bore",
    ),
    req(
        "cylinder.stroke",
        Float,
        Millimetre,
        Between(0.004, 5.0),
        "Stroke",
    ),
    req(
        "cylinder.rod_length",
        Float,
        Millimetre,
        SIZE,
        "Connecting rod length",
    ),
    req(
        "cylinder.compression_ratio",
        Float,
        NONE,
        Above(1.0, 100.0),
        "Compression ratio",
    ),
    req(
        "cylinder.intake_open_deg",
        Float,
        Degree,
        Any,
        "Intake opens",
    ),
    req(
        "cylinder.intake_duration_deg",
        Float,
        Degree,
        Any,
        "Intake open for",
    ),
    req(
        "cylinder.intake_lift",
        Float,
        Millimetre,
        Positive,
        "Intake valve lift",
    ),
    req(
        "cylinder.intake_diameter",
        Float,
        Millimetre,
        DIAMETER,
        "Intake valve diameter",
    ),
    opt(
        "cylinder.intake_valves",
        Integer,
        NONE,
        COUNT,
        "Intake valves",
    ),
    opt(
        "cylinder.intake_discharge_coeff",
        Float,
        NONE,
        Fraction,
        "Intake discharge",
    ),
    req(
        "cylinder.exhaust_open_deg",
        Float,
        Degree,
        Any,
        "Exhaust opens",
    ),
    req(
        "cylinder.exhaust_duration_deg",
        Float,
        Degree,
        Any,
        "Exhaust open for",
    ),
    req(
        "cylinder.exhaust_lift",
        Float,
        Millimetre,
        Positive,
        "Exhaust valve lift",
    ),
    req(
        "cylinder.exhaust_diameter",
        Float,
        Millimetre,
        DIAMETER,
        "Exhaust valve diameter",
    ),
    opt(
        "cylinder.exhaust_valves",
        Integer,
        NONE,
        COUNT,
        "Exhaust valves",
    ),
    opt(
        "cylinder.exhaust_discharge_coeff",
        Float,
        NONE,
        Fraction,
        "Exhaust discharge",
    ),
    opt(
        "cylinder.reciprocating_mass",
        Float,
        Kilogram,
        Positive,
        "Reciprocating mass",
    ),
    opt(
        "cylinder.float_rpm",
        Float,
        Rpm,
        Positive,
        "Valve float speed",
    ),
    opt(
        "cylinder.cam_aggressiveness",
        Float,
        NONE,
        NotNegative,
        "Cam ramp, 0 gentle to 1 fastest",
    ),
    opt(
        "cylinder.port_ramp_fraction",
        Float,
        NONE,
        NotNegative,
        "Raw ramp fraction, in place of cam_aggressiveness",
    ),
    may_table("cylinder.cam_phasing", "Variable cam timing"),
    req(
        "cylinder.cam_phasing.intake_range_deg",
        List(Some(2)),
        Degree,
        Any,
        "Intake lobe centre after gas-exchange TDC, least and most",
    ),
    req(
        "cylinder.cam_phasing.intake_range_deg[]",
        Float,
        Degree,
        Any,
        "Intake limit",
    ),
    req(
        "cylinder.cam_phasing.exhaust_range_deg",
        List(Some(2)),
        Degree,
        Any,
        "Exhaust lobe centre before gas-exchange TDC, least and most",
    ),
    req(
        "cylinder.cam_phasing.exhaust_range_deg[]",
        Float,
        Degree,
        Any,
        "Exhaust limit",
    ),
    req(
        "cylinder.cam_phasing.slew_deg_per_s",
        Float,
        DegreePerSecond,
        Positive,
        "Phaser speed",
    ),
    req(
        "cylinder.cam_phasing.rpm",
        List(None),
        Rpm,
        NotNegative,
        "Speeds of the maps",
    ),
    req(
        "cylinder.cam_phasing.rpm[]",
        Float,
        Rpm,
        NotNegative,
        "Speed",
    ),
    req(
        "cylinder.cam_phasing.load",
        List(None),
        NONE,
        NotNegative,
        "Loads of the maps: charge trapped, 1 for a cylinder full at ambient",
    ),
    req(
        "cylinder.cam_phasing.load[]",
        Float,
        NONE,
        NotNegative,
        "Load",
    ),
    may_table("cylinder.cam_switch", "Two-profile cam switching"),
    req(
        "cylinder.cam_switch.engage_rpm",
        Float,
        Rpm,
        Positive,
        "High lobes above",
    ),
    req(
        "cylinder.cam_switch.release_rpm",
        Float,
        Rpm,
        Positive,
        "Low lobes below",
    ),
];

const PISTON_RINGS_TO_EXHAUST: &[Field] = &[
    may_table("piston_rings", "Crevices and ring pack"),
    // All may be nothing: a piston with no crevice and rings that seal.
    req(
        "piston_rings.top_land_height",
        Float,
        Millimetre,
        NotNegative,
        "Crown to top ring",
    ),
    req(
        "piston_rings.land_clearance",
        Float,
        Millimetre,
        NotNegative,
        "Land to liner",
    ),
    req(
        "piston_rings.top_gap",
        Float,
        Millimetre,
        NotNegative,
        "Top ring end gap",
    ),
    req(
        "piston_rings.second_gap",
        Float,
        Millimetre,
        NotNegative,
        "Second ring end gap",
    ),
    req(
        "piston_rings.second_land_height",
        Float,
        Millimetre,
        NotNegative,
        "Between rings",
    ),
    req(
        "piston_rings.groove_volume",
        Float,
        CubicCentimetre,
        NotNegative,
        "Groove volume",
    ),
    req(
        "piston_rings.gap_discharge_coefficient",
        Float,
        NONE,
        Fraction,
        "Gap discharge",
    ),
    table("combustion", "How the charge burns"),
    req(
        "combustion.type",
        Choice(&["Spark", "Compression", "TwoPlug"]),
        NONE,
        Any,
        "Kind of combustion",
    ),
    only(
        &["Spark"],
        req(
            "combustion.spark_angle_deg",
            Float,
            Degree,
            Any,
            "Spark angle",
        ),
    ),
    only(
        &["Spark"],
        req(
            "combustion.duration_deg",
            Float,
            Degree,
            Any,
            "Burn duration",
        ),
    ),
    only(
        &["Compression"],
        req(
            "combustion.injection_angle_deg",
            Float,
            Degree,
            Any,
            "Injection starts",
        ),
    ),
    only(
        &["Compression"],
        req(
            "combustion.injection_duration_deg",
            Float,
            Degree,
            Any,
            "Injection duration",
        ),
    ),
    only(
        &["Compression"],
        req(
            "combustion.premixed_duration_deg",
            Float,
            Degree,
            Any,
            "Premixed burn",
        ),
    ),
    only(
        &["Compression"],
        req(
            "combustion.diffusion_duration_deg",
            Float,
            Degree,
            Any,
            "Diffusion burn",
        ),
    ),
    only(
        &["Compression"],
        req(
            "combustion.premixed_form_factor",
            Float,
            NONE,
            NotNegative,
            "Premixed shape",
        ),
    ),
    only(
        &["Compression"],
        req(
            "combustion.diffusion_form_factor",
            Float,
            NONE,
            NotNegative,
            "Diffusion shape",
        ),
    ),
    only(
        &["Spark", "Compression"],
        req(
            "combustion.efficiency_parameter",
            Float,
            NONE,
            Positive,
            "Wiebe efficiency",
        ),
    ),
    only(
        &["Spark"],
        req(
            "combustion.form_factor",
            Float,
            NONE,
            NotNegative,
            "Wiebe shape",
        ),
    ),
    only(
        &["Spark", "Compression"],
        req(
            "combustion.combustion_efficiency",
            Float,
            NONE,
            Fraction,
            "Fuel burnt",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.leading_spark_angle_deg",
            Float,
            Degree,
            Any,
            "Leading spark",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.leading_duration_deg",
            Float,
            Degree,
            Any,
            "Leading burn",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.leading_efficiency_parameter",
            Float,
            NONE,
            Positive,
            "Leading Wiebe efficiency",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.leading_form_factor",
            Float,
            NONE,
            NotNegative,
            "Leading Wiebe shape",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.leading_combustion_efficiency",
            Float,
            NONE,
            Fraction,
            "Leading fuel burnt",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.trailing_delay_deg",
            Float,
            Degree,
            Any,
            "Trailing spark delay",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.trailing_duration_deg",
            Float,
            Degree,
            Any,
            "Trailing burn",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.trailing_efficiency_parameter",
            Float,
            NONE,
            Positive,
            "Trailing Wiebe efficiency",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.trailing_form_factor",
            Float,
            NONE,
            NotNegative,
            "Trailing Wiebe shape",
        ),
    ),
    only(
        &["TwoPlug"],
        req(
            "combustion.trailing_combustion_efficiency",
            Float,
            NONE,
            Fraction,
            "Trailing fuel burnt",
        ),
    ),
    // The simulator holds the share to 0 to 0.5 itself.
    only(
        &["TwoPlug"],
        req(
            "combustion.trailing_share",
            Float,
            NONE,
            ZeroUpTo(1.0),
            "Trailing plug's share, 0.5 at most",
        ),
    ),
    opt(
        "combustion.fuel_lhv",
        Float,
        JoulePerKilogram,
        Positive,
        "Heating value",
    ),
    opt(
        "combustion.air_fuel_ratio",
        Float,
        NONE,
        Positive,
        "Air to fuel by mass",
    ),
    table("firing", "Firing order"),
    req(
        "firing.sequence",
        List(None),
        NONE,
        UpTo(BYTE),
        "Cylinders in firing order",
    ),
    req(
        "firing.sequence[]",
        Integer,
        NONE,
        UpTo(BYTE),
        "Firing position",
    ),
    req(
        "firing.banks",
        List(None),
        NONE,
        BANK,
        "Bank of each entry of the firing order",
    ),
    req(
        "firing.banks[]",
        Integer,
        NONE,
        BANK,
        "Bank of firing position: banks count from 0",
    ),
    table("exhaust", "Exhaust system"),
    req("exhaust.primaries", List(None), NONE, Any, "Primary pipes"),
];

const COLLECTOR: &[Field] = &[
    table("exhaust.collector", "Collector"),
    req(
        "exhaust.collector.inlets",
        Integer,
        NONE,
        COUNT,
        "Pipes collected",
    ),
    req(
        "exhaust.collector.outlet_diameter",
        Float,
        Millimetre,
        DIAMETER,
        "Outlet diameter",
    ),
    req(
        "exhaust.collector.taper_length",
        Float,
        Millimetre,
        LENGTH,
        "Taper length",
    ),
];

const SECONDARY: &[Field] = &[opt(
    "exhaust.secondary",
    List(None),
    NONE,
    Any,
    "Pipes after each collector",
)];

const CROSSOVER_AND_SILENCERS: &[Field] = &[
    table("exhaust.crossover", "Link between the banks"),
    req(
        "exhaust.crossover.type",
        Choice(&["None", "XPipe", "HPipe", "Balance180"]),
        NONE,
        Any,
        "Kind of crossover",
    ),
    only(
        &["XPipe", "HPipe"],
        req(
            "exhaust.crossover.position",
            Float,
            Millimetre,
            ZeroUpTo(50.0),
            "Position along the pipe, from the collector or the last silencer ahead",
        ),
    ),
    only(
        &["XPipe"],
        opt(
            "exhaust.crossover.window_area",
            Float,
            SquareMillimetre,
            UpTo(0.1),
            "Opening area",
        ),
    ),
    only(
        &["HPipe"],
        req(
            "exhaust.crossover.diameter",
            Float,
            Millimetre,
            DIAMETER,
            "Link diameter",
        ),
    ),
    only(
        &["XPipe", "HPipe"],
        opt(
            "exhaust.crossover.after_silencers",
            Integer,
            NONE,
            NotNegative,
            "Number of silencers ahead of it",
        ),
    ),
    req(
        "exhaust.silencers",
        List(None),
        NONE,
        Any,
        "Silencers, from the engine",
    ),
    req(
        "exhaust.silencers[].type",
        Choice(&[
            "Straight",
            "Pipe",
            "Helmholtz",
            "ExpansionChamber",
            "Absorptive",
            "QuarterWaveStub",
            "Catalyst",
            "SharedMuffler",
        ]),
        NONE,
        Any,
        "Kind of silencer",
    ),
    only(
        &["Pipe"],
        req(
            "exhaust.silencers[].sections",
            List(None),
            NONE,
            Any,
            "Sections, from the inlet",
        ),
    ),
];

const SILENCER_BODY: &[Field] = &[
    only(
        &["Helmholtz"],
        req(
            "exhaust.silencers[].chamber_volume",
            Float,
            CubicCentimetre,
            VOLUME,
            "Cavity",
        ),
    ),
    only(
        &["Helmholtz"],
        req(
            "exhaust.silencers[].neck_diameter",
            Float,
            Millimetre,
            DIAMETER,
            "Neck diameter",
        ),
    ),
    only(
        &["Helmholtz"],
        req(
            "exhaust.silencers[].neck_length",
            Float,
            Millimetre,
            LENGTH,
            "Neck length",
        ),
    ),
    only(
        &["Helmholtz"],
        req("exhaust.silencers[].q", Float, NONE, Positive, "Sharpness"),
    ),
    only(
        &["Helmholtz"],
        req(
            "exhaust.silencers[].resonant_mix",
            Float,
            NONE,
            NotNegative,
            "Share resonated",
        ),
    ),
    only(
        &["SharedMuffler"],
        req(
            "exhaust.silencers[].volume",
            Float,
            CubicCentimetre,
            VOLUME,
            "Shell volume",
        ),
    ),
    only(
        &[
            "ExpansionChamber",
            "Absorptive",
            "QuarterWaveStub",
            "Catalyst",
            "SharedMuffler",
        ],
        req(
            "exhaust.silencers[].length",
            Float,
            Millimetre,
            LENGTH,
            "Length",
        ),
    ),
    only(
        &["ExpansionChamber"],
        req(
            "exhaust.silencers[].area_ratio",
            Float,
            NONE,
            Positive,
            "Chamber to pipe area",
        ),
    ),
    only(
        &["ExpansionChamber"],
        req(
            "exhaust.silencers[].stages",
            Integer,
            NONE,
            Between(1.0, 10.0),
            "Chambers in a row",
        ),
    ),
    only(
        &["Absorptive", "QuarterWaveStub", "Catalyst"],
        req(
            "exhaust.silencers[].diameter",
            Float,
            Millimetre,
            DIAMETER,
            "Diameter",
        ),
    ),
    only(
        &["Absorptive"],
        req(
            "exhaust.silencers[].packing_thickness",
            Float,
            Millimetre,
            PACKING,
            "Packing",
        ),
    ),
    // The simulator holds it to 0 to 1 itself.
    only(
        &["Absorptive"],
        req(
            "exhaust.silencers[].packing_absorption",
            Float,
            NONE,
            NotNegative,
            "Absorption, 0 to 1",
        ),
    ),
    only(
        &["Catalyst"],
        req(
            "exhaust.silencers[].cells_per_square_inch",
            Float,
            NONE,
            Positive,
            "Cell density",
        ),
    ),
    only(
        &["Catalyst"],
        req(
            "exhaust.silencers[].open_area_ratio",
            Float,
            NONE,
            Fraction,
            "Open share of face",
        ),
    ),
    only(
        &["SharedMuffler"],
        req(
            "exhaust.silencers[].outlets",
            Integer,
            NONE,
            Between(1.0, 4.0),
            "Ways out",
        ),
    ),
];

const SILENCER_WALL: &[Field] = &[
    only(
        &[
            "Pipe",
            "Helmholtz",
            "ExpansionChamber",
            "Absorptive",
            "QuarterWaveStub",
            "Catalyst",
            "SharedMuffler",
        ],
        opt(
            "exhaust.silencers[].wall_thickness",
            Float,
            Millimetre,
            WALL,
            "Wall thickness",
        ),
    ),
    only(
        &[
            "Pipe",
            "Helmholtz",
            "ExpansionChamber",
            "Absorptive",
            "QuarterWaveStub",
            "Catalyst",
            "SharedMuffler",
        ],
        opt(
            "exhaust.silencers[].wall_material",
            Text,
            NONE,
            Any,
            "Name of the wall's metal",
        ),
    ),
];

const TAILPIPE: &[Field] = &[table("exhaust.tailpipe", "Tailpipe")];

const EXHAUST_END_AND_INTAKE: &[Field] = &[
    opt(
        "exhaust.tailpipe_flanged",
        Bool,
        NONE,
        Any,
        "Flanged outlet",
    ),
    opt("exhaust.cutout", Bool, NONE, Any, "Cutout fitted"),
    opt(
        "exhaust.mode",
        Choice(&["muffled", "straight_pipe", "open_headers"]),
        NONE,
        Any,
        "Exhaust mode",
    ),
    may_table("exhaust.turbine", "Turbine housing"),
    req(
        "exhaust.turbine.housing_ar",
        Float,
        NONE,
        Positive,
        "Housing A/R in inches, as catalogues quote it",
    ),
    req(
        "exhaust.turbine.blade_count",
        Integer,
        NONE,
        COUNT,
        "Turbine blades",
    ),
    opt(
        "exhaust.turbine.twin_scroll",
        Bool,
        NONE,
        Any,
        "Two volutes",
    ),
    table("intake", "Intake system; its pipes take no sections"),
    req("intake.runners", List(None), NONE, Any, "Runners"),
];

const PLENUM_AND_THROTTLE: &[Field] = &[
    // Nothing where each cylinder breathes through its own body.
    req(
        "intake.plenum_volume",
        Float,
        CubicCentimetre,
        NotNegative,
        "Plenum volume",
    ),
    table("intake.throttle", "Throttle"),
    req(
        "intake.throttle.type",
        Choice(&["Single", "IndividualBodies"]),
        NONE,
        Any,
        "Kind of throttle",
    ),
    req(
        "intake.throttle.bore",
        Float,
        Millimetre,
        DIAMETER,
        "Throttle bore",
    ),
];

const AIRBOX: &[Field] = &[may_table("intake.airbox", "Airbox")];
const SNORKEL: &[Field] = &[may_table("intake.snorkel", "Snorkel")];
const FILTER_BOX: &[Field] = &[may_table("intake.filter_box", "Filter box")];
const TUBE: &[Field] = &[may_table("intake.tube", "Tube from the filter box")];

const INDUCTION: &[Field] = &[
    opt(
        "intake.trumpet_flanged",
        Bool,
        NONE,
        Any,
        "Flanged trumpets",
    ),
    table("induction", "Aspiration"),
    req(
        "induction.type",
        Choice(&[
            "NaturallyAspirated",
            "Turbocharged",
            "RootsSupercharged",
            "CentrifugalSupercharged",
        ]),
        NONE,
        Any,
        "Kind of induction",
    ),
    only(
        &["RootsSupercharged"],
        req(
            "induction.belt_ratio",
            Float,
            NONE,
            Positive,
            "Blower to crank speed",
        ),
    ),
    only(
        &["RootsSupercharged"],
        req("induction.lobes", Integer, NONE, COUNT, "Rotor lobes"),
    ),
    only(
        &["CentrifugalSupercharged"],
        req(
            "induction.gear_ratio",
            Float,
            NONE,
            Positive,
            "Impeller to crank speed",
        ),
    ),
    only(
        &["CentrifugalSupercharged"],
        req(
            "induction.order",
            Float,
            NONE,
            NotNegative,
            "Whine per crank turn",
        ),
    ),
    only(
        &[
            "Turbocharged",
            "RootsSupercharged",
            "CentrifugalSupercharged",
        ],
        req("induction.level", Float, NONE, NotNegative, "Loudness"),
    ),
    only(
        &["Turbocharged", "CentrifugalSupercharged"],
        may_table("induction.blow_off", "Blow-off sound"),
    ),
    req(
        "induction.blow_off.center_hz",
        Float,
        Hertz,
        Positive,
        "Pitch",
    ),
    req(
        "induction.blow_off.level",
        Float,
        NONE,
        NotNegative,
        "Loudness",
    ),
    only(
        &["Turbocharged"],
        may_table("induction.wastegate", "Wastegate sound"),
    ),
    req(
        "induction.wastegate.flutter_hz",
        Float,
        Hertz,
        NotNegative,
        "Flutter rate",
    ),
    req(
        "induction.wastegate.rattle_hz",
        Float,
        Hertz,
        NotNegative,
        "Rattle pitch",
    ),
    req(
        "induction.wastegate.level",
        Float,
        NONE,
        NotNegative,
        "Loudness",
    ),
    only(
        &["Turbocharged"],
        may_table("induction.hardware", "Turbocharger"),
    ),
    req(
        "induction.hardware.frame",
        Choice(&["Small", "Medium", "Large"]),
        NONE,
        Any,
        "Frame",
    ),
    req(
        "induction.hardware.inertia",
        Float,
        KilogramSquareMetre,
        Positive,
        "Shaft inertia",
    ),
    req(
        "induction.hardware.mechanical_efficiency",
        Float,
        NONE,
        Fraction,
        "Shaft efficiency",
    ),
    req(
        "induction.hardware.bearing",
        Choice(&["Journal", "BallBearing"]),
        NONE,
        Any,
        "Bearing",
    ),
    req(
        "induction.hardware.charge_pipe_volume",
        Float,
        CubicCentimetre,
        Positive,
        "Charge pipe volume",
    ),
    opt(
        "induction.hardware.second_bank",
        Bool,
        NONE,
        Any,
        "One turbo per bank",
    ),
    may_table("induction.hardware.wastegate", "Wastegate"),
    req(
        "induction.hardware.wastegate.fitment",
        Choice(&["Internal", "External"]),
        NONE,
        Any,
        "Fitment",
    ),
    req(
        "induction.hardware.wastegate.max_flow_area",
        Float,
        SquareMillimetre,
        Positive,
        "Open area",
    ),
    req(
        "induction.hardware.wastegate.spring_preload",
        Float,
        Pascal,
        NotNegative,
        "Cracks at this boost",
    ),
    req(
        "induction.hardware.wastegate.opening_span",
        Float,
        Pascal,
        Positive,
        "Opens fully over",
    ),
    may_table(
        "induction.hardware.wastegate.boost_controller",
        "Boost controller",
    ),
    req(
        "induction.hardware.wastegate.boost_controller.target_pressure_ratio",
        Float,
        NONE,
        Positive,
        "Target pressure ratio",
    ),
    req(
        "induction.hardware.wastegate.boost_controller.gain",
        Float,
        Pascal,
        NotNegative,
        "Gain per unit of ratio error",
    ),
    req(
        "induction.hardware.wastegate.boost_controller.authority",
        Float,
        Pascal,
        NotNegative,
        "Largest threshold reduction",
    ),
    req(
        "induction.hardware.wastegate.boost_controller.actuator_lag",
        Float,
        Second,
        NotNegative,
        "Actuator lag",
    ),
    may_table("induction.hardware.blow_off", "Blow-off valve"),
    req(
        "induction.hardware.blow_off.fitment",
        Choice(&["Atmospheric", "Recirculating"]),
        NONE,
        Any,
        "Fitment",
    ),
    req(
        "induction.hardware.blow_off.max_flow_area",
        Float,
        SquareMillimetre,
        Positive,
        "Open area",
    ),
    req(
        "induction.hardware.blow_off.spring_preload",
        Float,
        Pascal,
        NotNegative,
        "Cracks at this drop, charge pipe to manifold",
    ),
    req(
        "induction.hardware.blow_off.opening_span",
        Float,
        Pascal,
        Positive,
        "Opens fully over",
    ),
    may_table("mechanical", "Mechanical noise"),
    opt(
        "mechanical.float_rpm",
        Float,
        Rpm,
        Positive,
        "Valve float speed",
    ),
];

const CAR: &[Field] = &[
    table("acoustics", "Where the sound comes out"),
    req(
        "acoustics.tailpipes",
        List(None),
        Metre,
        Any,
        "Tailpipe ends",
    ),
    req(
        "acoustics.tailpipes[]",
        List(Some(3)),
        Metre,
        Any,
        "Place of a tailpipe end",
    ),
    req("acoustics.tailpipes[][]", Float, Metre, PLACE, "Coordinate"),
    req(
        "acoustics.intake",
        List(Some(3)),
        Metre,
        Any,
        "Place of the intake",
    ),
    req("acoustics.intake[]", Float, Metre, PLACE, "Coordinate"),
    req(
        "acoustics.block",
        List(Some(3)),
        Metre,
        Any,
        "Place of the block",
    ),
    req("acoustics.block[]", Float, Metre, PLACE, "Coordinate"),
    may_table("body", "Outline of the car"),
    opt("body.length", Float, Metre, SIZE, "Length"),
    opt("body.width", Float, Metre, Positive, "Width"),
    opt("body.height", Float, Metre, Positive, "Height"),
    opt(
        "body.ground_clearance",
        Float,
        Metre,
        NotNegative,
        "Underside above road",
    ),
    opt(
        "body.bonnet_height",
        Float,
        Metre,
        Positive,
        "Bonnet height",
    ),
    opt(
        "body.boot_height",
        Float,
        Metre,
        Positive,
        "Boot lid height",
    ),
    opt("body.cabin_front", Float, Metre, Any, "Front of the cabin"),
    opt("body.cabin_rear", Float, Metre, Any, "Rear of the cabin"),
    opt("body.cabin_width", Float, Metre, Positive, "Cabin width"),
    may_table("driveline", "Gearbox, road load and clutch"),
    table("driveline.gearbox", "Gearbox"),
    req(
        "driveline.gearbox.ratios",
        List(None),
        NONE,
        Positive,
        "Gear ratios",
    ),
    req(
        "driveline.gearbox.ratios[]",
        Float,
        NONE,
        Positive,
        "Gear ratio",
    ),
    req(
        "driveline.gearbox.final_drive",
        Float,
        NONE,
        Positive,
        "Final drive",
    ),
    table("driveline.road_load", "Road load"),
    req(
        "driveline.road_load.vehicle_mass",
        Float,
        Kilogram,
        Positive,
        "Car mass",
    ),
    req(
        "driveline.road_load.rolling_resistance",
        Float,
        NONE,
        NotNegative,
        "Rolling resistance coefficient",
    ),
    req(
        "driveline.road_load.drag_area",
        Float,
        SquareMetre,
        NotNegative,
        "Drag coefficient times frontal area",
    ),
    req(
        "driveline.road_load.wheel_radius",
        Float,
        Millimetre,
        Positive,
        "Wheel radius",
    ),
    req(
        "driveline.road_load.grade",
        Float,
        NONE,
        Any,
        "Road grade in radians",
    ),
    table("driveline.clutch", "Clutch"),
    req(
        "driveline.clutch.torque_capacity",
        Float,
        NewtonMetre,
        NotNegative,
        "Capacity",
    ),
    // The simulator holds it to 0 to 1 itself.
    req(
        "driveline.clutch.engagement",
        Float,
        NONE,
        NotNegative,
        "Pedal, 0 to 1",
    ),
];

/// Every key, a struct of the file after the other.
const PARTS: &[&[Field]] = &[
    IDENTITY_AND_BLOCK,
    CYLINDER,
    lobe!("cylinder.cam_switch.intake_high", "Intake high lobe"),
    lobe!("cylinder.cam_switch.exhaust_high", "Exhaust high lobe"),
    PISTON_RINGS_TO_EXHAUST,
    pipe_start!("exhaust.primaries[]"),
    sections!("exhaust.primaries[].sections"),
    wall!("exhaust.primaries[]"),
    COLLECTOR,
    wall!("exhaust.collector"),
    SECONDARY,
    pipe_start!("exhaust.secondary[]"),
    sections!("exhaust.secondary[].sections"),
    wall!("exhaust.secondary[]"),
    CROSSOVER_AND_SILENCERS,
    sections!("exhaust.silencers[].sections"),
    SILENCER_BODY,
    tube!("exhaust.silencers[].inlet", "Inlet tube"),
    tube!("exhaust.silencers[].outlet", "Outlet tube"),
    SILENCER_WALL,
    TAILPIPE,
    pipe_start!("exhaust.tailpipe"),
    sections!("exhaust.tailpipe.sections"),
    wall!("exhaust.tailpipe"),
    EXHAUST_END_AND_INTAKE,
    pipe_start!("intake.runners[]"),
    sections!("intake.runners[].sections"),
    wall!("intake.runners[]"),
    PLENUM_AND_THROTTLE,
    AIRBOX,
    pipe_start!("intake.airbox"),
    sections!("intake.airbox.sections"),
    wall!("intake.airbox"),
    SNORKEL,
    pipe_start!("intake.snorkel"),
    sections!("intake.snorkel.sections"),
    wall!("intake.snorkel"),
    FILTER_BOX,
    pipe_start!("intake.filter_box"),
    sections!("intake.filter_box.sections"),
    wall!("intake.filter_box"),
    TUBE,
    pipe_start!("intake.tube"),
    sections!("intake.tube.sections"),
    wall!("intake.tube"),
    INDUCTION,
    valve_voice!("mechanical.intake_valve", "Intake valve seating"),
    valve_voice!("mechanical.exhaust_valve", "Exhaust valve seating"),
    voice!("mechanical.piston_slap", "Piston slap"),
    voice!("mechanical.injector", "Injectors"),
    voice!("mechanical.timing_chain", "Timing chain"),
    voice!("mechanical.gear_whine", "Gear whine"),
    voice!("mechanical.accessory", "Accessory drive"),
    CAR,
];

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
mod key_table;
#[cfg(test)]
mod tests;
