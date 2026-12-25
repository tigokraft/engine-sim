//! Physical geometry for engine induction and exhaust plumbing.
//!
//! # Acoustic geometry vs tuning knobs
//!
//! In this simulator, acoustics are derived from physical geometry rather than
//! chosen by ear. A pipe section has a physical length, cross-sectional area,
//! and wall temperature. Reflections, wave travel delays, cavity resonances, and
//! viscothermal losses follow directly from transmission line and junction
//! scattering theory:
//!
//! - A junction of characteristic admittances $Y_i = A_i / (\rho c)$ scatters an
//!   incident wave $p_i^+$ according to the acoustic pressure junction condition:
//!   $$p_J = \frac{2 \sum Y_i p_i^+}{\sum Y_i}$$
//!   For a single primary entering a collector of outlet area $A_2$, the
//!   pressure reflection coefficient is:
//!   $$r = \frac{A_1 - A_2}{A_1 + A_2}$$
//! - A primary pipe closed at the exhaust valve and open at the collector
//!   resonates at quarter-wave intervals:
//!   $$f_n = (2n - 1) \frac{c}{4 L}$$
//! - Wave round-trip transit time along a pipe of length $L$ is:
//!   $$\tau = \frac{2 L}{c}$$

use crate::materials::Wall;
use std::f64::consts::PI;

/// Dimensions of a Helmholtz muffler chamber [SI].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MufflerGeometry {
    /// Cross-sectional area of the neck [m^2].
    pub neck_area: f64,
    /// Volume of the resonating chamber [m^3].
    pub chamber_volume: f64,
    /// Effective length of the neck [m].
    pub neck_length: f64,
    /// Sharpness of the cavity resonance [-].
    pub q: f64,
    /// How much of the output comes from the resonant path, `0..=1` [-].
    pub resonant_mix: f64,
}

impl Default for MufflerGeometry {
    /// A road-car rear muffler: roughly 8 litres of chamber behind a 50 mm neck,
    /// which lands the cavity near 120 Hz on hot gas.
    fn default() -> Self {
        Self {
            neck_area: PI * 0.025f64.powi(2),
            chamber_volume: 8.0e-3,
            neck_length: 0.10,
            q: 1.6,
            resonant_mix: 0.62,
        }
    }
}

mod shape;

pub use shape::{bend_loss, BendSpan, Section, Shape};

/// A pipe [SI]: one straight cylinder, or a list of sections (see [`Shape`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PipeSection {
    /// Centerline length of the pipe section [m].
    pub length: f64,
    /// Internal cross-sectional area [m^2].
    pub area: f64,
    /// Wall temperature for viscothermal boundary condition [K].
    pub wall_temperature: f64,
    /// What it is made of.
    pub shape: Shape,
    /// Its wall, where it states one; else [`Wall::standard`].
    pub wall: Option<Wall>,
}

impl PipeSection {
    /// Creates a pipe section from length, cross-sectional area, and wall temperature.
    pub const fn new(length: f64, area: f64, wall_temperature: f64) -> Self {
        Self {
            length,
            area,
            wall_temperature,
            shape: Shape::Straight,
            wall: None,
        }
    }

    /// Creates a cylindrical pipe section from length and internal bore diameter [m].
    pub fn from_diameter(length: f64, diameter: f64, wall_temperature: f64) -> Self {
        let radius = diameter * 0.5;
        Self {
            length,
            area: PI * radius * radius,
            wall_temperature,
            shape: Shape::Straight,
            wall: None,
        }
    }

    /// Internal bore diameter [m].
    pub fn diameter(&self) -> f64 {
        2.0 * (self.area / PI).sqrt()
    }

    /// Internal volume of this section [m^3].
    pub fn volume(&self) -> f64 {
        self.length * self.area
    }
}

/// Collector junction where multiple primary exhaust runners converge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Collector {
    /// Number of inlet runners feeding into the collector.
    pub inlets: usize,
    /// Cross-sectional area of the collector outlet [m^2].
    pub outlet_area: f64,
    /// Length of the converging taper transition [m].
    pub taper_length: f64,
}

impl Collector {
    /// Creates a new collector junction specification.
    pub const fn new(inlets: usize, outlet_area: f64, taper_length: f64) -> Self {
        Self {
            inlets,
            outlet_area,
            taper_length,
        }
    }

    /// Creates a collector junction from inlet count, outlet diameter [m], and taper length [m].
    pub fn from_diameter(inlets: usize, outlet_diameter: f64, taper_length: f64) -> Self {
        let radius = outlet_diameter * 0.5;
        Self {
            inlets,
            outlet_area: PI * radius * radius,
            taper_length,
        }
    }

    /// Internal bore diameter of the collector outlet [m].
    pub fn outlet_diameter(&self) -> f64 {
        2.0 * (self.outlet_area / PI).sqrt()
    }
}

/// Acoustic crossover connecting exhaust banks.
#[derive(Debug, Clone, PartialEq)]
pub enum Crossover {
    /// Independent dual exhaust system with no bank link.
    None,
    /// Perpendicular balance tube between banks.
    HPipe {
        /// Distance from the collector, or from the end of the last silencer
        /// it sits behind [m].
        position: f64,
        /// Cross-sectional area of the balance tube [m^2].
        area: f64,
        /// Silencers of the list it sits behind, or 0 to sit ahead of the
        /// turbine and all that follows it.
        after_silencers: usize,
    },
    /// Two pipes that touch and share a window; each runs straight on.
    XPipe {
        /// Distance from the collector, or from the end of the last silencer
        /// it sits behind [m].
        position: f64,
        /// Area of the opening where the pipes meet [m^2]. Left out, it is one
        /// bore of the collector's outlet, which is an estimate.
        window_area: Option<f64>,
        /// Silencers of the list it sits behind, or 0 to sit ahead of the
        /// turbine and all that follows it.
        after_silencers: usize,
    },
    /// 180-degree bundle crossover pairing cylinders firing 360 deg apart.
    Balance180,
}

/// Silencing element fitted in an exhaust system.
#[derive(Debug, Clone, PartialEq)]
pub enum Silencer {
    /// Open pipe with no expansion or damping device fitted.
    Straight,
    /// Reactive resonator chamber with a tuned neck.
    Helmholtz(MufflerGeometry),
    /// Sudden cross-sectional area expansion chamber.
    ExpansionChamber {
        /// Length of the expansion cavity [m].
        length: f64,
        /// Ratio of chamber cross-sectional area to pipe area $A_{\text{chamber}} / A_{\text{pipe}}$ [-].
        area_ratio: f64,
        /// Number of expansion stages in series.
        stages: usize,
    },
    /// A plain run of pipe between silencers. Its wall is at the tailpipe's
    /// temperature, as every silencer's is. The lumped models take it as an
    /// [`Absorptive`](Silencer::Absorptive) core with no packing.
    Pipe(PipeSection),
    /// Straight-through packed perforated core silencer with resistive packing.
    Absorptive {
        /// Length of the packed silencer body [m].
        length: f64,
        /// Core flow area [m^2].
        area: f64,
        /// Radial depth of packing between the perforated core and the shell [m].
        ///
        /// What decides which half of the spectrum the silencer takes. Porous
        /// packing does work against the gas only where the gas is moving, and
        /// the particle velocity of a wave is greatest a quarter wavelength
        /// from a rigid surface — the shell. So a layer of depth $t$ starts
        /// absorbing near $c / 4t$ and is fully effective above it, which is
        /// why a thin wrap kills only the hiss and a deep one reaches down into
        /// the midrange.
        packing_thickness: f64,
        /// Absorption coefficient of the packing material, `0..=1` [-].
        ///
        /// A property of the wool, not of the silencer: how much of the energy
        /// reaching it that the fibre bed takes rather than returns, near 0.8
        /// for the mineral and glass wools these are packed with. The
        /// decibels per metre follow from it and the core bore, by
        /// [`sabine_attenuation_db_per_m`](crate::audio::waveguide::sabine_attenuation_db_per_m).
        packing_absorption: f64,
    },
    /// A catalytic converter: a monolith of many narrow channels between two
    /// cones.
    Catalyst {
        /// Length of the substrate [m].
        length: f64,
        /// Area of the substrate's face [m^2].
        area: f64,
        /// Channels per square inch of face, the number substrates are sold by.
        cells_per_square_inch: f64,
        /// Share of the face that is open channel [-].
        open_area_ratio: f64,
    },
    /// One rear muffler every bank ends in, with tailpipes of its own. What
    /// follows it in the list is fitted to each way out.
    SharedMuffler(Muffler),
    /// Side-branch quarter-wave destructive interference stub (drone killer).
    QuarterWaveStub {
        /// Length of the closed stub [m].
        length: f64,
        /// Cross-sectional area of the stub pipe [m^2].
        area: f64,
    },
}

/// A tube through a muffler's shell: perforated, with packing round it unless
/// its depth is zero [SI].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MufflerTube {
    /// [m].
    pub length: f64,
    /// Bore of the perforated core [m].
    pub diameter: f64,
    /// Radial depth of the packing round it [m].
    pub packing_thickness: f64,
}

/// A chamber muffler shared by the banks [SI].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Muffler {
    /// Volume of the shell [m^3].
    pub volume: f64,
    /// Length of the chamber along the box [m].
    pub length: f64,
    /// The tube each bank's pipe enters through.
    pub inlet: MufflerTube,
    /// Number of ways out, each to a tailpipe of its own.
    pub outlets: usize,
    /// The tube each way out leaves through.
    pub outlet: MufflerTube,
}

/// Geometric description of an exhaust turbine housing [SI].
///
/// A turbine is not one of the [`Silencer`] fitments a preset picks freely —
/// it is a fixed hardware restriction that sits between the collector and the
/// downstream silencer chain whenever the engine is turbocharged, with its
/// own reflection, dissipation and dispersion. See
/// [`crate::audio::waveguide::Turbine`] for the acoustic element this
/// geometry builds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurbineGeometry {
    /// Housing area/radius ratio, in the units turbo catalogues quote it in
    /// [in^2/in]. Smaller is a tighter nozzle: more reflection, more back
    /// pressure, faster spool once a shaft exists to spool for (see
    /// `docs/TURBO_PLAN.md`'s TB2). Typical automotive single-turbo housings
    /// run roughly 0.4 to 1.5.
    pub housing_ar: f64,
    /// Wheel blade count, for the blade-pass acoustic content [-].
    pub blade_count: u32,
    /// Number of separate volutes the housing casts, and so how many
    /// independent exhaust inlets it accepts.
    pub scrolls: TurbineScrolls,
}

/// How many separate volutes a turbine housing casts.
///
/// A single-scroll housing merges every feeding cylinder's pulses into one
/// nozzle before the wheel ever sees them. A twin-scroll housing keeps two
/// groups of pulses apart in two separate volutes all the way to the wheel,
/// which is why it is not just a smaller single-scroll housing wearing a
/// different name: see `docs/TURBO_PLAN.md`'s TB5.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TurbineScrolls {
    /// One volute, one merged inlet.
    #[default]
    Single,
    /// Two volutes, two independent inlets sharing one wheel.
    Twin,
}

impl TurbineGeometry {
    /// Effective nozzle throat area as a fraction of the upstream pipe area [-].
    ///
    /// A/R is the element's one tuning number, but there is no universal
    /// formula relating it to a throat-to-pipe area ratio — that depends on
    /// the specific wheel and scroll, which nothing here models yet. This
    /// uses a documented, monotonic mapping centred on a mid-size
    /// single-turbo housing (0.7 in^2/in) reaching about half the pipe area,
    /// tightening or opening from there, which is enough to give A/R the
    /// right *direction* of effect on reflection and back pressure until a
    /// real map replaces it.
    pub fn throat_area_ratio(&self) -> f64 {
        (0.5 * self.housing_ar.max(0.05) / 0.7).clamp(0.15, 0.95)
    }

    /// A representative reduced flow this housing is calibrated at [kg/s],
    /// used to scale [`Self::throat_area_ratio`] against a real turbine map's
    /// reduced flow axis in [`Self::operating_area_ratio`].
    pub const REFERENCE_REDUCED_FLOW: f64 = 0.15;

    /// Effective throat area ratio at the turbine's actual operating point.
    ///
    /// [`Self::throat_area_ratio`] is a fixed nominal figure calibrated at
    /// [`Self::REFERENCE_REDUCED_FLOW`]; TB3 closes the loop with a real
    /// [`crate::physics::turbine::TurbineMap`], so the wheel's actual reduced
    /// flow — proportional to its effective flow area at fixed inlet
    /// conditions, the same way corrected flow is portable across them — can
    /// scale that nominal area up or down from the map reading instead of
    /// leaving it fixed regardless of how hard the wheel is being asked to work.
    pub fn operating_area_ratio(&self, reduced_flow: f64) -> f64 {
        (self.throat_area_ratio() * reduced_flow.max(1e-4) / Self::REFERENCE_REDUCED_FLOW)
            .clamp(0.05, 1.5)
    }
}

/// The walls of what is not a [`PipeSection`], where stated; else
/// [`Wall::standard`].
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Shells {
    /// The collector's taper, and the crossover's own pipes [m].
    pub collector: Option<Wall>,
    /// The shell of each silencer of the list, in its order; a plain pipe's
    /// wall is its own.
    pub silencers: Vec<Option<Wall>>,
}

/// Complete geometric description of an engine's exhaust system [SI].
#[derive(Debug, Clone, PartialEq)]
pub struct ExhaustSystem {
    /// Metal and thickness of the collector and of each silencer.
    pub shells: Shells,
    /// Primary exhaust runners from cylinder ports to collector.
    pub primaries: Vec<PipeSection>,
    /// Collector junction uniting primary runners.
    pub collector: Collector,
    /// Secondary pipes downstream of the primary collector.
    pub secondary: Vec<PipeSection>,
    /// Bank crossover junction.
    pub crossover: Crossover,
    /// Silencer elements in order from upstream to downstream.
    pub silencers: Vec<Silencer>,
    /// Final tailpipe section discharging to atmosphere.
    pub tailpipe: PipeSection,
    /// Whether the tailpipe exit features an acoustic flange (baffle reflection boundary).
    pub tailpipe_flanged: bool,
    /// Whether an active exhaust cutout / bypass valve is fitted to this
    /// system, independent of whether it is currently open.
    ///
    /// Fitment is geometry — it never changes once the car is built. Whether
    /// the valve is open right now is state, and lives on the per-frame
    /// snapshot instead (see [`crate::audio::dsp::EngineSnapshot::exhaust_cutout`]);
    /// it defaults closed on every path that constructs one, so a preset that
    /// merely has the valve fitted sounds identical to one that does not until
    /// something actually opens it.
    pub cutout_fitted: bool,
    /// Turbine housing, if the engine is turbocharged.
    ///
    /// Unlike a cutout this is not live state: a turbine is a fixed
    /// restriction that is always in the exhaust path once fitted, cutout
    /// state notwithstanding.
    pub turbine: Option<TurbineGeometry>,
}

/// Layout and sizing of the engine throttle mechanism.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ThrottleLayout {
    /// Single central throttle body feeding a common plenum.
    Single {
        /// Throttle bore diameter [m].
        bore: f64,
    },
    /// Individual throttle bodies (ITBs) at each intake runner mouth.
    IndividualBodies {
        /// Throttle bore diameter per cylinder [m].
        bore: f64,
    },
}

/// Complete geometric description of an engine's intake system [SI].
#[derive(Debug, Clone, PartialEq)]
pub struct IntakeSystem {
    /// Intake runners from plenum/ambient to cylinder intake valves.
    pub runners: Vec<PipeSection>,
    /// Volume of the central intake plenum chamber [m^3].
    pub plenum_volume: f64,
    /// Throttle sizing and arrangement.
    pub throttle: ThrottleLayout,
    /// Upstream airbox volume/filter duct, if fitted.
    pub airbox: Option<PipeSection>,
    /// Air inlet snorkel / feed tract from exterior atmosphere, if fitted.
    pub snorkel: Option<PipeSection>,
    /// A filter box ahead of the airbox, the filter in its middle. Fitted
    /// with `tube`, never without: the airbox is then the plenum and holds no
    /// filter of its own.
    pub filter_box: Option<PipeSection>,
    /// The duct from the filter box to the airbox.
    pub tube: Option<PipeSection>,
    /// Whether runner entries feature flared velocity stack trumpets.
    pub trumpet_flanged: bool,
}

impl ExhaustSystem {
    /// Creates an open-headers exhaust configuration.
    ///
    /// The primaries merge at the collector and discharge directly to atmosphere
    /// through a short header exit stub (60 mm), with no silencers, no expansion
    /// chambers, and no long tailpipe.
    pub fn open_headers(primaries: Vec<PipeSection>, collector: Collector) -> Self {
        let outlet_d = collector.outlet_diameter();
        Self {
            shells: Shells::default(),
            primaries,
            collector,
            secondary: Vec::new(),
            crossover: Crossover::None,
            silencers: Vec::new(),
            tailpipe: PipeSection::from_diameter(0.06, outlet_d, 800.0),
            tailpipe_flanged: false,
            cutout_fitted: true,
            turbine: None,
        }
    }

    /// Converts this exhaust system into an open-headers configuration.
    ///
    /// Clearing the silencers and shortening the tailpipe already is open
    /// headers; fitment is left exactly as it was rather than forced to
    /// `true`, so a system with no cutout fitted does not gain one by having
    /// its silencers taken off.
    pub fn into_open_headers(mut self) -> Self {
        let outlet_d = self.collector.outlet_diameter();
        self.silencers.clear();
        self.secondary.clear();
        self.crossover = Crossover::None;
        self.tailpipe = PipeSection::from_diameter(0.06, outlet_d, 800.0);
        self
    }

    /// Converts this exhaust system into an unbaffled straight pipe system (no silencers).
    ///
    /// Clearing the silencer list already is the straight pipe; fitment is
    /// left untouched. Setting it here as well used to make the mode
    /// indistinguishable from a preset whose cutout was open to begin with —
    /// the exact bug this system's `cutout_fitted` split exists to close.
    pub fn into_straight_pipe(mut self) -> Self {
        self.silencers.clear();
        self
    }

    /// Returns whether this exhaust system is an open-headers setup (no silencers and short tailpipe).
    pub fn is_open_headers(&self) -> bool {
        self.silencers.is_empty() && self.tailpipe.length <= 0.15
    }

    /// Returns whether this exhaust system is a straight pipe setup (no silencers, full-length tailpipe).
    pub fn is_straight_pipe(&self) -> bool {
        self.silencers.is_empty() && !self.is_open_headers()
    }

    /// Area of a primary runner [m^2].
    ///
    /// When primaries vary slightly in area, this returns their arithmetic mean.
    pub fn primary_area(&self) -> f64 {
        if self.primaries.is_empty() {
            0.0
        } else {
            self.primaries.iter().map(|p| p.area).sum::<f64>() / self.primaries.len() as f64
        }
    }

    /// Characteristic centerline length of primary runners [m].
    pub fn primary_length(&self) -> f64 {
        if self.primaries.is_empty() {
            0.0
        } else {
            self.primaries.iter().map(|p| p.length).sum::<f64>() / self.primaries.len() as f64
        }
    }

    /// Mean primary length of the cylinders that actually feed one bank [m].
    ///
    /// Bank membership comes from the firing table, not from position in the
    /// primary list. A cross-plane V8's left bank is cylinders 1, 3, 4 and 8;
    /// averaging the first four entries instead describes an engine nobody
    /// built, and on an unequal-length header the two answers differ by enough
    /// to move the tuned peak.
    pub fn primary_length_for_cylinders(&self, cylinders: &[usize]) -> f64 {
        if self.primaries.is_empty() {
            return 0.0;
        }
        let mut total = 0.0;
        let mut count = 0usize;
        for &c in cylinders {
            if let Some(pipe) = self.primaries.get(c) {
                total += pipe.length;
                count += 1;
            }
        }
        if count == 0 {
            self.primary_length()
        } else {
            total / count as f64
        }
    }

    /// Acoustic reflection coefficient at the collector junction:
    /// $$r = \frac{A_{\text{primary}} - A_{\text{outlet}}}{A_{\text{primary}} + A_{\text{outlet}}}$$
    ///
    /// For an expansion into a larger collector outlet ($A_{\text{outlet}} > A_{\text{primary}}$),
    /// this value is negative, corresponding to the expected acoustic phase inversion at an open end.
    pub fn collector_reflection(&self) -> f64 {
        let a1 = self.primary_area();
        let a2 = self.collector.outlet_area;
        if a1 + a2 > 0.0 {
            (a1 - a2) / (a1 + a2)
        } else {
            0.0
        }
    }

    /// Quarter-wave fundamental resonance frequency of the primary runner [Hz]:
    /// $$f_0 = \frac{c}{4 L}$$
    pub fn primary_quarter_wave_hz(&self, speed_of_sound: f64) -> f64 {
        let l = self.primary_length();
        if l > 0.0 {
            speed_of_sound / (4.0 * l)
        } else {
            0.0
        }
    }

    /// Round-trip wave propagation delay along the primary runner [s]:
    /// $$\tau = \frac{2 L}{c}$$
    pub fn primary_round_trip_seconds(&self, speed_of_sound: f64) -> f64 {
        let l = self.primary_length();
        if speed_of_sound > 0.0 {
            2.0 * l / speed_of_sound
        } else {
            0.0
        }
    }

    /// Derives effective Helmholtz/muffler cavity geometry from the silencer list.
    pub fn muffler_geometry(&self) -> MufflerGeometry {
        for s in &self.silencers {
            match s {
                Silencer::Helmholtz(geo) => return *geo,
                Silencer::ExpansionChamber {
                    length,
                    area_ratio,
                    stages,
                } => {
                    let a_pipe = self.primary_area().max(1e-4);
                    let st = (*stages).max(1) as f64;
                    return MufflerGeometry {
                        neck_area: a_pipe,
                        chamber_volume: length * a_pipe * area_ratio * st,
                        neck_length: (length / (2.0 * st)).max(0.04),
                        q: 1.2 + 0.3 * st,
                        resonant_mix: (0.35 + 0.10 * st).clamp(0.0, 0.85),
                    };
                }
                Silencer::Absorptive {
                    length,
                    area,
                    packing_thickness: _,
                    packing_absorption: _,
                } => {
                    return MufflerGeometry {
                        neck_area: *area,
                        chamber_volume: length * area * 2.5,
                        neck_length: length * 0.2,
                        q: 0.8,
                        resonant_mix: 0.20,
                    };
                }
                Silencer::Pipe(pipe) => {
                    return MufflerGeometry {
                        neck_area: pipe.area,
                        chamber_volume: pipe.length * pipe.area * 2.5,
                        neck_length: pipe.length * 0.2,
                        q: 0.8,
                        resonant_mix: 0.20,
                    };
                }
                Silencer::QuarterWaveStub { length, area } => {
                    return MufflerGeometry {
                        neck_area: *area,
                        chamber_volume: length * area,
                        neck_length: 0.05,
                        q: 2.2,
                        resonant_mix: 0.35,
                    };
                }
                Silencer::SharedMuffler(muffler) => {
                    let a_pipe = self.primary_area().max(1e-4);
                    return MufflerGeometry {
                        neck_area: a_pipe,
                        chamber_volume: 0.5 * muffler.volume,
                        neck_length: muffler.inlet.length.max(0.04),
                        q: 1.2,
                        resonant_mix: 0.45,
                    };
                }
                Silencer::Catalyst { .. } | Silencer::Straight => continue,
            }
        }
        // Straight-through or no silencer: bypass resonance
        MufflerGeometry {
            neck_area: 0.0,
            chamber_volume: 0.0,
            neck_length: 0.0,
            q: 1.0,
            resonant_mix: 0.0,
        }
    }

    /// Sets whether the exhaust system has an active cutout bypass fitted.
    pub fn with_cutout_fitted(mut self, cutout_fitted: bool) -> Self {
        self.cutout_fitted = cutout_fitted;
        self
    }

    /// Calculates steady-state exhaust back pressure [Pa] for a given mass flow [kg/s].
    ///
    /// Silencer elements introduce expansion and resistive losses that increase
    /// manifold pressure. When the cutout is open, exhaust pulses bypass the
    /// silencer chain, lowering the back pressure. `cutout_open` is the live
    /// state, not [`Self::cutout_fitted`] — a fitted-but-closed cutout leaves
    /// back pressure exactly as if none were fitted at all.
    ///
    /// `turbine_reduced_flow`, when a turbine is fitted, is its actual reduced
    /// flow off a real [`crate::physics::turbine::TurbineMap`] reading —
    /// see `docs/TURBO_PLAN.md`'s TB3 — and scales the fixed nominal
    /// restriction from [`TurbineGeometry::throat_area_ratio`] to the
    /// housing's actual operating point via
    /// [`TurbineGeometry::operating_area_ratio`]. `None` keeps TB0's fixed
    /// figure, for callers with no live turbine state to feed it.
    pub fn back_pressure(
        &self,
        mass_flow: f64,
        cutout_open: bool,
        turbine_reduced_flow: Option<f64>,
    ) -> f64 {
        if mass_flow <= 0.0 {
            return 0.0;
        }
        let rho = 0.45; // nominal hot exhaust gas density [kg/m^3]
        let a_prim = self.primary_area().max(1e-4);
        let a_coll = self.collector.outlet_area.max(1e-4);
        let a_tail = self.tailpipe.area.max(1e-4);

        let mut k_total = 0.5 / (a_prim * a_prim) + 0.3 / (a_coll * a_coll);

        let d_tail = self.tailpipe.diameter().max(0.01);
        let f_tail = 0.02 * (self.tailpipe.length / d_tail) + 1.0;
        k_total += f_tail / (a_tail * a_tail);

        if !cutout_open {
            for silencer in &self.silencers {
                match silencer {
                    Silencer::ExpansionChamber {
                        area_ratio, stages, ..
                    } => {
                        let m = area_ratio.max(1.1);
                        let k_stage = (1.0 - 1.0 / m).powi(2) + 0.5 * (1.0 - 1.0 / m);
                        k_total += (*stages as f64) * k_stage / (a_coll * a_coll);
                    }
                    Silencer::Absorptive { length, area, .. } => {
                        let a = area.max(1e-4);
                        let d = (4.0 * a / std::f64::consts::PI).sqrt();
                        let k_abs = 0.25 + 0.4 * (length / d);
                        k_total += k_abs / (a * a);
                    }
                    Silencer::Pipe(pipe) => {
                        let a = pipe.area.max(1e-4);
                        let d = (4.0 * a / std::f64::consts::PI).sqrt();
                        k_total += (0.25 + 0.4 * (pipe.length / d)) / (a * a);
                    }
                    Silencer::Helmholtz(_) | Silencer::QuarterWaveStub { .. } => {
                        k_total += 0.20 / (a_coll * a_coll);
                    }
                    Silencer::Catalyst {
                        length,
                        area,
                        cells_per_square_inch,
                        open_area_ratio,
                    } => {
                        // Laminar channel resistance, as a loss coefficient.
                        let d = crate::physics::gas_elements::channel_diameter(
                            *cells_per_square_inch,
                            *open_area_ratio,
                        );
                        let resistance =
                            crate::physics::gas_elements::monolith_resistivity(d) * length;
                        let open = (area * open_area_ratio).max(1e-6);
                        k_total += 2.0 * resistance / (mass_flow * open);
                    }
                    Silencer::SharedMuffler(_) => {
                        k_total += 1.5 / (a_coll * a_coll);
                    }
                    Silencer::Straight => {}
                }
            }
        }

        // A turbine is a fixed hardware restriction, not a bypassable
        // muffler stage, so it pays regardless of the cutout: engine breathes
        // through the wheel whether or not the tailpipe silencer is skipped.
        if let Some(turbine) = &self.turbine {
            let throat_ratio = match turbine_reduced_flow {
                Some(reduced_flow) => turbine.operating_area_ratio(reduced_flow),
                None => turbine.throat_area_ratio(),
            }
            .max(0.05);
            let a_throat = (a_coll * throat_ratio).max(1e-6);
            // Contraction into the nozzle plus real dissipation in the wheel:
            // unlike the venturi algebra above for a silencer's reversible
            // area steps, energy lost to the wheel does not recover on the
            // far side, so this is a plain orifice coefficient referred to
            // the throat area a tighter housing shrinks.
            let k_turbine = 1.5;
            k_total += k_turbine / (a_throat * a_throat);
        }

        0.5 * (mass_flow * mass_flow / rho) * k_total
    }
}

impl IntakeSystem {
    /// Mean centerline length of the intake runners [m].
    pub fn runner_length(&self) -> f64 {
        if self.runners.is_empty() {
            0.0
        } else {
            self.runners.iter().map(|p| p.length).sum::<f64>() / self.runners.len() as f64
        }
    }

    /// Mean cross-sectional area of the intake runners [m^2].
    pub fn runner_area(&self) -> f64 {
        if self.runners.is_empty() {
            0.0
        } else {
            self.runners.iter().map(|p| p.area).sum::<f64>() / self.runners.len() as f64
        }
    }

    /// Quarter-wave ram resonance frequency of an intake runner [Hz]:
    /// $$f_0 = \frac{c}{4 L}$$
    pub fn runner_quarter_wave_hz(&self, speed_of_sound: f64) -> f64 {
        let l = self.runner_length();
        if l > 0.0 {
            speed_of_sound / (4.0 * l)
        } else {
            0.0
        }
    }

    /// Helmholtz resonance frequency of the intake plenum and runners [Hz].
    pub fn helmholtz_resonance_hz(&self, speed_of_sound: f64) -> Option<f64> {
        if self.plenum_volume <= 0.0 || self.runners.is_empty() {
            return None;
        }
        let total_area: f64 = self.runners.iter().map(|p| p.area).sum();
        let l_eff = self.runner_length() + 0.6 * (self.runner_area() / PI).sqrt();
        if l_eff > 0.0 {
            let f =
                (speed_of_sound / (2.0 * PI)) * (total_area / (self.plenum_volume * l_eff)).sqrt();
            Some(f)
        } else {
            None
        }
    }

    /// Default intake system geometry for a given cylinder count.
    pub fn default_for_cylinders(cylinders: usize) -> Self {
        let n = cylinders.max(1);
        Self {
            runners: vec![PipeSection::from_diameter(0.30, 0.042, 310.0); n],
            plenum_volume: 0.5e-3 * n as f64,
            throttle: ThrottleLayout::Single {
                bore: (0.040 + 0.005 * n as f64).min(0.085),
            },
            airbox: Some(PipeSection::from_diameter(0.20, 0.070, 300.0)),
            snorkel: Some(PipeSection::from_diameter(0.35, 0.065, 300.0)),
            filter_box: None,
            tube: None,
            trumpet_flanged: true,
        }
    }
}

impl ExhaustSystem {
    /// Default exhaust system geometry for a given cylinder count and bank count.
    pub fn default_for_cylinders(cylinders: usize, banks: usize) -> Self {
        let n = cylinders.max(1);
        let b = banks.max(1);
        let per_bank = (n / b).max(1);
        let primary = PipeSection::from_diameter(0.45, 0.040, 850.0);
        let collector_outlet_d = match per_bank {
            1 | 2 => 0.050,
            3 | 4 => 0.060,
            5 | 6 => 0.065,
            _ => 0.070,
        };
        Self {
            shells: Shells::default(),
            primaries: vec![primary; n],
            collector: Collector::from_diameter(per_bank, collector_outlet_d, 0.15),
            secondary: vec![],
            crossover: if b > 1 {
                Crossover::HPipe {
                    position: 0.80,
                    area: PI * 0.022 * 0.022,
                    after_silencers: 0,
                }
            } else {
                Crossover::None
            },
            silencers: vec![Silencer::Helmholtz(MufflerGeometry::default())],
            tailpipe: PipeSection::from_diameter(1.2, collector_outlet_d, 600.0),
            tailpipe_flanged: false,
            cutout_fitted: false,
            turbine: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn collector_reflection_matches_area_ratio() {
        let primary = PipeSection::from_diameter(0.40, 0.038, 800.0);
        let collector = Collector::from_diameter(4, 0.054, 0.12);
        let exhaust = ExhaustSystem {
            shells: Default::default(),
            primaries: vec![primary; 4],
            collector,
            secondary: vec![],
            crossover: Crossover::None,
            silencers: vec![Silencer::Straight],
            tailpipe: PipeSection::from_diameter(1.0, 0.054, 600.0),
            tailpipe_flanged: false,
            cutout_fitted: false,
            turbine: None,
        };

        let a1 = primary.area;
        let a2 = collector.outlet_area;
        let expected = (a1 - a2) / (a1 + a2);
        let actual = exhaust.collector_reflection();
        assert!((actual - expected).abs() < 1e-12);
        assert!(actual < 0.0, "expansion into collector inverts phase");
    }

    #[test]
    fn primary_quarter_wave_resonates_at_c_over_four_l() {
        let length = 0.42;
        let primary = PipeSection::from_diameter(length, 0.041, 800.0);
        let exhaust = ExhaustSystem {
            shells: Default::default(),
            primaries: vec![primary; 8],
            collector: Collector::from_diameter(4, 0.065, 0.15),
            secondary: vec![],
            crossover: Crossover::None,
            silencers: vec![],
            tailpipe: PipeSection::from_diameter(1.0, 0.065, 600.0),
            tailpipe_flanged: false,
            cutout_fitted: false,
            turbine: None,
        };

        let c = 550.0; // speed of sound on hot exhaust gas
        let expected = c / (4.0 * length);
        assert!((exhaust.primary_quarter_wave_hz(c) - expected).abs() < 1e-12);
    }

    #[test]
    fn primary_round_trip_matches_two_l_over_c() {
        let length = 0.55;
        let primary = PipeSection::from_diameter(length, 0.044, 800.0);
        let exhaust = ExhaustSystem {
            shells: Default::default(),
            primaries: vec![primary; 8],
            collector: Collector::from_diameter(4, 0.060, 0.15),
            secondary: vec![],
            crossover: Crossover::None,
            silencers: vec![],
            tailpipe: PipeSection::from_diameter(1.0, 0.060, 600.0),
            tailpipe_flanged: false,
            cutout_fitted: false,
            turbine: None,
        };

        let c = 580.0;
        let expected = 2.0 * length / c;
        assert!((exhaust.primary_round_trip_seconds(c) - expected).abs() < 1e-12);
    }

    #[test]
    fn open_headers_removes_silencers_and_shortens_tailpipe() {
        let primary = PipeSection::from_diameter(0.50, 0.044, 800.0);
        let collector = Collector::from_diameter(4, 0.060, 0.15);
        let muffled = ExhaustSystem {
            shells: Default::default(),
            primaries: vec![primary; 4],
            collector,
            secondary: vec![],
            crossover: Crossover::None,
            silencers: vec![Silencer::ExpansionChamber {
                length: 0.60,
                area_ratio: 5.0,
                stages: 2,
            }],
            tailpipe: PipeSection::from_diameter(1.5, 0.060, 600.0),
            tailpipe_flanged: false,
            cutout_fitted: false,
            turbine: None,
        };
        assert!(!muffled.is_open_headers());

        let open = muffled.into_open_headers();
        assert!(open.is_open_headers());
        assert!(open.silencers.is_empty());
        assert!(open.tailpipe.length <= 0.10);
        // Fitment is untouched by the conversion: this system had no cutout
        // fitted, and clearing the silencers does not give it one.
        assert!(!open.cutout_fitted);
    }

    #[test]
    fn straight_pipe_removes_silencers_and_preserves_tailpipe() {
        let primary = PipeSection::from_diameter(0.50, 0.044, 800.0);
        let collector = Collector::from_diameter(4, 0.060, 0.15);
        let muffled = ExhaustSystem {
            shells: Default::default(),
            primaries: vec![primary; 4],
            collector,
            secondary: vec![],
            crossover: Crossover::None,
            silencers: vec![Silencer::ExpansionChamber {
                length: 0.60,
                area_ratio: 5.0,
                stages: 2,
            }],
            tailpipe: PipeSection::from_diameter(1.5, 0.060, 600.0),
            tailpipe_flanged: false,
            cutout_fitted: false,
            turbine: None,
        };
        let straight = muffled.into_straight_pipe();
        assert!(straight.is_straight_pipe());
        assert!(!straight.is_open_headers());
        assert!(straight.silencers.is_empty());
        assert!((straight.tailpipe.length - 1.5).abs() < 1e-12);
        // Fitment is untouched: clearing the silencer list is the straight
        // pipe, and setting it here too would make this mode indistinguishable
        // from a preset whose cutout was open from the start.
        assert!(!straight.cutout_fitted);
    }

    #[test]
    fn a_tighter_housing_gives_a_smaller_throat() {
        let tight = TurbineGeometry {
            housing_ar: 0.35,
            blade_count: 9,
            scrolls: TurbineScrolls::Single,
        };
        let open = TurbineGeometry {
            housing_ar: 1.4,
            blade_count: 9,
            scrolls: TurbineScrolls::Single,
        };
        assert!(
            tight.throat_area_ratio() < open.throat_area_ratio(),
            "a smaller A/R should give a smaller throat: tight={:.3}, open={:.3}",
            tight.throat_area_ratio(),
            open.throat_area_ratio()
        );
    }

    fn exhaust_with_turbine(turbine: Option<TurbineGeometry>) -> ExhaustSystem {
        let primary = PipeSection::from_diameter(0.45, 0.044, 900.0);
        ExhaustSystem {
            shells: Default::default(),
            primaries: vec![primary; 4],
            collector: Collector::from_diameter(4, 0.060, 0.15),
            secondary: vec![],
            crossover: Crossover::None,
            silencers: vec![Silencer::Straight],
            tailpipe: PipeSection::from_diameter(1.2, 0.060, 600.0),
            tailpipe_flanged: false,
            cutout_fitted: false,
            turbine,
        }
    }

    #[test]
    fn back_pressure_rises_with_a_turbine_fitted() {
        let mass_flow = 0.08;
        let bare = exhaust_with_turbine(None).back_pressure(mass_flow, false, None);
        let fitted = exhaust_with_turbine(Some(TurbineGeometry {
            housing_ar: 0.7,
            blade_count: 9,
            scrolls: TurbineScrolls::Single,
        }))
        .back_pressure(mass_flow, false, None);
        assert!(
            fitted > bare,
            "fitting a turbine should raise back pressure: bare={bare:.1}, fitted={fitted:.1}"
        );
    }

    #[test]
    fn back_pressure_falls_with_a_larger_housing() {
        let mass_flow = 0.08;
        let tight = exhaust_with_turbine(Some(TurbineGeometry {
            housing_ar: 0.4,
            blade_count: 9,
            scrolls: TurbineScrolls::Single,
        }))
        .back_pressure(mass_flow, false, None);
        let open = exhaust_with_turbine(Some(TurbineGeometry {
            housing_ar: 1.2,
            blade_count: 9,
            scrolls: TurbineScrolls::Single,
        }))
        .back_pressure(mass_flow, false, None);
        assert!(
            open < tight,
            "a larger A/R should lower back pressure: tight={tight:.1}, open={open:.1}"
        );
    }

    #[test]
    fn turbine_back_pressure_ignores_the_cutout() {
        // The cutout bypasses the muffler chain, not a fixed hardware
        // restriction: an engine pays for its turbine whether or not the
        // tailpipe silencer is skipped.
        let mass_flow = 0.08;
        let turbine = Some(TurbineGeometry {
            housing_ar: 0.7,
            blade_count: 9,
            scrolls: TurbineScrolls::Single,
        });
        let with_turbine_closed =
            exhaust_with_turbine(turbine).back_pressure(mass_flow, false, None);
        let with_turbine_open = exhaust_with_turbine(turbine).back_pressure(mass_flow, true, None);
        assert!(
            (with_turbine_closed - with_turbine_open).abs() < 1e-9,
            "the turbine's own term must not move with the cutout: \
             closed={with_turbine_closed:.3}, open={with_turbine_open:.3}"
        );

        let no_turbine_open_cutout =
            exhaust_with_turbine(None).back_pressure(mass_flow, true, None);
        assert!(
            with_turbine_open > no_turbine_open_cutout,
            "the turbine's own term should still raise back pressure with the \
             cutout open: with={with_turbine_open:.1}, without={no_turbine_open_cutout:.1}"
        );
    }

    #[test]
    fn a_real_operating_point_scales_the_fixed_nominal_restriction() {
        let turbine = TurbineGeometry {
            housing_ar: 0.7,
            blade_count: 9,
            scrolls: TurbineScrolls::Single,
        };
        // More reduced flow than the reference is the wheel passing more air
        // than its nominal calibration point, which should read as a wider
        // effective throat, not a narrower one.
        let wide_open = turbine.operating_area_ratio(TurbineGeometry::REFERENCE_REDUCED_FLOW * 3.0);
        let choked_down =
            turbine.operating_area_ratio(TurbineGeometry::REFERENCE_REDUCED_FLOW * 0.3);
        assert!(
            wide_open > turbine.throat_area_ratio(),
            "more reduced flow than the reference must open the effective throat"
        );
        assert!(
            choked_down < turbine.throat_area_ratio(),
            "less reduced flow than the reference must tighten the effective throat"
        );

        let mass_flow = 0.08;
        let exhaust = exhaust_with_turbine(Some(turbine));
        let nominal = exhaust.back_pressure(mass_flow, false, None);
        let at_high_flow = exhaust.back_pressure(
            mass_flow,
            false,
            Some(TurbineGeometry::REFERENCE_REDUCED_FLOW * 3.0),
        );
        assert!(
            at_high_flow < nominal,
            "a wheel actually flowing more than its reference point must show \
             less back pressure than the fixed nominal figure: nominal={nominal:.1}, \
             at_high_flow={at_high_flow:.1}"
        );
    }
}
