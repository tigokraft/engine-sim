//! From [`IntakeSystem`] geometry to ducts.
//!
//! One runner per cylinder runs from a valve to an open trumpet, a plenum or an
//! airbox. A plenum or an airbox is one chamber that every runner and the duct
//! beyond open into. Every duct lies with its left end towards the valves, so
//! flow positive along a duct is flow towards the atmosphere.
//!
//! - **Individual bodies**: a plate near the outer end of each runner,
//!   [`STUB_CELLS`] of pipe short of it. With no airbox each runner is its own
//!   trumpet on open air; a snorkel without an airbox has nothing to feed and is
//!   not built. The plenum volume belongs to a single body and is not built.
//! - **Single body**: the runners open into the plenum, the plate follows it,
//!   then the airbox and its inlet duct, whichever are fitted. With neither the
//!   plate is the inlet, on a short pipe of its own bore.
//! - **Airbox without an inlet duct**: a box open over its whole section is a
//!   pipe, so it is built as the duct to the open air, and the runners meet it
//!   in one bore of it.
//! - **Filter**: fitted with an airbox, the resistive sheet of
//!   [`intake_voice`](crate::audio::intake_voice) at the box's section, on the
//!   inlet side of the box.
//! - **Forced induction**: nothing ahead of the compressor is built. The plate
//!   draws from a boundary held at the compressor's outlet pressure and
//!   temperature, so there is no mouth.
//! - **Open end**: the duct is lengthened by the end correction and ends on the
//!   ambient pressure.

use crate::audio::intake_voice::{FILTER_MEDIUM_RAYLS, FILTER_PLEAT_RATIO};
use crate::audio::radiation::end_correction;
use crate::physics::gas_duct::{Boundary, End, Gas, GasDuct, Primitive};
use crate::physics::gas_exhaust::build::{Ambient, Grid};
use crate::physics::gas_junction::{GasNetwork, Port};
use crate::physics::plumbing::{IntakeSystem, PipeSection, ThrottleLayout};

/// Cells between a plate, or a filter, and what lies beyond it.
pub const STUB_CELLS: usize = 2;

/// A duct and what its wall is like.
#[derive(Debug, Clone, Copy)]
pub struct DuctInfo {
    pub duct: usize,
    /// Mean bore [m].
    pub diameter: f64,
    /// Share of the engine's air that passes it [-].
    pub share: f64,
    /// Wall temperature [K].
    pub wall_temperature: f64,
}

/// A built intake.
#[derive(Debug, Clone)]
pub struct IntakeDucts {
    pub network: GasNetwork,
    /// The network's valve for each cylinder.
    pub valves: Vec<usize>,
    /// Each cylinder's runner duct; the valve is on its left end.
    pub runners: Vec<usize>,
    /// The restriction of each throttle plate.
    pub throttles: Vec<usize>,
    /// The plenum's or the airbox's chamber, where the runners meet in one.
    pub chamber: Option<usize>,
    /// The ducts whose right ends are open to the air: one a cylinder for open
    /// trumpets, else one inlet, and none behind a compressor.
    pub mouths: Vec<usize>,
    /// The duct whose right end the compressor holds.
    pub supply: Option<usize>,
    pub ducts: Vec<DuctInfo>,
}

impl IntakeDucts {
    /// Sets every plate to an effective area of `area` [m^2].
    pub fn set_throttle(&mut self, area: f64) {
        for &id in &self.throttles {
            self.network.set_restriction(id, area, 0.0);
        }
    }

    /// Holds the supply of a boosted engine at this state.
    pub fn set_supply(&mut self, pressure: f64, temperature: f64) {
        if let Some(id) = self.supply {
            self.network.duct_mut(id).set_boundary(
                End::Right,
                Boundary::Open {
                    pressure,
                    temperature,
                    burned_fraction: 0.0,
                },
            );
        }
    }
}

struct Builder {
    network: GasNetwork,
    gas: Gas,
    grid: Grid,
    ambient: Ambient,
    ducts: Vec<DuctInfo>,
}

fn bore(area: f64) -> f64 {
    2.0 * (area / std::f64::consts::PI).sqrt()
}

impl Builder {
    fn duct(&mut self, length: f64, area: f64, share: f64, wall_temperature: f64) -> usize {
        let cells = ((length / self.grid.cell_length).round() as usize).max(2);
        let mut duct = GasDuct::new(length, &vec![area; cells + 1], self.gas);
        duct.set_cfl(self.grid.cfl);
        duct.fill(Primitive {
            density: self
                .gas
                .density(self.ambient.pressure, self.ambient.temperature, 0.0),
            velocity: 0.0,
            pressure: self.ambient.pressure,
            burned_fraction: 0.0,
        });
        let id = self.network.add_duct(duct);
        self.ducts.push(DuctInfo {
            duct: id,
            diameter: bore(area),
            share,
            wall_temperature,
        });
        id
    }

    fn stub_length(&self, length: f64) -> f64 {
        (STUB_CELLS as f64 * self.grid.cell_length).min(0.5 * length)
    }

    fn open(&mut self, id: usize) {
        let boundary = Boundary::Open {
            pressure: self.ambient.pressure,
            temperature: self.ambient.temperature,
            burned_fraction: 0.0,
        };
        self.network.duct_mut(id).set_boundary(End::Right, boundary);
    }

    /// A duct to the open air, `section.length` long before the end
    /// correction, with a filter of `resistance` one stub along it. Returns the
    /// end still to be connected and the duct that is the mouth.
    fn inlet(
        &mut self,
        section: PipeSection,
        flanged: bool,
        resistance: Option<f64>,
    ) -> (Port, usize) {
        let length = section.length + end_correction(0.5 * bore(section.area), flanged);
        let wall = section.wall_temperature;
        let (from, mouth) = match resistance {
            Some(resistance) => {
                let near = self.stub_length(length);
                let lead = self.duct(near, section.area, 1.0, wall);
                let mouth = self.duct(length - near, section.area, 1.0, wall);
                let filter = self
                    .network
                    .add_restriction((lead, End::Right), (mouth, End::Left));
                self.network
                    .set_restriction(filter, f64::INFINITY, resistance);
                (lead, mouth)
            }
            None => {
                let mouth = self.duct(length, section.area, 1.0, wall);
                (mouth, mouth)
            }
        };
        self.open(mouth);
        ((from, End::Left), mouth)
    }
}

/// Builds the network for an engine of `cylinders`, its runners taken from the
/// geometry in cylinder order. With `forced` the engine is boosted.
pub fn build(
    intake: &IntakeSystem,
    cylinders: usize,
    gas: impl Into<Gas>,
    ambient: Ambient,
    grid: Grid,
    forced: bool,
) -> IntakeDucts {
    let gas = gas.into();
    let n = cylinders.max(1);
    let mut b = Builder {
        network: GasNetwork::new(gas),
        gas,
        grid,
        ambient,
        ducts: Vec::new(),
    };
    let individual = matches!(intake.throttle, ThrottleLayout::IndividualBodies { .. });
    let open_trumpets = individual && intake.airbox.is_none() && !forced;
    let share = 1.0 / n as f64;

    let mut valves = Vec::with_capacity(n);
    let mut runners = Vec::with_capacity(n);
    let mut throttles = Vec::new();
    let mut mouths = Vec::new();
    // The far ends of the runners, to be met in a chamber.
    let mut ends = Vec::with_capacity(n);
    let mut runner_area = 0.0;
    for i in 0..n {
        let spec = if intake.runners.is_empty() {
            PipeSection::from_diameter(0.30, 0.042, 310.0)
        } else {
            intake.runners[i % intake.runners.len()]
        };
        runner_area += spec.area;
        let wall = spec.wall_temperature;
        let stub = if individual {
            b.stub_length(spec.length)
        } else {
            0.0
        };
        let runner = b.duct(spec.length - stub, spec.area, share, wall);
        valves.push(b.network.add_valve((runner, End::Left)));
        runners.push(runner);
        let mut end = runner;
        if individual {
            let beyond = if open_trumpets {
                stub + end_correction(0.5 * bore(spec.area), intake.trumpet_flanged)
            } else {
                stub
            };
            end = b.duct(beyond, spec.area, share, wall);
            throttles.push(
                b.network
                    .add_restriction((runner, End::Right), (end, End::Left)),
            );
            if open_trumpets {
                b.open(end);
                mouths.push(end);
            }
        }
        ends.push((end, End::Right));
    }

    let plenum_volume = intake.plenum_volume.max(1e-5);
    let warm = intake
        .airbox
        .or(intake.snorkel)
        .map_or(ambient.temperature, |s| s.wall_temperature);
    let mut chamber = None;
    let mut supply = None;
    let filter = intake
        .airbox
        .map(|a| FILTER_MEDIUM_RAYLS as f64 / (FILTER_PLEAT_RATIO as f64 * a.area));
    let volume_of = |s: PipeSection| s.area * s.length;

    match intake.throttle {
        ThrottleLayout::IndividualBodies { .. } if open_trumpets => {}
        ThrottleLayout::IndividualBodies { .. } => {
            let (volume, area, wall) = match (forced, intake.airbox, intake.snorkel) {
                (false, Some(a), Some(_)) => (volume_of(a), a.area, a.wall_temperature),
                (false, Some(a), None) => (a.area * bore(a.area), a.area, a.wall_temperature),
                _ => (plenum_volume, runner_area, warm),
            };
            let port = if forced {
                let duct = b.duct(STUB_CELLS as f64 * grid.cell_length, area, 1.0, wall);
                supply = Some(duct);
                (duct, End::Left)
            } else {
                let fitted = intake
                    .snorkel
                    .or(intake.airbox)
                    .expect("an airbox is fitted");
                let (port, mouth) = b.inlet(fitted, intake.trumpet_flanged, filter);
                mouths.push(mouth);
                port
            };
            ends.push(port);
            chamber = Some(b.network.add_junction(volume, &ends));
        }
        ThrottleLayout::Single { bore: throat } => {
            let area = std::f64::consts::PI * throat * throat / 4.0;
            let stub = STUB_CELLS as f64 * grid.cell_length;
            let inner = b.duct(stub, area, 1.0, warm);
            ends.push((inner, End::Left));
            chamber = Some(b.network.add_junction(plenum_volume, &ends));
            let fitted = !forced && (intake.airbox.is_some() || intake.snorkel.is_some());
            let beyond = if forced || fitted {
                stub
            } else {
                stub + end_correction(0.5 * throat, intake.trumpet_flanged)
            };
            let outer = b.duct(beyond, area, 1.0, warm);
            throttles.push(
                b.network
                    .add_restriction((inner, End::Right), (outer, End::Left)),
            );
            let from = (outer, End::Right);
            if forced {
                supply = Some(outer);
            } else {
                match (intake.airbox, intake.snorkel) {
                    (Some(a), Some(snorkel)) => {
                        let (port, mouth) = b.inlet(snorkel, intake.trumpet_flanged, filter);
                        b.network.add_junction(volume_of(a), &[from, port]);
                        mouths.push(mouth);
                    }
                    (None, None) => {
                        b.open(outer);
                        mouths.push(outer);
                    }
                    (airbox, snorkel) => {
                        let section = snorkel.or(airbox).expect("one is fitted");
                        let (port, mouth) = b.inlet(section, intake.trumpet_flanged, filter);
                        b.network.join(from, port);
                        mouths.push(mouth);
                    }
                }
            }
        }
    }

    let mut ducts = IntakeDucts {
        network: b.network,
        valves,
        runners,
        throttles,
        chamber,
        mouths,
        supply,
        ducts: b.ducts,
    };
    ducts.set_supply(ambient.pressure, ambient.temperature);
    ducts
}
