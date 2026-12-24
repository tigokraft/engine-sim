//! From [`IntakeSystem`] geometry to ducts.
//!
//! One runner per cylinder runs from a valve to an open trumpet, a plenum or an
//! airbox. Every duct lies with its left end towards the valves, so
//! flow positive along a duct is flow towards the atmosphere.
//!
//! - **Individual bodies**: a plate near the outer end of each runner,
//!   [`STUB_CELLS`] of pipe short of it. With no airbox each runner is its own
//!   trumpet on open air; a snorkel without an airbox has nothing to feed and is
//!   not built. The plenum volume belongs to a single body and is not built.
//! - **Individual bodies behind an airbox**: the box is a duct of its own area
//!   and length, closed at the far end, with a small chamber where each
//!   cylinder's place along its bank lies and the inlet at the other end. A
//!   place is the cylinder's rank by number on its bank, the first nearest the
//!   inlet; the places are [`bore_spacing`](build) apart and centred in the box,
//!   and the banks share them, the block recording no stagger between them. A
//!   chamber is the slice of box one runner bore long, so that with the duct
//!   between them the volume stays the box's. A duct at either end of the box
//!   shorter than [`MERGE_CELLS`] is not built: its volume goes to the chamber
//!   beside it, the duct being too short to carry a wave and its small cells
//!   setting the substep of the whole network.
//! - **Single body**: the runners open into the plenum, the plate follows it,
//!   then the airbox and its inlet duct, whichever are fitted. With neither the
//!   plate is the inlet, on a short pipe of its own bore.
//! - **Filter box and tube**: the two go together. From the mouth the air then
//!   passes the inlet duct, the box, the tube and the airbox, which is the
//!   plenum: the duct along the banks behind individual bodies, the volume
//!   upstream of a single one. Without an inlet duct the box's outer half is
//!   the duct to the open air.
//! - **Airbox without an inlet duct**: a box open over its whole section is a
//!   pipe, so behind individual bodies its inlet end opens on the air, and
//!   behind a single body it is built as the duct to the open air.
//! - **Filter**: fitted with an airbox, the resistive sheet of
//!   [`intake_voice`](crate::audio::intake_voice) at the box's section, on the
//!   inlet side of the box. With a filter box it is at that box's section,
//!   between two ducts of half its length each. All the engine's air passes it.
//! - **Plenums**: a boosted engine's, and a single body's, have a volume and no
//!   length, so each is one chamber that everything opens into.
//! - **Forced induction**: nothing ahead of the compressor is built. The plate
//!   draws from a boundary held at the compressor's outlet pressure and
//!   temperature, so there is no mouth, and the airbox, filter box, tube and
//!   inlet duct are all left out.
//! - **Open end**: the duct is lengthened by the end correction and ends on the
//!   ambient pressure. What comes in loses [`PLAIN_ENTRY_LOSS`] dynamic heads,
//!   or [`FLARED_ENTRY_LOSS`] at a trumpet.

use crate::audio::intake_voice::{FILTER_MEDIUM_RAYLS, FILTER_PLEAT_RATIO};
use crate::audio::radiation::end_correction;
use crate::physics::engine_block::FiringOrder;
use crate::physics::gas_duct::{Boundary, End, Gas, GasDuct, Primitive};
use crate::physics::gas_exhaust::build::{Ambient, Grid};
use crate::physics::gas_junction::{GasNetwork, Port};
use crate::physics::plumbing::{IntakeSystem, PipeSection, ThrottleLayout};

/// Cells between a plate, or a filter, and what lies beyond it.
pub const STUB_CELLS: usize = 2;

/// A duct at an end of an airbox shorter than this many cells is part of the
/// chamber beside it.
pub const MERGE_CELLS: f64 = 2.0;

/// Entry loss coefficient of a plain duct end drawing from the open air [-],
/// Idelchik.
pub const PLAIN_ENTRY_LOSS: f64 = 0.5;

/// The same for a flanged or bellmouth end [-], Idelchik.
pub const FLARED_ENTRY_LOSS: f64 = 0.05;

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
    /// The plenum's chamber, or the airbox's nearest its inlet.
    pub chamber: Option<usize>,
    /// An airbox's chambers along its length, from the inlet end, and the
    /// ducts between and beyond them.
    pub places: Vec<usize>,
    pub box_ducts: Vec<usize>,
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

    fn open(&mut self, id: usize, flanged: bool) {
        let boundary = Boundary::Open {
            pressure: self.ambient.pressure,
            temperature: self.ambient.temperature,
            burned_fraction: 0.0,
        };
        let duct = self.network.duct_mut(id);
        duct.set_boundary(End::Right, boundary);
        duct.set_inflow_loss(
            End::Right,
            if flanged {
                FLARED_ENTRY_LOSS
            } else {
                PLAIN_ENTRY_LOSS
            },
        );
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
        self.open(mouth, flanged);
        ((from, End::Left), mouth)
    }

    /// Everything between the open air and the airbox: the inlet duct, or a
    /// filter box and tube with the inlet duct, if any, ahead of them. `None`
    /// if none is fitted. Returns what [`Self::inlet`] does.
    fn tract(&mut self, intake: &IntakeSystem, resistance: Option<f64>) -> Option<(Port, usize)> {
        let flanged = intake.trumpet_flanged;
        let Some((filter_box, tube)) = intake.filter_box.zip(intake.tube) else {
            return intake
                .snorkel
                .map(|snorkel| self.inlet(snorkel, flanged, resistance));
        };
        let half = PipeSection::new(
            0.5 * filter_box.length,
            filter_box.area,
            filter_box.wall_temperature,
        );
        let tube = self.duct(tube.length, tube.area, 1.0, tube.wall_temperature);
        let near = self.duct(half.length, half.area, 1.0, half.wall_temperature);
        self.network.join((tube, End::Right), (near, End::Left));
        let (port, mouth) = match intake.snorkel {
            Some(snorkel) => {
                let far = self.duct(half.length, half.area, 1.0, half.wall_temperature);
                let (port, mouth) = self.inlet(snorkel, flanged, None);
                self.network.join((far, End::Right), port);
                ((far, End::Left), mouth)
            }
            None => self.inlet(half, flanged, None),
        };
        let filter = self.network.add_restriction((near, End::Right), port);
        if let Some(resistance) = resistance {
            self.network
                .set_restriction(filter, f64::INFINITY, resistance);
        }
        Some(((tube, End::Left), mouth))
    }
}

/// Builds the network for the cylinders of `firing`, their runners taken from
/// the geometry in cylinder order and their places along a bank `bore_spacing`
/// metres apart. With `forced` the engine is boosted.
pub fn build(
    intake: &IntakeSystem,
    firing: &FiringOrder,
    bore_spacing: f64,
    gas: impl Into<Gas>,
    ambient: Ambient,
    grid: Grid,
    forced: bool,
) -> IntakeDucts {
    let gas = gas.into();
    let n = firing.len().max(1);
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
                b.open(end, intake.trumpet_flanged);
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
    let mut places = Vec::new();
    let mut box_ducts = Vec::new();
    let mut supply = None;
    let parts = intake.filter_box.zip(intake.tube);
    let filter = parts
        .map(|(filter_box, _)| filter_box)
        .or(intake.airbox)
        .map(|a| FILTER_MEDIUM_RAYLS as f64 / (FILTER_PLEAT_RATIO as f64 * a.area));
    let volume_of = |s: PipeSection| s.area * s.length;

    match intake.throttle {
        ThrottleLayout::IndividualBodies { .. } if open_trumpets => {}
        ThrottleLayout::IndividualBodies { .. } => match intake.airbox {
            Some(airbox) if !forced => {
                // Each cylinder's rank by number on its bank.
                let mut rank = vec![0; n];
                let mut row = 1;
                for bank in 0..firing.bank_count() {
                    for (k, i) in firing.cylinders_on_bank(bank as u8).into_iter().enumerate() {
                        rank[i] = k;
                        row = row.max(k + 1);
                    }
                }
                let (area, wall) = (airbox.area, airbox.wall_temperature);
                // A row longer than the box, half a spacing to spare at each
                // end, is spread over the box's length instead.
                let pitch = bore_spacing.min(airbox.length / row as f64);
                let slice = bore(runner_area / n as f64).min(0.5 * pitch);
                // Distance of a place from the inlet end.
                let at =
                    |k: usize| 0.5 * airbox.length + (k as f64 - 0.5 * (row - 1) as f64) * pitch;
                // The share of the air that passes on beyond a place.
                let beyond = |k: usize| rank.iter().filter(|&&r| r > k).count() as f64 / n as f64;

                // From the closed far end towards the inlet.
                let shortest = MERGE_CELLS * grid.cell_length;
                let far = airbox.length - at(row - 1) - 0.5 * slice;
                // Length of box a chamber holds besides its own slice.
                let mut merged = 0.0;
                let mut upstream = None;
                if far < shortest {
                    merged = far;
                } else {
                    let duct = b.duct(far, area, 0.0, wall);
                    box_ducts.push(duct);
                    upstream = Some(duct);
                }
                for k in (0..row).rev() {
                    let mut ports: Vec<Port> =
                        upstream.map(|d| (d, End::Right)).into_iter().collect();
                    ports.extend((0..n).filter(|&i| rank[i] == k).map(|i| ends[i]));
                    if k > 0 {
                        let duct = b.duct(pitch - slice, area, beyond(k - 1), wall);
                        box_ducts.push(duct);
                        upstream = Some(duct);
                        ports.push((duct, End::Left));
                    } else {
                        let near = at(0) - 0.5 * slice;
                        if parts.is_some() || intake.snorkel.is_some() {
                            let last = (near >= shortest).then(|| {
                                let duct = b.duct(near, area, 1.0, wall);
                                box_ducts.push(duct);
                                duct
                            });
                            let (port, mouth) =
                                b.tract(intake, filter).expect("something is fitted");
                            match last {
                                Some(last) => {
                                    b.network.join((last, End::Right), port);
                                    ports.push((last, End::Left));
                                }
                                None => {
                                    merged += near;
                                    ports.push(port);
                                }
                            }
                            mouths.push(mouth);
                        } else {
                            let open = PipeSection::new(near, area, wall);
                            let (port, mouth) = b.inlet(open, intake.trumpet_flanged, filter);
                            ports.push(port);
                            mouths.push(mouth);
                        }
                    }
                    places.push(b.network.add_junction(area * (slice + merged), &ports));
                    merged = 0.0;
                }
                places.reverse();
                chamber = places.first().copied();
            }
            // Behind a compressor.
            _ => {
                let duct = b.duct(STUB_CELLS as f64 * grid.cell_length, runner_area, 1.0, warm);
                supply = Some(duct);
                ends.push((duct, End::Left));
                chamber = Some(b.network.add_junction(plenum_volume, &ends));
            }
        },
        ThrottleLayout::Single { bore: throat } => {
            let area = std::f64::consts::PI * throat * throat / 4.0;
            let stub = STUB_CELLS as f64 * grid.cell_length;
            let inner = b.duct(stub, area, 1.0, warm);
            ends.push((inner, End::Left));
            chamber = Some(b.network.add_junction(plenum_volume, &ends));
            let fitted =
                !forced && (parts.is_some() || intake.airbox.is_some() || intake.snorkel.is_some());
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
                match (intake.airbox, b.tract(intake, filter)) {
                    (Some(a), Some((port, mouth))) => {
                        b.network.add_junction(volume_of(a), &[from, port]);
                        mouths.push(mouth);
                    }
                    (None, Some((port, mouth))) => {
                        b.network.join(from, port);
                        mouths.push(mouth);
                    }
                    (Some(airbox), None) => {
                        let (port, mouth) = b.inlet(airbox, intake.trumpet_flanged, filter);
                        b.network.join(from, port);
                        mouths.push(mouth);
                    }
                    (None, None) => {
                        b.open(outer, intake.trumpet_flanged);
                        mouths.push(outer);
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
        places,
        box_ducts,
        mouths,
        supply,
        ducts: b.ducts,
    };
    ducts.set_supply(ambient.pressure, ambient.temperature);
    ducts
}
