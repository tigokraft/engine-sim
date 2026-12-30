//! The exhaust of a whole engine as one [`GasNetwork`](super::gas_junction::GasNetwork),
//! with every cylinder its own gas reservoir while its exhaust valve is open.
//!
//! [`layout`] turns an [`ExhaustSystem`](super::plumbing::ExhaustSystem) into
//! ducts, joints, junctions and valves. [`GasExhaust`] turns the crank and
//! runs them: each cylinder starts at EVO from the state the cylinder solver
//! gives ([`frame`]), its volume follows the slider-crank, its valve area the
//! cam at the exact crank angle, and it loses exactly what the network says
//! crossed its valve. What leaves each mouth comes out at a fixed sample rate
//! whatever steps the gas needed.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use crate::audio::filters::Noise;
use crate::physics::cylinder::{wrap_cycle, CylinderGeometry, CYCLE_ANGLE};
use crate::physics::engine_block::{EngineBlock, PHASE_CELLS};
use crate::physics::gas_duct::{DuctError, End, Gas, Wall};
use crate::physics::gas_outlet::OutletResampler;
use crate::physics::gas_valve::{ValveCylinder, ValveFlow};
use crate::physics::pipework::build::{Ambient, Grid};
use crate::physics::thermal::{gas_film_coefficient, EXHAUST_VISCOSITY};
use crate::physics::thermodynamics::ValveEvent;

pub mod ducts;
pub mod frame;
pub mod jet;
pub mod layout;
pub mod walls;

use ducts::{ExhaustDucts, Station};
use frame::ExhaustFrame;
use jet::{valve_jet, JetNoise, DOWNSTREAM_SHARE};
use walls::{WallGroup, WallTaps};

#[cfg(test)]
mod tests;

/// Widest cycle-to-cycle excursion of a blowdown, as a fraction of nominal [-].
const MAX_EXCURSION: f64 = 0.75;

/// One cylinder's gas while its exhaust valve is open.
#[derive(Debug, Clone, Copy, Default)]
struct Reservoir {
    /// Where its cycle starts in the master's [rad].
    offset: f64,
    open: bool,
    /// Held over from the last time the valve was open [kg, J, kg].
    mass: f64,
    energy: f64,
    burned: f64,
    /// Cycle angle and volume the state above belongs to [rad, m^3].
    angle: f64,
    volume: f64,
    /// Mass at EVO and mass that has left through the valve since [kg].
    at_opening: f64,
    out: f64,
    cycle: Option<CycleRecord>,
}

/// What one exhaust event moved, for comparison with the cylinder solver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CycleRecord {
    /// Mass in the cylinder at EVO [kg].
    pub at_opening: f64,
    /// Mass in the cylinder when the valve shut [kg].
    pub at_closing: f64,
    /// Net mass that left through the exhaust valve [kg].
    pub expelled: f64,
}

pub use crate::physics::gas_duct::mouth_load::LipGas as MouthGas;

/// One valve's jet noise, made at the output rate and read between samples.
#[derive(Debug, Clone)]
pub(crate) struct ValveNoise {
    noise: JetNoise,
    /// The last two samples of the valve area's relative fluctuation [-].
    area: [f64; 2],
    /// When the later one falls [s].
    at: f64,
}

/// Gives the flow in `ducts` its noise at `sample_rate`: separating where it
/// enters each port, and each of `valves` valves' jets, which are returned for
/// their valves' owner to drive.
pub(crate) fn add_noise(
    ducts: &mut ExhaustDucts,
    sample_rate: f64,
    valves: usize,
) -> Vec<ValveNoise> {
    for (i, &port) in ducts.entries.iter().enumerate() {
        let seed = 0x3C6E_F372 ^ (i as u32 + 1).wrapping_mul(0x9E37_79B9);
        ducts.network.add_entry_noise(port, sample_rate, seed);
    }
    (0..valves)
        .map(|i| ValveNoise {
            noise: JetNoise::new(
                sample_rate,
                0x6A09_E667 ^ (i as u32 + 1).wrapping_mul(0x9E37_79B9),
            ),
            area: [0.0; 2],
            at: 0.0,
        })
        .collect()
}

impl ValveNoise {
    /// The valve has opened at `time` [s].
    pub(crate) fn opened(&mut self, time: f64) {
        self.at = time;
    }

    /// The valve has shut.
    pub(crate) fn shut(&mut self) {
        self.area = [0.0; 2];
    }

    /// The fluctuation of cylinder `i`'s valve area at `time`, as a fraction of
    /// the area [-], with the cylinder's gas at `state`, the valve at `lift` and
    /// a sample every `period` seconds.
    ///
    /// The jet's power going down the pipe is that of a plane wave there,
    /// `p^2 A / (rho c)`, and a mass source at the head of a pipe launches
    /// `p = c q / A`. A choked valve passes mass in proportion to its area, so
    /// the source is `q / mdot` of the area. It goes into the network like any
    /// other flow, and the cylinder loses what crosses.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn fluctuation(
        &mut self,
        ducts: &ExhaustDucts,
        i: usize,
        gas: Gas,
        state: ValveCylinder,
        lift: f64,
        time: f64,
        period: f64,
    ) -> f64 {
        while time >= self.at {
            let flow = ducts.network.valve_flow(ducts.valves[i]).mass;
            let duct = ducts.network.duct(ducts.primaries[i]);
            let port = duct.cell(0);
            let pipe = duct.cell_area(0);
            let y = state.burned_fraction;
            let jet = valve_jet(
                state.pressure,
                state.temperature,
                port.pressure,
                gas.gamma(state.temperature, y),
                gas.r(y),
                flow,
                lift,
            );
            let c = gas.sound_speed(&port);
            let mean_square = DOWNSTREAM_SHARE * jet.power * port.density * c / pipe;
            let pressure = self.noise.next(mean_square, jet.peak_hz);
            let fraction = if flow > 0.0 {
                // An area cannot go below nothing.
                (pressure * pipe / (c * flow)).clamp(-1.0, 1.0)
            } else {
                0.0
            };
            self.area = [self.area[1], fraction];
            self.at += period;
        }
        let ahead = ((self.at - time) / period).clamp(0.0, 1.0);
        self.area[1] + (self.area[0] - self.area[1]) * ahead
    }
}

/// Friction, film coefficient and temperature of every duct's wall, at the
/// frame's mean flow.
pub(crate) fn set_walls(ducts: &mut ExhaustDucts, frame: &ExhaustFrame) {
    let flow = frame.mass_flow;
    let n = ducts.valves.len().max(1) as f64;
    let warm = frame.primary_wall.iter().sum::<f64>() / n;
    for info in &ducts.ducts {
        let (flow, temperature) = match info.station {
            Station::Primary(i) => (flow / n, frame.primary_wall[i]),
            Station::Collector => (flow * info.share, 0.5 * (warm + frame.tail_wall)),
            Station::Tail => (flow * info.share, frame.tail_wall),
        };
        let d = info.diameter;
        let reynolds = 4.0 * flow / (std::f64::consts::PI * d * EXHAUST_VISCOSITY);
        // Laminar below the transition, Blasius above it.
        let friction_factor = if reynolds < 2_300.0 {
            64.0 / reynolds.max(640.0)
        } else {
            0.316 * reynolds.powf(-0.25)
        };
        ducts.network.duct_mut(info.duct).set_wall(Wall {
            friction_factor,
            heat_transfer_coefficient: gas_film_coefficient(flow, d),
            temperature,
        });
    }
}

/// Most work one output sample may take: its substeps times the network's
/// cells and [`SUBSTEP_OVERHEAD`]. It makes sure that a sample ends at all: a
/// pipe of a tenth of a micrometre, or gas as hot as a star, asks for steps
/// almost without end.
/// The shipped engines need some 3 thousand, for moments 120 thousand on the
/// live grids and 4 million on cells of 2.5 mm, and must stay far below it.
/// Ending a sample nobody wants any more is [`GasExhaust::set_stop`]'s work.
const MAX_SAMPLE_WORK: usize = 40_000_000;

/// What a substep costs apart from the cells, in cells.
const SUBSTEP_OVERHEAD: usize = 1_000;

/// The exhaust of one engine, run at audio rate.
#[derive(Debug, Clone)]
pub struct GasExhaust {
    ducts: ExhaustDucts,
    /// Most substeps an output sample may take: see [`MAX_SAMPLE_WORK`].
    most_substeps: usize,
    /// See [`Self::set_stop`].
    stop: Option<Arc<AtomicBool>>,
    gas: Gas,
    geometry: CylinderGeometry,
    valve: ValveEvent,
    frame: ExhaustFrame,
    cylinders: Vec<Reservoir>,
    /// Master crank angle [rad], cycle coordinates.
    crank: f64,
    /// Crank speed [rad/s].
    omega: f64,
    /// Last substep taken [s].
    last: f64,
    time: f64,
    /// Cycle-to-cycle standard deviation of the blowdown [-].
    variation: f64,
    noise: Noise,
    /// Each cylinder's valve jet, and whether they sound.
    jets: Vec<ValveNoise>,
    jet_noise: bool,
    /// Seconds between output samples.
    period: f64,
    outlets: Vec<OutletResampler>,
    queues: Vec<VecDeque<f64>>,
    /// The same for the volume each mouth passes, and the latest sample of it.
    volume_outlets: Vec<OutletResampler>,
    volume_queues: Vec<VecDeque<f64>>,
    volume: Vec<f64>,
    walls: Vec<WallGroup>,
    taps: WallTaps,
    /// Pressure outside [Pa].
    ambient_pressure: f64,
}

impl GasExhaust {
    /// The exhaust of `block`, at rest at ambient pressure and wall
    /// temperature, with the master crank at zero.
    pub fn new(block: &EngineBlock, sample_rate: f64, grid: Grid, open_cutout: bool) -> Self {
        let gas = Gas::from(block.model.gas.mixture);
        let ambient = Ambient {
            pressure: block.environment.pressure,
            temperature: block.environment.temperature,
        };
        let banks = block.firing.banks();
        let mut ducts = layout::build(
            &block.exhaust,
            &banks,
            &block.firing.positions(),
            gas,
            ambient,
            grid,
            open_cutout,
        )
        .expect("from_toml's check_pipes refuses an exhaust whose layout does not check");
        let jets = add_noise(&mut ducts, sample_rate, block.firing.len());
        let cylinders = block
            .firing
            .cylinders
            .iter()
            .map(|c| Reservoir {
                offset: c.firing_offset,
                ..Reservoir::default()
            })
            .collect();
        let outlets = vec![OutletResampler::new(sample_rate); ducts.tailpipes.len()];
        let queues = vec![VecDeque::with_capacity(64); ducts.tailpipes.len()];
        let walls = walls::groups(&ducts.shells, &ducts.network);
        let cells = ducts.network.cells();
        let mut exhaust = Self {
            most_substeps: MAX_SAMPLE_WORK / (cells + SUBSTEP_OVERHEAD),
            stop: None,
            taps: WallTaps::new(&walls, sample_rate),
            walls,
            ambient_pressure: ambient.pressure,
            ducts,
            gas,
            geometry: block.model.geometry,
            valve: block.model.valves.exhaust,
            frame: ExhaustFrame::new(block),
            cylinders,
            crank: 0.0,
            omega: 0.0,
            last: 0.0,
            time: 0.0,
            variation: 0.0,
            noise: Noise::default(),
            jets,
            jet_noise: true,
            period: 1.0 / sample_rate,
            volume_outlets: outlets.clone(),
            volume_queues: vec![VecDeque::with_capacity(64); outlets.len()],
            volume: vec![0.0; outlets.len()],
            outlets,
            queues,
        };
        set_walls(&mut exhaust.ducts, &exhaust.frame);
        exhaust
    }

    /// Takes the block's state as it now stands.
    pub fn update(&mut self, block: &EngineBlock) {
        // Where the cam now has it.
        self.valve = block.model.valves.exhaust;
        self.frame.update(block);
        set_walls(&mut self.ducts, &self.frame);
    }

    /// Takes a frame made elsewhere.
    pub fn set_frame(&mut self, frame: &ExhaustFrame) {
        self.frame.clone_from(frame);
        set_walls(&mut self.ducts, &self.frame);
    }

    /// Crank speed in four-stroke cycles per second.
    pub fn set_cycle_hz(&mut self, cycle_hz: f64) {
        self.omega = cycle_hz.max(0.0) * CYCLE_ANGLE;
    }

    /// Standard deviation of the cycle-to-cycle scatter in blowdown pressure.
    pub fn set_variation(&mut self, sigma: f64) {
        self.variation = sigma.max(0.0);
    }

    /// Turns the turbulence noise made inside the pipes off or on, the valves'
    /// jets and the separating flow; it is on from the start.
    pub fn set_jet_noise(&mut self, on: bool) {
        self.jet_noise = on;
        self.ducts.network.set_flow_noise(on);
    }

    /// Lets another thread end a sample that is being solved: once `stop` is
    /// raised, [`Self::next_sample`] returns an error.
    pub fn set_stop(&mut self, stop: Arc<AtomicBool>) {
        self.stop = Some(stop);
    }

    /// Solves on `threads` threads; see
    /// [`GasNetwork::set_threads`](super::gas_junction::GasNetwork::set_threads).
    pub fn set_threads(&mut self, threads: usize) {
        self.ducts.network.set_threads(threads);
    }

    /// Where the master crank is in its cycle, `0..1`.
    pub fn crank_phase(&self) -> f64 {
        self.crank / CYCLE_ANGLE
    }

    /// Number of tailpipes: one a bank, or a shared muffler's outlets.
    pub fn mouths(&self) -> usize {
        self.ducts.tailpipes.len()
    }

    /// Area of each mouth [m^2].
    pub fn mouth_area(&self, bank: usize) -> f64 {
        let duct = self.ducts.network.duct(self.ducts.tailpipes[bank]);
        duct.cell_area(duct.cells() - 1)
    }

    /// The gas at a mouth's lip, as its load has it.
    pub fn mouth_gas(&self, bank: usize) -> MouthGas {
        self.ducts
            .network
            .duct(self.ducts.tailpipes[bank])
            .lip_gas(End::Right)
    }

    /// What the last exhaust event of a cylinder moved, once one has finished.
    pub fn cycle_record(&self, cylinder: usize) -> Option<CycleRecord> {
        self.cylinders[cylinder].cycle
    }

    /// Seconds of gas solved so far.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Volume each second through a mouth over the sample [`Self::next_sample`]
    /// last wrote [m^3/s], positive outward.
    pub fn volume_flow(&self, bank: usize) -> f64 {
        self.volume[bank]
    }

    /// The stretches of wall with gas behind them.
    pub fn wall_groups(&self) -> &[WallGroup] {
        &self.walls
    }

    /// The pressure above ambient at each tap of [`Self::wall_groups`], in
    /// their order, over the sample [`Self::next_sample`] last wrote [Pa].
    pub fn wall_pressures(&self) -> &[f64] {
        self.taps.pressures()
    }

    /// Sound speed [m/s] and density [kg/m^3] of the gas in a tap's cell.
    pub fn wall_gas(&self, tap: &walls::Tap) -> (f64, f64) {
        self.ducts.network.cell_gas(tap.duct, tap.cell)
    }

    /// Runs the gas until the next output sample is complete and writes each
    /// mouth's mass flow into `mass_flow` [kg/s], positive outward. An error
    /// when the sample would take more work than [`MAX_SAMPLE_WORK`], or once
    /// the flag of [`Self::set_stop`] is raised.
    pub fn next_sample(&mut self, mass_flow: &mut [f64]) -> Result<(), DuctError> {
        let mut used = 0;
        while self.queues.iter().any(VecDeque::is_empty) || self.taps.waiting() {
            if self
                .stop
                .as_ref()
                .is_some_and(|s| s.load(Ordering::Relaxed))
            {
                return Err(DuctError::Stopped);
            }
            if used == self.most_substeps {
                return Err(DuctError::TooManySubsteps);
            }
            used += 1;
            self.substep()?;
        }
        for (out, queue) in mass_flow.iter_mut().zip(&mut self.queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
        for (out, queue) in self.volume.iter_mut().zip(&mut self.volume_queues) {
            *out = queue.pop_front().unwrap_or(0.0);
        }
        self.taps.pop();
        Ok(())
    }

    /// Loads a cylinder whose valve has just opened.
    fn open(&mut self, i: usize, angle: f64) {
        let evo = self.frame.evo[i];
        let mut pressure = evo.pressure;
        // A motored cylinder has no combustion to vary.
        if self.variation > 0.0 && !self.frame.disabled[i] {
            let draw = f64::from(self.noise.next_gaussian());
            let scale =
                (1.0 + self.variation * draw).clamp(1.0 - MAX_EXCURSION, 1.0 + MAX_EXCURSION);
            let manifold = self.frame.manifold_pressure[i];
            pressure = manifold + (pressure - manifold) * scale;
        }
        let y = evo.burned_fraction.clamp(0.0, 1.0);
        let at_evo = self.geometry.safe_volume(self.valve.open_angle);
        let mass = pressure * at_evo / (self.gas.r(y) * evo.temperature);
        self.jets[i].opened(self.time);
        let c = &mut self.cylinders[i];
        c.open = true;
        c.mass = mass;
        c.energy = mass * self.gas.internal_energy(evo.temperature, y);
        c.burned = mass * y;
        c.angle = angle;
        c.volume = at_evo;
        c.at_opening = mass;
        c.out = 0.0;
    }

    fn state(&self, c: &Reservoir) -> ValveCylinder {
        let y = (c.burned / c.mass).clamp(0.0, 1.0);
        let temperature = self.gas.temperature_from_u(c.energy / c.mass, y);
        ValveCylinder {
            pressure: c.mass * self.gas.r(y) * temperature / c.volume,
            temperature,
            burned_fraction: y,
        }
    }

    /// Cylinder `i` in the middle of a substep, `h` seconds on and at cycle
    /// angle `at`, moved there by `flow` through its valve. Left at the start
    /// of the substep it would lag the pipe by half of one, and an open valve
    /// would feed the waves instead of only passing them.
    fn halfway(&self, i: usize, flow: ValveFlow, h: f64, at: f64) -> ValveCylinder {
        let now = self.state(&self.cylinders[i]);
        let half = self.moved(i, &now, flow, h, at, at);
        let burned = (half.burned / half.mass).clamp(0.0, 1.0);
        if half.mass > 0.0 && half.energy > half.mass * self.gas.internal_energy(200.0, burned) {
            self.state(&half)
        } else {
            now
        }
    }

    /// One lockstep substep of the whole exhaust.
    fn substep(&mut self) -> Result<(), DuctError> {
        // The valves are set for the middle of the substep about to be taken,
        // its length guessed from the last one.
        let ahead = 0.5 * self.omega * self.last;
        for i in 0..self.cylinders.len() {
            let angle = wrap_cycle(self.crank - self.cylinders[i].offset);
            let area = self.valve.effective_area(angle + ahead);
            if area > 0.0 && !self.cylinders[i].open {
                self.open(i, angle);
            } else if area <= 0.0 && self.cylinders[i].open {
                let c = &mut self.cylinders[i];
                c.open = false;
                c.cycle = Some(CycleRecord {
                    at_opening: c.at_opening,
                    at_closing: c.mass,
                    expelled: c.out,
                });
                self.jets[i].shut();
            }
            let valve = self.ducts.valves[i];
            let mut fluctuation = 0.0;
            if self.cylinders[i].open {
                // The duct's faces are half a substep on, and so must the
                // cylinder be, moved by what its valve last passed.
                let flow = self.ducts.network.valve_flow(valve);
                let ahead = wrap_cycle(angle + ahead);
                let state = self.halfway(i, flow, 0.5 * self.last, ahead);
                self.ducts.network.set_cylinder(valve, state);
                if self.jet_noise {
                    let lift = self.valve.lift(angle + ahead);
                    fluctuation = self.jets[i].fluctuation(
                        &self.ducts,
                        i,
                        self.gas,
                        state,
                        lift,
                        self.time,
                        self.period,
                    );
                }
            }
            self.ducts
                .network
                .set_valve_area(valve, area * (1.0 + fluctuation));
        }

        let h = self.ducts.network.advance(f64::INFINITY)?;
        self.last = h;
        self.time += h;
        self.crank = wrap_cycle(self.crank + self.omega * h);

        for i in 0..self.cylinders.len() {
            if self.cylinders[i].open {
                let flow = self.ducts.network.valve_flow(self.ducts.valves[i]);
                self.exchange(i, flow, h);
            }
        }

        for (bank, &tail) in self.ducts.tailpipes.iter().enumerate() {
            let mass = self.ducts.network.end_flux((tail, End::Right)).mass;
            // Divided by the face's own density in the same substep: where hot
            // gas meets cold at the mouth the mass flow jumps and the velocity
            // does not.
            let face = self.ducts.network.duct(tail).end_state(End::Right);
            let volume = mass / face.density;
            let queue = &mut self.queues[bank];
            self.outlets[bank].push(h, mass, |x| queue.push_back(x));
            let queue = &mut self.volume_queues[bank];
            self.volume_outlets[bank].push(h, volume, |x| queue.push_back(x));
        }
        self.taps
            .push(&self.ducts.network, self.ambient_pressure, h);
        Ok(())
    }

    /// Cylinder `i` after `h` seconds: what its exhaust valve passed, what
    /// its intake valve did during the overlap, its walls and its piston,
    /// which ends at cycle angle `to`. The piston works against, and gas
    /// pushed back leaves as, `middle`: the state half way, which makes the
    /// step second order. The tables are read at `at`, the angle there.
    fn moved(
        &self,
        i: usize,
        middle: &ValveCylinder,
        exhaust: ValveFlow,
        h: f64,
        at: f64,
        to: f64,
    ) -> Reservoir {
        let c = self.cylinders[i];
        let cell = ((at / CYCLE_ANGLE * PHASE_CELLS as f64) as usize).min(PHASE_CELLS - 1);
        let (intake_flow, wall_loss) = if self.frame.disabled[i] {
            (
                &self.frame.motored_intake_flow,
                &self.frame.motored_wall_loss,
            )
        } else {
            (&self.frame.intake_flow, &self.frame.wall_loss)
        };
        let intake = intake_flow[cell] * h;
        let volume = self.geometry.safe_volume(to);

        let mass = c.mass - exhaust.mass * h + intake;
        let mut energy = c.energy
            - exhaust.energy * h
            - wall_loss[cell] * h
            - middle.pressure * (volume - c.volume);
        let mut burned = c.burned - exhaust.burned * h;
        if intake >= 0.0 {
            energy += intake * self.gas.enthalpy(self.frame.intake_temperature, 0.0);
        } else {
            energy += intake
                * self
                    .gas
                    .enthalpy(middle.temperature, middle.burned_fraction);
            burned += intake * middle.burned_fraction;
        }
        Reservoir {
            mass,
            energy,
            burned,
            angle: to,
            volume,
            out: c.out + exhaust.mass * h,
            ..c
        }
    }

    /// Takes an open cylinder through the substep just taken, with exactly
    /// what its valve passed in it.
    fn exchange(&mut self, i: usize, exhaust: ValveFlow, h: f64) {
        let angle = wrap_cycle(self.crank - self.cylinders[i].offset);
        let at = wrap_cycle(angle - 0.5 * self.omega * h);
        let middle = self.halfway(i, exhaust, 0.5 * h, at);
        let mut c = self.moved(i, &middle, exhaust, h, at, angle);
        // A cylinder cannot be emptied: these only guard the arithmetic.
        c.mass = c.mass.max(1e-9);
        c.burned = c.burned.clamp(0.0, c.mass);
        let least = c.mass * self.gas.internal_energy(200.0, c.burned / c.mass);
        c.energy = c.energy.max(least);
        self.cylinders[i] = c;
    }
}
