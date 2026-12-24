//! A loss between two duct ends: a throttle plate, a filter element.
//!
//! Each end faces a node without volume, as at an area step, and the two nodes
//! differ by what the restriction drops. With `q` the velocity head of the
//! arriving pipe, the upstream stagnation pressure is `P_u + q`, and the
//! downstream node is where an orifice of area `A_eq` fed from it passes the
//! same mass, less `R Q` for a resistive sheet:
//!
//! ```text
//! m = A_eq (P_u + q) Psi(P_d / (P_u + q)) / sqrt(R T)
//! 1 / A_eq = 1 / A_throat - 1 / A_pipe
//! ```
//!
//! At low speed that is the Borda-Carnot loss of a throat in a pipe,
//! `(A_pipe / A_throat - 1)^2 q`, so a throat as wide as the pipe loses nothing
//! and a nearly shut one is the plain orifice.

use super::{Leg, Port};
use crate::physics::gas_duct::{closed_end, departing, Gas, Primitive, Still};
use crate::physics::thermodynamics::flow_function;

/// How far past choking the pressure ratio is let fall, as a power of the flow
/// over the choked flow. A choked throat leaves the downstream pressure free;
/// this steep a fall keeps the flow within 1 percent of choked while keeping
/// the mass balance monotonic.
const CHOKE_STEEPNESS: i32 = 100;

#[derive(Debug, Clone)]
pub(super) struct Restriction {
    pub(super) legs: [Leg; 2],
    /// Effective flow area of the throat [m^2].
    pub(super) throat: f64,
    /// Pressure dropped per volume flow [Pa s/m^3].
    pub(super) resistance: f64,
    pressure: f64,
    slope: f64,
}

impl Restriction {
    pub(super) fn new(legs: [Leg; 2]) -> Self {
        Self {
            legs,
            throat: f64::INFINITY,
            resistance: 0.0,
            pressure: 0.0,
            slope: 0.0,
        }
    }

    pub(super) fn ports(&self) -> [Port; 2] {
        [self.legs[0].port, self.legs[1].port]
    }
}

/// Downstream over upstream stagnation pressure at which an orifice passes
/// `phi = m sqrt(R T) / (A P)`.
fn pressure_ratio(phi: f64, g: f64) -> f64 {
    // The series of the flow function about rest.
    let drop = 0.5 * phi * phi * (1.0 + 0.75 * phi * phi / g);
    if drop < 0.02 {
        return 1.0 - drop;
    }
    let critical = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
    let choked = flow_function(critical, g);
    if phi >= choked {
        return critical * (choked / phi).powi(CHOKE_STEEPNESS);
    }
    let k = 2.0 * g / (g - 1.0);
    let mut pr = critical + (1.0 - critical) * (1.0 - (phi / choked).powi(2)).sqrt();
    for _ in 0..6 {
        let (a, b) = (pr.powf(2.0 / g), pr.powf((g + 1.0) / g));
        let value = k * (a - b) - phi * phi;
        let slope = k * (2.0 / g * a - (g + 1.0) / g * b) / pr;
        if slope >= 0.0 {
            break;
        }
        pr = (pr - value / slope).clamp(critical, 1.0);
    }
    pr
}

/// The flux through both ends, from the states inside them.
pub(super) fn solve(gas: &Gas, restriction: &mut Restriction) {
    if restriction.throat <= 0.0 {
        for leg in &mut restriction.legs {
            (leg.flux, leg.face) = closed_end(gas, &leg.inside, leg.outward, leg.area);
        }
        return;
    }
    let brought_to_rest = |leg: &Leg| {
        gas.wall_pressure(
            &leg.inside.w,
            leg.inside.gamma,
            leg.outward * leg.inside.w.velocity,
        )
    };
    let [a, b] = [
        brought_to_rest(&restriction.legs[0]),
        brought_to_rest(&restriction.legs[1]),
    ];
    let upstream = usize::from(b > a);
    let range = (a.min(b), a.max(b));
    // The wrong guess of which side feeds the other shows as a backward flow,
    // and happens only where almost nothing flows.
    if attempt(gas, restriction, upstream, range) < 0.0 {
        attempt(gas, restriction, 1 - upstream, range);
    }
}

/// Solves with leg `u` feeding the other and returns the mass flow from it.
fn attempt(gas: &Gas, restriction: &mut Restriction, u: usize, range: (f64, f64)) -> f64 {
    let Restriction {
        legs,
        throat,
        resistance,
        pressure,
        slope,
    } = restriction;
    let (first, second) = legs.split_at_mut(1);
    let (up, down) = if u == 0 {
        (&mut first[0], &mut second[0])
    } else {
        (&mut second[0], &mut first[0])
    };
    let narrowing = 1.0 / *throat - 1.0 / up.area.min(down.area);
    let equivalent = if narrowing > 0.0 {
        1.0 / narrowing
    } else {
        f64::INFINITY
    };
    let w = up.inside.w;
    let g = up.inside.gamma;
    let y = w.burned_fraction;
    let still_temperature = gas.temperature(w.pressure, w.density, y);
    // Stagnation enthalpy, burnt fraction and temperature of what crosses.
    let mut mix = (gas.enthalpy(still_temperature, y), y, still_temperature);
    let node = |pressure: f64, mix: (f64, f64, f64)| Primitive {
        density: gas.density(pressure, mix.2, mix.1),
        velocity: 0.0,
        pressure,
        burned_fraction: mix.1,
    };
    let scale = up.area * w.density * (g * w.pressure / w.density).sqrt();
    let tolerance = 1e-10 * scale;
    let mut balance = |p: f64| {
        let still = Still::new(gas, node(p, mix));
        up.out = departing(gas, &up.inside, p, up.outward);
        up.solve(gas, &still, up.out);
        let m = up.arriving();
        if m > 0.0 {
            let total = up.outward * up.flux.energy / m;
            let fraction = up.outward * up.flux.burned / m;
            mix = (
                total,
                fraction,
                gas.temperature_from_h(total, fraction, mix.2),
            );
        }
        let head = |area: f64| m * m / (2.0 * w.density * area * area);
        let sheet = *resistance * m / w.density;
        let beyond = if m > 0.0 {
            let total = p + head(up.area);
            let phi = m * (gas.r(mix.1) * mix.2).sqrt() / (equivalent * total);
            total * pressure_ratio(phi, g) - sheet
        } else {
            p - head(down.area) + head(equivalent) - sheet
        }
        .max(1.0);
        let still = Still::new(gas, node(beyond, mix));
        down.out = departing(gas, &down.inside, beyond, down.outward);
        down.solve(gas, &still, down.out);
        m + down.arriving()
    };
    match super::secant(*pressure, slope, tolerance, &mut balance) {
        Some(p) => *pressure = p,
        None => {
            *pressure = super::bracketed_root(0.5 * range.0, range.1, tolerance, &mut balance);
            balance(*pressure);
        }
    }
    // Close the last round-off of the root on the side gas leaves by.
    let m = up.arriving();
    let (from, to) = if m >= 0.0 { (up, down) } else { (down, up) };
    let arrived = from.arriving();
    to.flux.mass = -to.outward * arrived;
    to.flux.energy = -to.outward * from.outward * from.flux.energy;
    to.flux.burned = -to.outward * from.outward * from.flux.burned;
    m
}
