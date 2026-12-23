//! A poppet valve or port between a cylinder and a duct end.
//!
//! Like [`gas_duct`](super::gas_duct), **not yet wired into the engine**.
//!
//! The valve is a quasi-steady isentropic orifice of a given effective area,
//! solved against the duct's end in every substep: the pressure on the end face
//! is the one at which the orifice passes what the duct's acoustic wave takes
//! or brings.
//!
//! - **Cylinder to duct.** The cylinder is the orifice's upstream stagnation
//!   state and the face pressure its downstream pressure. The gas enters the
//!   duct with the cylinder's total enthalpy, and no faster than sonic.
//! - **Duct to cylinder.** The stagnation state of the gas on the face is
//!   upstream, the cylinder pressure downstream.
//! - **Zero area** is exactly a closed wall.
//!
//! An effective area larger than the duct's end is cut to it. The cylinder gas
//! is the duct's mixture, the orifice is isentropic with its variable specific
//! heats, and the energy that crosses is the total enthalpy of the upstream
//! side. Only the acoustic wave in the duct holds `gamma` constant.

use super::gas_duct::{closed_end, physical_flux, Flux, Gas, Primitive, State};
use super::gas_junction::{bracketed_root, secant};

/// The cylinder side of a valve, as the caller last set it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ValveCylinder {
    /// Pressure [Pa].
    pub pressure: f64,
    /// Temperature [K].
    pub temperature: f64,
    /// Burnt-gas mass fraction [-].
    pub burned_fraction: f64,
}

/// What crosses a valve, positive from the cylinder into the duct.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ValveFlow {
    /// Mass flow rate [kg/s].
    pub mass: f64,
    /// Total enthalpy flow rate [W].
    pub energy: f64,
    /// Burnt-gas mass flow rate [kg/s].
    pub burned: f64,
}

/// [`valve_end_near`] with nothing to start from.
#[cfg(test)]
pub(super) fn valve_end(
    ideal: &super::gas_duct::Ideal,
    inside: &Primitive,
    cylinder: &ValveCylinder,
    effective_area: f64,
    face_area: f64,
    outward: f64,
) -> (Flux, Primitive) {
    let gas = Gas::from(*ideal);
    let (energy, gamma) = gas.factors(inside);
    valve_end_near(
        &gas,
        &State {
            w: *inside,
            energy,
            gamma,
        },
        cylinder,
        effective_area,
        face_area,
        outward,
        (&mut 0.0, &mut 0.0),
    )
}

/// Flux through a valved end, positive along the duct, and the state on the
/// face, given the state just `inside` it. `near` holds the face pressure last
/// found and the slope there, and is where the search starts; zeros search the
/// whole range.
pub(super) fn valve_end_near(
    gas: &Gas,
    end: &State,
    cylinder: &ValveCylinder,
    effective_area: f64,
    face_area: f64,
    outward: f64,
    near: (&mut f64, &mut f64),
) -> (Flux, Primitive) {
    let (last, slope) = near;
    let orifice = effective_area.min(face_area);
    let (inside, g) = (&end.w, end.gamma);
    let leaving = outward * inside.velocity;
    let wall = gas.wall_pressure(inside, g, leaving);
    if orifice <= 0.0 || cylinder.pressure == wall {
        return closed_end(gas, end, outward, face_area);
    }

    let face = if cylinder.pressure > wall {
        let y = cylinder.burned_fraction;
        let r = gas.r(y);
        let (_, cp, total) = gas.properties(cylinder.temperature, y);
        // As at an open end, the sonic speed is solved for only when the gas
        // comes near the constant `gamma` figure.
        let held = cp / (cp - r);
        let near = 0.9 * (held * r * cylinder.temperature * 2.0 / (held + 1.0)).sqrt();
        let sonic = std::cell::OnceCell::new();
        let entering = |pressure: f64| {
            let mut speed = gas.wave_velocity_jump(inside, g, pressure) - leaving;
            if speed > near {
                speed = speed.min(*sonic.get_or_init(|| {
                    let throat = gas.sonic_temperature(cylinder.temperature, y);
                    (gas.gamma(throat, y) * r * throat).sqrt()
                }));
            }
            let temperature = gas.temperature_from_h(
                total - 0.5 * speed * speed,
                y,
                cylinder.temperature - 0.5 * speed * speed / cp,
            );
            Primitive {
                density: gas.density(pressure, temperature, y),
                velocity: -outward * speed,
                pressure,
                burned_fraction: y,
            }
        };
        let through =
            |back: f64| orifice * nozzle(gas, cylinder.pressure, cylinder.temperature, y, back);
        let tolerance = 1e-14 * through(0.0);
        let pressure = find(wall, cylinder.pressure, tolerance, last, slope, |p| {
            let w = entering(p);
            through(p) - w.density * w.velocity.abs() * face_area
        });
        entering(pressure)
    } else {
        let y = inside.burned_fraction;
        let c = (g * inside.pressure / inside.density).sqrt();
        let drawn = |pressure: f64| Primitive {
            density: gas.density_behind_wave(inside, g, pressure),
            velocity: outward * (leaving - gas.wave_velocity_jump(inside, g, pressure)),
            pressure,
            burned_fraction: y,
        };
        // The lowest face pressure the duct can offer: its sonic point, or its
        // own state if it is already supersonic.
        let least = if leaving >= c {
            inside.pressure
        } else {
            let sonic = (2.0 * c + (g - 1.0) * leaving) / (g + 1.0);
            inside.pressure * (sonic / c).powf(2.0 * g / (g - 1.0))
        };
        let scale = gas.temperature(inside.pressure, inside.density, y);
        let tolerance = 1e-14 * orifice * nozzle(gas, wall, scale, y, 0.0);
        // Where the orifice would pass more than the duct can bring even then,
        // the root finder stays at `least`: the duct chokes, not the valve.
        let pressure = find(least, wall, tolerance, last, slope, |p| {
            let w = drawn(p);
            let still = gas.temperature(w.pressure, w.density, y);
            let temperature = gas.temperature_from_h(gas.total_enthalpy(&w), y, still);
            let stagnation = p * gas.isentropic_pressure_ratio(still, temperature, y);
            w.density * w.velocity.abs() * face_area
                - orifice * nozzle(gas, stagnation, temperature, y, cylinder.pressure)
        });
        drawn(pressure)
    };
    (physical_flux(gas, &face, face_area), face)
}

/// Mass flux of an isentropic nozzle from a stagnation state down to `back`
/// pascals, choked below the sonic pressure [kg/(m^2 s)].
pub(super) fn nozzle(gas: &Gas, pressure: f64, temperature: f64, y: f64, back: f64) -> f64 {
    let r = gas.r(y);
    let total = gas.enthalpy(temperature, y);
    let ratio = (back / pressure).min(1.0);
    if ratio > 0.0 {
        let t = gas.isentropic_temperature(temperature, ratio, y);
        let squared = (2.0 * (total - gas.enthalpy(t, y))).max(0.0);
        if squared <= gas.gamma(t, y) * r * t {
            return ratio * pressure / (r * t) * squared.sqrt();
        }
    }
    let t = gas.sonic_temperature(temperature, y);
    let throat = pressure * gas.isentropic_pressure_ratio(temperature, t, y);
    throat / (r * t) * (gas.gamma(t, y) * r * t).sqrt()
}

/// The root between `low` and `high`: from the last one if it is still close,
/// otherwise by searching the range.
fn find(
    low: f64,
    high: f64,
    tolerance: f64,
    last: &mut f64,
    slope: &mut f64,
    mut f: impl FnMut(f64) -> f64,
) -> f64 {
    let guess = if *last > low && *last < high {
        *last
    } else {
        0.0
    };
    let found = secant(guess, slope, tolerance, &mut f).filter(|p| (low..=high).contains(p));
    *last = found.unwrap_or_else(|| bracketed_root(low, high, tolerance, f));
    *last
}

#[cfg(test)]
mod tests;
