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
//! is taken to have the duct's gas properties.

use super::gas_duct::{closed_end, physical_flux, Flux, Gas, Primitive};
use super::gas_junction::bracketed_root;
use super::thermodynamics::flow_function;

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

/// Flux through a valved end, positive along the duct, and the state on the
/// face, given the state just `inside` it.
pub(super) fn valve_end(
    gas: &Gas,
    inside: &Primitive,
    cylinder: &ValveCylinder,
    effective_area: f64,
    face_area: f64,
    outward: f64,
) -> (Flux, Primitive) {
    let orifice = effective_area.min(face_area);
    let leaving = outward * inside.velocity;
    let wall = gas.wall_pressure(inside, leaving);
    if orifice <= 0.0 || cylinder.pressure == wall {
        return closed_end(gas, inside, outward, face_area);
    }
    let g = gas.gamma;
    let r = gas.gas_constant;
    let cp = g * r / (g - 1.0);
    // Mass flow from a stagnation state down to `back`.
    let through = |pressure: f64, temperature: f64, back: f64| {
        orifice * pressure / (r * temperature).sqrt() * flow_function(back / pressure, g)
    };

    let face = if cylinder.pressure > wall {
        let sonic = (2.0 * g * r * cylinder.temperature / (g + 1.0)).sqrt();
        let entering = |pressure: f64| {
            let speed = (gas.wave_velocity_jump(inside, pressure) - leaving).min(sonic);
            let temperature = cylinder.temperature - 0.5 * speed * speed / cp;
            Primitive {
                density: gas.density(pressure, temperature),
                velocity: -outward * speed,
                pressure,
                burned_fraction: cylinder.burned_fraction,
            }
        };
        let tolerance = 1e-14 * through(cylinder.pressure, cylinder.temperature, 0.0);
        let pressure = bracketed_root(wall, cylinder.pressure, tolerance, |p| {
            let w = entering(p);
            through(cylinder.pressure, cylinder.temperature, p)
                - w.density * w.velocity.abs() * face_area
        });
        entering(pressure)
    } else {
        let c = gas.sound_speed(inside.pressure, inside.density);
        let drawn = |pressure: f64| Primitive {
            density: gas.density_behind_wave(inside, pressure),
            velocity: outward * (leaving - gas.wave_velocity_jump(inside, pressure)),
            pressure,
            burned_fraction: inside.burned_fraction,
        };
        // The lowest face pressure the duct can offer: its sonic point, or its
        // own state if it is already supersonic.
        let least = if leaving >= c {
            inside.pressure
        } else {
            let sonic = (2.0 * c + (g - 1.0) * leaving) / (g + 1.0);
            inside.pressure * (sonic / c).powf(2.0 * g / (g - 1.0))
        };
        let tolerance =
            1e-14 * through(wall, gas.temperature(inside.pressure, inside.density), 0.0);
        // Where the orifice would pass more than the duct can bring even then,
        // the root finder stays at `least`: the duct chokes, not the valve.
        let pressure = bracketed_root(least, wall, tolerance, |p| {
            let w = drawn(p);
            let static_temperature = gas.temperature(w.pressure, w.density);
            let temperature = static_temperature + 0.5 * w.velocity * w.velocity / cp;
            let stagnation = p * (temperature / static_temperature).powf(g / (g - 1.0));
            w.density * w.velocity.abs() * face_area
                - through(stagnation, temperature, cylinder.pressure)
        });
        drawn(pressure)
    };
    (physical_flux(gas, &face, face_area), face)
}

#[cfg(test)]
mod tests;
