//! Oxidation, behind the flame and after it, of the unburnt charge the crevices
//! give back to the hot gas.
//!
//! Lavoie's global rate as J. B. Heywood gives it in *Internal Combustion
//! Engine Fundamentals*, section 11.4:
//!
//! ```text
//! d[HC]/dt = -6.7e15 exp(-18735 / T) x_HC x_O2 (p / (R T))^2
//! ```
//!
//! in mol/(cm^3 s), with `[HC]` and `p / (R T)` in mol/cm^3, `T` in K and `x`
//! mole fractions. **It is written here from memory of the book, not checked
//! against a copy.**
//!
//! `x_HC p / (R T)` is `[HC]` itself, so the law is first order in it and
//! `[HC]` decays at `6.7e15 exp(-18735 / T) x_O2 p / (R T)` each second. That
//! rate is the same whether the fuel is counted as its own molecule or as C1:
//! the count scales both sides alike.
//!
//! The cylinder has one zone, so `T` is its mean gas temperature. A burnt
//! zone would be hotter and this would be faster there.

use crate::physics::gas_mixture::UNIVERSAL_GAS_CONSTANT;

/// Lavoie's frequency factor [cm^3/(mol s)] and activation temperature [K].
const FREQUENCY: f64 = 6.7e15;
const ACTIVATION_TEMPERATURE: f64 = 18_735.0;
/// Cubic metres in a cubic centimetre.
const PER_CUBIC_CENTIMETRE: f64 = 1e-6;

/// The share of the unburnt fuel oxidised each second [1/s], in gas at
/// `temperature` [K] and `pressure` [Pa] of which `oxygen` is O2 by moles.
pub fn decay_rate(temperature: f64, pressure: f64, oxygen: f64) -> f64 {
    let concentration = pressure / (UNIVERSAL_GAS_CONSTANT * temperature) * PER_CUBIC_CENTIMETRE;
    FREQUENCY * (-ACTIVATION_TEMPERATURE / temperature).exp() * oxygen * concentration
}
