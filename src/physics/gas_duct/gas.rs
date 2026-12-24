//! The equation of state: the cylinder's [`GasMixture`], in a form the duct's
//! loops can use.
//!
//! The mixture's `cp` is a quartic in temperature on each side of 1000 K and
//! linear in the burnt fraction, so its coefficients are read back from
//! [`GasMixture`] through its public functions. This is the same polynomial,
//! not a fit: the two agree to round-off. Energy is the mixture's sensible
//! internal energy, zero enthalpy at 298.15 K, so what a cylinder loses through
//! a valve is what a duct gains.
//!
//! Temperature is explicit on any state given as pressure and density. Only a
//! conserved state needs it solved from internal energy.

use super::Primitive;
use crate::physics::gas_mixture::GasMixture;

/// Where the mixture switches polynomials [K].
const MID_TEMPERATURE: f64 = 1000.0;
/// The range of the mixture's polynomials; `cp` is held outside it [K].
const FIT_RANGE: (f64, f64) = (200.0, 6000.0);
/// A scalar temperature solve stops after a correction this small: Newton's
/// method squares the error, so what is left is far below round-off in any
/// quantity that matters [K].
const SOLVED: f64 = 1e-3;

/// Ideal-gas properties of fresh charge and burnt products, mixed by the burnt
/// mass fraction. One equivalence ratio and fuel for everything that uses it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gas {
    /// Gas constant of the fresh charge, and burnt less fresh [J/(kg K)].
    r: f64,
    dr: f64,
    /// `cp` coefficients below and above 1000 K, then the enthalpy constant;
    /// each for the fresh charge, then burnt less fresh.
    low: [f64; 6],
    dlow: [f64; 6],
    high: [f64; 6],
    dhigh: [f64; 6],
    range: (f64, f64),
    /// What makes the entropy of the two polynomials meet at 1000 K, for the
    /// fresh charge and burnt less fresh: worked out once, a logarithm each.
    join: f64,
    djoin: f64,
}

/// The coefficients of `cp` on one range for one composition, from its value at
/// five temperatures.
fn quartic(mixture: &GasMixture, x: f64, (from, to): (f64, f64)) -> [f64; 6] {
    // Chebyshev points, strictly inside the range, in thousands of kelvin.
    let mut rows = [[0.0; 6]; 5];
    for (k, row) in rows.iter_mut().enumerate() {
        let node = (std::f64::consts::PI * (k as f64 + 0.5) / 5.0).cos();
        let t = 0.5 * (from + to) + 0.5 * (to - from) * node;
        let s = t / 1000.0;
        *row = [1.0, s, s * s, s * s * s, s * s * s * s, mixture.cp(t, x)];
    }
    for column in 0..5 {
        let pivot = (column..5)
            .max_by(|&a, &b| rows[a][column].abs().total_cmp(&rows[b][column].abs()))
            .unwrap_or(column);
        rows.swap(column, pivot);
        let lead = rows[column];
        for (i, row) in rows.iter_mut().enumerate() {
            if i != column {
                let factor = row[column] / lead[column];
                for (value, lead) in row.iter_mut().zip(lead) {
                    *value -= factor * lead;
                }
            }
        }
    }
    let mut c = [0.0; 6];
    for (i, row) in rows.iter().enumerate() {
        c[i] = row[5] / row[i] / 1000f64.powi(i as i32);
    }
    // The constant that makes the enthalpy the mixture's.
    let t = 0.5 * (from + to);
    c[5] = mixture.enthalpy(t, x) - integral(&c, t);
    c
}

#[inline(always)]
fn integral(c: &[f64; 6], t: f64) -> f64 {
    t * (c[0] + t * (c[1] * 0.5 + t * (c[2] * (1.0 / 3.0) + t * (c[3] * 0.25 + t * c[4] * 0.2))))
}

fn difference(a: [f64; 6], b: [f64; 6]) -> [f64; 6] {
    std::array::from_fn(|i| b[i] - a[i])
}

impl From<&GasMixture> for Gas {
    fn from(mixture: &GasMixture) -> Self {
        let low = |x| quartic(mixture, x, (FIT_RANGE.0, MID_TEMPERATURE));
        let high = |x| quartic(mixture, x, (MID_TEMPERATURE, FIT_RANGE.1));
        let mut gas = Self {
            r: mixture.r(0.0),
            dr: mixture.r(1.0) - mixture.r(0.0),
            low: low(0.0),
            dlow: difference(low(0.0), low(1.0)),
            high: high(0.0),
            dhigh: difference(high(0.0), high(1.0)),
            range: FIT_RANGE,
            join: 0.0,
            djoin: 0.0,
        };
        gas.meet();
        gas
    }
}

impl From<GasMixture> for Gas {
    fn from(mixture: GasMixture) -> Self {
        Self::from(&mixture)
    }
}

impl Gas {
    /// Specific gas constant [J/(kg K)].
    #[inline(always)]
    pub fn r(&self, y: f64) -> f64 {
        self.r + clamp(y, 0.0, 1.0) * self.dr
    }

    /// `(R, cp, h)` at a temperature and burnt fraction, without branches.
    #[inline(always)]
    pub(crate) fn properties(&self, t: f64, y: f64) -> (f64, f64, f64) {
        let y = clamp(y, 0.0, 1.0);
        let held = clamp(t, self.range.0, self.range.1);
        let low = held < MID_TEMPERATURE;
        let pick = |i: usize| {
            let base = if low { self.low[i] } else { self.high[i] };
            let change = if low { self.dlow[i] } else { self.dhigh[i] };
            base + y * change
        };
        let c = [pick(0), pick(1), pick(2), pick(3), pick(4), pick(5)];
        let cp = c[0] + held * (c[1] + held * (c[2] + held * (c[3] + held * c[4])));
        let h = c[5] + integral(&c, held) + cp * (t - held);
        (self.r + y * self.dr, cp, h)
    }

    /// Constant-pressure specific heat [J/(kg K)].
    pub fn cp(&self, temperature: f64, y: f64) -> f64 {
        self.properties(temperature, y).1
    }

    /// Ratio of specific heats [-].
    pub fn gamma(&self, temperature: f64, y: f64) -> f64 {
        let (r, cp, _) = self.properties(temperature, y);
        cp / (cp - r)
    }

    /// Sensible enthalpy from 298.15 K [J/kg].
    pub fn enthalpy(&self, temperature: f64, y: f64) -> f64 {
        self.properties(temperature, y).2
    }

    /// Sensible internal energy, `h - R T` [J/kg].
    pub fn internal_energy(&self, temperature: f64, y: f64) -> f64 {
        let (r, _, h) = self.properties(temperature, y);
        h - r * temperature
    }

    /// Temperature holding `internal_energy` [K], by Newton's method.
    pub(crate) fn temperature_from_u(&self, internal_energy: f64, y: f64) -> f64 {
        solve(|t| {
            let (r, cp, h) = self.properties(t, y);
            (h - r * t - internal_energy, cp - r)
        })
    }

    /// Temperature holding `enthalpy` [K], searching from `guess`.
    pub(crate) fn temperature_from_h(&self, enthalpy: f64, y: f64, guess: f64) -> f64 {
        solve_from(guess, |t| {
            let (_, cp, h) = self.properties(t, y);
            (h - enthalpy, cp)
        })
    }

    /// `integral of cp / T dT` of one polynomial, from an arbitrary origin.
    #[inline(always)]
    fn part(base: &[f64; 6], change: &[f64; 6], y: f64, t: f64) -> f64 {
        let c: [f64; 5] = std::array::from_fn(|i| base[i] + y * change[i]);
        c[0] * t.ln() + t * (c[1] + t * (c[2] / 2.0 + t * (c[3] / 3.0 + t * c[4] / 4.0)))
    }

    fn meet(&mut self) {
        let step = |y| {
            Self::part(&self.low, &self.dlow, y, MID_TEMPERATURE)
                - Self::part(&self.high, &self.dhigh, y, MID_TEMPERATURE)
        };
        let (fresh, burned) = (step(0.0), step(1.0));
        (self.join, self.djoin) = (fresh, burned - fresh);
    }

    /// `integral of cp / T dT`, from an arbitrary origin [J/(kg K)].
    pub(crate) fn entropy(&self, temperature: f64, y: f64) -> f64 {
        let y = clamp(y, 0.0, 1.0);
        let held = clamp(temperature, self.range.0, self.range.1);
        let inside = if held < MID_TEMPERATURE {
            Self::part(&self.low, &self.dlow, y, held)
        } else {
            Self::part(&self.high, &self.dhigh, y, held) + self.join + y * self.djoin
        };
        if held == temperature {
            inside
        } else {
            inside + self.cp(held, y) * (temperature / held).ln()
        }
    }

    /// Pressure over the starting pressure after an isentropic change of
    /// temperature from `from` to `to`.
    pub(crate) fn isentropic_pressure_ratio(&self, from: f64, to: f64, y: f64) -> f64 {
        ((self.entropy(to, y) - self.entropy(from, y)) / self.r(y)).exp()
    }

    /// Temperature at which the entropy is `entropy`, searching from `guess`
    /// [K].
    pub(crate) fn temperature_from_entropy(&self, entropy: f64, y: f64, guess: f64) -> f64 {
        solve_from(guess, |t| (self.entropy(t, y) - entropy, self.cp(t, y) / t))
    }

    /// Temperature at which gas expanded from rest at `stagnation` kelvin is
    /// sonic [K].
    pub(crate) fn sonic_temperature(&self, stagnation: f64, y: f64) -> f64 {
        let (r, cp, total) = self.properties(stagnation, y);
        // The slope leaves out how `gamma` moves, so this closes on the root by
        // a steady factor of some fifty a pass, not by squaring: it is run to a
        // far smaller correction than the others.
        let guess = stagnation * (2.0 * (cp - r) / (2.0 * cp - r));
        solve_to(guess, 1e-6, |t| {
            let (r, cp, h) = self.properties(t, y);
            let gamma = cp / (cp - r);
            (h + 0.5 * gamma * r * t - total, cp + 0.5 * gamma * r)
        })
    }

    /// Temperature [K].
    pub fn temperature(&self, pressure: f64, density: f64, y: f64) -> f64 {
        pressure / (density * self.r(y))
    }

    /// Density [kg/m^3].
    pub fn density(&self, pressure: f64, temperature: f64, y: f64) -> f64 {
        pressure / (self.r(y) * temperature)
    }

    /// The ratio of specific heats of a state.
    pub(crate) fn gamma_of(&self, w: &Primitive) -> f64 {
        let y = w.burned_fraction;
        self.gamma(self.temperature(w.pressure, w.density, y), y)
    }

    /// Speed of sound of a state [m/s].
    pub fn sound_speed(&self, w: &Primitive) -> f64 {
        (self.gamma_of(w) * w.pressure / w.density).sqrt()
    }

    /// `rho e / p` and the ratio of specific heats of a state: what the fluxes
    /// need of it.
    pub(crate) fn factors(&self, w: &Primitive) -> (f64, f64) {
        let t = self.temperature(w.pressure, w.density, w.burned_fraction);
        let (r, cp, h) = self.properties(t, w.burned_fraction);
        ((h - r * t) / (r * t), cp / (cp - r))
    }

    /// Specific enthalpy plus kinetic energy of a state [J/kg].
    pub(crate) fn total_enthalpy(&self, w: &Primitive) -> f64 {
        let y = w.burned_fraction;
        self.enthalpy(self.temperature(w.pressure, w.density, y), y) + 0.5 * w.velocity * w.velocity
    }

    // The waves below hold the ratio of specific heats of the state they start
    // from, `g`, through the wave.

    /// Velocity change across one acoustic wave that takes `state` to
    /// `pressure`: Toro's pressure function, a shock if the pressure rises and
    /// an isentropic fan if it falls.
    pub(crate) fn wave_velocity_jump(&self, state: &Primitive, g: f64, pressure: f64) -> f64 {
        let c = (g * state.pressure / state.density).sqrt();
        self.wave_jump_and_slope(state, g, c, pressure).0
    }

    /// [`wave_velocity_jump`](Self::wave_velocity_jump) and its derivative in
    /// `pressure`, with the state's sound speed `c` already known.
    pub(crate) fn wave_jump_and_slope(
        &self,
        state: &Primitive,
        g: f64,
        c: f64,
        pressure: f64,
    ) -> (f64, f64) {
        if pressure > state.pressure {
            let a = 2.0 / ((g + 1.0) * state.density);
            let b = (g - 1.0) / (g + 1.0) * state.pressure;
            let root = (a / (pressure + b)).sqrt();
            let rise = pressure - state.pressure;
            (rise * root, root * (1.0 - 0.5 * rise / (pressure + b)))
        } else {
            let z = (pressure / state.pressure).powf((g - 1.0) / (2.0 * g));
            (2.0 * c / (g - 1.0) * (z - 1.0), c * z / (g * pressure))
        }
    }

    /// Density behind the acoustic wave that takes `state` to `pressure`.
    pub(crate) fn density_behind_wave(&self, state: &Primitive, g: f64, pressure: f64) -> f64 {
        let ratio = pressure / state.pressure;
        if ratio > 1.0 {
            let m = (g - 1.0) / (g + 1.0);
            state.density * (ratio + m) / (m * ratio + 1.0)
        } else {
            state.density * ratio.powf(1.0 / g)
        }
    }

    /// Pressure on a wall that `state` approaches at `speed` (negative when
    /// receding): the exact solution of the mirrored Riemann problem.
    pub(crate) fn wall_pressure(&self, state: &Primitive, g: f64, speed: f64) -> f64 {
        if speed > 0.0 {
            let a = 2.0 / ((g + 1.0) * state.density);
            let b = (g - 1.0) / (g + 1.0) * state.pressure;
            let s2 = speed * speed;
            let rise = (s2 + (s2 * s2 + 4.0 * a * s2 * (state.pressure + b)).sqrt()) / (2.0 * a);
            state.pressure + rise
        } else {
            let c = (g * state.pressure / state.density).sqrt();
            let base = (1.0 + 0.5 * (g - 1.0) * speed / c).max(0.0);
            state.pressure * base.powf(2.0 * g / (g - 1.0))
        }
    }
}

#[inline(always)]
fn clamp(x: f64, low: f64, high: f64) -> f64 {
    let x = if x < low { low } else { x };
    if x > high {
        high
    } else {
        x
    }
}

/// Root of a rising function of temperature given with its slope.
fn solve(f: impl Fn(f64) -> (f64, f64)) -> f64 {
    solve_from(MID_TEMPERATURE, f)
}

fn solve_from(t: f64, f: impl Fn(f64) -> (f64, f64)) -> f64 {
    solve_to(t, SOLVED, f)
}

fn solve_to(mut t: f64, settled: f64, f: impl Fn(f64) -> (f64, f64)) -> f64 {
    for _ in 0..30 {
        let (error, slope) = f(t);
        let step = error / slope;
        t -= step;
        if step.abs() <= settled {
            break;
        }
    }
    t
}

/// A perfect gas with constant properties: the exact reference of the analytic
/// tests. It runs the same code, as a mixture whose polynomials are constants
/// and whose energy is counted from 0 K.
#[cfg(test)]
#[derive(Debug, Clone, Copy)]
pub(crate) struct Ideal {
    pub gamma: f64,
    pub gas_constant: f64,
}

#[cfg(test)]
impl From<Ideal> for Gas {
    fn from(ideal: Ideal) -> Self {
        let cp = ideal.gamma * ideal.gas_constant / (ideal.gamma - 1.0);
        let c = [cp, 0.0, 0.0, 0.0, 0.0, 0.0];
        Self {
            r: ideal.gas_constant,
            dr: 0.0,
            low: c,
            dlow: [0.0; 6],
            high: c,
            dhigh: [0.0; 6],
            // Zero is open: a pure number here would extrapolate from it.
            range: (f64::MIN_POSITIVE, f64::INFINITY),
            join: 0.0,
            djoin: 0.0,
        }
    }
}

#[cfg(test)]
impl Ideal {
    pub fn sound_speed(&self, pressure: f64, density: f64) -> f64 {
        (self.gamma * pressure / density).sqrt()
    }

    pub fn temperature(&self, pressure: f64, density: f64) -> f64 {
        pressure / (density * self.gas_constant)
    }

    pub fn density(&self, pressure: f64, temperature: f64) -> f64 {
        pressure / (self.gas_constant * temperature)
    }

    pub fn wave_velocity_jump(&self, state: &Primitive, pressure: f64) -> f64 {
        Gas::from(*self).wave_velocity_jump(state, self.gamma, pressure)
    }

    pub fn density_behind_wave(&self, state: &Primitive, pressure: f64) -> f64 {
        Gas::from(*self).density_behind_wave(state, self.gamma, pressure)
    }
}

#[cfg(test)]
mod tests;
