//! The loops a duct spends its time in.
//!
//! Everything is stored as a structure of arrays and worked through in plain
//! loops over slices cut to the same length, with no branch inside them. That is
//! what lets the compiler use the two-wide registers every x86-64 and aarch64
//! processor has, without naming either.
//!
//! The loops are deliberately short. One long chain of divisions and square
//! roots per face leaves the processor waiting on each in turn, so the Riemann
//! solver is two passes: wave speeds, then fluxes. The passes are kept out of
//! line, because inlined into their caller they lose the knowledge that their
//! arrays do not overlap, and stop being vectorised.

use super::{Gas, Primitive, FRACTION_SLACK};

/// Four values per cell or face: conserved quantities, fluxes, or a primitive
/// state in the order density, velocity, pressure, burnt fraction.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Quad(pub [Vec<f64>; 4]);

impl Quad {
    pub fn new(len: usize) -> Self {
        Self(std::array::from_fn(|_| vec![0.0; len]))
    }

    pub fn len(&self) -> usize {
        self.0[0].len()
    }

    pub fn get(&self, i: usize) -> [f64; 4] {
        std::array::from_fn(|k| self.0[k][i])
    }

    pub fn set(&mut self, i: usize, value: [f64; 4]) {
        for (array, value) in self.0.iter_mut().zip(value) {
            array[i] = value;
        }
    }

    pub fn state(&self, i: usize) -> Primitive {
        primitive_of(self.get(i))
    }

    pub fn set_state(&mut self, i: usize, w: Primitive) {
        self.set(i, array_of(w));
    }
}

fn primitive_of([density, velocity, pressure, burned_fraction]: [f64; 4]) -> Primitive {
    Primitive {
        density,
        velocity,
        pressure,
        burned_fraction,
    }
}

fn array_of(w: Primitive) -> [f64; 4] {
    [w.density, w.velocity, w.pressure, w.burned_fraction]
}

// `if a < b { a } else { b }` is one instruction; `f64::min` is several, for the
// sake of a NaN that the positivity check catches anyway.
#[inline(always)]
fn lesser(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

#[inline(always)]
fn greater(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// Monotonised-central limiter: the central difference unless that would make a
/// new extremum.
#[inline(always)]
pub(super) fn monotonised_central(down: f64, up: f64) -> f64 {
    let size = lesser(
        lesser(2.0 * down.abs(), 2.0 * up.abs()),
        0.5 * (down + up).abs(),
    );
    if down * up > 0.0 {
        size.copysign(down)
    } else {
        0.0
    }
}

#[inline(always)]
fn physical(rho: f64, u: f64, p: f64) -> bool {
    (rho > 0.0) & (p > 0.0) & (u.abs() < f64::INFINITY)
}

/// Every array of a [`Quad`], cut to `n` entries from `first`, so that the
/// compiler can see that no index in a loop over `0..n` is out of bounds.
#[inline(always)]
fn view(q: &Quad, first: usize, n: usize) -> [&[f64]; 4] {
    let [a, b, c, d] = &q.0;
    [
        &a[first..first + n],
        &b[first..first + n],
        &c[first..first + n],
        &d[first..first + n],
    ]
}

#[inline(always)]
fn view_mut(q: &mut Quad, first: usize, n: usize) -> [&mut [f64]; 4] {
    let [a, b, c, d] = &mut q.0;
    [
        &mut a[first..first + n],
        &mut b[first..first + n],
        &mut c[first..first + n],
        &mut d[first..first + n],
    ]
}

/// Limited slope of one variable in every cell. `w` carries a ghost at each
/// end.
#[inline(never)]
fn slopes(w: &[f64], slope: &mut [f64]) {
    let n = slope.len();
    let (before, here, after) = (&w[..n], &w[1..n + 1], &w[2..n + 2]);
    for i in 0..n {
        slope[i] = monotonised_central(here[i] - before[i], after[i] - here[i]);
    }
}

/// Limited slopes and the half-step evolution of every cell's face values, with
/// `ratio = h / dx` and `flare` the area change over the mean area. Returns the
/// cells that had to fall back to a flat profile.
#[inline(never)]
pub(super) fn predict(
    gas: &Gas,
    ratio: f64,
    flare: &[f64],
    centre: &Quad,
    slope: &mut Quad,
    left: &mut Quad,
    right: &mut Quad,
) -> u64 {
    let n = flare.len();
    for (w, slope) in centre.0.iter().zip(&mut slope.0) {
        slopes(w, &mut slope[..n]);
    }
    let here = view(centre, 1, n);
    let slope = view(slope, 0, n);
    let low = view_mut(left, 0, n);
    let high = view_mut(right, 0, n);
    let (gamma, k) = (gas.gamma, -0.5 * ratio);
    let mut failed = 0;
    for i in 0..n {
        let w @ [rho, u, p, _] = [here[0][i], here[1][i], here[2][i], here[3][i]];
        let s = [slope[0][i], slope[1][i], slope[2][i], slope[3][i]];
        let flare = flare[i];
        // Primitive form of the equations, with the area's share of the
        // divergence.
        let change = [
            k * (u * s[0] + rho * s[1] + rho * u * flare),
            k * (u * s[1] + s[2] / rho),
            k * (u * s[2] + gamma * p * s[1] + gamma * p * u * flare),
            k * u * s[3],
        ];
        let l = [
            w[0] + change[0] - 0.5 * s[0],
            w[1] + change[1] - 0.5 * s[1],
            w[2] + change[2] - 0.5 * s[2],
            w[3] + change[3] - 0.5 * s[3],
        ];
        let r = [
            w[0] + change[0] + 0.5 * s[0],
            w[1] + change[1] + 0.5 * s[1],
            w[2] + change[2] + 0.5 * s[2],
            w[3] + change[3] + 0.5 * s[3],
        ];
        let good = physical(l[0], l[1], l[2]) & physical(r[0], r[1], r[2]);
        low[0][i] = if good { l[0] } else { w[0] };
        low[1][i] = if good { l[1] } else { w[1] };
        low[2][i] = if good { l[2] } else { w[2] };
        low[3][i] = if good { l[3] } else { w[3] };
        high[0][i] = if good { r[0] } else { w[0] };
        high[1][i] = if good { r[1] } else { w[1] };
        high[2][i] = if good { r[2] } else { w[2] };
        high[3][i] = if good { r[3] } else { w[3] };
        failed += u64::from(!good);
    }
    failed
}

/// Constants of the equation of state, as the flux wants them.
#[derive(Clone, Copy)]
pub(super) struct Fluid {
    gamma: f64,
    /// `gamma - 1`.
    excess: f64,
    /// `1 / (gamma - 1)`.
    heat: f64,
    /// `gamma / (gamma - 1)`.
    enthalpy: f64,
}

impl Fluid {
    pub fn of(gas: &Gas) -> Self {
        let excess = gas.gamma - 1.0;
        Self {
            gamma: gas.gamma,
            excess,
            heat: 1.0 / excess,
            enthalpy: gas.gamma / excess,
        }
    }
}

/// Einfeldt's bounds on the slowest and fastest wave between the states `l` and
/// `r`: the outer of each side's own and Roe's average.
#[inline(always)]
fn wave_speeds(f: Fluid, l: [f64; 4], r: [f64; 4]) -> (f64, f64) {
    let [rl, ul, pl, _] = l;
    let [rr, ur, pr, _] = r;
    let both = 1.0 / (rl * rr);
    let (il, ir) = (both * rr, both * rl);
    let cl = (f.gamma * pl * il).sqrt();
    let cr = (f.gamma * pr * ir).sqrt();
    // Roe's averages, weighted by the square roots of the densities.
    let weight = (rr * il).sqrt();
    let share = 1.0 / (1.0 + weight);
    let hl = f.enthalpy * pl * il + 0.5 * ul * ul;
    let hr = f.enthalpy * pr * ir + 0.5 * ur * ur;
    let roe_u = (ul + weight * ur) * share;
    let roe_h = (hl + weight * hr) * share;
    let roe_c = greater(f.excess * (roe_h - 0.5 * roe_u * roe_u), 0.0).sqrt();
    (
        lesser(ul - cl, roe_u - roe_c),
        greater(ur + cr, roe_u + roe_c),
    )
}

/// The HLLC flux through a face of `area`, given the wave speed bounds.
#[inline(always)]
fn resolve(f: Fluid, l: [f64; 4], r: [f64; 4], (sl, sr): (f64, f64), area: f64) -> [f64; 4] {
    let [rl, ul, pl, yl] = l;
    let [rr, ur, pr, yr] = r;
    let ml = rl * (sl - ul);
    let mr = rr * (sr - ur);
    let contact = (pr - pl + ml * ul - mr * ur) / (ml - mr);
    // The side the face samples: the left if everything runs rightwards, the
    // right if everything runs leftwards, and otherwise the contact decides.
    let from_left = (sl >= 0.0) | ((sr > 0.0) & (contact >= 0.0));
    let rho = if from_left { rl } else { rr };
    let u = if from_left { ul } else { ur };
    let p = if from_left { pl } else { pr };
    let y = if from_left { yl } else { yr };
    let s = if from_left { sl } else { sr };
    let m = if from_left { ml } else { mr };
    // One division serves all three of 1/rho, p/m and m/(s - contact).
    let gap = s - contact;
    let all = 1.0 / (rho * m * gap);
    let inverse = all * m * gap;
    let p_over_m = all * p * rho * gap;
    let density = all * m * m * rho;

    let mass = rho * u * area;
    let momentum = (rho * u * u + p) * area;
    let energy = u * (f.enthalpy * p + 0.5 * rho * u * u) * area;

    let specific = f.heat * p * inverse + 0.5 * u * u;
    let star = specific + (contact - u) * (contact + p_over_m);
    let jump = s * area;
    let star_mass = mass + jump * (density - rho);
    let star_momentum = momentum + jump * (density * contact - rho * u);
    let star_energy = energy + jump * (density * star - f.heat * p - 0.5 * rho * u * u);

    // Where one side has it all, the star values may not even be finite.
    let supersonic = (sl >= 0.0) | (sr <= 0.0);
    let mass = if supersonic { mass } else { star_mass };
    [
        mass,
        if supersonic { momentum } else { star_momentum },
        if supersonic { energy } else { star_energy },
        // Written from the mass flux so a uniform fraction stays uniform.
        mass * y,
    ]
}

/// HLLC approximate Riemann solver with Einfeldt's wave speed bounds, between
/// the states `l` and `r` through a face of `area`.
pub(super) fn hllc(f: Fluid, l: [f64; 4], r: [f64; 4], area: f64) -> [f64; 4] {
    resolve(f, l, r, wave_speeds(f, l, r), area)
}

/// Fluxes through every face between two cells. `slow` and `fast` are scratch,
/// one entry per such face.
#[inline(never)]
pub(super) fn interior_fluxes(
    gas: &Gas,
    face_area: &[f64],
    left: &Quad,
    right: &Quad,
    slow: &mut [f64],
    fast: &mut [f64],
    flux: &mut Quad,
) {
    let f = Fluid::of(gas);
    let n = left.len() - 1;
    // Face `i + 1` lies between cell `i` and cell `i + 1`.
    let l = view(right, 0, n);
    let r = view(left, 1, n);
    let (slow, fast) = (&mut slow[..n], &mut fast[..n]);
    for i in 0..n {
        let states = (
            [l[0][i], l[1][i], l[2][i], l[3][i]],
            [r[0][i], r[1][i], r[2][i], r[3][i]],
        );
        (slow[i], fast[i]) = wave_speeds(f, states.0, states.1);
    }
    let area = &face_area[1..n + 1];
    let out = view_mut(flux, 1, n);
    for i in 0..n {
        let through = resolve(
            f,
            [l[0][i], l[1][i], l[2][i], l[3][i]],
            [r[0][i], r[1][i], r[2][i], r[3][i]],
            (slow[i], fast[i]),
            area[i],
        );
        out[0][i] = through[0];
        out[1][i] = through[1];
        out[2][i] = through[2];
        out[3][i] = through[3];
    }
}

/// The conserved state `u` as a primitive one.
#[inline(always)]
pub(super) fn primitive(f: Fluid, u: [f64; 4], inverse_area: f64) -> [f64; 4] {
    let density = u[0] * inverse_area;
    let velocity = u[1] / u[0];
    let pressure = f.excess * (u[2] * inverse_area - 0.5 * density * velocity * velocity);
    [density, velocity, pressure, u[3] / u[0]]
}

/// Whether an updated cell may be kept. Every test is made: no branches.
#[allow(clippy::manual_range_contains)]
#[inline(always)]
pub(super) fn acceptable([rho, u, p, y]: [f64; 4]) -> bool {
    physical(rho, u, p) & (y >= -FRACTION_SLACK) & (y <= 1.0 + FRACTION_SLACK)
}

/// The finite volume update of every cell, into `candidate` and, converted,
/// into `next`. `area_change` is from each cell's left face to its right.
/// Returns how many cells came out unphysical.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
pub(super) fn update(
    gas: &Gas,
    ratio: f64,
    inverse_area: &[f64],
    area_change: &[f64],
    state: &Quad,
    flux: &Quad,
    left: &Quad,
    right: &Quad,
    candidate: &mut Quad,
    next: &mut Quad,
) -> u64 {
    let f = Fluid::of(gas);
    let n = state.len();
    let old = view(state, 0, n);
    let into = view(flux, 0, n);
    let out = view(flux, 1, n);
    let (inverse_area, area_change) = (&inverse_area[..n], &area_change[..n]);
    let (left_pressure, right_pressure) = (&left.0[2][..n], &right.0[2][..n]);
    let new = view_mut(candidate, 0, n);
    let w = view_mut(next, 0, n);
    let mut bad = 0;
    for i in 0..n {
        let mut u = [
            old[0][i] + ratio * (into[0][i] - out[0][i]),
            old[1][i] + ratio * (into[1][i] - out[1][i]),
            old[2][i] + ratio * (into[2][i] - out[2][i]),
            old[3][i] + ratio * (into[3][i] - out[3][i]),
        ];
        // The wall of a tapered duct pushes on the gas. Using the same pressure
        // as the faces do at rest is what makes the scheme balance.
        let p = 0.5 * (left_pressure[i] + right_pressure[i]);
        u[1] += ratio * p * area_change[i];
        let state = primitive(f, u, inverse_area[i]);
        new[0][i] = u[0];
        new[1][i] = u[1];
        new[2][i] = u[2];
        new[3][i] = u[3];
        w[0][i] = state[0];
        w[1][i] = state[1];
        w[2][i] = state[2];
        w[3][i] = state[3];
        bad += u64::from(!acceptable(state));
    }
    bad
}

/// Largest `|u| + c` among the `count` states in `w` from `first` on.
pub(super) fn fastest_wave(gas: &Gas, w: &Quad, first: usize, count: usize) -> f64 {
    // A float maximum is not reordered by the compiler; spelling it out over a
    // few lanes lets it take them together.
    const LANES: usize = 4;
    let [rho, u, p, _] = view(w, first, count);
    let speed = |i: usize| u[i].abs() + (gas.gamma * p[i] / rho[i]).sqrt();
    let mut fastest = [0.0; LANES];
    let whole = count - count % LANES;
    for at in (0..whole).step_by(LANES) {
        for (j, lane) in fastest.iter_mut().enumerate() {
            *lane = greater(speed(at + j), *lane);
        }
    }
    for i in whole..count {
        fastest[0] = greater(speed(i), fastest[0]);
    }
    fastest.into_iter().fold(0.0, greater)
}

/// Constants of one exchange with the wall.
pub(super) struct WallTerms<'a> {
    pub gas: Gas,
    /// `f h / 2`, zero for none.
    pub friction: f64,
    /// `4 h_w h / cv`, zero for none.
    pub heat: f64,
    pub wall_temperature: f64,
    pub inverse_area: &'a [f64],
    pub inverse_diameter: &'a [f64],
}

/// Below this `1 - exp(-x)` is taken from its series, good to round-off; the
/// library call would be the most expensive thing in the step.
const SERIES_LIMIT: f64 = 0.02;

#[inline(always)]
fn one_minus_exp<const EXACT: bool>(x: f64) -> f64 {
    if EXACT {
        -(-x).exp_m1()
    } else {
        x * (1.0 - x / 2.0 * (1.0 - x / 3.0 * (1.0 - x / 4.0 * (1.0 - x / 5.0))))
    }
}

/// Friction and heat transfer on the conserved states `u` and their primitive
/// forms `w`, each solved exactly with the other terms frozen, so that no
/// coefficient is too stiff for the step.
#[inline(never)]
pub(super) fn exchange_with_wall(c: &WallTerms, u: &mut Quad, w: &mut Quad) {
    let thinnest = w.0[0].iter().copied().fold(f64::INFINITY, lesser);
    let narrowest = c.inverse_diameter.iter().copied().fold(0.0, greater);
    if c.heat * narrowest / thinnest < SERIES_LIMIT {
        wall_loop::<false>(c, u, w);
    } else {
        wall_loop::<true>(c, u, w);
    }
}

#[inline(never)]
fn wall_loop<const EXACT: bool>(c: &WallTerms, u: &mut Quad, w: &mut Quad) {
    let n = u.len();
    let [mass, momentum, energy, _] = view_mut(u, 0, n);
    let [density, velocity, pressure, _] = view_mut(w, 0, n);
    let (inverse_area, inverse_diameter) = (&c.inverse_area[..n], &c.inverse_diameter[..n]);
    let excess = c.gas.gamma - 1.0;
    let cv = c.gas.gas_constant / excess;
    let inverse_r = 1.0 / c.gas.gas_constant;
    for i in 0..n {
        let rho = density[i];
        // du/dt = -f u |u| / (2 D)
        let drag = 1.0 / (1.0 + c.friction * velocity[i].abs() * inverse_diameter[i]);
        momentum[i] *= drag;
        let speed = velocity[i] * drag;
        let kinetic = 0.5 * rho * speed * speed;
        let now = excess * (energy[i] * inverse_area[i] - kinetic);
        // rho cv dT/dt = 4 h_w (T_wall - T) / D
        let inverse_rho = 1.0 / rho;
        let rate = c.heat * inverse_diameter[i] * inverse_rho;
        let temperature = now * inverse_rho * inverse_r;
        energy[i] +=
            mass[i] * cv * (c.wall_temperature - temperature) * one_minus_exp::<EXACT>(rate);
        velocity[i] = speed;
        pressure[i] = excess * (energy[i] * inverse_area[i] - kinetic);
    }
}
