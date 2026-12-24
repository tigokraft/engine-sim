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

use super::isa::{cell_loop, Isa};
use super::{Gas, Primitive, FRACTION_SLACK};

/// A temperature correction this small ends the solve: the error left is of the
/// order of its square times `cv' / 2 cv`, under a microkelvin [K].
const SETTLED: f64 = 0.05;
/// Newton passes at most; more means the state is not a gas.
const MAX_PASSES: usize = 30;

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

/// What a flux needs to know of the gas behind each of a set of states:
/// `rho e / p`, and the ratio of specific heats.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Factors {
    pub energy: Vec<f64>,
    pub gamma: Vec<f64>,
}

impl Factors {
    pub fn new(len: usize) -> Self {
        Self {
            energy: vec![0.0; len],
            gamma: vec![0.0; len],
        }
    }
}

cell_loop! {
    /// Limited slope of one variable in every cell. `w` carries a ghost at each
    /// end.
    fn slopes(w: &[f64], slope: &mut [f64]) {
        let n = slope.len();
        let (before, here, after) = (&w[..n], &w[1..n + 1], &w[2..n + 2]);
        for i in 0..n {
            slope[i] = monotonised_central(here[i] - before[i], after[i] - here[i]);
        }
    }
}

cell_loop! {
    /// Limited slopes and the half-step evolution of every cell's face values, with
    /// `ratio = h / dx` and `flare` the area change over the mean area. Returns the
    /// cells that had to fall back to a flat profile.
    ///
    /// `rho e / p` is reconstructed like the primitive variables. Along a particle
    /// path it changes only as the pressure does work on the gas, at
    /// `(1 - (gamma - 1) rho e / p)` times the divergence, which is nothing when
    /// the specific heats are constant.
    fn predict(
        ratio: f64,
        flare: &[f64],
        centre: &Quad,
        factors: &Factors,
        slope: &Quad,
        energy_slope: &[f64],
        left: &mut Quad,
        right: &mut Quad,
        left_energy: &mut [f64],
        right_energy: &mut [f64],
    ) -> u64 {
        let n = flare.len();
        let here = view(centre, 1, n);
        let (energy, gamma) = (&factors.energy[1..n + 1], &factors.gamma[1..n + 1]);
        let energy_slope = &energy_slope[..n];
        let (left_energy, right_energy) = (&mut left_energy[..n], &mut right_energy[..n]);
        let slope = view(slope, 0, n);
        let low = view_mut(left, 0, n);
        let high = view_mut(right, 0, n);
        let k = -0.5 * ratio;
        let mut failed = 0;
        for i in 0..n {
            let w @ [rho, u, p, _] = [here[0][i], here[1][i], here[2][i], here[3][i]];
            let s = [slope[0][i], slope[1][i], slope[2][i], slope[3][i]];
            let flare = flare[i];
            let g = gamma[i];
            // Primitive form of the equations, with the area's share of the
            // divergence.
            let spread = k * (s[1] + u * flare);
            let change = [
                k * (u * s[0]) + rho * spread,
                k * (u * s[1] + s[2] / rho),
                k * (u * s[2]) + g * p * spread,
                k * u * s[3],
            ];
            let e = energy[i];
            let middle = e + k * u * energy_slope[i] + (1.0 - (g - 1.0) * e) * spread;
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
            left_energy[i] = if good {
                middle - 0.5 * energy_slope[i]
            } else {
                e
            };
            right_energy[i] = if good {
                middle + 0.5 * energy_slope[i]
            } else {
                e
            };
            failed += u64::from(!good);
        }
        failed
    }
}

/// One side of a face: its primitive state, `rho e / p` and `gamma`.
#[derive(Clone, Copy)]
pub(super) struct Side {
    pub w: [f64; 4],
    pub energy: f64,
    pub gamma: f64,
}

/// Einfeldt's bounds on the slowest and fastest wave between the states `l` and
/// `r`: the outer of each side's own and Roe's average.
#[inline(always)]
fn wave_speeds(l: Side, r: Side) -> (f64, f64) {
    let [rl, ul, pl, _] = l.w;
    let [rr, ur, pr, _] = r.w;
    let both = 1.0 / (rl * rr);
    let (il, ir) = (both * rr, both * rl);
    let squared_l = l.gamma * pl * il;
    let squared_r = r.gamma * pr * ir;
    let cl = squared_l.sqrt();
    let cr = squared_r.sqrt();
    // Roe's averages, weighted by the square roots of the densities.
    let weight = (rr * il).sqrt();
    let share = 1.0 / (1.0 + weight);
    let roe_u = (ul + weight * ur) * share;
    let gamma = (l.gamma + weight * r.gamma) * share;
    let jump = ur - ul;
    let roe_c = ((squared_l + weight * squared_r) * share
        + 0.5 * (gamma - 1.0) * weight * share * share * jump * jump)
        .sqrt();
    (
        lesser(ul - cl, roe_u - roe_c),
        greater(ur + cr, roe_u + roe_c),
    )
}

/// The HLLC flux through a face of `area`, given the wave speed bounds.
#[inline(always)]
fn resolve(l: Side, r: Side, (sl, sr): (f64, f64), area: f64) -> [f64; 4] {
    let [rl, ul, pl, yl] = l.w;
    let [rr, ur, pr, yr] = r.w;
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
    let e = if from_left { l.energy } else { r.energy };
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
    let energy = u * ((e + 1.0) * p + 0.5 * rho * u * u) * area;

    let specific = e * p * inverse + 0.5 * u * u;
    let star = specific + (contact - u) * (contact + p_over_m);
    let jump = s * area;
    let star_mass = mass + jump * (density - rho);
    let star_momentum = momentum + jump * (density * contact - rho * u);
    let star_energy = energy + jump * (density * star - e * p - 0.5 * rho * u * u);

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
pub(super) fn hllc(l: Side, r: Side, area: f64) -> [f64; 4] {
    resolve(l, r, wave_speeds(l, r), area)
}

cell_loop! {
    /// Fluxes through every face between two cells. `slow` and `fast` are scratch,
    /// one entry per such face.
    fn interior_fluxes(
        face_area: &[f64],
        left: &Quad,
        right: &Quad,
        left_energy: &[f64],
        right_energy: &[f64],
        factors: &Factors,
        slow: &mut [f64],
        fast: &mut [f64],
        flux: &mut Quad,
    ) {
        let n = left.len() - 1;
        // Face `i + 1` lies between cell `i` and cell `i + 1`.
        let l = view(right, 0, n);
        let r = view(left, 1, n);
        let (le, re) = (&right_energy[..n], &left_energy[1..n + 1]);
        // The ratio of specific heats only bounds the waves: the cell's will do.
        let (lg, rg) = (&factors.gamma[1..n + 1], &factors.gamma[2..n + 2]);
        let side = |w: &[&[f64]; 4], e: &[f64], g: &[f64], i: usize| Side {
            w: [w[0][i], w[1][i], w[2][i], w[3][i]],
            energy: e[i],
            gamma: g[i],
        };
        let (slow, fast) = (&mut slow[..n], &mut fast[..n]);
        for i in 0..n {
            (slow[i], fast[i]) = wave_speeds(side(&l, le, lg, i), side(&r, re, rg, i));
        }
        let area = &face_area[1..n + 1];
        let out = view_mut(flux, 1, n);
        for i in 0..n {
            let through = resolve(
                side(&l, le, lg, i),
                side(&r, re, rg, i),
                (slow[i], fast[i]),
                area[i],
            );
            out[0][i] = through[0];
            out[1][i] = through[1];
            out[2][i] = through[2];
            out[3][i] = through[3];
        }
    }
}

/// Whether an updated cell may be kept. Every test is made: no branches.
#[allow(clippy::manual_range_contains)]
#[inline(always)]
pub(super) fn acceptable([rho, u, p, y]: [f64; 4]) -> bool {
    physical(rho, u, p) & (y >= -FRACTION_SLACK) & (y <= 1.0 + FRACTION_SLACK)
}

cell_loop! {
    /// A first guess at each cell's temperature from the last one and the change in
    /// its energy, at the last heat capacity: no polynomial, and in smooth flow
    /// close enough that one Newton pass settles it.
    fn guess(gas: &Gas, e: &[f64], y: &[f64], last: &Factors, t: &mut [f64]) {
        let n = t.len();
        let (e, y) = (&e[..n], &y[..n]);
        let (energy, gamma) = (&last.energy[1..n + 1], &last.gamma[1..n + 1]);
        for i in 0..n {
            let r = gas.r(y[i]);
            t[i] += (e[i] - energy[i] * r * t[i]) * (gamma[i] - 1.0) / r;
        }
    }
}

cell_loop! {
    /// One Newton step of every cell's temperature towards the internal energy
    /// `e`. Leaves `cv` at the temperature it started from and returns how many
    /// cells moved more than [`SETTLED`].
    fn newton(gas: &Gas, e: &[f64], y: &[f64], t: &mut [f64], cv: &mut [f64]) -> u64 {
        let n = t.len();
        let (e, y, cv) = (&e[..n], &y[..n], &mut cv[..n]);
        let mut moving = 0;
        for i in 0..n {
            let (r, cp, h) = gas.properties(t[i], y[i]);
            cv[i] = cp - r;
            let step = (h - r * t[i] - e[i]) / (cp - r);
            t[i] -= step;
            moving += u64::from(step.abs() > SETTLED);
        }
        moving
    }
}

cell_loop! {
    /// Pressure, `rho e / p` and `gamma` from each cell's solved temperature.
    /// Returns how many cells came out unphysical.
    fn close(
        gas: &Gas,
        e: &[f64],
        t: &[f64],
        cv: &[f64],
        w: &mut Quad,
        energy: &mut [f64],
        gamma: &mut [f64],
    ) -> u64 {
        let n = t.len();
        let (e, cv) = (&e[..n], &cv[..n]);
        let (energy, gamma) = (&mut energy[..n], &mut gamma[..n]);
        let [rho, u, p, y] = view_mut(w, 0, n);
        let mut bad = 0;
        for i in 0..n {
            let r = gas.r(y[i]);
            let rt = r * t[i];
            // One division stands for two.
            let inverse = 1.0 / (rt * cv[i]);
            p[i] = rho[i] * rt;
            energy[i] = e[i] * (cv[i] * inverse);
            gamma[i] = 1.0 + r * (rt * inverse);
            bad += u64::from(!acceptable([rho[i], u[i], p[i], y[i]]));
        }
        bad
    }
}

cell_loop! {
    /// The finite volume update of every cell, into `candidate`, and into
    /// `next` all of the primitive state that needs no temperature, with the
    /// specific internal energy left for [`thermal`]. `area_change` is from
    /// each cell's left face to its right.
    fn update(
        ratio: f64,
        inverse_area: &[f64],
        area_change: &[f64],
        state: &Quad,
        flux: &Quad,
        left: &Quad,
        right: &Quad,
        candidate: &mut Quad,
        next: &mut Quad,
        internal: &mut [f64],
    ) {
        let n = state.len();
        let old = view(state, 0, n);
        let into = view(flux, 0, n);
        let out = view(flux, 1, n);
        let (inverse_area, area_change) = (&inverse_area[..n], &area_change[..n]);
        let (left_pressure, right_pressure) = (&left.0[2][..n], &right.0[2][..n]);
        let new = view_mut(candidate, 0, n);
        let w = view_mut(next, 0, n);
        let internal = &mut internal[..n];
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
            let inverse_mass = 1.0 / u[0];
            let velocity = u[1] * inverse_mass;
            new[0][i] = u[0];
            new[1][i] = u[1];
            new[2][i] = u[2];
            new[3][i] = u[3];
            w[0][i] = u[0] * inverse_area[i];
            w[1][i] = velocity;
            w[3][i] = u[3] / u[0];
            internal[i] = u[2] * inverse_mass - 0.5 * velocity * velocity;
        }
    }
}

/// The temperature, pressure and gas factors of each updated cell from its
/// internal energy. `temperature` comes in as the last one's and leaves solved.
/// Returns how many cells came out unphysical.
#[allow(clippy::too_many_arguments)]
pub(super) fn thermal(
    isa: Isa,
    gas: &Gas,
    internal: &[f64],
    next: &mut Quad,
    temperature: &mut [f64],
    cv: &mut [f64],
    last: &Factors,
    factors: &mut Factors,
) -> u64 {
    let n = temperature.len();
    isa.guess(gas, internal, &next.0[3], last, temperature);
    for _ in 0..MAX_PASSES {
        if isa.newton(gas, internal, &next.0[3], temperature, cv) == 0 {
            break;
        }
    }
    isa.close(
        gas,
        &internal[..n],
        temperature,
        cv,
        next,
        &mut factors.energy,
        &mut factors.gamma,
    )
}

cell_loop! {
    /// Largest `|u| + c` among the `count` states in `w` from `first` on.
    fn fastest_wave(w: &Quad, gamma: &[f64], first: usize, count: usize) -> f64 {
        // A float maximum is not reordered by the compiler; spelling it out over a
        // few lanes lets it take them together.
        const LANES: usize = 4;
        let [rho, u, p, _] = view(w, first, count);
        let gamma = &gamma[first..first + count];
        let speed = |i: usize| u[i].abs() + (gamma[i] * p[i] / rho[i]).sqrt();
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
}

/// Constants of one exchange with the wall.
pub(super) struct WallTerms<'a> {
    pub gas: Gas,
    /// `f h / 2`, zero for none.
    pub friction: f64,
    /// `4 h_w h`, zero for none.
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
        // Multiplied by the reciprocals: a third and a fifth are not exact,
        // and the compiler will not do it unasked.
        x * (1.0 - x / 2.0 * (1.0 - x * (1.0 / 3.0) * (1.0 - x / 4.0 * (1.0 - x * 0.2))))
    }
}

cell_loop! {
    /// Friction and heat transfer on the conserved states `u` and their primitive
    /// forms `w`, each solved exactly with the other terms frozen, so that no
    /// coefficient is too stiff for the step. The specific heat is that at the
    /// start of the exchange.
    fn exchange_with_wall(
        c: &WallTerms,
        u: &mut Quad,
        w: &mut Quad,
        temperature: &mut [f64],
        cv: &[f64],
        factors: &mut Factors,
    ) {
        let thinnest = w.0[0].iter().copied().fold(f64::INFINITY, lesser);
        let narrowest = c.inverse_diameter.iter().copied().fold(0.0, greater);
        // No mixture's `cv` is below this [J/(kg K)].
        const LEAST_CV: f64 = 600.0;
        if c.heat * narrowest / (thinnest * LEAST_CV) < SERIES_LIMIT {
            wall_loop::<false>(c, u, w, temperature, cv, factors);
        } else {
            wall_loop::<true>(c, u, w, temperature, cv, factors);
        }
    }
}

#[inline(always)]
fn wall_loop<const EXACT: bool>(
    c: &WallTerms,
    u: &mut Quad,
    w: &mut Quad,
    temperature: &mut [f64],
    cv: &[f64],
    factors: &mut Factors,
) {
    let n = u.len();
    let [mass, momentum, energy, _] = view_mut(u, 0, n);
    let [density, velocity, pressure, fraction] = view_mut(w, 0, n);
    let (inverse_area, inverse_diameter) = (&c.inverse_area[..n], &c.inverse_diameter[..n]);
    let temperature = &mut temperature[..n];
    let cv = &cv[..n];
    let ratio = &mut factors.energy[..n];
    for i in 0..n {
        let rho = density[i];
        let r = c.gas.r(fraction[i]);
        let cv = cv[i];
        // One division stands for two: 1 / (rho cv).
        let inverse_capacity = 1.0 / (rho * cv);
        let inverse_cv = rho * inverse_capacity;
        // du/dt = -f u |u| / (2 D)
        let drag = 1.0 / (1.0 + c.friction * velocity[i].abs() * inverse_diameter[i]);
        momentum[i] *= drag;
        let speed = velocity[i] * drag;
        // What the flow lost, the gas holds as heat.
        let warmed =
            temperature[i] + 0.5 * (velocity[i] * velocity[i] - speed * speed) * inverse_cv;
        // rho cv dT/dt = 4 h_w (T_wall - T) / D
        let inverse_rho = cv * inverse_capacity;
        let rate = c.heat * inverse_diameter[i] * inverse_capacity;
        let gained = (c.wall_temperature - warmed) * one_minus_exp::<EXACT>(rate);
        energy[i] += mass[i] * cv * gained;
        let held = warmed + gained;
        let rt = r * held;
        temperature[i] = held;
        velocity[i] = speed;
        pressure[i] = rho * rt;
        ratio[i] = (energy[i] * inverse_area[i] * inverse_rho - 0.5 * speed * speed) / rt;
    }
}
