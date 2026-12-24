//! The loops of a packing round a duct (see
//! [`gas_elements`](crate::physics::gas_elements)), here so that they run on
//! the duct's vector instructions.
//!
//! A row is one ring of the packing along the duct, a value to each core cell.
//! What a face passes leaves one side and reaches the other as the same number,
//! so mass, energy and burnt mass are kept exactly.

use super::isa::{cell_loop, Isa};
use super::{Gas, GasDuct};

/// The gas in one row of rings.
pub(crate) struct Row<'a> {
    /// [kg, J, kg].
    pub mass: &'a mut [f64],
    pub energy: &'a mut [f64],
    pub burned: &'a mut [f64],
    /// At the start of the substep [Pa].
    pub pressure: &'a [f64],
    /// Specific enthalpy [J/kg] and burnt fraction of the local mean state.
    pub enthalpy: &'a [f64],
    pub fraction: &'a [f64],
    /// One over the gas volume [1/m^3].
    pub inverse_volume: &'a [f64],
}

/// What the holes of a core need besides the two gases.
#[derive(Clone, Copy)]
pub(crate) struct Holes {
    /// Resistance of the sheet and of the wool against it [Pa s/m], the jets'
    /// coefficient, and the effective length of the gas moving [m].
    pub resistance: f64,
    pub jet: f64,
    pub length: f64,
}

/// The velocity after `h` seconds of `inertia dv/dt = drive - damping v`,
/// staggered half a step from the pressures, the resistance taken at the middle
/// of the step: second order in `h`.
#[inline(always)]
fn accelerate(v: f64, drive: f64, damping: f64, inertia: f64, h: f64) -> f64 {
    let half = 0.5 * h * damping;
    (v * (inertia - half) + h * drive) / (inertia + half)
}

/// Never more than a quarter of what the side it leaves holds.
#[inline(always)]
fn bounded(mass: f64, held: f64) -> f64 {
    let limit = 0.25 * held;
    let mass = if mass > limit { limit } else { mass };
    if mass < -limit {
        -limit
    } else {
        mass
    }
}

/// The temperature of each ring after a substep, and what the next one takes
/// from it. One array each, a value to a ring.
pub(crate) struct Thermal<'a> {
    /// [kg, J, kg].
    pub mass: &'a [f64],
    pub energy: &'a [f64],
    pub burned: &'a [f64],
    pub inverse_volume: &'a [f64],
    /// [J/K] of fibre, and the temperature it started at [K].
    pub fibre: &'a [f64],
    pub start: &'a [f64],
    /// Comes in as the last substep's and leaves solved [K].
    pub temperature: &'a mut [f64],
    /// Pressure per unit of mass [Pa/kg], specific enthalpy [J/kg] and burnt
    /// fraction.
    pub stiffness: &'a mut [f64],
    pub enthalpy: &'a mut [f64],
    pub fraction: &'a mut [f64],
}

impl GasDuct {
    /// One Newton step of each ring's temperature towards the energy it holds;
    /// a substep moves it far too little to need a second. `gamma` is for that
    /// step's slope only.
    pub(crate) fn porous_thermal(&self, gamma: f64, rings: Thermal<'_>) {
        self.isa.warmth(&self.gas, 1.0 / (gamma - 1.0), rings);
    }

    /// The flow through the perforated wall over `h` seconds, between this duct
    /// and the innermost row. `area` is each hole face's [m^2]; what the duct
    /// gains is left in `gain`, for [`add_to_cells`](Self::add_to_cells).
    pub(crate) fn porous_holes(
        &self,
        h: f64,
        holes: Holes,
        area: &[f64],
        velocity: &mut [f64],
        ring: Row<'_>,
        gain: &mut [Vec<f64>; 4],
    ) {
        let n = self.cells();
        let [rho, u, p, y] = &self.centre.0;
        let [mass, momentum, energy, burned] = gain;
        self.isa.through_holes(
            h,
            holes,
            self.dx,
            &self.cell_area[..n],
            [&rho[1..=n], &u[1..=n], &p[1..=n], &y[1..=n]],
            &self.centre_factors.energy[1..=n],
            area,
            velocity,
            ring,
            [mass, momentum, energy, burned],
        );
    }

    /// The flow from a row of rings out to the next, through faces of `area`
    /// [m^2]. `inertia` is one over twice the porosity and `damping` is the
    /// wool's resistivity [Pa s/m^2].
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn porous_radial(
        &self,
        h: f64,
        dr: f64,
        damping: f64,
        porosity: f64,
        area: &[f64],
        velocity: &mut [f64],
        inner: Row<'_>,
        outer: Row<'_>,
    ) {
        self.isa.across(
            h,
            1.0 / dr,
            damping,
            0.5 / porosity,
            area,
            velocity,
            inner,
            outer,
        );
    }

    /// The flow along a row of rings, through the faces between neighbours.
    /// `flux` is scratch.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn porous_axial(
        &self,
        h: f64,
        damping: f64,
        porosity: f64,
        area: &[f64],
        velocity: &mut [f64],
        row: Row<'_>,
        flux: &mut [Vec<f64>; 3],
    ) {
        let [mass, energy, burned] = flux;
        self.isa.along(
            h,
            1.0 / self.dx,
            damping,
            0.5 / porosity,
            area,
            velocity,
            row,
            [mass, energy, burned],
        );
    }
}

cell_loop! {
    fn warmth(gas: &Gas, per_gamma: f64, rings: Thermal<'_>) {
        let n = rings.mass.len();
        let Thermal {
            mass, energy, burned, inverse_volume, fibre, start,
            temperature, stiffness, enthalpy, fraction,
        } = rings;
        let (energy, burned) = (&energy[..n], &burned[..n]);
        let (inverse_volume, fibre, start) = (&inverse_volume[..n], &fibre[..n], &start[..n]);
        let (temperature, stiffness) = (&mut temperature[..n], &mut stiffness[..n]);
        let (enthalpy, fraction) = (&mut enthalpy[..n], &mut fraction[..n]);
        for i in 0..n {
            let y = burned[i] / mass[i];
            let y = if y > 1.0 { 1.0 } else { y };
            let y = if y < 0.0 { 0.0 } else { y };
            let t = temperature[i];
            let (r, cp, h) = gas.properties(t, y);
            let held = mass[i] * (h - r * t) + fibre[i] * (t - start[i]);
            let capacity = mass[i] * r * per_gamma + fibre[i];
            let change = (energy[i] - held) / capacity;
            temperature[i] = t + change;
            stiffness[i] = r * (t + change) * inverse_volume[i];
            enthalpy[i] = h + cp * change;
            fraction[i] = y;
        }
    }
}

cell_loop! {
    fn through_holes(
        h: f64,
        holes: Holes,
        dx: f64,
        cell_area: &[f64],
        core: [&[f64]; 4],
        core_energy: &[f64],
        area: &[f64],
        velocity: &mut [f64],
        ring: Row<'_>,
        gain: [&mut [f64]; 4],
    ) {
        let n = cell_area.len();
        let [rho, u, p, y] = core;
        let (rho, u, p, y) = (&rho[..n], &u[..n], &p[..n], &y[..n]);
        let (core_energy, area, velocity) = (&core_energy[..n], &area[..n], &mut velocity[..n]);
        let Row { mass, energy, burned, pressure, enthalpy, fraction, inverse_volume } = ring;
        let (mass, energy, burned) = (&mut mass[..n], &mut energy[..n], &mut burned[..n]);
        let (pressure, enthalpy) = (&pressure[..n], &enthalpy[..n]);
        let (fraction, inverse_volume) = (&fraction[..n], &inverse_volume[..n]);
        let [to_mass, to_momentum, to_energy, to_burned] = gain;
        let (to_mass, to_momentum) = (&mut to_mass[..n], &mut to_momentum[..n]);
        let (to_energy, to_burned) = (&mut to_energy[..n], &mut to_burned[..n]);
        for i in 0..n {
            let density = mass[i] * inverse_volume[i];
            let damping = holes.resistance + holes.jet * density * velocity[i].abs();
            let v = accelerate(
                velocity[i],
                p[i] - pressure[i],
                damping,
                density * holes.length,
                h,
            );
            velocity[i] = v;

            let outward = v > 0.0;
            let upstream = if outward { rho[i] } else { density };
            let held = if outward { rho[i] * cell_area[i] * dx } else { mass[i] };
            let crossing = bounded(upstream * v * area[i] * h, held);
            // What enters the core has no motion along it.
            let core_total = (core_energy[i] + 1.0) * p[i] / rho[i] + 0.5 * u[i] * u[i];
            let carried = if outward { core_total } else { enthalpy[i] };
            let burnt = if outward { y[i] } else { fraction[i] };
            let momentum = if outward { u[i] } else { 0.0 };
            mass[i] += crossing;
            energy[i] += crossing * carried;
            burned[i] += crossing * burnt;
            to_mass[i] = -crossing;
            to_momentum[i] = -crossing * momentum;
            to_energy[i] = -crossing * carried;
            to_burned[i] = -crossing * burnt;
        }
    }
}

cell_loop! {
    fn across(
        h: f64,
        inverse_dr: f64,
        damping: f64,
        half_inertia: f64,
        area: &[f64],
        velocity: &mut [f64],
        inner: Row<'_>,
        outer: Row<'_>,
    ) {
        let n = velocity.len();
        let area = &area[..n];
        let (ma, ea, ya) = (&mut inner.mass[..n], &mut inner.energy[..n], &mut inner.burned[..n]);
        let (mb, eb, yb) = (&mut outer.mass[..n], &mut outer.energy[..n], &mut outer.burned[..n]);
        let (pa, pb) = (&inner.pressure[..n], &outer.pressure[..n]);
        let (ha, hb) = (&inner.enthalpy[..n], &outer.enthalpy[..n]);
        let (fa, fb) = (&inner.fraction[..n], &outer.fraction[..n]);
        let (va, vb) = (&inner.inverse_volume[..n], &outer.inverse_volume[..n]);
        for i in 0..n {
            let (from, to) = (ma[i] * va[i], mb[i] * vb[i]);
            let v = accelerate(
                velocity[i],
                (pa[i] - pb[i]) * inverse_dr,
                damping,
                (from + to) * half_inertia,
                h,
            );
            velocity[i] = v;
            let outward = v > 0.0;
            let density = if outward { from } else { to };
            let held = if outward { ma[i] } else { mb[i] };
            let crossing = bounded(density * v * area[i] * h, held);
            let carried = crossing * if outward { ha[i] } else { hb[i] };
            let burnt = crossing * if outward { fa[i] } else { fb[i] };
            ma[i] -= crossing;
            mb[i] += crossing;
            ea[i] -= carried;
            eb[i] += carried;
            ya[i] -= burnt;
            yb[i] += burnt;
        }
    }
}

cell_loop! {
    fn along(
        h: f64,
        inverse_dx: f64,
        damping: f64,
        half_inertia: f64,
        area: &[f64],
        velocity: &mut [f64],
        row: Row<'_>,
        flux: [&mut [f64]; 3],
    ) {
        // The shell's ends are closed.
        let faces = row.mass.len() - 1;
        let n = faces + 1;
        let (area, velocity) = (&area[..faces], &mut velocity[..faces]);
        let Row { mass, energy, burned, pressure, enthalpy, fraction, inverse_volume } = row;
        let (mass, energy, burned) = (&mut mass[..n], &mut energy[..n], &mut burned[..n]);
        let (pressure, enthalpy) = (&pressure[..n], &enthalpy[..n]);
        let (fraction, inverse_volume) = (&fraction[..n], &inverse_volume[..n]);
        let [fm, fe, fy] = flux;
        let (fm, fe, fy) = (&mut fm[..faces], &mut fe[..faces], &mut fy[..faces]);
        for i in 0..faces {
            let (from, to) = (mass[i] * inverse_volume[i], mass[i + 1] * inverse_volume[i + 1]);
            let v = accelerate(
                velocity[i],
                (pressure[i] - pressure[i + 1]) * inverse_dx,
                damping,
                (from + to) * half_inertia,
                h,
            );
            velocity[i] = v;
            let onward = v > 0.0;
            let density = if onward { from } else { to };
            let held = if onward { mass[i] } else { mass[i + 1] };
            let crossing = bounded(density * v * area[i] * h, held);
            fm[i] = crossing;
            fe[i] = crossing * if onward { enthalpy[i] } else { enthalpy[i + 1] };
            fy[i] = crossing * if onward { fraction[i] } else { fraction[i + 1] };
        }
        for (held, flux) in [(mass, &*fm), (energy, &*fe), (burned, &*fy)] {
            for i in 0..faces {
                held[i] -= flux[i];
            }
            for (held, flux) in held[1..].iter_mut().zip(flux) {
                *held += flux;
            }
        }
    }
}
