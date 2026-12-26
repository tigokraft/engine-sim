//! Cycle-to-cycle combustion variation.
//!
//! No two firings are alike. Where the spark finds the flame kernel, how much
//! burned gas is mixed into the charge and how the turbulence happens to lie
//! move the burn earlier or later and leave more or less of the charge behind,
//! and the work of that cycle moves with it. J. B. Heywood, *Internal
//! Combustion Engine Fundamentals* (1988), section 9.4, gives the measure, the
//! coefficient of variation of IMEP, and the way it behaves: a per cent or two
//! at good load, several times that at idle, and far more when residual gas is
//! high, up to partial burns and misfires.
//!
//! One cylinder is solved and the rest replay it, so the variation is drawn per
//! cylinder and per cycle and applied to what that cylinder delivers: its share
//! of the torque and the pressure it blows down with.
//!
//! The engine that solves every cylinder itself takes only the burn's phasing
//! and duration from here and lets the work follow: a work of its own would
//! need heat the fuel does not hold.

use crate::physics::control::MAX_CYLINDERS;
use std::f64::consts::PI;

/// Standard deviation of the half-burned crank angle on a good charge at good
/// load [rad]. Heywood, section 9.4, has it near 1.5 to 2 crank degrees; the
/// low end, at which the peak pressure rate spreads by under a tenth.
pub const PHASING_SD: f64 = 1.5 * PI / 180.0;

/// Standard deviation of the burn's duration there, as a share of it [-]. An
/// estimate.
pub const DURATION_SD: f64 = 0.03;

/// Widest spread of the half-burned angle, however ragged the charge [rad]. An
/// estimate.
pub const PHASING_SD_CEILING: f64 = 6.0 * PI / 180.0;

/// Widest spread of the duration [-]. An estimate.
pub const DURATION_SD_CEILING: f64 = 0.15;

/// Correlation of a late or slow burn with less work [-]. An estimate.
pub const PHASING_WORK_CORRELATION: f64 = 0.7;

/// Standard deviation of the gross IMEP from cycle to cycle, the same at every
/// load [Pa].
///
/// The mean of COV times IMEP over the 15 points of table 4.2 of a University
/// of Wisconsin thesis,
/// <https://minds.wisc.edu/bitstreams/54a0f762-3298-482d-ad9b-9de0e7105dde/download>:
/// gross IMEP of 1.4 to 2.7 bar, 21 to 45 per cent residual, one engine of
/// 511 cc. The data show no trend with residual. Everything outside that,
/// every other engine and load, is extrapolation, [`COV_FLOOR`] included.
pub const IMEP_SD: f64 = 5.4e3;

/// Least coefficient of variation of gross IMEP, on a good charge at good
/// load [-].
pub const COV_FLOOR: f64 = 0.012;

/// Most scatter a firing engine shows, partial burns included [-].
pub const COV_CEILING: f64 = 0.30;

/// Coefficient of variation of gross IMEP, the work of compression and
/// expansion alone, at that gross IMEP [-].
///
/// [`IMEP_SD`] over it, between [`COV_FLOOR`] and [`COV_CEILING`]. A cycle with
/// no gross work, or less than none, has no mean to take a share of: it gets the
/// ceiling, which the ratio has reached on the way there.
pub fn imep_cov(gross_imep: f64) -> f64 {
    if gross_imep > 0.0 {
        (IMEP_SD / gross_imep).clamp(COV_FLOOR, COV_CEILING)
    } else {
        COV_CEILING
    }
}

/// The draws in force, one per cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CombustionScatter {
    state: [u64; MAX_CYLINDERS],
    /// This cycle's work over the mean cycle's, less one, per cylinder [-].
    deviation: [f64; MAX_CYLINDERS],
    /// Stream for the phasing, apart from the work's.
    burn_state: [u64; MAX_CYLINDERS],
    /// How much later than the mean this cycle burns [rad of crank].
    shift: [f64; MAX_CYLINDERS],
    /// This cycle's burn duration over the mean one's, less one [-].
    stretch: [f64; MAX_CYLINDERS],
    /// What that does to the pressure at exhaust valve opening [Pa].
    evo_rise: [f64; MAX_CYLINDERS],
    /// Every cycle the mean one, for a test that must tell a controller's own
    /// swing from the engine's.
    #[cfg(test)]
    pub(crate) off: bool,
}

impl Default for CombustionScatter {
    fn default() -> Self {
        // Any distinct non-zero seeds will do; fixed ones make runs repeat.
        let mut state = [0; MAX_CYLINDERS];
        for (i, s) in state.iter_mut().enumerate() {
            *s = (i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        }
        Self {
            state,
            deviation: [0.0; MAX_CYLINDERS],
            burn_state: state.map(|s| !s),
            shift: [0.0; MAX_CYLINDERS],
            stretch: [0.0; MAX_CYLINDERS],
            evo_rise: [0.0; MAX_CYLINDERS],
            #[cfg(test)]
            off: false,
        }
    }
}

impl CombustionScatter {
    /// This cycle's deviation from the mean work for a cylinder [-].
    pub fn deviation(&self, cylinder: usize) -> f64 {
        self.deviation.get(cylinder).copied().unwrap_or(0.0)
    }

    /// How much later than the mean this cycle burns [rad of crank].
    pub fn burn_shift(&self, cylinder: usize) -> f64 {
        self.shift.get(cylinder).copied().unwrap_or(0.0)
    }

    /// This cycle's burn duration over the mean one's [-].
    pub fn burn_scale(&self, cylinder: usize) -> f64 {
        1.0 + self.stretch.get(cylinder).copied().unwrap_or(0.0)
    }

    /// What this cycle's phasing adds to the pressure at exhaust valve
    /// opening [Pa].
    pub fn evo_rise(&self, cylinder: usize) -> f64 {
        self.evo_rise.get(cylinder).copied().unwrap_or(0.0)
    }

    /// Records what the drawn burn does at exhaust valve opening [Pa].
    pub fn set_evo_rise(&mut self, cylinder: usize, rise: f64) {
        if let Some(slot) = self.evo_rise.get_mut(cylinder) {
            *slot = rise;
        }
    }

    /// Draws a cylinder's next cycle with coefficient of variation `cov`.
    ///
    /// A cycle can lose all of its work, which is a misfire, or gain as much
    /// again, and no more.
    pub fn draw(&mut self, cylinder: usize, cov: f64) {
        if cylinder >= MAX_CYLINDERS {
            return;
        }
        #[cfg(test)]
        let cov = if self.off { 0.0 } else { cov };
        let work = normal(&mut self.state[cylinder]);
        self.deviation[cylinder] = (cov * work).clamp(-1.0, 1.0);

        // The phasing spreads as the work does: by the same factor over its
        // good-load value.
        let growth = cov / COV_FLOOR;
        let own = (1.0 - PHASING_WORK_CORRELATION.powi(2)).sqrt();
        let mut linked =
            || own * normal(&mut self.burn_state[cylinder]) - PHASING_WORK_CORRELATION * work;
        let late = linked();
        let slow = linked();
        self.shift[cylinder] = (PHASING_SD * growth).min(PHASING_SD_CEILING) * late;
        self.stretch[cylinder] =
            ((DURATION_SD * growth).min(DURATION_SD_CEILING) * slow).clamp(-0.4, 0.6);
    }
}

/// A unit normal: the sum of twelve uniforms, which is as normal as is wanted
/// here and is bounded.
fn normal(state: &mut u64) -> f64 {
    let mut sum = -6.0;
    for _ in 0..12 {
        let mut x = *state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        *state = x;
        sum += (x >> 11) as f64 / (1u64 << 53) as f64;
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_spread_of_gross_imep_is_the_same_pressure_down_to_the_floor() {
        assert!((imep_cov(1.0e5) - 0.054).abs() < 1e-12);
        assert!((imep_cov(2.5e5) - 0.0216).abs() < 1e-12);
        assert!((imep_cov(8.0e5) - 0.012).abs() < 1e-12);
    }

    #[test]
    fn a_cycle_with_no_gross_work_varies_at_the_ceiling() {
        for imep in [0.0, -1.0e5] {
            assert_eq!(imep_cov(imep), COV_CEILING);
        }
        assert_eq!(imep_cov(1.0), COV_CEILING);
    }

    #[test]
    fn draws_repeat_and_have_the_spread_asked_for() {
        let (mut a, mut b) = (CombustionScatter::default(), CombustionScatter::default());
        let (mut sum, mut square) = (0.0, 0.0);
        for _ in 0..20_000 {
            a.draw(3, 0.1);
            b.draw(3, 0.1);
            assert_eq!(a, b);
            sum += a.deviation(3);
            square += a.deviation(3) * a.deviation(3);
        }
        assert!((sum / 20_000.0).abs() < 0.003);
        assert!(((square / 20_000.0).sqrt() - 0.1).abs() < 0.003);
    }
}
