//! The noise of flow separating inside a pipe, as at the sharp end of a tube
//! that opens out of a muffler's chamber.
//!
//! P. A. Nelson and C. L. Morfey (*Aerodynamic sound production in low speed
//! flow ducts*, J. Sound Vib. 79, 1981) take the source to be a dipole: the
//! force between the turbulence and the pipe, fluctuating in proportion to a
//! steady force of the flow, the proportion `K(St)` a function of the Strouhal
//! number. The form used is M. Karekull's, *Prediction model of flow noise
//! generation in ducts* (licentiate thesis, KTH, 2015,
//! <http://urn.kb.se/resolve?urn=urn:nbn:se:kth:diva-166201>), Eqs. 5, 18, 19,
//! 29 and 30, which collapses published measurements of orifices and ends of
//! ducts with a standard deviation of 3 to 4.5 dB:
//!
//! ```text
//! sigma = 1 / (1 + sqrt(C_L))                  openness from the loss coefficient
//! F     = rho A U^2 / sigma                    momentum flux force
//! St    = f sigma d / U,  d = sqrt(4 A sigma / pi)
//! 10 lg K^2 = -60 - 28 lg max(St, 1)           in each third octave
//! W     = K^2 F^2 / (2 A rho c)                sound power downstream
//! ```
//!
//! A force `F'` on the gas of a pipe sends `F' / (2 A)` each way, so the power
//! `W` downstream takes a fluctuating force of mean square `2 K^2 F^2`. It is
//! put into the duct's momentum with the flow as it stands each sample, so it
//! comes and goes with the pulses, and whatever the pipes and the mouth do to
//! sound they do to it.
//!
//! `C_L` is that of a sharp-edged entry from a large space, 0.5 (Borda;
//! Idelchik, *Handbook of Hydraulic Resistance*). That is less than the
//! smallest loss of the orifices the collapse was made from, 1.4, so applying
//! it here extrapolates. Flow leaving a tube makes a free jet instead, which
//! has no force on a pipe and is not this source.
//!
//! A bend sounds as the same source at the middle of its arc, with `C_L` the
//! bend's own loss coefficient, following the flow whichever way it runs. A
//! smooth bend's 0.1 to 0.3 is further still below the collapse's 1.4, so this
//! extrapolates more. Note what the formula does there: as `C_L` goes to zero
//! `sigma` goes to one and the force to `rho A U^2`, not to nothing, so the
//! level of a gentle bend is set by the flow far more than by the bend.

use crate::physics::gas_duct::{End, GasDuct};
use crate::physics::gas_exhaust::jet::JetNoise;

/// Loss coefficient of a sharp-edged entry, on the pipe's dynamic head [-].
pub const ENTRY_LOSS: f64 = 0.5;

/// Third octaves in an octave.
const THIRDS: f64 = 3.0;

/// Open share of the pipe at the vena contracta of a constriction of loss
/// coefficient `loss` [-].
pub fn openness(loss: f64) -> f64 {
    1.0 / (1.0 + loss.sqrt())
}

/// `K^2` of a third octave at a Strouhal number [-].
pub fn source_strength(strouhal: f64) -> f64 {
    1e-6 * strouhal.max(1.0).powf(-2.8)
}

/// Mean square of the fluctuating force in the octave about `frequency` [Hz],
/// with gas of `density` [kg/m^3] at `speed` [m/s] entering a pipe of `area`
/// [m^2] [N^2].
pub fn force_mean_square(frequency: f64, density: f64, speed: f64, area: f64) -> f64 {
    loss_force_mean_square(ENTRY_LOSS, frequency, density, speed, area)
}

/// [`force_mean_square`] for a constriction of loss coefficient `loss` on the
/// pipe's dynamic head [N^2].
pub fn loss_force_mean_square(
    loss: f64,
    frequency: f64,
    density: f64,
    speed: f64,
    area: f64,
) -> f64 {
    if speed <= 0.0 {
        return 0.0;
    }
    let sigma = openness(loss);
    let force = density * area * speed * speed / sigma;
    let width = (4.0 * area * sigma / std::f64::consts::PI).sqrt();
    let strouhal = frequency * sigma * width / speed;
    THIRDS * 2.0 * source_strength(strouhal) * force * force
}

/// One such entry or bend: a seeded random force on one cell of a duct.
#[derive(Debug, Clone)]
pub(crate) struct Separation {
    duct: usize,
    cell: usize,
    /// Which way along the duct flow entering it goes.
    inward: f64,
    /// Flow the other way sounds too, as through a bend.
    either_way: bool,
    /// Loss coefficient [-].
    loss: f64,
    noise: JetNoise,
    period: f64,
    /// The last two samples of the force [N] and when the later falls [s].
    force: [f64; 2],
    at: f64,
}

impl Separation {
    /// Flow entering `duct` at `end`. The vena contracta it pushes at is about
    /// half a bore in.
    pub(crate) fn entry(id: usize, duct: &GasDuct, end: End, sample_rate: f64, seed: u32) -> Self {
        let last = duct.cells() - 1;
        let bore = (4.0 * duct.cell_area(0) / std::f64::consts::PI).sqrt();
        let inset = ((0.5 * bore / duct.dx()) as usize).min(last);
        let (cell, inward) = match end {
            End::Left => (inset, 1.0),
            End::Right => (last - inset, -1.0),
        };
        Self::at_cell(id, cell, inward, sample_rate, seed)
    }

    pub(crate) fn at_cell(
        duct: usize,
        cell: usize,
        inward: f64,
        sample_rate: f64,
        seed: u32,
    ) -> Self {
        Self {
            duct,
            cell,
            inward,
            either_way: false,
            loss: ENTRY_LOSS,
            noise: JetNoise::new(sample_rate, seed),
            period: 1.0 / sample_rate,
            force: [0.0; 2],
            at: 0.0,
        }
    }

    /// A bend of loss coefficient `loss` whose middle is in `cell`.
    pub(crate) fn bend(duct: usize, cell: usize, loss: f64, sample_rate: f64, seed: u32) -> Self {
        Self {
            either_way: true,
            loss,
            ..Self::at_cell(duct, cell, 1.0, sample_rate, seed)
        }
    }

    pub(crate) fn duct(&self) -> usize {
        self.duct
    }

    /// Pushes on the gas for the substep of `h` seconds ending at `time`, and
    /// returns the force [N].
    pub(crate) fn apply(&mut self, duct: &mut GasDuct, time: f64, h: f64) -> f64 {
        while time >= self.at {
            let w = duct.cell(self.cell);
            let area = duct.cell_area(self.cell);
            let speed = if self.either_way {
                w.velocity.abs()
            } else {
                self.inward * w.velocity
            };
            let loss = self.loss;
            let next = self
                .noise
                .next_by_band(|f| loss_force_mean_square(loss, f, w.density, speed, area));
            self.force = [self.force[1], next];
            self.at += self.period;
        }
        let ahead = ((self.at - time) / self.period).clamp(0.0, 1.0);
        let force = self.force[1] + (self.force[0] - self.force[1]) * ahead;
        // The pipe's wall is at rest and does no work, so no energy goes in.
        duct.add_to_cell(self.cell, [0.0, force * h, 0.0, 0.0]);
        force
    }
}
