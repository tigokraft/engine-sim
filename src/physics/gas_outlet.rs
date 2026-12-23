//! Turns a signal known over the solver's uneven substeps into samples at a
//! fixed rate, without aliasing.
//!
//! Like [`gas_duct`](super::gas_duct), **not yet wired into the engine**.
//!
//! A network runs fastest at its own CFL step, which lands on no sample
//! boundary and changes with the gas. What it reports for a substep, a flux
//! through the tailpipe say, is the average over it, so the running sum of
//! `value * h` is the integral of the signal, exact at every substep end.
//!
//! 1. That integral is interpolated by the quintic through the six nearest
//!    substep ends and differenced on a grid [`OVERSAMPLE`] times finer than
//!    the output. Nothing is lost or gained: the output integrates to what
//!    went in.
//! 2. The fine grid is low-passed (a Kaiser windowed sinc, flat to 0.375 of
//!    the output rate and 100 dB down from half of it) and decimated.

/// Fine samples per output sample.
const OVERSAMPLE: usize = 8;
/// Length of the low-pass filter in fine samples: enough for a transition from
/// 0.375 to 0.5 of the output rate at 100 dB.
const TAPS: usize = 411;
/// Kaiser shape parameter for 100 dB.
const KAISER_BETA: f64 = 10.06;
/// Substep ends the integral is interpolated through.
const KNOTS: usize = 6;
/// Spacing of the knots before the first substep, in fine samples.
const LEAD: f64 = 4.0;

/// A resampler for one signal. Nothing is allocated after [`new`](Self::new).
#[derive(Debug, Clone)]
pub struct OutletResampler {
    /// Fine grid spacing [s].
    spacing: f64,
    taps: Vec<f64>,
    /// The last `TAPS` fine samples, written twice over so that any run of them
    /// is contiguous.
    ring: Vec<f64>,
    written: usize,
    /// Times of the last substep ends, and the integral there, both relative to
    /// an origin that moves along so that neither grows.
    time: [f64; KNOTS],
    integral: [f64; KNOTS],
    /// Where the next fine sample falls, and the integral at the last one.
    next: f64,
    sampled: f64,
}

impl OutletResampler {
    pub fn new(sample_rate: f64) -> Self {
        assert!(sample_rate > 0.0, "sample rate must be positive");
        let spacing = 1.0 / (sample_rate * OVERSAMPLE as f64);
        let time: [f64; KNOTS] =
            std::array::from_fn(|i| (i as f64 - (KNOTS - 1) as f64) * LEAD * spacing);
        Self {
            spacing,
            taps: low_pass(),
            ring: vec![0.0; 2 * TAPS],
            written: 0,
            time,
            integral: [0.0; KNOTS],
            next: time[KNOTS / 2 - 1] + spacing,
            sampled: 0.0,
        }
    }

    /// How far the output lags: sample `k`, counting from zero, is the signal
    /// at `k / sample_rate - delay()` seconds after the first substep began
    /// [s].
    pub fn delay(&self) -> f64 {
        let lead = (KNOTS / 2) as f64 * LEAD;
        let filter = (TAPS - 1) as f64 / 2.0 + 0.5;
        (lead + filter - OVERSAMPLE as f64) * self.spacing
    }

    /// Takes a substep of `h` seconds over which the signal averaged `value`,
    /// and hands every output sample that completes to `out`.
    pub fn push(&mut self, h: f64, value: f64, mut out: impl FnMut(f64)) {
        if h <= 0.0 {
            return;
        }
        let end = self.time[KNOTS - 1] + h;
        let total = self.integral[KNOTS - 1] + value * h;
        self.time.rotate_left(1);
        self.integral.rotate_left(1);
        self.time[KNOTS - 1] = end;
        self.integral[KNOTS - 1] = total;

        // The middle interval has as many knots ahead of it as behind.
        while self.next <= self.time[KNOTS / 2] {
            let here = self.interpolate(self.next);
            let fine = (here - self.sampled) / self.spacing;
            self.sampled = here;
            let at = self.written % TAPS;
            self.ring[at] = fine;
            self.ring[at + TAPS] = fine;
            self.written += 1;
            if self.written.is_multiple_of(OVERSAMPLE) {
                // Oldest first; the filter is symmetric.
                let window = &self.ring[at + 1..at + 1 + TAPS];
                out(window.iter().zip(&self.taps).map(|(x, t)| x * t).sum());
            }
            self.next += self.spacing;
        }

        let (moved, spent) = (self.time[0], self.integral[0]);
        for (time, integral) in self.time.iter_mut().zip(&mut self.integral) {
            *time -= moved;
            *integral -= spent;
        }
        self.next -= moved;
        self.sampled -= spent;
    }

    /// The polynomial through the knots, by Neville's scheme.
    fn interpolate(&self, at: f64) -> f64 {
        let mut value = self.integral;
        for order in 1..KNOTS {
            for i in 0..KNOTS - order {
                let (a, b) = (self.time[i], self.time[i + order]);
                value[i] = ((b - at) * value[i] + (at - a) * value[i + 1]) / (b - a);
            }
        }
        value[0]
    }
}

/// Modified Bessel function of the first kind, order zero.
fn bessel_i0(x: f64) -> f64 {
    let (mut term, mut sum) = (1.0, 1.0);
    for k in 1..40 {
        term *= (0.5 * x / f64::from(k)).powi(2);
        sum += term;
    }
    sum
}

/// The decimation filter, with unit gain at rest.
fn low_pass() -> Vec<f64> {
    // Halfway through the transition, as a fraction of the fine rate.
    let cutoff = 0.4375 / OVERSAMPLE as f64;
    let middle = (TAPS - 1) as f64 / 2.0;
    let mut taps: Vec<f64> = (0..TAPS)
        .map(|i| {
            let x = i as f64 - middle;
            let phase = std::f64::consts::TAU * cutoff * x;
            let sinc = if x == 0.0 { 1.0 } else { phase.sin() / phase };
            let window = bessel_i0(KAISER_BETA * (1.0 - (x / middle).powi(2)).max(0.0).sqrt());
            sinc * window
        })
        .collect();
    let sum: f64 = taps.iter().sum();
    for tap in &mut taps {
        *tap /= sum;
    }
    taps
}

#[cfg(test)]
mod tests;
