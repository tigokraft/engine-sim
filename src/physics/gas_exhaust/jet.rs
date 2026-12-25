//! The noise of turbulent jets, which a one-dimensional flow does not make.
//!
//! **Valve.** The jet through an exhaust valve is sized as a throttling control
//! valve is, by IEC 60534-8-3 (aerodynamic noise of control valves; VDI 2713
//! treats throttling noise the same way): an acoustic power
//! `W = eta * mdot * u^2 / 2`, the efficiency `eta` set by the jet Mach number
//! both below and above the choking pressure ratio, a fraction `r_W` of it
//! going down the pipe, its third-octave spectrum peaking at a Strouhal number
//! of 0.2 on the jet's width, lower once the jet's Mach number passes root two,
//! and the Mach number held at that of a pressure ratio of 22 / alpha. The
//! width taken is the hydraulic diameter of the valve curtain, twice the lift.
//! The constants are those of a globe valve with a plug, the nearest thing the
//! standard has to a poppet. None is fitted to a recording.
//!
//! The regimes, efficiencies, peak frequencies and spectrum have been checked
//! against the open implementation of IEC 60534-8-3:2011 in the `fluids`
//! library (`control_valve_noise_g_2011`,
//! <https://github.com/CalebBell/fluids/blob/master/fluids/control_valve.py>).
//! The valve's own constants, `A_eta = -4`, `F_L`, `r_W` and `St_p`, are the
//! standard's table values as remembered and **have not been checked**: no
//! public copy of the table was found.
//!
//! **Mouth.** A free subsonic jet by Lighthill's eighth-power law,
//! `eta = 1.2e-4 M^5` of the same stream power.
//!
//! Both use the standard's spectrum: per hertz it rises as `f^0.7` below the
//! peak and falls as `f^-3.5` above it. It is made of octave bands of noise,
//! each given the power the spectrum holds there.

use crate::audio::filters::Noise;

/// Acoustic efficiency factor of the valve style, `10^A_eta` [-].
const VALVE_EFFICIENCY: f64 = 1.0e-4;
/// Pressure recovery factor `F_L` of the valve style [-].
const RECOVERY: f64 = 0.9;
/// Share of the valve's acoustic power that goes down the pipe, `r_W` [-].
pub const DOWNSTREAM_SHARE: f64 = 0.25;
/// `p1 / (alpha p2)` past which the jet's Mach number grows no more [-].
const PRESSURE_RATIO_CAP: f64 = 22.0;
/// Strouhal number of the spectrum's peak [-].
const STROUHAL: f64 = 0.2;
/// Lighthill's constant for a free jet [-].
const LIGHTHILL: f64 = 1.2e-4;

/// A jet's acoustic power [W] and the frequency its spectrum peaks at [Hz].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Jet {
    pub power: f64,
    pub peak_hz: f64,
}

/// The valve's jet from stagnation pressure `p1` to `p2` downstream [Pa], at
/// temperature `t1` [K], passing `mass_flow` [kg/s] through a gap of `lift` [m].
/// All of the acoustic power, both ways.
pub fn valve_jet(
    p1: f64,
    t1: f64,
    p2: f64,
    gamma: f64,
    gas_constant: f64,
    mass_flow: f64,
    lift: f64,
) -> Jet {
    if mass_flow <= 0.0 || lift <= 0.0 || p1 <= p2 {
        return Jet::default();
    }
    let g = gamma;
    let k = (g - 1.0) / g;
    let critical = (2.0 / (g + 1.0)).powf(g / (g - 1.0));
    let width = 2.0 * lift;
    let fl2 = RECOVERY * RECOVERY;
    // The downstream pressure at which the vena contracta turns sonic.
    let choking = p1 * (1.0 - fl2 * (1.0 - critical));
    // `peak_speed` over the jet's width, times `St_p`, is the peak frequency.
    let (efficiency, speed_squared, peak_speed) = if p2 >= choking {
        let vena = p1 - (p1 - p2) / fl2;
        let ratio = (vena / p1).powf(k);
        let squared = 2.0 / k * gas_constant * t1 * (1.0 - ratio);
        let mach = (squared / (g * gas_constant * t1 * ratio)).sqrt();
        (fl2 * mach.powi(3), squared, squared.sqrt())
    } else {
        // Choked: the stream is taken at the sonic speed, and the jet's Mach
        // number is that of its free expansion.
        let sonic = 2.0 * g * gas_constant * t1 / (g + 1.0);
        let alpha = critical * p1 / choking;
        let free = |ratio: f64| (2.0 / (g - 1.0) * (ratio.powf(k) - 1.0)).sqrt();
        let mach = free(p1 / (alpha * p2)).min(free(PRESSURE_RATIO_CAP));
        let exponent = 6.6 * fl2;
        let efficiency = if mach <= std::f64::consts::SQRT_2 {
            let share = ((p1 - p2) / (p1 * (1.0 - critical))).min(1.0);
            share * mach.powf(exponent)
        } else {
            0.5 * mach * mach * std::f64::consts::SQRT_2.powf(exponent)
        };
        let peak_speed = if mach <= std::f64::consts::SQRT_2 {
            mach * sonic.sqrt()
        } else {
            // Shock cells set the pitch.
            1.4 * sonic.sqrt() / (mach * mach - 1.0).sqrt()
        };
        (efficiency, sonic, peak_speed)
    };
    Jet {
        power: VALVE_EFFICIENCY * efficiency * 0.5 * mass_flow * speed_squared,
        peak_hz: STROUHAL * peak_speed / width,
    }
}

/// A free jet leaving a pipe of bore `diameter` [m] at `speed` [m/s] into gas
/// whose speed of sound is `ambient_speed_of_sound` [m/s].
pub fn free_jet(mass_flow: f64, speed: f64, diameter: f64, ambient_speed_of_sound: f64) -> Jet {
    let speed = speed.abs();
    let mach = speed / ambient_speed_of_sound;
    Jet {
        power: LIGHTHILL * mach.powi(5) * 0.5 * mass_flow.abs() * speed * speed,
        peak_hz: STROUHAL * speed / diameter,
    }
}

/// Octave bands the noise is made of.
const BANDS: usize = 8;
/// Centre of the lowest [Hz].
const LOWEST_BAND: f64 = 125.0;

/// The standard's third-octave shape at `x = f / f_peak`.
fn shape(x: f64) -> f64 {
    1.0 / ((1.0 + (0.5 * x).powf(2.5)) * (1.0 + (0.5 / x).powf(1.7)))
}

/// The integral of `shape(x) dx / x` over every frequency.
fn shape_integral() -> f64 {
    let step = 0.01;
    (-1_500..1_500)
        .map(|i| shape((f64::from(i) * step).exp()) * step)
        .sum()
}

/// Width of a band between its corners [octaves]. Under one, so that the
/// bands cross below their corners and their powers add to a level spectrum.
const BAND_WIDTH: f64 = 0.7;
/// Points the response of a band is summed over, in each octave.
const POINTS: usize = 64;

/// A second-order section `(1 - z^-2) / (1 + a1 z^-1 + a2 z^-2)`.
#[derive(Debug, Clone, Copy, Default)]
struct Section {
    a1: f64,
    a2: f64,
    x: [f64; 2],
    y: [f64; 2],
}

impl Section {
    fn step(&mut self, x: f64) -> f64 {
        let y = x - self.x[1] - self.a1 * self.y[0] - self.a2 * self.y[1];
        self.x = [x, self.x[0]];
        self.y = [y, self.y[0]];
        y
    }

    /// Squared magnitude of the response at `w` radians a sample.
    fn gain(&self, w: f64) -> f64 {
        let re = 1.0 + self.a1 * w.cos() + self.a2 * (2.0 * w).cos();
        let im = self.a1 * w.sin() + self.a2 * (2.0 * w).sin();
        4.0 * w.sin().powi(2) / (re * re + im * im)
    }
}

/// A fourth-order Butterworth band-pass, its skirts falling 12 dB an octave.
#[derive(Debug, Clone, Copy, Default)]
struct Band {
    sections: [Section; 2],
}

impl Band {
    /// By the bilinear transform, the corners prewarped.
    fn new(centre: f64, sample_rate: f64) -> Self {
        let half = 2f64.powf(0.5 * BAND_WIDTH);
        let warp = |f: f64| (std::f64::consts::PI * f / sample_rate).tan();
        let low = warp(centre / half);
        let high = warp((centre * half).min(0.47 * sample_rate));
        let (width, square) = (high - low, low * high);
        // One pole of the low-pass prototype, p = e^(3 pi j / 4), gives both
        // sections: s = (p B +- sqrt((p B)^2 - 4 w0^2)) / 2.
        let p = -std::f64::consts::FRAC_1_SQRT_2 * width;
        let (re, im) = (p, -p);
        let (x, y) = (re * re - im * im - 4.0 * square, 2.0 * re * im);
        let length = x.hypot(y);
        let root = (
            (0.5 * (length + x)).sqrt(),
            (0.5 * (length - x)).sqrt().copysign(y),
        );
        let mut band = Self::default();
        for (section, sign) in band.sections.iter_mut().zip([1.0, -1.0]) {
            let s = (0.5 * (re + sign * root.0), 0.5 * (im + sign * root.1));
            // z = (1 + s) / (1 - s), and its conjugate.
            let below = (1.0 - s.0).powi(2) + s.1 * s.1;
            let z = ((1.0 - s.0 * s.0 - s.1 * s.1) / below, 2.0 * s.1 / below);
            section.a1 = -2.0 * z.0;
            section.a2 = z.0 * z.0 + z.1 * z.1;
        }
        band
    }

    fn step(&mut self, x: f64) -> f64 {
        let y = self.sections[0].step(x);
        self.sections[1].step(y)
    }

    /// Power passed from white noise of unit variance between `from` and `to`
    /// [Hz].
    fn power(&self, from: f64, to: f64, sample_rate: f64) -> f64 {
        let ratio = (to / from).powf(1.0 / POINTS as f64);
        let mut f = from;
        let mut sum = 0.0;
        for _ in 0..POINTS {
            let w = std::f64::consts::TAU * f * ratio.sqrt() / sample_rate;
            sum += self.sections[0].gain(w) * self.sections[1].gain(w) * f * (ratio - 1.0);
            f *= ratio;
        }
        sum / (0.5 * sample_rate)
    }
}

/// Inverts the leading `n` rows and columns, by Gauss and Jordan; the rest
/// comes out as zeros. The matrix is near enough its diagonal to need no
/// pivoting.
fn inverse(mut m: [[f64; BANDS]; BANDS], n: usize) -> [[f64; BANDS]; BANDS] {
    let mut inverse = [[0.0; BANDS]; BANDS];
    for (i, row) in inverse.iter_mut().enumerate().take(n) {
        row[i] = 1.0;
    }
    for column in 0..n {
        let scale = 1.0 / m[column][column];
        m[column].iter_mut().for_each(|v| *v *= scale);
        inverse[column].iter_mut().for_each(|v| *v *= scale);
        for row in (0..n).filter(|&row| row != column) {
            let factor = m[row][column];
            for k in 0..BANDS {
                m[row][k] -= factor * m[column][k];
                inverse[row][k] -= factor * inverse[column][k];
            }
        }
    }
    inverse
}

/// A seeded random stream of a given power in each octave, such as a jet's.
///
/// Octave band-passes on white noise, neighbouring bands on streams of their
/// own so that their powers add. Each band also puts power into the octaves
/// next to its own, so the bands' gains are solved from the share of each in
/// each octave, and held at nothing where an octave is already full.
#[derive(Debug, Clone)]
pub struct JetNoise {
    /// For the even bands and for the odd ones.
    noise: [Noise; 2],
    bands: [Band; BANDS],
    centres: [f64; BANDS],
    /// Bands low enough for the sample rate.
    active: usize,
    /// The square of each band's gain per unit of each octave's mean square.
    solve: [[f64; BANDS]; BANDS],
    /// What an octave's share of the power is per unit of `shape`.
    share: f64,
}

impl JetNoise {
    pub fn new(sample_rate: f64, seed: u32) -> Self {
        let mut bands = [Band::default(); BANDS];
        let mut centres = [0.0; BANDS];
        let mut active = 0;
        for (i, (band, centre)) in bands.iter_mut().zip(&mut centres).enumerate() {
            *centre = LOWEST_BAND * f64::from(1u32 << i);
            if *centre <= 0.4 * sample_rate {
                *band = Band::new(*centre, sample_rate);
                active = i + 1;
            }
        }
        let nyquist = 0.5 * sample_rate;
        // The share of each band's power that falls in each octave.
        let mut shares = [[0.0; BANDS]; BANDS];
        let mut total = [0.0; BANDS];
        let edge = std::f64::consts::SQRT_2;
        for (j, band) in bands.iter().enumerate().take(active) {
            total[j] = band.power(1.0, LOWEST_BAND / edge, sample_rate);
            for (i, &centre) in centres.iter().enumerate().take(active) {
                let to = (centre * edge).min(nyquist);
                shares[i][j] = band.power(centre / edge, to, sample_rate);
                total[j] += shares[i][j];
            }
            let top = centres[active - 1] * edge;
            if top < nyquist {
                total[j] += band.power(top, nyquist, sample_rate);
            }
            for row in &mut shares {
                row[j] /= total[j];
            }
        }
        let mut solve = inverse(shares, active);
        for (row, total) in solve.iter_mut().zip(total).take(active) {
            row.iter_mut().for_each(|v| *v /= total);
        }
        Self {
            noise: [Noise::new(seed), Noise::new(seed ^ 0x5851_F42D)],
            bands,
            centres,
            active,
            solve,
            share: std::f64::consts::LN_2 / shape_integral(),
        }
    }

    /// The next sample of a signal whose whole spectrum would have the mean
    /// square `mean_square`, peaking at `peak_hz`. What the bands hold of it
    /// comes out.
    pub fn next(&mut self, mean_square: f64, peak_hz: f64) -> f64 {
        let share = self.share;
        self.next_by_band(|centre| {
            if mean_square > 0.0 && peak_hz > 0.0 {
                mean_square * share * shape(centre / peak_hz)
            } else {
                0.0
            }
        })
    }

    /// The next sample of a signal whose octave band about `centre` [Hz] has
    /// the mean square `power(centre)`.
    pub fn next_by_band(&mut self, power: impl Fn(f64) -> f64) -> f64 {
        let white = self.noise.each_mut().map(|n| f64::from(n.next_gaussian()));
        let mut wanted = [0.0; BANDS];
        for (w, &centre) in wanted.iter_mut().zip(&self.centres).take(self.active) {
            *w = power(centre);
        }
        let mut out = 0.0;
        for (i, (band, row)) in self.bands.iter_mut().zip(&self.solve).enumerate() {
            let y = band.step(white[i % 2]);
            let square: f64 = row.iter().zip(&wanted).map(|(a, p)| a * p).sum();
            out += y * square.max(0.0).sqrt();
        }
        out
    }
}
