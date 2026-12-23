//! What a room returns: the early reflections from its image sources, then the
//! reverberant tail.
//!
//! Each source is split once into octave bands, and everything downstream of the
//! split is a plain delay and a gain per band. An early reflection is one image
//! source (Allen and Berkley, 1979): it arrives after `r / c`, at `1 / r` times
//! the pressure reflection coefficient `sqrt(1 - alpha)` of every wall it met.
//!
//! Past [`MIX_FREE_PATHS`] mean free paths the images are too many and too dense
//! to be worth listing, and a feedback delay network (Jot and Chaigne, 1991)
//! takes over. Each band decays at exactly the rate Eyring gives it, and starts
//! with what diffuse-field theory says is still to come: the mean square
//! reflected pressure of a source of 1 Pa at 1 m is `16 pi / A`, of which
//! `exp(-c A t / 4V)` arrives after time `t`.
//!
//! The geometry is solved once, for a car and listener that stand still.

use std::f32::consts::{FRAC_1_SQRT_2, PI};

use crate::audio::filters::{flush, Biquad, BiquadCoeffs};
use crate::audio::propagation::{
    directivity_cutoff, distance, dot, normalize, Aperture, Listener, SPEED_OF_SOUND_AIR,
};
use crate::audio::room::{Room, Spectrum, AIR_ATTENUATION_DB_PER_M, BANDS, OCTAVE_CENTRES_HZ};

/// The mixing time, after which a room is taken as diffuse, is `sqrt(V)`
/// milliseconds with `V` in cubic metres (Polack, 1988): this many seconds per
/// root cubic metre.
const MIXING_SECONDS_PER_ROOT_M3: f32 = 1.0e-3;

/// How far beyond the direct path a room without a roof is followed [m].
///
/// It has no diffuse field to hand over to. After 150 m a path across a 20 m
/// street has met the facades seven times and lost more than 40 dB.
const OPEN_REACH: f32 = 150.0;

/// Lines of the feedback delay network.
const LINES: usize = 8;

/// Their lengths in mean free paths, spread so that their echoes do not
/// coincide; each is then rounded up to a prime number of samples.
const LINE_SPREAD: [f32; LINES] = [0.57, 0.69, 0.79, 0.89, 1.03, 1.19, 1.33, 1.51];

/// Bands, padded to a power of two so a tap is two vector operations.
const LANES: usize = 8;

type Lanes = [f32; LANES];

const SILENT: Lanes = [0.0; LANES];

/// Splits a signal at the octave edges with fourth-order Linkwitz-Riley
/// crossovers.
///
/// The bands are compensated so that they sum to an allpass: a surface with the
/// same absorption everywhere returns every frequency at the same level.
#[derive(Debug, Clone)]
struct Splitter {
    low: [[Biquad; 2]; BANDS - 1],
    high: [[Biquad; 2]; BANDS - 1],
    /// `align[band][edge]` gives a band the phase of the crossovers above it.
    align: [[Biquad; BANDS - 1]; BANDS - 1],
}

impl Splitter {
    fn new(sample_rate: f32) -> Self {
        let edge = |i: usize| OCTAVE_CENTRES_HZ[i] * std::f32::consts::SQRT_2;
        let low = |i| BiquadCoeffs::lowpass(sample_rate, edge(i), FRAC_1_SQRT_2);
        let high = |i| BiquadCoeffs::highpass(sample_rate, edge(i), FRAC_1_SQRT_2);
        // The two halves of a Linkwitz-Riley crossover add to the second-order
        // allpass with the same poles.
        let allpass = |i| {
            let p = low(i);
            BiquadCoeffs {
                b0: p.a2,
                b1: p.a1,
                b2: 1.0,
                a1: p.a1,
                a2: p.a2,
            }
        };
        Self {
            low: std::array::from_fn(|i| [Biquad::new(low(i)); 2]),
            high: std::array::from_fn(|i| [Biquad::new(high(i)); 2]),
            align: std::array::from_fn(|_| std::array::from_fn(|i| Biquad::new(allpass(i)))),
        }
    }

    #[inline]
    fn process(&mut self, x: f32) -> Lanes {
        let mut out = SILENT;
        let mut rest = x;
        for edge in 0..BANDS - 1 {
            let mut low = rest;
            for section in &mut self.low[edge] {
                low = section.process(low);
            }
            for section in &mut self.high[edge] {
                rest = section.process(rest);
            }
            out[edge] = low;
        }
        out[BANDS - 1] = rest;
        for (band, sections) in self.align.iter_mut().enumerate() {
            for section in sections.iter_mut().skip(band + 1) {
                out[band] = section.process(out[band]);
            }
        }
        out
    }

    fn reset(&mut self) {
        self.low
            .iter_mut()
            .chain(&mut self.high)
            .flatten()
            .chain(self.align.iter_mut().flatten())
            .for_each(Biquad::reset);
    }
}

/// A delay line of band-split samples.
#[derive(Debug, Clone)]
struct BandLine {
    buffer: Vec<Lanes>,
    write: usize,
}

impl BandLine {
    fn new(max_delay: usize) -> Self {
        Self {
            buffer: vec![SILENT; (max_delay + 1).next_power_of_two()],
            write: 0,
        }
    }

    #[inline(always)]
    fn push(&mut self, x: Lanes) {
        self.write = (self.write + 1) & (self.buffer.len() - 1);
        self.buffer[self.write] = x.map(flush);
    }

    /// The sample pushed `delay` pushes ago.
    #[inline(always)]
    fn read(&self, delay: usize) -> &Lanes {
        &self.buffer[(self.write.wrapping_sub(delay)) & (self.buffer.len() - 1)]
    }

    fn reset(&mut self) {
        self.buffer.fill(SILENT);
    }
}

/// One path: which line it reads, how late, and how much of each band.
#[derive(Debug, Clone, Copy)]
struct Tap {
    from: usize,
    delay: usize,
    gain: Lanes,
}

#[inline(always)]
fn gather(taps: &[Tap], lines: &[BandLine]) -> Lanes {
    let mut sum = SILENT;
    for tap in taps {
        let x = lines[tap.from].read(tap.delay);
        for i in 0..LANES {
            sum[i] += tap.gain[i] * x[i];
        }
    }
    sum
}

/// Eight delay lines fed back through an orthogonal (Hadamard) matrix, with a
/// gain per line and band that sets the decay.
#[derive(Debug, Clone)]
struct Tail {
    lines: [BandLine; LINES],
    lengths: [usize; LINES],
    gains: [Lanes; LINES],
    /// Brings the network's own energy gain to one, per ear and band.
    scale: [Lanes; 2],
}

impl Tail {
    fn new(room: &Room, sample_rate: f32) -> Self {
        let path = room.mean_free_path() / SPEED_OF_SOUND_AIR * sample_rate;
        let lengths: [usize; LINES] =
            std::array::from_fn(|i| next_prime((LINE_SPREAD[i] * path) as usize));
        let rt60: Spectrum = std::array::from_fn(|band| room.rt60(band, SPEED_OF_SOUND_AIR));
        let gains = std::array::from_fn(|i| {
            std::array::from_fn(|band| {
                rt60.get(band).map_or(0.0, |t| {
                    // 60 dB over `t` seconds, spent per sample of line length.
                    10f32.powf(-3.0 * lengths[i] as f32 / (sample_rate * t))
                })
            })
        });
        let mut tail = Self {
            lines: std::array::from_fn(|i| BandLine::new(lengths[i])),
            lengths,
            gains,
            scale: [[1.0; LANES]; 2],
        };
        let longest = rt60.iter().fold(0.0f32, |a, &b| a.max(b));
        tail.calibrate(sample_rate, (1.5 * longest * sample_rate) as usize);
        tail
    }

    /// Measures the energy the network returns for each band of an impulse and
    /// divides it out, so that what is fed in is what comes out.
    fn calibrate(&mut self, sample_rate: f32, samples: usize) {
        let mut splitter = Splitter::new(sample_rate);
        let mut fed = [0.0f64; LANES];
        let mut returned = [[0.0f64; LANES]; 2];
        for n in 0..samples {
            let x = splitter.process(if n == 0 { 1.0 } else { 0.0 });
            let (left, right) = self.step(x);
            for i in 0..LANES {
                fed[i] += f64::from(x[i] * x[i]);
                returned[0][i] += f64::from(left[i] * left[i]);
                returned[1][i] += f64::from(right[i] * right[i]);
            }
        }
        self.scale = returned.map(|ear| {
            std::array::from_fn(|i| {
                if ear[i] > 0.0 {
                    (fed[i] / ear[i]).sqrt() as f32
                } else {
                    0.0
                }
            })
        });
        self.reset();
    }

    /// One sample in, the two decorrelated outputs before scaling.
    #[inline(always)]
    fn step(&mut self, input: Lanes) -> (Lanes, Lanes) {
        let mut v = [SILENT; LINES];
        let (mut left, mut right) = (SILENT, SILENT);
        for i in 0..LINES {
            let y = self.lines[i].read(self.lengths[i] - 1);
            let l = if i & 1 == 0 { 1.0 } else { -1.0 };
            let r = if i & 2 == 0 { 1.0 } else { -1.0 };
            for band in 0..LANES {
                left[band] += l * y[band];
                right[band] += r * y[band];
                v[i][band] = self.gains[i][band] * y[band];
            }
        }
        // Fast Walsh-Hadamard transform.
        for half in [1, 2, 4] {
            for i in (0..LINES).filter(|i| i & half == 0) {
                for band in 0..LANES {
                    let (a, b) = (v[i][band], v[i + half][band]);
                    v[i][band] = a + b;
                    v[i + half][band] = a - b;
                }
            }
        }
        let unit = 1.0 / (LINES as f32).sqrt();
        for (line, v) in self.lines.iter_mut().zip(&v) {
            line.push(std::array::from_fn(|band| (v[band] + input[band]) * unit));
        }
        (left, right)
    }

    fn reset(&mut self) {
        self.lines.iter_mut().for_each(BandLine::reset);
    }
}

fn next_prime(n: usize) -> usize {
    (n.max(2)..)
        .find(|&n| (2..).take_while(|d| d * d <= n).all(|d| n % d != 0))
        .unwrap_or(n)
}

/// Something that radiates into the room.
struct Emitter {
    aperture: Aperture,
    /// Its power relative to an omnidirectional source of the same on-axis
    /// pressure, per band.
    power: Spectrum,
}

/// Magnitude at `frequency` of an aperture's beaming toward `angle`.
pub(crate) fn beaming(aperture: &Aperture, angle: f32, frequency: f32, sample_rate: f32) -> f32 {
    let corner = aperture.corner_hz(SPEED_OF_SOUND_AIR);
    let cutoff = directivity_cutoff(angle, corner, sample_rate);
    if cutoff >= 0.45 * sample_rate {
        1.0
    } else {
        (1.0 + (frequency / cutoff).powi(2)).sqrt().recip()
    }
}

/// Angle between a facing and the direction from `from` to `to` [rad].
pub(crate) fn off_axis(facing: [f32; 3], from: [f32; 3], to: [f32; 3]) -> f32 {
    let direction = normalize(std::array::from_fn(|i| to[i] - from[i]));
    dot(facing, direction).clamp(-1.0, 1.0).acos()
}

/// The aperture's radiated power over all directions, relative to on-axis.
fn beaming_power(aperture: &Aperture, frequency: f32, sample_rate: f32) -> f32 {
    const STEPS: usize = 90;
    let step = PI / STEPS as f32;
    (0..STEPS)
        .map(|i| {
            let angle = (i as f32 + 0.5) * step;
            beaming(aperture, angle, frequency, sample_rate).powi(2) * angle.sin() * 0.5 * step
        })
        .sum()
}

/// Everything a room adds between the sources and the two ears.
#[derive(Debug, Clone)]
pub struct RoomAcoustics {
    splitters: Vec<Splitter>,
    /// One per source.
    lines: Vec<BandLine>,
    early: [Vec<Tap>; 2],
    tail: Option<(Vec<Tap>, Tail)>,
}

impl RoomAcoustics {
    /// Solves `room` for these sources and this listener.
    ///
    /// The direct sound is not included: it has its own path, with the
    /// filtering the open air applies to it.
    pub fn new(room: &Room, sources: &[Aperture], listener: &Listener, sample_rate: f32) -> Self {
        let emitters: Vec<Emitter> = sources
            .iter()
            .map(|&aperture| Emitter {
                aperture,
                power: std::array::from_fn(|band| {
                    beaming_power(&aperture, OCTAVE_CENTRES_HZ[band], sample_rate)
                }),
            })
            .collect();
        let samples = |path: f32| (path / SPEED_OF_SOUND_AIR * sample_rate).round() as usize;

        let tail = room.is_enclosed().then(|| Tail::new(room, sample_rate));
        let mut early = [Vec::new(), Vec::new()];
        let mut feeds = Vec::new();
        let (left, right) = listener.ears();
        for (from, emitter) in emitters.iter().enumerate() {
            let aperture = emitter.aperture;
            let direct = distance(aperture.position, listener.position);
            let reach = direct
                + if tail.is_some() {
                    MIXING_SECONDS_PER_ROOT_M3 * room.volume().sqrt() * SPEED_OF_SOUND_AIR
                } else {
                    OPEN_REACH
                };
            for (taps, ear) in early.iter_mut().zip([left, right]) {
                for image in room.images(aperture.position, aperture.facing, ear, reach) {
                    if image.order() == 0 {
                        continue;
                    }
                    let r = image.path.max(0.1);
                    let angle = off_axis(image.facing, image.position, ear);
                    let gain = std::array::from_fn(|band| {
                        if band >= BANDS {
                            return 0.0;
                        }
                        let walls: f32 = room
                            .faces
                            .iter()
                            .zip(image.bounces)
                            .filter_map(|(face, n)| {
                                face.map(|a| (1.0 - a[band]).sqrt().powi(n as i32))
                            })
                            .product();
                        let air = 10f32.powf(-AIR_ATTENUATION_DB_PER_M[band] * r / 20.0);
                        let beam = beaming(&aperture, angle, OCTAVE_CENTRES_HZ[band], sample_rate);
                        walls * air * beam / r
                    });
                    taps.push(Tap {
                        from,
                        delay: samples(image.path),
                        gain,
                    });
                }
            }
            if let Some(tail) = &tail {
                let gain = std::array::from_fn(|band| {
                    if band >= BANDS {
                        return 0.0;
                    }
                    let area = room.absorption_area(band);
                    let still_to_come = (-area * reach / (4.0 * room.volume())).exp();
                    (emitter.power[band] * 16.0 * PI / area * still_to_come).sqrt()
                });
                // The network's shortest line is delay it adds by itself.
                let delay = samples(reach).saturating_sub(tail.lengths[0]);
                feeds.push(Tap { from, delay, gain });
            }
        }

        let longest = early
            .iter()
            .flatten()
            .chain(&feeds)
            .map(|tap| tap.delay)
            .max()
            .unwrap_or(0);
        Self {
            splitters: vec![Splitter::new(sample_rate); sources.len()],
            lines: vec![BandLine::new(longest); sources.len()],
            early,
            tail: tail.map(|tail| (feeds, tail)),
        }
    }

    /// Hands source `index` its sample for this instant. Every source must be
    /// given one before [`Self::mix`].
    #[inline]
    pub fn push(&mut self, index: usize, sample: f32) {
        let bands = self.splitters[index].process(sample);
        self.lines[index].push(bands);
    }

    /// The reflected pressure at the left and right ears.
    #[inline]
    pub fn mix(&mut self) -> (f32, f32) {
        let mut left = gather(&self.early[0], &self.lines);
        let mut right = gather(&self.early[1], &self.lines);
        if let Some((feeds, tail)) = &mut self.tail {
            let (l, r) = tail.step(gather(feeds, &self.lines));
            for i in 0..LANES {
                left[i] += tail.scale[0][i] * l[i];
                right[i] += tail.scale[1][i] * r[i];
            }
        }
        (left.iter().sum(), right.iter().sum())
    }

    /// Silences the room.
    pub fn reset(&mut self) {
        self.splitters.iter_mut().for_each(Splitter::reset);
        self.lines.iter_mut().for_each(BandLine::reset);
        if let Some((_, tail)) = &mut self.tail {
            tail.reset();
        }
    }
}

#[cfg(test)]
mod tests;
