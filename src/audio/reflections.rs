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

use crate::audio::car_body::{CarBody, Radiators};
use crate::audio::filters::{flush, Biquad, BiquadCoeffs};
use crate::audio::propagation::{
    directivity_cutoff, distance, dot, normalize, Aperture, Listener, SPEED_OF_SOUND_AIR,
};
use crate::audio::room::{
    Body, Image, Room, Spectrum, AIR_ATTENUATION_DB_PER_M, BANDS, OCTAVE_CENTRES_HZ,
};

/// The mixing time, after which a room is taken as diffuse, is `sqrt(V)`
/// milliseconds with `V` in cubic metres (Polack, 1988): this many seconds per
/// root cubic metre.
const MIXING_SECONDS_PER_ROOT_M3: f32 = 1.0e-3;

/// How far beyond the direct path a room without a roof is followed [m].
///
/// It has no diffuse field to hand over to. After 150 m a path across a 20 m
/// street has met the facades seven times and lost more than 40 dB.
const OPEN_REACH: f32 = 150.0;

/// How many mean free paths of images the car's cabin keeps instead. Below a
/// few hundred hertz it is a handful of modes and not a diffuse field, and only
/// images add up to those.
const CABIN_FREE_PATHS: f32 = 4.0;

/// How far inside its face a panel's radiation starts [m].
const PANEL_DEPTH: f32 = 0.02;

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
        for ((lows, highs), slot) in self.low.iter_mut().zip(&mut self.high).zip(&mut out) {
            let mut low = rest;
            for section in lows {
                low = section.process(low);
            }
            for section in highs {
                rest = section.process(rest);
            }
            *slot = low;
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
        for (i, fed_back) in v.iter_mut().enumerate() {
            let y = self.lines[i].read(self.lengths[i] - 1);
            let l = if i & 1 == 0 { 1.0 } else { -1.0 };
            let r = if i & 2 == 0 { 1.0 } else { -1.0 };
            for band in 0..LANES {
                left[band] += l * y[band];
                right[band] += r * y[band];
                fed_back[band] = self.gains[i][band] * y[band];
            }
        }
        // Fast Walsh-Hadamard transform.
        for half in [1, 2, 4] {
            for i in (0..LINES).filter(|i| i & half == 0) {
                let (a, b) = (v[i], v[i + half]);
                v[i] = std::array::from_fn(|band| a[band] + b[band]);
                v[i + half] = std::array::from_fn(|band| a[band] - b[band]);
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
    /// Its power relative to an omnidirectional source in free space with the
    /// same pressure at 1 m, per band.
    power: Spectrum,
    /// Where the body lets it out: the aperture itself without one.
    points: Radiators,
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

/// The paths from the emitters to the ears.
struct Solved {
    early: [Vec<Tap>; 2],
    tail: Option<(Vec<Tap>, Tail)>,
}

/// Where a path from `from` towards `to` first meets a wall of `room`, or `to`.
fn first_wall(room: &Room, from: [f32; 3], to: [f32; 3]) -> [f32; 3] {
    let mut nearest = 1.0f32;
    for (face, _) in room.faces.iter().enumerate().filter(|(_, a)| a.is_some()) {
        let axis = face / 2;
        let wall = if face % 2 == 0 {
            room.lo[axis]
        } else {
            room.hi[axis]
        };
        let along = to[axis] - from[axis];
        if along.abs() > 1.0e-6 {
            let t = (wall - from[axis]) / along;
            if t > 1.0e-4 {
                nearest = nearest.min(t);
            }
        }
    }
    std::array::from_fn(|i| from[i] + nearest * (to[i] - from[i]))
}

/// What the body leaves of one image path in each band: its first leg, from the
/// source to the first wall, and its last, from the last wall to the ear. The
/// ways round a leg are added by their powers, and their detours' delays are
/// left out.
fn past_body(
    room: &Room,
    body: &CarBody,
    source: [f32; 3],
    image: &Image,
    ear: [f32; 3],
) -> Spectrum {
    let mut left = [1.0; BANDS];
    // Unfolding mirrors an axis once for every reflection off its walls.
    let departing: [f32; 3] = std::array::from_fn(|i| {
        let odd = (image.bounces[2 * i] + image.bounces[2 * i + 1]) % 2 == 1;
        let along = ear[i] - image.position[i];
        source[i] + if odd { -along } else { along }
    });
    let legs = [
        (source, first_wall(room, source, departing)),
        (first_wall(room, ear, image.position), ear),
    ];
    for (from, to) in legs {
        let arrivals = body.arrivals(from, to, false);
        if !arrivals.is_free() {
            let kept = arrivals.power_sum(distance(from, to));
            for (band, gain) in left.iter_mut().zip(kept) {
                *band *= gain;
            }
        }
    }
    left
}

/// Lists the images of order `first_order` and up, and feeds the rest of each
/// emitter's sound to the tail.
fn solve(
    room: &Room,
    emitters: &[Emitter],
    body: Option<&CarBody>,
    listener: &Listener,
    beyond_direct: f32,
    first_order: u32,
    sample_rate: f32,
) -> Solved {
    let samples = |path: f32| (path / SPEED_OF_SOUND_AIR * sample_rate).round() as usize;
    let tail = room.is_enclosed().then(|| Tail::new(room, sample_rate));
    let mut early = [Vec::new(), Vec::new()];
    let mut feeds = Vec::new();
    let (left, right) = listener.ears();
    for (from, emitter) in emitters.iter().enumerate() {
        let aperture = emitter.aperture;
        let reach = distance(aperture.position, listener.position) + beyond_direct;
        for (taps, ear) in early.iter_mut().zip([left, right]) {
            for point in emitter.points.points() {
                let source = point.aperture;
                for image in room.images(source.position, source.facing, ear, reach) {
                    if image.order() < first_order {
                        continue;
                    }
                    let r = image.path.max(0.1);
                    let angle = off_axis(image.facing, image.position, ear);
                    let shadow = body.map_or([1.0; BANDS], |body| {
                        past_body(room, body, point.seen_from, &image, ear)
                    });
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
                        let beam = beaming(&source, angle, OCTAVE_CENTRES_HZ[band], sample_rate);
                        walls * air * beam / r * shadow[band] * point.amplitude
                    });
                    taps.push(Tap {
                        from,
                        delay: samples(image.path),
                        gain,
                    });
                }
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
    // Taps that read neighbouring memory are taken together.
    for taps in &mut early {
        taps.sort_by_key(|tap| (tap.from, tap.delay));
    }
    Solved {
        early,
        tail: tail.map(|tail| (feeds, tail)),
    }
}

/// Everything a room adds between the sources and the two ears.
#[derive(Debug, Clone)]
pub struct RoomAcoustics {
    splitters: Vec<Splitter>,
    /// One per source.
    lines: Vec<BandLine>,
    /// The paths from the sources to each body panel, if there is a body.
    panel_feeds: Vec<Vec<Tap>>,
    /// What each panel radiates inside. Empty without a body, when the sources
    /// themselves are in the room.
    panels: Vec<BandLine>,
    early: [Vec<Tap>; 2],
    tail: Option<(Vec<Tap>, Tail)>,
}

impl RoomAcoustics {
    /// Solves `room` for these sources and this listener.
    ///
    /// The direct sound is not included: it has its own path, with the
    /// filtering the open air applies to it.
    pub fn new(room: &Room, sources: &[Aperture], listener: &Listener, sample_rate: f32) -> Self {
        Self::around_body(room, sources, None, listener, sample_rate)
    }

    /// [`Self::new`] with a car's body round the sources; `exterior` marks the
    /// ones that end outside it.
    pub fn around_body(
        room: &Room,
        sources: &[Aperture],
        body: Option<(CarBody, &[bool])>,
        listener: &Listener,
        sample_rate: f32,
    ) -> Self {
        let emitters: Vec<Emitter> = sources
            .iter()
            .enumerate()
            .map(|(i, &aperture)| Emitter {
                aperture,
                power: std::array::from_fn(|band| {
                    beaming_power(&aperture, OCTAVE_CENTRES_HZ[band], sample_rate)
                }),
                points: body.map_or_else(
                    || Radiators::bare(aperture),
                    |(body, exterior)| {
                        body.radiators(aperture, exterior.get(i).copied().unwrap_or(false))
                    },
                ),
            })
            .collect();
        let beyond_direct = if room.is_enclosed() {
            MIXING_SECONDS_PER_ROOT_M3 * room.volume().sqrt() * SPEED_OF_SOUND_AIR
        } else {
            OPEN_REACH
        };
        // Order zero is the direct sound, which is somebody else's.
        let body = body.map(|(body, _)| body);
        let solved = solve(
            room,
            &emitters,
            body.as_ref(),
            listener,
            beyond_direct,
            1,
            sample_rate,
        );
        Self::assemble(solved, sources.len(), Vec::new(), sample_rate)
    }

    /// The inside of a closed car, with the sources outside its `body`.
    ///
    /// Each side of the cabin takes the sound falling on it, passes the share
    /// the body allows and radiates it inward as one small source at its
    /// centre. A panel of area `S` at distance `r` from a source of 1 Pa at 1 m
    /// receives `S / r^2` of intensity; against the wall, where it and its
    /// mirror image coincide, the source that radiates the transmitted share of
    /// that has a pressure at 1 m of `sqrt(tau S / 8 pi) / r`. Which way a
    /// panel faces and what stands between it and the source are not modelled.
    pub fn cabin(
        cabin: &Room,
        body: &Body,
        sources: &[Aperture],
        listener: &Listener,
        sample_rate: f32,
    ) -> Self {
        let samples = |path: f32| (path / SPEED_OF_SOUND_AIR * sample_rate).round() as usize;
        let mut panel_feeds = Vec::new();
        let mut emitters = Vec::new();
        for face in 0..6 {
            let (centre, area) = cabin.face(face);
            let feeds = sources
                .iter()
                .enumerate()
                .map(|(from, source)| {
                    let r = distance(source.position, centre).max(0.3);
                    let angle = off_axis(source.facing, source.position, centre);
                    let gain = std::array::from_fn(|band| {
                        if band >= BANDS {
                            return 0.0;
                        }
                        let hz = OCTAVE_CENTRES_HZ[band];
                        let through = body.transmission(face, hz) * area / (8.0 * PI);
                        through.sqrt() * beaming(source, angle, hz, sample_rate) / r
                    });
                    Tap {
                        from,
                        delay: samples(r),
                        gain,
                    }
                })
                .collect();
            panel_feeds.push(feeds);
            let position = std::array::from_fn(|i| {
                centre[i]
                    + (0.5 * (cabin.lo[i] + cabin.hi[i]) - centre[i]).signum() * {
                        if i == face / 2 {
                            PANEL_DEPTH
                        } else {
                            0.0
                        }
                    }
            });
            let aperture = Aperture::new(position, 1.0e-6, [0.0, 0.0, 1.0]);
            emitters.push(Emitter {
                aperture,
                // The coincident image doubles the radiated power.
                power: [2.0; BANDS],
                points: Radiators::bare(aperture),
            });
        }
        let beyond_direct = CABIN_FREE_PATHS * cabin.mean_free_path();
        let solved = solve(
            cabin,
            &emitters,
            None,
            listener,
            beyond_direct,
            0,
            sample_rate,
        );
        Self::assemble(solved, sources.len(), panel_feeds, sample_rate)
    }

    fn assemble(
        solved: Solved,
        sources: usize,
        panel_feeds: Vec<Vec<Tap>>,
        sample_rate: f32,
    ) -> Self {
        let longest = |taps: &mut dyn Iterator<Item = &Tap>| taps.map(|t| t.delay).max();
        let inside = longest(
            &mut solved
                .early
                .iter()
                .flatten()
                .chain(solved.tail.iter().flat_map(|(feeds, _)| feeds)),
        )
        .unwrap_or(0);
        let outside = longest(&mut panel_feeds.iter().flatten());
        Self {
            splitters: vec![Splitter::new(sample_rate); sources],
            lines: vec![BandLine::new(outside.unwrap_or(inside)); sources],
            panels: vec![BandLine::new(inside); panel_feeds.len()],
            panel_feeds,
            early: solved.early,
            tail: solved.tail,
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
        for (feeds, panel) in self.panel_feeds.iter().zip(&mut self.panels) {
            panel.push(gather(feeds, &self.lines));
        }
        let emitted = if self.panels.is_empty() {
            &self.lines
        } else {
            &self.panels
        };
        let mut left = gather(&self.early[0], emitted);
        let mut right = gather(&self.early[1], emitted);
        if let Some((feeds, tail)) = &mut self.tail {
            let (l, r) = tail.step(gather(feeds, emitted));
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
        self.lines
            .iter_mut()
            .chain(&mut self.panels)
            .for_each(BandLine::reset);
        if let Some((_, tail)) = &mut self.tail {
            tail.reset();
        }
    }
}

#[cfg(test)]
mod tests;
