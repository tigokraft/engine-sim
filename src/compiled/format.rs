//! The compiled engine file. Little-endian throughout:
//!
//! | at | size | field |
//! |---|---|---|
//! | 0 | 4 | magic `ENGC` |
//! | 4 | 4 | u32 format version |
//! | 8 | 8 | u64 key |
//! | 16 | 4 | u32 `header_len` |
//! | 20 | 4 | u32 0 |
//! | 24 | 8 | u64 `payload_len` |
//! | 32 | 8 | u64 checksum: FNV-1a 64 over bytes 0..32 then 40..end |
//! | 40 | `header_len` | [`Header`], TOML |
//! | 40 + `header_len` | `payload_len` | point blocks, contiguous, in the order of the point list |
//!
//! A point block is `u32 n[cycles]`, the samples in each cycle; `u32
//! knock_count`; that many `{u32 cycle, u32 sample, u32 cylinder, f32
//! intensity}`; then each channel of the header's table in order, all cycles
//! back to back. A channel holds, by its rate, the sum of `n` values
//! (`angle`), 64 per cycle (`fixed64`) or one per cycle (`cycle`).

use std::fmt;
use std::fs::File;
use std::io::{self, BufReader, Read};
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::audio::MAX_CYLINDERS;

/// Raised when a reader of the old version would misread the new file.
pub const FORMAT_VERSION: u32 = 2;
/// Features this reader has, of those a file may list in [`Header::required`].
pub const KNOWN_FEATURES: &[&str] = &[];

const MAGIC: [u8; 4] = *b"ENGC";
const HEAD: usize = 40;

// What no real engine reaches, so that a count can be trusted with a buffer.
const MAX_FILE: u64 = 8 << 30;
const MAX_HEADER: usize = 16 << 20;
const SAMPLE_RATES: std::ops::RangeInclusive<u32> = 8_000..=384_000;
const MAX_MOUTHS: usize = 8;
const MAX_WALLS: usize = 256;
const MAX_CHANNELS: usize = 512;
const MAX_POINTS: usize = 10_000;
pub(super) const MAX_CYCLES: usize = 4096;
pub(super) const SAMPLES_PER_CYCLE: std::ops::RangeInclusive<u32> = 16..=65_536;
const MAX_STRING: usize = 256;
/// Values in each cycle of a `fixed64` channel.
const FIXED: u64 = 64;
/// Bytes read at a time; a whole number of values of every sample type.
const CHUNK: usize = 1 << 16;

/// What the file holds, apart from the samples.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Header {
    pub engine: String,
    /// Features a reader must have to make sense of the file.
    pub required: Vec<String>,
    pub sample_rate: u32,
    pub cylinders: u32,
    pub settings: Settings,
    pub environment: EnvironmentRecord,
    /// Areas, m^2.
    pub exhaust_mouths: Vec<f64>,
    /// Areas, m^2.
    pub intake_mouths: Vec<f64>,
    pub walls: Vec<WallRecord>,
    pub channels: Vec<Channel>,
    /// Filled by [`encode`] from [`Compiled::points`].
    pub points: Vec<PointEntry>,
}

/// How the engine was solved.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Settings {
    pub cell_length: f64,
    pub cfl: f64,
    pub settle_cycles: u32,
    pub settle_seconds: f64,
    pub min_cycles: u32,
    pub seconds: f64,
}

/// The air the engine was solved in.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EnvironmentRecord {
    pub pressure: f64,
    pub temperature: f64,
    pub relative_humidity: f64,
}

/// One radiating wall.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WallRecord {
    /// `header`, `collector`, `pipe`, `catalyst`, `silencer` or `tail`.
    pub part: String,
    pub silencer: u32,
    pub branch: u32,
    pub metal: String,
    pub density: f64,
    pub youngs_modulus: f64,
    pub poisson_ratio: f64,
    pub thickness: f64,
    pub diameter: f64,
    pub length: f64,
    pub area: f64,
    pub along: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Channel {
    pub name: String,
    pub unit: String,
    pub sample: SampleType,
    pub rate: Rate,
}

/// How a channel's values are stored.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SampleType {
    F32,
    I16,
}

impl SampleType {
    fn bytes(self) -> u64 {
        match self {
            Self::F32 => 4,
            Self::I16 => 2,
        }
    }
}

/// How often a channel has a value.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Rate {
    /// Every sample of the cycle.
    Angle,
    /// 64 per cycle.
    Fixed64,
    /// One per cycle.
    Cycle,
}

impl Rate {
    fn values(self, samples: u64, cycles: u64) -> u64 {
        match self {
            Self::Angle => samples,
            Self::Fixed64 => FIXED * cycles,
            Self::Cycle => cycles,
        }
    }
}

/// Where a point's block lies, and what its `i16` channels are scaled by.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PointEntry {
    pub rpm: f64,
    pub throttle: f64,
    pub cycles: u32,
    /// From the start of the payload.
    pub offset: u64,
    pub length: u64,
    /// One per channel; 1.0 for an `f32` channel.
    pub scale: Vec<f64>,
    /// One per channel; 0.0 for an `f32` channel.
    pub zero: Vec<f64>,
}

/// One channel of one point.
#[derive(Debug, Clone, PartialEq)]
pub enum Samples {
    F32(Vec<f32>),
    I16 {
        codes: Vec<i16>,
        scale: f64,
        zero: f64,
    },
}

impl Samples {
    /// `x` in 16 bits over its own range, so each value comes back within half
    /// a step. Refuses a value that is not finite.
    pub fn quantise(x: &[f64]) -> Result<Self, FormatError> {
        if !x.iter().all(|v| v.is_finite()) {
            return Err(FormatError::Limit("sample that is not finite"));
        }
        let (min, max) = x
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &v| {
                (lo.min(v), hi.max(v))
            });
        let (scale, zero) = if x.is_empty() {
            (0.0, 0.0)
        } else {
            ((max - min) / 65_534.0, (max + min) / 2.0)
        };
        if !(scale.is_finite() && zero.is_finite()) {
            return Err(FormatError::Limit("sample range"));
        }
        let codes = x
            .iter()
            .map(|&v| {
                if scale == 0.0 {
                    0
                } else {
                    ((v - zero) / scale).round() as i16
                }
            })
            .collect();
        Ok(Self::I16 { codes, scale, zero })
    }

    /// The `i`th value. Panics past the end, as indexing does.
    pub fn value(&self, i: usize) -> f64 {
        match self {
            Self::F32(x) => f64::from(x[i]),
            Self::I16 { codes, scale, zero } => zero + scale * f64::from(codes[i]),
        }
    }

    pub fn len(&self) -> usize {
        match self {
            Self::F32(x) => x.len(),
            Self::I16 { codes, .. } => codes.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// One knock event, placed by cycle and sample within it.
#[derive(Debug, Clone, PartialEq)]
pub struct Knock {
    pub cycle: u32,
    pub sample: u32,
    pub cylinder: u32,
    pub intensity: f32,
}

/// The engine at one speed and throttle.
#[derive(Debug, Clone, PartialEq)]
pub struct Point {
    pub rpm: f64,
    pub throttle: f64,
    /// Samples in each cycle.
    pub n: Vec<u32>,
    pub knocks: Vec<Knock>,
    /// In the order of [`Header::channels`].
    pub channels: Vec<Samples>,
}

/// A whole compiled engine.
#[derive(Debug, Clone, PartialEq)]
pub struct Compiled {
    pub header: Header,
    pub points: Vec<Point>,
}

/// Why a file was not written or read.
#[derive(Debug, Clone, PartialEq)]
pub enum FormatError {
    Io(String),
    NotCompiled,
    Version(u32),
    Truncated,
    Checksum,
    Header(String),
    Feature(String),
    Stale,
    Limit(&'static str),
}

impl fmt::Display for FormatError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::NotCompiled => write!(f, "not a compiled engine file"),
            Self::Version(v) => write!(
                f,
                "compiled file format {v}, this reader has {FORMAT_VERSION}"
            ),
            Self::Truncated => write!(f, "the file's length does not match its head"),
            Self::Checksum => write!(f, "the file is damaged: checksum mismatch"),
            Self::Header(e) => write!(f, "bad header: {e}"),
            Self::Feature(x) => write!(f, "the file needs the unknown feature {x:?}"),
            Self::Stale => write!(f, "the file is stale: compile the engine again"),
            Self::Limit(what) => write!(f, "refused: {what}"),
        }
    }
}

impl std::error::Error for FormatError {}

impl From<io::Error> for FormatError {
    fn from(e: io::Error) -> Self {
        match e.kind() {
            io::ErrorKind::UnexpectedEof => Self::Truncated,
            _ => Self::Io(e.to_string()),
        }
    }
}

/// FNV-1a, 64 bits.
pub(super) struct Fnv(u64);

impl Fnv {
    pub(super) fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    pub(super) fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    }

    pub(super) fn finish(&self) -> u64 {
        self.0
    }
}

fn require(ok: bool, what: &'static str) -> Result<(), FormatError> {
    if ok {
        Ok(())
    } else {
        Err(FormatError::Limit(what))
    }
}

/// The limits on the header, for the writer and the reader alike.
fn check_header(h: &Header, payload_len: u64) -> Result<(), FormatError> {
    require(SAMPLE_RATES.contains(&h.sample_rate), "sample rate")?;
    require(
        (1..=MAX_CYLINDERS).contains(&(h.cylinders as usize)),
        "cylinder count",
    )?;
    require(
        h.exhaust_mouths.len() <= MAX_MOUTHS && h.intake_mouths.len() <= MAX_MOUTHS,
        "mouth count",
    )?;
    require(h.walls.len() <= MAX_WALLS, "wall count")?;
    require(h.channels.len() <= MAX_CHANNELS, "channel count")?;
    require((1..=MAX_POINTS).contains(&h.points.len()), "point count")?;

    let strings = std::iter::once(&h.engine)
        .chain(&h.required)
        .chain(h.walls.iter().flat_map(|w| [&w.part, &w.metal]))
        .chain(h.channels.iter().flat_map(|c| [&c.name, &c.unit]));
    for s in strings {
        require(s.len() <= MAX_STRING, "string length")?;
    }
    let mut names: Vec<&str> = h.channels.iter().map(|c| c.name.as_str()).collect();
    names.sort_unstable();
    require(
        names.windows(2).all(|w| w[0] != w[1]),
        "duplicate channel name",
    )?;

    let mut end = 0u64;
    for p in &h.points {
        require((1..=MAX_CYCLES).contains(&(p.cycles as usize)), "cycles")?;
        require(
            p.scale.len() == h.channels.len() && p.zero.len() == h.channels.len(),
            "scale and zero count",
        )?;
        require(
            p.scale.iter().chain(&p.zero).all(|v| v.is_finite()),
            "scale or zero that is not finite",
        )?;
        require(p.offset == end, "point offset")?;
        end = end
            .checked_add(p.length)
            .ok_or(FormatError::Limit("point length"))?;
    }
    require(end == payload_len, "point lengths against the payload")
}

fn check_samples_per_cycle(n: &[u32]) -> Result<(), FormatError> {
    require(
        n.iter().all(|n| SAMPLES_PER_CYCLE.contains(n)),
        "samples per cycle",
    )
}

fn check_knock(k: &Knock, n: &[u32], cylinders: u32) -> Result<(), FormatError> {
    require(
        n.get(k.cycle as usize).is_some_and(|&n| k.sample < n) && k.cylinder < cylinders,
        "knock out of range",
    )
}

/// The bytes of a point block.
fn block_length(channels: &[Channel], n: &[u32], knocks: u64) -> u64 {
    let cycles = n.len() as u64;
    let samples: u64 = n.iter().map(|&n| u64::from(n)).sum();
    let data: u64 = channels
        .iter()
        .map(|c| c.rate.values(samples, cycles) * c.sample.bytes())
        .sum();
    4 * cycles + 4 + 16 * knocks + data
}

fn put_point(
    out: &mut Vec<u8>,
    header: &Header,
    point: &Point,
    offset: u64,
) -> Result<PointEntry, FormatError> {
    require((1..=MAX_CYCLES).contains(&point.n.len()), "cycles")?;
    check_samples_per_cycle(&point.n)?;
    require(
        point.knocks.len() <= point.n.len() * header.cylinders as usize,
        "knock count",
    )?;
    require(
        point.channels.len() == header.channels.len(),
        "channels in a point",
    )?;
    let cycles = point.n.len() as u64;
    let samples: u64 = point.n.iter().map(|&n| u64::from(n)).sum();
    let start = out.len();

    for n in &point.n {
        out.extend_from_slice(&n.to_le_bytes());
    }
    out.extend_from_slice(&(point.knocks.len() as u32).to_le_bytes());
    for k in &point.knocks {
        check_knock(k, &point.n, header.cylinders)?;
        out.extend_from_slice(&k.cycle.to_le_bytes());
        out.extend_from_slice(&k.sample.to_le_bytes());
        out.extend_from_slice(&k.cylinder.to_le_bytes());
        out.extend_from_slice(&k.intensity.to_le_bytes());
    }

    let mut scales = Vec::with_capacity(header.channels.len());
    let mut zeros = Vec::with_capacity(header.channels.len());
    for (channel, data) in header.channels.iter().zip(&point.channels) {
        require(
            data.len() as u64 == channel.rate.values(samples, cycles),
            "values in a channel",
        )?;
        let (scale, zero) = match (channel.sample, data) {
            (SampleType::F32, Samples::F32(x)) => {
                out.extend(x.iter().flat_map(|v| v.to_le_bytes()));
                (1.0, 0.0)
            }
            (SampleType::I16, Samples::I16 { codes, scale, zero }) => {
                out.extend(codes.iter().flat_map(|v| v.to_le_bytes()));
                (*scale, *zero)
            }
            _ => return Err(FormatError::Limit("sample type of a channel")),
        };
        scales.push(scale);
        zeros.push(zero);
    }

    Ok(PointEntry {
        rpm: point.rpm,
        throttle: point.throttle,
        cycles: cycles as u32,
        offset,
        length: (out.len() - start) as u64,
        scale: scales,
        zero: zeros,
    })
}

/// The file for `c` under `key`. [`Header::points`] is made from
/// [`Compiled::points`]; what it held before is ignored.
pub fn encode(c: &Compiled, key: u64) -> Result<Vec<u8>, FormatError> {
    require((1..=MAX_POINTS).contains(&c.points.len()), "point count")?;
    let mut header = c.header.clone();
    let mut payload = Vec::new();
    header.points.clear();
    for point in &c.points {
        let offset = payload.len() as u64;
        let entry = put_point(&mut payload, &c.header, point, offset)?;
        header.points.push(entry);
    }
    check_header(&header, payload.len() as u64)?;
    let text = toml::to_string(&header).map_err(|e| FormatError::Header(e.to_string()))?;
    require(text.len() <= MAX_HEADER, "header length")?;
    let length = HEAD + text.len() + payload.len();
    require(length as u64 <= MAX_FILE, "file size")?;

    let mut out = Vec::with_capacity(length);
    out.extend_from_slice(&MAGIC);
    out.extend_from_slice(&FORMAT_VERSION.to_le_bytes());
    out.extend_from_slice(&key.to_le_bytes());
    out.extend_from_slice(&(text.len() as u32).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u64).to_le_bytes());
    out.extend_from_slice(&[0; 8]);
    out.extend_from_slice(text.as_bytes());
    out.append(&mut payload);
    seal(&mut out);
    Ok(out)
}

/// Writes the checksum of `bytes` into its place. Does nothing to fewer bytes
/// than a file's head.
pub fn seal(bytes: &mut [u8]) {
    if bytes.len() < HEAD {
        return;
    }
    let mut hash = Fnv::new();
    hash.write(&bytes[..32]);
    hash.write(&bytes[HEAD..]);
    bytes[32..HEAD].copy_from_slice(&hash.finish().to_le_bytes());
}

/// The file after its head, hashed as it is read.
struct Body<R> {
    inner: R,
    hash: Fnv,
    /// Bytes not yet read.
    left: u64,
    chunk: Vec<u8>,
}

impl<R: Read> Body<R> {
    fn fill(&mut self, buf: &mut [u8]) -> Result<(), FormatError> {
        if buf.len() as u64 > self.left {
            return Err(FormatError::Truncated);
        }
        self.inner.read_exact(buf)?;
        self.hash.write(buf);
        self.left -= buf.len() as u64;
        Ok(())
    }

    fn u32(&mut self) -> Result<u32, FormatError> {
        let mut b = [0; 4];
        self.fill(&mut b)?;
        Ok(u32::from_le_bytes(b))
    }

    /// `count` values of `W` bytes each.
    fn values<const W: usize, T>(
        &mut self,
        count: u64,
        from: fn([u8; W]) -> T,
    ) -> Result<Vec<T>, FormatError> {
        // Before the buffer is made: the count is only the file's word.
        let mut bytes = count
            .checked_mul(W as u64)
            .filter(|&bytes| bytes <= self.left)
            .ok_or(FormatError::Truncated)?;
        let mut out = Vec::with_capacity(count as usize);
        let mut chunk = std::mem::take(&mut self.chunk);
        chunk.resize(CHUNK, 0);
        while bytes > 0 {
            let take = bytes.min(CHUNK as u64) as usize;
            self.fill(&mut chunk[..take])?;
            out.extend(chunk[..take].chunks_exact(W).map(|b| {
                let mut value = [0; W];
                value.copy_from_slice(b);
                from(value)
            }));
            bytes -= take as u64;
        }
        self.chunk = chunk;
        Ok(out)
    }

    /// Reads to the end, for the checksum of a file refused part way.
    fn drain(&mut self) -> Result<(), FormatError> {
        let mut chunk = vec![0; CHUNK];
        while self.left > 0 {
            let take = self.left.min(CHUNK as u64) as usize;
            self.fill(&mut chunk[..take])?;
        }
        Ok(())
    }

    fn point(&mut self, header: &Header, entry: &PointEntry) -> Result<Point, FormatError> {
        let n = self.values(u64::from(entry.cycles), u32::from_le_bytes)?;
        check_samples_per_cycle(&n)?;
        let count = self.u32()?;
        require(
            u64::from(count) <= u64::from(entry.cycles) * u64::from(header.cylinders),
            "knock count",
        )?;
        require(
            block_length(&header.channels, &n, u64::from(count)) == entry.length,
            "point length",
        )?;
        let mut knocks = Vec::with_capacity(count as usize);
        for _ in 0..count {
            let knock = Knock {
                cycle: self.u32()?,
                sample: self.u32()?,
                cylinder: self.u32()?,
                intensity: f32::from_bits(self.u32()?),
            };
            check_knock(&knock, &n, header.cylinders)?;
            knocks.push(knock);
        }
        let cycles = n.len() as u64;
        let samples: u64 = n.iter().map(|&n| u64::from(n)).sum();
        let mut channels = Vec::with_capacity(header.channels.len());
        for (i, channel) in header.channels.iter().enumerate() {
            let count = channel.rate.values(samples, cycles);
            channels.push(match channel.sample {
                SampleType::F32 => Samples::F32(self.values(count, f32::from_le_bytes)?),
                SampleType::I16 => Samples::I16 {
                    codes: self.values(count, i16::from_le_bytes)?,
                    scale: entry.scale[i],
                    zero: entry.zero[i],
                },
            });
        }
        Ok(Point {
            rpm: entry.rpm,
            throttle: entry.throttle,
            n,
            knocks,
            channels,
        })
    }

    fn compiled(
        &mut self,
        head: &[u8; HEAD],
        expected: impl Fn(&Settings) -> u64,
    ) -> Result<Compiled, FormatError> {
        require(u32_at(head, 20) == 0, "reserved word that is not zero")?;
        let header_len = u32_at(head, 16) as usize;
        require(header_len <= MAX_HEADER, "header length")?;
        let mut text = vec![0; header_len];
        self.fill(&mut text)?;
        let text = String::from_utf8(text).map_err(|e| FormatError::Header(e.to_string()))?;
        let header: Header =
            toml::from_str(&text).map_err(|e| FormatError::Header(e.to_string()))?;
        if let Some(x) = header
            .required
            .iter()
            .find(|x| !KNOWN_FEATURES.contains(&x.as_str()))
        {
            return Err(FormatError::Feature(x.clone()));
        }
        if u64_at(head, 8) != expected(&header.settings) {
            return Err(FormatError::Stale);
        }
        check_header(&header, u64_at(head, 24))?;
        let points = header
            .points
            .iter()
            .map(|entry| self.point(&header, entry))
            .collect::<Result<_, _>>()?;
        Ok(Compiled { header, points })
    }
}

fn u32_at(head: &[u8; HEAD], at: usize) -> u32 {
    let mut b = [0; 4];
    b.copy_from_slice(&head[at..at + 4]);
    u32::from_le_bytes(b)
}

fn u64_at(head: &[u8; HEAD], at: usize) -> u64 {
    let mut b = [0; 8];
    b.copy_from_slice(&head[at..at + 8]);
    u64::from_le_bytes(b)
}

/// Reads a file of `length` bytes. What is wrong with its contents is reported
/// only if the checksum holds; if it does not, the file is damaged and that is
/// the answer.
fn parse(
    mut inner: impl Read,
    length: u64,
    expected: impl Fn(&Settings) -> u64,
) -> Result<Compiled, FormatError> {
    if length < HEAD as u64 {
        return Err(FormatError::Truncated);
    }
    require(length <= MAX_FILE, "file size")?;
    let mut head = [0; HEAD];
    inner.read_exact(&mut head)?;
    if head[..4] != MAGIC {
        return Err(FormatError::NotCompiled);
    }
    let version = u32_at(&head, 4);
    if version != FORMAT_VERSION {
        return Err(FormatError::Version(version));
    }
    let declared = (HEAD as u64 + u64::from(u32_at(&head, 16))).checked_add(u64_at(&head, 24));
    if declared != Some(length) {
        return Err(FormatError::Truncated);
    }
    let mut hash = Fnv::new();
    hash.write(&head[..32]);
    let mut body = Body {
        inner,
        hash,
        left: length - HEAD as u64,
        chunk: Vec::new(),
    };
    let compiled = body.compiled(&head, expected);
    if let Err(FormatError::Io(_)) = compiled {
        return compiled;
    }
    body.drain()?;
    if body.hash.finish() != u64_at(&head, 32) {
        return Err(FormatError::Checksum);
    }
    compiled
}

/// The compiled engine in `bytes`. `expected` gives the key a file with these
/// settings must carry to be current; whether the settings are the wanted ones
/// is the caller's question.
pub fn decode(bytes: &[u8], expected: impl Fn(&Settings) -> u64) -> Result<Compiled, FormatError> {
    parse(bytes, bytes.len() as u64, expected)
}

/// [`decode`] from a file, without holding the file beside what it decodes to.
pub fn read(path: &Path, expected: impl Fn(&Settings) -> u64) -> Result<Compiled, FormatError> {
    let file = File::open(path)?;
    let length = file.metadata()?.len();
    parse(BufReader::new(file), length, expected)
}
