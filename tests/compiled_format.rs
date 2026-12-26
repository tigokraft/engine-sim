//! The compiled engine file: what it holds comes back as it went in.

use rust_engine_sim::compiled::format::*;

const KEY: u64 = 7;

fn k(_: &Settings) -> u64 {
    KEY
}

fn channel(name: &str, unit: &str, sample: SampleType, rate: Rate) -> Channel {
    Channel {
        name: name.to_owned(),
        unit: unit.to_owned(),
        sample,
        rate,
    }
}

/// One cylinder, one exhaust mouth, one wall and a channel of each kind, over
/// two cycles of 20 and 21 samples with one knock. `header.points` is left for
/// [`encode`] to fill.
fn tiny() -> Compiled {
    let header = Header {
        engine: "tiny".to_owned(),
        required: Vec::new(),
        sample_rate: 48_000,
        cylinders: 1,
        settings: Settings {
            cell_length: 0.02,
            cfl: 0.8,
            settle_cycles: 8,
            min_cycles: 2,
            seconds: 0.1,
        },
        environment: EnvironmentRecord {
            pressure: 101_325.0,
            temperature: 293.15,
            relative_humidity: 0.5,
        },
        exhaust_mouths: vec![0.002],
        intake_mouths: Vec::new(),
        walls: vec![WallRecord {
            part: "tail".to_owned(),
            silencer: 0,
            branch: 0,
            metal: "mild steel".to_owned(),
            density: 7850.0,
            youngs_modulus: 2.0e11,
            poisson_ratio: 0.29,
            thickness: 0.0015,
            diameter: 0.05,
            length: 0.6,
            area: 0.094,
            along: 1.2,
        }],
        channels: vec![
            channel(
                "exhaust0.volume_flow",
                "m^3/s",
                SampleType::F32,
                Rate::Angle,
            ),
            channel("cylinder0.pressure", "Pa", SampleType::I16, Rate::Angle),
            channel("exhaust0.density", "kg/m^3", SampleType::F32, Rate::Fixed64),
            channel("rpm", "rpm", SampleType::F32, Rate::Cycle),
        ],
        points: Vec::new(),
    };
    let point = Point {
        rpm: 3000.0,
        throttle: 0.75,
        n: vec![20, 21],
        knocks: vec![Knock {
            cycle: 1,
            sample: 5,
            cylinder: 0,
            intensity: 0.25,
        }],
        channels: vec![
            Samples::F32((0..41).map(|i| i as f32 * 0.5 - 3.0).collect()),
            Samples::I16 {
                codes: (0..41).map(|i| i * 700 - 14_000).collect(),
                scale: 125.0,
                zero: 2.0e6,
            },
            Samples::F32((0..128).map(|i| 1.0 + i as f32 / 256.0).collect()),
            Samples::F32(vec![2990.0, 3010.0]),
        ],
    };
    Compiled {
        header,
        points: vec![point],
    }
}

/// Bytes of the point block of [`tiny`].
const TINY_BLOCK: u64 = 2 * 4 + 4 + 16 + 41 * 4 + 41 * 2 + 128 * 4 + 2 * 4;

/// A file in the temporary directory, removed again when dropped.
struct TempFile(std::path::PathBuf);

impl TempFile {
    fn new(name: &str, bytes: &[u8]) -> Self {
        let path =
            std::env::temp_dir().join(format!("compiled-{}-{name}.engc", std::process::id()));
        std::fs::write(&path, bytes).unwrap();
        Self(path)
    }
}

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

#[test]
fn a_fresh_file_reads_back() {
    let written = tiny();
    let bytes = encode(&written, KEY).unwrap();
    let mut wanted = written.clone();
    wanted.header.points = vec![PointEntry {
        rpm: 3000.0,
        throttle: 0.75,
        cycles: 2,
        offset: 0,
        length: TINY_BLOCK,
        scale: vec![1.0, 125.0, 1.0, 1.0],
        zero: vec![0.0, 2.0e6, 0.0, 0.0],
    }];
    assert_eq!(decode(&bytes, k).unwrap(), wanted);
    assert_eq!(decode(&bytes, |_| KEY + 1), Err(FormatError::Stale));
    // The settings the key is asked about are the file's own.
    let by_settings = |s: &Settings| {
        if *s == written.header.settings {
            KEY
        } else {
            0
        }
    };
    assert_eq!(decode(&bytes, by_settings).unwrap(), wanted);

    // A second point lies straight after the first.
    let mut two = tiny();
    two.points.push(two.points[0].clone());
    two.points[1].rpm = 4000.0;
    let back = decode(&encode(&two, KEY).unwrap(), k).unwrap();
    assert_eq!(back.points, two.points);
    assert_eq!(back.header.points[1].offset, TINY_BLOCK);
}

#[test]
fn the_bytes_are_laid_out_as_documented() {
    let mut block = Vec::new();
    // n of each cycle, the knock count, then the knock.
    for v in [20u32, 21, 1, 1, 5, 0] {
        block.extend(v.to_le_bytes());
    }
    block.extend(0.25f32.to_le_bytes());
    for i in 0..41 {
        block.extend((i as f32 * 0.5 - 3.0).to_le_bytes());
    }
    for i in 0..41i16 {
        block.extend((i * 700 - 14_000).to_le_bytes());
    }
    for i in 0..128 {
        block.extend((1.0 + i as f32 / 256.0).to_le_bytes());
    }
    block.extend(2990.0f32.to_le_bytes());
    block.extend(3010.0f32.to_le_bytes());

    let bytes = encode(&tiny(), KEY).unwrap();
    let header_len = bytes.len() - 40 - block.len();
    let (text, payload) = bytes[40..].split_at(header_len);
    assert_eq!(payload, block);
    let header: Header = toml::from_str(std::str::from_utf8(text).unwrap()).unwrap();
    assert_eq!(header.points[0].length, block.len() as u64);

    let mut head = Vec::new();
    head.extend(b"ENGC");
    head.extend(1u32.to_le_bytes());
    head.extend(KEY.to_le_bytes());
    head.extend((header_len as u32).to_le_bytes());
    head.extend(0u32.to_le_bytes());
    head.extend((block.len() as u64).to_le_bytes());
    // FNV-1a 64 of everything but the checksum itself.
    let mut sum = 0xcbf2_9ce4_8422_2325u64;
    for &b in head.iter().chain(text).chain(payload) {
        sum = (sum ^ u64::from(b)).wrapping_mul(0x100_0000_01b3);
    }
    head.extend(sum.to_le_bytes());
    assert_eq!(&bytes[..40], head);
}

#[test]
fn unknown_keys_and_channels_are_kept_out_of_the_way() {
    let mut written = tiny();
    written
        .header
        .channels
        .push(channel("future.x", "?", SampleType::F32, Rate::Cycle));
    written.points[0]
        .channels
        .push(Samples::F32(vec![8.0, 9.0]));
    let plain = encode(&written, KEY).unwrap();

    // A key this reader has never heard of, before the header's own.
    let extra = b"future_key = 3\n";
    let mut bytes = plain[..40].to_vec();
    let header_len = u32::from_le_bytes(plain[16..20].try_into().unwrap());
    bytes[16..20].copy_from_slice(&(header_len + extra.len() as u32).to_le_bytes());
    bytes.extend(extra);
    bytes.extend(&plain[40..]);
    seal(&mut bytes);

    let back = decode(&bytes, k).unwrap();
    assert_eq!(back.header.channels, written.header.channels);
    assert_eq!(back.points, written.points);
}

#[test]
fn i16_comes_back_within_half_a_step() {
    let x: Vec<f64> = (0..1000)
        .map(|k| 1e5 * (0.0137 * k as f64).sin() + 2e3)
        .collect();
    let max = x.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min = x.iter().copied().fold(f64::INFINITY, f64::min);
    let q = Samples::quantise(&x).unwrap();
    let Samples::I16 { scale, .. } = q else {
        panic!("not i16");
    };
    assert_eq!(scale, (max - min) / 65_534.0);
    assert_eq!(q.len(), x.len());
    for (i, v) in x.iter().enumerate() {
        assert!((q.value(i) - v).abs() <= 0.5 * scale * (1.0 + 1e-9), "{i}");
    }

    let flat = Samples::quantise(&[101_325.3; 5]).unwrap();
    assert!((0..flat.len()).all(|i| flat.value(i) == 101_325.3));
    assert!(matches!(
        Samples::quantise(&[0.0, f64::NAN]),
        Err(FormatError::Limit(_))
    ));
}

#[test]
fn f32_comes_back_bit_for_bit() {
    let x = [0.0f32, -0.0, 1e-40, 1.5, -3.25e7];
    let mut written = tiny();
    written.header.channels = vec![channel("x", "", SampleType::F32, Rate::Cycle)];
    written.points[0].n = vec![16; x.len()];
    written.points[0].knocks.clear();
    written.points[0].channels = vec![Samples::F32(x.to_vec())];
    let file = TempFile::new("bits", &encode(&written, KEY).unwrap());

    let back = read(&file.0, k).unwrap();
    let Samples::F32(y) = &back.points[0].channels[0] else {
        panic!("not f32");
    };
    let bits = |x: &[f32]| x.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(y), bits(&x));
}
