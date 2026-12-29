//! The compiled engine file: what it holds comes back as it went in, and a
//! file that is stale, damaged or absurd is refused.

use rust_engine_sim::audio::listening::{Listening, ListeningPosition};
use rust_engine_sim::audio::propagation::SourceOverride;
use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::compiled::format::*;
use rust_engine_sim::compiled::key::{key, key_with, FINGERPRINT};
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::plumbing::{PipeSection, Section, Silencer};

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
            settle_seconds: 0.0,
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
    head.extend(2u32.to_le_bytes());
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

/// The length of the header's text.
fn header_len(bytes: &[u8]) -> usize {
    u32::from_le_bytes(bytes[16..20].try_into().unwrap()) as usize
}

/// `bytes` with `patch` written at `at` and the checksum made to match.
fn patched(bytes: &[u8], at: usize, patch: &[u8]) -> Vec<u8> {
    let mut out = bytes.to_vec();
    out[at..at + patch.len()].copy_from_slice(patch);
    seal(&mut out);
    out
}

/// `bytes` with its header changed by `change`, sealed again.
fn with_header(bytes: &[u8], change: impl FnOnce(&mut Header)) -> Vec<u8> {
    let payload = 40 + header_len(bytes);
    let text = std::str::from_utf8(&bytes[40..payload]).unwrap();
    let mut header: Header = toml::from_str(text).unwrap();
    change(&mut header);
    let text = toml::to_string(&header).unwrap();
    let mut out = bytes[..40].to_vec();
    out[16..20].copy_from_slice(&(text.len() as u32).to_le_bytes());
    out.extend(text.as_bytes());
    out.extend(&bytes[payload..]);
    seal(&mut out);
    out
}

#[test]
fn a_wrong_version_or_unknown_feature_is_refused() {
    let bytes = encode(&tiny(), KEY).unwrap();
    let next = FORMAT_VERSION + 1;
    let newer = patched(&bytes, 4, &next.to_le_bytes());
    assert_eq!(decode(&newer, k), Err(FormatError::Version(next)));
    // A file from before the settings had `settle_seconds`.
    let older = patched(&bytes, 4, &1u32.to_le_bytes());
    assert_eq!(decode(&older, k), Err(FormatError::Version(1)));
    let needy = with_header(&bytes, |h| h.required = vec!["x".to_owned()]);
    assert_eq!(decode(&needy, k), Err(FormatError::Feature("x".to_owned())));
}

#[test]
fn a_truncated_file_is_refused() {
    let bytes = encode(&tiny(), KEY).unwrap();
    for length in [0, 39, 40, bytes.len() / 2, bytes.len() - 1] {
        assert_eq!(
            decode(&bytes[..length], k),
            Err(FormatError::Truncated),
            "{length} bytes"
        );
    }
}

#[test]
fn a_flipped_byte_is_refused() {
    let bytes = encode(&tiny(), KEY).unwrap();
    // The key, the header's first byte and the payload's last: without the
    // checksum these would be read as stale, a bad header and a good file.
    for at in [8, 40, bytes.len() - 1] {
        let mut damaged = bytes.clone();
        damaged[at] ^= 0x01;
        assert_eq!(decode(&damaged, k), Err(FormatError::Checksum), "byte {at}");
        let file = TempFile::new("flipped", &damaged);
        assert_eq!(read(&file.0, k), Err(FormatError::Checksum), "byte {at}");
    }
}

#[test]
fn absurd_counts_are_refused() {
    let bytes = encode(&tiny(), KEY).unwrap();
    let payload = 40 + header_len(&bytes);
    let max = u32::MAX.to_le_bytes();
    let mut two = tiny();
    two.points.push(two.points[0].clone());
    let two = encode(&two, KEY).unwrap();

    use FormatError::{Limit, Truncated};
    let cases = [
        ("header_len", patched(&bytes, 16, &max), Truncated),
        ("payload_len", patched(&bytes, 24, &[0xff; 8]), Truncated),
        (
            "reserved",
            patched(&bytes, 20, &1u32.to_le_bytes()),
            Limit("reserved word that is not zero"),
        ),
        (
            "cycles",
            with_header(&bytes, |h| h.points[0].cycles = 4_000_000_000),
            Limit("cycles"),
        ),
        (
            "samples in a cycle",
            patched(&bytes, payload, &max),
            Limit("samples per cycle"),
        ),
        (
            "knock count",
            patched(&bytes, payload + 8, &max),
            Limit("knock count"),
        ),
        (
            "offset",
            with_header(&bytes, |h| h.points[0].offset = 1),
            Limit("point offset"),
        ),
        (
            "length against the payload",
            with_header(&bytes, |h| h.points[0].length += 1),
            Limit("point lengths against the payload"),
        ),
        (
            "length against the block",
            with_header(&two, |h| {
                h.points[0].length += 1;
                h.points[1].offset += 1;
                h.points[1].length -= 1;
            }),
            Limit("point length"),
        ),
        (
            "channel name",
            with_header(&bytes, |h| {
                h.channels[3].name = h.channels[0].name.clone();
            }),
            Limit("duplicate channel name"),
        ),
    ];
    for (what, file, wanted) in cases {
        assert_eq!(decode(&file, k), Err(wanted), "{what}");
    }
}

const S65: &str = include_str!("../engines/bmw_s65.toml");

fn s65() -> EnginePreset {
    EnginePreset::from_toml(S65).unwrap()
}

/// The key of `preset` in the default air with [`tiny`]'s settings.
fn key_of(preset: &EnginePreset) -> u64 {
    key(preset, &Environment::default(), &tiny().header.settings)
}

#[test]
fn a_comment_only_engine_change_keeps_the_key() {
    let text = format!("# tuned by ear\n{}", S65.replace("\r\n", "\n")).replace('\n', "\r\n");
    let edited = EnginePreset::from_toml(&text).unwrap();
    assert_eq!(key_of(&edited), key_of(&s65()));
}

#[test]
fn a_changed_engine_value_is_stale() {
    assert_eq!(S65.matches("bore = 0.092").count(), 1);
    let bored = EnginePreset::from_toml(&S65.replace("bore = 0.092", "bore = 0.093")).unwrap();
    assert_ne!(key_of(&bored), key_of(&s65()));

    let (env, preset) = (Environment::default(), s65());
    let bytes = encode(&tiny(), key_of(&preset)).unwrap();
    assert!(decode(&bytes, |s| key(&preset, &env, s)).is_ok());
    assert_eq!(
        decode(&bytes, |s| key(&bored, &env, s)),
        Err(FormatError::Stale)
    );
}

#[test]
fn a_changed_environment_or_setting_is_stale() {
    let (preset, settings) = (s65(), tiny().header.settings);
    let env = Environment::default();
    let base = key(&preset, &env, &settings);

    let warmer = Environment {
        temperature: env.temperature + 1.0,
        ..env
    };
    assert_ne!(key(&preset, &warmer, &settings), base);

    assert_eq!(settings.cell_length, 0.02);
    let finer = Settings {
        cell_length: 0.01,
        ..settings
    };
    assert_ne!(key(&preset, &env, &finer), base);

    assert_eq!(settings.settle_seconds, 0.0);
    let longer = Settings {
        settle_seconds: 2.0,
        ..settings
    };
    assert_ne!(key(&preset, &env, &longer), base);
}

#[test]
fn a_changed_fingerprint_is_stale() {
    let (preset, env, settings) = (s65(), Environment::default(), tiny().header.settings);
    let of = |fingerprint: &str| key_with(fingerprint, &preset, &env, &settings);
    let base = of("s65 rpm 4.000e3\n");
    assert_ne!(of("s65 rpm 4.001e3\n"), base);
    assert_eq!(of("# a note\n\n  s65 rpm 4.000e3  \r\n"), base);
    assert_eq!(of(FINGERPRINT), key_of(&preset));
}

#[test]
fn playback_only_fields_keep_the_key() {
    let base = s65();
    let changed = |change: fn(&mut EnginePreset)| {
        let mut preset = base.clone();
        change(&mut preset);
        key_of(&preset)
    };
    let wanted = key_of(&base);
    let source = changed(|p| {
        let over = SourceOverride {
            area: Some(0.01),
            ..SourceOverride::default()
        };
        p.sources.insert("intake".to_owned(), over);
    });
    assert_eq!(source, wanted, "source override");
    let listening = changed(|p| {
        assert_ne!(p.listening.position, ListeningPosition::Chase);
        p.listening = Listening {
            position: ListeningPosition::Chase,
            ..p.listening.clone()
        };
    });
    assert_eq!(listening, wanted, "listening position");
    assert_eq!(changed(|p| p.note = "another line"), wanted, "note");
    assert_eq!(changed(|p| p.name = "another name"), wanted, "name");
    // Nor what only the mechanical voices and the driveline read.
    assert_eq!(
        changed(|p| p.mechanical.float_rpm = Some(1234.0)),
        wanted,
        "mechanical"
    );
    assert_eq!(changed(|p| p.gearbox.final_drive += 1.0), wanted, "gearbox");
    assert_eq!(
        changed(|p| p.road_load.vehicle_mass += 1.0),
        wanted,
        "road load"
    );
    assert_eq!(
        changed(|p| p.clutch.torque_capacity += 1.0),
        wanted,
        "clutch"
    );
}

/// A pipe of two bends, the second turned `angle_deg` in the plane `plane_deg`.
fn two_bends(angle_deg: f64, plane_deg: Option<f64>) -> PipeSection {
    let bend = |angle_deg, plane_deg| Section::Bend {
        diameter: 0.05,
        radius: 0.1,
        angle_deg,
        plane_deg,
    };
    let sections = vec![bend(45.0, None), bend(angle_deg, plane_deg)];
    PipeSection::from_sections(sections, 600.0).unwrap()
}

#[test]
fn a_bend_plane_keeps_the_key_and_its_angle_does_not() {
    type Place = fn(&mut EnginePreset, PipeSection);
    // Each puts `pipe` last among the pipes of its place.
    let places: [(&str, Place); 9] = [
        ("primaries", |p, pipe| {
            *p.exhaust.primaries.last_mut().unwrap() = pipe;
        }),
        ("secondary", |p, pipe| {
            p.exhaust.secondary = vec![two_bends(20.0, None), pipe];
        }),
        ("silencer", |p, pipe| {
            let first = Silencer::Pipe(two_bends(20.0, None));
            p.exhaust.silencers = vec![first, Silencer::Pipe(pipe)];
        }),
        ("tailpipe", |p, pipe| p.exhaust.tailpipe = pipe),
        ("runners", |p, pipe| {
            *p.intake.runners.last_mut().unwrap() = pipe;
        }),
        ("airbox", |p, pipe| p.intake.airbox = Some(pipe)),
        ("snorkel", |p, pipe| p.intake.snorkel = Some(pipe)),
        ("filter_box", |p, pipe| p.intake.filter_box = Some(pipe)),
        ("tube", |p, pipe| p.intake.tube = Some(pipe)),
    ];
    for (name, place) in places {
        let of = |angle_deg, plane_deg| {
            let mut preset = s65();
            place(&mut preset, two_bends(angle_deg, plane_deg));
            key_of(&preset)
        };
        let base = of(90.0, None);
        assert_eq!(of(90.0, Some(0.0)), base, "{name}: plane 0");
        assert_eq!(of(90.0, Some(90.0)), base, "{name}: plane 90");
        assert_ne!(of(60.0, None), base, "{name}: angle");
    }
}
