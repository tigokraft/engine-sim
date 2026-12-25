use super::*;
use crate::bench::EnginePreset;
use crate::physics::cylinder::deg;

fn file(extra: &str) -> Result<CamPhasing, toml::de::Error> {
    toml::from_str(&format!(
        "intake_range_deg = [72.0, 130.0]\n\
         exhaust_range_deg = [81.0, 129.0]\n\
         slew_deg_per_s = 200.0\n\
         rpm = [1000.0, 3000.0]\n\
         load = [0.3, 0.6]\n{extra}"
    ))
}

#[test]
fn the_map_is_read_between_its_points_and_held_past_them() {
    let cam = file(
        "intake_deg = [[125.0, 125.0], [80.0, 120.0]]\n\
         exhaust_deg = [[125.0, 125.0], [90.0, 100.0]]\n",
    )
    .unwrap();
    let at = |rpm, load| cam.centres(rpm, load).map(f64::to_degrees);
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() + (a[1] - b[1]).abs() < 1e-9;
    assert!(near(at(2000.0, 0.6), [100.0, 95.0]));
    assert!(near(at(1000.0, 0.45), [102.5, 107.5]));
    assert!(near(at(0.0, 0.0), [125.0, 125.0]));
    assert!(near(at(9000.0, 1.5), [120.0, 100.0]));
}

#[test]
fn a_position_outside_its_range_does_not_load() {
    for extra in [
        "intake_deg = [[125.0, 125.0], [71.0, 120.0]]\n\
         exhaust_deg = [[125.0, 125.0], [90.0, 100.0]]\n",
        "intake_deg = [[125.0, 125.0], [80.0, 120.0]]\n\
         exhaust_deg = [[125.0, 130.0], [90.0, 100.0]]\n",
        "intake_deg = [[125.0, 125.0]]\n\
         exhaust_deg = [[125.0, 125.0], [90.0, 100.0]]\n",
    ] {
        assert!(file(extra).is_err(), "{extra}");
    }
}

#[test]
fn an_engine_file_keeps_its_cam_phasing_and_refuses_a_park_outside_it() {
    let mut preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
    preset.cam_phasing = Some(
        file(
            "intake_deg = [[125.0, 125.0], [80.0, 120.0]]\n\
             exhaust_deg = [[125.0, 125.0], [90.0, 100.0]]\n",
        )
        .unwrap(),
    );
    let text = preset.to_toml().unwrap();
    let back = EnginePreset::from_toml(&text).unwrap();
    assert_eq!(back.cam_phasing, preset.cam_phasing);
    preset.model.valves.intake.open_angle += 40f64.to_radians();
    assert!(EnginePreset::from_toml(&preset.to_toml().unwrap()).is_err());
}

fn centres(valves: &ValveTrain) -> [f64; 2] {
    [valves.intake_centreline(), valves.exhaust_centreline()]
}

#[test]
fn turning_a_cam_shifts_its_lift_curve_by_the_same_angle() {
    let parked = ValveTrain::default().with_aggressiveness(0.4);
    let by = 17f64.to_radians();
    let mut turned = parked;
    let [intake, exhaust] = centres(&parked);
    // Intake later, exhaust earlier: the centres are counted from TDC
    // outwards. The crank is far from both events.
    turn(&mut turned, [intake + by, exhaust + by], 1.0, 5.0);
    for degree in 0..720 {
        let theta = f64::from(degree).to_radians();
        let later = turned.intake.lift(wrap_cycle(theta + by));
        let earlier = turned.exhaust.lift(wrap_cycle(theta - by));
        assert!((later - parked.intake.lift(theta)).abs() < 1e-12);
        assert!((earlier - parked.exhaust.lift(theta)).abs() < 1e-12);
    }
}

/// Crank turning at 2000 rev/min in steps of 100 us, the phasers at 200 deg/s
/// commanded 40 degrees away: each step's movement stays within the slew, the
/// lift changes only by what the flank moves in that, the cams arrive after the
/// 0.2 s it takes, and every cycle meets each acted-on event exactly once.
#[test]
fn the_phaser_keeps_its_slew_rate_and_loses_no_event() {
    let start = centres(&ValveTrain::default());
    let forty = 40f64.to_radians();
    for way in [1.0, -1.0] {
        let mut valves = ValveTrain::default();
        let target = [start[0] + way * forty, start[1] + way * forty];
        let (omega, h) = (2000.0 * std::f64::consts::PI / 30.0, 1e-4);
        let most = 200f64.to_radians() * h;
        let mut theta = 0.0;
        let (mut closings, mut openings, mut cycles) = (0, 0, 0.0);
        let mut arrived = None;
        for step in 0..6000 {
            let before = valves;
            turn(&mut valves, target, most, theta);
            for (old, new) in centres(&before).iter().zip(centres(&valves)) {
                assert!((new - old).abs() <= most * (1.0 + 1e-9));
            }
            // Steepest a raised cosine of this lift and length gets [m/rad].
            let flank = std::f64::consts::PI * 0.010 / 240f64.to_radians();
            let jump = valves.intake.lift(theta) - before.intake.lift(theta);
            assert!(jump.abs() <= flank * most * 1.001);
            let end = theta + omega * h;
            let reached = |target: f64| {
                let ahead = wrap_cycle(target - theta);
                ahead > 0.0 && ahead <= omega * h
            };
            closings += u32::from(reached(valves.intake.close_angle()));
            openings += u32::from(reached(valves.exhaust.open_angle));
            theta = wrap_cycle(end);
            cycles += omega * h / CYCLE_ANGLE;
            let there = centres(&valves)
                .iter()
                .zip(target)
                .all(|(a, b)| (a - b).abs() < 1e-9);
            if there && arrived.is_none() {
                arrived = Some(f64::from(step + 1) * h);
            }
        }
        let arrived = arrived.expect("never arrived");
        assert!((arrived - 0.2).abs() < 0.001, "{arrived}");
        // Ten cycles: one of each event a cycle, give or take the ends.
        assert!((f64::from(closings) - cycles).abs() < 1.0, "{closings}");
        assert!((f64::from(openings) - cycles).abs() < 1.0, "{openings}");
    }
}

fn switch(extra: &str) -> Result<CamSwitch, toml::de::Error> {
    toml::from_str(&format!(
        "engage_rpm = 6000.0\nrelease_rpm = 5600.0\n{extra}"
    ))
}

/// Longer, taller lobes than the default train's, on other centres.
fn high_lobes() -> CamSwitch {
    switch(
        "intake_high = { open_deg = 690.0, duration_deg = 290.0, lift = 0.012 }\n\
         exhaust_high = { open_deg = 470.0, duration_deg = 280.0, lift = 0.011 }\n",
    )
    .unwrap()
}

#[test]
fn a_side_changes_lobe_only_while_both_lobes_are_shut() {
    let low = ValveTrain::default();
    let mut fitted = Switching::new(&high_lobes(), low);
    let high = high_lobes().high(low);
    for (from, on) in [(low, false), (high, true)] {
        fitted.commanded = !on;
        let mut changed = [0, 0];
        for degree in 0..720 {
            let theta = deg(f64::from(degree));
            let (mut valves, mut on_high) = (from, [on; 2]);
            fitted.change(&mut valves, &mut on_high, theta);
            let target = if on { low } else { high };
            let sides = [
                (from.intake, valves.intake, on_high[0], target.intake),
                (from.exhaust, valves.exhaust, on_high[1], target.exhaust),
            ];
            for (side, (before, after, now, wanted)) in sides.into_iter().enumerate() {
                if now == on {
                    assert_eq!(before, after);
                } else {
                    assert_eq!(before.lift(theta), 0.0, "{degree}");
                    assert_eq!(after.lift(theta), 0.0, "{degree}");
                    assert!((after.duration - wanted.duration).abs() < 1e-12, "{degree}");
                    assert!((after.max_lift - wanted.max_lift).abs() < 1e-12, "{degree}");
                    assert!((after.open_angle - wanted.open_angle).abs() < 1e-12, "{degree}");
                    assert_eq!(after.count, before.count);
                    assert_eq!(after.diameter, before.diameter);
                    assert_eq!(after.discharge_coefficient, before.discharge_coefficient);
                    assert_eq!(after.ramp_fraction, before.ramp_fraction);
                    changed[side] += 1;
                }
            }
        }
        // The high lobe covers the low one on both sides, so the pin slides
        // wherever the high one is shut, short of its two edges.
        assert_eq!(changed, [720 - 290 - 1, 720 - 280 - 1]);
    }
}

#[test]
fn the_command_holds_between_release_and_engage() {
    let mut fitted = Switching::new(&high_lobes(), ValveTrain::default());
    let mut at = |rpm| {
        fitted.command(rpm);
        fitted.commanded
    };
    for rpm in [1000.0, 5600.0, 5800.0, 6000.0] {
        assert!(!at(rpm), "{rpm}");
    }
    assert!(at(6001.0));
    for rpm in [6000.0, 5800.0, 5600.0] {
        assert!(at(rpm), "{rpm}");
    }
    assert!(!at(5599.0));
    for rpm in [5600.0, 5800.0, 6000.0] {
        assert!(!at(rpm), "{rpm}");
    }
}

#[test]
fn a_switch_that_cannot_work_does_not_load() {
    let lobe = "intake_high = { open_deg = 700.0, duration_deg = 280.0, lift = 0.012 }\n";
    assert!(switch(lobe).is_ok());
    assert!(switch("").is_err());
    for (key, value) in [
        ("duration_deg = 280.0", "duration_deg = 0.0"),
        ("duration_deg = 280.0", "duration_deg = 720.0"),
        ("duration_deg = 280.0", "duration_deg = nan"),
        ("lift = 0.012", "lift = 0.0"),
        ("lift = 0.012", "lift = inf"),
        ("open_deg = 700.0", "open_deg = nan"),
        ("lift = 0.012", "lift = 0.012, ramp = 0.3"),
    ] {
        assert!(switch(&lobe.replace(key, value)).is_err(), "{value}");
    }
    for (engage, release) in [
        ("6000.0", "6000.0"),
        ("6000.0", "6100.0"),
        ("inf", "5000.0"),
        ("6000.0", "0.0"),
        ("6000.0", "nan"),
    ] {
        let text = format!("engage_rpm = {engage}\nrelease_rpm = {release}\n{lobe}");
        assert!(toml::from_str::<CamSwitch>(&text).is_err(), "{text}");
    }
}

/// The default train's lobes are 240 degrees: a high one that is open all the
/// rest of the cycle leaves the pin no moment to slide.
#[test]
fn lobes_that_are_never_both_shut_are_refused() {
    let with = |open: f64, duration: f64| {
        switch(&format!(
            "intake_high = {{ open_deg = {open}, duration_deg = {duration}, lift = 0.01 }}\n"
        ))
        .unwrap()
        .check(ValveTrain::default())
    };
    // The low intake is open from 700 to 220.
    assert!(with(220.0, 480.0).is_err());
    assert!(with(200.0, 520.0).is_err());
    assert!(with(100.0, 700.0).is_err());
    assert!(with(219.0, 479.0).is_ok());
    assert!(with(300.0, 200.0).is_err());
    assert!(with(230.0, 460.0).is_err());
    assert!(with(210.0, 200.0).is_ok());
    assert!(with(500.0, 210.0).is_ok());
    assert!(with(230.0, 480.0).is_ok());
    assert!(with(690.0, 710.0).is_ok());
    assert!(with(700.0, 240.0).is_ok());
}

#[test]
fn an_engine_file_keeps_its_cam_switch_and_refuses_one_it_cannot_make() {
    let mut preset = EnginePreset::from_file("engines/bmw_s65.toml").unwrap();
    let plain = preset.to_toml().unwrap();
    assert!(!plain.contains("cam_switch"));
    for extra in [
        "",
        "exhaust_high = { open_deg = 470.0, duration_deg = 280.0, lift = 0.012 }\n",
    ] {
        preset.cam_switch = Some(
            switch(&format!(
                "intake_high = {{ open_deg = 690.0, duration_deg = 290.0, lift = 0.012 }}\n{extra}"
            ))
            .unwrap(),
        );
        let text = preset.to_toml().unwrap();
        let back = EnginePreset::from_toml(&text).unwrap();
        assert_eq!(back.cam_switch, preset.cam_switch);
        assert!(back.block(Default::default()).switching.is_some());
    }
    let text = preset.to_toml().unwrap();
    for (from, to) in [
        ("release_rpm = 5600.0", "release_rpm = 6000.0"),
        ("release_rpm = 5600.0", "release_rpm = -1.0"),
        ("duration_deg = 290.0", "duration_deg = 720.0"),
        // Open from where the low lobe closes to where it opens again.
        (
            "open_deg = 690.0\nduration_deg = 290.0",
            "open_deg = 243.0\nduration_deg = 464.0",
        ),
        ("release_rpm = 5600.0", "release_rpm = 5600.0\nload = 0.5"),
    ] {
        let spoilt = text.replace(from, to);
        assert_ne!(spoilt, text, "{from}");
        assert!(EnginePreset::from_toml(&spoilt).is_err(), "{to}");
    }
}
