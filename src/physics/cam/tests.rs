use super::*;
use crate::bench::EnginePreset;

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
