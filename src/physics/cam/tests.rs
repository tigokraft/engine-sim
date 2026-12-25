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
