use super::*;

const FS: f32 = 48_000.0;
/// The S65's right tailpipe, taken to the bumper face.
const PIPE: [f32; 3] = [0.45, -2.3125, 0.35];

fn db(x: f32) -> f32 {
    20.0 * x.max(1.0e-9).log10()
}

/// Level of each band at `to`, relative to 1 m of free line [dB].
fn level(body: &CarBody, from: [f32; 3], to: [f32; 3], bounced: bool) -> [f32; 7] {
    let arrivals = body.arrivals(from, to, bounced);
    arrivals.power_sum(1.0).map(db)
}

#[test]
fn a_grazing_line_loses_five_decibels() {
    for second in [0.0, 1.0] {
        for hz in DIFFRACTION_CENTRES_HZ {
            assert!((barrier_loss_db(0.0, 0.5, second, hz) - 5.0).abs() < 1.0e-3);
        }
    }
}

#[test]
fn the_loss_follows_kurze_and_anderson() {
    // N = 1: 5 + 20 log10(2.5066 / tanh 2.5066).
    assert!((barrier_loss_db(1.0, 0.0, 0.0, 1_000.0) - 13.09).abs() < 0.02);
    // N = -0.1: 5 + 20 log10(0.79267 / tan 0.79267).
    assert!((barrier_loss_db(-0.1, 0.0, 0.0, 1_000.0) - 2.86).abs() < 0.02);
    assert_eq!(barrier_loss_db(-0.2, 0.0, 0.0, 1_000.0), 0.0);
    assert_eq!(barrier_loss_db(-5.0, 0.0, 0.0, 1_000.0), 0.0);
    assert_eq!(barrier_loss_db(1.0e3, 0.0, 0.0, 1_000.0), 20.0);
    assert_eq!(barrier_loss_db(1.0e3, 1.0, 1.0, 1_000.0), 25.0);
}

#[test]
fn a_clear_line_far_from_the_body_is_free() {
    let body = CarBody::default();
    assert!(body.arrivals(PIPE, [0.5, -6.0, 1.2], false).is_free());
    assert!(body
        .arrivals([5.0, -2.0, 1.0], [5.0, 2.0, 1.2], false)
        .is_free());
}

#[test]
fn the_level_is_continuous_across_the_shadow_line() {
    let body = CarBody::default();
    let under = [0.0, 1.1, 0.115];
    let grille = [0.0, 2.3125, 0.585];
    // (source, start of the walk, direction of each 2 cm step)
    let walks = [
        (PIPE, [3.0, -4.0, 1.2], [0.0, 0.02, 0.0]),
        (PIPE, [-3.0, -4.0, 1.2], [0.0, 0.02, 0.0]),
        (PIPE, [-5.0, 4.0, 1.2], [0.02, 0.0, 0.0]),
        (PIPE, [0.0, 4.0, 0.3], [0.0, 0.0, 0.02]),
        (under, [3.0, -4.0, 1.2], [0.0, 0.02, 0.0]),
        (grille, [3.0, -4.0, 1.2], [0.0, 0.02, 0.0]),
    ];
    for (from, start, step) in walks {
        for bounced in [false, true] {
            let mut last: Option<[f32; 7]> = None;

            for n in 0..350 {
                let mut to: [f32; 3] = std::array::from_fn(|i| start[i] + n as f32 * step[i]);
                if bounced {
                    to[2] = -to[2];
                }
                let now = level(&body, from, to, bounced);
                if let Some(last) = last {
                    for (band, (a, b)) in last.iter().zip(&now).enumerate() {
                        // At 8 kHz the formula's own slope where it reaches
                        // nothing on the lit side is 1.01 dB a step for an
                        // edge as near the pipe as the bumper's.
                        let limit = if band < 6 { 1.0 } else { 1.05 };
                        assert!(
                            (a - b).abs() < limit,
                            "{from:?} to {to:?} bounced {bounced} band {band}: {a} then {b}"
                        );
                    }
                }
                last = Some(now);
            }
        }
    }
}

#[test]
fn behind_the_car_the_top_is_lost_and_not_the_bottom() {
    let body = CarBody::default();
    let grille = [0.0, 2.3125, 0.585];
    let to = [0.0, -4.0, 1.2];
    let direct = distance(grille, to);
    let kept = body.arrivals(grille, to, false).power_sum(direct);
    assert!(db(kept[0]) < -3.0, "{}", db(kept[0]));
    assert!(db(kept[5]) < db(kept[0]) - 6.0, "{kept:?}");
}

#[test]
fn the_filter_has_the_gains_it_is_given() {
    let body = CarBody::default();
    let mut filter = DiffractionFilter::default();
    let ears = [
        [0.0, 4.0, 1.2],
        [3.0, 1.0, 1.2],
        [1.0, -0.5, 1.2],
        [7.5, 0.0, 1.2],
        [0.0, -3.0, 0.35],
    ];
    let sources = [PIPE, [0.0, 1.1, 0.115], [0.0, 2.3125, 0.585]];
    for from in sources {
        for to in ears {
            for path in body.arrivals(from, to, false).paths() {
                // Below -50 dB a path is as good as absent.
                if path.gain.iter().any(|&g| db(g) < -50.0) {
                    continue;
                }
                filter.set(FS, &path.gain);
                for (band, hz) in DIFFRACTION_CENTRES_HZ.into_iter().enumerate() {
                    let response = db(filter.gain)
                        + filter
                            .shelves
                            .iter()
                            .map(|s| s.magnitude_db(FS, hz))
                            .sum::<f32>();
                    let error = response - db(path.gain[band]);
                    assert!(
                        error.abs() < 1.5,
                        "{from:?} to {to:?} at {hz} Hz: {error} dB off {:?}",
                        path.gain.map(db)
                    );
                }
            }
        }
    }
}

#[test]
fn a_source_under_the_bonnet_is_heard_from_below_and_the_grille() {
    let body = CarBody::default();
    let block = Aperture::new([0.0, 1.1, 0.55], 1.0e-6, [0.0, 0.0, 1.0]);
    let radiators = body.radiators(block, false);
    let points = radiators.points();
    assert_eq!(points.len(), 2);
    assert!(points.iter().all(|p| !body.contains(p.aperture.position)));
    assert!(points[0].aperture.position[2] < body.ground_clearance);
    assert!(points[1].aperture.position[1] > 0.5 * body.length);
    let power: f32 = points.iter().map(|p| p.amplitude * p.amplitude).sum();
    assert!((power - 1.0).abs() < 1.0e-6);
}

#[test]
fn a_tailpipe_keeps_its_place() {
    let body = CarBody::default();
    let pipe = Aperture::new([0.45, -2.3, 0.35], 4.0e-3, [0.0, -1.0, 0.0]);
    let radiators = body.radiators(pipe, true);
    let [point] = radiators.points() else {
        panic!("one point");
    };
    assert_eq!(point.aperture, pipe);
    assert!(!body.contains(point.seen_from));
    assert!((point.seen_from[1] - PIPE[1]).abs() < 1.0e-4);
}
