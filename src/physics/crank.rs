//! The speed of a crank that turns itself.

/// Speed after turning `angle` radians from `speed` [rad/s], with `work` done
/// on the crank by the gas [J] and `resisting_torque` against it [N m], for a
/// rotating inertia `inertia` [kg m^2]. Zero where the crank cannot get that
/// far.
///
/// `I w^2 / 2` changes by `work - resisting_torque * angle`, exactly.
pub fn speed_after(
    speed: f64,
    work: f64,
    resisting_torque: f64,
    angle: f64,
    inertia: f64,
) -> f64 {
    (speed * speed + 2.0 * (work - resisting_torque * angle) / inertia)
        .max(0.0)
        .sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_crank_speeds_up_by_the_work_left_over() {
        // 50 J - 40 Nm * 0.5 rad = 30 J left; w^2 = 10^2 + 2 * 30 / 0.35
        // = 271.428571..., w = 16.475 rad/s.
        assert!((speed_after(10.0, 50.0, 40.0, 0.5, 0.35) - 16.475).abs() < 5e-4);
    }

    #[test]
    fn a_crank_that_cannot_get_that_far_stops() {
        // w^2 = 1 - 2 * 40 * 0.5 / 0.35 < 0.
        assert_eq!(speed_after(1.0, 0.0, 40.0, 0.5, 0.35), 0.0);
    }
}
