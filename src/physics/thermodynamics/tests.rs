use super::*;
use crate::bench::EnginePreset;

fn approx(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "expected {b}, got {a} (tol {tol})");
}

fn rpm_to_omega(rpm: f64) -> f64 {
    rpm * 2.0 * PI / 60.0
}

/// A sealed cylinder: no valves, no fuel, no wall loss. Pure compression.
fn adiabatic_model() -> CylinderModel {
    let mut m = CylinderModel::default();
    m.heat.scaling = 0.0;
    m.valves.intake.duration = 0.0;
    m.valves.exhaust.duration = 0.0;
    if let Some(wiebe) = m.combustion.spark_mut() {
        wiebe.combustion_efficiency = 0.0;
    }
    m
}

/// Temperature after a reversible adiabatic change of the unburned charge from
/// `t0`, with `volume_ratio = v0 / v1` [K].
///
/// Solves `integral(t0..t) cv(T)/T dT = R ln(v0 / v1)` by Simpson quadrature
/// and bisection, so it shares nothing with the RK4 solver but `cv` and `R`.
fn isentrope_temperature(mixture: &GasMixture, t0: f64, volume_ratio: f64) -> f64 {
    let entropy = |t: f64| {
        const PANELS: usize = 2_000;
        let h = (t - t0) / PANELS as f64;
        let f = |i: usize| {
            let temperature = t0 + i as f64 * h;
            mixture.cv(temperature, 0.0) / temperature
        };
        let inner: f64 = (1..PANELS)
            .map(|i| f(i) * if i % 2 == 1 { 4.0 } else { 2.0 })
            .sum();
        (f(0) + inner + f(PANELS)) * h / 3.0
    };
    let target = mixture.r(0.0) * volume_ratio.ln();
    let (mut lo, mut hi) = (t0, 4.0 * t0);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if entropy(mid) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

#[test]
fn wiebe_runs_from_zero_to_almost_one_over_its_duration() {
    let w = WiebeProfile::default();
    approx(w.burned_fraction(w.spark_angle), 0.0, 1e-12);
    // a = 5 leaves exp(-5) ~ 0.67 % unburned at the end of the duration.
    let end = w.burned_fraction(w.spark_angle + w.duration * 0.999_999);
    approx(end, 1.0 - (-5.0f64).exp(), 1e-4);
    assert!(w.dburned_dtheta(w.spark_angle - deg(1.0)) == 0.0);
    assert!(w.dburned_dtheta(w.spark_angle + w.duration + deg(1.0)) == 0.0);
}

#[test]
fn wiebe_rate_integrates_back_to_the_wiebe_profile() {
    let w = WiebeProfile::default();
    let steps = 20_000;
    let h = w.duration / steps as f64;
    let mut x = 0.0;
    for i in 0..steps {
        // Midpoint rule: second order, plenty for a 1e-6 check.
        x += w.dburned_dtheta(w.spark_angle + (i as f64 + 0.5) * h) * h;
    }
    approx(
        x,
        w.burned_fraction(w.spark_angle + w.duration * 0.999_999),
        1e-6,
    );
}

#[test]
fn wiebe_rate_peaks_inside_the_burn_window() {
    let w = WiebeProfile::default();
    let mut peak_u = 0.0;
    let mut peak = 0.0;
    for i in 0..=1000 {
        let u = i as f64 / 1000.0;
        let rate = w.dburned_dtheta(w.spark_angle + u * w.duration);
        if rate > peak {
            peak = rate;
            peak_u = u;
        }
    }
    // n = 2 puts the peak burn rate a bit past mid-burn.
    assert!(
        (0.4..0.8).contains(&peak_u),
        "peak burn rate at u = {peak_u}, expected mid-burn"
    );
}

#[test]
fn a_stock_ramp_reproduces_the_raised_cosine_it_replaced() {
    // The neutrality proof for the profile parameter. Every preset in the
    // catalogue ships the default ramp, so the lift curve they were
    // measured on has to come back out of the new two-flank form
    // unchanged, or the catalogue has been quietly re-cammed.
    //
    // The opening flank is exact: at a half ramp the flank angle is
    // `PI / 0.5 * u`, and dividing by a half is exact, so it is the same
    // `2 PI u` the single raised cosine used. The closing flank reflects
    // about the peak and asks for the cosine of `2 PI (1 - u)` instead,
    // which is the same angle to the mathematics and a different one to
    // the last bit of an f64 — hence a tolerance of a few ulp rather than
    // an equality, on the closing half only.
    let v = ValveEvent::new(deg(700.0), deg(240.0), 0.010, 0.037, 0.65);
    assert_eq!(v.ramp_fraction, RAISED_COSINE_RAMP);
    for step in 0..=240 {
        let theta = deg(700.0) + deg(step as f64);
        // The pre-change formula, phase arithmetic and all.
        let phase = wrap_cycle(theta - v.open_angle);
        let u = phase / v.duration;
        let raised_cosine = if u >= 1.0 {
            0.0
        } else {
            0.5 * 0.010 * (1.0 - (2.0 * PI * u).cos())
        };
        let lift = v.lift(theta);
        if u <= 0.5 {
            assert_eq!(
                lift, raised_cosine,
                "lift moved at {step} deg into the event"
            );
        } else {
            assert!(
                (lift - raised_cosine).abs() <= 8.0 * f64::EPSILON * 0.010,
                "lift moved at {step} deg into the event: {lift:e} against {raised_cosine:e}"
            );
        }
    }
    approx(v.ramp_rate(), 1.0, 0.0);
}

#[test]
fn an_aggressive_ramp_opens_faster_and_flows_more_for_the_same_duration() {
    let stock = ValveTrain::default();
    let roller = stock.with_aggressiveness(1.0);

    // Same card: same timing, same duration, same lift.
    assert_eq!(roller.intake.open_angle, stock.intake.open_angle);
    assert_eq!(roller.intake.duration, stock.intake.duration);
    assert_eq!(roller.intake.max_lift, stock.intake.max_lift);
    assert_eq!(roller.overlap(), stock.overlap());

    // Different lobe: it comes off the seat over three times as fast.
    let ratio = roller.intake.ramp_rate() / stock.intake.ramp_rate();
    assert!(
        (3.0..3.6).contains(&ratio),
        "the fastest flank should be a bit over three times the raised \
         cosine\'s peak velocity, got {ratio:.2}"
    );

    // And it is up sooner, so there is more area under the curve. Sampled
    // rather than integrated analytically because the flow the solver sees
    // is the effective area, curtain cap and all.
    let area = |v: &ValveEvent| -> f64 {
        (0..2_400)
            .map(|i| v.effective_area(v.open_angle + v.duration * i as f64 / 2_400.0))
            .sum::<f64>()
    };
    assert!(
        area(&roller.intake) > area(&stock.intake) * 1.10,
        "a faster flank must flow measurably more over the same duration: \
         {:.6} against {:.6}",
        area(&roller.intake),
        area(&stock.intake)
    );

    // Peak lift is still the peak, not something the dwell exceeded.
    let peak = roller
        .intake
        .lift(roller.intake.open_angle + roller.intake.duration / 2.0);
    approx(peak, stock.intake.max_lift, 1e-15);

    // Round trip through the parameter it was asked for.
    approx(roller.aggressiveness(), 1.0, 1e-12);
    approx(stock.aggressiveness(), 0.0, 1e-12);
}

#[test]
fn flow_function_chokes_at_the_critical_pressure_ratio() {
    let g = 1.4;
    let critical = (2.0f64 / (g + 1.0)).powf(g / (g - 1.0));
    approx(critical, 0.5283, 1e-4);

    // Continuous across the choke point.
    let just_above = flow_function(critical + 1e-9, g);
    let just_below = flow_function(critical - 1e-9, g);
    approx(just_above, just_below, 1e-6);

    // Flat once choked, and zero with no pressure difference.
    approx(flow_function(0.1, g), flow_function(0.4, g), 1e-12);
    approx(flow_function(1.0, g), 0.0, 1e-12);
    // Monotone rising as the ratio falls to the choke point.
    assert!(flow_function(0.9, g) < flow_function(0.7, g));
    assert!(flow_function(0.7, g) < flow_function(critical, g));
}

#[test]
fn valve_lift_is_smooth_and_closed_outside_its_event() {
    let v = ValveEvent::new(deg(700.0), deg(240.0), 0.010, 0.037, 0.65);
    approx(v.lift(deg(700.0)), 0.0, 1e-15);
    approx(v.lift(v.close_angle() - 1e-9), 0.0, 1e-9);
    approx(v.lift(deg(700.0 + 120.0)), 0.010, 1e-12);
    assert_eq!(v.lift(deg(400.0)), 0.0, "shut mid-power-stroke");
    assert_eq!(v.effective_area(deg(400.0)), 0.0);
    assert!(v.is_open(deg(10.0)), "event wraps through 720 degrees");
    approx(v.close_angle().to_degrees(), 220.0, 1e-9);
}

/// The load-bearing accuracy claim: on a closed, adiabatic, non-reacting
/// cylinder the solver must reproduce `T V^(gamma-1) = const` to well under
/// a Kelvin over a full compression stroke.
#[test]
fn rk4_reproduces_the_isentrope_on_a_sealed_cylinder() {
    let model = adiabatic_model();
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = PI; // BDC, start of compression
    st.cylinder.mass =
        env.pressure * model.geometry.max_volume() / (model.gas.r_unburned * env.temperature);
    st.cylinder.burned_fraction = 0.0;

    let t0 = st.cylinder.temperature;
    let v0 = model.geometry.safe_volume(st.cylinder.theta);

    // 180 degrees of compression at 1 degree a step.
    for _ in 0..180 {
        st = solver.substep(&model, &st, omega, deg(1.0), &ports);
    }

    let v1 = model.geometry.safe_volume(st.cylinder.theta);
    let expected = isentrope_temperature(&model.gas.mixture, t0, v0 / v1);
    approx(st.cylinder.temperature, expected, 0.05);
    // Mass is exactly conserved with both valves shut.
    approx(
        st.cylinder.mass,
        env.pressure * v0 / (model.gas.r_unburned * env.temperature),
        1e-15,
    );
}

/// RK4 is fourth order, so halving the step should cut the error by ~16.
/// An observed order above 3.7 confirms we have not silently dropped to a
/// lower-order scheme in the stage construction.
#[test]
fn rk4_converges_at_fourth_order() {
    let model = adiabatic_model();
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);

    let error_at = |dtheta_deg: f64| -> f64 {
        let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
        st.cylinder.theta = PI;
        let t0 = st.cylinder.temperature;
        let v0 = model.geometry.safe_volume(st.cylinder.theta);
        let steps = (180.0 / dtheta_deg).round() as usize;
        for _ in 0..steps {
            st = solver.substep(&model, &st, omega, deg(dtheta_deg), &ports);
        }
        let v1 = model.geometry.safe_volume(st.cylinder.theta);
        let exact = isentrope_temperature(&model.gas.mixture, t0, v0 / v1);
        (st.cylinder.temperature - exact).abs()
    };

    let errors = [4.0, 2.0, 1.0].map(error_at);
    for pair in errors.windows(2) {
        let order = (pair[0] / pair[1]).log2();
        assert!(
            order > 3.7,
            "expected 4th order convergence, got {order:.2} from errors {errors:?} K"
        );
    }
}

#[test]
fn combustion_raises_pressure_and_temperature() {
    let model = CylinderModel::default();
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);

    // Trap a fresh charge at BDC and run the real compression-and-burn path
    // rather than dropping a burn onto a cold cylinder mid-stroke.
    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = PI;
    st.cylinder.mass =
        env.pressure * model.geometry.max_volume() / (model.gas.r_unburned * env.temperature);
    st.latch = CycleLatch {
        fuel_mass: model.trapped_fuel_mass(st.cylinder.mass, 0.0),
        dilution: 0.0,
        pressure: env.pressure,
        temperature: env.temperature,
        volume: model.geometry.max_volume(),
        gamma: model.gas.gamma_unburned,
        autoignition: None,
        burn: None,
    };

    let before = st.cylinder.pressure(&model.geometry, &model.gas);
    // 180 degrees BDC to TDC, then 80 more to finish the burn.
    for _ in 0..260 {
        st = solver.substep(&model, &st, omega, deg(1.0), &ports);
    }
    let after = st.cylinder.pressure(&model.geometry, &model.gas);

    assert!(
        after > before * 10.0,
        "burn produced no pressure rise: {before} -> {after}"
    );
    assert!(
        st.cylinder.burned_fraction > 0.99,
        "burn did not complete: x_b = {}",
        st.cylinder.burned_fraction
    );
    assert!(
        (1500.0..4000.0).contains(&st.cylinder.temperature),
        "unphysical peak temperature {}",
        st.cylinder.temperature
    );
}

#[test]
fn trailing_plug_fires_second_and_smaller() {
    let two_plug = TwoPlugCombustion::new(WiebeProfile::default(), deg(12.0), 0.35);
    assert!(
        two_plug.trailing_delay() > 0.0,
        "the trailing plug must fire after the leading one"
    );
    assert!(
        two_plug.trailing_share < 0.5,
        "the trailing plug must account for less of the charge than the leading one"
    );
}

/// Runs a compression-and-burn cycle on a two-plug model, returning the
/// pressure trace from BDC through the end of both burns.
fn two_plug_pressure_trace(combustion: HeatRelease) -> Vec<f64> {
    let mut model = CylinderModel::default();
    model.combustion = combustion;
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = PI;
    st.cylinder.mass =
        env.pressure * model.geometry.max_volume() / (model.gas.r_unburned * env.temperature);
    st.latch = CycleLatch {
        fuel_mass: model.trapped_fuel_mass(st.cylinder.mass, 0.0),
        dilution: 0.0,
        pressure: env.pressure,
        temperature: env.temperature,
        volume: model.geometry.max_volume(),
        gamma: model.gas.gamma_unburned,
        autoignition: None,
        burn: None,
    };

    let mut trace = Vec::with_capacity(260);
    for _ in 0..260 {
        st = solver.substep(&model, &st, omega, deg(1.0), &ports);
        trace.push(st.cylinder.pressure(&model.geometry, &model.gas));
    }
    trace
}

#[test]
fn removing_the_trailing_plug_measurably_changes_the_pressure_trace() {
    let leading = WiebeProfile::new(deg(340.0), deg(60.0), 5.0, 2.0, 0.97);
    let with_trailing = TwoPlugCombustion::new(leading, deg(12.0), 0.35);
    let mut without_trailing = with_trailing;
    without_trailing.trailing_share = 0.0;

    let trace_with = two_plug_pressure_trace(HeatRelease::TwoPlug(with_trailing));
    let trace_without = two_plug_pressure_trace(HeatRelease::TwoPlug(without_trailing));

    let peak_with = trace_with.iter().cloned().fold(f64::MIN, f64::max);
    let peak_without = trace_without.iter().cloned().fold(f64::MIN, f64::max);
    assert!(
        (peak_with - peak_without).abs() > 1.0e4,
        "the trailing plug's contribution must measurably move peak pressure: \
         {peak_with:.0} Pa against {peak_without:.0} Pa"
    );

    let max_diff = trace_with
        .iter()
        .zip(trace_without.iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    assert!(
        max_diff > 1.0e4,
        "removing the trailing plug must move the pressure trace itself, not just its peak: \
         {max_diff:.0} Pa max difference"
    );
}

#[test]
fn wall_loss_cools_the_charge_relative_to_adiabatic() {
    let env = Environment::default();
    let omega = rpm_to_omega(3000.0);
    let solver = Rk4Solver::default();

    let run = |scaling: f64| {
        let mut model = adiabatic_model();
        model.heat.scaling = scaling;
        let ports = PortConditions::from_environment(&env, &model.gas);
        let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
        st.cylinder.theta = PI;
        st.cylinder.temperature = 900.0; // well above the 450 K wall
        for _ in 0..180 {
            st = solver.substep(&model, &st, omega, deg(1.0), &ports);
        }
        st.cylinder.temperature
    };

    assert!(run(1.0) < run(0.0), "Woschni loss must cool the charge");
}

#[test]
fn knock_integral_accumulates_faster_on_low_octane_fuel() {
    let hot = KnockModel::default();
    let low = KnockModel {
        octane_number: 80.0,
        ..KnockModel::default()
    };

    let p = 40e5;
    let t = 850.0;
    assert!(
        low.ignition_delay(p, t) < hot.ignition_delay(p, t),
        "lower octane must autoignite sooner"
    );
    // Pressure shortens the delay, temperature shortens it much faster.
    assert!(hot.ignition_delay(80e5, t) < hot.ignition_delay(40e5, t));
    assert!(hot.ignition_delay(p, 1000.0) < hot.ignition_delay(p, 700.0));
    assert!(hot.ignition_delay(p, t).is_finite());
    // Cold end gas is effectively inert, not infinite.
    assert!(hot.ignition_delay(1e5, 300.0).is_finite());
}

/// A charge lit exactly at top dead centre, so the two-stage shape can be
/// looked at on its own without solving a cycle for it.
fn lit_at_tdc(premixed_fraction: f64) -> Autoignition {
    Autoignition {
        angle: deg(360.0),
        delay: 1.0e-3,
        premixed_fraction,
    }
}

#[test]
fn two_stage_burn_spikes_before_it_humps() {
    // The shape the whole stage exists for: a narrow premixed spike a
    // degree or two after ignition, then a broad diffusion hump twenty-odd
    // degrees later. One Wiebe cannot do that, which is why there are two.
    let d = DieselCombustion::default();
    let ign = lit_at_tdc(0.3);
    let step = deg(0.1);
    let samples: Vec<(f64, f64)> = (0..900)
        .map(|i| {
            let phase = i as f64 * step;
            (phase, d.dburned_dtheta(ign.angle + phase, &ign))
        })
        .collect();

    let peaks: Vec<(f64, f64)> = samples
        .windows(3)
        .filter(|w| w[1].1 > w[0].1 && w[1].1 >= w[2].1)
        .map(|w| w[1])
        .collect();
    assert_eq!(
        peaks.len(),
        2,
        "a two-stage release must have two peaks, found {}: {:?}",
        peaks.len(),
        peaks
            .iter()
            .map(|(p, _)| p.to_degrees())
            .collect::<Vec<_>>()
    );

    let (premixed_at, premixed_rate) = peaks[0];
    let (diffusion_at, diffusion_rate) = peaks[1];
    assert!(
        premixed_at < deg(5.0),
        "the premixed spike arrived {:.1} degrees after ignition, not promptly",
        premixed_at.to_degrees()
    );
    assert!(
        diffusion_at > deg(10.0) && diffusion_at < deg(45.0),
        "the diffusion hump landed at {:.1} degrees",
        diffusion_at.to_degrees()
    );
    assert!(
        premixed_rate > 2.0 * diffusion_rate,
        "the spike ({premixed_rate:.2}/rad) is not sharper than the hump \
         ({diffusion_rate:.2}/rad), so it is not a spike"
    );
}

#[test]
fn two_stage_rate_integrates_back_to_its_own_fraction() {
    let d = DieselCombustion::default();
    for f in [0.05, 0.3, 0.6] {
        let ign = lit_at_tdc(f);
        let steps = 40_000;
        let span = d.diffusion_duration.max(d.premixed_duration);
        let h = span / steps as f64;
        let mut x = 0.0;
        for i in 0..steps {
            x += d.dburned_dtheta(ign.angle + (i as f64 + 0.5) * h, &ign) * h;
        }
        // Both stages leave the usual exp(-a) unburned, so the pair does
        // too, whatever the split between them. The tolerance is the
        // quadrature's, not the model's: the spike's form factor is below
        // one, so its rate starts with an infinite slope and the midpoint
        // rule pays for that in the first degree.
        approx(x, 1.0 - (-d.efficiency_parameter).exp(), 1e-3);
        // The fraction the two stages report together is monotone and
        // arrives at the whole charge.
        let mut previous = 0.0;
        for i in 0..=720 {
            let at = d.burned_fraction(ign.angle + i as f64 * deg(0.1), &ign);
            assert!(at >= previous - 1e-12, "burn ran backwards at step {i}");
            previous = at;
        }
        assert!(
            previous > 0.99,
            "the charge never finished burning: {previous}"
        );
    }
}

/// A charge trapped at BDC at a stated pressure and temperature.
fn trapped(geometry: &CylinderGeometry, pressure: f64, temperature: f64) -> CycleLatch {
    CycleLatch {
        fuel_mass: 1.0e-5,
        dilution: 0.0,
        pressure,
        temperature,
        volume: geometry.max_volume(),
        gamma: 1.38,
        autoignition: None,
        burn: None,
    }
}

#[test]
fn ignition_delay_lengthens_on_a_colder_compression() {
    // The whole reason a diesel is hard to start and clatters when it is:
    // the charge has to reach the temperature on its own, and a cylinder
    // that starts colder takes longer to get there. Nothing schedules this.
    let diesel = DieselCombustion::default();
    let geometry = CylinderGeometry::new(0.083, 0.092, 0.147, 18.0);
    let omega = rpm_to_omega(1_500.0);

    let hot = diesel
        .autoignition(&trapped(&geometry, 1.6e5, 330.0), &geometry, omega)
        .expect("a warm charge must light");
    let cold = diesel
        .autoignition(&trapped(&geometry, 1.6e5, 290.0), &geometry, omega)
        .expect("a cool charge must still light on 18:1");

    assert!(
        cold.delay > hot.delay,
        "a colder charge must be slower to light: {:.2} ms against {:.2} ms",
        cold.delay * 1e3,
        hot.delay * 1e3
    );
    assert!(
        cold.angle > hot.angle,
        "a longer delay must also put ignition later in the cycle"
    );
    // And the late one piles up more fuel while it waits, which is the
    // clatter.
    assert!(
        cold.premixed_fraction > hot.premixed_fraction,
        "the colder cycle did not premix more: {:.3} against {:.3}",
        cold.premixed_fraction,
        hot.premixed_fraction
    );
    // A real DI diesel lights within a millisecond or two of the injector.
    assert!(
        (0.2e-3..3.0e-3).contains(&hot.delay),
        "implausible delay: {:.2} ms",
        hot.delay * 1e3
    );
}

#[test]
fn compression_ratio_is_what_makes_a_diesel_light_at_all() {
    let diesel = DieselCombustion::default();
    let omega = rpm_to_omega(1_500.0);
    let squeeze = |ratio: f64| {
        let geometry = CylinderGeometry::new(0.083, 0.092, 0.147, ratio);
        diesel.autoignition(&trapped(&geometry, 1.6e5, 330.0), &geometry, omega)
    };

    let high = squeeze(20.0).expect("20:1 must light");
    let low = squeeze(14.0).expect("14:1 must still light on a warm charge");
    assert!(
        low.delay > high.delay,
        "less squeeze must mean a longer wait: {:.2} ms against {:.2} ms",
        low.delay * 1e3,
        high.delay * 1e3
    );
    // A petrol engine's squeeze cannot light diesel at all, which is why
    // one has no injectors in it.
    assert!(
        squeeze(9.0).is_none(),
        "9:1 compression lit a diesel charge, which no engine has ever done"
    );
}

#[test]
fn the_latch_solves_ignition_only_on_a_compression_engine() {
    let env = Environment::default();
    let omega = rpm_to_omega(1_500.0);
    let mut model = CylinderModel {
        geometry: CylinderGeometry::new(0.083, 0.092, 0.147, 18.0),
        ..CylinderModel::default()
    };
    let mut cylinder =
        CylinderState::at_ambient(&model.geometry, &model.gas, env.pressure, env.temperature);
    cylinder.theta = PI;
    cylinder.mass =
        env.pressure * model.geometry.max_volume() / (model.gas.r_unburned * env.temperature);

    assert!(
        model.latch(&cylinder, omega).autoignition.is_none(),
        "a spark engine has nothing to autoignite"
    );

    model.combustion = HeatRelease::Compression(DieselCombustion::default());
    let latch = model.latch(&cylinder, omega);
    let ignition = latch.autoignition.expect("the diesel charge must light");
    assert!(ignition.angle > model.combustion.commanded_angle());
    // And with the fuel cut there is no spray to light, so there is no
    // ignition point either.
    model.fuel_cut = true;
    assert!(model.latch(&cylinder, omega).autoignition.is_none());
}

#[test]
fn a_longer_delay_puts_more_of_the_charge_in_the_spike() {
    // The one link that makes the clatter physical rather than voiced: the
    // split between the stages is the fraction the injector delivered while
    // the air was still too cold to light it.
    let d = DieselCombustion::default();
    let short = d.premixed_fraction(deg(3.0));
    let long = d.premixed_fraction(deg(12.0));
    assert!(
        long > short,
        "a longer delay must pile up more premixed fuel: {long:.3} against {short:.3}"
    );
    assert!((0.0..=1.0).contains(&d.premixed_fraction(deg(180.0))));
}

#[test]
fn diesel_delay_shortens_with_cetane_pressure_and_temperature() {
    let pump = IgnitionDelay::default();
    let poor = IgnitionDelay {
        cetane_number: 35.0,
        ..IgnitionDelay::default()
    };

    let (p, t) = (50e5, 850.0);
    assert!(
        poor.delay(p, t) > pump.delay(p, t),
        "a low-cetane fuel must be slower to light, not faster"
    );
    // The reference fuel is quoted at the reference cetane, so its prefactor
    // is Wolfer's own number with nothing else on it.
    approx(
        IgnitionDelay {
            cetane_number: REFERENCE_CETANE,
            ..IgnitionDelay::default()
        }
        .delay(BAR, 0.5 * pump.activation_temperature),
        pump.time_constant * std::f64::consts::E.powi(2),
        1e-9,
    );
    assert!(pump.delay(80e5, t) < pump.delay(40e5, t));
    assert!(pump.delay(p, 950.0) < pump.delay(p, 750.0));
    // A real diesel lights within a millisecond or so of the injector
    // opening at top dead centre; anything else is a typo in a coefficient.
    let tdc = pump.delay(55e5, 900.0);
    assert!(
        (0.2e-3..2.0e-3).contains(&tdc),
        "implausible delay at TDC conditions: {:.3} ms",
        tdc * 1e3
    );
    assert!(pump.delay(1e5, 300.0).is_finite());
    assert!(pump.rate(p, t).is_finite() && pump.rate(p, t) > 0.0);
}

#[test]
fn advancing_the_spark_drives_the_knock_integral_up() {
    let env = Environment::default();
    let omega = rpm_to_omega(3000.0);

    let run = |spark_deg: f64| {
        let model = CylinderModel {
            combustion: HeatRelease::Spark(WiebeProfile::new(
                deg(spark_deg),
                deg(60.0),
                5.0,
                2.0,
                0.97,
            )),
            // A 14:1 squeeze to put the end gas firmly into knock territory.
            geometry: CylinderGeometry::new(0.086, 0.086, 0.1345, 14.0),
            ..CylinderModel::default()
        };
        let ports = PortConditions::from_environment(&env, &model.gas);
        let solver = Rk4Solver::default();

        let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
        st.cylinder.theta = PI;
        st.cylinder.mass = 2.2 * env.pressure * model.geometry.max_volume()
            / (model.gas.r_unburned * env.temperature);
        st.cylinder.temperature = 380.0;
        st.latch = CycleLatch {
            fuel_mass: model.trapped_fuel_mass(st.cylinder.mass, 0.0),
            dilution: 0.0,
            pressure: st.cylinder.pressure(&model.geometry, &model.gas),
            temperature: st.cylinder.temperature,
            volume: model.geometry.max_volume(),
            gamma: model.gas.gamma_unburned,
            autoignition: None,
            burn: None,
        };
        for _ in 0..300 {
            st = solver.substep(&model, &st, omega, deg(1.0), &ports);
        }
        st.knock_integral
    };

    let retarded = run(355.0);
    let advanced = run(325.0);
    assert!(
        advanced > retarded,
        "advancing the spark must raise I_knock: {advanced} vs {retarded}"
    );
    assert!(advanced.is_finite() && retarded >= 0.0);
}

#[test]
fn watchdog_resets_a_corrupted_state_and_keeps_the_phase() {
    let model = CylinderModel::default();
    let env = Environment::default();
    let mut dog = Watchdog::default();

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = deg(123.0);
    st.cylinder.temperature = f64::NAN;
    st.cylinder.mass = f64::INFINITY;

    assert!(dog.guard(&mut st, &model.geometry, &model.gas, &env));
    assert_eq!(dog.resets, 1);
    assert!(dog.tripped);
    assert!(!st.is_corrupt());
    approx(st.cylinder.theta.to_degrees(), 123.0, 1e-9);
    approx(st.cylinder.temperature, env.temperature, 1e-9);

    // A healthy state passes through untouched and does not count a reset.
    let before = st;
    assert!(!dog.guard(&mut st, &model.geometry, &model.gas, &env));
    assert_eq!(dog.resets, 1);
    assert_eq!(st, before);
}

#[test]
fn watchdog_recovers_the_solver_from_an_injected_nan() {
    let model = CylinderModel::default();
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let mut solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.temperature = f64::NAN;

    let report = solver.step_frame(
        &model,
        &mut st,
        omega,
        1.0 / 60.0,
        &ports,
        &env,
        |_, _, _| {},
    );
    assert!(report.watchdog_tripped);
    assert!(!st.is_corrupt());
    assert!(st
        .cylinder
        .pressure(&model.geometry, &model.gas)
        .is_finite());
    assert!(solver.watchdog.resets >= 1);
}

#[test]
fn adaptive_budget_clamps_lag_spikes_and_stretches_dtheta() {
    let budget = AdaptiveBudget::default();
    let omega = rpm_to_omega(7000.0);

    // A 60 Hz frame at redline still fits the budget at the nominal step:
    // stretching is meant to be a lag response, not the normal case.
    let normal = budget.plan(1.0 / 60.0, omega);
    assert!(!normal.clamped && !normal.stretched);
    assert!(normal.dtheta <= budget.base_dtheta + 1e-12);
    approx(normal.dtheta * normal.substeps as f64, omega / 60.0, 1e-9);

    // A two-second stall is clamped to 1/30 s: the engine cannot skip ahead.
    let spike = budget.plan(2.0, omega);
    assert!(spike.clamped);
    approx(spike.dt, 1.0 / 30.0, 1e-15);
    assert!(spike.substeps <= budget.max_substeps);
    // The clamp is what caps the work, so the same travel is covered either
    // way: 1/30 s at 7000 rpm is 1400 degrees, which does need stretching.
    assert!(spike.stretched);
    assert!(spike.dtheta <= budget.max_dtheta + 1e-12);
    approx(spike.dtheta * spike.substeps as f64, omega / 30.0, 1e-9);

    // Once dtheta hits the accuracy floor the substep count is allowed to
    // exceed the target: correctness wins over the CPU budget, and the
    // frame clamp is what stops that from being unbounded.
    let fast = budget.plan(1.0 / 30.0, rpm_to_omega(20_000.0));
    approx(fast.dtheta, budget.max_dtheta, 1e-3);
    assert!(fast.substeps > budget.target_substeps);
    assert!(fast.substeps <= budget.max_substeps);

    // Garbage input degrades to a dropped frame rather than a NaN plan.
    for bad in [f64::NAN, f64::INFINITY, -1.0] {
        let p = budget.plan(bad, omega);
        assert!(p.dt.is_finite() && p.dt >= 0.0 && p.dtheta.is_finite());
    }
    // A stopped engine asks for no substeps at all.
    assert_eq!(budget.plan(1.0 / 60.0, 0.0).substeps, 0);
}

#[test]
fn crossed_is_wrap_aware() {
    assert!(crossed(deg(719.0), deg(4.0), deg(2.0)));
    assert!(crossed(deg(10.0), deg(4.0), deg(12.0)));
    assert!(!crossed(deg(10.0), deg(1.0), deg(20.0)));
    // The interval is half-open `[from, from + dtheta)`: the start angle
    // counts, the end angle belongs to the next step. That is what makes
    // consecutive steps catch a target exactly once.
    assert!(crossed(deg(20.0), deg(4.0), deg(20.0)));
    assert!(!crossed(deg(20.0), deg(4.0), deg(24.0)));
    assert!(crossed(deg(24.0), deg(4.0), deg(24.0)));

    // Walking a whole cycle at any stride must trip a given target once.
    for stride_deg in [0.25, 1.0, 3.0, 4.0] {
        let stride = deg(stride_deg);
        let steps = (CYCLE_ANGLE / stride).round() as usize;
        let hits = (0..steps)
            .filter(|i| crossed(stride * *i as f64, stride, deg(220.0)))
            .count();
        assert_eq!(hits, 1, "target hit {hits} times at {stride_deg} deg/step");
    }
}

/// How often a target trips over two consecutive steps meeting at `joint_deg`.
fn hits_at_joint(joint_deg: f64, before_deg: f64, after_deg: f64, target: f64) -> usize {
    let first = crossed(deg(joint_deg - before_deg), deg(before_deg), target);
    let second = crossed(wrap_cycle(deg(joint_deg)), deg(after_deg), target);
    usize::from(first) + usize::from(second)
}

/// Catches a tolerance scaled to the step: the long step leaves a target just
/// under its end to the next one, and a shorter next step's narrower band does
/// not reach back to it.
#[test]
fn crossed_keeps_a_target_between_a_long_step_and_a_short_one() {
    let target = deg(100.0 - 2.6e-9);
    assert_eq!(hits_at_joint(100.0, 5.0, 2.375, target), 1);
}

/// Catches a tolerance scaled to the step the other way round: the short step
/// takes a target its narrow band does not reserve, and the longer next step's
/// wider band reaches back and takes it again.
#[test]
fn crossed_fires_once_between_a_short_step_and_a_long_one() {
    let target = deg(100.0 - 3.5e-9);
    assert_eq!(hits_at_joint(100.0, 2.375, 5.0, target), 1);
}

/// Catches any tolerance that differs between the two steps at a joint, or that
/// does not wrap: every target near a joint trips exactly once.
#[test]
fn crossed_tiles_every_pair_of_step_lengths() {
    let steps = [5.0, 5.0 / 6.0, 2.5, 0.25, 1e-7];
    let offsets = [
        0.0, 1e-13, -1e-13, 3e-12, -3e-12, 3e-11, -3e-11, 1e-9, -1e-9,
    ];
    for joint_deg in [100.0, CYCLE_ANGLE.to_degrees()] {
        for before in steps {
            for after in steps {
                for offset in offsets {
                    let target = wrap_cycle(deg(joint_deg) + offset);
                    let hits = hits_at_joint(joint_deg, before, after, target);
                    assert_eq!(
                        hits, 1,
                        "joint {joint_deg} deg, steps {before} then {after} deg, offset {offset:e} rad"
                    );
                }
            }
        }
    }
}

/// Walks a full four-stroke cycle with the valves live and checks the gas
/// exchange actually happened: the cylinder must breathe in and blow down.
#[test]
fn full_cycle_breathes_and_stays_bounded() {
    let model = CylinderModel::default();
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    let mut min_mass = f64::MAX;
    let mut max_mass: f64 = 0.0;
    let mut max_pressure: f64 = 0.0;

    // Six cycles: enough for the trapped mass to settle into a limit cycle.
    for _ in 0..(720 * 6) {
        let previous = st.cylinder.theta;
        st = solver.substep(&model, &st, omega, deg(1.0), &ports);
        if crossed(previous, deg(1.0), model.valves.intake.close_angle()) {
            st.latch = CycleLatch {
                fuel_mass: model.trapped_fuel_mass(st.cylinder.mass, st.cylinder.burned_fraction),
                dilution: st.cylinder.burned_fraction,
                pressure: st.cylinder.pressure(&model.geometry, &model.gas),
                temperature: st.cylinder.temperature,
                volume: model.geometry.safe_volume(st.cylinder.theta),
                gamma: model.gas.gamma(st.cylinder.burned_fraction),
                autoignition: None,
                burn: None,
            };
        }
        let p = st.cylinder.pressure(&model.geometry, &model.gas);
        assert!(p.is_finite() && st.cylinder.temperature.is_finite());
        min_mass = min_mass.min(st.cylinder.mass);
        max_mass = max_mass.max(st.cylinder.mass);
        max_pressure = max_pressure.max(p);
    }

    assert!(
        max_mass > min_mass * 5.0,
        "cylinder did not breathe: mass ranged {min_mass} to {max_mass}"
    );
    assert!(
        (20e5..250e5).contains(&max_pressure),
        "peak pressure {max_pressure} Pa is outside any plausible SI engine"
    );
}

#[test]
fn a_stopped_engine_does_not_move_the_state() {
    let model = CylinderModel::default();
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    assert_eq!(solver.substep(&model, &st, 0.0, deg(1.0), &ports), st);
}

/// `m u(T, x)` of the cylinder contents [J].
fn cylinder_energy(model: &CylinderModel, st: &ThermoState) -> f64 {
    let c = &st.cylinder;
    c.mass
        * model
            .combustion_of(&st.latch)
            .mixture()
            .internal_energy(c.temperature, c.burned_fraction)
}

/// One cycle of a settled preset with its ports frozen: the fuel energy
/// trapped and what the first law fails to account for [J].
///
/// `retime` is called before every quarter-degree step with the step's number,
/// to move the model's settings as an ECU would.
fn first_law_residual(
    name: &str,
    rpm: f64,
    throttle: f64,
    retime: impl Fn(&mut CylinderModel, usize),
) -> (f64, f64) {
    let preset = EnginePreset::find_by_name(name).expect("preset");
    let mut block = preset.block(Environment::default());
    block.throttle = throttle;
    for _ in 0..480 {
        block.update(1.0 / 480.0, rpm);
    }
    let (mut model, ports, env) = (block.model, block.port_conditions(), block.environment);
    let omega = rpm_to_omega(rpm);
    let step = deg(0.25);
    let h = step / omega;
    let steps = 4 * 720;
    let mut solver = Rk4Solver::default();
    solver.budget.base_dtheta = step;
    let mut st = block.master;
    let mut count = 0;
    let mut advance = |model: &mut CylinderModel, st: &mut ThermoState| {
        retime(model, count);
        count += 1;
        solver.step_frame(model, st, omega, h, &ports, &env, |_, _, _| {});
    };
    for _ in 0..6 * steps {
        advance(&mut model, &mut st);
    }

    let start = cylinder_energy(&model, &st);
    let (mut fuel, mut balance) = (0.0_f64, 0.0);
    for _ in 0..steps {
        let before = st;
        advance(&mut model, &mut st);
        for s in [&before, &st] {
            let flows = model.flows(s, omega, &ports);
            let burn = model.combustion_of(&s.latch);
            let mixture = burn.mixture();
            let inside = mixture.enthalpy(s.cylinder.temperature, s.cylinder.burned_fraction);
            let carried = |flow: f64, port: &PortState| {
                flow * if flow >= 0.0 {
                    mixture.enthalpy(port.temperature, port.burned_fraction)
                } else {
                    inside
                }
            };
            balance += 0.5
                * h
                * (flows.heat_release - flows.wall_loss - flows.piston_power
                    + carried(flows.intake_flow, &ports.intake)
                    + carried(flows.exhaust_flow, &ports.exhaust));
        }
        fuel = fuel.max(st.latch.fuel_mass * model.fuel_lhv);
    }
    (fuel, balance - (cylinder_energy(&model, &st) - start))
}

#[test]
fn the_first_law_closes_on_every_audited_engine() {
    for (name, rpm) in [
        ("Inline-4", 3500.0),
        ("Cross-plane V8", 3500.0),
        ("Flat-plane V8", 4500.0),
        ("V12", 4000.0),
        ("Turbo Inline-4", 3500.0),
        ("Turbodiesel I4", 2500.0),
        ("Big Single", 4000.0),
    ] {
        for throttle in [1.0, 0.25] {
            let (fuel, residual) = first_law_residual(name, rpm, throttle, |_, _| {});
            assert!(fuel > 100.0, "{name} trapped no fuel");
            assert!(
                residual.abs() < 0.005 * fuel,
                "{name} at {throttle}: {:.3} % of {fuel:.0} J unaccounted for",
                100.0 * residual / fuel
            );
        }
    }
}

#[test]
fn motored_adiabatic_compression_conserves_energy() {
    let model = adiabatic_model();
    let env = Environment::default();
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);
    let ports = PortConditions::from_environment(&env, &model.gas);
    for burned in [0.0, 0.3, 1.0] {
        let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
        st.cylinder.theta = PI;
        st.cylinder.burned_fraction = burned;
        st.cylinder.mass = env.pressure * model.geometry.max_volume()
            / (model.gas.mixture.r(burned) * env.temperature);
        let start = cylinder_energy(&model, &st);
        let mut work = 0.0;
        for _ in 0..720 {
            let before = model.flows(&st, omega, &ports).piston_power;
            st = solver.substep(&model, &st, omega, deg(0.25), &ports);
            let after = model.flows(&st, omega, &ports).piston_power;
            work += 0.5 * (before + after) * deg(0.25) / omega;
        }
        let gained = cylinder_energy(&model, &st) - start;
        assert!(work < 0.0, "compression did no work on the gas");
        assert!(
            (gained + work).abs() < 2e-5 * gained,
            "x = {burned}: gas gained {gained} J from {} J of work",
            -work
        );
    }
}

#[test]
fn burnt_fraction_reaches_the_fresh_charge_without_clamping() {
    let model = adiabatic_model();
    let env = Environment::default();
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);
    let ports = PortConditions::from_environment(&env, &model.gas);
    let wiebe = *model.combustion.spark().expect("spark engine");
    let residual = 0.2;

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = wiebe.spark_angle;
    st.cylinder.burned_fraction = residual;
    st.latch.fuel_mass = 3e-5;
    st.latch.dilution = residual;
    let mut highest = 0.0_f64;
    for _ in 0..(wiebe.duration.to_degrees() / 0.25).ceil() as usize + 40 {
        st = solver.substep(&model, &st, omega, deg(0.25), &ports);
        highest = highest.max(st.cylinder.burned_fraction);
    }
    let expected = 1.0 - (1.0 - residual) * (-wiebe.efficiency_parameter).exp();
    // The Wiebe rate stops dead at the end of the burn, so the last step is
    // only first-order accurate.
    approx(st.cylinder.burned_fraction, expected, 5e-4);
    assert!(highest < 1.0, "the burnt fraction hit its clamp");
}

#[test]
fn unburnt_remainder_does_not_depend_on_the_frame_rate() {
    let rpm = 3_000.0;
    for preset in [
        EnginePreset::turbo_diesel_four(),
        EnginePreset::inline_four(),
        EnginePreset::two_rotor_wankel(),
    ] {
        for hz in [240.0, 480.0, 960.0, 3_840.0] {
            let mut block = preset.block(Environment::default());
            for _ in 0..(3.75 * hz) as usize {
                block.update(1.0 / hz, rpm);
            }
            let latch = block.master.latch;
            // What each Wiebe of this cycle leaves unburnt.
            let expected: f64 = block
                .model
                .combustion_of(&latch)
                .stages()
                .map(|(share, stage)| share * (-stage.efficiency_parameter).exp())
                .sum();
            // Read just before the exhaust valve opens, after every burn.
            let evo = block.model.valves.exhaust.open_angle;
            let x = block.ring.sample(evo - deg(2.0)).burned_fraction;
            let remaining = (1.0 - x) / (1.0 - latch.dilution);
            approx(remaining, expected, 0.02 * expected);
        }
    }
}

#[test]
fn a_substep_ends_exactly_on_every_corner_inside_it() {
    let mut model = adiabatic_model();
    // Intake closes 0.2 degrees past the wrap; exhaust opens 0.4 before it.
    model.valves.intake = ValveEvent::new(deg(500.0), deg(220.2), 0.010, 0.037, 0.65);
    model.valves.exhaust = ValveEvent::new(deg(719.6), deg(240.0), 0.009, 0.031, 0.60);
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);
    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = deg(719.0);

    let first = model
        .next_corner(&st.latch, st.cylinder.theta, deg(2.0))
        .expect("exhaust valve opening is inside the step");
    approx(first, deg(0.6), 1e-12);
    let second = model
        .next_corner(&st.latch, deg(719.6), deg(1.4))
        .expect("intake valve closing is inside what is left");
    approx(second, deg(0.6), 1e-12);
    assert_eq!(model.next_corner(&st.latch, deg(0.2), deg(0.8)), None);

    let whole = solver.substep(&model, &st, omega, deg(2.0), &ports);
    let mut pieces = st;
    for piece in [first, second, deg(2.0) - first - second] {
        pieces = solver.substep(&model, &pieces, omega, piece, &ports);
    }
    approx(
        whole.cylinder.temperature,
        pieces.cylinder.temperature,
        1e-9,
    );
    approx(whole.cylinder.mass, pieces.cylinder.mass, 1e-15);
}

#[test]
fn the_first_law_closes_while_the_ecu_retimes_every_frame() {
    // A new spark, duration and mixture every 15 degrees, which lands several
    // of them inside every burn.
    let retime = |model: &mut CylinderModel, step: usize| {
        if !step.is_multiple_of(60) {
            return;
        }
        let swing = if (step / 60).is_multiple_of(2) {
            1.0
        } else {
            -1.0
        };
        let afr = 14.0 + 2.0 * swing;
        model.air_fuel_ratio = afr;
        model.gas = GasProperties::for_fuel(model.fuel(), afr);
        model
            .combustion
            .set_spark_timing(deg(340.0 + 8.0 * swing), deg(55.0 + 10.0 * swing));
    };
    for (name, rpm) in [("Inline-4", 3500.0), ("2-Rotor Wankel", 4000.0)] {
        for throttle in [1.0, 0.25] {
            let (fuel, residual) = first_law_residual(name, rpm, throttle, retime);
            assert!(fuel > 100.0, "{name} trapped no fuel");
            assert!(
                residual.abs() < 0.005 * fuel,
                "{name} at {throttle}: {:.3} % of {fuel:.0} J unaccounted for",
                100.0 * residual / fuel
            );
        }
    }
}

#[test]
fn a_change_made_mid_burn_waits_for_the_next_cycle() {
    let spark = CylinderModel::default();
    let two_plug = CylinderModel {
        combustion: HeatRelease::TwoPlug(TwoPlugCombustion::new(
            WiebeProfile::default(),
            deg(10.0),
            0.4,
        )),
        ..spark
    };
    let diesel = EnginePreset::turbo_diesel_four().model;
    type Change = fn(&mut CylinderModel);
    let changes: [(&str, Change); 3] = [
        ("spark", |m| {
            let duration = m.combustion.duration();
            m.combustion.set_spark_timing(deg(330.0), duration);
        }),
        ("duration", |m| {
            let angle = m.combustion.commanded_angle();
            m.combustion.set_spark_timing(angle, deg(80.0));
        }),
        ("air-fuel ratio", |m| {
            m.air_fuel_ratio = 12.0;
            m.gas = GasProperties::for_fuel(m.fuel(), 12.0);
        }),
    ];
    let env = Environment::default();
    let omega = rpm_to_omega(3000.0);
    let h = deg(1.0) / omega;

    for model in [spark, two_plug, diesel] {
        let ports = PortConditions::from_environment(&env, &model.gas);
        let mut solver = Rk4Solver::default();
        let mut advance = |model: &CylinderModel, st: &mut ThermoState| {
            solver.step_frame(model, st, omega, h, &ports, &env, |_, _, _| {});
        };
        let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
        for _ in 0..3 * 720 {
            advance(&model, &mut st);
        }
        while (st.cylinder.theta - deg(362.0)).abs() > deg(0.5) {
            advance(&model, &mut st);
        }
        assert!(st.latch.fuel_mass > 0.0, "nothing to burn");

        for (what, change) in changes {
            // A diesel has no spark for the ECU to move.
            if !model.combustion.is_spark_ignited() && what != "air-fuel ratio" {
                continue;
            }
            let mut changed = model;
            change(&mut changed);
            let (mut kept, mut moved) = (st, st);
            let ivc = model.valves.intake.close_angle();
            // Up to the step before the next charge is trapped.
            while !crossed(kept.cylinder.theta, deg(1.0), ivc) {
                advance(&model, &mut kept);
                advance(&changed, &mut moved);
                assert_eq!(kept, moved, "{what} reached the cycle under way");
            }
            for _ in 0..360 {
                advance(&model, &mut kept);
                advance(&changed, &mut moved);
            }
            assert_ne!(
                kept.cylinder.temperature, moved.cylinder.temperature,
                "{what} never took effect"
            );
        }
    }
}

#[test]
fn the_end_gas_is_the_bulk_gas_until_the_spark() {
    // Sealed, no wall loss and nothing burning yet: bulk and end gas are one
    // gas on one isentrope, so only integration error separates them. RK4 at
    // a quarter of a degree is negligible, and the end gas's midpoint steps
    // err only by what c_p moves across one, far under 1 K. An error of 1 K moves the delay's exp(3800/T) by 3800/T^2,
    // about 1 % at 600 K and less above, which bounds the integral.
    let mut model = adiabatic_model();
    if let Some(wiebe) = model.combustion.spark_mut() {
        wiebe.spark_angle = deg(350.0);
    }
    model.geometry = CylinderGeometry::new(0.086, 0.086, 0.1345, 12.0);
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(900.0);

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = PI;
    st.cylinder.mass = env.pressure * model.geometry.max_volume() / (287.0 * 350.0);
    st.cylinder.temperature = 350.0;
    st.cylinder.burned_fraction = 0.05;
    st.latch = model.latch(&st.cylinder, omega);
    assert!(st.latch.fuel_mass > 0.0);

    let dtheta = deg(0.25);
    let rate = |st: &ThermoState| {
        model.knock.dknock_dt(
            st.cylinder.pressure(&model.geometry, &model.gas),
            st.cylinder.temperature,
            st.latch.dilution,
        )
    };
    let mut bulk_integral = 0.0;
    while st.cylinder.theta < deg(350.0) - 0.5 * dtheta {
        let before = rate(&st);
        st = solver.substep(&model, &st, omega, dtheta, &ports);
        bulk_integral += 0.5 * (before + rate(&st)) * dtheta / omega;

        let pressure = st.cylinder.pressure(&model.geometry, &model.gas);
        let mixture = &model.gas.mixture;
        let end_gas = st.latch.knock_end_gas_temperature(pressure, mixture);
        assert!(
            (end_gas - st.cylinder.temperature).abs() < 1.0,
            "end gas {end_gas:.1} K, bulk {:.1} K",
            st.cylinder.temperature
        );
    }
    assert!(
        (st.knock_integral / bulk_integral - 1.0).abs() < 0.01,
        "integral {:.5}, on the bulk gas {bulk_integral:.5}",
        st.knock_integral
    );
}

#[test]
fn the_knock_integral_stops_at_95_percent_of_the_fresh_charge() {
    let model = adiabatic_model();
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let omega = rpm_to_omega(3000.0);
    let residual = 0.2;

    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = PI;
    st.cylinder.burned_fraction = residual;
    st.latch = model.latch(&st.cylinder, omega);
    st.cylinder.theta = deg(380.0);
    st.cylinder.temperature = 2_000.0;

    let solver = Rk4Solver::default();
    let mut counted_at = |fresh_burnt: f64| {
        st.cylinder.burned_fraction = residual + (1.0 - residual) * fresh_burnt;
        solver
            .substep(&model, &st, omega, deg(0.001), &ports)
            .knock_integral
    };
    // The residual takes the whole charge's burnt fraction past 0.95 while the
    // fresh charge is still short of it.
    assert!(counted_at(0.94) > 0.0, "end gas is left at 94 % burnt");
    assert_eq!(counted_at(0.96), 0.0, "and is counted as gone at 96 %");
}

#[test]
fn what_the_valves_pass_is_what_the_cylinder_gains() {
    // The flows the solver reports are what the manifolds are fed, so over a
    // cycle they must add up to the change of mass in the cylinder. A deep
    // manifold vacuum on a big overlap is where the gas exchange is stiffest.
    let preset = EnginePreset::big_cam_chopping_v8();
    let model = preset.model;
    let env = Environment::default();
    let mut ports = PortConditions::from_environment(&env, &model.gas);
    ports.intake.pressure = 30_000.0;
    let omega = 900.0 * PI / 30.0;
    let h = deg(1.0) / omega;
    let mut solver = Rk4Solver::default();
    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);

    for cycle in 0..5 {
        let start = st.cylinder.mass;
        let (mut net, mut gross) = (0.0, 0.0);
        for _ in 0..720 {
            solver.step_frame(&model, &mut st, omega, h, &ports, &env, |_, _, flow| {
                net += (flow.intake + flow.exhaust) * h;
                gross += (flow.intake.abs() + flow.exhaust.abs()) * h;
            });
        }
        let gained = st.cylinder.mass - start;
        assert!(
            gross > 1e-4,
            "cycle {cycle}: only {gross:.2e} kg passed the valves"
        );
        assert!(
            (gained - net).abs() < 1e-9 * gross,
            "cycle {cycle}: the cylinder gained {gained:.9e} kg and the valves passed {net:.9e}"
        );
    }
}

/// Two valves of one size uncover twice the curtain and twice the seat of one,
/// at every angle, and one valve is what `new` builds.
#[test]
fn two_valves_flow_twice_what_one_does() {
    let one = ValveEvent::new(deg(500.0), deg(250.0), 0.011, 0.030, 0.62);
    let two = one.with_count(2);
    assert_eq!(one.count, 1);
    assert_eq!(one.with_count(1), one);
    for degrees in 500..750 {
        let theta = deg(f64::from(degrees));
        assert_eq!(two.effective_area(theta), 2.0 * one.effective_area(theta));
    }
    assert_eq!(two.seat_area(), 2.0 * one.seat_area());
}

// The hand-worked burn: the default Wiebe, spark 340, duration 60, a = 5,
// n = 2. At 370 it is half through and has burned
// `1 - exp(-5 / 8) = 0.46474`; all of it is `1 - exp(-5) = 0.99326`.

/// The combustion `model` would latch for a charge lit, on a diesel, as
/// `autoignition` says.
fn latched(model: &CylinderModel, autoignition: Option<Autoignition>) -> CycleCombustion {
    let mut latch = CycleLatch::ambient(&model.geometry, &model.gas, &Environment::default());
    latch.autoignition = autoignition;
    model.cycle_combustion(&latch)
}

fn opening_at(angle: f64, combustion: HeatRelease) -> CylinderModel {
    let mut model = CylinderModel {
        combustion,
        ..CylinderModel::default()
    };
    model.valves.exhaust.open_angle = angle;
    model
}

/// Fraction burned over the whole cycle from `from` degrees, in half degrees,
/// and the angles [deg] of the steps that released any.
fn over_a_cycle(burn: &CycleCombustion, from: f64) -> (f64, Vec<f64>) {
    let mut sum = 0.0;
    let mut burning = Vec::new();
    for i in 0..1440 {
        let at = (from + 0.5 * f64::from(i)).rem_euclid(720.0);
        let released = burn.increment(deg(at), deg(0.5));
        let rate = burn.dburned_dtheta(deg(at + 0.25));
        assert_eq!(released > 0.0, rate > 0.0, "rate and increment at {at}");
        if released > 0.0 {
            burning.push(at);
        }
        sum += released;
    }
    (sum, burning)
}

#[test]
fn heat_ends_where_the_exhaust_valve_opens() {
    for (opening, expected) in [(370.0, 0.46474), (500.0, 0.99326)] {
        let burn = latched(&opening_at(deg(opening), HeatRelease::default()), None);
        approx(over_a_cycle(&burn, 0.0).0, expected, 1e-5);
    }
}

#[test]
fn nothing_burns_before_the_spark_or_after_the_exhaust_opens() {
    let opening = 500.0;
    for duration in [60.0, 700.0] {
        let wiebe = WiebeProfile::new(deg(340.0), deg(duration), 5.0, 2.0, 0.97);
        let model = opening_at(deg(opening), HeatRelease::Spark(wiebe));
        let mean = latched(&model, None);
        // Twenty degrees late and half as long again, about its middle: the
        // spark moves to `360 - half / 2`, `half = duration (ln 2 / 5)^(1/3)`.
        let late = mean.scattered(deg(20.0), 1.5);
        let half = duration * (std::f64::consts::LN_2 / 5.0).cbrt();
        for (burn, spark) in [
            (mean, 340.0),
            (late, (360.0 - 0.5 * half).rem_euclid(720.0)),
        ] {
            let (_, burning) = over_a_cycle(&burn, 0.0);
            assert!(!burning.is_empty(), "{duration} deg never burned");
            for at in burning {
                let since = (at + 0.25 - spark).rem_euclid(720.0);
                assert!(
                    since < (opening - spark).rem_euclid(720.0),
                    "{duration} deg from {spark:.1} burns at {at}"
                );
            }
        }
    }
}

#[test]
fn two_plug_and_diesel_heat_ends_where_the_exhaust_valve_opens() {
    // The trailing plug, ten degrees behind with 0.3 of the charge, is a third
    // through at 370: `0.7 * 0.46474 + 0.3 * (1 - exp(-5 / 27)) = 0.37603`.
    let two = TwoPlugCombustion::new(WiebeProfile::default(), deg(10.0), 0.3);
    let burn = latched(&opening_at(deg(370.0), HeatRelease::TwoPlug(two)), None);
    approx(over_a_cycle(&burn, 0.0).0, 0.37603, 1e-5);

    // Lit at 360, half of it premixed over 40 degrees and half diffusion over
    // 80. At 380 they are a half and a quarter through:
    // `0.5 * 0.46474 + 0.5 * (1 - exp(-5 / 64)) = 0.26994`.
    let diesel = DieselCombustion {
        premixed_duration: deg(40.0),
        diffusion_duration: deg(80.0),
        premixed_form_factor: 2.0,
        diffusion_form_factor: 2.0,
        efficiency_parameter: 5.0,
        ..DieselCombustion::default()
    };
    let model = opening_at(deg(380.0), HeatRelease::Compression(diesel));
    let ignition = Autoignition {
        angle: deg(360.0),
        delay: 0.001,
        premixed_fraction: 0.5,
    };
    approx(
        over_a_cycle(&latched(&model, Some(ignition)), 0.0).0,
        0.26994,
        1e-5,
    );
}

#[test]
fn a_sealed_charge_of_much_residual_burns_its_fresh_part_to_the_opening() {
    // 0.6 of the charge is fresh, and 0.46474 of that burns by 370: the burnt
    // fraction gains 0.27884.
    let mut model = opening_at(deg(370.0), HeatRelease::default());
    model.heat.scaling = 0.0;
    // Sealed: the valves never lift, and heat still stops at the opening.
    model.valves.intake.duration = 0.0;
    model.valves.exhaust.duration = 0.0;
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(3000.0);
    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = deg(300.0);
    st.cylinder.burned_fraction = 0.4;
    st.latch = model.latch(&st.cylinder, omega);
    st.latch.pressure = env.pressure;
    // On past the whole burn.
    for _ in 0..150 {
        st = solver.substep(&model, &st, omega, deg(1.0), &ports);
    }
    approx(st.cylinder.burned_fraction - 0.4, 0.27884, 1e-5);
}

/// McKenzie's `(1 - w)^-0.618` by hand: `ln 0.32 = -1.13943`, times `-0.618`
/// is `0.70417`, whose exponential is `2.022`; `ln 0.95 = -0.05129` gives
/// `0.03170` and `1.032`. The integral runs that much slower.
#[test]
fn burnt_gas_lengthens_the_knock_delay_by_mckenzies_factor() {
    let knock = KnockModel::default();
    let plain = knock.dknock_dt(3.0e6, 850.0, 0.0);
    assert!((plain * knock.ignition_delay(3.0e6, 850.0) - 1.0).abs() < 1e-12);
    for (burnt, factor) in [(0.0, 1.0), (0.05, 1.032), (0.68, 2.022)] {
        assert!((KnockModel::dilution_factor(burnt) - factor).abs() < 5e-4);
        let slowed = plain / knock.dknock_dt(3.0e6, 850.0, burnt);
        assert!((slowed - factor).abs() < 5e-4, "{burnt}: {slowed}");
    }
}

/// Peak knock integral and peak pressure [Pa] of one sealed charge, from
/// `from` [deg, cycle coords] to 480.
fn sealed_charge(
    model: &CylinderModel,
    from: f64,
    pressure: f64,
    temperature: f64,
    burnt: f64,
    rpm: f64,
) -> (f64, f64) {
    let env = Environment::default();
    let ports = PortConditions::from_environment(&env, &model.gas);
    let solver = Rk4Solver::default();
    let omega = rpm_to_omega(rpm);
    let mut st = ThermoState::at_ambient(&model.geometry, &model.gas, &env);
    st.cylinder.theta = deg(from);
    st.cylinder.temperature = temperature;
    st.cylinder.burned_fraction = burnt;
    st.cylinder.mass =
        pressure * model.geometry.safe_volume(deg(from)) / (model.gas.r_unburned * temperature);
    st.latch = model.latch(&st.cylinder, omega);
    let mut peak = 0.0f64;
    while st.cylinder.theta < deg(480.0) {
        st = solver.substep(model, &st, omega, deg(0.5), &ports);
        peak = peak.max(st.cylinder.pressure(&model.geometry, &model.gas));
    }
    (st.knock_integral, peak)
}

/// The measured engine that burns steadily at 37.7 % residual, University of
/// Wisconsin GM-Triptane, 600 rpm low load: 92.4 x 76.2 mm, rod 144.8 mm,
/// CR 5.95, intake closing 135 deg before firing TDC at the 49.6 kPa of the
/// manifold, 144 mg air and 14.5 mg fuel a cycle. With 37.65 % burnt that
/// traps 254 mg, which at 556 cm^3 is 378 K. Spark 60 deg BTDC; its 0-10 %
/// burn of 53 deg and 10-90 % of 58.5 deg are a Wiebe of 134 deg and
/// `n = 3.15`. It does not knock. A full charge of fresh gas at 12:1 does.
///
/// <https://minds.wisc.edu/server/api/core/bitstreams/3293f0a2-3aa2-4c8b-a682-e9bb47e75923/content>
#[test]
fn the_measured_residual_charge_does_not_knock_and_a_hot_full_load_one_does() {
    let spark = |angle: f64, duration: f64, a: f64, n: f64| {
        HeatRelease::Spark(WiebeProfile::new(deg(angle), deg(duration), a, n, 0.97))
    };
    let measured = CylinderModel {
        geometry: CylinderGeometry::new(0.0924, 0.0762, 0.1448, 5.95),
        combustion: spark(300.0, 134.4, 5.0, 3.147),
        air_fuel_ratio: 10.69,
        ..adiabatic_model()
    };
    let (integral, peak) = sealed_charge(&measured, 225.0, 49_600.0, 378.0, 0.3765, 600.0);
    // Measured peak 10.2 bar. This one reaches 7.7 with no wall loss, and its
    // integral is 0.14: far enough under one that the 2.5 bar do not decide it.
    assert!(
        (7.0e5..13.0e5).contains(&peak),
        "peak {:.1} bar",
        peak / 1e5
    );
    assert!(integral < 1.0, "integral {integral:.2}");

    let full = CylinderModel {
        geometry: CylinderGeometry::new(0.086, 0.086, 0.1345, 12.0),
        combustion: spark(335.0, 60.0, 5.0, 2.0),
        ..CylinderModel::default()
    };
    let (integral, _) = sealed_charge(&full, 180.0, 101_325.0, 380.0, 0.0, 900.0);
    assert!(integral >= 1.0, "integral {integral:.2}");
}
