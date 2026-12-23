//! Throwaway physics audit: settles presets at fixed speeds and prints cycle
//! metrics, conservation ledgers and numerical convergence tables.
//!
//! `cargo run --release --example physics_audit`

use std::f64::consts::PI;
use std::fmt::Write as _;

use rust_engine_sim::bench::EnginePreset;
use rust_engine_sim::environment::Environment;
use rust_engine_sim::physics::cylinder::{deg, wrap_cycle};
use rust_engine_sim::physics::engine_block::{EngineBlock, PHASE_CELLS};
use rust_engine_sim::physics::thermodynamics::{crossed, Rk4Solver, ThermoState};

const CYCLE: f64 = 4.0 * PI;

#[derive(Clone, Copy, Default)]
struct M {
    ve: f64,
    map_kpa: f64,
    m_ivc_mg: f64,
    lambda: f64,
    imep: f64,
    pmep: f64,
    bmep: f64,
    torque: f64,
    power: f64,
    pmax: f64,
    pmax_at: f64,
    ca10: f64,
    ca50: f64,
    ca90: f64,
    p_evo: f64,
    t_evo: f64,
    resid: f64,
    egt: f64,
    mach_valve: f64,
    mach_pipe: f64,
    int_rev: f64,
    exh_back: f64,
    /// Heat released per cycle / (latched fuel energy * eta_c).
    q_ratio: f64,
}

macro_rules! fields {
    ($m:ident, $op:expr) => {
        for f in [
            &mut $m.ve,
            &mut $m.map_kpa,
            &mut $m.m_ivc_mg,
            &mut $m.lambda,
            &mut $m.imep,
            &mut $m.pmep,
            &mut $m.bmep,
            &mut $m.torque,
            &mut $m.power,
            &mut $m.pmax,
            &mut $m.pmax_at,
            &mut $m.ca10,
            &mut $m.ca50,
            &mut $m.ca90,
            &mut $m.p_evo,
            &mut $m.t_evo,
            &mut $m.resid,
            &mut $m.egt,
            &mut $m.mach_valve,
            &mut $m.mach_pipe,
            &mut $m.int_rev,
            &mut $m.exh_back,
            &mut $m.q_ratio,
        ]
        .into_iter()
        .enumerate()
        {
            $op(f);
        }
    };
}

fn values(mut m: M) -> Vec<f64> {
    let mut v = Vec::new();
    fields!(m, |(_, f): (usize, &mut f64)| v.push(*f));
    v
}

/// Frame-coupling diagnostics gathered over the measurement window.
#[derive(Default, Clone, Copy)]
struct Coupling {
    load_lo: f64,
    load_hi: f64,
    spark_lo: f64,
    spark_hi: f64,
    afr_lo: f64,
    afr_hi: f64,
    /// Mass handed to the exhaust plenums / mass the cylinders actually expelled (net).
    exh_fed_over_true: f64,
    /// Mass through the throttle / net mass the cylinders inducted.
    thr_over_cyl: f64,
    back_kpa: f64,
}

fn ring_metrics(b: &EngineBlock, rpm: f64) -> M {
    let omega = rpm * PI / 30.0;
    let g = &b.model.geometry;
    let cells = b.ring.cells();
    let dt = CYCLE / PHASE_CELLS as f64 / omega;
    let cell = |theta: f64| (wrap_cycle(theta).to_degrees() as usize) % PHASE_CELLS;
    let ivc = cells[cell(b.model.valves.intake.close_angle() + deg(1.0))];
    let evo = cells[cell(b.model.valves.exhaust.open_angle - deg(1.0))];
    let afr = b.model.air_fuel_ratio;
    let env = &b.environment;
    let rho_amb = env.pressure / (287.058 * env.temperature);
    let vd = g.displacement();

    let mut m = M {
        m_ivc_mg: ivc.mass * 1e6,
        ve: ivc.mass * (1.0 - ivc.burned_fraction) * afr / (1.0 + afr) / (rho_amb * vd),
        resid: ivc.burned_fraction,
        map_kpa: b.intake.pressure() / 1e3,
        lambda: afr
            / if b.model.combustion.is_spark_ignited() {
                14.7
            } else {
                14.5
            },
        p_evo: evo.pressure / 1e5,
        t_evo: evo.temperature,
        ..M::default()
    };
    let n = b.firing.len() as f64;
    m.imep = b.ring.indicated_work(b.crankcase_pressure) / vd / 1e5;
    m.torque = b.mean_brake_torque(rpm);
    m.bmep = m.torque * CYCLE / (vd * n) / 1e5;
    m.power = m.torque * omega / 1e3;
    m.pmax = b.ring.peak_pressure() / 1e5;
    m.pmax_at = b.lpp_deg_atdc();
    if m.pmax_at > 360.0 {
        m.pmax_at -= 720.0;
    }

    let (mut pump, mut q) = (0.0, 0.0);
    let (mut out, mut out_t, mut back, mut ind, mut rev) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let p_port = b.exhaust_banks[0].port_pressure();
    let seat = PI * b.model.valves.exhaust.diameter.powi(2) / 4.0;
    let pipe = b.exhaust.primary_area();
    for (i, c) in cells.iter().enumerate() {
        if !(180..540).contains(&i) {
            pump += (c.pressure - b.crankcase_pressure) * c.dvolume_dtheta * deg(1.0);
        }
        q += c.heat_release * dt;
        let o = (-c.exhaust_flow).max(0.0);
        out += o;
        out_t += o * c.temperature;
        back += c.exhaust_flow.max(0.0);
        ind += c.intake_flow.max(0.0);
        rev += (-c.intake_flow).max(0.0);
        if o > 0.0 {
            let gas = &b.model.gas;
            let (r, gm) = (
                gas.r_specific(c.burned_fraction),
                gas.gamma(c.burned_fraction),
            );
            let rho = p_port / (r * c.temperature);
            let a = (gm * r * c.temperature).sqrt();
            m.mach_valve = m.mach_valve.max(o / (rho * a * seat));
            m.mach_pipe = m.mach_pipe.max(o / (rho * a * pipe));
        }
    }
    m.pmep = pump / vd / 1e5;
    m.egt = out_t / out.max(1e-12);
    m.exh_back = back / out.max(1e-12);
    m.int_rev = rev / ind.max(1e-12);

    // Burn angles, integrating from 90 deg before firing TDC.
    let total = q.max(1e-9);
    let (mut acc, mut k) = (0.0, 0);
    let marks = [0.1, 0.5, 0.9];
    let mut at = [f64::NAN; 3];
    for j in 270..(270 + 450) {
        acc += cells[j % PHASE_CELLS].heat_release * dt;
        while k < 3 && acc >= marks[k] * total {
            at[k] = j as f64 - 360.0;
            k += 1;
        }
    }
    [m.ca10, m.ca50, m.ca90] = at;
    let latch = b.master.latch;
    let eta = b.model.combustion.combustion_efficiency();
    let phi = 14.7 / afr;
    let rich = if phi > 1.0 {
        (1.0 / phi) * (1.0 - 0.15 * (phi - 1.0)).max(0.7)
    } else {
        1.0
    };
    m.q_ratio = q / (latch.fuel_mass * b.model.fuel_lhv * eta * rich).max(1e-9);
    m
}

struct Run {
    m: M,
    lo: M,
    hi: M,
    c: Coupling,
    block: EngineBlock,
}

fn run(preset: &EnginePreset, rpm: f64, throttle: f64, fps: f64, step_deg: f64) -> Run {
    let mut b = preset.block(Environment::default());
    b.throttle = throttle;
    b.solver.budget.base_dtheta = deg(step_deg);
    b.solver.budget.target_substeps = 4096;
    if std::env::var_os("NOKNOCK").is_some() {
        b.ecu.max_knock_retard = 0.0;
    }
    let dt = 1.0 / fps;
    let settle = if preset.is_forced() { 8.0 } else { 3.0 };
    for _ in 0..(settle * fps) as usize {
        b.update(dt, rpm);
    }

    let window = (1.5 * fps) as usize;
    let n = b.firing.len() as f64;
    let mut c = Coupling {
        load_lo: f64::MAX,
        spark_lo: f64::MAX,
        afr_lo: f64::MAX,
        load_hi: f64::MIN,
        spark_hi: f64::MIN,
        afr_hi: f64::MIN,
        ..Coupling::default()
    };
    let (mut fed, mut truth, mut thr, mut cyl) = (0.0, 0.0, 0.0, 0.0);
    let (mut sum, mut lo, mut hi, mut count) = (M::default(), M::default(), M::default(), 0.0);
    fields!(lo, |(_, f): (usize, &mut f64)| *f = f64::MAX);
    fields!(hi, |(_, f): (usize, &mut f64)| *f = f64::MIN);
    for frame in 0..window {
        let load = b.load_fraction();
        b.update(dt, rpm);
        c.load_lo = c.load_lo.min(load);
        c.load_hi = c.load_hi.max(load);
        if let Some(w) = b.model.combustion.spark() {
            let adv = 360.0 - w.spark_angle.to_degrees();
            c.spark_lo = c.spark_lo.min(adv);
            c.spark_hi = c.spark_hi.max(adv);
        }
        c.afr_lo = c.afr_lo.min(b.model.air_fuel_ratio);
        c.afr_hi = c.afr_hi.max(b.model.air_fuel_ratio);
        // Exactly what `update_manifolds` hands the plenums: one point sample
        // per cylinder, clipped to outflow, held for the whole frame.
        for i in 0..b.firing.len() {
            fed += (-b.sample_of(i).exhaust_flow).max(0.0) * dt;
        }
        truth += n * b.ring.cycle_mean(|s| -s.exhaust_flow) * dt;
        cyl += n * b.ring.cycle_mean(|s| s.intake_flow) * dt;
        let up = rust_engine_sim::physics::intake::IntakePlenum::ambient_upstream(
            &b.environment,
            &b.model.gas,
        );
        let up = b
            .forced_induction
            .first()
            .map_or(up, |u| u.hardware.upstream_port_state());
        thr += b.intake.throttle_flow(b.throttle, &up) * dt;
        c.back_kpa += b.exhaust_banks[0].port_pressure() / 1e3 / window as f64;
        if frame % 7 == 0 {
            let m = ring_metrics(&b, rpm);
            let v = values(m);
            fields!(sum, |(i, f): (usize, &mut f64)| *f += v[i]);
            fields!(lo, |(i, f): (usize, &mut f64)| *f = f.min(v[i]));
            fields!(hi, |(i, f): (usize, &mut f64)| *f = f.max(v[i]));
            count += 1.0;
        }
    }
    fields!(sum, |(_, f): (usize, &mut f64)| *f /= count);
    c.exh_fed_over_true = fed / truth.max(1e-12);
    c.thr_over_cyl = thr / cyl.max(1e-12);
    Run {
        m: sum,
        lo,
        hi,
        c,
        block: b,
    }
}

/// One settled cylinder cycle with frozen ports, and its energy ledger.
#[derive(Default, Clone, Copy)]
struct Ledger {
    fuel: f64,
    released: f64,
    work: f64,
    wall: f64,
    h_int: f64,
    h_exh: f64,
    du: f64,
    cv_term: f64,
    mass_res: f64,
    imep: f64,
    m_ivc: f64,
    p_evo: f64,
    pmax: f64,
}

fn ledger(b: &EngineBlock, rpm: f64, step_deg: f64) -> Ledger {
    let model = b.model;
    let omega = rpm * PI / 30.0;
    let ports = b.port_conditions();
    let mut solver = Rk4Solver::default();
    solver.budget.base_dtheta = deg(step_deg);
    let mut st: ThermoState = b.master;
    let steps = (720.0 / step_deg).round() as usize;
    let h = deg(step_deg) / omega;
    let vd = model.geometry.displacement();
    let mut advance = |st: &mut ThermoState| {
        solver.step_frame(&model, st, omega, h, &ports, &b.environment, |_, _| {});
    };
    // Align to cycle start, then converge.
    st.cylinder.theta = 0.0;
    for _ in 0..(steps * 12) {
        advance(&mut st);
    }
    let mut l = Ledger::default();
    let u = |s: &ThermoState| {
        s.cylinder.mass * model.gas.cv(s.cylinder.burned_fraction) * s.cylinder.temperature
    };
    let start = st;
    let ivc = model.valves.intake.close_angle();
    let evo = model.valves.exhaust.open_angle;
    let mut mdot_int = 0.0;
    for _ in 0..steps {
        let s0 = st;
        advance(&mut st);
        let s1 = st;
        for (s, w) in [(&s0, 0.5 * h), (&s1, 0.5 * h)] {
            let f = model.flows(s, omega, &ports);
            let cyl_h = model.gas.cp(s.cylinder.burned_fraction) * s.cylinder.temperature;
            let hi = if f.intake_flow >= 0.0 {
                ports.intake.cp() * ports.intake.temperature
            } else {
                cyl_h
            };
            let he = if f.exhaust_flow >= 0.0 {
                ports.exhaust.cp() * ports.exhaust.temperature
            } else {
                cyl_h
            };
            l.released += f.heat_release * w;
            l.wall += f.wall_loss * w;
            l.work += f.piston_power * w;
            l.h_int += f.intake_flow * hi * w;
            l.h_exh += f.exhaust_flow * he * w;
            mdot_int += (f.intake_flow + f.exhaust_flow) * w;
        }
        let (c0, c1) = (&s0.cylinder, &s1.cylinder);
        l.cv_term += 0.5
            * (c0.mass * c0.temperature + c1.mass * c1.temperature)
            * (model.gas.cv(c1.burned_fraction) - model.gas.cv(c0.burned_fraction));
        if crossed(c0.theta, deg(step_deg), ivc) {
            l.m_ivc = c1.mass * 1e6;
            l.fuel = s1.latch.fuel_mass * model.fuel_lhv;
        }
        if crossed(c0.theta, deg(step_deg), evo) {
            l.p_evo = s1.cylinder.pressure(&model.geometry, &model.gas) / 1e5;
        }
        l.pmax = l.pmax.max(c1.pressure(&model.geometry, &model.gas) / 1e5);
    }
    l.du = u(&st) - u(&start);
    l.mass_res = (st.cylinder.mass - start.cylinder.mass - mdot_int) / (l.m_ivc * 1e-6);
    l.imep = l.work / vd / 1e5;
    l
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    NaSi,
    TurboSi,
    Diesel,
}

/// Plausible bands: textbook (Heywood-style) values for production engines,
/// widened by engineering judgement. Not measurements of these presets.
fn flags(kind: Kind, wot: bool, m: &M) -> String {
    let mut out = String::new();
    let mut check = |name: &str, v: f64, lo: f64, hi: f64| {
        if !(lo..=hi).contains(&v) {
            let _ = write!(out, " {name}={v:.2}[{lo}..{hi}]");
        }
    };
    let turbo = kind != Kind::NaSi;
    let diesel = kind == Kind::Diesel;
    if wot {
        check(
            "ve",
            m.ve,
            if turbo { 1.1 } else { 0.75 },
            if turbo { 2.2 } else { 1.15 },
        );
        check(
            "imep",
            m.imep,
            if turbo { 14.0 } else { 9.0 },
            if turbo { 26.0 } else { 14.5 },
        );
        check(
            "bmep",
            m.bmep,
            if turbo { 12.0 } else { 7.5 },
            if turbo { 23.0 } else { 13.5 },
        );
        check(
            "pmax",
            m.pmax,
            if diesel {
                100.0
            } else if turbo {
                70.0
            } else {
                45.0
            },
            if diesel {
                180.0
            } else if turbo {
                130.0
            } else {
                95.0
            },
        );
        check("pmax_at", m.pmax_at, if diesel { 3.0 } else { 8.0 }, 20.0);
        check("ca50", m.ca50, 4.0, 14.0);
        check(
            "ca10-90",
            m.ca90 - m.ca10,
            15.0,
            if diesel { 60.0 } else { 40.0 },
        );
        check(
            "p_evo",
            m.p_evo,
            if turbo { 4.0 } else { 3.0 },
            if turbo { 12.0 } else { 7.5 },
        );
        check(
            "t_evo",
            m.t_evo,
            if diesel { 900.0 } else { 1300.0 },
            if diesel { 1400.0 } else { 1900.0 },
        );
        check(
            "egt",
            m.egt,
            if diesel { 750.0 } else { 1000.0 },
            if diesel { 1100.0 } else { 1300.0 },
        );
        check("resid", m.resid, 0.0, if turbo { 0.07 } else { 0.12 });
        check(
            "lambda",
            m.lambda,
            if diesel { 1.25 } else { 0.8 },
            if diesel { 6.0 } else { 0.95 },
        );
    } else {
        if !diesel {
            check("lambda", m.lambda, 0.97, 1.07);
        }
        check("resid", m.resid, 0.03, 0.30);
        check("ca50", m.ca50, 4.0, 16.0);
        check("egt", m.egt, if diesel { 450.0 } else { 800.0 }, 1150.0);
    }
    check("mach_valve", m.mach_valve, 0.3, 1.05);
    check("int_rev", m.int_rev, 0.0, 0.10);
    out
}

fn main_table(preset: &EnginePreset, kind: Kind, speeds: &[f64]) -> String {
    let mut o = String::new();
    let _ = writeln!(o, "\n=== {} ===", preset.name);
    for &throttle in &[1.0, 0.25] {
        for &rpm in speeds {
            let r = run(preset, rpm, throttle, 480.0, 1.0);
            let (m, c) = (r.m, r.c);
            let _ = writeln!(
                o,
                "[{rpm:>4.0} thr {throttle:.2}] ve {:.3} mapK {:.0} mIVC {:.0}mg lam {:.2} imep {:.2} pmep {:.2} bmep {:.2} T {:.0}Nm P {:.0}kW pmax {:.1}@{:.0} burn {:.0}/{:.0}/{:.0} EVO {:.2}bar {:.0}K res {:.3} egt {:.0} machV {:.2} machP {:.2} intRev {:.3} exhBack {:.3} Q/fuel {:.3}",
                m.ve, m.map_kpa, m.m_ivc_mg, m.lambda, m.imep, m.pmep, m.bmep, m.torque, m.power,
                m.pmax, m.pmax_at, m.ca10, m.ca50, m.ca90, m.p_evo, m.t_evo, m.resid, m.egt,
                m.mach_valve, m.mach_pipe, m.int_rev, m.exh_back, m.q_ratio
            );
            let _ = writeln!(
                o,
                "    coupling: loadECU {:.2}..{:.2} spark {:.1}..{:.1} afr {:.2}..{:.2} exhFed/true {:.2} thr/cyl {:.3} backP {:.1}kPa | imep {:.2}..{:.2} pmax {:.0}..{:.0} Q/fuel {:.2}..{:.2}",
                c.load_lo, c.load_hi, c.spark_lo.min(999.0), c.spark_hi.max(-999.0), c.afr_lo, c.afr_hi,
                c.exh_fed_over_true, c.thr_over_cyl, c.back_kpa,
                r.lo.imep, r.hi.imep, r.lo.pmax, r.hi.pmax, r.lo.q_ratio, r.hi.q_ratio
            );
            let f = flags(kind, throttle > 0.9, &m);
            if !f.is_empty() {
                let _ = writeln!(o, "    FLAG:{f}");
            }
        }
    }
    o
}

fn conservation(preset: &EnginePreset, rpm: f64) -> String {
    let mut o = String::new();
    for thr in [1.0, 0.25] {
        let r = run(preset, rpm, thr, 480.0, 1.0);
        let l = ledger(&r.block, rpm, 0.25);
        let h_in = l.h_int + l.h_exh;
        let res = l.released - l.wall - l.work + h_in - l.du;
        let pc = |v: f64| 100.0 * v / l.fuel;
        let _ = writeln!(
            o,
            "{:<16} {rpm:>4.0} thr {thr:.2}: fuel {:.0}J work {:.1}% wall {:.1}% netExhOut {:.1}% netIntIn {:.1}% unburnt {:.1}% | residual {:.1}% (cv(x) term {:.1}%) mass {:.4}%",
            preset.name, l.fuel, pc(l.work), pc(l.wall), pc(-l.h_exh), pc(l.h_int),
            pc(l.fuel - l.released), pc(res), pc(-l.cv_term), 100.0 * l.mass_res
        );
    }
    o
}

fn convergence(preset: &EnginePreset, rpm: f64, throttle: f64) -> String {
    let mut o = String::new();
    let _ = writeln!(
        o,
        "\n--- convergence {} {rpm:.0} rpm thr {throttle:.2} ---",
        preset.name
    );
    let base = run(preset, rpm, throttle, 480.0, 1.0);
    for step in [1.0, 0.5, 0.25, 0.1] {
        let l = ledger(&base.block, rpm, step);
        let _ = writeln!(
            o,
            "frozen ports step {step:>4}: imep {:.3} mIVC {:.2}mg pEVO {:.3} pmax {:.2}",
            l.imep, l.m_ivc, l.p_evo, l.pmax
        );
    }
    for step in [1.0, 0.5, 0.25] {
        let r = run(preset, rpm, throttle, 480.0, step);
        let _ = writeln!(
            o,
            "live 480Hz  step {step:>4}: imep {:.3} mIVC {:.2}mg pEVO {:.3} T {:.1}",
            r.m.imep, r.m.m_ivc_mg, r.m.p_evo, r.m.torque
        );
    }
    for fps in [240.0, 480.0, 960.0, 1920.0] {
        let r = run(preset, rpm, throttle, fps, 1.0);
        let _ = writeln!(
            o,
            "live {fps:>4}Hz step 1: imep {:.3} mIVC {:.2}mg pEVO {:.3} T {:.1} backP {:.1} exhFed/true {:.3} spark {:.1}..{:.1} load {:.2}..{:.2}",
            r.m.imep, r.m.m_ivc_mg, r.m.p_evo, r.m.torque, r.c.back_kpa, r.c.exh_fed_over_true,
            r.c.spark_lo, r.c.spark_hi, r.c.load_lo, r.c.load_hi
        );
    }
    o
}

/// The two failing bench scenarios, with the frame-coupled inputs reported.
fn idle_report() -> String {
    use rust_engine_sim::bench::Driveline;
    let mut o = String::from("\n--- idle scenarios ---\n");
    let dt = 1.0 / 480.0;
    let mut scenario = |label: &str, preset: &EnginePreset, cranked: bool, secs: f64, from: f64| {
        let mut b = preset.block(Environment::default());
        let mut d = if cranked {
            b.cold_start();
            Driveline::cranking(preset, &mut b)
        } else {
            Driveline::new(preset)
        };
        let (mut rpm, mut load, mut spark, mut afr, mut by) = (
            Vec::new(),
            [9.0f64, -9.0],
            [999.0f64, -999.0],
            [99.0f64, 0.0],
            0.0,
        );
        let (mut misfire, mut cut, mut released, mut torque, mut pm) = (0, 0, 0.0, 0.0, 0.0);
        let frames = (secs / dt) as usize;
        let mut map = [f64::MAX, f64::MIN];
        let mut starved = 0;
        let trace = std::env::var("TRACE").is_ok_and(|t| label.starts_with(&t));
        for i in 0..frames {
            let meshed = d.starter.engaged;
            d.update(&mut b, dt);
            let l = b.load_fraction();
            b.update(dt, d.rpm);
            if meshed && !d.starter.engaged {
                released = i as f64 * dt;
            }
            if trace && i % 240 == 0 {
                eprintln!(
                    "t {:.1} rpm {:.0} meshed {} map {:.0} bypass {:.2} afr {:.1} cold {:.2} cut {} mis {} Tb {:.1} pump {:.1}",
                    i as f64 * dt, d.rpm, d.starter.engaged, b.intake.pressure() / 1e3,
                    b.idle_bypass, b.model.air_fuel_ratio, b.thermal.cold_fraction(),
                    b.model.fuel_cut, b.model.misfire, b.mean_brake_torque(d.rpm),
                    (1.0 - d.throttle.max(b.idle_bypass * 0.30)) * d.pumping
                );
            }
            if i as f64 * dt >= from {
                rpm.push(d.rpm);
                let pm_now = b.intake.pressure() / 1e3;
                map = [map[0].min(pm_now), map[1].max(pm_now)];
                starved += (pm_now < 10.0) as usize;
                load = [load[0].min(l), load[1].max(l)];
                if let Some(w) = b.model.combustion.spark() {
                    let a = 360.0 - w.spark_angle.to_degrees();
                    spark = [spark[0].min(a), spark[1].max(a)];
                }
                let a = b.model.air_fuel_ratio;
                afr = [afr[0].min(a), afr[1].max(a)];
                by += b.idle_bypass;
                misfire += b.model.misfire as usize;
                cut += b.model.fuel_cut as usize;
                torque += b.mean_brake_torque(d.rpm);
                pm += (1.0 - d.throttle.max(b.idle_bypass * 0.30)) * d.pumping;
            }
        }
        let n = rpm.len() as f64;
        let mean = rpm.iter().sum::<f64>() / n;
        let lo = rpm.iter().cloned().fold(f64::MAX, f64::min);
        let hi = rpm.iter().cloned().fold(f64::MIN, f64::max);
        let _ = writeln!(
            o,
            "{label:<22} MAP {:.1}..{:.1}kPa (<10kPa {:.1}% of frames) target {:.0}: rpm {mean:.0} [{lo:.0}..{hi:.0}] end {:.0} rel {released:.2}s load {:.2}..{:.2} spark {:.1}..{:.1} afr {:.1}..{:.1} bypass {:.3} misfire {:.1}% cut {:.1}% blockBrake {:.1}Nm extraPumping {:.1}Nm",
            map[0], map[1], 100.0 * starved as f64 / n, preset.idle, d.rpm, load[0], load[1], spark[0], spark[1], afr[0], afr[1], by / n,
            100.0 * misfire as f64 / n, 100.0 * cut as f64 / n, torque / n, pm / n
        );
    };
    for (label, valves) in [
        (
            "wankel side port",
            rust_engine_sim::physics::rotor::side_port(),
        ),
        (
            "wankel peripheral",
            rust_engine_sim::physics::rotor::peripheral_port(),
        ),
    ] {
        let mut p = EnginePreset::two_rotor_wankel();
        p.model.valves = valves;
        scenario(label, &p, false, 45.0, 15.0);
    }
    let big = EnginePreset::find_by_name("Big Cam").expect("preset");
    scenario("big cam crank 1-8s", &big, true, 8.0, 1.0);
    scenario("big cam crank 20-30s", &big, true, 30.0, 20.0);
    // Same coupling with no controller and no crank: speed and bypass pinned.
    for name in ["Inline-4", "Big Cam", "Big Single", "Wankel"] {
        let preset = EnginePreset::find_by_name(name).expect("preset");
        for (rpm, fps) in [(900.0, 480.0), (900.0, 1920.0), (3000.0, 480.0)] {
            let mut b = preset.block(Environment::default());
            b.throttle = 0.0;
            b.idle_bypass = 0.4;
            b.ecu.dfco_enabled = false;
            let mut map = [f64::MAX, f64::MIN];
            for i in 0..(8.0 * fps) as usize {
                b.update(1.0 / fps, rpm);
                if i as f64 > 5.0 * fps {
                    let p = b.intake.pressure() / 1e3;
                    map = [map[0].min(p), map[1].max(p)];
                }
            }
            let _ = writeln!(
                o,
                "pinned {:<20} {rpm:.0}rpm bypass 0.4 {fps:.0}Hz: MAP {:.1}..{:.1} kPa, brake {:.1} Nm",
                preset.name, map[0], map[1], b.mean_brake_torque(rpm)
            );
        }
    }
    o
}

/// What the knock loop does at wide open throttle, and the MBT reference with it off.
fn knock_report(preset: &EnginePreset, rpm: f64) -> String {
    let mut o = String::new();
    for off in [false, true] {
        let mut b = preset.block(Environment::default());
        if off {
            b.ecu.max_knock_retard = 0.0;
        }
        for _ in 0..(if preset.is_forced() { 8 * 480 } else { 3 * 480 }) {
            b.update(1.0 / 480.0, rpm);
        }
        let m = ring_metrics(&b, rpm);
        let cells = b.ring.cells();
        // First cell of the closed period where the Livengood-Wu integral is past one.
        let ivc = b.model.valves.intake.close_angle().to_degrees() as usize;
        let at = (ivc..ivc + 360)
            .map(|i| i % PHASE_CELLS)
            .find(|&i| cells[i].knock_integral >= 1.0);
        let event = at.map_or("never".to_string(), |i| {
            format!(
                "{} deg ATDC with x_b {:.3}",
                i as i64 - 360,
                cells[i].burned_fraction
            )
        });
        let _ = writeln!(
            o,
            "{:<16} {rpm:.0} retard {} : knock_retard {:.1} deg, IVC T {:.0} K, knocks {event}; ca50 {:.0} pmax {:.1} imep {:.2} T {:.0} Nm egt {:.0}",
            preset.name,
            if off { "off" } else { "on " },
            b.ecu.knock_retard,
            b.master.latch.temperature,
            m.ca50,
            m.pmax,
            m.imep,
            m.torque,
            m.egt
        );
    }
    o
}

/// Wall time of one RK4 substep over whole breathing, burning cycles.
fn cost(preset: &EnginePreset) -> String {
    let mut b = preset.block(Environment::default());
    for _ in 0..480 {
        b.update(1.0 / 480.0, 3000.0);
    }
    let (model, ports, omega) = (b.model, b.port_conditions(), 3000.0 * PI / 30.0);
    let solver = Rk4Solver::default();
    let (mut best, steps) = (f64::MAX, 720 * 200);
    for _ in 0..7 {
        let mut st = b.master;
        let start = std::time::Instant::now();
        for _ in 0..steps {
            st = solver.substep(&model, std::hint::black_box(&st), omega, deg(1.0), &ports);
        }
        std::hint::black_box(st);
        best = best.min(start.elapsed().as_secs_f64() / steps as f64);
    }
    format!(
        "cost {:<16} {:.0} ns per substep\n",
        preset.name,
        best * 1e9
    )
}

fn main() {
    let named = |name: &str| EnginePreset::find_by_name(name).expect("preset");
    let engines: [(&str, Kind, [f64; 3]); 7] = [
        ("Inline-4", Kind::NaSi, [1500.0, 3500.0, 6000.0]),
        ("Cross-plane V8", Kind::NaSi, [1500.0, 3500.0, 5500.0]),
        ("Flat-plane V8", Kind::NaSi, [1500.0, 4500.0, 7000.0]),
        ("V12", Kind::NaSi, [1500.0, 4000.0, 6500.0]),
        ("Turbo Inline-4", Kind::TurboSi, [2000.0, 3500.0, 5500.0]),
        ("Turbodiesel I4", Kind::Diesel, [1500.0, 2500.0, 4000.0]),
        ("Big Single", Kind::NaSi, [2000.0, 4000.0, 6000.0]),
    ];
    let start = std::time::Instant::now();
    let want = |s: &str| {
        let args: Vec<String> = std::env::args().skip(1).collect();
        args.is_empty() || args.iter().any(|a| a == s)
    };
    let mut jobs: Vec<Box<dyn FnOnce() -> String + Send>> = Vec::new();
    if want("table") {
        for (name, kind, speeds) in engines {
            let p = named(name);
            jobs.push(Box::new(move || main_table(&p, kind, &speeds)));
        }
    }
    if want("conservation") {
        jobs.push(Box::new(|| {
            "\n--- cylinder first-law ledger (frozen ports, 0.25 deg), % of fuel energy ---\n"
                .into()
        }));
        for (name, _, speeds) in engines {
            let p = named(name);
            jobs.push(Box::new(move || conservation(&p, speeds[1])));
        }
    }
    if want("knock") {
        for (name, _, speeds) in engines {
            let p = named(name);
            jobs.push(Box::new(move || knock_report(&p, speeds[1])));
        }
    }
    if want("idle") {
        jobs.push(Box::new(idle_report));
    }
    if want("convergence") {
        for (name, rpm, thr) in [
            ("Inline-4", 3500.0, 1.0),
            ("Inline-4", 1500.0, 0.25),
            ("Cross-plane V8", 5500.0, 1.0),
            ("Big Single", 4000.0, 1.0),
        ] {
            let p = named(name);
            jobs.push(Box::new(move || convergence(&p, rpm, thr)));
        }
    }

    if std::env::args().any(|a| a == "cost") {
        for name in ["Inline-4", "Turbodiesel I4"] {
            print!("{}", cost(&named(name)));
        }
    }

    // Two workers, output kept in job order.
    let queue = std::sync::Mutex::new(jobs.into_iter().enumerate().collect::<Vec<_>>());
    let done = std::sync::Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..2 {
            s.spawn(|| loop {
                let job = {
                    let mut q = queue.lock().unwrap();
                    if q.is_empty() {
                        break;
                    }
                    q.remove(0)
                };
                let text = (job.1)();
                done.lock().unwrap().push((job.0, text));
            });
        }
    });
    let mut done = done.into_inner().unwrap();
    done.sort_by_key(|d| d.0);
    for (_, text) in done {
        print!("{text}");
    }
    eprintln!("elapsed {:.1}s", start.elapsed().as_secs_f64());
}
