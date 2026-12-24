use super::*;
use crate::physics::gas_duct::{End, Gas, Primitive};
use crate::physics::gas_junction::GasNetwork;
use crate::physics::gas_mixture::{GasMixture, GASOLINE};

const PRESSURE: f64 = 101_325.0;
const TEMPERATURE: f64 = 300.0;

/// Cell length [m].
const DX: f64 = 0.01;

fn gas() -> Gas {
    Gas::from(GasMixture::new(&GASOLINE, 1.0))
}

fn still() -> Primitive {
    Primitive {
        density: gas().density(PRESSURE, TEMPERATURE, 0.0),
        velocity: 0.0,
        pressure: PRESSURE,
        burned_fraction: 0.0,
    }
}

fn duct(length: f64, area: f64) -> GasDuct {
    let cells = (length / DX).round() as usize;
    let mut duct = GasDuct::new(length, &vec![area; cells + 1], gas());
    duct.fill(still());
    duct
}

/// Pressure against time behind a section `length` long in a long pipe, after a
/// short pulse ahead of it, with `fit` having put whatever it likes on the
/// section. Returns the samples and their spacing.
fn pulse_behind(
    dt: f64,
    length: f64,
    area: f64,
    fit: impl FnOnce(&mut GasNetwork, usize),
) -> (Vec<f64>, f64) {
    let mut network = GasNetwork::new(gas());
    let mut ahead = duct(8.0, area);
    let c = gas().sound_speed(&still());
    for i in 0..ahead.cells() {
        let x = (i as f64 + 0.5) * DX;
        let dp = 200.0 * (-0.5 * ((x - 5.0) / 0.06).powi(2)).exp();
        let mut w = still();
        w.pressure += dp;
        w.density += dp / (c * c);
        ahead.set_cell(i, w);
    }
    let ahead = network.add_duct(ahead);
    let section = network.add_duct(duct(length, area));
    let behind = network.add_duct(duct(6.0, area));
    network.join((ahead, End::Right), (section, End::Left));
    network.join((section, End::Right), (behind, End::Left));
    fit(&mut network, section);
    // Before anything has come back from a closed end.
    let samples = ((3.0 + length + 1.0 + 3.0) / c / dt) as usize;
    let out = (0..samples)
        .map(|_| {
            network.step(dt).unwrap();
            network.duct(behind).cell(100).pressure - PRESSURE
        })
        .collect();
    (out, dt)
}

/// Amplitude of the component at `hz`.
fn component((samples, dt): &(Vec<f64>, f64), hz: f64) -> f64 {
    let (mut re, mut im) = (0.0, 0.0);
    for (k, x) in samples.iter().enumerate() {
        let phase = std::f64::consts::TAU * hz * k as f64 * dt;
        re += x * phase.cos();
        im += x * phase.sin();
    }
    re.hypot(im)
}

#[derive(Clone, Copy)]
struct C(f64, f64);

impl C {
    fn mul(self, o: C) -> C {
        C(self.0 * o.0 - self.1 * o.1, self.0 * o.1 + self.1 * o.0)
    }
    fn div(self, o: C) -> C {
        let n = o.0 * o.0 + o.1 * o.1;
        self.mul(C(o.0 / n, -o.1 / n))
    }
    fn sqrt(self) -> C {
        let r = self.0.hypot(self.1);
        let im = (0.5 * (r - self.0)).max(0.0).sqrt();
        C((0.5 * (r + self.0)).max(0.0).sqrt(), im.copysign(self.1))
    }
}

/// Transmission loss of a uniform section between anechoic pipes of its own
/// area, whose wavenumber is `k sqrt(series shunt)` and whose impedance over
/// the pipes' is `sqrt(series / shunt)`, `series` and `shunt` being what
/// multiplies the density in the momentum and in the continuity equation [dB].
fn transmission_loss(k: f64, length: f64, series: C, shunt: C) -> f64 {
    let kz = C(k * length, 0.0).mul(series.mul(shunt).sqrt());
    let z = series.div(shunt).sqrt();
    let inverse = C(1.0, 0.0).div(z);
    let (cos, sin) = (
        C(kz.0.cos() * kz.1.cosh(), -kz.0.sin() * kz.1.sinh()),
        C(kz.0.sin() * kz.1.cosh(), kz.0.cos() * kz.1.sinh()),
    );
    // cos + j/2 (z + 1/z) sin
    let half = C(0.0, 0.5)
        .mul(C(z.0 + inverse.0, z.1 + inverse.1))
        .mul(sin);
    20.0 * (cos.0 + half.0).hypot(cos.1 + half.1).log10()
}

#[test]
fn a_monolith_loses_what_its_channels_resistance_says() {
    let (length, area) = (0.3, 6.0e-3);
    let d = channel_diameter(400.0, 0.8);
    assert!((d - 1.136e-3).abs() < 2e-6, "{d}");
    let open = pulse_behind(2.0e-5, length, area, |_, _| {});
    let fitted = pulse_behind(2.0e-5, length, area, |n, duct| n.add_monolith(duct, d));
    let c = gas().sound_speed(&still());
    for hz in [100.0, 300.0, 1_000.0] {
        let measured = 20.0 * (component(&open, hz) / component(&fitted, hz)).log10();
        let omega = std::f64::consts::TAU * hz;
        let series = C(1.0, -monolith_resistivity(d) / (still().density * omega));
        let expected = transmission_loss(omega / c, length, series, C(1.0, 0.0));
        println!("monolith {hz} Hz: {measured:.2} dB, {expected:.2} dB expected");
        assert!(
            (measured - expected).abs() < 0.1 * expected + 0.1,
            "{hz} Hz: {measured} against {expected}"
        );
    }
}

/// Friction turns motion into heat and loses neither mass nor energy.
#[test]
fn a_monolith_keeps_mass_and_energy() {
    let mut network = GasNetwork::new(gas());
    let mut pipe = duct(0.3, 3.0e-3);
    let mut w = still();
    w.velocity = 50.0;
    pipe.fill(w);
    let id = network.add_duct(pipe);
    network.add_monolith(id, 1.0e-3);
    let (mass, energy) = (network.total_mass(), network.total_energy());
    for _ in 0..200 {
        network.step(1.0e-5).unwrap();
    }
    assert!((network.total_mass() / mass - 1.0).abs() < 1e-12);
    assert!((network.total_energy() / energy - 1.0).abs() < 1e-12);
}

/// Impedance of the holes and of the Delany-Bazley packing behind them, a plane
/// layer `depth` deep against a rigid shell (Delany and Bazley, Applied
/// Acoustics 3, 1970; `0.01 < rho f / sigma < 1`), as `Z / (rho c)` with the
/// time factor `exp(j omega t)`.
fn delany_bazley(omega: f64, depth: f64, c: f64) -> C {
    let x = still().density * omega / (std::f64::consts::TAU * hot_resistivity());
    let impedance = C(1.0 + 0.0571 * x.powf(-0.754), -0.087 * x.powf(-0.732));
    let k = C(
        omega / c * (1.0 + 0.0978 * x.powf(-0.700)),
        -omega / c * 0.189 * x.powf(-0.595),
    );
    let (re, im) = (k.0 * depth, k.1 * depth);
    let cos = C(re.cos() * im.cosh(), -re.sin() * im.sinh());
    let sin = C(re.sin() * im.cosh(), re.cos() * im.sinh());
    let layer = C(0.0, -1.0 / PACKING_POROSITY)
        .mul(impedance)
        .mul(cos.div(sin));
    C(layer.0, layer.1 + omega * hole_length() / c)
}

/// Substep the lining is checked at [s]: the exchange is split from the fluxes,
/// whose error falls with the step.
const FINE: f64 = 4.0e-6;

/// The lined section against the same wall impedance solved as a uniform duct,
/// and printed beside the textbook porous layer it stands for.
#[test]
fn a_lined_section_loses_what_its_wall_impedance_says() {
    let (length, depth, bore) = (0.4, 0.04, 0.063_f64);
    let area = std::f64::consts::FRAC_PI_4 * bore * bore;
    let open = pulse_behind(FINE, length, area, |_, _| {});
    let fitted = pulse_behind(FINE, length, area, |n, duct| n.add_lining(duct, depth));
    // The step the engine's grid takes, whose splitting error is printed.
    let coarse_open = pulse_behind(2.0e-5, length, area, |_, _| {});
    let coarse = pulse_behind(2.0e-5, length, area, |n, duct| n.add_lining(duct, depth));
    let c = gas().sound_speed(&still());
    let rho = still().density;
    let shell = bore + 2.0 * depth;
    let depth_of_gas = PACKING_POROSITY * (shell * shell - bore * bore) / (4.0 * bore);
    // Continuity of the core: 1 + 4 rho c^2 / (D j omega Z).
    let shunt = |omega: f64, z: C| {
        let add = C(4.0 * c / (bore * omega), 0.0).div(C(0.0, 1.0).mul(z));
        C(1.0 + add.0, add.1)
    };
    for hz in [50.0, 100.0, 200.0, 300.0, 400.0, 800.0] {
        let measured = 20.0 * (component(&open, hz) / component(&fitted, hz)).log10();
        let engine = 20.0 * (component(&coarse_open, hz) / component(&coarse, hz)).log10();
        let omega = std::f64::consts::TAU * hz;
        let mass = rho * (hole_length() + depth / 3.0);
        let wall = C(
            hot_resistivity() * depth / 3.0 / (rho * c),
            (omega * mass - rho * c * c / (omega * depth_of_gas)) / (rho * c),
        );
        let expected = transmission_loss(omega / c, length, C(1.0, 0.0), shunt(omega, wall));
        let textbook = transmission_loss(
            omega / c,
            length,
            C(1.0, 0.0),
            shunt(omega, delany_bazley(omega, depth, c)),
        );
        println!(
            "lining {hz} Hz: {measured:.2} dB, {expected:.2} dB for its impedance, \
             {textbook:.2} dB Delany-Bazley, \
             {engine:.2} dB at a 20 us step"
        );
        assert!(
            (measured - expected).abs() < 0.1 * expected + 0.3,
            "{hz} Hz: {measured} against {expected}"
        );
    }
}

#[test]
fn a_lining_keeps_mass_and_energy() {
    let mut network = GasNetwork::new(gas());
    let mut w = still();
    w.pressure *= 1.3;
    w.density *= 1.2;
    w.velocity = 30.0;
    let id = network.add_duct(duct(0.3, 3.0e-3));
    network.add_lining(id, 0.04);
    for i in 0..15 {
        network.duct_mut(id).set_cell(i, w);
    }
    let (mass, energy) = (network.total_mass(), network.total_energy());
    for _ in 0..300 {
        network.step(1.0e-5).unwrap();
    }
    assert!((network.total_mass() / mass - 1.0).abs() < 1e-10);
    assert!((network.total_energy() / energy - 1.0).abs() < 1e-10);
}

mod flow_noise {
    use super::*;
    use crate::physics::gas_duct::{Boundary, Flux};
    use crate::physics::gas_elements::separation::{
        force_mean_square, openness, source_strength, Separation, ENTRY_LOSS,
    };

    const AREA: f64 = 2.0e-3;
    const RATE: f64 = 48_000.0;

    /// The published spectrum: level to a Strouhal number of one, 28 dB a
    /// decade down above it, on the momentum flux through the vena contracta.
    #[test]
    fn the_source_strength_is_the_published_one() {
        let db = |st: f64| 10.0 * source_strength(st).log10();
        assert!((db(0.1) + 60.0).abs() < 1e-9 && (db(1.0) + 60.0).abs() < 1e-9);
        assert!((db(10.0) + 88.0).abs() < 1e-9);
        assert!((openness(ENTRY_LOSS) - 0.585_786).abs() < 1e-6);
        // Below St = 1 the force goes as the dynamic head, so twice the
        // speed is sixteen times the mean square.
        let at = |u: f64| force_mean_square(125.0, 1.2, u, AREA);
        assert!((at(80.0) / at(40.0) - 16.0).abs() < 1e-9);
        assert_eq!(at(-40.0), 0.0);
    }

    /// A force on the gas of a pipe sends half of it each way, so what arrives
    /// downstream is `F / (2 A)`.
    #[test]
    fn an_entry_sends_half_its_force_down_the_pipe() {
        let speed = 30.0;
        let w = Primitive {
            velocity: speed,
            ..still()
        };
        let mut pipe = duct(12.0, AREA);
        pipe.fill(w);
        let mass = w.density * speed * AREA;
        let flux = Flux {
            mass,
            momentum: (w.density * speed * speed + w.pressure) * AREA,
            energy: mass * (gas().enthalpy(TEMPERATURE, 0.0) + 0.5 * speed * speed),
            burned: 0.0,
        };
        pipe.set_boundary(End::Left, Boundary::Flux(flux));
        pipe.set_boundary(End::Right, Boundary::Flux(flux));
        let mut network = GasNetwork::new(gas());
        let id = network.add_duct(pipe);
        let (source, probe) = (600, 650);
        let mut entry = Separation::at_cell(id, source, 1.0, RATE, 7);
        let (mut time, mut forces, mut pressures) = (0.0, 0.0, 0.0);
        // Ends before anything comes back off the duct's ends.
        while time < 0.03 {
            let h = network.advance(1.0 / RATE).unwrap();
            time += h;
            let force = entry.apply(network.duct_mut(id), time, h);
            if time > 0.004 {
                let p = network.duct(id).cell(probe).pressure - PRESSURE;
                forces += h * force * force;
                pressures += h * p * p;
            }
        }
        let ratio = (pressures / forces).sqrt() * 2.0 * AREA;
        assert!((0.8..1.2).contains(&ratio), "{ratio}");
    }
}
