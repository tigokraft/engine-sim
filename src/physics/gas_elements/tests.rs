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

/// Attenuation of a small pulse in a long lined pipe of 63 mm bore at 800 K,
/// from two stations 0.2 m apart, at each of `hz` [dB/m].
fn lined_attenuation(depth: f64, hz: &[f64]) -> Vec<f64> {
    let (bore, dt, dx) = (0.063_f64, 1.0e-5, 0.02);
    let area = std::f64::consts::FRAC_PI_4 * bore * bore;
    let still = Primitive {
        density: gas().density(PRESSURE, 800.0, 1.0),
        velocity: 0.0,
        pressure: PRESSURE,
        burned_fraction: 1.0,
    };
    let c = gas().sound_speed(&still);
    let pipe = |length: f64| {
        let cells = (length / dx).round() as usize;
        let mut duct = GasDuct::new(length, &vec![area; cells + 1], gas());
        duct.fill(still);
        duct
    };
    let mut network = GasNetwork::new(gas());
    let mut ahead = pipe(8.0);
    for i in 0..ahead.cells() {
        let x = (i as f64 + 0.5) * dx;
        let dp = 50.0 * (-0.5 * ((x - 5.0) / 0.05).powi(2)).exp();
        let mut w = still;
        w.pressure += dp;
        w.density += dp / (c * c);
        ahead.set_cell(i, w);
    }
    let ahead = network.add_duct(ahead);
    let lined = network.add_duct(pipe(2.0));
    let behind = network.add_duct(pipe(6.0));
    network.join((ahead, End::Right), (lined, End::Left));
    network.join((lined, End::Right), (behind, End::Left));
    network.add_lining(lined, depth);
    let (mut near, mut far) = (Vec::new(), Vec::new());
    for _ in 0..(9.0 / c / dt) as usize {
        network.step(dt).unwrap();
        near.push(network.duct(lined).cell(10).pressure - PRESSURE);
        far.push(network.duct(lined).cell(20).pressure - PRESSURE);
    }
    let (near, far) = ((near, dt), (far, dt));
    hz.iter()
        .map(|&hz| 100.0 * (component(&near, hz) / component(&far, hz)).log10())
        .collect()
}

/// Against the least attenuated mode of the axisymmetric bulk-reacting
/// silencer without flow (Selamet, Xu, Lee and Huff, 2004): a core of radius
/// `a`, wool to radius `b` with a rigid shell, a perforate between them,
///
/// ```text
/// k1^2 = k0^2 - kz^2,  k2^2 = k^2 - kz^2
/// p1'/p1 = (rho~/rho) / (p2/p2' - rho c zeta / (j omega rho~))   at r = a
/// p1 = J0(k1 r),  p2 = J0(k2 r) Y1(k2 b) - J1(k2 b) Y0(k2 r)
/// ```
///
/// with Miki's `rho~` and `k` at 10 000 Pa s/m^2 cold, the perforate of Sullivan
/// and Crocker with the wool's load of Kirby and Cummings, and `kz` solved
/// numerically outside this crate at c = 551.53 m/s, rho = 0.4374 kg/m^3.
#[test]
fn a_lining_attenuates_as_a_bulk_reacting_silencer_does() {
    let hz = [250.0, 500.0, 1_000.0, 2_000.0];
    for (depth, theory) in [
        (0.04, [11.5, 32.0, 72.2, 137.4]),
        (0.075, [26.3, 52.0, 86.9, 115.8]),
    ] {
        for ((&hz, expected), measured) in hz.iter().zip(theory).zip(lined_attenuation(depth, &hz))
        {
            println!("lining {depth} m, {hz} Hz: {measured:.1} dB/m, {expected:.1} in theory");
            assert!(
                (measured / expected - 1.0).abs() < 0.2,
                "{depth} m at {hz} Hz: {measured} against {expected}"
            );
        }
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
        force_mean_square, loss_force_mean_square, openness, source_strength, Separation,
        ENTRY_LOSS,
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

    /// Mean square of the pressure in the octave about each of `octaves` [Pa^2],
    /// downstream of a bend's source in a pipe too long for anything to come
    /// back, and what the formula gives there, over several seeds.
    fn bend_octaves(loss: f64, velocity: f64, octaves: &[f64]) -> Vec<(f64, f64)> {
        let (area, rate, dx) = (3.0e-3, 48_000.0, 0.005);
        let length: f64 = 30.0;
        let cells = (length / dx).round() as usize;
        let w = Primitive {
            velocity,
            ..still()
        };
        let mass = w.density * velocity * area;
        let flux = Flux {
            mass,
            momentum: (w.density * velocity * velocity + w.pressure) * area,
            energy: mass * (gas().enthalpy(TEMPERATURE, 0.0) + 0.5 * velocity * velocity),
            burned: 0.0,
        };
        let (source, probe) = (cells / 2, cells / 2 + (0.5 / dx) as usize);
        // Downstream is whichever way the gas goes.
        let probe = if velocity > 0.0 { probe } else { cells - probe };
        let mut measured = vec![0.0; octaves.len()];
        let seeds = 8;
        for seed in 0..seeds {
            let mut pipe = GasDuct::new(length, &vec![area; cells + 1], gas());
            pipe.fill(w);
            pipe.set_boundary(End::Left, Boundary::Flux(flux));
            pipe.set_boundary(End::Right, Boundary::Flux(flux));
            let mut network = GasNetwork::new(gas());
            let id = network.add_duct(pipe);
            let mut bend = Separation::bend(id, source, loss, rate, 11 + seed);
            let mut time = 0.0;
            let mut record = Vec::new();
            // The source's start has left the probe by the first sample kept,
            // and nothing is back off the ends by the last.
            for sample in 0..3_840 {
                while time < (f64::from(sample) + 1.0) / rate {
                    let h = network
                        .advance((f64::from(sample) + 1.0) / rate - time)
                        .unwrap();
                    time += h;
                    bend.apply(network.duct_mut(id), time, h);
                }
                if sample >= 480 {
                    record.push(network.duct(id).cell(probe).pressure);
                }
            }
            let n = record.len();
            let mean = record.iter().sum::<f64>() / n as f64;
            for (sum, &centre) in measured.iter_mut().zip(octaves) {
                let width = rate / n as f64;
                let (from, to) = (
                    (centre / std::f64::consts::SQRT_2 / width).ceil() as usize,
                    (centre * std::f64::consts::SQRT_2 / width).ceil() as usize,
                );
                for k in from..to {
                    let (mut re, mut im) = (0.0, 0.0);
                    for (i, p) in record.iter().enumerate() {
                        let phase = std::f64::consts::TAU * (k * i % n) as f64 / n as f64;
                        re += (p - mean) * phase.cos();
                        im += (p - mean) * phase.sin();
                    }
                    *sum += 2.0 * (re * re + im * im) / (n * n) as f64 / f64::from(seeds);
                }
            }
        }
        octaves
            .iter()
            .zip(measured)
            .map(|(&f, measured)| {
                let force = loss_force_mean_square(loss, f, w.density, velocity.abs(), area);
                (measured, force / (4.0 * area * area))
            })
            .collect()
    }

    /// How far the octaves downstream of a bend are from the formula's, with
    /// the flow either way [dB].
    fn bend_errors(octaves: &[f64]) -> Vec<f64> {
        let mut errors = Vec::new();
        for velocity in [30.0, -30.0] {
            let found = bend_octaves(0.21, velocity, octaves);
            for (f, (measured, expected)) in octaves.iter().zip(found) {
                let db = 10.0 * (measured / expected).log10();
                println!("{velocity} m/s, {f} Hz: {db:+.2} dB");
                errors.push(db);
            }
        }
        errors
    }

    /// Up to a Strouhal number of one, where the spectrum is level (850 Hz
    /// here), the pipe downstream of a bend holds the formula's octaves.
    #[test]
    fn a_bend_sounds_as_the_formula_says_either_way() {
        let errors = bend_errors(&[250.0, 500.0]);
        assert!(errors.iter().all(|db| db.abs() < 1.5), "{errors:?}");
    }

    /// Above it the formula falls 8.4 dB an octave, and the noise generator's
    /// octave filters fall only 6, so the lower bands' skirts hide it: about
    /// 10 dB too much at 2 kHz and 15 at 4 kHz. The same holds at the entries.
    #[test]
    #[ignore = "the noise generator cannot follow the source's fall above St = 1"]
    fn a_bend_follows_the_formula_above_its_strouhal_number() {
        let errors = bend_errors(&[1_000.0, 2_000.0, 4_000.0]);
        assert!(errors.iter().all(|db| db.abs() < 1.5), "{errors:?}");
    }
}

mod bend_loss {
    use super::*;
    use crate::physics::gas_duct::Boundary;
    use crate::physics::gas_elements::bend::Bends;
    use crate::physics::plumbing::{bend_loss, BendSpan};

    /// Idelchik's diagram 6-1, at its own points.
    #[test]
    fn the_coefficient_is_the_published_one() {
        let at = bend_loss;
        assert!((at(90.0, 1.0) - 0.21).abs() < 1e-12);
        assert!((at(90.0, 4.0) - 0.105).abs() < 1e-12);
        assert!((at(30.0, 1.0) - 0.45 * 0.21).abs() < 1e-12);
        assert!((at(180.0, 1.0) - 1.4 * 0.21).abs() < 1e-12);
        assert!((at(90.0, 0.5) - 0.21 * 2.0_f64.powf(2.5)).abs() < 1e-12);
        assert_eq!(at(0.0, 1.0), 0.0);
        for (below, above) in [(69.999, 70.001), (89.999, 90.001), (99.999, 100.001)] {
            assert!((at(below, 2.0) - at(above, 2.0)).abs() < 1e-5);
        }
    }

    /// The loss of total pressure in a steady flow through a bend of `loss`,
    /// driven `toward` one end or the other, over the dynamic head in it.
    fn steady(loss: f64, toward: f64) -> (f64, f64) {
        let mut pipe = duct(1.0, 3.0e-3);
        let speed = 60.0;
        let open = |pressure| Boundary::Open {
            pressure,
            temperature: TEMPERATURE,
            burned_fraction: 0.0,
        };
        let head = 0.5 * still().density * speed * speed;
        let high = open(PRESSURE + (1.0 + loss) * head);
        let (left, right) = if toward > 0.0 {
            (high, open(PRESSURE))
        } else {
            (open(PRESSURE), high)
        };
        pipe.set_boundary(End::Left, left);
        pipe.set_boundary(End::Right, right);
        let mut network = GasNetwork::new(gas());
        let id = network.add_duct(pipe);
        let span = BendSpan {
            from: 0.4,
            to: 0.6,
            loss,
        };
        network.add_bend(id, span);
        let total = |w: Primitive| {
            let t = gas().temperature(w.pressure, w.density, w.burned_fraction);
            let g = gas().gamma(t, w.burned_fraction);
            let mach = w.velocity / gas().sound_speed(&w);
            w.pressure * (1.0 + 0.5 * (g - 1.0) * mach * mach).powf(g / (g - 1.0))
        };
        let (mut drop, mut q, mut velocity) = (0.0, 0.0, 0.0);
        for step in 0..20_000 {
            network.step(1.0e-4).unwrap();
            if step >= 15_000 {
                let duct = network.duct(id);
                let (a, b) = (duct.cell(25), duct.cell(75));
                let middle = duct.cell(50);
                drop += toward * (total(a) - total(b));
                q += 0.5 * middle.density * middle.velocity * middle.velocity;
                velocity += middle.velocity;
            }
        }
        (drop / q, velocity / 5_000.0)
    }

    /// Both ways, the flow loses the coefficient's share of its dynamic head.
    #[test]
    fn a_steady_flow_loses_the_coefficient_times_its_head() {
        let loss = bend_loss(90.0, 1.0);
        for toward in [1.0, -1.0] {
            let (measured, velocity) = steady(loss, toward);
            println!("toward {toward}: K {measured:.4} of {loss:.4} at {velocity:.1} m/s");
            assert!(velocity * toward > 30.0, "{velocity}");
            assert!((measured / loss - 1.0).abs() < 0.05, "{measured} of {loss}");
        }
    }

    /// A closed pipe with its gas moving: a bend keeps mass and energy.
    #[test]
    fn a_bend_keeps_mass_and_energy() {
        for speed in [150.0, -150.0] {
            let mut network = GasNetwork::new(gas());
            let mut pipe = duct(0.3, 3.0e-3);
            pipe.fill(Primitive {
                velocity: speed,
                ..still()
            });
            let id = network.add_duct(pipe);
            let span = BendSpan {
                from: 0.0,
                to: 0.3,
                loss: 0.3,
            };
            network.add_bend(id, span);
            let (mass, energy) = (network.total_mass(), network.total_energy());
            for _ in 0..2_000 {
                network.step(1.0e-5).unwrap();
                // The reference of the energy may put the total below zero.
                assert!(network.total_energy() - energy <= 1e-10 * energy.abs());
            }
            assert!((network.total_mass() / mass - 1.0).abs() < 1e-10);
            assert!((network.total_energy() / energy - 1.0).abs() < 1e-10);
        }
    }

    /// A drag far stronger than a substep can follow stops the gas and never
    /// turns it round.
    #[test]
    fn a_bend_only_slows_the_gas() {
        for speed in [100.0, -100.0] {
            let w = Primitive {
                velocity: speed,
                ..still()
            };
            let mut pipe = duct(0.3, 3.0e-3);
            pipe.fill(w);
            let mut bends = Bends::new(0, &pipe);
            bends.add(
                &pipe,
                BendSpan {
                    from: 0.0,
                    to: 0.3,
                    loss: 1.0e6,
                },
            );
            let before = pipe.total_energy();
            bends.apply(&mut pipe, 1.0);
            let after = pipe.cell(10);
            let along = after.velocity * speed.signum();
            assert!(along > 0.0 && along < 1.0, "{after:?}");
            assert!(after.pressure > w.pressure, "the motion is now heat");
            assert!((pipe.total_energy() / before - 1.0).abs() < 1e-12);
        }
    }
}
