use super::*;

const MOLAR: [(&str, &Species); 7] = [
    ("N2", &N2),
    ("O2", &O2),
    ("Ar", &AR),
    ("CO2", &CO2),
    ("H2O", &H2O),
    ("CO", &CO),
    ("H2", &H2),
];

/// NIST-JANAF (Chase 1998) as served by the NIST `WebBook`:
/// `(species, T [K], cp [J/(mol K)], h - h(298.15) [kJ/mol])`.
///
/// NASA's water vapour is a later fit than JANAF's (its own note reads `L 8/89`)
/// and sits up to 2 % above it in `cp` and 1 % in `h` at 3000 K.
const JANAF: [(&str, f64, f64, f64); 27] = [
    ("N2", 300.0, 29.12, 0.05),
    ("N2", 1000.0, 32.69, 21.46),
    ("N2", 2000.0, 35.97, 56.14),
    ("N2", 3000.0, 37.03, 92.71),
    ("O2", 300.0, 29.39, 0.05),
    ("O2", 1000.0, 34.86, 22.70),
    ("O2", 2000.0, 37.75, 59.18),
    ("O2", 3000.0, 39.87, 98.01),
    ("Ar", 300.0, 20.79, 0.04),
    ("Ar", 1000.0, 20.79, 14.59),
    ("Ar", 2000.0, 20.79, 35.37),
    ("Ar", 3000.0, 20.79, 56.16),
    ("CO2", 300.0, 37.22, 0.07),
    ("CO2", 1000.0, 54.30, 33.40),
    ("CO2", 2000.0, 60.34, 91.44),
    ("CO2", 3000.0, 62.23, 152.8),
    ("H2O", 1000.0, 41.27, 26.00),
    ("H2O", 2000.0, 51.20, 72.79),
    ("H2O", 3000.0, 55.74, 126.5),
    ("CO", 300.0, 29.15, 0.06),
    ("CO", 1000.0, 33.18, 21.69),
    ("CO", 2000.0, 36.21, 56.74),
    ("CO", 3000.0, 37.20, 93.51),
    ("H2", 300.0, 28.85, 0.05),
    ("H2", 1000.0, 30.21, 20.68),
    ("H2", 2000.0, 34.28, 52.95),
    ("H2", 3000.0, 37.09, 88.74),
];

#[test]
fn species_cp_and_enthalpy_match_the_janaf_tables() {
    for (name, t, cp, h) in JANAF {
        let species = MOLAR.iter().find(|(n, _)| *n == name).unwrap().1;
        let gas = Stream::from_moles(&[(species, 1.0)]);
        let got_cp = gas.cp(t) * species.molar_mass;
        let got_h = gas.enthalpy(t) * species.molar_mass / 1000.0;
        let (cp_band, h_band) = if name == "H2O" {
            (0.021, 0.01)
        } else {
            (0.006, 0.004)
        };
        assert!(
            (got_cp - cp).abs() < cp_band * cp,
            "{name} cp at {t} K: {got_cp:.2} against {cp}"
        );
        assert!(
            (got_h - h).abs() < 0.02 + h_band * h,
            "{name} h at {t} K: {got_h:.2} against {h}"
        );
    }
}

/// NIST `WebBook` recommended gas-phase `cp` of iso-octane (Scott 1974).
#[test]
fn fuel_vapour_cp_matches_the_webbook() {
    let gas = Stream::from_moles(&[(&ISOOCTANE, 1.0)]);
    for (t, cp) in [
        (298.15, 188.4),
        (400.0, 244.60),
        (1000.0, 454.80),
        (1500.0, 539.74),
    ] {
        let got = gas.cp(t) * ISOOCTANE.molar_mass;
        assert!(
            (got - cp).abs() < 0.02 * cp,
            "cp at {t} K: {got:.1} against {cp}"
        );
    }
}

fn mixtures() -> impl Iterator<Item = GasMixture> {
    [0.001, 0.67, 1.0, 1.18, 2.0].into_iter().flat_map(|phi| {
        [
            GasMixture::new(&GASOLINE, phi),
            GasMixture::new(&DIESEL, phi),
        ]
    })
}

#[test]
fn enthalpy_energy_and_heat_capacities_agree_with_each_other() {
    for gas in mixtures() {
        for x in [0.0, 0.3, 1.0] {
            assert!(gas.enthalpy(REFERENCE_TEMPERATURE, x).abs() < 1e-6);
            for t in [150.0, 300.0, 999.0, 1800.0, 6500.0] {
                let slope = |f: &dyn Fn(f64) -> f64| (f(t + 0.01) - f(t - 0.01)) / 0.02;
                let cp = slope(&|t| gas.enthalpy(t, x));
                let cv = slope(&|t| gas.internal_energy(t, x));
                assert!((cp - gas.cp(t, x)).abs() < 1e-3 * cp, "cp at {t}");
                assert!((cv - gas.cv(t, x)).abs() < 1e-3 * cv, "cv at {t}");
                let du = gas.internal_energy(t, 1.0) - gas.internal_energy(t, 0.0);
                assert!((du - gas.du_dx(t)).abs() < 1e-6 * du.abs().max(1.0));
            }
        }
    }
}

#[test]
fn temperature_survives_the_round_trip_through_internal_energy() {
    for gas in mixtures() {
        for x in [0.0, 0.5, 1.0] {
            for t in [1.0, 120.0, 298.15, 999.999, 1000.0, 2600.0, 5999.0, 7000.0] {
                let back = gas.temperature_from_u(gas.internal_energy(t, x), x);
                // The two NASA fits meet at 1000 K to within a millikelvin.
                assert!((back - t).abs() < 2e-3, "{t} K came back as {back} K");
            }
        }
    }
}

#[test]
fn an_impossible_energy_returns_a_bound_rather_than_diverging() {
    let gas = GasMixture::new(&GASOLINE, 1.0);
    assert!((gas.temperature_from_u(-1e12, 0.5) - SOLVE_RANGE.0).abs() < 1e-6);
    assert!((gas.temperature_from_u(1e12, 0.5) - SOLVE_RANGE.1).abs() < 1e-6);
}

/// Air is 1.400 and stoichiometric charge and products land where Heywood's
/// figures 4.11 to 4.18 put them.
#[test]
fn gamma_takes_textbook_values() {
    let diesel = GasMixture::new(&DIESEL, 0.67);
    assert!((diesel.gamma(300.0, 0.0) - 1.400).abs() < 0.002);
    let petrol = GasMixture::new(&GASOLINE, 1.0);
    assert!((1.34..1.37).contains(&petrol.gamma(300.0, 0.0)));
    assert!((1.23..1.28).contains(&petrol.gamma(2000.0, 1.0)));
}

/// AFR 12.5 on the 14.7 the cylinder calls stoichiometric.
const RICH: f64 = 14.7 / 12.5;

#[test]
fn rich_products_balance_every_element_at_the_water_gas_equilibrium() {
    for phi in [0.8, 1.0, RICH, 1.4] {
        let p = products(&GASOLINE, phi);
        let [n2, o2, ar, co2] = air_of(&GASOLINE, phi);
        // Exact sums of the same terms: rounding.
        let balance = |out: f64, into: f64| assert!((out - into).abs() < 1e-12 * into, "{phi}");
        balance(p.co2 + p.co, 8.0 + co2);
        balance(2.0 * p.h2o + 2.0 * p.h2, 18.0);
        balance(
            2.0 * p.co2 + p.co + p.h2o + 2.0 * p.o2,
            2.0 * (o2 + co2),
        );
        balance(p.n2 + p.ar, n2 + ar);
        assert!(p.co >= 0.0 && p.h2 >= 0.0 && p.o2 >= 0.0);
        if phi > 1.0 {
            let k = p.co * p.h2o / (p.co2 * p.h2);
            assert!((k - 3.5).abs() < 1e-9, "K {k}");
            assert!(p.o2 == 0.0);
        }
    }
}

#[test]
fn a_rich_charge_releases_what_the_hand_calculation_gives() {
    let lhv = 44.0e6;
    assert!((heat_fraction(&GASOLINE, 1.0, lhv) - 1.0).abs() < 1e-12);
    assert!((heat_fraction(&GASOLINE, 0.8, lhv) - 1.0).abs() < 1e-12);
    // By hand, per mole of C8H18 at phi = 14.7 / 12.5: 10.627 mol of O2 in the
    // air and 0.0213 of CO2, so 3.746 mol of CO and H2 together. `K = 3.5`
    // splits them into 2.640 of CO and 1.106 of H2. Burnt out they would give
    // 282.98 and 241.83 kJ/mol more (NIST-JANAF formation enthalpies), of
    // 44 MJ/kg times 0.114232 kg/mol.
    let hand = 1.0 - (2.640 * 282_980.0 + 1.106 * 241_830.0) / (lhv * 0.114232);
    let got = heat_fraction(&GASOLINE, RICH, lhv);
    println!("heat fraction at AFR 12.5: {got:.5}, by hand {hand:.5}");
    // The hand figures carry four digits.
    assert!((got - hand).abs() < 3e-4, "{got} against {hand}");
}
