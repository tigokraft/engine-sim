//! Temperature- and composition-dependent ideal-gas properties of the cylinder
//! charge: fresh charge and burnt products, mixed by mass fraction.
//!
//! # Source
//!
//! Species properties are the NASA seven-coefficient polynomials of B. J.
//! McBride, S. Gordon and M. A. Reno, *Coefficients for Calculating
//! Thermodynamic and Transport Properties of Individual Species*, NASA
//! TM-4513 (1993), <https://ntrs.nasa.gov/citations/19940013151>, taken from
//! the `nasa_gas.yaml` conversion distributed with Cantera. The tests check
//! them against the NIST-JANAF tables (M. W. Chase, 1998) and, for the fuel,
//! the NIST `WebBook` gas-phase `cp`.
//!
//! # Composition
//!
//! Composition is frozen. Fresh charge is dry air, plus fuel vapour on a
//! port-injected engine; an injected-late (diesel) charge is air alone. Burnt
//! gas is the product of complete combustion when lean, and when rich splits
//! into CO2, CO, H2O and H2 by the water-gas shift at a fixed constant of 3.5,
//! its value near 1740 K, where the products are taken to freeze (Heywood,
//! *Internal Combustion Engine Fundamentals*, section 4.9). The same products
//! say how much heat a rich charge releases, see [`heat_fraction`].
//!
//! **Dissociation is not included.** Measured against an equilibrium solve on
//! the same data, at stoichiometric the frozen products overstate temperature
//! by about 30 K at 2200 K and 30 bar, 70 K at 2500 K and 50 bar, and 140 K at
//! 2800 K and 70 bar (1.7, 4.9 and 11 % of the fuel energy that would be held
//! in CO, H2, OH, O, H and NO). At an equivalence ratio of 1.18 the figures are
//! 5, 15 and 50 K.
//!
//! # Reference state
//!
//! `h` is the sensible enthalpy from 298.15 K, the temperature the fuel's
//! lower heating value is quoted at, and `u = h - R T`. Heat of combustion is
//! therefore added by the combustion term alone and no formation energy is
//! carried here. Both are per kilogram of mixture.

/// Universal gas constant [J/(mol K)].
pub const UNIVERSAL_GAS_CONSTANT: f64 = 8.314_462_618;

/// Temperature at which sensible enthalpy is zero [K].
pub const REFERENCE_TEMPERATURE: f64 = 298.15;

/// Water-gas shift equilibrium constant assumed for rich products [-].
const WATER_GAS_CONSTANT: f64 = 3.5;

/// Range the polynomials are fitted over; `cp` is held constant outside it [K].
const FIT_RANGE: (f64, f64) = (200.0, 6000.0);
/// Where every species switches from its low set to its high set [K].
const MID_TEMPERATURE: f64 = 1000.0;
/// Bounds of the temperature solve [K].
const SOLVE_RANGE: (f64, f64) = (1.0, 8000.0);

/// One species: `cp/R` polynomial and the enthalpy constant `a6` for the two
/// temperature ranges.
struct Species {
    /// [kg/mol]
    molar_mass: f64,
    low: [f64; 6],
    high: [f64; 6],
}

/// `N2`, 200 to 6000 K.
const N2: Species = Species {
    molar_mass: 0.0280134,
    low: [
        3.53100528,
        -1.23660987e-04,
        -5.02999437e-07,
        2.43530612e-09,
        -1.40881235e-12,
        -1046.97628,
    ],
    high: [
        2.95257626,
        1.39690057e-03,
        -4.92631691e-07,
        7.86010367e-11,
        -4.60755321e-15,
        -923.948645,
    ],
};

/// `O2`, 200 to 6000 K.
const O2: Species = Species {
    molar_mass: 0.0319988,
    low: [
        3.78245636,
        -2.99673415e-03,
        9.847302e-06,
        -9.68129508e-09,
        3.24372836e-12,
        -1063.94356,
    ],
    high: [
        3.66096083,
        6.56365523e-04,
        -1.41149485e-07,
        2.05797658e-11,
        -1.29913248e-15,
        -1215.97725,
    ],
};

/// `Ar`, 200 to 6000 K.
const AR: Species = Species {
    molar_mass: 0.0399480,
    low: [2.5, 0.0, 0.0, 0.0, 0.0, -745.375],
    high: [2.5, 0.0, 0.0, 0.0, 0.0, -745.375],
};

/// `CO2`, 200 to 6000 K.
const CO2: Species = Species {
    molar_mass: 0.0440095,
    low: [
        2.35677352,
        8.98459677e-03,
        -7.12356269e-06,
        2.45919022e-09,
        -1.43699548e-13,
        -4.83719697e+04,
    ],
    high: [
        4.63659493,
        2.74131991e-03,
        -9.95828531e-07,
        1.60373011e-10,
        -9.16103468e-15,
        -4.90249341e+04,
    ],
};

/// `H2O`, 200 to 6000 K.
const H2O: Species = Species {
    molar_mass: 0.0180153,
    low: [
        4.19864056,
        -2.0364341e-03,
        6.52040211e-06,
        -5.48797062e-09,
        1.77197817e-12,
        -3.02937267e+04,
    ],
    high: [
        2.67703787,
        2.97318329e-03,
        -7.7376969e-07,
        9.44336689e-11,
        -4.26900959e-15,
        -2.98858938e+04,
    ],
};

/// `CO`, 200 to 6000 K.
const CO: Species = Species {
    molar_mass: 0.0280101,
    low: [
        3.57953347,
        -6.1035368e-04,
        1.01681433e-06,
        9.07005884e-10,
        -9.04424499e-13,
        -1.4344086e+04,
    ],
    high: [
        3.04848583,
        1.35172818e-03,
        -4.85794075e-07,
        7.88536486e-11,
        -4.69807489e-15,
        -1.42661171e+04,
    ],
};

/// `H2`, 200 to 6000 K.
const H2: Species = Species {
    molar_mass: 0.0020159,
    low: [
        2.34433112,
        7.98052075e-03,
        -1.9478151e-05,
        2.01572094e-08,
        -7.37611761e-12,
        -917.935173,
    ],
    high: [
        2.93286579,
        8.26607967e-04,
        -1.46402335e-07,
        1.54100359e-11,
        -6.88804432e-16,
        -813.065597,
    ],
};

/// `C8H18,isooctane`, 200 to 6000 K.
const ISOOCTANE: Species = Species {
    molar_mass: 0.1142285,
    low: [
        0.815737338,
        0.0732643959,
        1.78300688e-05,
        -6.9358962e-08,
        3.21629382e-11,
        -3.04772862e+04,
    ],
    high: [
        15.9899273,
        0.055318479,
        -1.95267072e-05,
        3.11779172e-09,
        -1.85312577e-13,
        -3.58757973e+04,
    ],
};

/// Mole fractions of dry air.
const AIR: [(&Species, f64); 4] = [
    (&N2, 0.780_84),
    (&O2, 0.209_46),
    (&AR, 0.009_34),
    (&CO2, 0.000_42),
];

/// A hydrocarbon fuel `C_a H_b`.
#[derive(Clone, Copy)]
pub struct Fuel {
    carbon: f64,
    hydrogen: f64,
    /// The vapour premixed into the fresh charge; `None` if injected late.
    vapour: Option<&'static Species>,
}

/// Port-injected pump gasoline, as iso-octane.
pub const GASOLINE: Fuel = Fuel {
    carbon: 8.0,
    hydrogen: 18.0,
    vapour: Some(&ISOOCTANE),
};

/// Directly injected diesel, with the `C12H23` carbon-to-hydrogen ratio.
pub const DIESEL: Fuel = Fuel {
    carbon: 12.0,
    hydrogen: 23.0,
    vapour: None,
};

/// Standard atomic weights of carbon and hydrogen [kg/mol].
const CARBON_MOLAR_MASS: f64 = 0.012011;
const HYDROGEN_MOLAR_MASS: f64 = 0.001008;

impl Species {
    /// Enthalpy of formation at 298.15 K [J/mol], which the enthalpy constant
    /// of the polynomials carries.
    fn formation_enthalpy(&self) -> f64 {
        UNIVERSAL_GAS_CONSTANT * polynomial_enthalpy(&self.low, REFERENCE_TEMPERATURE)
    }
}

/// Burnt products and the air they came from, in moles per mole of fuel.
struct Products {
    co2: f64,
    co: f64,
    h2o: f64,
    h2: f64,
    o2: f64,
    n2: f64,
    ar: f64,
}

/// An equivalence ratio held to the range the products are defined over.
fn held(equivalence_ratio: f64) -> f64 {
    if equivalence_ratio.is_finite() {
        equivalence_ratio.clamp(1e-3, 2.0)
    } else {
        1.0
    }
}

/// `N2`, `O2`, `Ar` and `CO2` of the air one mole of fuel is metered with.
fn air_of(fuel: &Fuel, phi: f64) -> [f64; 4] {
    let stoich_o2 = fuel.carbon + fuel.hydrogen / 4.0;
    let air = stoich_o2 / (phi * AIR[1].1);
    AIR.map(|(_, x)| x * air)
}

/// Complete combustion when lean; when rich, no `O2` and the water-gas shift.
fn products(fuel: &Fuel, phi: f64) -> Products {
    let [n2, o2, ar, co2] = air_of(fuel, phi);
    let carbon = fuel.carbon + co2;
    let water_max = fuel.hydrogen / 2.0;
    let oxygen = 2.0 * (o2 + co2);
    if phi <= 1.0 {
        return Products {
            co2: carbon,
            co: 0.0,
            h2o: water_max,
            h2: 0.0,
            o2: (oxygen - 2.0 * carbon - water_max) / 2.0,
            n2,
            ar,
        };
    }
    // Oxygen left for water and CO once every carbon holds one atom, and
    // `CO (H2O) = K CO2 (H2)` solved for CO.
    let spare = oxygen - 2.0 * carbon;
    let k = WATER_GAS_CONSTANT;
    let a = k - 1.0;
    let b = k * (carbon + water_max - spare) + spare;
    let c = k * carbon * (water_max - spare);
    let co = (b - (b * b - 4.0 * a * c).max(0.0).sqrt()) / (2.0 * a);
    Products {
        co2: carbon - co,
        co,
        h2o: spare + co,
        h2: water_max - spare - co,
        o2: 0.0,
        n2,
        ar,
    }
}

/// Share of the fuel's lower heating value `lhv` [J/kg] that burning to these
/// products releases: one when lean or stoichiometric, and when rich less by
/// what the CO and H2 left over would still give on burning out, from the
/// formation enthalpies at 298.15 K.
pub fn heat_fraction(fuel: &Fuel, equivalence_ratio: f64, lhv: f64) -> f64 {
    let p = products(fuel, held(equivalence_ratio));
    let left = p.co * (CO.formation_enthalpy() - CO2.formation_enthalpy())
        - p.h2 * H2O.formation_enthalpy();
    let molar_mass = fuel.carbon * CARBON_MOLAR_MASS + fuel.hydrogen * HYDROGEN_MOLAR_MASS;
    (1.0 - left / (molar_mass * lhv)).max(0.0)
}

/// One end of the blend: gas constant and polynomials per kilogram.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Stream {
    /// [J/(kg K)]
    r: f64,
    /// Molecular oxygen in it [mol/kg].
    oxygen: f64,
    /// `cp = c0 + c1 T + .. + c4 T^4`; `c5` puts `h(298.15)` at zero.
    low: [f64; 6],
    high: [f64; 6],
}

impl Stream {
    /// A frozen mixture given as moles of each species, in any total.
    fn from_moles(moles: &[(&Species, f64)]) -> Self {
        let mass: f64 = moles.iter().map(|(s, n)| s.molar_mass * n).sum();
        let mut low = [0.0; 6];
        let mut high = [0.0; 6];
        let mut r = 0.0;
        for (species, n) in moles {
            let per_kg = n * UNIVERSAL_GAS_CONSTANT / mass;
            r += per_kg;
            for i in 0..6 {
                low[i] += per_kg * species.low[i];
                high[i] += per_kg * species.high[i];
            }
        }
        let reference = polynomial_enthalpy(&low, REFERENCE_TEMPERATURE);
        low[5] -= reference;
        high[5] -= reference;
        Self {
            r,
            oxygen: 0.0,
            low,
            high,
        }
    }

    /// The same gas, told that `oxygen` moles of O2 are among the `moles` it
    /// was made from.
    fn with_oxygen(mut self, oxygen: f64, moles: &[(&Species, f64)]) -> Self {
        let mass: f64 = moles.iter().map(|(s, n)| s.molar_mass * n).sum();
        self.oxygen = oxygen / mass;
        self
    }

    fn set(&self, temperature: f64) -> &[f64; 6] {
        if temperature < MID_TEMPERATURE {
            &self.low
        } else {
            &self.high
        }
    }

    fn cp(&self, temperature: f64) -> f64 {
        let t = temperature.clamp(FIT_RANGE.0, FIT_RANGE.1);
        let c = self.set(t);
        c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * c[4])))
    }

    fn enthalpy(&self, temperature: f64) -> f64 {
        let t = temperature.clamp(FIT_RANGE.0, FIT_RANGE.1);
        let h = polynomial_enthalpy(self.set(t), t);
        if t == temperature {
            h
        } else {
            h + self.cp(t) * (temperature - t)
        }
    }
}

fn polynomial_enthalpy(c: &[f64; 6], t: f64) -> f64 {
    c[5] + t * (c[0] + t * (c[1] / 2.0 + t * (c[2] / 3.0 + t * (c[3] / 4.0 + t * c[4] / 5.0))))
}

/// Fresh charge and burnt products for one fuel at one equivalence ratio.
///
/// Every property takes the burnt mass fraction `x` and is linear in it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasMixture {
    unburned: Stream,
    burned: Stream,
}

impl GasMixture {
    /// Properties at an equivalence ratio, held within `0.001..=2`.
    pub fn new(fuel: &Fuel, equivalence_ratio: f64) -> Self {
        let phi = held(equivalence_ratio);
        let [n2, o2, ar, co2] = air_of(fuel, phi);

        let unburned = match fuel.vapour {
            Some(vapour) => {
                let moles = [(vapour, 1.0), (&N2, n2), (&O2, o2), (&AR, ar), (&CO2, co2)];
                Stream::from_moles(&moles).with_oxygen(o2, &moles)
            }
            None => Stream::from_moles(&AIR).with_oxygen(AIR[1].1, &AIR),
        };

        let p = products(fuel, phi);
        let moles = [
            (&CO2, p.co2),
            (&CO, p.co),
            (&H2O, p.h2o),
            (&H2, p.h2),
            (&O2, p.o2),
            (&N2, p.n2),
            (&AR, p.ar),
        ];
        let burned = Stream::from_moles(&moles).with_oxygen(p.o2, &moles);
        Self { unburned, burned }
    }

    fn blend(x: f64, unburned: f64, burned: f64) -> f64 {
        unburned + x.clamp(0.0, 1.0) * (burned - unburned)
    }

    /// Specific gas constant [J/(kg K)].
    pub fn r(&self, x: f64) -> f64 {
        Self::blend(x, self.unburned.r, self.burned.r)
    }

    /// Constant-pressure specific heat [J/(kg K)].
    /// The share of its molecules that are O2 [-].
    pub fn oxygen_fraction(&self, x: f64) -> f64 {
        Self::blend(x, self.unburned.oxygen, self.burned.oxygen) * UNIVERSAL_GAS_CONSTANT
            / self.r(x)
    }

    pub fn cp(&self, temperature: f64, x: f64) -> f64 {
        Self::blend(
            x,
            self.unburned.cp(temperature),
            self.burned.cp(temperature),
        )
    }

    /// Constant-volume specific heat [J/(kg K)].
    pub fn cv(&self, temperature: f64, x: f64) -> f64 {
        self.cp(temperature, x) - self.r(x)
    }

    /// Ratio of specific heats [-].
    pub fn gamma(&self, temperature: f64, x: f64) -> f64 {
        let cp = self.cp(temperature, x);
        cp / (cp - self.r(x))
    }

    /// Sensible enthalpy from 298.15 K [J/kg].
    pub fn enthalpy(&self, temperature: f64, x: f64) -> f64 {
        Self::blend(
            x,
            self.unburned.enthalpy(temperature),
            self.burned.enthalpy(temperature),
        )
    }

    /// Sensible internal energy, `h - R T` [J/kg].
    pub fn internal_energy(&self, temperature: f64, x: f64) -> f64 {
        self.enthalpy(temperature, x) - self.r(x) * temperature
    }

    /// `du/dx` at constant temperature, `u_burned - u_unburned` [J/kg].
    pub fn du_dx(&self, temperature: f64) -> f64 {
        self.burned.enthalpy(temperature)
            - self.unburned.enthalpy(temperature)
            - (self.burned.r - self.unburned.r) * temperature
    }

    /// Temperature holding `internal_energy` at burnt fraction `x` [K].
    ///
    /// Newton's method inside a shrinking bracket, falling back to bisection
    /// when a step leaves it; `u` rises monotonically, so this cannot diverge.
    /// An energy outside `1..=8000` K returns the nearer bound.
    pub fn temperature_from_u(&self, internal_energy: f64, x: f64) -> f64 {
        let (mut low, mut high) = SOLVE_RANGE;
        let mut t = MID_TEMPERATURE;
        for _ in 0..64 {
            let error = self.internal_energy(t, x) - internal_energy;
            if error > 0.0 {
                high = t;
            } else {
                low = t;
            }
            let mut next = t - error / self.cv(t, x);
            if !(next > low && next < high) {
                next = 0.5 * (low + high);
            }
            if (next - t).abs() < 1e-9 {
                return next;
            }
            t = next;
        }
        t
    }
}

#[cfg(test)]
mod tests;
