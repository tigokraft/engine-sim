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
//! into CO2, CO, H2O and H2 by the water-gas shift at a fixed constant of 3.5
//! (Heywood, *Internal Combustion Engine Fundamentals*, section 4.9).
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

/// One end of the blend: gas constant and polynomials per kilogram.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Stream {
    /// [J/(kg K)]
    r: f64,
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
        Self { r, low, high }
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
        let phi = if equivalence_ratio.is_finite() {
            equivalence_ratio.clamp(1e-3, 2.0)
        } else {
            1.0
        };
        // Per mole of fuel.
        let stoich_o2 = fuel.carbon + fuel.hydrogen / 4.0;
        let air = stoich_o2 / (phi * AIR[1].1);
        let [n2, o2, ar, co2] = AIR.map(|(_, x)| x * air);

        let unburned = match fuel.vapour {
            Some(vapour) => {
                Stream::from_moles(&[(vapour, 1.0), (&N2, n2), (&O2, o2), (&AR, ar), (&CO2, co2)])
            }
            None => Stream::from_moles(&AIR),
        };

        let carbon = fuel.carbon + co2;
        let water_max = fuel.hydrogen / 2.0;
        let oxygen = 2.0 * (o2 + co2);
        let burned = if phi <= 1.0 {
            Stream::from_moles(&[
                (&CO2, carbon),
                (&H2O, water_max),
                (&O2, (oxygen - 2.0 * carbon - water_max) / 2.0),
                (&N2, n2),
                (&AR, ar),
            ])
        } else {
            // Oxygen left for water and CO once every carbon holds one atom,
            // and `CO (H2O) = K CO2 (H2)` solved for CO.
            let spare = oxygen - 2.0 * carbon;
            let k = WATER_GAS_CONSTANT;
            let a = k - 1.0;
            let b = k * (carbon + water_max - spare) + spare;
            let c = k * carbon * (water_max - spare);
            let co = (b - (b * b - 4.0 * a * c).max(0.0).sqrt()) / (2.0 * a);
            Stream::from_moles(&[
                (&CO2, carbon - co),
                (&CO, co),
                (&H2O, spare + co),
                (&H2, water_max - spare - co),
                (&N2, n2),
                (&AR, ar),
            ])
        };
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
