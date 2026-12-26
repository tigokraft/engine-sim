//! Metals read from material files, and the wall a part of the exhaust is made
//! of.
//!
//! A metal is a file, `materials/<name>.toml`, with `density` [kg/m^3],
//! `youngs_modulus` [Pa] and `poisson_ratio` [-]. No value of any metal is in
//! the code: the shipped ones are read the same way as a user's own. A name
//! that ends in `.toml` is taken as the path of the file itself.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

use serde::Deserialize;

/// The wall of a part that states none: this thick [m] [est] ...
pub const DEFAULT_WALL_THICKNESS: f64 = 0.0015;
/// ... and of this metal [est], the usual one for a road car's exhaust.
pub const DEFAULT_WALL_METAL: &str = "stainless_1.4301";

/// A metal's properties, as its file has them [SI].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Metal {
    /// The name it was asked for by.
    pub name: &'static str,
    /// [kg/m^3].
    pub density: f64,
    /// [Pa].
    pub youngs_modulus: f64,
    /// [-].
    pub poisson_ratio: f64,
}

/// A wall [SI].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wall {
    /// [m].
    pub thickness: f64,
    pub metal: Metal,
}

#[derive(Deserialize)]
struct MetalFile {
    density: f64,
    youngs_modulus: f64,
    poisson_ratio: f64,
}

/// One copy of each name for the life of the program, so that a [`Metal`] can
/// be copied.
pub(crate) fn intern(name: &str) -> &'static str {
    static NAMES: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());
    let mut names = NAMES
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some(&known) = names.iter().find(|&&n| n == name) {
        return known;
    }
    let name: &'static str = Box::leak(name.into());
    names.push(name);
    name
}

/// Where the file of the metal `name` is: under `materials/` here, else in the
/// source tree.
fn path_of(name: &str) -> PathBuf {
    if name.ends_with(".toml") {
        return PathBuf::from(name);
    }
    let local = Path::new("materials").join(format!("{name}.toml"));
    if local.exists() {
        local
    } else {
        Path::new(env!("CARGO_MANIFEST_DIR")).join(local)
    }
}

impl Metal {
    /// The metal `name`, or an error naming the file and what is wrong with it.
    pub fn load(name: &str) -> Result<Self, String> {
        let path = path_of(name);
        let at = path.display();
        let text = fs::read_to_string(&path)
            .map_err(|why| format!("material '{name}': cannot read {at}: {why}"))?;
        let file: MetalFile =
            toml::from_str(&text).map_err(|why| format!("material '{name}' ({at}): {why}"))?;
        for (field, value, low, high) in [
            ("density", file.density, 500.0, 25_000.0),
            ("youngs_modulus", file.youngs_modulus, 1.0e9, 1.0e12),
            ("poisson_ratio", file.poisson_ratio, 0.0, 0.5),
        ] {
            if !(low..=high).contains(&value) {
                return Err(format!(
                    "material '{name}' ({at}): {field} is {value}, outside {low} to {high}"
                ));
            }
        }
        Ok(Self {
            name: intern(name),
            density: file.density,
            youngs_modulus: file.youngs_modulus,
            poisson_ratio: file.poisson_ratio,
        })
    }

    /// Speed of a longitudinal wave in a plate of it [m/s].
    pub fn plate_wave_speed(&self) -> f64 {
        (self.youngs_modulus / (self.density * (1.0 - self.poisson_ratio.powi(2)))).sqrt()
    }
}

impl Wall {
    /// The wall of a part that states none.
    ///
    /// # Panics
    ///
    /// If the default metal's file cannot be read.
    pub fn standard() -> Self {
        static STANDARD: OnceLock<Wall> = OnceLock::new();
        *STANDARD.get_or_init(|| Wall {
            thickness: DEFAULT_WALL_THICKNESS,
            metal: Metal::load(DEFAULT_WALL_METAL).unwrap_or_else(|why| panic!("{why}")),
        })
    }

    /// The wall a file states by its `thickness` and `metal`: `None` where it
    /// states neither, and the standard one's for the one it leaves out.
    pub fn from_file_fields(
        thickness: Option<f64>,
        metal: Option<&str>,
    ) -> Result<Option<Self>, String> {
        if thickness.is_none() && metal.is_none() {
            return Ok(None);
        }
        let thickness = thickness.unwrap_or(DEFAULT_WALL_THICKNESS);
        if !(thickness > 0.0 && thickness < 0.05) {
            return Err(format!(
                "wall_thickness must be above 0 and under 0.05 m, not {thickness}"
            ));
        }
        let metal = Metal::load(metal.unwrap_or(DEFAULT_WALL_METAL))?;
        Ok(Some(Self { thickness, metal }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_shipped_metal_loads_and_is_a_metal() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("materials");
        let mut seen = 0;
        for entry in fs::read_dir(dir).unwrap() {
            let path = entry.unwrap().path();
            let metal = Metal::load(path.to_str().unwrap()).unwrap();
            let c = metal.plate_wave_speed();
            assert!((3000.0..7000.0).contains(&c), "{path:?}: {c} m/s");
            seen += 1;
        }
        assert!(seen >= 2);
    }

    #[test]
    fn a_missing_name_or_field_is_named() {
        let why = Metal::load("unobtainium").unwrap_err();
        assert!(why.contains("unobtainium"), "{why}");
        let path = std::env::temp_dir().join(format!("half_metal_{}.toml", std::process::id()));
        fs::write(&path, "density = 2700.0\nyoungs_modulus = 70.0e9\n").unwrap();
        let why = Metal::load(path.to_str().unwrap()).unwrap_err();
        fs::remove_file(&path).unwrap();
        assert!(why.contains("poisson_ratio"), "{why}");
    }

    #[test]
    fn an_engine_file_takes_its_walls_from_material_files() {
        use crate::bench::EnginePreset;
        let text =
            fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("engines/bmw_s65.toml"))
                .unwrap();
        // Without the walls the file states, so that the test states its own.
        let text: String = text
            .lines()
            .filter(|line| !line.starts_with("wall_"))
            .map(|line| format!("{line}\n"))
            .collect();
        let with = |fields: &str| {
            let tail = format!("[exhaust.tailpipe]\n{fields}\n");
            EnginePreset::from_toml(&text.replace("[exhaust.tailpipe]\n", &tail))
        };
        let pipe = with("wall_thickness = 0.002\nwall_material = \"mild_steel\"")
            .unwrap()
            .exhaust
            .tailpipe;
        let wall = pipe.wall.unwrap();
        assert_eq!(wall.thickness, 0.002);
        assert_eq!(wall.metal, Metal::load("mild_steel").unwrap());
        let why = with("wall_material = \"unobtainium\"").unwrap_err();
        assert!(why.to_string().contains("unobtainium"), "{why}");
    }
}
