//! Box-shaped surroundings: their dimensions, their surfaces, and where the
//! mirror images of a source sit in them.
//!
//! Everything is in vehicle coordinates [m] with the car where it always is,
//! so a room is placed around the car and not the other way round. Surface
//! absorption spectra are read from `surfaces/<name>.toml`, and rooms and
//! outdoor environments from `environments/<name>.toml`.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

use serde::Deserialize;

/// Octave bands the surroundings are solved in.
pub const BANDS: usize = 6;

/// Centre frequencies of those bands [Hz].
pub const OCTAVE_CENTRES_HZ: [f32; BANDS] = [125.0, 250.0, 500.0, 1_000.0, 2_000.0, 4_000.0];

/// Atmospheric attenuation at 20 °C and 70 % relative humidity, ISO 9613-2
/// Table 2 [dB/m].
pub const AIR_ATTENUATION_DB_PER_M: [f32; BANDS] = [0.0003, 0.0011, 0.0028, 0.0050, 0.0090, 0.0229];

/// One value per octave band.
pub type Spectrum = [f32; BANDS];

/// Resolves a data file by direct `.toml` path, local `<dir>/<name>.toml`, or
/// the crate's shipped `<dir>/<name>.toml`.
///
/// Says so, once per file, when the local one stands in for a shipped one. Data
/// files are loaded while a synth is set up, never from the audio callback.
pub(crate) fn resolve_data_file(dir: &str, name: &str) -> PathBuf {
    if name.ends_with(".toml") {
        return PathBuf::from(name);
    }
    let local = Path::new(dir).join(format!("{name}.toml"));
    if local.exists() {
        let shipped = Path::new(env!("CARGO_MANIFEST_DIR")).join(&local);
        // In the repository itself the two are one file.
        let replaces = matches!(
            (local.canonicalize(), shipped.canonicalize()),
            (Ok(a), Ok(b)) if a != b
        );
        static TOLD: Mutex<BTreeSet<PathBuf>> = Mutex::new(BTreeSet::new());
        if replaces && TOLD.lock().is_ok_and(|mut told| told.insert(local.clone())) {
            eprintln!("{} replaces the shipped file", local.display());
        }
        local
    } else {
        Path::new(env!("CARGO_MANIFEST_DIR")).join(local)
    }
}

/// Sorted, deduplicated stems of `*.toml` files found in local `<dir>` and
/// the crate's shipped `<dir>`.
pub(crate) fn list_data_names(dir: &str) -> Vec<String> {
    let mut names = BTreeSet::new();
    for root in [
        PathBuf::from(dir),
        Path::new(env!("CARGO_MANIFEST_DIR")).join(dir),
    ] {
        let Ok(entries) = fs::read_dir(root) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.extension().and_then(|e| e.to_str()) == Some("toml") {
                if let Some(stem) = path.file_stem().and_then(|s| s.to_str()) {
                    names.insert(stem.to_string());
                }
            }
        }
    }
    names.into_iter().collect()
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SurfaceFile {
    absorption: Vec<f64>,
}

/// Loads a surface's random-incidence octave-band absorption spectrum from
/// `surfaces/<name>.toml` or a direct `.toml` path.
pub fn load_surface(name: &str) -> Result<Spectrum, String> {
    let path = resolve_data_file("surfaces", name);
    let at = path.display();
    let text = fs::read_to_string(&path)
        .map_err(|why| format!("surface '{name}': cannot read {at}: {why}"))?;
    let file: SurfaceFile =
        toml::from_str(&text).map_err(|why| format!("surface '{name}' ({at}): {why}"))?;
    if file.absorption.len() != BANDS {
        return Err(format!(
            "surface '{name}' ({at}): absorption has {} entries, expected {BANDS} (125 to 4000 Hz)",
            file.absorption.len()
        ));
    }
    let mut out = [0.0f32; BANDS];
    for (i, (&value, slot)) in file.absorption.iter().zip(&mut out).enumerate() {
        if !value.is_finite() || !(0.0..=1.0).contains(&value) {
            return Err(format!(
                "surface '{name}' ({at}): absorption[{i}] is {value}, outside 0 to 1"
            ));
        }
        *slot = value as f32;
    }
    Ok(out)
}

/// Area-weighted mean of the surfaces covering one face, preserving slice order.
pub(crate) fn mix_surfaces(parts: &[(f32, Spectrum)]) -> Spectrum {
    std::array::from_fn(|band| parts.iter().map(|(share, a)| share * a[band]).sum())
}

/// The walls of a box, in the order `-x, +x, -y, +y, floor, ceiling`.
///
/// A missing wall is open air: nothing returns from that direction.
#[derive(Debug, Clone, PartialEq)]
pub struct Room {
    /// Corner of lowest coordinates [m].
    pub lo: [f32; 3],
    /// Corner of highest coordinates [m].
    pub hi: [f32; 3],
    /// Absorption of each surface, or `None` where there is none.
    pub faces: [Option<Spectrum>; 6],
}

impl Room {
    /// Whether `p` is strictly inside every wall there is.
    pub fn contains(&self, p: [f32; 3]) -> bool {
        (0..3).all(|axis| p[axis] > self.lo[axis] && p[axis] < self.hi[axis])
    }

    /// Whether the box is closed, so that it has a volume and a reverberant tail.
    pub fn is_enclosed(&self) -> bool {
        self.faces.iter().all(Option::is_some)
    }

    /// Centre of face `index` and its area. Meaningful only for an enclosed
    /// room.
    pub fn face(&self, index: usize) -> ([f32; 3], f32) {
        let size = self.size();
        let axis = index / 2;
        let mut centre: [f32; 3] = std::array::from_fn(|i| self.lo[i] + 0.5 * size[i]);
        centre[axis] = if index.is_multiple_of(2) {
            self.lo[axis]
        } else {
            self.hi[axis]
        };
        (centre, size[(axis + 1) % 3] * size[(axis + 2) % 3])
    }

    fn size(&self) -> [f32; 3] {
        std::array::from_fn(|axis| self.hi[axis] - self.lo[axis])
    }

    /// Enclosed volume [m^3]. Meaningful only for an enclosed room.
    pub fn volume(&self) -> f32 {
        let [x, y, z] = self.size();
        x * y * z
    }

    /// Total wall area [m^2]. Meaningful only for an enclosed room.
    pub fn surface_area(&self) -> f32 {
        let [x, y, z] = self.size();
        2.0 * (x * y + y * z + z * x)
    }

    /// Mean distance a ray travels between two walls, `4V/S` [m].
    pub fn mean_free_path(&self) -> f32 {
        4.0 * self.volume() / self.surface_area()
    }

    /// Equivalent absorption area in one band [m^2], Eyring's form with the
    /// air's own loss: `-S ln(1 - alpha) + 4 m V`.
    ///
    /// Tends to Sabine's `S alpha` in a hard room, and unlike it stays right in
    /// a dead one. Meaningful only for an enclosed room.
    pub fn absorption_area(&self, band: usize) -> f32 {
        let [x, y, z] = self.size();
        let areas = [y * z, y * z, x * z, x * z, x * y, x * y];
        let total = self.surface_area();
        let mean: f32 = areas
            .iter()
            .zip(&self.faces)
            .map(|(area, face)| area * face.map_or(1.0, |a| a[band]))
            .sum::<f32>()
            / total;
        // Attenuation in decibels per metre to intensity nepers per metre.
        let m = AIR_ATTENUATION_DB_PER_M[band] / (10.0 * std::f32::consts::LOG10_E);
        -total * (1.0 - mean.min(0.99)).ln() + 4.0 * m * self.volume()
    }

    /// Time for the reverberant field to fall 60 dB [s],
    /// `24 ln(10) V / (c A)`.
    pub fn rt60(&self, band: usize, c: f32) -> f32 {
        24.0 * std::f32::consts::LN_10 * self.volume() / (c * self.absorption_area(band))
    }

    /// Every mirror image of a source within `max_path` of `listener`,
    /// including the source itself.
    pub fn images(
        &self,
        source: [f32; 3],
        facing: [f32; 3],
        listener: [f32; 3],
        max_path: f32,
    ) -> Vec<Image> {
        let axes: [Vec<AxisImage>; 3] = std::array::from_fn(|axis| {
            self.axis_images(axis, source[axis], listener[axis], max_path)
        });
        let mut images = Vec::new();
        for x in &axes[0] {
            for y in &axes[1] {
                for z in &axes[2] {
                    let parts = [x, y, z];
                    let position: [f32; 3] = std::array::from_fn(|i| parts[i].position);
                    let path = crate::audio::propagation::distance(position, listener);
                    if path > max_path {
                        continue;
                    }
                    images.push(Image {
                        position,
                        facing: std::array::from_fn(|i| facing[i] * parts[i].sense),
                        bounces: [x.lo, x.hi, y.lo, y.hi, z.lo, z.hi],
                        path,
                    });
                }
            }
        }
        images
    }

    /// Images along one axis, between the walls that bound it.
    fn axis_images(&self, axis: usize, source: f32, listener: f32, reach: f32) -> Vec<AxisImage> {
        let lo_wall = self.faces[2 * axis].is_some();
        let hi_wall = self.faces[2 * axis + 1].is_some();
        let mut out = vec![AxisImage {
            position: source,
            sense: 1.0,
            lo: 0,
            hi: 0,
        }];
        let (lo, hi) = (self.lo[axis], self.hi[axis]);
        match (lo_wall, hi_wall) {
            (true, true) => {
                let length = hi - lo;
                let orders = (reach / length).ceil() as i32 + 1;
                for n in (-orders..=orders).filter(|&n| n != 0) {
                    let odd = n.rem_euclid(2) == 1;
                    let offset = if odd { hi - source } else { source - lo };
                    let position = lo + n as f32 * length + offset;
                    if (position - listener).abs() > reach {
                        continue;
                    }
                    let (more, fewer) = (n.unsigned_abs().div_ceil(2), n.unsigned_abs() / 2);
                    out.push(AxisImage {
                        position,
                        sense: if odd { -1.0 } else { 1.0 },
                        lo: if n > 0 { fewer } else { more },
                        hi: if n > 0 { more } else { fewer },
                    });
                }
            }
            (true, false) => out.push(AxisImage {
                position: 2.0 * lo - source,
                sense: -1.0,
                lo: 1,
                hi: 0,
            }),
            (false, true) => out.push(AxisImage {
                position: 2.0 * hi - source,
                sense: -1.0,
                lo: 0,
                hi: 1,
            }),
            (false, false) => {}
        }
        out
    }
}

/// A car's body as a sound barrier: what each side of the cabin is made of.
///
/// Every surface mass is an estimate from a usual gauge and density (steel
/// 7850 kg/m^3, glass 2500 kg/m^3), and so are the shares and the leak. What is
/// left out, coincidence dips, double-wall resonances and the sound that enters
/// through the engine mounts and suspension, a measured car would have.
#[derive(Debug, Clone, PartialEq)]
pub struct Body {
    /// For each face, in [`Room::faces`] order, two panels as
    /// `(share of the face, surface mass [kg/m^2])`.
    pub faces: [[(f32, f32); 2]; 6],
    /// Open area of seals, grommets and vents as a share of the whole [-].
    pub leak: f32,
}

impl Body {
    /// Share of the incident power one face lets through at `frequency`.
    ///
    /// Each panel follows the field-incidence mass law,
    /// `TL = 20 log10(m f) - 47` dB (Bies and Hansen, Engineering Noise
    /// Control), which cannot pass more than all of it; the leak passes its
    /// share at every frequency and so bounds the loss at `-10 log10(leak)`.
    pub fn transmission(&self, face: usize, frequency: f32) -> f32 {
        let panels: f32 = self.faces[face]
            .iter()
            .map(|&(share, mass)| {
                let loss_db = 20.0 * (mass * frequency).log10() - 47.0;
                share * 10f32.powf(-loss_db / 10.0).min(1.0)
            })
            .sum();
        (panels + self.leak).min(1.0)
    }

    /// Transmission loss of one face [dB].
    pub fn transmission_loss_db(&self, face: usize, frequency: f32) -> f32 {
        -10.0 * self.transmission(face, frequency).log10()
    }
}

struct AxisImage {
    position: f32,
    /// `-1` where an odd number of reflections has mirrored this axis.
    sense: f32,
    lo: u32,
    hi: u32,
}

/// One mirror image of a source.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Image {
    /// Where the image sits [m].
    pub position: [f32; 3],
    /// The source's facing, mirrored with it.
    pub facing: [f32; 3],
    /// Reflections off each surface, in [`Room::faces`] order.
    pub bounces: [u32; 6],
    /// Distance from the image to the listener [m].
    pub path: f32,
}

impl Image {
    /// Total number of reflections.
    pub fn order(&self) -> u32 {
        self.bounces.iter().sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hard_box() -> Room {
        Room {
            lo: [0.0, 0.0, 0.0],
            hi: [5.0, 7.0, 3.0],
            faces: [Some([0.19; BANDS]); 6],
        }
    }

    #[test]
    fn first_order_images_mirror_the_source_in_each_wall() {
        let source = [1.0, 2.0, 1.0];
        let images = hard_box().images(source, [0.0, -1.0, 0.0], [3.0, 4.0, 1.5], 100.0);
        let first: Vec<_> = images.iter().filter(|i| i.order() == 1).collect();
        let expected = [
            ([-1.0, 2.0, 1.0], 0),
            ([9.0, 2.0, 1.0], 1),
            ([1.0, -2.0, 1.0], 2),
            ([1.0, 12.0, 1.0], 3),
            ([1.0, 2.0, -1.0], 4),
            ([1.0, 2.0, 5.0], 5),
        ];
        assert_eq!(first.len(), 6);
        for (position, face) in expected {
            let image = first
                .iter()
                .find(|i| i.bounces[face] == 1)
                .expect("an image per wall");
            assert_eq!(image.position, position);
            // Only the pair of walls across the facing axis turns it round.
            let flipped = face == 2 || face == 3;
            assert_eq!(image.facing[1], if flipped { 1.0 } else { -1.0 });
        }
    }

    #[test]
    fn a_rigid_box_has_one_image_per_box_volume_of_reach() {
        // Allen and Berkley: the images tile space, one per room volume.
        let room = hard_box();
        let listener = [3.0, 4.0, 1.5];
        let reach = 60.0f32;
        let count = room
            .images([1.0, 2.0, 1.0], [0.0, 1.0, 0.0], listener, reach)
            .len() as f32;
        let expected = 4.0 / 3.0 * std::f32::consts::PI * reach.powi(3) / room.volume();
        assert!(
            (count / expected - 1.0).abs() < 0.02,
            "{count} images, {expected}"
        );
    }

    #[test]
    fn rt60_tends_to_sabine_in_a_hard_room() {
        let room = Room {
            faces: [Some([0.02; BANDS]); 6],
            ..hard_box()
        };
        // 125 Hz, where the air takes almost nothing.
        let sabine = 0.161 * room.volume() / (room.surface_area() * 0.02);
        let rt = room.rt60(0, 343.2);
        assert!(
            (rt / sabine - 1.0).abs() < 0.02,
            "{rt} s, Sabine {sabine} s"
        );
    }

    #[test]
    fn a_panel_loses_six_decibels_an_octave_between_its_limits() {
        let body = crate::audio::listening::AcousticEnvironment::load("cabin")
            .expect("cabin env loads")
            .cabin_body()
            .expect("cabin has body")
            .clone();
        let floor = 4;
        // 10 kg/m^2 and no leak to speak of: the mass law by itself.
        let sealed = Body {
            leak: 0.0,
            ..body.clone()
        };
        for hz in [125.0, 500.0, 2_000.0, 8_000.0] {
            let step = sealed.transmission_loss_db(floor, 2.0 * hz)
                - sealed.transmission_loss_db(floor, hz);
            assert!((step - 6.0206).abs() < 0.01, "{hz} Hz: {step} dB");
        }
        let at_500 = sealed.transmission_loss_db(floor, 500.0);
        assert!((at_500 - (20.0 * 5_000f32.log10() - 47.0)).abs() < 0.01);
        // Below `m f = 224` the law would pass more than arrives, and above it
        // the holes pass what the panel stops.
        assert_eq!(sealed.transmission_loss_db(floor, 10.0), 0.0);
        let ceiling = body.transmission_loss_db(floor, 1.0e6);
        assert!((ceiling - 40.0).abs() < 0.01, "{ceiling} dB");
    }

    #[test]
    fn a_street_returns_nothing_from_the_sky_or_along_its_length() {
        let street =
            crate::audio::listening::AcousticEnvironment::load("street").expect("street env loads");
        let room = street.room().expect("street is a room");
        let images = room.images([0.0, 0.0, 0.5], [0.0, 1.0, 0.0], [5.0, 0.0, 1.2], 90.0);
        assert!(images.len() > 6);
        for image in images {
            assert_eq!(image.bounces[2] + image.bounces[3] + image.bounces[5], 0);
            assert!(image.bounces[4] <= 1);
        }
    }

    #[test]
    fn surface_loader_validates_fields_and_bounds() {
        let dir = std::env::temp_dir().join(format!("engine_sim_surface_{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);

        let bad_range = dir.join("bad_range.toml");
        fs::write(&bad_range, "absorption = [0.1, 0.2, 1.5, 0.2, 0.2, 0.2]\n").unwrap();
        let err = load_surface(bad_range.to_str().unwrap()).unwrap_err();
        assert!(err.contains("absorption[2]"), "{err}");
        assert!(err.contains("bad_range.toml"), "{err}");

        let unknown = dir.join("unknown.toml");
        fs::write(
            &unknown,
            "absorption = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1]\nextra = 1\n",
        )
        .unwrap();
        let err = load_surface(unknown.to_str().unwrap()).unwrap_err();
        assert!(err.contains("extra"), "{err}");

        let short = dir.join("short.toml");
        fs::write(&short, "absorption = [0.1, 0.2]\n").unwrap();
        let err = load_surface(short.to_str().unwrap()).unwrap_err();
        assert!(err.contains("absorption"), "{err}");

        let _ = fs::remove_dir_all(&dir);
    }
}
