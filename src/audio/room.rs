//! Box-shaped surroundings: their dimensions, their surfaces, and where the
//! mirror images of a source sit in them.
//!
//! Everything is in vehicle coordinates [m] with the car where it always is,
//! so a room is placed around the car and not the other way round. Absorption
//! coefficients are the random-incidence octave-band values of the table at
//! <https://www.sengpielaudio.com/calculator-RT60Coeff.htm>. The dimensions,
//! and which fraction of a surface is which material, are choices describing a
//! typical example of each place, not measurements of a particular one.

/// Octave bands the surroundings are solved in.
pub const BANDS: usize = 6;

/// Centre frequencies of those bands [Hz].
pub const OCTAVE_CENTRES_HZ: [f32; BANDS] = [125.0, 250.0, 500.0, 1_000.0, 2_000.0, 4_000.0];

/// Atmospheric attenuation at 20 °C and 70 % relative humidity, ISO 9613-2
/// Table 2 [dB/m].
pub const AIR_ATTENUATION_DB_PER_M: [f32; BANDS] = [0.0003, 0.0011, 0.0028, 0.0050, 0.0090, 0.0229];

/// One value per octave band.
pub type Spectrum = [f32; BANDS];

const CONCRETE: Spectrum = [0.01, 0.01, 0.015, 0.02, 0.02, 0.02];
const COARSE_BLOCK: Spectrum = [0.36, 0.44, 0.31, 0.29, 0.39, 0.25];
const PAINTED_BLOCK: Spectrum = [0.10, 0.05, 0.06, 0.07, 0.09, 0.08];
const BRICK: Spectrum = [0.03, 0.03, 0.03, 0.04, 0.05, 0.07];
const WINDOW_GLASS: Spectrum = [0.35, 0.25, 0.18, 0.12, 0.07, 0.04];
/// 50 mm of 48 kg/m^3 glass fibre board (Owens Corning 703) on a hard wall.
const GLASS_FIBRE_50MM: Spectrum = [0.22, 0.82, 0.99, 0.99, 0.99, 0.99];
const CARPET_ON_CONCRETE: Spectrum = [0.02, 0.06, 0.14, 0.37, 0.60, 0.65];
const CARPET_ON_FOAM: Spectrum = [0.08, 0.24, 0.57, 0.69, 0.71, 0.73];
const FABRIC_SEATS: Spectrum = [0.49, 0.66, 0.80, 0.88, 0.82, 0.70];
const PLYWOOD_PANEL: Spectrum = [0.28, 0.22, 0.17, 0.09, 0.10, 0.11];

/// Area-weighted mean of the materials covering one surface.
fn mix(parts: &[(f32, Spectrum)]) -> Spectrum {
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
    /// A single storey of an underground car park, 20 x 30 x 2.5 m: concrete
    /// slabs above and below, unpainted blockwork round the sides.
    pub fn garage() -> Self {
        Self {
            lo: [-10.0, -15.0, 0.0],
            hi: [10.0, 15.0, 2.5],
            faces: [
                Some(COARSE_BLOCK),
                Some(COARSE_BLOCK),
                Some(COARSE_BLOCK),
                Some(COARSE_BLOCK),
                Some(CONCRETE),
                Some(CONCRETE),
            ],
        }
    }

    /// A chassis dynamometer cell, 7 x 14 x 4.5 m: concrete floor, ceiling
    /// lined with glass fibre board, walls 60 % lined and 40 % painted block.
    pub fn dyno_cell() -> Self {
        let wall = mix(&[(0.6, GLASS_FIBRE_50MM), (0.4, PAINTED_BLOCK)]);
        Self {
            lo: [-3.5, -8.0, 0.0],
            hi: [3.5, 6.0, 4.5],
            faces: [
                Some(wall),
                Some(wall),
                Some(wall),
                Some(wall),
                Some(CONCRETE),
                Some(GLASS_FIBRE_50MM),
            ],
        }
    }

    /// Two facades 20 m apart over an asphalt road, open above and along the
    /// street. Each facade is 70 % unglazed brick and 30 % window.
    ///
    /// The facades have no stated height because no path can tell: a specular
    /// path never climbs higher than the higher of its two ends, so buildings
    /// taller than the listener and the car reflect all of them.
    pub fn street() -> Self {
        let facade = mix(&[(0.7, BRICK), (0.3, WINDOW_GLASS)]);
        Self {
            lo: [-10.0, f32::NEG_INFINITY, 0.0],
            hi: [10.0, f32::INFINITY, f32::INFINITY],
            faces: [Some(facade), Some(facade), None, None, Some(CONCRETE), None],
        }
    }

    /// The passenger compartment of a compact car, 1.45 x 2.0 x 1.2 m.
    ///
    /// The shares of glass, trim, carpet and seat on each side are estimates.
    pub fn cabin() -> Self {
        let side = mix(&[(0.5, WINDOW_GLASS), (0.5, PLYWOOD_PANEL)]);
        let front = mix(&[(0.5, WINDOW_GLASS), (0.5, PLYWOOD_PANEL)]);
        let back = mix(&[(0.7, FABRIC_SEATS), (0.3, WINDOW_GLASS)]);
        let floor = mix(&[(0.5, CARPET_ON_CONCRETE), (0.5, FABRIC_SEATS)]);
        Self {
            lo: [-0.725, -1.4, 0.25],
            hi: [0.725, 0.6, 1.45],
            faces: [
                Some(side),
                Some(side),
                Some(back),
                Some(front),
                Some(floor),
                Some(CARPET_ON_FOAM),
            ],
        }
    }

    /// Whether `p` is strictly inside every wall there is.
    pub fn contains(&self, p: [f32; 3]) -> bool {
        (0..3).all(|axis| p[axis] > self.lo[axis] && p[axis] < self.hi[axis])
    }

    /// Whether the box is closed, so that it has a volume and a reverberant tail.
    pub fn is_enclosed(&self) -> bool {
        self.faces.iter().all(Option::is_some)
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
    fn a_street_returns_nothing_from_the_sky_or_along_its_length() {
        let images = Room::street().images([0.0, 0.0, 0.5], [0.0, 1.0, 0.0], [5.0, 0.0, 1.2], 90.0);
        assert!(images.len() > 6);
        for image in images {
            assert_eq!(image.bounces[2] + image.bounces[3] + image.bounces[5], 0);
            assert!(image.bounces[4] <= 1);
        }
    }
}
