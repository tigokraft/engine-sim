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
    /// A compact saloon with its windows closed.
    pub fn car() -> Self {
        // 0.7 mm double-skinned door and 4 mm side window.
        let side = [(0.6, 11.0), (0.4, 10.0)];
        Self {
            faces: [
                side,
                side,
                // Rear bulkhead with seat back; 3.5 mm rear window.
                [(0.5, 9.0), (0.5, 8.75)],
                // 1 mm firewall with damping mat; 5 mm laminated windscreen.
                [(0.5, 12.0), (0.5, 12.5)],
                // 0.8 mm floor pan with carpet and mat.
                [(0.5, 10.0), (0.5, 10.0)],
                // 0.7 mm roof skin with headliner.
                [(0.5, 9.0), (0.5, 9.0)],
            ],
            leak: 1.0e-4,
        }
    }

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
        let body = Body::car();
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
        let images = Room::street().images([0.0, 0.0, 0.5], [0.0, 1.0, 0.0], [5.0, 0.0, 1.2], 90.0);
        assert!(images.len() > 6);
        for image in images {
            assert_eq!(image.bounces[2] + image.bounces[3] + image.bounces[5], 0);
            assert!(image.bounces[4] <= 1);
        }
    }
}
