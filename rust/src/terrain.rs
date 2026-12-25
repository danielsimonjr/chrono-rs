//! Rigid terrain queries in Chrono's ISO frame (Z up). Based on
//! `src/chrono_vehicle/terrain/{FlatTerrain,RigidTerrain}.cpp`.
//! Dimensions and elevations are in meters.

use crate::math::{Frame, Vec3};
use std::sync::Arc;

mod checkpoint;
mod crg;
pub mod crm;
mod disc;
mod fea;
mod granular;
mod obstacle;
mod patches;
mod point_cloud;
mod random_surface;
mod rigid;
mod road_ground;
pub use crg::{
    CrgRoad, CrgTerrain, CRG_CURVE_SPACING, CRG_NORMAL_DELTA, MAX_CRG_BYTES, MAX_CRG_HEADER,
    MAX_CRG_MESH_VERTICES, MAX_CRG_NODES, MAX_CRG_VALUES,
};
pub use disc::{DiscContact, DiscError, DiscMethod};
pub use fea::{FeaSoil, FeaTerrain, MAX_FEA_TERRAIN_ELEMENTS};
pub use granular::{
    GranularMaterial, GranularTerrain, LayerSampler, GRANULAR_PARTICLE_TAG, MAX_GRANULAR_PARTICLES,
};
use obstacle::Obstacle;
pub use obstacle::ObstacleDimensions;
pub use patches::{
    FrictionFunctor, HeightFunctor, NormalFunctor, PatchType, PointFunctor, RigidPatch, Tile,
    DEFAULT_COLLISION_FAMILY,
};
pub use point_cloud::{PointCloudOptions, MAX_POINTS as POINT_CLOUD_MAX_POINTS};
pub use random_surface::{
    RandomSurface, RandomSurfaceMesh, RandomSurfacePreset, MAX_LENGTH as RANDOM_SURFACE_MAX_LENGTH,
};
use rigid::MeshPatch;
pub use rigid::GRAY_RANGE;
pub use road_ground::{RoadBox, RoadCollision, RoadGround, RoadShape, RoadVisual};

/// Vertical intersection and material at one horizontal location.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub point: Vec3,
    pub height: f64,
    pub normal: Vec3,
    pub friction: f64,
}

#[derive(Clone, Debug)]
struct Heightfield {
    center: Vec3,
    length: f64,
    width: f64,
    cols: usize,
    // Coupled steps clone the rigid world for rollback. Share the immutable
    // grid so the cost per step is independent of the number of vertices.
    heights: Arc<Vec<f64>>,
}

impl Heightfield {
    fn sample(&self, x: f64, y: f64) -> Option<(f64, Vec3)> {
        let x = x - self.center.x;
        let y = y - self.center.y;
        if x.abs() > self.length * 0.5 || y.abs() > self.width * 0.5 {
            return None;
        }
        let rows = self.heights.len() / self.cols;
        let dx = self.length / (self.cols - 1) as f64;
        let dy = self.width / (rows - 1) as f64;
        // At the positive boundary use the last cell and fraction one.
        let cell = |coord: f64, extent: f64, step: f64, count: usize| {
            let t = (coord + extent * 0.5) / step;
            let index = (t as usize).min(count - 2);
            (index, (t - index as f64).min(1.0))
        };
        let (i, u) = cell(x, self.length, dx, self.cols);
        let (j, v) = cell(y, self.width, dy, rows);
        let a = i + self.cols * j;
        let z00 = self.heights[a];
        let z10 = self.heights[a + 1];
        let z01 = self.heights[a + self.cols];
        let z11 = self.heights[a + self.cols + 1];
        // Chrono splits each cell along its lower-left to upper-right diagonal.
        // The first triangle owns the diagonal. Return its collision normal.
        let (sx, sy) = if v >= u {
            (z11 - z01, z01 - z00)
        } else {
            (z10 - z00, z11 - z10)
        };
        let normal = Vec3::new(-sx / dx, -sy / dy, 1.0).normalized();
        Some((self.center.z + (z00 + sx * u + sy * v), normal))
    }
}

#[derive(Clone, Debug)]
enum Surface {
    Plane {
        point: Vec3,
        normal: Vec3,
    },
    Rectangle {
        frame: Frame,
        half_length: f64,
        half_width: f64,
    },
    Grid(Heightfield),
    Obstacle(Obstacle),
    Mesh(Box<MeshPatch>),
}

impl Surface {
    /// Surface point and normal below a horizontal location. Mesh patches
    /// cast a ray down from height `z`, or from 1 m above their highest
    /// vertex when `z` is `None`; the other patches ignore `z`.
    fn sample(&self, x: f64, y: f64, z: Option<f64>) -> Option<(Vec3, Vec3)> {
        let intersection = |p: Vec3, n: Vec3| p.z - ((x - p.x) * n.x + (y - p.y) * n.y) / n.z;
        let point = |(h, n): (f64, Vec3)| (Vec3::new(x, y, h), n);
        match self {
            Self::Plane { point: p, normal } => Some(point((intersection(*p, *normal), *normal))),
            Self::Rectangle {
                frame,
                half_length,
                half_width,
            } => {
                let normal = frame.rotation.rotate(Vec3::Z);
                let height = intersection(frame.position, normal);
                let local = frame.inverse_transform_point(Vec3::new(x, y, height));
                (local.x.abs() <= *half_length && local.y.abs() <= *half_width)
                    .then_some(point((height, normal)))
            }
            Self::Grid(grid) => grid.sample(x, y).map(point),
            Self::Obstacle(p) => Some(point(p.sample(x, y))),
            Self::Mesh(m) => m.find(Vec3::new(x, y, z.unwrap_or(m.top() + 1.0))),
        }
    }
}

/// A set of rigid patches with an infinite horizontal fallback on misses:
/// `RigidTerrain` and `FlatTerrain`.
#[derive(Clone, Debug)]
pub struct Terrain {
    height: f64,
    friction: f64,
    patches: Vec<RigidPatch>,
    /// The registered `ChTerrain` functors and the RigidTerrain settings
    /// that a checkpoint does not keep.
    setup: patches::Setup,
}

impl Default for Terrain {
    fn default() -> Self {
        Self {
            height: 0.0,
            friction: 0.8,
            patches: Vec::new(),
            setup: patches::Setup::default(),
        }
    }
}

fn valid_friction(mu: f64) -> bool {
    mu.is_finite() && mu >= 0.0
}

fn valid_size(length: f64, width: f64) -> bool {
    length.is_finite() && width.is_finite() && length > 0.0 && width > 0.0
}

impl Terrain {
    /// Most patches of one terrain. Each query visits every patch.
    pub const MAX_PATCHES: usize = 4096;
    /// Most triangles over all mesh and height-map patches: eight collision
    /// meshes at their element limit, about 55 MB.
    pub const MAX_MESH_FACES: usize = 1 << 19;

    /// True when one more patch with `faces` mesh triangles fits.
    fn has_room(&self, faces: usize) -> bool {
        let used: usize = self
            .patches
            .iter()
            .map(|p| match &p.surface {
                Surface::Mesh(m) => m.faces(),
                _ => 0,
            })
            .sum();
        self.patches.len() < Self::MAX_PATCHES && faces <= Self::MAX_MESH_FACES - used
    }

    /// Set the elevation and friction returned outside all patches.
    pub fn flat(height: f64, friction: f64) -> Option<Self> {
        (height.is_finite() && valid_friction(friction)).then(|| Self {
            height,
            friction,
            ..Self::default()
        })
    }

    /// Infinite plane passing through a point, with an upward normal. Every
    /// `add_*` call fails once the terrain holds [Terrain::MAX_PATCHES]
    /// patches or the mesh patches hold [Terrain::MAX_MESH_FACES] triangles.
    pub fn add_plane(&mut self, point: Vec3, normal: Vec3, friction: f64) -> Option<()> {
        if !point.is_finite()
            || !normal.is_finite()
            || !valid_friction(friction)
            || !self.has_room(0)
        {
            return None;
        }
        let normal = normal.normalized();
        if normal.z <= 0.0 {
            return None;
        }
        self.push(Surface::Plane { point, normal }, friction, None);
        Some(())
    }

    /// Top face of a box. The frame origin is the face center. Its local X
    /// and Y axes span the full length and width, and local Z points upward.
    /// `RigidTerrain::AddPatch` with the default thickness of 1 m and one
    /// collision box; [Terrain::add_box_patch] takes them all.
    pub fn add_patch(
        &mut self,
        frame: Frame,
        length: f64,
        width: f64,
        friction: f64,
    ) -> Option<()> {
        self.add_box_patch(frame, length, width, 1.0, None, friction)
            .map(|_| ())
    }

    /// `RigidTerrain::AddPatch(material, position, length, width, thickness,
    /// tiled, max_tile_size)`: a [PatchType::Box] patch whose collision box
    /// is `thickness` m deep below the top face. `tile` is the maximum tile
    /// size of a tiled patch (`tiled = true`), `None` for one box. Returns
    /// the patch index.
    pub fn add_box_patch(
        &mut self,
        frame: Frame,
        length: f64,
        width: f64,
        thickness: f64,
        tile: Option<f64>,
        friction: f64,
    ) -> Option<usize> {
        if !frame.position.is_finite()
            || !frame.rotation.is_finite()
            || frame.rotation.norm() < f64::MIN_POSITIVE
            || !valid_size(length * 0.5, width * 0.5)
            || !valid_friction(friction)
            || !(thickness.is_finite() && thickness > 0.0)
            || !self.has_room(0)
        {
            return None;
        }
        let tiles = match tile {
            Some(size) => Some(patches::tile_counts(length, width, size)?),
            None => None,
        };
        let frame = Frame::new(frame.position, frame.rotation);
        if frame.rotation.rotate(Vec3::Z).z <= f64::EPSILON {
            return None;
        }
        let surface = Surface::Rectangle {
            frame,
            half_length: length * 0.5,
            half_width: width * 0.5,
        };
        let id = self.push(surface, friction, Some(PatchType::Box));
        let patch = &mut self.patches[id];
        patch.thickness = thickness;
        patch.tiles = tiles;
        Some(id)
    }

    /// Axis-aligned grid of vertex elevations relative to center.z. This is
    /// a port-only f64 sampler; [Terrain::add_height_map_patch] is the
    /// RigidTerrain height map, a triangle mesh hit by the Bullet ray. Heights
    /// start at the lower-left corner (-X,-Y), X varying fastest, with at
    /// least two rows and columns. Reverse image rows before importing.
    pub fn add_heightfield(
        &mut self,
        center: Vec3,
        length: f64,
        width: f64,
        cols: usize,
        heights: Vec<f64>,
        friction: f64,
    ) -> Option<()> {
        if !center.is_finite()
            || !valid_size(length, width)
            || !valid_friction(friction)
            || cols < 2
            || !heights.len().is_multiple_of(cols)
            || heights.len() / cols < 2
            || length / (cols - 1) as f64 == 0.0
            || width / (heights.len() / cols - 1) as f64 == 0.0
            || heights.iter().any(|&z| !(center.z + z).is_finite())
            || !self.has_room(0)
        {
            return None;
        }
        let grid = Heightfield {
            center,
            length,
            width,
            cols,
            heights: Arc::new(heights),
        };
        self.push(Surface::Grid(grid), friction, None);
        Some(())
    }

    /// Select the highest patch, keeping the first on a tie. The fallback
    /// does not mask patches below it. Invalid coordinates return None.
    /// Mesh patches are probed from above their highest vertex; use
    /// [Terrain::query] to cast from a given height as RigidTerrain does.
    pub fn sample(&self, x: f64, y: f64) -> Option<Sample> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        Some(
            self.locate(x, y, None)?
                .unwrap_or_else(|| self.fallback(x, y)),
        )
    }

    /// Put the points of the surface outside all patches at Z = `z` m while
    /// their height stays: a ChTerrain class that overrides `GetHeight` and
    /// not `GetPoint`, whose base returns Z = 0. A disc then has no contact
    /// below the height and measures its penetration from the point. A
    /// checkpoint does not keep it. False, unchanged, for a value that is
    /// not finite.
    pub fn set_point_height(&mut self, z: f64) -> bool {
        if z.is_finite() {
            self.setup.point_height = Some(z);
        }
        z.is_finite()
    }

    fn fallback(&self, x: f64, y: f64) -> Sample {
        let z = self.setup.point_height.unwrap_or(self.height);
        Sample {
            point: Vec3::new(x, y, z),
            height: self.height,
            normal: Vec3::Z,
            friction: self.friction,
        }
    }

    fn locate(&self, x: f64, y: f64, z: Option<f64>) -> Option<Option<Sample>> {
        let mut best: Option<Sample> = None;
        for patch in &self.patches {
            let friction = &patch.friction;
            if let Some((p, n)) = patch.surface.sample(x, y, z) {
                if !p.is_finite() || !n.is_finite() {
                    return None;
                }
                if best.is_none_or(|b| p.z > b.height) {
                    best = Some(Sample {
                        point: p,
                        height: p.z,
                        normal: n,
                        friction: *friction,
                    });
                }
            }
        }
        Some(best)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    #[test]
    fn split_friction_and_fallback() {
        let mut terrain = Terrain::flat(2.0, 0.9).unwrap();
        for (y, mu) in [(-1.0, 0.3), (1.0, 0.8)] {
            terrain
                .add_patch(Frame::new(Vec3::Y * y, Quat::IDENTITY), 10.0, 2.0, mu)
                .unwrap();
        }
        assert_eq!(terrain.sample(0.0, -1.0).unwrap().friction, 0.3);
        assert_eq!(terrain.sample(0.0, 1.0).unwrap().friction, 0.8);
        let seam = terrain.sample(5.0, 0.0).unwrap();
        assert_eq!(seam.friction, 0.3);
        assert_eq!(seam.point, Vec3::X * 5.0);
        let off = terrain.sample(5.1, 0.0).unwrap();
        assert_eq!(off.height, 2.0);
        assert_eq!(off.normal, Vec3::Z);
        assert_eq!(off.friction, 0.9);
    }

    #[test]
    fn a_disc_measures_from_the_point_height() {
        let mut terrain = Terrain::flat(-1.0, 0.8).unwrap();
        assert!(!terrain.set_point_height(f64::NAN));
        assert_eq!(terrain.sample(1.0, 2.0).unwrap().point.z, -1.0);
        assert!(terrain.set_point_height(0.0));
        let sample = terrain.sample(1.0, 2.0).unwrap();
        assert_eq!((sample.height, sample.point.z), (-1.0, 0.0));
        let contact = |z| {
            let method = DiscMethod::Single;
            terrain.disc_contact(Vec3::Z * z, Vec3::Y, 0.5, 0.2, method)
        };
        // Below the point and above the height: the depth is r - |z|.
        assert!((contact(-0.1).unwrap().unwrap().depth - 0.4).abs() < 1e-15);
        assert_eq!(contact(-1.0), Ok(None));
    }

    #[test]
    fn tilted_rectangle_above_plane() {
        let mut terrain = Terrain::default();
        terrain
            .add_plane(Vec3::ZERO, Vec3::new(0.0, -2.0, 2.0), 0.4)
            .unwrap();
        let frame = Frame::new(Vec3::Z, Quat::from_axis_angle(Vec3::Y, -FRAC_PI_4));
        terrain.add_patch(frame, 4.0, 4.0, 0.7).unwrap();
        let sample = terrain.sample(1.0, 0.0).unwrap();
        assert!((sample.height - 2.0).abs() < 1e-12);
        assert!((sample.normal - (Vec3::Z - Vec3::X).normalized()).norm() < 1e-12);
        assert_eq!(sample.friction, 0.7);
        assert_eq!(terrain.sample(-1.0, 0.5).unwrap().height, 0.5);
        assert_eq!(terrain.sample(1.5, 0.0).unwrap().friction, 0.4);
    }

    #[test]
    fn heightfield_split_normals_and_outer_edges() {
        let mut terrain = Terrain::default();
        terrain
            .add_heightfield(
                Vec3::new(1.0, 1.0, 3.0),
                4.0,
                2.0,
                3,
                vec![0., 0., 1., 0., 2., 4.],
                0.6,
            )
            .unwrap();
        let top = terrain.sample(-0.5, 1.5).unwrap();
        assert_eq!(top.height, 3.5);
        assert_eq!(top.normal, (Vec3::Z - Vec3::X).normalized());
        let bottom = terrain.sample(0.5, 0.5).unwrap();
        assert_eq!(bottom.height, 3.5);
        assert_eq!(bottom.normal, (Vec3::Z - Vec3::Y).normalized());
        assert_eq!(terrain.sample(0.0, 1.0).unwrap().height, 4.0);
        assert_eq!(terrain.sample(3.0, 2.0).unwrap().height, 7.0);
        assert_eq!(terrain.sample(3.0, 0.0).unwrap().friction, 0.6);
        assert_eq!(terrain.sample(3.1, 0.0).unwrap().friction, 0.8);
    }

    #[test]
    fn rejects_bad_patches_without_mutation() {
        let mut terrain = Terrain::default();
        assert!(terrain.add_plane(Vec3::ZERO, Vec3::X, 1.0).is_none());
        assert!(terrain
            .add_patch(
                Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::Y, FRAC_PI_2)),
                1.0,
                1.0,
                1.0
            )
            .is_none());
        assert!(terrain
            .add_heightfield(Vec3::ZERO, 1.0, 1.0, 2, vec![0.0; 5], 1.0)
            .is_none());
        assert!(terrain
            .add_heightfield(Vec3::ZERO, 1.0, 1.0, 2, vec![f64::NAN; 4], 1.0)
            .is_none());
        assert!(terrain.sample(f64::NAN, 0.0).is_none());
        assert!(terrain.patches.is_empty());
    }
}
