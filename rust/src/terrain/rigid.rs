//! Mesh and height-map patches of `RigidTerrain` from
//! `src/chrono_vehicle/terrain/RigidTerrain.cpp` (Project Chrono,
//! BSD-3-Clause). `RigidTerrain::MeshPatch::FindPoint` casts a vertical ray
//! through the patch's Bullet collision model; this module reuses the
//! Bullet-scalar triangle ray of [crate::geometry] so the hit points carry
//! the same single-precision rounding. Lengths are metres.
use super::{valid_friction, valid_size, PatchType, Sample, Surface, Terrain};
use crate::archive::{Reader, Writer};
use crate::geometry::{ray::Segment, CollisionMesh};
use crate::math::{Frame, Quat, Vec3};
use crate::surface::{ConnectedAsset, TriangleMesh};
use std::sync::Arc;

/// The height-map mesh as the C++ patch builds it: averaged unit face
/// normals per vertex (normal indices equal to vertex indices) and UV
/// coordinates `(ix / (nx - 1), iy / (ny - 1))` with `iy` the image row.
fn smoothed_asset(mesh: TriangleMesh, nx: usize, ny: usize) -> ConnectedAsset {
    let v = mesh.vertices();
    let mut normals = vec![Vec3::ZERO; v.len()];
    let mut count = vec![0usize; v.len()];
    for &[a, b, c] in mesh.faces() {
        let n = (v[b] - v[a]).cross(v[c] - v[a]).normalized();
        for i in [a, b, c] {
            normals[i] += n;
            count[i] += 1;
        }
    }
    for (n, &k) in normals.iter_mut().zip(&count) {
        *n /= k as f64;
    }
    let mut asset = ConnectedAsset::new(mesh);
    asset.normal_indices = asset.mesh.faces().iter().map(|f| f.map(Some)).collect();
    asset.normals = normals;
    let (sx, sy) = (1.0 / (nx - 1) as f64, 1.0 / (ny - 1) as f64);
    asset.uv = (0..ny)
        .rev()
        .flat_map(|iy| (0..nx).map(move |ix| [ix as f64 * sx, iy as f64 * sy]))
        .collect();
    asset.uv_indices = asset.normal_indices.clone();
    asset
}

/// `ChCollisionModel` default envelope of a system with NSC contacts, which `RayHit` removes from the
/// Bullet hit point along the hit normal ([Terrain::set_mesh_envelope]).
pub(super) const ENVELOPE: f64 = 0.03;

/// Full range of the 16-bit gray levels that `STB::Gray` returns.
pub const GRAY_RANGE: f64 = 65535.0;

#[derive(Clone, Debug)]
pub(super) struct MeshPatch {
    mesh: CollisionMesh,
    frame: Frame,
    sweep: f64,
    /// A triangle soup (`connected_mesh = false`): Bullet's ray hits the
    /// triangles without the envelope margin, and RayHit still removes the
    /// envelope along the normal, one envelope below a connected mesh.
    soup: bool,
    /// `m_radius`: the ray runs `radius + 1000` m below the query point.
    radius: f64,
    /// Highest world vertex plus sweep radius. With the envelope it is the top
    /// of the collision shape; [Terrain::sample] starts its rays 1 m above.
    top: f64,
    /// The collision envelope in m.
    envelope: f64,
}

impl MeshPatch {
    /// Downward ray from `loc`. A hit returns the hit point and normal.
    pub(super) fn find(&self, loc: Vec3) -> Option<(Vec3, Vec3)> {
        let to = loc - Vec3::Z * (self.radius + 1000.0);
        let segment = Segment::new(loc, to)?;
        if self.soup {
            let hit = segment
                .cast(&self.mesh, self.frame, self.sweep, 0.)
                .ok()??;
            let point = hit.point - hit.normal * f64::from(self.envelope as f32);
            return Some((point, hit.normal));
        }
        let hit = segment
            .cast(&self.mesh, self.frame, self.sweep, self.envelope)
            .ok()??;
        Some((hit.point, hit.normal))
    }

    pub(super) fn radius(&self) -> f64 {
        self.radius
    }

    pub(super) fn soup(&self) -> bool {
        self.soup
    }

    pub(super) fn set_soup(&mut self, soup: bool) {
        self.soup = soup;
    }

    pub(super) fn top(&self) -> f64 {
        self.top + self.envelope
    }

    pub(super) fn envelope(&self) -> f64 {
        self.envelope
    }

    pub(super) fn set_envelope(&mut self, envelope: f64) {
        self.envelope = envelope;
    }

    /// Pose, collision mesh and sweep radius for the ground body.
    pub(super) fn collision(&self) -> (Frame, &CollisionMesh, f64) {
        (self.frame, &self.mesh, self.sweep)
    }

    pub(super) fn faces(&self) -> usize {
        self.mesh.faces().len()
    }

    /// Checkpoint body after the patch tag: pose, sweep, ray radius and the
    /// patch-local triangles.
    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        w.vec3(self.frame.position)?;
        w.quat(self.frame.rotation)?;
        w.f64(self.sweep)?;
        w.f64(self.radius)?;
        w.usize(self.mesh.vertices().len())?;
        for &v in self.mesh.vertices() {
            w.vec3(v)?;
        }
        w.usize(self.mesh.faces().len())?;
        for face in self.mesh.faces() {
            for &i in face {
                w.usize(i)?;
            }
        }
        Some(())
    }

    /// Inverse of [MeshPatch::write]; the position is read with the tag.
    pub(super) fn read(
        terrain: &mut Terrain,
        r: &mut Reader<'_>,
        position: Vec3,
        friction: f64,
    ) -> Option<()> {
        // The stored rotation is already normalized; normalizing it again
        // can change its last bit and with it every later checkpoint.
        let rotation = r.quat()?;
        if (rotation.norm() - 1.).abs() > 1e-12 {
            return None;
        }
        let (sweep, radius) = (r.f64()?, r.f64()?);
        let mut vertices = Vec::new();
        for _ in 0..r.count(24)? {
            vertices.push(r.vec3()?);
        }
        let mut faces = Vec::new();
        for _ in 0..r.count(12)? {
            faces.push([r.usize()?, r.usize()?, r.usize()?]);
        }
        let surface = TriangleMesh::new(vertices, faces).ok()?;
        terrain
            .push_mesh(
                Frame { position, rotation },
                surface,
                radius,
                sweep,
                friction,
                PatchType::Mesh,
            )
            .map(|_| ())
    }
}

// The pose of a new patch with its rotation normalized once; a rotation that
// is not finite or has no direction is rejected.
pub(super) fn normalized(frame: Frame) -> Option<Frame> {
    (frame.rotation.is_finite() && frame.rotation.norm() >= f64::MIN_POSITIVE)
        .then(|| Frame::new(frame.position, frame.rotation))
}

impl Terrain {
    /// `frame.rotation` must be normalized: [Terrain::add_mesh_patch] and
    /// [Terrain::add_height_map_patch] normalize it, a checkpoint keeps it.
    pub(super) fn push_mesh(
        &mut self,
        frame: Frame,
        surface: TriangleMesh,
        radius: f64,
        sweep: f64,
        friction: f64,
        kind: PatchType,
    ) -> Option<usize> {
        if !frame.position.is_finite()
            || !frame.rotation.is_finite()
            || frame.rotation.norm() < f64::MIN_POSITIVE
            || !sweep.is_finite()
            || sweep < 0.0
            || !valid_friction(friction)
            || !radius.is_finite()
            || radius < 0.0
            || !self.has_room(surface.faces().len())
        {
            return None;
        }
        let top = surface
            .vertices()
            .iter()
            .map(|&v| frame.transform_point(v).z)
            .fold(f64::NEG_INFINITY, f64::max)
            + sweep;
        let mesh = CollisionMesh::new(surface)?;
        if !top.is_finite() {
            return None;
        }
        let patch = MeshPatch {
            mesh,
            frame,
            sweep,
            soup: false,
            radius,
            top,
            envelope: ENVELOPE,
        };
        Some(self.push(Surface::Mesh(Box::new(patch)), friction, Some(kind)))
    }

    /// `RigidTerrain::AddPatch(material, position, mesh_file, connected_mesh,
    /// sweep_sphere_radius)` with a connected mesh: `surface` holds the
    /// patch-local triangles (for instance from
    /// [TriangleMesh::from_obj]) and `frame` the patch pose.
    pub fn add_mesh_patch(
        &mut self,
        frame: Frame,
        surface: TriangleMesh,
        sweep: f64,
        friction: f64,
    ) -> Option<()> {
        self.add_mesh_asset(frame, ConnectedAsset::new(surface), "", sweep, friction)
            .map(|_| ())
    }

    /// `RigidTerrain::AddPatch(material, position, mesh_file, connected_mesh,
    /// sweep_sphere_radius)` from a Wavefront asset with its normals:
    /// `name` is the stem of `mesh_file`, the name of the exports. A
    /// triangle soup is the same patch after [Terrain::set_connected_mesh].
    /// Returns the patch index.
    pub fn add_mesh_asset(
        &mut self,
        frame: Frame,
        asset: ConnectedAsset,
        name: &str,
        sweep: f64,
        friction: f64,
    ) -> Option<usize> {
        if name.len() > crate::physics::object::MAX_NAME {
            return None;
        }
        let radius = asset
            .mesh
            .vertices()
            .iter()
            .map(|v| v.norm_squared())
            .fold(0.0, f64::max)
            .sqrt();
        let id = self.push_mesh(
            normalized(frame)?,
            asset.mesh.clone(),
            radius,
            sweep,
            friction,
            PatchType::Mesh,
        )?;
        let patch = &mut self.patches[id];
        patch.mesh_name = name.to_owned();
        patch.asset = Some(Arc::new(asset));
        Some(id)
    }

    /// `RigidTerrain::AddPatch(material, position, heightmap_file, length,
    /// width, hMin, hMax, connected_mesh, sweep_sphere_radius)`. `levels`
    /// are the 16-bit gray levels of a `columns × rows` image in reading
    /// order (top row first), as `STB::Gray` returns them: an 8-bit image
    /// level `g` reads as `257 g`. Black maps to `h_min`, white to `h_max`,
    /// also when `h_max < h_min`.
    /// The image spans `length` along patch X and `width` along patch Y.
    /// This is the RigidTerrain behaviour; [Terrain::add_heightfield] is a
    /// port-only bilinear grid in f64. Images with more than
    /// [CollisionMesh::MAX_ELEMENTS] pixels or triangles are rejected before
    /// the mesh is built.
    #[allow(clippy::too_many_arguments)]
    pub fn add_height_map_patch(
        &mut self,
        frame: Frame,
        columns: usize,
        levels: &[u16],
        length: f64,
        width: f64,
        h_min: f64,
        h_max: f64,
        sweep: f64,
        friction: f64,
    ) -> Option<()> {
        let faces = |rows: usize| 2 * (columns - 1) * (rows - 1);
        if columns < 2
            || !levels.len().is_multiple_of(columns)
            || levels.len() / columns < 2
            || levels.len() > CollisionMesh::MAX_ELEMENTS
            || faces(levels.len() / columns) > CollisionMesh::MAX_ELEMENTS
            || !self.has_room(faces(levels.len() / columns))
            || !valid_size(length, width)
            || !h_min.is_finite()
            || !h_max.is_finite()
        {
            return None;
        }
        let (nx, ny) = (columns, levels.len() / columns);
        let dx = length / (nx - 1) as f64;
        let dy = width / (ny - 1) as f64;
        let scale = (h_max - h_min) / GRAY_RANGE;
        // Vertices start at the bottom image row, the (-length/2, -width/2) corner.
        let mut vertices = Vec::with_capacity(nx * ny);
        for iy in (0..ny).rev() {
            let y = 0.5 * width - iy as f64 * dy;
            for ix in 0..nx {
                let x = ix as f64 * dx - 0.5 * length;
                vertices.push(Vec3::new(
                    x,
                    y,
                    h_min + f64::from(levels[iy * nx + ix]) * scale,
                ));
            }
        }
        let mut faces = Vec::with_capacity(2 * (nx - 1) * (ny - 1));
        for iy in (0..ny - 1).rev() {
            for ix in 0..nx - 1 {
                let v0 = ix + nx * iy;
                faces.push([v0, v0 + nx + 1, v0 + nx]);
                faces.push([v0, v0 + 1, v0 + nx + 1]);
            }
        }
        let surface = TriangleMesh::new(vertices, faces).ok()?;
        let radius = Vec3::new(length, width, h_max - h_min).norm() / 2.0;
        let id = self.push_mesh(
            normalized(frame)?,
            surface.clone(),
            radius,
            sweep,
            friction,
            PatchType::HeightMap,
        )?;
        self.patches[id].asset = Some(Arc::new(smoothed_asset(surface, nx, ny)));
        Some(())
    }

    /// `RigidTerrain(system, filename)`: the patches of a RigidTerrain JSON
    /// description on the RigidTerrain miss plane. `mesh` returns the
    /// patch-local asset of a `Mesh Filename` (read in single precision,
    /// for instance with [crate::surface::ConnectedAsset::from_obj]) and
    /// `height_map` the column count and 16-bit gray levels of a
    /// `Height Map Filename`. Patch friction is the float `Coefficient of
    /// Friction` of its contact material, a box takes the third
    /// `Dimensions` value as its thickness, the mesh name is the file stem
    /// and a `Visualization` object sets the colour and texture; without it
    /// the patch is not visualized.
    pub fn from_rigid_json(
        text: &str,
        mut mesh: impl FnMut(&str) -> Option<ConnectedAsset>,
        mut height_map: impl FnMut(&str) -> Option<(usize, Vec<u16>)>,
    ) -> Option<Self> {
        let root = crate::vehicle_json::Object::parse_vehicle(text)?;
        if root.string("Template")? != "RigidTerrain" {
            return None;
        }
        let stem = |file: &str| {
            std::path::Path::new(file)
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_owned()
        };
        let mut terrain = Self::flat(0.0, f64::from(0.8f32))?;
        for patch in root.objects("Patches")? {
            let q = patch.numbers("Orientation")?;
            let [w, x, y, z] = <[f64; 4]>::try_from(q).ok()?;
            let frame = Frame {
                position: patch.vector("Location")?,
                rotation: Quat::new(w, x, y, z),
            };
            let mu = patch
                .object("Contact Material")?
                .number("Coefficient of Friction")?;
            let friction = f64::from(mu as f32);
            let geometry = patch.object("Geometry")?;
            let connected = match geometry.contains("Connected Mesh") {
                true => geometry.boolean("Connected Mesh")?,
                false => true,
            };
            let id = if geometry.contains("Dimensions") {
                let size = geometry.vector("Dimensions")?;
                terrain.add_box_patch(frame, size.x, size.y, size.z, None, friction)?
            } else if let Some(file) = geometry.string("Mesh Filename") {
                terrain.add_mesh_asset(frame, mesh(file)?, &stem(file), 0.0, friction)?
            } else {
                let file = geometry.string("Height Map Filename")?;
                let [sx, sy] = <[f64; 2]>::try_from(geometry.numbers("Size")?).ok()?;
                let [lo, hi] = <[f64; 2]>::try_from(geometry.numbers("Height Range")?).ok()?;
                let (columns, levels) = height_map(file)?;
                terrain
                    .add_height_map_patch(frame, columns, &levels, sx, sy, lo, hi, 0.0, friction)?;
                let id = terrain.patches.len() - 1;
                terrain.patches[id].mesh_name = stem(file);
                id
            };
            if !connected {
                terrain.set_connected_mesh(id, false);
            }
            let target = &mut terrain.patches[id];
            target.visualize = patch.contains("Visualization");
            if let Some(vis) = patch.object("Visualization") {
                if vis.contains("Color") {
                    let [r, g, b] = <[f64; 3]>::try_from(vis.numbers("Color")?).ok()?;
                    target.set_color(crate::color::Color::new(r as f32, g as f32, b as f32));
                }
                if let Some(file) = vis.string("Texture File") {
                    let [sx, sy] = match vis.numbers("Texture Scaling") {
                        Some(s) => <[f64; 2]>::try_from(s).ok()?,
                        None => [1.0, 1.0],
                    };
                    if !target.set_texture(file, sx as f32, sy as f32) {
                        return None;
                    }
                }
            }
        }
        Some(terrain)
    }

    /// `RigidTerrain::FindPoint`: the highest patch hit below `loc`, or
    /// `Some(None)` when no patch is hit. Box patches intersect their plane
    /// whatever the height of `loc`; mesh patches cast a ray down from `loc`.
    /// Invalid input returns `None`.
    pub fn find_point(&self, loc: Vec3) -> Option<Option<Sample>> {
        if !loc.is_finite() {
            return None;
        }
        self.locate(loc.x, loc.y, Some(loc.z))
    }

    /// `ChTerrain::GetProperties` of `RigidTerrain` and `FlatTerrain`: the
    /// [Terrain::find_point] hit, or the fallback plane. RigidTerrain misses
    /// return height 0 and the float friction 0.8, that is
    /// `Terrain::flat(0.0, f64::from(0.8f32))`; `FlatTerrain(h, mu)` is
    /// `Terrain::flat(h, mu)` without patches.
    ///
    /// Registered functors replace the matching values; with all four the
    /// ray cast is skipped, as in `RigidTerrain::GetProperties`.
    pub fn query(&self, loc: Vec3) -> Option<Sample> {
        if !loc.is_finite() {
            return None;
        }
        let mut sample = if self.all_functors() {
            self.fallback(loc.x, loc.y)
        } else {
            self.find_point(loc)?
                .unwrap_or_else(|| self.fallback(loc.x, loc.y))
        };
        self.apply_functors(loc, &mut sample);
        Some(sample)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn mesh_patches_survive_a_checkpoint() {
        let mut terrain = Terrain::flat(0.0, 0.5).unwrap();
        let frame = Frame::new(
            Vec3::new(1.0, -2.0, 0.3),
            Quat::from_axis_angle(Vec3::Z, 0.7),
        );
        let levels = [0, 30000, 65535, 1000, 20000, 40000];
        terrain
            .add_height_map_patch(frame, 3, &levels, 4.0, 2.0, -0.2, 0.8, 0.0, 0.6)
            .unwrap();
        let mut w = Writer::new(*b"TERR");
        terrain.write(&mut w).unwrap();
        let bytes = w.finish();
        let mut r = Reader::new(&bytes, *b"TERR").unwrap();
        let copy = Terrain::read(&mut r).unwrap();
        assert!(r.done());
        for (x, y) in [(1.0, -2.0), (0.4, -1.5), (2.2, -2.4), (9.0, 9.0)] {
            let loc = Vec3::new(x, y, 3.0);
            assert_eq!(copy.find_point(loc), terrain.find_point(loc));
        }
        assert!(terrain
            .find_point(Vec3::new(1.0, -2.0, 3.0))
            .unwrap()
            .is_some());
    }

    fn save(terrain: &Terrain) -> Vec<u8> {
        let mut w = Writer::new(*b"TERR");
        terrain.write(&mut w).unwrap();
        w.finish()
    }

    fn tilted_patch(angle: f64) -> Terrain {
        let mut terrain = Terrain::flat(0.0, 0.8).unwrap();
        let mesh = TriangleMesh::new(
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.3),
                Vec3::new(0., 2., 0.6),
            ],
            vec![[0, 1, 2]],
        )
        .unwrap();
        let axis = Vec3::new(0.2, -0.1, 1.).normalized();
        let frame = Frame::new(Vec3::new(1., 2., 0.5), Quat::from_axis_angle(axis, angle));
        terrain.add_mesh_patch(frame, mesh, 0.01, 0.45).unwrap();
        terrain
    }

    #[test]
    fn the_envelope_of_mesh_patches_survives_a_checkpoint() {
        let mut terrain = tilted_patch(0.7);
        let loc = Vec3::new(1.2, 2.1, 9.);
        let height = |t: &Terrain| t.find_point(loc).unwrap().unwrap().height;
        let (before, bytes) = (height(&terrain), save(&terrain));
        for refused in [-1e-9, 1.0 + 1e-9, f64::NAN, f64::INFINITY] {
            assert!(!terrain.set_mesh_envelope(refused));
            assert_eq!(save(&terrain), bytes);
        }
        assert!(terrain.set_mesh_envelope(1.) && terrain.set_mesh_envelope(0.));
        assert!((height(&terrain) - before).abs() > 1e-5);
        let own = save(&terrain);
        assert_ne!(own, bytes);
        let copy = Terrain::read(&mut Reader::new(&own, *b"TERR").unwrap()).unwrap();
        assert_eq!(save(&copy), own);
        assert_eq!(height(&copy), height(&terrain));
        assert!(terrain.set_mesh_envelope(ENVELOPE));
        assert_eq!(save(&terrain), bytes);
    }

    #[test]
    fn restored_mesh_patches_keep_their_rotation_bits() {
        // Normalizing this rotation a second time changes its last bit.
        for angle in [0.7, 1.43] {
            let terrain = tilted_patch(angle);
            let bytes = save(&terrain);
            let mut r = Reader::new(&bytes, *b"TERR").unwrap();
            let copy = Terrain::read(&mut r).unwrap();
            assert!(r.done());
            assert_eq!(save(&copy), bytes, "angle {angle}");
            let loc = Vec3::new(1.2, 2.1, 9.);
            assert_eq!(copy.find_point(loc), terrain.find_point(loc));
            assert!(copy.find_point(loc).unwrap().unwrap().height > 0.4);
        }
    }

    #[test]
    fn checkpoints_reject_mesh_rotations_that_are_not_unit() {
        let patch = |rotation: Quat| {
            let mut w = Writer::new(*b"TERR");
            w.f64(0.).unwrap();
            w.f64(0.8).unwrap();
            w.usize(1).unwrap();
            w.f64(0.5).unwrap();
            w.u8(4).unwrap();
            w.vec3(Vec3::ZERO).unwrap();
            w.quat(rotation).unwrap();
            w.f64(0.).unwrap();
            w.f64(2.).unwrap();
            w.usize(3).unwrap();
            for v in [Vec3::ZERO, Vec3::X, Vec3::Y] {
                w.vec3(v).unwrap();
            }
            w.usize(1).unwrap();
            for i in 0..3 {
                w.usize(i).unwrap();
            }
            let bytes = w.finish();
            let mut r = Reader::new(&bytes, *b"TERR").unwrap();
            Terrain::read(&mut r).filter(|_| r.done())
        };
        assert!(patch(Quat::IDENTITY).is_some());
        // A zero rotation stays rejected now that the callers normalize.
        let mut terrain = tilted_patch(0.7);
        let before = save(&terrain);
        let mesh = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap();
        let zero = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        };
        assert!(terrain.add_mesh_patch(zero, mesh, 0., 0.5).is_none());
        assert!(terrain
            .add_height_map_patch(zero, 2, &[0; 4], 1., 1., 0., 1., 0., 0.5)
            .is_none());
        assert_eq!(save(&terrain), before);
        for rotation in [
            Quat::new(2., 0., 0., 0.),
            Quat::new(0., 0., 0., 0.),
            Quat::new(1. + 1e-9, 0., 0., 0.),
            Quat::new(0.6, 0.8, 1e-5, 0.),
        ] {
            assert!(patch(rotation).is_none());
        }
        // A rotation that one normalization leaves a few ulp off unit length
        // loads, as the checkpoints of the earlier version do.
        let unit = Frame::new(Vec3::ZERO, Quat::new(0.3, -0.5, 0.7, 0.1)).rotation;
        assert!(patch(unit).is_some());
    }

    #[test]
    fn rays_without_height_start_above_the_swept_shell() {
        let frame = Frame::new(
            Vec3::new(1.0, -2.0, 0.3),
            Quat::from_axis_angle(Vec3::Z, 0.7),
        );
        let levels = [0, 30000, 65535, 1000, 20000, 40000];
        for sweep in [0.0, 1.2, 2.0, 5.0] {
            let mut terrain = Terrain::flat(-50.0, 0.5).unwrap();
            terrain
                .add_height_map_patch(frame, 3, &levels, 4.0, 2.0, -0.2, 0.8, sweep, 0.6)
                .unwrap();
            for (x, y) in [(1.0, -2.0), (0.4, -1.5), (1.5, -2.2)] {
                let sample = terrain.sample(x, y).unwrap().height;
                let far = terrain.query(Vec3::new(x, y, 100.0)).unwrap().height;
                // Single-precision hit fractions depend on the ray start.
                assert!(
                    (sample - far).abs() < 2e-5,
                    "sweep {sweep}: {sample} vs {far}"
                );
                assert!(sample > 0.4 + sweep, "sweep {sweep}: {sample}");
            }
        }
    }
}
