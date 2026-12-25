//! Collision meshes, floors and contact lists of the robot models in
//! `src/chrono_models/robot`.
//!
//! The rovers and the Turtlebot give every part the triangle mesh of its OBJ
//! file with a swept-sphere radius of 5 mm (`ChCollisionShapeTriangleMesh`),
//! a collision family and the families that it does not meet. Their
//! constructors set the default envelope of the collision shapes to 10 mm and the
//! default safe margin to 5 mm under NSC contacts. Units are meters.

use crate::{
    geometry::CollisionMesh,
    math::Vec3,
    physics::{Body, Hit, Material},
    surface::{ConnectedAsset, TriangleMesh},
};
use std::collections::BTreeMap;

/// Swept-sphere radius of the collision meshes.
pub const SWEEP_RADIUS: f64 = 0.005;
/// `SetDefaultSuggestedEnvelope` of the robot constructors for NSC contacts.
pub const ENVELOPE: f64 = 0.01;
/// `SetDefaultSuggestedMargin` of the robot constructors for NSC contacts.
pub const MARGIN: f64 = 0.005;
/// Side and thickness of a floor box.
const FLOOR: (f64, f64) = (20., 1.);
/// Mass of a floor box with a density of 1000 kg/m^3. A smooth contact reads the
/// mass of a fixed body too.
const FLOOR_MASS: f64 = 4e5;

/// Contact material of `DefaultContactMaterial` for NSC contacts: friction 0.4
/// in single precision and restitution 0. After `use_smooth_contacts` the shapes take the
/// elasticity of its SMC branch, [`super::rover_parts::ELASTICITY`].
pub fn default_material() -> Material {
    Material {
        friction: Some(f64::from(0.4_f32)),
        restitution: Some(0.),
        ..Material::default()
    }
}

/// Collision mesh of an OBJ file, as
/// `CreateFromWavefrontFile(file, false, false)` and
/// `ChCollisionShapeTriangleMesh` give it. Triangles without an area make no
/// contact and are left out. `None` for text that is not a usable mesh.
pub fn collision_mesh(text: &str) -> Option<CollisionMesh> {
    collision_surface(&ConnectedAsset::from_obj(text, false, false).ok()?.mesh)
}

/// Collision mesh of a surface without its triangles that have no area.
pub(crate) fn collision_surface(mesh: &TriangleMesh) -> Option<CollisionMesh> {
    let vertices = mesh.vertices().to_vec();
    let faces = mesh
        .faces()
        .iter()
        .copied()
        .filter(|&[a, b, c]| {
            let normal = (vertices[b] - vertices[a]).cross(vertices[c] - vertices[a]);
            normal.norm() >= f64::MIN_POSITIVE
        })
        .collect();
    CollisionMesh::new(TriangleMesh::new(vertices, faces).ok()?)
}

/// Family mask of a shape that meets every family but `excluded`, as
/// `DisallowCollisionsWith` leaves it.
pub fn family_mask(excluded: &[u8]) -> u16 {
    excluded.iter().fold(0x7fff, |mask, &f| mask & !(1 << f))
}

/// Gives `body` the collision mesh, its filter and its material, enabled.
pub fn attach_mesh(
    body: &mut Body,
    mesh: &CollisionMesh,
    family: u8,
    excluded: &[u8],
    material: Material,
) {
    body.mesh = Some(mesh.clone());
    body.mesh_sweep_radius = SWEEP_RADIUS;
    body.collision_envelope = ENVELOPE;
    body.family = family;
    body.mask = family_mask(excluded);
    body.material = material;
    body.collide = true;
}

/// Fixed floor, a box of 20 m x 20 m x 1 m under the point `under`, whose top is
/// at `height` along the unit vector `up`, one of the axes. `None` for a height
/// that is not finite or an invalid material.
pub fn floor(up: Vec3, under: Vec3, height: f64, material: Material) -> Option<Body> {
    if !height.is_finite() || !material.valid() {
        return None;
    }
    let (side, thickness) = FLOOR;
    let at = under + up * (height - 0.5 * thickness - under.dot(up));
    let lengths = Vec3::new(side, side, side) - up * (side - thickness);
    let mut floor = Body::cuboid(FLOOR_MASS, at, lengths).ok()?;
    floor.fixed = true;
    floor.material = material;
    Some(floor)
}

/// A floor whose shape has the default envelope and margin of the robot constructors.
pub fn robot_floor(up: Vec3, under: Vec3, height: f64, material: Material) -> Option<Body> {
    let mut floor = floor(up, under, height, material)?;
    floor.collision_envelope = ENVELOPE;
    floor.mesh_box_margin = MARGIN;
    Some(floor)
}

/// Contacts between two bodies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPair {
    /// Lower body index.
    pub first: usize,
    /// Higher body index.
    pub second: usize,
    /// Number of contact points.
    pub count: usize,
    /// Smallest signed distance, negative in penetration.
    pub distance: f64,
}

/// The contacts grouped by body pair, in ascending order of the indices.
pub fn pairs(hits: &[Hit]) -> Vec<ContactPair> {
    let mut map = BTreeMap::new();
    for hit in hits {
        let key = (hit.a.min(hit.b), hit.a.max(hit.b));
        let (count, distance) = map.entry(key).or_insert((0, f64::INFINITY));
        *count += 1;
        *distance = f64::min(*distance, hit.contact.depth);
    }
    map.into_iter()
        .map(|((first, second), (count, distance))| ContactPair {
            first,
            second,
            count,
            distance,
        })
        .collect()
}
