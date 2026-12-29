//! Geometry from `src/chrono/geometry/Ch{AABB,Sphere,Box,Capsule,Cylinder}.cpp` and contact
//! queries from `src/chrono/collision/multicore/ChNarrowphasePRIMS.cpp`.

use crate::math::{Frame, Quat, Vec3};
use std::f64::consts::PI;

mod any;
pub use any::{AnyGeometry, GeometryKind, GEOMETRY_CLASSES};
pub(crate) mod archive;
#[cfg(test)]
mod box_cylinder_test;
mod box_detector;
pub mod bullet_queries;
mod capsule;
mod capsule_box;
mod capsule_pair;
mod convex;
mod cylinder;
mod float_math;
mod hull;
mod intersection;
mod manifold;

// ChUtilsGeometry::PointTrianglePlaneDistance, after projection onto
// the face plane. Keep the operation order for contacts on shared edges.
pub(crate) fn triangle_uv([a, b, c]: [Vec3; 3], p: Vec3) -> [f64; 2] {
    let dx = b - a;
    let dy = c - a;
    let wp = p - a;
    let d00 = dx.dot(dx);
    let d01 = dx.dot(dy);
    let d11 = dy.dot(dy);
    let d20 = wp.dot(dx);
    let d21 = wp.dot(dy);
    let denom = d00 * d11 - d01 * d01;
    let u = (d11 * d20 - d01 * d21) / denom;
    let v = (d00 * d21 - d01 * d20) / denom;
    [u, v]
}

/// `ChAxis` (ChGeometry.h): the body axis along which a shape with an axis of its own, its local Z, points.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ShapeAxis {
    X,
    Y,
    #[default]
    Z,
}

impl ShapeAxis {
    /// The frame rotation of the shape in the body, as `ChBodyEasyCylinder::SetupBody` chooses it: a quarter turn about Y
    /// for X, about X for Y (which points the shape along -Y) and none for Z.
    pub fn rotation(self) -> Quat {
        let (s, c) = crate::math::half_sin_cos(std::f64::consts::FRAC_PI_2);
        match self {
            Self::X => Quat::from_scalar_vector(c, Vec3::Y * s),
            Self::Y => Quat::from_scalar_vector(c, Vec3::X * s),
            Self::Z => Quat::IDENTITY,
        }
    }

    /// Principal moments about the body axes from the moment `axial` about this axis and `transverse` about the others.
    pub fn moments(self, axial: f64, transverse: f64) -> Vec3 {
        let at = |axis| if axis == self { axial } else { transverse };
        Vec3::new(at(Self::X), at(Self::Y), at(Self::Z))
    }
}

type CompoundSlots = Vec<((usize, usize), ContactManifold)>;

fn child_key(i: usize, j: usize) -> u64 {
    ((i as u64) << 32) | j as u64
}

type RigidPairHits = Vec<([usize; 4], Contact)>;

/// One proxy per rigid mesh followed by the XYZ faces. Only compound
/// meshes retain child manifolds between collision passes.
#[derive(Clone, Debug, Default)]
pub(crate) struct RigidTriangleHistory {
    filters: Vec<(u8, u16)>,
    proxies: crate::broadphase::TriangleProxies,
    order: Vec<(usize, usize, u64)>,
    paired: std::collections::BTreeMap<(usize, usize), CompoundSlots>,
    slots: std::collections::BTreeMap<(usize, usize), Vec<(usize, ContactManifold)>>,
}

/// The one-body API shares the same dispatcher with rigid proxy zero.
pub(crate) type RigidXyzHistory = RigidTriangleHistory;

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum SurfacePair {
    Bodies(usize, usize, usize, usize),
    Rigid(usize, usize, usize),
    Internal(usize, usize),
}

impl RigidTriangleHistory {
    /// The first `split` proxies are rigid bodies. Skin faces have their
    /// own proxies, while rigid faces share a proxy and use child IDs.
    pub(crate) fn ordered_contacts(
        &self,
        rigid: Vec<([usize; 3], Contact)>,
        internal: Vec<([usize; 2], Contact)>,
        split: usize,
        bodies: RigidPairHits,
    ) -> Vec<(SurfacePair, Contact)> {
        if internal.is_empty() && bodies.is_empty() {
            return rigid
                .into_iter()
                .map(|([body, i, j], hit)| (SurfacePair::Rigid(body, i, j), hit))
                .collect();
        }
        let ranks: std::collections::BTreeMap<_, _> = self
            .order
            .iter()
            .copied()
            .enumerate()
            .map(|(rank, key)| (key, rank))
            .collect();
        let mut hits: Vec<_> = rigid
            .into_iter()
            .map(|([body, i, j], hit)| (SurfacePair::Rigid(body, i, j), hit))
            .chain(
                bodies
                    .into_iter()
                    .filter(|([a, b, i, j], _)| ranks.contains_key(&(*a, *b, child_key(*i, *j))))
                    .map(|([a, b, i, j], hit)| (SurfacePair::Bodies(a, b, i, j), hit)),
            )
            .chain(
                internal
                    .into_iter()
                    .filter(|([i, j], _)| ranks.contains_key(&(i + split, j + split, 0)))
                    .map(|([i, j], hit)| (SurfacePair::Internal(i, j), hit)),
            )
            .collect();
        hits.sort_by_key(|(pair, _)| {
            ranks[&match pair {
                SurfacePair::Bodies(a, b, i, j) => (*a, *b, child_key(*i, *j)),
                SurfacePair::Rigid(body, i, j) => (*body, j + split, child_key(*i, 0)),
                SurfacePair::Internal(i, j) => (i + split, j + split, 0),
            }]
        });
        hits
    }
}

/// Persistent scalar slots for one ordered pair in the mesh dispatcher.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct ChildHistory {
    /// Box and cylinder witnesses in Bullet proxy order.
    pub(crate) direct: ContactManifold,
    /// Primitive slots and single-triangle slots survive different shape tests.
    pub(crate) primitive: bool,
    /// Compound against a single face or primitive, in dispatcher order.
    pub(crate) single: Vec<(usize, ContactManifold)>,
    /// Larger compound pairs use sparse face IDs in dispatcher order.
    pub(crate) multiple: Vec<((usize, usize), ContactManifold)>,
    /// Two two-leaf trees use twice the first face ID plus the second.
    pub(crate) order: Vec<u8>,
    pub(crate) manifolds: [ContactManifold; 4],
    /// The shape lists of the lower and the higher body, 0 for a body without one.
    pub(crate) lists: [u64; 2],
}
impl ChildHistory {
    /// Reverse a compound pair while keeping each dispatcher slot in place.
    /// A compound against a single face always dispatches compound-first.
    pub(crate) fn transpose_compounds(&mut self) {
        // In the compact 2×2 layout only the off-diagonal indices move.
        for id in &mut self.order {
            *id = (*id % 2) * 2 + *id / 2;
        }
        self.manifolds.swap(1, 2);
        for manifold in &mut self.manifolds {
            manifold.reverse_pair();
        }
        for ((a, b), manifold) in &mut self.multiple {
            std::mem::swap(a, b);
            manifold.reverse_pair();
        }
    }

    // Preserve the compact legacy IDs for two-by-two meshes. Larger
    // compound pairs use the two face indices in query order.
    pub(crate) fn child_ids(&self) -> impl Iterator<Item = u64> + '_ {
        self.order
            .iter()
            .copied()
            .map(u64::from)
            .chain(self.single.iter().map(|(id, _)| *id as u64))
            .chain(self.multiple.iter().map(|&((a, b), _)| child_key(a, b)))
    }
}
mod mesh;
pub(crate) use mesh::shape_list;
mod pair;
mod path_shapes;
mod primitive_ray;
pub(crate) mod ray;
pub use primitive_ray::{primitive_ray, PrimitiveHit, RayPrimitive};
mod quadric;
pub use quadric::{Cone, Ellipsoid, QuadricProperties};
mod rounded;
pub use rounded::{RoundedBox, RoundedCylinder, RoundedProperties};
mod scalar;
mod wireframe;

pub(crate) fn scalar_point(frame: Frame) -> Option<impl Fn(Vec3) -> Vec3> {
    let transform = scalar::Transform::new(frame)?;
    Some(move |point| transform.world(point).widened())
}
mod separated;
mod simplex;
mod smooth_shapes;
mod sweep;
pub use capsule::Capsule;
pub use cylinder::Cylinder;
pub use manifold::{CachedContact, ContactManifold, ManifoldPoint, RefreshedPoint};
pub use mesh::CollisionMesh;
pub(crate) use mesh::{triangle_projection, TriangleProjection};
pub(crate) use pair::Primitive;
pub use separated::{ScalarContact, TrianglePair};
pub(crate) use sweep::closest_triangle_cores;
pub use sweep::{
    rotating_triangle_sweep, triangle_sweep, ImpactInterval, InvalidSweep, MeshImpact,
    RotatingMeshImpact, RotationSweepError,
};

/// Offsets for triangle contacts with boxes and cylinders. Only the envelope is nonphysical.
#[derive(Default, Clone, Copy)]
pub(crate) struct MeshContactOptions {
    pub sweep: f64,
    pub rounding: f64,
    pub mesh_envelope: f64,
    pub primitive_envelope: f64,
    /// Coupled NSC dispatch order, absent for reduced support patches.
    pub mesh_first: Option<bool>,
    /// Pose of the primitive in its collision object, for the child of a compound.
    pub primitive_child: Option<Frame>,
}

/// Axis-aligned bounds. The default inverted box accumulates points via `include`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

fn splat(x: f64) -> Vec3 {
    Vec3::new(x, x, x)
}

impl Default for Aabb {
    fn default() -> Self {
        Self {
            min: splat(f64::MAX),
            max: splat(f64::MIN),
        }
    }
}

impl Aabb {
    pub fn center(self) -> Vec3 {
        self.min * 0.5 + self.max * 0.5
    }

    pub fn size(self) -> Vec3 {
        self.max - self.min
    }

    /// True when any axis is inverted, so the box contains no point.
    pub fn is_inverted(self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    /// ChAABB::IsInverted: `min > max`, which ChVector3 evaluates on all three
    /// axes together. A box inverted on one or two axes is not inverted here.
    pub fn is_inverted_all_axes(self) -> bool {
        self.min.x > self.max.x && self.min.y > self.max.y && self.min.z > self.max.z
    }

    pub fn include(&mut self, point: Vec3) {
        *self = self.union(Self {
            min: point,
            max: point,
        });
    }

    pub fn union(self, other: Self) -> Self {
        Self {
            min: Vec3::new(
                self.min.x.min(other.min.x),
                self.min.y.min(other.min.y),
                self.min.z.min(other.min.z),
            ),
            max: Vec3::new(
                self.max.x.max(other.max.x),
                self.max.y.max(other.max.y),
                self.max.z.max(other.max.z),
            ),
        }
    }

    /// ChGeometry::InflateBoundingBox: grow this box to include the bounds
    /// of a geometry, the union. With `compiled_quirks` the C++ result:
    /// ChGeometry.cpp:56 takes the componentwise minimum for the maximum
    /// corner too, so the maximum can shrink.
    pub fn inflate_by(self, geometry: Self, compiled_quirks: bool) -> Self {
        if !compiled_quirks {
            return self.union(geometry);
        }
        let mut result = self.union(geometry);
        result.max = Vec3::new(
            self.max.x.min(geometry.max.x),
            self.max.y.min(geometry.max.y),
            self.max.z.min(geometry.max.z),
        );
        result
    }

    /// Apply a collision mesh's outward layer to its raw vertex bounds.
    pub(crate) fn with_mesh_sweep(self, radius: f64) -> Self {
        if radius > 0. && !self.is_inverted() {
            self.inflate(Vec3::new(radius, radius, radius))
        } else {
            self
        }
    }

    pub fn inflate(self, amount: Vec3) -> Self {
        Self {
            min: self.min - amount,
            max: self.max + amount,
        }
    }

    /// Match ChOverlapTestAABB's half-open interval on each axis.
    pub fn contains(self, p: Vec3) -> bool {
        self.min.x <= p.x
            && p.x < self.max.x
            && self.min.y <= p.y
            && p.y < self.max.y
            && self.min.z <= p.z
            && p.z < self.max.z
    }

    /// Test a closed box against this half-open region, as in ChOverlapTestAABB.
    /// A box inverted on any axis contains no point and overlaps nothing.
    pub fn overlaps(self, other: Self) -> bool {
        !self.is_inverted() && !other.is_inverted() && self.overlaps_as_compiled(other)
    }

    /// ChOverlapTestAABB::IsOverlap as compiled: the six comparisons only.
    /// An inverted box can pass them, for example `(1,1,1)..(0,0,0)` against
    /// `(-5,-5,-5)..(5,5,5)`, although it contains no point (ChAABB.cpp:155).
    pub fn overlaps_as_compiled(self, other: Self) -> bool {
        self.min.x <= other.max.x
            && other.min.x < self.max.x
            && self.min.y <= other.max.y
            && other.min.y < self.max.y
            && self.min.z <= other.max.z
            && other.min.z < self.max.z
    }

    /// Bullet's TestAabbAgainstAabb2 (cbtAabbUtil2.h): closed boxes, so boxes
    /// that touch overlap. cbtCompoundCollisionAlgorithm.cpp:128-140 runs the
    /// pair of a compound child and another shape only while this test passes
    /// for their world boxes in metres, each with its collision margin and
    /// without the contact breaking threshold that the broad phase adds
    /// (cbtCollisionWorld.cpp:160). A shape that ChCollisionModelBullet adds
    /// with a frame is such a child (ChCollisionModelBullet.cpp:278-292).
    pub fn overlaps_inclusive(self, other: Self) -> bool {
        self.min.x <= other.max.x
            && other.min.x <= self.max.x
            && self.min.y <= other.max.y
            && other.min.y <= self.max.y
            && self.min.z <= other.max.z
            && other.min.z <= self.max.z
    }

    /// Enclose the rotated and translated box using Arvo's interval method.
    /// A box inverted on any axis is empty and maps to the default box.
    pub fn transform(self, frame: Frame) -> Self {
        if self.is_inverted() {
            return Self::default();
        }
        self.transform_as_compiled(frame)
    }

    /// ChAABB::Transform as compiled: only a box inverted on all three axes
    /// maps to the default box (ChAABB.cpp:110); a partly inverted box is
    /// transformed interval by interval.
    pub fn transform_as_compiled(self, frame: Frame) -> Self {
        if self.is_inverted_all_axes() {
            return Self::default();
        }
        let mut result = Self {
            min: frame.position,
            max: frame.position,
        };
        for (axis, lo, hi) in [
            (Vec3::X, self.min.x, self.max.x),
            (Vec3::Y, self.min.y, self.max.y),
            (Vec3::Z, self.min.z, self.max.z),
        ] {
            let direction = frame.rotation.rotate(axis);
            let mut interval = Self::default();
            interval.include(direction * lo);
            interval.include(direction * hi);
            result.min += interval.min;
            result.max += interval.max;
        }
        result
    }
}

/// ChIntAABB: an integer box, for example of grid cells. The default box is
/// inverted, from `i32::MAX` to `-i32::MAX`, as in C++.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IntAabb {
    pub min: [i32; 3],
    pub max: [i32; 3],
}

impl Default for IntAabb {
    fn default() -> Self {
        Self {
            min: [i32::MAX; 3],
            max: [-i32::MAX; 3],
        }
    }
}

impl IntAabb {
    /// ChIntAABB::Size: `max - min` per axis, or None on overflow.
    pub fn size(self) -> Option<[i32; 3]> {
        let [a, b, c] = [0, 1, 2].map(|i| self.max[i].checked_sub(self.min[i]));
        Some([a?, b?, c?])
    }

    /// ChIntAABB::IsInverted, on all three axes together as ChAABB.
    pub fn is_inverted(self) -> bool {
        (0..3).all(|i| self.min[i] > self.max[i])
    }

    /// ChIntAABB `+`: the componentwise union.
    pub fn union(self, other: Self) -> Self {
        Self {
            min: [0, 1, 2].map(|i| self.min[i].min(other.min[i])),
            max: [0, 1, 2].map(|i| self.max[i].max(other.max[i])),
        }
    }

    /// ChIntAABB `+=` with a point.
    pub fn include(&mut self, point: [i32; 3]) {
        *self = self.union(Self {
            min: point,
            max: point,
        });
    }

    /// ChAABB(ChIntAABB, spacing): both corners scaled by the cell spacing.
    pub fn scaled(self, spacing: f64) -> Option<Aabb> {
        let corner = |c: [i32; 3]| Vec3::new(c[0].into(), c[1].into(), c[2].into()) * spacing;
        let aabb = Aabb {
            min: corner(self.min),
            max: corner(self.max),
        };
        (spacing.is_finite() && aabb.min.is_finite() && aabb.max.is_finite()).then_some(aabb)
    }
}

/// Solid sphere in its local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    radius: f64,
}

impl Sphere {
    /// A sphere that may have radius zero, as a collision shape stores it.
    pub(crate) fn sized(radius: f64) -> Option<Self> {
        (radius.is_finite() && radius >= 0.).then_some(Self { radius })
    }

    pub fn new(radius: f64) -> Option<Self> {
        (radius.is_finite() && radius > 0.0).then_some(Self { radius })
    }

    pub fn radius(self) -> f64 {
        self.radius
    }

    pub fn volume(self) -> f64 {
        (4.0 / 3.0) * PI * self.radius.powi(3)
    }

    /// Diagonal of the inertia tensor per unit mass about the centroid.
    pub fn gyration(self) -> Vec3 {
        splat(0.4 * self.radius * self.radius)
    }

    pub fn bounds(self) -> Aabb {
        Aabb {
            min: splat(-self.radius),
            max: splat(self.radius),
        }
    }

    /// ChSphere::GetBoundingSphereRadius.
    pub fn bounding_radius(self) -> f64 {
        self.radius
    }
}

/// Solid box specified by its full local side lengths.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cuboid {
    lengths: Vec3,
}

impl Cuboid {
    /// A box that may have zero lengths, as a collision shape stores it.
    pub(crate) fn sized(lengths: Vec3) -> Option<Self> {
        (lengths.is_finite() && lengths.x >= 0. && lengths.y >= 0. && lengths.z >= 0.)
            .then_some(Self { lengths })
    }

    pub fn new(lengths: Vec3) -> Option<Self> {
        (lengths.is_finite() && lengths.x > 0.0 && lengths.y > 0.0 && lengths.z > 0.0)
            .then_some(Self { lengths })
    }

    pub fn lengths(self) -> Vec3 {
        self.lengths
    }

    pub fn volume(self) -> f64 {
        self.lengths.x * self.lengths.y * self.lengths.z
    }

    /// Diagonal of the inertia tensor per unit mass about the centroid.
    pub fn gyration(self) -> Vec3 {
        let Vec3 { x, y, z } = self.lengths;
        Vec3::new(y * y + z * z, z * z + x * x, x * x + y * y) / 12.0
    }

    pub fn bounds(self) -> Aabb {
        Aabb {
            min: self.lengths * -0.5,
            max: self.lengths * 0.5,
        }
    }

    /// ChBox::GetBoundingSphereRadius: half the diagonal.
    pub fn bounding_radius(self) -> f64 {
        self.lengths.norm() / 2.
    }

    /// ChBox::Evaluate: the point at parameters `uvw` in `[0,1]^3`, mapped
    /// to the box from corner to corner. With `compiled_quirks` the C++
    /// result: ChBox.cpp scales by the half lengths, so it covers only the
    /// central half of each side. Parameters outside `[0,1]` extrapolate.
    pub fn evaluate(self, uvw: Vec3, compiled_quirks: bool) -> Option<Vec3> {
        let scale = if compiled_quirks {
            self.lengths * 0.5
        } else {
            self.lengths
        };
        let p = Vec3::new(
            scale.x * (uvw.x - 0.5),
            scale.y * (uvw.y - 0.5),
            scale.z * (uvw.z - 0.5),
        );
        p.is_finite().then_some(p)
    }

    /// Return a contact within the separation margin. As in Chrono, skip
    /// sphere centers inside the box or too close to determine a normal.
    pub fn contact_sphere(
        self,
        frame: Frame,
        center: Vec3,
        sphere: Sphere,
        separation: f64,
    ) -> Option<Contact> {
        if !separation.is_finite() || separation < 0.0 {
            return None;
        }
        let local = frame.rotation.conjugate().rotate(center - frame.position);
        let half = self.lengths * 0.5;
        let nearest = Vec3::new(
            local.x.clamp(-half.x, half.x),
            local.y.clamp(-half.y, half.y),
            local.z.clamp(-half.z, half.z),
        );
        let delta = local - nearest;
        let d2 = delta.dot(delta);
        if !d2.is_finite() || d2 <= 1e-12 || d2 >= (sphere.radius + separation).powi(2) {
            return None;
        }
        let distance = d2.sqrt();
        let normal = frame.rotation.rotate(delta / distance);
        let axes = [delta.x, delta.y, delta.z]
            .into_iter()
            .filter(|x| *x != 0.0)
            .count();
        Some(Contact {
            normal,
            point_a: frame.position + frame.rotation.rotate(nearest),
            point_b: center - normal * sphere.radius,
            depth: distance - sphere.radius,
            effective_radius: if axes == 1 {
                sphere.radius
            } else {
                sphere.radius * EDGE_RADIUS / (sphere.radius + EDGE_RADIUS)
            },
        })
    }
}

// Default edge curvature radius in ChNarrowphasePRIMS.
const EDGE_RADIUS: f64 = 0.1;

/// Half-extents and principal axes, with the center expressed relative to
/// box A to keep the clipping arithmetic independent of the world origin.
struct OrientedBox {
    center: Vec3,
    axes: [Vec3; 3],
    half: [f64; 3],
}

impl OrientedBox {
    fn new(shape: Cuboid, frame: Frame, origin: Vec3) -> Self {
        let h = shape.lengths * 0.5;
        Self {
            center: frame.position - origin,
            axes: [Vec3::X, Vec3::Y, Vec3::Z].map(|a| frame.rotation.rotate(a)),
            half: [h.x, h.y, h.z],
        }
    }

    fn projection_radius(&self, axis: Vec3) -> f64 {
        (0..3)
            .map(|i| self.half[i] * self.axes[i].dot(axis).abs())
            .sum()
    }

    fn support_edge(&self, direction: Vec3, parallel: usize) -> Vec3 {
        let mut center = self.center;
        for i in 0..3 {
            if i != parallel {
                center += self.axes[i] * self.half[i].copysign(self.axes[i].dot(direction));
            }
        }
        center
    }

    // Clip the incident quadrilateral against the four sides of the reference
    // face. The remaining polygon has at most eight corners.
    fn face_contacts(
        &self,
        axis: usize,
        outward: Vec3,
        other: &Self,
        separation: f64,
    ) -> Vec<Contact> {
        let alignment = other.axes.map(|a| a.dot(outward).abs());
        let mut face = 0;
        for i in 1..3 {
            if alignment[i] > alignment[face] {
                face = i;
            }
        }
        let center = other.center
            - other.axes[face] * other.half[face].copysign(other.axes[face].dot(outward));
        let u = (face + 1) % 3;
        let v = (face + 2) % 3;
        let du = other.axes[u] * other.half[u];
        let dv = other.axes[v] * other.half[v];
        let mut polygon = vec![
            center - du - dv,
            center + du - dv,
            center + du + dv,
            center - du + dv,
        ];
        let mut scratch = Vec::with_capacity(8);
        for i in 0..3 {
            if i == axis {
                continue;
            }
            for side in [self.axes[i], -self.axes[i]] {
                let distance = |p: Vec3| (p - self.center).dot(side) - self.half[i];
                let Some(mut prev) = polygon.last().copied() else {
                    return Vec::new();
                };
                let mut a = distance(prev);
                scratch.clear();
                for &point in &polygon {
                    let b = distance(point);
                    // Endpoints exactly on the plane are emitted only once.
                    if (a < 0.0 && b > 0.0) || (a > 0.0 && b < 0.0) {
                        scratch.push(prev + (point - prev) * (a / (a - b)));
                    }
                    if b <= 0.0 {
                        scratch.push(point);
                    }
                    prev = point;
                    a = b;
                }
                std::mem::swap(&mut polygon, &mut scratch);
            }
        }
        polygon
            .into_iter()
            .filter_map(|point_b| {
                let depth = (point_b - self.center).dot(outward) - self.half[axis];
                (depth < separation).then_some(Contact {
                    normal: outward,
                    point_a: point_b - outward * depth,
                    point_b,
                    depth,
                    effective_radius: EDGE_RADIUS,
                })
            })
            .collect()
    }
}

impl Cuboid {
    /// Penetrating contacts for two oriented boxes, following the separating
    /// axis and feature approach of ChNarrowphasePRIMS::box_box. Frames must
    /// have unit rotations. No margin is applied to separated boxes.
    pub fn contact_cuboid(self, frame: Frame, other: Cuboid, other_frame: Frame) -> Vec<Contact> {
        self.cuboid_manifold(frame, other, other_frame, 0.)
    }

    /// The same contacts, with all points of the facing features whose gap is
    /// less than the separation. The points lie on the boxes.
    pub(crate) fn cuboid_manifold(
        self,
        frame: Frame,
        other: Cuboid,
        other_frame: Frame,
        separation: f64,
    ) -> Vec<Contact> {
        enum Feature {
            FaceA(usize),
            FaceB(usize),
            Edges(usize, usize),
        }
        let a = OrientedBox::new(self, frame, frame.position);
        let b = OrientedBox::new(other, other_frame, frame.position);
        let mut best = f64::INFINITY;
        let mut normal = Vec3::ZERO;
        let mut feature = Feature::FaceA(0);
        // Prefer face manifolds for near-ties with parallel edge pairs.
        let mut overlaps = |axis: Vec3, candidate: Feature| {
            let offset = b.center.dot(axis);
            let radius = a.projection_radius(axis) + b.projection_radius(axis);
            let penetration = radius - offset.abs();
            if !penetration.is_finite() || penetration <= -separation {
                return false;
            }
            if penetration + 32.0 * f64::EPSILON * radius < best {
                best = penetration;
                normal = if offset < 0.0 { -axis } else { axis };
                feature = candidate;
            }
            true
        };
        for i in 0..3 {
            if !overlaps(a.axes[i], Feature::FaceA(i)) || !overlaps(b.axes[i], Feature::FaceB(i)) {
                return Vec::new();
            }
        }
        for (i, axis_a) in a.axes.iter().enumerate() {
            for (j, axis_b) in b.axes.iter().enumerate() {
                let axis = axis_a.cross(*axis_b);
                let length = axis.norm();
                if length > 1e-12 && !overlaps(axis / length, Feature::Edges(i, j)) {
                    return Vec::new();
                }
            }
        }
        let mut contacts = match feature {
            Feature::FaceA(i) => a.face_contacts(i, normal, &b, separation),
            Feature::FaceB(i) => {
                let mut contacts = b.face_contacts(i, -normal, &a, separation);
                for c in &mut contacts {
                    std::mem::swap(&mut c.point_a, &mut c.point_b);
                    c.normal = normal;
                }
                contacts
            }
            Feature::Edges(i, j) => {
                // The separating direction is perpendicular to both support
                // edges. Intersect their projections onto its normal plane.
                let ca = a.support_edge(normal, i);
                let cb = b.support_edge(-normal, j);
                let u = a.axes[i];
                let v = b.axes[j];
                let denom = u.cross(v).dot(normal);
                let s = (cb - ca).cross(v).dot(normal) / denom;
                let t = (cb - ca).cross(u).dot(normal) / denom;
                vec![Contact {
                    normal,
                    depth: -best,
                    point_a: ca + u * s.clamp(-a.half[i], a.half[i]),
                    point_b: cb + v * t.clamp(-b.half[j], b.half[j]),
                    effective_radius: EDGE_RADIUS * 0.5,
                }]
            }
        };
        // Across a gap the separating axis gives the distance only when a
        // witness attains it. Otherwise the nearest features are a corner or an
        // edge beside the facing features.
        let tolerance = 1e-10 * a.half.iter().chain(&b.half).fold(0., |m: f64, &h| m.max(h));
        if separation > 0. && best <= tolerance {
            let attained = contacts.iter().any(|c| {
                c.depth <= tolerance - best
                    && (c.point_b - c.point_a - c.normal * c.depth).norm() <= tolerance
            });
            if !attained {
                return convex::nearest_cuboids(self, frame, other, other_frame, separation);
            }
        }
        for c in &mut contacts {
            c.point_a += frame.position;
            c.point_b += frame.position;
        }
        contacts
    }
}

/// Witness points in world coordinates. The normal points from A to B.
/// Depth is negative for penetration and positive for a gap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    pub normal: Vec3,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub depth: f64,
    pub effective_radius: f64,
}

/// Sphere contact strictly within the nonnegative separation margin.
/// Near-coincident centers have no unique normal, so return no contact.
pub fn sphere_sphere(a: Vec3, ra: f64, b: Vec3, rb: f64, separation: f64) -> Option<Contact> {
    Sphere::new(ra)?;
    Sphere::new(rb)?;
    let delta = b - a;
    let d2 = delta.dot(delta);
    let sum = ra + rb;
    if !separation.is_finite()
        || separation < 0.0
        || !sum.is_finite()
        || !d2.is_finite()
        || d2 < 1e-12
        || d2 >= (sum + separation).powi(2)
    {
        return None;
    }
    let distance = d2.sqrt();
    let normal = delta / distance;
    Some(Contact {
        normal,
        point_a: a + normal * ra,
        point_b: b - normal * rb,
        depth: distance - sum,
        effective_radius: ra * (rb / sum),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn cached_face(x: f64) -> ContactManifold {
        ContactManifold::from_points(&[CachedContact {
            point: ManifoldPoint {
                local_a: x * Vec3::X,
                local_b: Vec3::Y,
                normal_on_b: Vec3::Z,
            },
            distance: -x,
        }])
        .unwrap()
    }

    #[test]
    fn compact_compound_transpose_preserves_slots_and_separations() {
        let mut cache = ChildHistory {
            order: vec![3, 1, 2, 0],
            manifolds: [1., 2., 3., 4.].map(cached_face),
            ..Default::default()
        };
        let original = cache.clone();
        cache.transpose_compounds();
        assert_eq!(cache.order, [3, 2, 1, 0]);
        for (manifold, x) in cache.manifolds.iter().zip([1., 3., 2., 4.]) {
            let contact = manifold.points()[0];
            assert_eq!(contact.point.local_a, Vec3::Y);
            assert_eq!(contact.point.local_b, x * Vec3::X);
            assert_eq!(contact.point.normal_on_b, -Vec3::Z);
            assert_eq!(contact.distance, -x);
        }
        cache.transpose_compounds();
        assert_eq!(cache, original);
    }

    #[test]
    fn sparse_compound_transpose_keeps_empty_slots_and_single_face_order() {
        let mut cache = ChildHistory {
            multiple: vec![((0, 257), cached_face(2.)), ((9, 7), Default::default())],
            ..Default::default()
        };
        let original = cache.clone();
        cache.transpose_compounds();
        assert_eq!(
            cache.child_ids().collect::<Vec<_>>(),
            [257u64 << 32, (7u64 << 32) | 9]
        );
        assert_eq!(cache.multiple[0].1.points()[0].point.normal_on_b, -Vec3::Z);
        assert!(cache.multiple[1].1.points().is_empty());
        cache.transpose_compounds();
        assert_eq!(cache, original);

        let mut single = ChildHistory {
            single: vec![(7, cached_face(1.))],
            ..Default::default()
        };
        let original = single.clone();
        single.transpose_compounds();
        assert_eq!(single, original);
    }

    #[test]
    fn half_open_region() {
        let mut bounds = Aabb::default();
        assert!(bounds.is_inverted());
        bounds.include(Vec3::ZERO);
        bounds.include(splat(2.0));
        assert_eq!(bounds.center(), splat(1.0));
        assert!(bounds.contains(bounds.min));
        assert!(!bounds.contains(bounds.max));
        let neighbor = Aabb {
            min: splat(2.0),
            max: splat(3.0),
        };
        assert!(!bounds.overlaps(neighbor));
        assert!(neighbor.overlaps(bounds));
        assert!(bounds.inflate(splat(0.1)).overlaps(neighbor));
    }

    #[test]
    fn shape_properties() {
        assert!(Sphere::new(f64::NAN).is_none());
        assert!(Cuboid::new(Vec3::X).is_none());
        let sphere = Sphere::new(2.0).unwrap();
        assert_eq!(sphere.gyration(), splat(1.6));
        assert_eq!(sphere.bounds().size(), splat(4.0));
        assert!((sphere.volume() - 32.0 * PI / 3.0).abs() < 1e-12);
        let cuboid = Cuboid::new(Vec3::new(2.0, 4.0, 6.0)).unwrap();
        assert_eq!(cuboid.volume(), 48.0);
        assert_eq!(cuboid.gyration(), Vec3::new(52.0, 40.0, 20.0) / 12.0);
    }

    #[test]
    fn sphere_witnesses_and_margin() {
        let query =
            |distance, margin| sphere_sphere(Vec3::ZERO, 1.0, Vec3::X * distance, 2.0, margin);
        assert!(query(0.0, 0.0).is_none());
        assert!(query(3.0, 0.0).is_none());
        assert_eq!(query(3.25, 0.5).unwrap().depth, 0.25);
        let contact = query(2.5, 0.0).unwrap();
        assert_eq!(contact.normal, Vec3::X);
        assert_eq!(contact.point_a, Vec3::X);
        assert_eq!(contact.point_b, Vec3::X * 0.5);
        assert_eq!(contact.depth, -0.5);
        assert_eq!(contact.effective_radius, 2.0 / 3.0);
    }

    #[test]
    fn rotated_box_bounds_and_face_contact() {
        let cuboid = Cuboid::new(Vec3::new(2.0, 4.0, 6.0)).unwrap();
        let frame = Frame {
            position: Vec3::X,
            rotation: Quat::from_axis_angle(Vec3::Z, PI / 2.0),
        };
        let bounds = cuboid.bounds().transform(frame);
        assert!((bounds.min - Vec3::new(-1.0, -1.0, -3.0)).norm() < 1e-12);
        assert!((bounds.max - Vec3::new(3.0, 1.0, 3.0)).norm() < 1e-12);
        let sphere = Sphere::new(1.0).unwrap();
        let contact = cuboid
            .contact_sphere(frame, Vec3::X * 3.5, sphere, 0.0)
            .unwrap();
        assert!((contact.normal - Vec3::X).norm() < 1e-12);
        assert!((contact.point_a - Vec3::X * 3.0).norm() < 1e-12);
        assert!((contact.depth + 0.5).abs() < 1e-12);
        assert_eq!(contact.effective_radius, 1.0);
        assert!(cuboid
            .contact_sphere(frame, frame.position, sphere, 0.0)
            .is_none());
    }

    #[test]
    fn box_edge_uses_reduced_curvature_radius() {
        let frame = Frame {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        let cuboid = Cuboid::new(splat(2.0)).unwrap();
        let sphere = Sphere::new(0.5).unwrap();
        let center = Vec3::new(1.25, 1.25, 0.0);
        let contact = cuboid.contact_sphere(frame, center, sphere, 0.0).unwrap();
        assert_eq!(contact.point_a, Vec3::new(1.0, 1.0, 0.0));
        assert!((contact.effective_radius - 1.0 / 12.0).abs() < 1e-12);
        assert!(
            (contact.point_b - contact.point_a - contact.normal * contact.depth).norm() < 1e-12
        );
    }

    #[test]
    fn clipped_face_intersection_has_eight_witnesses() {
        let cube = Cuboid::new(splat(2.)).unwrap();
        let frame = Frame::new(Vec3::Z * 1.75, Quat::from_axis_angle(Vec3::Z, PI / 4.0));
        let contacts = cube.contact_cuboid(Frame::IDENTITY, cube, frame);
        assert_eq!(contacts.len(), 8);
        for c in contacts {
            assert_eq!(c.normal, Vec3::Z);
            assert_eq!(c.depth, -0.25);
            assert_eq!(c.point_a.z, 1.0);
            assert_eq!(c.point_b.z, 0.75);
            assert!((c.point_a.x.abs().max(c.point_a.y.abs()) - 1.0).abs() < 1e-12);
        }
        let touch = Frame::new(Vec3::Z * 2., Quat::IDENTITY);
        assert!(cube.contact_cuboid(Frame::IDENTITY, cube, touch).is_empty());
    }

    #[test]
    fn skew_edges_need_cross_axis_for_separation() {
        let a = Cuboid::new(Vec3::new(6., 0.4, 0.4)).unwrap();
        let b = Cuboid::new(Vec3::new(0.4, 6., 0.4)).unwrap();
        let frame_a = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::X, PI / 4.0));
        let frame_b = |z| Frame::new(Vec3::Z * z, Quat::from_axis_angle(Vec3::Y, PI / 4.0));
        assert!(a.contact_cuboid(frame_a, b, frame_b(0.6)).is_empty());
        let contacts = a.contact_cuboid(frame_a, b, frame_b(0.5));
        assert_eq!(contacts.len(), 1);
        let c = contacts[0];
        assert_eq!(c.normal, Vec3::Z);
        assert!((c.depth - (0.5 - 0.4 * 2.0_f64.sqrt())).abs() < 1e-12);
        assert!((c.point_b - c.point_a - c.normal * c.depth).norm() < 1e-12);
    }

    #[test]
    fn reversing_box_order_swaps_witnesses_on_tilted_face() {
        let floor = Cuboid::new(Vec3::new(10., 10., 1.)).unwrap();
        let cube = Cuboid::new(splat(2.)).unwrap();
        let frame = Frame::new(Vec3::Z * 1.8, Quat::from_axis_angle(Vec3::Y, PI / 4.0));
        let forward = floor.contact_cuboid(Frame::IDENTITY, cube, frame);
        let reverse = cube.contact_cuboid(frame, floor, Frame::IDENTITY);
        assert_eq!(forward.len(), 2);
        assert_eq!(reverse.len(), 2);
        for (a, b) in forward.iter().zip(reverse) {
            assert_eq!(a.normal, -b.normal);
            assert!((a.point_a - b.point_b).norm() < 1e-12);
            assert!((a.point_b - b.point_a).norm() < 1e-12);
        }
    }
}
