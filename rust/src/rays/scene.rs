//! Objects, their motion during an exposure, and nearest-hit queries in f64.
use super::{
    tree::{Slabs, Tree},
    Material, Mesh,
};
use crate::{
    geometry::Aabb,
    lidar::{box_hit, chord, cylinder_hit, radial_normal, Endcaps},
    math::{Frame, Quat, Vec3},
    physics::System,
};
use std::{collections::BTreeMap, f64::consts::TAU, sync::Arc};

// A leaf test of an object costs more than a box test.
const LEAF: usize = 2;

/// Shape of an object in its local frame, with metres as the unit.
#[derive(Clone, Debug)]
pub enum Geometry {
    Sphere {
        radius: f64,
    },
    Box {
        half: Vec3,
    },
    /// Closed by two disks. The axis is local Z.
    Cylinder {
        radius: f64,
        half_height: f64,
    },
    /// Closed by two hemispheres. The half height excludes them.
    Capsule {
        radius: f64,
        half_height: f64,
    },
    /// The scale applies to the local coordinates of the mesh.
    Mesh {
        mesh: Arc<Mesh>,
        scale: Vec3,
    },
}

/// One surface with its world poses at the two motion keys. OptiX blends the
/// two transforms linearly, and so do the rays here.
#[derive(Clone, Debug)]
pub struct Object {
    pub geometry: Geometry,
    pub start: Frame,
    pub end: Frame,
    /// The value that sensors report, and the key for [Shot::ignore].
    pub body: Option<usize>,
    /// Index of the first material.
    pub material: usize,
    /// Number of materials from the first one that a camera blends.
    pub blended: usize,
    /// World velocity in m/s of the point `center`, and spin in rad/s.
    pub velocity: Vec3,
    pub spin: Vec3,
    /// The center of mass in the local frame.
    pub center: Vec3,
}

impl Object {
    /// A static object of body zero with the first material.
    pub fn new(geometry: Geometry, pose: Frame) -> Self {
        Self {
            geometry,
            start: pose,
            end: pose,
            body: Some(0),
            material: 0,
            blended: 1,
            velocity: Vec3::ZERO,
            spin: Vec3::ZERO,
            center: Vec3::ZERO,
        }
    }
}

/// World poses and times of a sensor at the first and the last ray.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shot {
    pub start: Frame,
    pub end: Frame,
    pub time: [f64; 2],
    /// Rays pass through all objects of this body.
    pub ignore: Option<usize>,
}

impl Shot {
    /// An exposure without motion.
    pub fn still(pose: Frame, time: f64, ignore: Option<usize>) -> Self {
        Self {
            start: pose,
            end: pose,
            time: [time; 2],
            ignore,
        }
    }

    pub(crate) fn valid(&self) -> bool {
        [self.start, self.end]
            .iter()
            .all(|p| p.position.is_finite() && valid_rotation(p.rotation))
            && self.time.iter().all(|t| t.is_finite())
            && self.time[0] <= self.time[1]
    }

    /// Origin and rotation at a fraction of the exposure. The rotation blend
    /// is the `nlerp` of `device_utils.cuh` and does not flip a sign. Returns
    /// `None` when the two rotations cancel.
    pub(crate) fn pose(&self, u: f64) -> Option<(Vec3, Quat)> {
        let (a, b) = (self.start, self.end);
        let origin = a.position + (b.position - a.position) * u;
        Some((origin, blend(a.rotation, b.rotation, u)?))
    }
}

pub(crate) fn valid_rotation(rotation: Quat) -> bool {
    (f64::MIN_POSITIVE..=f64::MAX).contains(&rotation.norm())
}

pub(crate) fn blend(a: Quat, b: Quat, u: f64) -> Option<Quat> {
    let v = a.vector() + (b.vector() - a.vector()) * u;
    let q = Quat::new(a.w + (b.w - a.w) * u, v.x, v.y, v.z);
    (q.norm() > 1e-12).then(|| q.normalized())
}

/// The rows of the inverse of a blended rotation matrix. OptiX inverts the
/// blend of the two matrix keys. The blended basis need not be orthogonal.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Inverse([Vec3; 3]);

impl Inverse {
    pub(crate) fn at(a: Quat, b: Quat, u: f64) -> Option<Self> {
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| {
            let start = a.rotate(v);
            start + (b.rotate(v) - start) * u
        });
        let det = x.dot(y.cross(z));
        if !det.is_finite() || det <= 1e-14 {
            return None;
        }
        Some(Self([y.cross(z) / det, z.cross(x) / det, x.cross(y) / det]))
    }

    pub(crate) fn apply(self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.0;
        Vec3::new(x.dot(v), y.dot(v), z.dot(v))
    }

    /// Transform a normal to the world.
    pub(crate) fn normal(self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.0;
        (v.x * x + v.y * y + v.z * z).normalized()
    }
}

/// A world ray with a unit direction and exclusive limits.
#[derive(Clone, Copy, Debug)]
pub struct Ray {
    pub origin: Vec3,
    pub direction: Vec3,
    /// Time in seconds. Objects stay at their first and last pose outside the
    /// motion keys.
    pub time: f64,
    pub near: f64,
    pub far: f64,
    pub ignore: Option<usize>,
}

/// The nearest object on a ray.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub range: f64,
    /// Index in [Scene::objects].
    pub object: usize,
    /// Face of a mesh, otherwise zero.
    pub face: usize,
    /// Weights of the three vertices of the face.
    pub weights: [f64; 3],
}

/// Shading data at a hit, following the attributes of the intersection
/// programs and `GetTriangleData`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surface {
    /// World-space outward unit normal. A mesh keeps its winding.
    pub normal: Vec3,
    /// Geometric normal in the local frame divided by the object size. It
    /// serves normal maps.
    pub(crate) local: Vec3,
    /// The direction in which the first texture coordinate grows, in the
    /// coordinates of the unit shape and not normalized. Zero for a mesh face
    /// without area in texture space.
    pub tangent: Vec3,
    pub uv: [f64; 2],
    /// Index in [Scene::materials].
    pub material: usize,
}

/// Every surface that the sensors of one exposure can see.
#[derive(Clone, Debug)]
pub struct Scene {
    objects: Vec<Object>,
    materials: Vec<Material>,
    keys: [f64; 2],
    // The inverse rotation of each object without motion.
    fixed: Vec<Option<Inverse>>,
    pub(crate) tree: Tree,
}

/// Length of the interval between two object keys. RebuildRootStructure
/// extends a very short one by 10 ms. The branch compares the two float times:
/// 0.26 - 0.25 rounds above 10 ms in f64 but below it in the C++ program.
pub(crate) fn key_interval(start: f64, end: f64) -> f64 {
    let dt = end - start;
    let (first, last) = (start as f32, end as f32);
    let short = if first < last && last.is_finite() {
        f64::from(last) <= f64::from(first) + 0.01
    } else {
        dt <= 0.01
    };
    if short {
        dt + 0.01
    } else {
        dt
    }
}

impl Geometry {
    fn valid(&self) -> bool {
        let positive = |v: f64| v > 0. && v.is_finite();
        match self {
            Self::Sphere { radius } => positive(*radius),
            Self::Box { half } => half.is_finite() && half.x.min(half.y).min(half.z) > 0.,
            Self::Cylinder {
                radius,
                half_height,
            } => positive(*radius) && positive(*half_height),
            Self::Capsule {
                radius,
                half_height,
            } => positive(*radius) && *half_height >= 0. && half_height.is_finite(),
            Self::Mesh { scale, .. } => {
                scale.is_finite() && scale.x != 0. && scale.y != 0. && scale.z != 0.
            }
        }
    }

    /// Bounds in the local frame.
    fn bounds(&self) -> Aabb {
        let half = match self {
            Self::Sphere { radius } => Vec3::new(*radius, *radius, *radius),
            Self::Box { half } => *half,
            Self::Cylinder {
                radius,
                half_height,
            } => Vec3::new(*radius, *radius, *half_height),
            Self::Capsule {
                radius,
                half_height,
            } => Vec3::new(*radius, *radius, half_height + radius),
            Self::Mesh { mesh, scale } => {
                let b = mesh.tree.nodes[0].bounds;
                let mut bounds = Aabb::default();
                bounds.include(product(b.min, *scale));
                bounds.include(product(b.max, *scale));
                return bounds;
            }
        };
        Aabb {
            min: -half,
            max: half,
        }
    }

    /// The scale of the unit shapes in `box.cu`, `sphere.cu` and `cylinder.cu`.
    fn size(&self) -> Vec3 {
        match self {
            Self::Sphere { radius } => Vec3::new(*radius, *radius, *radius),
            Self::Box { half } => 2. * *half,
            Self::Cylinder {
                radius,
                half_height,
            } => Vec3::new(*radius, *radius, 2. * half_height),
            // A capsule has no C++ program, and its axis can have no length.
            Self::Capsule {
                radius,
                half_height,
            } => Vec3::new(*radius, *radius, 2. * half_height.max(0.5 * radius)),
            Self::Mesh { scale, .. } => *scale,
        }
    }

    // Range, face and weights of the nearest hit, and the normal of a
    // primitive. `d` has unit length.
    fn trace<const SURFACE: bool>(
        &self,
        origin: Vec3,
        d: Vec3,
        near: f64,
        far: f64,
    ) -> Option<(f64, usize, [f64; 3], Vec3)> {
        let plain = |range: f64, normal: Vec3| Some((range, 0, [0.; 3], normal));
        match self {
            Self::Sphere { radius } => {
                let (along, half) = chord(-origin, *radius, d)?;
                let offset = if along - half > near { -half } else { half };
                let range = along + offset;
                if !(range > near && range < far) {
                    return None;
                }
                let normal = if SURFACE {
                    radial_normal(d, -origin, offset)
                } else {
                    Vec3::ZERO
                };
                plain(range, normal)
            }
            Self::Box { half } => {
                let (range, component, axis) = box_hit(origin, d, *half, near)?;
                if !(range > near && range < far) {
                    return None;
                }
                let axis = [Vec3::X, Vec3::Y, Vec3::Z][axis];
                plain(range, component.signum() * axis)
            }
            Self::Cylinder {
                radius,
                half_height,
            }
            | Self::Capsule {
                radius,
                half_height,
            } => {
                let ends = match self {
                    Self::Cylinder { .. } => Endcaps::Disks,
                    _ => Endcaps::Hemispheres,
                };
                let hit =
                    cylinder_hit::<SURFACE>(origin, d, *half_height, *radius, ends, near, far);
                hit.and_then(|(range, _, normal)| plain(range, normal))
            }
            Self::Mesh { mesh, scale } => {
                let d = quotient(d, *scale);
                let length = d.norm();
                if !length.is_normal() {
                    return None;
                }
                let origin = quotient(origin, *scale);
                let hit = mesh.nearest(origin, d / length, near * length, far * length)?;
                Some((hit.range / length, hit.face, hit.weights, hit.normal))
            }
        }
    }
}

fn product(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x * b.x, a.y * b.y, a.z * b.z)
}

fn quotient(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x / b.x, a.y / b.y, a.z / b.z)
}

impl Scene {
    /// `keys` holds the times of the start and end poses. A scene without
    /// materials gets one default material. Returns `None` for an invalid
    /// shape, pose, time or material index.
    pub fn new(objects: Vec<Object>, materials: Vec<Material>, keys: [f64; 2]) -> Option<Self> {
        let materials = if materials.is_empty() {
            vec![Material::default()]
        } else {
            materials
        };
        if !keys.iter().all(|t| t.is_finite()) || keys[0] > keys[1] {
            return None;
        }
        if !materials.iter().all(Material::valid) {
            return None;
        }
        for o in &objects {
            let last = match &o.geometry {
                Geometry::Mesh { mesh, .. } => (0..mesh.faces().len())
                    .map(|face| mesh.material(face))
                    .max()
                    .unwrap_or(0),
                _ => 0,
            };
            if !o.geometry.valid() || o.material.checked_add(last)? >= materials.len() {
                return None;
            }
        }
        let mut scene = Self {
            tree: Tree::new(&[], LEAF)?,
            fixed: Vec::new(),
            objects,
            materials,
            keys,
        };
        scene.place(true)?;
        Some(scene)
    }

    /// One object for each body with a collision shape, in the order of the
    /// bodies. Every body has the material with its own index if there are
    /// that many materials, otherwise the first one. None for a body with
    /// several shapes ([crate::physics::Body::set_collision_model]).
    pub fn from_system(system: &System, materials: Vec<Material>) -> Option<Self> {
        let bodies = system.bodies();
        let own = materials.len() == bodies.len();
        let mut meshes = BTreeMap::new();
        let mut objects = Vec::new();
        objects.try_reserve(bodies.len()).ok()?;
        for (id, body) in bodies.iter().enumerate() {
            if body.is_removed() {
                continue;
            }
            if body.shapes.is_some() {
                return None;
            }
            let geometry = match (body.cuboid, body.capsule, body.cylinder, &body.mesh) {
                (None, None, None, None) if body.radius == 0. => continue,
                (None, None, None, None) => Geometry::Sphere {
                    radius: body.radius,
                },
                (Some(b), None, None, None) => Geometry::Box {
                    half: b.lengths() * 0.5,
                },
                (None, Some(c), None, None) if c.height() == 0. => {
                    Geometry::Sphere { radius: c.radius() }
                }
                (None, Some(c), None, None) => Geometry::Capsule {
                    radius: c.radius(),
                    half_height: c.height() * 0.5,
                },
                (None, None, Some(c), None) => Geometry::Cylinder {
                    radius: c.radius(),
                    half_height: c.height() * 0.5,
                },
                (None, None, None, Some(surface)) => {
                    // Clones of a CollisionMesh share their vertices.
                    let key = surface.vertices().as_ptr();
                    let mesh = match meshes.get(&key) {
                        Some(mesh) => Arc::clone(mesh),
                        None => {
                            let mesh = Arc::new(Mesh::new(surface)?);
                            meshes.insert(key, Arc::clone(&mesh));
                            mesh
                        }
                    };
                    Geometry::Mesh {
                        mesh,
                        scale: Vec3::new(1., 1., 1.),
                    }
                }
                _ => return None,
            };
            let pose = collision_pose(body)?;
            objects.push(Object {
                geometry,
                start: pose,
                end: pose,
                body: Some(id),
                material: if own { id } else { 0 },
                blended: 1,
                velocity: body.velocity,
                spin: body.angular_velocity,
                center: pose.inverse_transform_point(body.position),
            });
        }
        Self::new(objects, materials, [system.time(); 2])
    }

    /// Follow the bodies of the system that made this scene. The last poses
    /// become the first motion key. Their number and shapes must be the same.
    /// Returns `None` and keeps the scene when a pose is invalid.
    pub fn advance(&mut self, system: &System) -> Option<()> {
        let mut next = self.objects.clone();
        for o in &mut next {
            let body = system.body(o.body?)?;
            o.start = o.end;
            o.end = collision_pose(body)?;
            o.velocity = body.velocity;
            o.spin = body.angular_velocity;
            o.center = o.end.inverse_transform_point(body.position);
        }
        self.set_objects(next, [self.keys[1], system.time()])
    }

    /// Use the last poses for both motion keys, for an exposure without blur.
    pub fn freeze(&mut self) {
        for o in &mut self.objects {
            o.start = o.end;
        }
        self.keys[0] = self.keys[1];
        // The end poses were valid before.
        let _ = self.place(false);
    }

    /// Replace the poses and motion of all objects. The hierarchy keeps its
    /// topology, so the shapes and their number must not change.
    pub fn set_objects(&mut self, objects: Vec<Object>, keys: [f64; 2]) -> Option<()> {
        if objects.len() != self.objects.len()
            || !keys.iter().all(|t| t.is_finite())
            || keys[0] > keys[1]
        {
            return None;
        }
        let old = std::mem::replace(&mut self.objects, objects);
        let old_keys = std::mem::replace(&mut self.keys, keys);
        if self.place(false).is_none() {
            self.objects = old;
            self.keys = old_keys;
            self.place(false)?;
            return None;
        }
        Some(())
    }

    /// Move the vertices of the mesh of an object, and of all objects that
    /// share it: `UpdateDeformableMeshes` of ChOptixPipeline and
    /// ChOptixGeometry, see [Mesh::deformed]. Returns the number of changed
    /// objects, or `None` with the scene kept for another geometry or invalid
    /// values. A [super::device::Setup] of the scene must be made again.
    pub fn deform(
        &mut self,
        object: usize,
        vertices: Vec<Vec3>,
        normals: Vec<Vec3>,
    ) -> Option<usize> {
        let Geometry::Mesh { mesh: old, .. } = &self.objects.get(object)?.geometry else {
            return None;
        };
        let (old, new) = (Arc::clone(old), Arc::new(old.deformed(vertices, normals)?));
        let mut next = self.objects.clone();
        let mut count = 0;
        for o in &mut next {
            if let Geometry::Mesh { mesh, .. } = &mut o.geometry {
                if Arc::ptr_eq(mesh, &old) {
                    *mesh = Arc::clone(&new);
                    count += 1;
                }
            }
        }
        self.set_objects(next, self.keys)?;
        Some(count)
    }

    // Update the inverse rotations and the hierarchy.
    fn place(&mut self, rebuild: bool) -> Option<()> {
        let mut boxes = Vec::new();
        boxes.try_reserve_exact(self.objects.len()).ok()?;
        let mut fixed = Vec::new();
        fixed.try_reserve_exact(self.objects.len()).ok()?;
        for o in &self.objects {
            let values = [
                o.velocity,
                o.spin,
                o.center,
                o.start.position,
                o.end.position,
            ];
            if !values.iter().all(|v| v.is_finite())
                || !valid_rotation(o.start.rotation)
                || !valid_rotation(o.end.rotation)
            {
                return None;
            }
            // A corner moves on a straight line, so the boxes of the two keys
            // enclose the whole motion.
            let mut bounds = Aabb::default();
            let local = o.geometry.bounds();
            for pose in [o.start, o.end] {
                bounds = bounds.union(rotated(local, pose));
            }
            boxes.push(bounds);
            let still = o.start.rotation == o.end.rotation;
            fixed.push(if still {
                Some(Inverse::at(o.start.rotation, o.start.rotation, 0.)?)
            } else {
                None
            });
        }
        if rebuild {
            self.tree = Tree::new(&boxes, LEAF)?;
        } else {
            self.tree.refit(&boxes);
        }
        self.fixed = fixed;
        Some(())
    }

    pub fn objects(&self) -> &[Object] {
        &self.objects
    }

    /// The times of the two motion keys, in seconds.
    pub fn keys(&self) -> [f64; 2] {
        self.keys
    }

    pub fn materials(&self) -> &[Material] {
        &self.materials
    }

    /// Position of a world time between the object keys, not limited to them.
    pub(crate) fn moment(&self, time: f64) -> f64 {
        (time - self.keys[0]) / key_interval(self.keys[0], self.keys[1])
    }

    /// Fraction between the object keys at a world time, from 0 to 1.
    pub(crate) fn fraction(&self, time: f64) -> f64 {
        self.moment(time).clamp(0., 1.)
    }

    // The ray in the local frame of an object, and the length of the local
    // direction before normalization.
    fn local(&self, id: usize, ray: &Ray, u: f64) -> Option<(Inverse, Vec3, Vec3, f64)> {
        let o = &self.objects[id];
        let inverse = match self.fixed[id] {
            Some(inverse) => inverse,
            None => Inverse::at(o.start.rotation, o.end.rotation, u)?,
        };
        let center = o.start.position + (o.end.position - o.start.position) * u;
        let d = inverse.apply(ray.direction);
        let scale = d.norm();
        scale.is_normal().then(|| {
            (
                inverse,
                inverse.apply(ray.origin - center),
                d / scale,
                scale,
            )
        })
    }

    fn test(&self, id: usize, ray: &Ray, u: f64, far: f64) -> Option<Hit> {
        if ray.ignore.is_some() && self.objects[id].body == ray.ignore {
            return None;
        }
        let (_, origin, d, scale) = self.local(id, ray, u)?;
        let (range, face, weights, _) =
            (self.objects[id].geometry).trace::<false>(origin, d, ray.near * scale, far * scale)?;
        let range = range / scale;
        (range > ray.near && range < far).then_some(Hit {
            range,
            object: id,
            face,
            weights,
        })
    }

    /// The nearest hit. An exact tie keeps the object that the traversal
    /// reaches first.
    pub fn nearest(&self, ray: &Ray) -> Option<Hit> {
        self.search(ray, |_| false)
    }

    /// Whether any object lies on the ray.
    pub fn occluded(&self, ray: &Ray) -> bool {
        self.search(ray, |_| true).is_some()
    }

    fn search(&self, ray: &Ray, stop: impl Fn(&Hit) -> bool) -> Option<Hit> {
        let u = self.fraction(ray.time);
        let mut best = None;
        let mut far = ray.far;
        self.tree.visit(
            &Slabs::new(ray.origin, ray.direction, ray.near),
            &mut far,
            &mut |id, far| {
                let Some(hit) = self.test(id, ray, u, *far) else {
                    return false;
                };
                *far = hit.range;
                best = Some(hit);
                stop(&hit)
            },
        );
        best
    }

    /// World velocity of an object at a point of a ray.
    pub fn velocity(&self, ray: &Ray, object: usize, range: f64) -> Vec3 {
        let o = &self.objects[object];
        let (a, b) = self.centers(object);
        let center = a + (b - a) * self.fraction(ray.time);
        // Subtract large coordinates before the small range is added.
        o.velocity + (o.spin).cross(ray.origin - center + ray.direction * range)
    }

    /// World positions of the center of mass at the two motion keys.
    pub(crate) fn centers(&self, object: usize) -> (Vec3, Vec3) {
        let o = &self.objects[object];
        (
            o.start.transform_point(o.center),
            o.end.transform_point(o.center),
        )
    }

    /// Shading data of a hit from [Scene::nearest] with the same ray. Returns
    /// `None` when the normal vanishes.
    pub fn surface(&self, ray: &Ray, hit: &Hit) -> Option<Surface> {
        let o = self.objects.get(hit.object)?;
        let (inverse, origin, d, scale) = self.local(hit.object, ray, self.fraction(ray.time))?;
        let size = o.geometry.size();
        let mut surface = Surface {
            normal: Vec3::ZERO,
            local: Vec3::ZERO,
            tangent: Vec3::ZERO,
            uv: [0.; 2],
            material: o.material,
        };
        if let Geometry::Mesh { mesh, .. } = &o.geometry {
            let [a, b, c] = mesh.corners(hit.face);
            let [u, v, w] = hit.weights;
            let flat = (b - a).cross(c - a);
            let mut normal = flat;
            if let Some([p, q, r]) = mesh.normals(hit.face) {
                normal = p * u + q * v + r * w;
                if normal.norm() < 1e-6 {
                    normal = flat;
                }
            }
            surface.local = normal.normalized();
            surface.material += mesh.material(hit.face);
            if let Some([p, q, r]) = mesh.uvs(hit.face) {
                surface.uv = [0, 1].map(|i| p[i] * u + q[i] * v + r[i] * w);
                let (e, f) = (b - a, c - a);
                let (s, t) = ([q[0] - p[0], q[1] - p[1]], [r[0] - p[0], r[1] - p[1]]);
                // No tangent for a face without area in texture space.
                let det = s[0] * t[1] - t[0] * s[1];
                if det.abs() >= 1e-12 {
                    surface.tangent = ((t[1] * e - s[1] * f) / det).normalized();
                }
            }
        } else {
            let far = f64::INFINITY;
            // Start just before the hit, to keep the root that the search found.
            let near = ray.near * scale;
            let (range, _, _, normal) = o.geometry.trace::<true>(origin, d, near, far)?;
            let p = quotient(origin + d * range, size);
            surface.local = normal;
            (surface.uv, surface.tangent) = match &o.geometry {
                Geometry::Box { .. } if normal.x != 0. => {
                    ([p.y + 0.5, (p.z + 0.5) * normal.x], Vec3::Y)
                }
                Geometry::Box { .. } if normal.y != 0. => {
                    ([p.x + 0.5, -(p.z + 0.5) * normal.y], Vec3::X)
                }
                Geometry::Box { .. } => ([p.x + 0.5, (p.y + 0.5) * normal.z], Vec3::X),
                Geometry::Sphere { .. } => (
                    [p.x.atan2(p.y) / TAU + 0.5, p.z * 0.5 + 0.5],
                    Vec3::new(p.y, -p.x, 0.),
                ),
                Geometry::Cylinder { .. } if normal.z != 0. => {
                    let s = -normal.z;
                    ([s * p.x * 0.5 + 0.5, s * p.y * 0.5 + 0.5], s * Vec3::X)
                }
                _ => (
                    [p.y.atan2(p.x) / TAU, p.z * 0.5 + 0.5],
                    Vec3::new(-p.y, p.x, 0.),
                ),
            };
        }
        let material = &self.materials[surface.material];
        let mut scaled = matches!(o.geometry, Geometry::Mesh { .. });
        if let Some(map) = &material.textures.normal {
            let side = surface.local.cross(surface.tangent);
            if side.norm() > 1e-9 {
                let d = 2. * map.color(material.scaled(surface.uv)) - Vec3::splat(1.);
                let normal = d.x * surface.tangent + d.y * side.normalized() + d.z * surface.local;
                surface.local = normal.normalized();
                scaled = true;
            }
        }
        // The transpose of the inverse transform includes the size.
        surface.normal = inverse.normal(if scaled {
            quotient(surface.local, size)
        } else {
            surface.local
        });
        (surface.normal.norm() > 0.5).then_some(surface)
    }
}

fn collision_pose(body: &crate::physics::Body) -> Option<Frame> {
    if body.reference_to_com != Frame::IDENTITY {
        body.validate().ok()?;
    }
    let pose = body.collision_frame();
    (pose.position.is_finite() && valid_rotation(pose.rotation)).then_some(pose)
}

// World bounds of a rotated box, from the magnitudes of the rotation matrix.
fn rotated(local: Aabb, pose: Frame) -> Aabb {
    let half = local.size() * 0.5;
    let center = pose.transform_point(local.center());
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| pose.rotation.rotate(v));
    let extent =
        |i: fn(Vec3) -> f64| i(x).abs() * half.x + i(y).abs() * half.y + i(z).abs() * half.z;
    let extent = Vec3::new(extent(|v| v.x), extent(|v| v.y), extent(|v| v.z));
    // The margin covers the rounding of the corners and of the local rays.
    let reach = extent.x + extent.y + extent.z + center.norm();
    let margin = 16. * f64::EPSILON * reach;
    let bounds = Aabb {
        min: center - extent,
        max: center + extent,
    };
    bounds.inflate(Vec3::new(margin, margin, margin))
}
