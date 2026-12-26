//! Several contact shapes in one collision object: `ChCollisionModelBullet::Populate` and `InjectShape` for the shapes,
//! `cbtCompoundCollisionAlgorithm` and `cbtCompoundCompoundCollisionAlgorithm` for the pairs of their children.
use super::mesh_pair::{
    self, face_pair, pair_slots, query_bounds, slots_for_bounds, Faces, Leaves, PairSlot,
    WorldFaces,
};
use super::scalar_query::convex_witnesses;
use super::{Aabb, CollisionMesh};
use crate::collision::{shape::ShapeGeometry, CollisionModel, CollisionShape};
use crate::geometry::primitive_ray::{core_ray, PrimitiveHit};
use crate::geometry::ray::Segment;
use crate::geometry::scalar::{Core, Transform, V};
use crate::geometry::{
    CachedContact, ChildHistory, Contact, ContactManifold, ManifoldPoint, Primitive,
};
use crate::math::Frame;
use crate::surface::HullPoints;
use std::sync::atomic::{AtomicU64, Ordering};

/// The most children of one list; a mesh counts once for each face.
const MAX_CHILDREN: usize = 1 << 20;

#[derive(Clone, Debug)]
enum ChildShape {
    Primitive(Primitive),
    /// The points of the `cbtConvexHullShape`, moved inward by the safe margin.
    Hull(Vec<V>),
    /// A face of [ShapeList::meshes], whose vertices are in the axes of the list.
    Face(usize, usize),
}

#[derive(Clone, Debug)]
struct Child {
    shape: ChildShape,
    /// Pose in the list; a face has none.
    frame: Option<Frame>,
    /// Margin of the shape in m, without the envelope.
    margin: f32,
}

/// The shapes of a `ChCollisionModel` as `ChCollisionModelBullet` keeps them.
#[derive(Clone, Debug)]
pub(crate) struct ShapeList {
    model: CollisionModel,
    children: Vec<Child>,
    meshes: Vec<CollisionMesh>,
    /// Whether a `cbtCompoundShape` holds the shapes; a single centered shape is the collision object itself.
    compound: bool,
    /// Margin of the collision object without the envelope, which gives the contact breaking distance.
    margin: f32,
    /// `ChCollisionModel::GetSafeMargin` after `Populate`: the last shape that sets it wins.
    report: f32,
    /// Tells apart the lists that contact histories belong to.
    id: u64,
}

fn narrowed(margin: f32, limit: f64) -> f32 {
    f64::from(margin).min(limit) as f32
}

impl ShapeList {
    /// None for a model without shapes, a shape that the narrow phase does not have, a shape that its margin fills
    /// and shapes with different materials.
    pub(crate) fn new(model: &CollisionModel) -> Option<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        let instances = model.shape_instances();
        let first = instances.first()?;
        if instances
            .iter()
            .any(|i| i.shape.material() != first.shape.material())
        {
            return None;
        }
        // Populate reads the margin once, but InjectConvexHull reads what the shapes before it have left.
        let initial = model.safe_margin();
        let mut list = Self {
            model: model.clone(),
            children: Vec::new(),
            meshes: Vec::new(),
            compound: false,
            margin: 0.,
            report: initial,
            id: 0,
        };
        for instance in instances {
            let frame = instance.frame;
            if !frame.position.is_finite() || (frame.rotation.norm() - 1.).abs() > 1e-9 {
                return None;
            }
            let centered = frame == Frame::IDENTITY;
            let (shape, margin) = match list.child(&instance.shape, initial, frame)? {
                Some(child) => child,
                None => continue,
            };
            list.inject(shape, Some(frame), margin, centered);
        }
        list.id = NEXT.fetch_add(1, Ordering::Relaxed);
        Some(list)
    }

    // InjectShape: the second shape or a shape with a frame creates the compound.
    fn inject(&mut self, shape: ChildShape, frame: Option<Frame>, margin: f32, centered: bool) {
        if self.children.is_empty() {
            self.compound = !centered;
            self.margin = if centered { margin } else { self.report };
        } else if !self.compound {
            self.compound = true;
            self.margin = self.report;
        }
        self.children.push(Child {
            shape,
            frame,
            margin,
        });
    }

    // One shape with its margin; None inside after a mesh, whose faces are injected here.
    #[allow(clippy::option_option)]
    fn child(
        &mut self,
        shape: &CollisionShape,
        initial: f32,
        frame: Frame,
    ) -> Option<Option<(ChildShape, f32)>> {
        let primitive = |shape: Primitive, margin: f32| {
            shape.scalar_core(0., margin)?;
            Some(Some((ChildShape::Primitive(shape), margin)))
        };
        match shape.geometry() {
            ShapeGeometry::Sphere(Some(s)) => {
                self.report = s.radius() as f32;
                primitive(Primitive::Sphere(*s), self.report)
            }
            ShapeGeometry::Box(Some(b)) => {
                let l = b.lengths();
                self.report = narrowed(initial, 0.1 * l.x.min(l.y).min(l.z));
                primitive(Primitive::Cuboid(*b), initial)
            }
            ShapeGeometry::Cylinder(Some(c)) => {
                self.report = narrowed(initial, 0.2 * c.radius().min(c.height() / 2.));
                primitive(Primitive::Cylinder(*c), initial)
            }
            ShapeGeometry::Capsule(Some(c)) => {
                self.report = narrowed(initial, 0.2 * c.radius().min(c.height() / 2.));
                primitive(Primitive::Capsule(*c), c.radius() as f32)
            }
            ShapeGeometry::ConvexHull(points) => {
                let cloud = HullPoints::new(points.clone())?;
                let size = cloud.bounds().size();
                let safe = self.report;
                self.report = narrowed(safe, 0.2 * size.x.min(size.y).min(size.z));
                let mesh = cloud.bullet_mesh()?.offset(-f64::from(safe))?;
                let points: Vec<V> = mesh.vertices().iter().map(|&p| V::narrow(p)).collect();
                (points.len() <= MAX_CHILDREN && points.iter().all(|p| p.sq().is_finite()))
                    .then_some(Some((ChildShape::Hull(points), safe)))
            }
            ShapeGeometry::TriangleMesh {
                mesh: Some(mesh),
                radius,
                ..
            } => {
                let vertices = mesh
                    .vertices()
                    .iter()
                    .map(|&v| frame.transform_point(v))
                    .collect();
                let mesh = crate::surface::TriangleMesh::new(vertices, mesh.faces().to_vec());
                let mesh = CollisionMesh::new(mesh.ok()?)?;
                let count = mesh.faces().len();
                if count == 0 || count + self.children.len() > MAX_CHILDREN {
                    return None;
                }
                self.report = *radius as f32;
                let k = self.meshes.len();
                self.meshes.push(mesh);
                for face in 0..count {
                    self.inject(ChildShape::Face(k, face), None, *radius as f32, true);
                }
                Some(None)
            }
            _ => None,
        }
    }

    /// The model that the list comes from.
    pub(crate) fn model(&self) -> &CollisionModel {
        &self.model
    }

    /// Children of the collision object.
    pub(crate) fn len(&self) -> usize {
        self.children.len()
    }

    /// Whether the collision object is a compound.
    pub(crate) fn is_compound(&self) -> bool {
        self.compound
    }

    /// Identity of the list in [ChildHistory].
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    /// The collision object in the pose `frame`.
    pub(crate) fn collider(&self, frame: Frame, envelope: f64) -> Option<Collider<'_>> {
        let envelope = envelope as f32;
        let leaves = self
            .children
            .iter()
            .map(|child| {
                let (core, margin) = match &child.shape {
                    ChildShape::Primitive(p) => p.scalar_core(envelope, child.margin)?,
                    ChildShape::Hull(points) => (Core::Hull(points), envelope + child.margin),
                    &ChildShape::Face(mesh, face) => {
                        return Leaf::face(&self.meshes[mesh], mesh, face, envelope, child.margin)
                    }
                };
                Some(Leaf {
                    core,
                    margin,
                    frame: child.frame.filter(|_| self.compound),
                    face: None,
                    offsets: [envelope, child.margin],
                })
            })
            .collect::<Option<_>>()?;
        Some(Collider {
            frame,
            leaves,
            meshes: self.meshes.iter().collect(),
            compound: self.compound,
            envelope,
            margin: envelope + self.margin,
            report: self.report.into(),
        })
    }

    /// The closest hit of a ray on the shapes, as `cbtCollisionWorld::rayTestSingleInternal` casts it against each child.
    /// None inside for a miss. An error for a pose that is not finite in single precision.
    pub(crate) fn ray(
        &self,
        ray: &Segment,
        frame: Frame,
        envelope: f64,
    ) -> Option<Option<PrimitiveHit>> {
        let collider = self.collider(frame, envelope)?;
        let object = Transform::new(frame)?;
        let mut closest: Option<PrimitiveHit> = None;
        let mut keep = |hit: Option<PrimitiveHit>| {
            if let Some(hit) = hit {
                if closest.is_none_or(|old| hit.fraction < old.fraction) {
                    closest = Some(hit);
                }
            }
        };
        for leaf in collider.leaves.iter().filter(|l| l.face.is_none()) {
            let env = f64::from(collider.envelope);
            keep(core_ray(ray.ends(), leaf.pose(&object)?, leaf.core, leaf.margin, env).ok()?);
        }
        for (k, mesh) in self.meshes.iter().enumerate() {
            let sweep = collider
                .leaves
                .iter()
                .find_map(|l| l.face.filter(|f| f.0 == k).map(|_| f64::from(l.offsets[1])))?;
            keep(ray.cast(mesh, frame, sweep, envelope).ok()?);
        }
        Some(closest)
    }

    /// `cbtCompoundShape::getAabb`, or the box of the single shape.
    pub(crate) fn bounds(&self, frame: Frame, envelope: f64) -> Option<Aabb> {
        self.collider(frame, envelope)?.bounds()
    }
}

struct Leaf<'a> {
    core: Core<'a>,
    /// Margin with the envelope.
    margin: f32,
    /// Pose in the compound; none for a face and for a shape that is the collision object.
    frame: Option<Frame>,
    face: Option<(usize, usize)>,
    /// Envelope and the rest of the margin.
    offsets: [f32; 2],
}

impl Leaf<'_> {
    fn face(
        mesh: &CollisionMesh,
        index: usize,
        face: usize,
        envelope: f32,
        sweep: f32,
    ) -> Option<Self> {
        let corners = mesh.faces()[face].map(|i| V::narrow(mesh.vertices()[i]));
        let [x, y, z] = corners;
        let area = (y - x).cross(z - x).sq();
        (area > 0. && area.is_finite()).then_some(Self {
            core: Core::Triangle(corners),
            margin: sweep + envelope,
            frame: None,
            face: Some((index, face)),
            offsets: [envelope, sweep],
        })
    }

    fn pose(&self, object: &Transform) -> Option<Transform> {
        let pose = match self.frame {
            Some(frame) => object.compound_child(frame)?,
            None => *object,
        };
        pose.origin.widened().is_finite().then_some(pose)
    }
}

/// A collision object with its shapes in Bullet's scalar precision, for one query.
pub(crate) struct Collider<'a> {
    frame: Frame,
    leaves: Vec<Leaf<'a>>,
    meshes: Vec<&'a CollisionMesh>,
    compound: bool,
    envelope: f32,
    /// Margin of the collision object with the envelope.
    margin: f32,
    report: f64,
}

impl Leaves for Collider<'_> {
    fn count(&self) -> usize {
        self.leaves.len()
    }

    fn leaf(&self, id: usize, object: &Transform) -> Option<Aabb> {
        let leaf = &self.leaves[id];
        if let Some((mesh, face)) = leaf.face {
            return Faces(self.meshes[mesh], leaf.offsets).leaf(face, object);
        }
        let bounds = leaf.core.bounds(&leaf.pose(object)?, leaf.margin)?.aabb();
        (bounds.min.is_finite() && bounds.max.is_finite()).then_some(bounds)
    }
}

impl<'a> Collider<'a> {
    /// A body with one primitive in the pose `frame`, or as the only child `child` of a compound there.
    pub(crate) fn primitive(
        shape: Primitive,
        frame: Frame,
        child: Option<Frame>,
        envelope: f64,
        rounding: f64,
    ) -> Option<Self> {
        let (envelope, rounding) = (envelope as f32, rounding as f32);
        let (core, margin) = shape.scalar_core(envelope, rounding)?;
        Some(Self {
            frame,
            leaves: vec![Leaf {
                core,
                margin,
                frame: child,
                face: None,
                offsets: [envelope, rounding],
            }],
            meshes: Vec::new(),
            compound: child.is_some(),
            envelope,
            margin,
            report: shape.report_margin(rounding),
        })
    }

    /// A body with a triangle surface: a compound of its faces, or the single face.
    pub(crate) fn mesh(
        mesh: &'a CollisionMesh,
        frame: Frame,
        envelope: f64,
        sweep: f64,
    ) -> Option<Self> {
        let (envelope, sweep) = (envelope as f32, sweep as f32);
        let leaves = (0..mesh.faces().len())
            .map(|face| Leaf::face(mesh, 0, face, envelope, sweep))
            .collect::<Option<Vec<_>>>()?;
        Some(Self {
            frame,
            compound: leaves.len() > 1,
            leaves,
            meshes: vec![mesh],
            envelope,
            margin: sweep + envelope,
            report: sweep.into(),
        })
    }

    fn bounds(&self) -> Option<Aabb> {
        let object = Transform::new(self.frame)?;
        if !self.compound {
            return self.leaf(0, &object);
        }
        let identity = Transform::new(Frame::IDENTITY)?;
        let mut local = Aabb::default();
        for id in 0..self.leaves.len() {
            local = local.union(self.leaf(id, &identity)?);
        }
        mesh_pair::compound_bounds(local, &object, self.margin)
    }

    pub(crate) fn is_compound(&self) -> bool {
        self.compound
    }
}

/// The contacts of a pair with the number of contacts in each slot of the history.
pub(crate) struct ListContacts {
    pub(crate) contacts: Vec<ChildContact>,
    pub(crate) counts: Vec<usize>,
}

pub(crate) struct ChildContact {
    /// The witness `point_a` lies on the second collider: Chrono puts a capsule before a box.
    pub(crate) reversed: bool,
    pub(crate) contact: Contact,
}

/// The narrow phase of two collision objects in dispatch order: a compound before any other shape, else the older proxy.
/// `history` keeps the manifolds of the pair in that order and is unchanged for an error (None).
pub(crate) fn contacts(
    a: &Collider,
    b: &Collider,
    history: &mut ChildHistory,
    remaining: &mut usize,
) -> Option<ListContacts> {
    let frames = [a.frame, b.frame];
    let objects = [Transform::new(a.frame)?, Transform::new(b.frame)?];
    let threshold = 0.3 * a.margin.min(b.margin);
    if !(threshold * threshold).is_finite() || (b.compound && !a.compound) {
        return None;
    }
    let slots: Vec<PairSlot> = match (a.compound, b.compound) {
        (true, true) => pair_slots(a, b, frames, &history.multiple, remaining)?,
        (true, false) => {
            let local = b.leaf(0, &objects[0].inverse_product(&objects[1]))?;
            let world = b.leaf(0, &objects[1])?;
            let ids = query_bounds(a, &objects[0], local, world, remaining)?;
            slots_for_bounds(
                a,
                &objects[0],
                world,
                ids,
                &history.single,
                remaining,
                |_| {},
            )?
            .into_iter()
            .map(|(id, old)| ((id, 0), old))
            .collect()
        }
        _ => vec![((0, 0), None)],
    };
    let mut next = ChildHistory::default();
    let mut result = ListContacts {
        contacts: Vec::new(),
        counts: Vec::new(),
    };
    let report = a.report + b.report;
    let mut surfaces = [WorldMeshes::default(), WorldMeshes::default()];
    for ((i, j), old) in slots {
        let mut manifold = match (a.compound, b.compound) {
            (true, true) => find(&history.multiple, (i, j)),
            (true, false) => find(&history.single, i),
            _ => Some(&history.direct),
        }
        .cloned()
        .unwrap_or_default();
        let limit = f64::from(threshold);
        if a.compound {
            // The compound refreshes the manifolds of its children before their narrow phase.
            let _ = manifold.report_pair(frames[0], frames[1], limit, report)?;
        }
        let (x, y) = (&a.leaves[i], &b.leaves[j]);
        let reversed = matches!((x.core, y.core), (Core::Box(_), Core::Capsule { .. }));
        if old.is_none() {
            if let (Some((m, f)), Some((n, g))) = (x.face, y.face) {
                let [left, right] = &mut surfaces;
                face_pair(
                    [(left.get(a, m)?, f), (right.get(b, n)?, g)],
                    frames,
                    [x, y].map(|l| f64::from(l.offsets[1]) + f64::from(l.offsets[0])),
                    threshold,
                    remaining,
                    &mut manifold,
                )?;
            } else {
                update(
                    [x, y],
                    [x.pose(&objects[0])?, y.pose(&objects[1])?],
                    frames,
                    threshold,
                    reversed,
                    &mut manifold,
                )?;
            }
        }
        let start = result.contacts.len();
        let (ea, eb) = (f64::from(a.envelope), f64::from(b.envelope));
        for (n, hit) in manifold.report_pair(frames[0], frames[1], limit, report)? {
            let normal = -n * n.norm_squared().sqrt().recip();
            let mut contact = Contact {
                normal,
                point_a: hit.point_a - normal * ea,
                point_b: hit.point_b + normal * eb,
                depth: hit.distance + ea + eb,
                effective_radius:
                    crate::collision::CollisionInfo::default_effective_curvature_radius(),
            };
            if reversed {
                contact.normal = -contact.normal;
                std::mem::swap(&mut contact.point_a, &mut contact.point_b);
            }
            result.contacts.push(ChildContact { reversed, contact });
        }
        if result.contacts.len() > CollisionMesh::MAX_ELEMENTS {
            *remaining = 0;
            return None;
        }
        result.counts.push(result.contacts.len() - start);
        match (a.compound, b.compound) {
            (true, true) => next.multiple.push(((i, j), manifold)),
            (true, false) => next.single.push((i, manifold)),
            _ => next.direct = manifold,
        }
    }
    *history = next;
    Some(result)
}

fn find<K: Copy + PartialEq>(slots: &[(K, ContactManifold)], key: K) -> Option<&ContactManifold> {
    slots.iter().find(|(k, _)| *k == key).map(|(_, m)| m)
}

// The faces of the meshes of one collider in the world, prepared on first use.
#[derive(Default)]
struct WorldMeshes(Vec<Option<WorldFaces>>);

impl WorldMeshes {
    fn get(&mut self, collider: &Collider, mesh: usize) -> Option<&WorldFaces> {
        if self.0.is_empty() {
            self.0.resize_with(collider.meshes.len(), || None);
        }
        let slot = self.0.get_mut(mesh)?;
        if slot.is_none() {
            *slot = Some(WorldFaces::new(collider.meshes[mesh], collider.frame)?);
        }
        slot.as_ref()
    }
}

// One child algorithm: insert the new witnesses against the stored ones.
fn update(
    leaves: [&Leaf; 2],
    poses: [Transform; 2],
    frames: [Frame; 2],
    threshold: f32,
    reversed: bool,
    manifold: &mut ContactManifold,
) -> Option<()> {
    let mut order = [0, 1];
    if reversed {
        order.swap(0, 1);
        manifold.reverse_pair();
    }
    // Chrono clears the manifold of a triangle against any convex shape.
    if leaves.iter().any(|l| l.face.is_some()) {
        manifold.clear();
    }
    let full = order.map(|k| leaves[k].margin);
    let limit = full[0] + full[1] + threshold;
    if !(limit * limit).is_finite() {
        return None;
    }
    let hits = convex_witnesses(
        order.map(|k| leaves[k].core),
        order.map(|k| poses[k]),
        full,
        threshold,
        manifold,
    )?;
    let [first, second] = order.map(|k| frames[k]);
    for hit in hits {
        if hit.distance > f64::from(threshold) {
            continue;
        }
        let point =
            ManifoldPoint::from_world(first, second, hit.point_a, hit.point_b, hit.normal_on_b)?;
        let entry = CachedContact {
            point,
            distance: hit.distance,
        };
        manifold.insert(entry, threshold * threshold)?;
    }
    if reversed {
        manifold.reverse_pair();
    }
    Some(())
}
