//! Scalar Bullet contact generation for direct and compound convex pairs.
use super::{mesh_pair, Aabb, CollisionMesh};
use crate::geometry::scalar::{Core, Transform, V};
use crate::geometry::smooth_shapes::Smooth;
use crate::geometry::{
    CachedContact, ChildHistory, Contact, ContactManifold, ManifoldPoint, MeshContactOptions,
    Primitive, ScalarContact,
};
use crate::math::{Frame, Vec3};

pub(in crate::geometry) struct Bounds {
    min: V,
    max: V,
}

impl Bounds {
    fn extent(frame: &Transform, outer: V) -> V {
        let [x, y, z] = frame
            .rows
            .map(|V(x, y, z)| V(x.abs(), y.abs(), z.abs()).dot(outer));
        V(x, y, z)
    }

    // Both cbtBoxShape and cbtCylinderShape use cbtTransformAabb.
    fn primitive(frame: &Transform, outer: V) -> Self {
        let extent = Self::extent(frame, outer);
        Self {
            min: frame.origin - extent,
            max: frame.origin + extent,
        }
    }

    // cbtTransformAabb of a box that is not centered.
    fn transformed(&self, frame: &Transform) -> Self {
        let center = Transform {
            origin: frame.apply((self.max + self.min) * 0.5),
            ..*frame
        };
        Self::primitive(&center, (self.max - self.min) * 0.5)
    }

    // TestAabbAgainstAabb2, touching boxes included.
    fn overlaps(&self, other: &Self) -> bool {
        self.min.0 <= other.max.0
            && self.max.0 >= other.min.0
            && self.min.1 <= other.max.1
            && self.max.1 >= other.min.1
            && self.min.2 <= other.max.2
            && self.max.2 >= other.min.2
    }

    pub(in crate::geometry) fn aabb(&self) -> Aabb {
        Aabb {
            min: self.min.widened(),
            max: self.max.widened(),
        }
    }

    fn overlaps_triangle(&self, [a, b, c]: [V; 3], envelope: f32, sweep: f32) -> bool {
        // cbtChTriangleShape::getAabb applies the two offsets separately.
        // Touching bounds are included by both the tree and the leaf test.
        let axis = |x: f32, y: f32, z: f32, lo: f32, hi: f32| {
            x.min(y).min(z) - envelope - sweep <= hi && x.max(y).max(z) + envelope + sweep >= lo
        };
        axis(a.0, b.0, c.0, self.min.0, self.max.0)
            && axis(a.1, b.1, c.1, self.min.1, self.max.1)
            && axis(a.2, b.2, c.2, self.min.2, self.max.2)
    }
}

// Both Bullet constructors install the default margin, reduce it to a tenth
// of the smallest dimension when that is less, then accept Chrono's full
// margin. Preserve each subtraction and restoration in scalar precision.
// Chrono adds the envelope in double precision (ChCollisionModelBullet.cpp:138).
pub(in crate::geometry) fn primitive_core(half: Vec3, envelope: f32, margin: f32) -> V {
    let outer = [half.x, half.y, half.z].map(|x| (x + f64::from(envelope)) as f32);
    let safe = 0.1 * outer.into_iter().fold(f32::INFINITY, f32::min);
    let [x, y, z] = outer.map(|s| {
        let s = s - 0.04 + 0.04;
        let s = if safe < 0.04 { s - safe + safe } else { s };
        s - margin
    });
    V(x, y, z)
}

impl Core<'_> {
    pub(in crate::geometry) fn bounds(self, frame: &Transform, margin: f32) -> Option<Bounds> {
        let half = match self {
            // Sphere bounds are rotation-independent. Bullet rotates a
            // containing box for capsules as well as boxes and cylinders.
            Self::Sphere => {
                let extent = V(margin, margin, margin);
                return Some(Bounds {
                    min: frame.origin - extent,
                    max: frame.origin + extent,
                });
            }
            Self::Capsule { half_height } => V(0., 0., half_height),
            Self::Box(half) => half,
            Self::Cylinder {
                radius,
                half_height,
            } => V(radius, radius, half_height),
            Self::Smooth(shape) => return Some(smooth_bounds(shape, frame, margin)),
            Self::Path(shape) => {
                let [min, max] = shape.bounds(frame, margin);
                return Some(Bounds { min, max });
            }
            Self::Hull(points) | Self::Faces(points) => {
                // The cached box of cbtPolyhedralConvexAabbCachingShape
                // has the margin, and getAabb adds it a second time. The constructor of the
                // triangle mesh caches it with the default margin.
                let cached = if matches!(self, Self::Faces(_)) {
                    0.04
                } else {
                    margin
                };
                let (mut min, mut max) = (*points.first()?, *points.first()?);
                for p in points {
                    min = V(min.0.min(p.0), min.1.min(p.1), min.2.min(p.2));
                    max = V(max.0.max(p.0), max.1.max(p.1), max.2.max(p.2));
                }
                let m = V(margin, margin, margin);
                let c = V(cached, cached, cached);
                let (min, max) = (min - c, max + c);
                let center = Transform {
                    origin: frame.apply((max + min) * 0.5),
                    ..*frame
                };
                return Some(Bounds::primitive(&center, (max - min) * 0.5 + m));
            }
            Self::Triangle(_) => return None,
        };
        Some(Bounds::primitive(frame, half + V(margin, margin, margin)))
    }
}

fn smooth_bounds(shape: Smooth, frame: &Transform, margin: f32) -> Bounds {
    let m = V(margin, margin, margin);
    if let Some(half) = shape.half() {
        return Bounds::primitive(frame, half + m);
    }
    match shape {
        Smooth::Barrel {
            vertical,
            horizontal,
            offset,
            ..
        } => {
            let r = horizontal + offset;
            let extent = Bounds::extent(frame, V(r, vertical, r)) + m;
            Bounds {
                min: frame.origin - extent,
                max: frame.origin + extent,
            }
        }
        Smooth::Segment(p, q) => {
            let (p, q) = (frame.apply(p), frame.apply(q));
            Bounds {
                min: V(p.0.min(q.0), p.1.min(q.1), p.2.min(q.2)) - m,
                max: V(p.0.max(q.0), p.1.max(q.1), p.2.max(q.2)) + m,
            }
        }
        Smooth::Cone { .. } => {
            // cbtConvexInternalShape::getAabbSlow adds the margin twice.
            let reach = |d: V| {
                let p = shape.support(d) + d.unit() * margin;
                frame.apply(p)
            };
            let [x, y, z] = frame.rows;
            let (max, min) = (
                [reach(x), reach(y), reach(z)],
                [reach(-x), reach(-y), reach(-z)],
            );
            Bounds {
                min: V(min[0].0, min[1].1, min[2].2) - m,
                max: V(max[0].0, max[1].1, max[2].2) + m,
            }
        }
        _ => Bounds {
            min: frame.origin - m,
            max: frame.origin + m,
        },
    }
}

impl Primitive {
    pub(in crate::geometry) fn scalar_core(
        self,
        envelope: f32,
        rounding: f32,
    ) -> Option<(Core<'static>, f32)> {
        let margin = rounding + envelope;
        let half = match self {
            Self::Cuboid(shape) => shape.lengths() * 0.5,
            Self::Cylinder(shape) => {
                Vec3::new(shape.radius(), shape.radius(), shape.height() * 0.5)
            }
            // cbtSphereShape and cbtCapsuleShape use the enlarged radius
            // as the entire support margin. The capsule axis is unchanged.
            Self::Sphere(s) => {
                let radius = (s.radius() + f64::from(envelope)) as f32;
                return (radius.is_normal() && radius > 0.).then_some((Core::Sphere, radius));
            }
            Self::Capsule(s) => {
                let radius = (s.radius() + f64::from(envelope)) as f32;
                let half_height = s.height() as f32 * 0.5;
                return (radius.is_normal() && radius > 0. && half_height.is_finite())
                    .then_some((Core::Capsule { half_height }, radius));
            }
        };
        let half = primitive_core(half, envelope, margin);
        if ![half.0, half.1, half.2]
            .into_iter()
            .all(|s| s > 0. && s.is_normal())
        {
            return None;
        }
        let core = if matches!(self, Self::Cuboid(_)) {
            Core::Box(half)
        } else {
            Core::Cylinder {
                radius: half.0,
                half_height: half.2,
            }
        };
        Some((core, margin))
    }

    // ChCollisionModelBullet::Populate sets the sphere's reporting
    // margin to its radius and caps the NSC capsule safe margin. It
    // rounds a box or cylinder by the whole margin but stores the clamped
    // one (a tenth of the shortest box side, a fifth of the smaller of
    // cylinder radius and half-height) that ChCollisionSystemBullet
    // compares with the distance (ChCollisionModelBullet.cpp:137 and :147,
    // ChCollisionSystemBullet.cpp:252).
    pub(super) fn report_margin(self, rounding: f32) -> f64 {
        let clamp = |limit: f64| f64::from(rounding).min(limit) as f32;
        f64::from(match self {
            Self::Capsule(c) => (0.2 * c.radius().min(c.height() * 0.5)).min(0.01) as f32,
            Self::Sphere(s) => s.radius() as f32,
            Self::Cuboid(c) => {
                let l = c.lengths();
                clamp(0.1 * l.x.min(l.y).min(l.z))
            }
            Self::Cylinder(c) => clamp(0.2 * c.radius().min(0.5 * c.height())),
        })
    }

    // Bullet retains up to four points between direct convex queries.
    pub(crate) fn scalar_direct(
        self,
        other: Self,
        frames: [Frame; 2],
        envelopes: [f64; 2],
        margins: [f64; 2],
        manifold: &mut ContactManifold,
    ) -> Option<Vec<Contact>> {
        Self::scalar_direct_in(
            [self, other],
            frames,
            [None; 2],
            envelopes,
            margins,
            false,
            manifold,
        )
    }

    // The same for collision objects in the poses `frames`, each with its
    // shape in the pose `children` if it is the child of a compound. The
    // manifold keeps its points in the axes of the objects
    // (cbtManifoldResult::addContactPoint).
    pub(crate) fn scalar_direct_in(
        [first, other]: [Self; 2],
        frames: [Frame; 2],
        children: [Option<Frame>; 2],
        envelopes: [f64; 2],
        margins: [f64; 2],
        box_cylinder_faces: bool,
        manifold: &mut ContactManifold,
    ) -> Option<Vec<Contact>> {
        if envelopes
            .into_iter()
            .chain(margins)
            .any(|x| x < 0. || !(x as f32).is_finite())
        {
            return None;
        }
        let [ea, eb] = envelopes.map(|x| x as f32);
        let [ma, mb] = margins.map(|x| x as f32);
        let (left, left_margin) = first.scalar_core(ea, ma)?;
        let (right, right_margin) = other.scalar_core(eb, mb)?;
        let cores = [left, right];
        let full = [left_margin, right_margin];
        let threshold = 0.3 * full[0].min(full[1]);
        let limit = full[0] + full[1] + threshold;
        if !(limit * limit).is_finite() {
            return None;
        }
        let [a, b] = frames;
        let pose = |i: usize| -> Option<Transform> {
            let object = Transform::new(frames[i])?;
            match children[i] {
                Some(child) => object.compound_child(child),
                None => Some(object),
            }
        };
        let transforms = [pose(0)?, pose(1)?];
        if transforms.iter().any(|t| !t.origin.widened().is_finite()) {
            return None;
        }
        let mut next = manifold.clone();
        let mut detect = true;
        if children.iter().any(Option::is_some) {
            // cbtCompoundCollisionAlgorithm and cbtCompoundCompoundCollisionAlgorithm drop a child whose
            // world bounds are apart. Children apart in the axes of the compound only skip the detection.
            let world = [0, 1].map(|i| cores[i].bounds(&transforms[i], full[i]));
            let [Some(left), Some(right)] = &world else {
                return None;
            };
            if !left.overlaps(right) {
                manifold.clear();
                return Some(Vec::new());
            }
            let objects = [Transform::new(a)?, Transform::new(b)?];
            let leaf = |i: usize| {
                let child = Transform::new(Frame::IDENTITY)?.compound_child(children[i]?)?;
                cores[i].bounds(&child, full[i])
            };
            let (first, second) = if children[0].is_some() {
                (0, 1)
            } else {
                (1, 0)
            };
            let relative = objects[first].inverse_product(&objects[second]);
            let other = match leaf(second) {
                Some(leaf) => leaf.transformed(&relative),
                None => cores[second].bounds(&relative, full[second])?,
            };
            detect = leaf(first)?.overlaps(&other);
        }
        // Insert against stored depths before refreshing the old slots.
        let candidates = if detect {
            convex_witnesses(
                cores,
                transforms,
                full,
                threshold,
                box_cylinder_faces,
                &mut next,
            )?
        } else {
            Vec::new()
        };
        for hit in candidates {
            if hit.distance > f64::from(threshold) {
                continue;
            }
            let point = ManifoldPoint::from_world(a, b, hit.point_a, hit.point_b, hit.normal_on_b)?;
            next.insert(
                CachedContact {
                    point,
                    distance: hit.distance,
                },
                threshold * threshold,
            )?;
        }
        let mut contacts = Vec::new();
        let report_margin = first.report_margin(ma) + other.report_margin(mb);
        for (n, hit) in next.report_pair(a, b, f64::from(threshold), report_margin)? {
            let normal = -n * n.norm_squared().sqrt().recip();
            contacts.push(Contact {
                normal,
                point_a: hit.point_a - normal * f64::from(ea),
                point_b: hit.point_b + normal * f64::from(eb),
                depth: hit.distance + f64::from(ea) + f64::from(eb),
                effective_radius:
                    crate::collision::CollisionInfo::default_effective_curvature_radius(),
            });
        }
        *manifold = next;
        Some(contacts)
    }

    // Keep broadphase and compound-child bounds in the same scalar precision.
    pub(crate) fn scalar_proxy_bounds(
        self,
        frame: Frame,
        envelope: f32,
        rounding: f32,
    ) -> Option<Aabb> {
        let (core, margin) = self.scalar_core(envelope, rounding)?;
        let bounds = core.bounds(&Transform::new(frame)?, margin)?.aabb();
        (bounds.min.is_finite() && bounds.max.is_finite()).then_some(bounds)
    }
}

/// The narrow phase that Chrono registers for a pair of convex shapes in world poses. None for a box before a capsule:
/// Chrono registers both insertion orders of that pair with the capsule first.
pub(super) fn convex_witnesses(
    cores: [Core; 2],
    transforms: [Transform; 2],
    full: [f32; 2],
    threshold: f32,
    box_cylinder_faces: bool,
    manifold: &mut ContactManifold,
) -> Option<Vec<ScalarContact>> {
    if box_cylinder_faces {
        if let Some(hit) = crate::geometry::box_cylinder::cylinder_face(cores, transforms, full) {
            return Some(vec![hit]);
        }
    }
    Some(match cores {
        [Core::Box(ha), Core::Box(hb)] => {
            crate::geometry::box_detector::detect(transforms, [ha, hb], full)?
        }
        // The dedicated sphere-box algorithm and Chrono's
        // sphere-cylinder override are disabled in the vendored build.
        // Two points never collide, and the algorithm of two segments is empty in C++
        // (cbtSegmentSegmentCollisionAlgorithm::processCollision).
        [Core::Smooth(Smooth::Point), Core::Smooth(Smooth::Point)]
        | [Core::Smooth(Smooth::Segment(..)), Core::Smooth(Smooth::Segment(..))] => {
            manifold.clear();
            Vec::new()
        }
        // One contact for each pair of pieces, without persistence.
        [Core::Path(a), Core::Path(b)] => {
            manifold.clear();
            crate::geometry::path_shapes::detect([a, b], &transforms, full)
                .into_iter()
                .collect()
        }
        [Core::Path(_), _] | [_, Core::Path(_)] => {
            manifold.clear();
            Vec::new()
        }
        [Core::Cylinder { .. }
        | Core::Hull(_)
        | Core::Triangle(_)
        | Core::Faces(_)
        | Core::Smooth(_), _]
        | [_, Core::Cylinder { .. }
        | Core::Hull(_)
        | Core::Triangle(_)
        | Core::Faces(_)
        | Core::Smooth(_)]
        | [Core::Box(_), Core::Sphere]
        | [Core::Sphere, Core::Box(_)] => {
            crate::geometry::separated::detect_pair(cores, transforms, full, true, threshold, true)
                .into_iter()
                .collect()
        }
        [Core::Sphere, Core::Sphere] => {
            // CLEAR_MANIFOLD is enabled for Bullet sphere pairs.
            manifold.clear();
            super::rounded::spheres(&transforms, full)
                .into_iter()
                .collect()
        }
        [Core::Capsule { .. }, Core::Capsule { .. } | Core::Sphere]
        | [Core::Sphere, Core::Capsule { .. }] => {
            super::rounded::capsules(cores, &transforms, full, threshold)
                .into_iter()
                .collect()
        }
        [Core::Capsule { half_height }, Core::Box(half)] => {
            super::capsule_box::detect(transforms, half_height, half, full)?
        }
        [Core::Box(_), Core::Capsule { .. }] => return None,
    })
}

// Shell triangles are independent world-space proxies. Their vertices move
// between steps, so no rigid child-tree traversal or saved anchors apply.
enum TriangleSource<'a> {
    Rigid(Option<(&'a mut ChildHistory, &'a mut Vec<u64>)>),
    Shell(&'a mut Vec<u64>),
}

impl CollisionMesh {
    pub(crate) fn scalar_shell_primitive(
        &self,
        pose: Frame,
        shape: Primitive,
        sweep: f64,
        rounding: f64,
        remaining: &mut usize,
    ) -> Option<Vec<(usize, Contact)>> {
        let mut ids = Vec::new();
        let contacts = self.scalar_triangles(
            Frame::IDENTITY,
            pose,
            shape,
            MeshContactOptions {
                sweep,
                rounding,
                // Chrono's rigid primitive is proxy A in the shell fixtures.
                // Restore shell-first normals and points when reporting.
                mesh_first: Some(false),
                ..Default::default()
            },
            remaining,
            TriangleSource::Shell(&mut ids),
        )?;
        Some(
            ids.into_iter()
                .zip(contacts)
                .filter(|(_, hit)| hit.depth < 0.)
                .map(|(face, hit)| (face as usize, hit))
                .collect(),
        )
    }

    pub(crate) fn scalar_query(
        &self,
        mesh_frame: Frame,
        primitive_frame: Frame,
        shape: Primitive,
        options: MeshContactOptions,
        remaining: &mut usize,
        history: Option<(&mut ChildHistory, &mut Vec<u64>)>,
    ) -> Option<Vec<Contact>> {
        self.scalar_triangles(
            mesh_frame,
            primitive_frame,
            shape,
            options,
            remaining,
            TriangleSource::Rigid(history),
        )
    }

    fn scalar_triangles(
        &self,
        mesh_frame: Frame,
        primitive_frame: Frame,
        shape: Primitive,
        options: MeshContactOptions,
        remaining: &mut usize,
        source: TriangleSource<'_>,
    ) -> Option<Vec<Contact>> {
        let (history, mut reported, shell) = match source {
            TriangleSource::Rigid(pair) => {
                let (history, ids) = pair.unzip();
                (history, ids, false)
            }
            TriangleSource::Shell(ids) => (None, Some(ids), true),
        };
        if self.faces().is_empty() {
            if let Some(history) = history {
                *history = ChildHistory::default();
            }
            return Some(Vec::new());
        }
        // Bullet dispatches compounds with their children first, and two of
        // them in the order of their proxies.
        let many = !shell && self.faces().len() > 1;
        let mesh_first = match (many, options.primitive_child) {
            (true, None) => true,
            (false, Some(_)) => false,
            _ => options.mesh_first?,
        };
        let object = primitive_frame;
        let (a, b) = if mesh_first {
            (mesh_frame, object)
        } else {
            (object, mesh_frame)
        };
        let em = options.mesh_envelope as f32;
        let ep = options.primitive_envelope as f32;
        let sweep = options.sweep as f32;
        let rounding = options.rounding as f32;
        let mesh_margin = sweep + em;
        let (core, primitive_margin) = shape.scalar_core(ep, rounding)?;
        let threshold = 0.3 * mesh_margin.min(primitive_margin);
        let report_margin = f64::from(sweep) + shape.report_margin(rounding);
        let limit = mesh_margin + primitive_margin + threshold;
        let mesh = Transform::new(mesh_frame)?;
        let mut primitive = Transform::new(primitive_frame)?;
        if let Some(child) = options.primitive_child {
            primitive = primitive.compound_child(child)?;
        }
        if ![em, ep, sweep, rounding]
            .into_iter()
            .all(|x| x >= 0. && x.is_finite())
            || !(limit * limit).is_finite()
            || !mesh.origin.widened().is_finite()
            || !primitive.origin.widened().is_finite()
        {
            return None;
        }
        // cbtCompoundCollisionAlgorithm first queries the local child tree,
        // then tests each candidate in world space. Single faces dispatch
        // directly to the convex solver and do not use either child test.
        let compound = if !shell && self.faces().len() > 1 {
            let local = core.bounds(&mesh.inverse_product(&primitive), primitive_margin)?;
            let world = core.bounds(&primitive, primitive_margin)?;
            Some((mesh, local, world))
        } else {
            None
        };
        let triangle = |face: [usize; 3]| face.map(|i| V::narrow(self.vertices()[i]));
        // Keep rejecting invalid scalar triangles even if the tree would
        // prune their entire branch before reaching narrow phase.
        if !self.faces().iter().all(|&face| {
            let [x, y, z] = triangle(face);
            let area = (y - x).cross(z - x).sq();
            area > 0. && area.is_finite()
        }) {
            return None;
        }
        let previous = history.as_ref().map_or(&[][..], |h| h.single.as_slice());
        let slots = if let Some((mesh, local, world)) = &compound {
            let ids = if self.faces().len() == 2 {
                // A two-leaf DBVT visits the second child first (LIFO).
                [1, 0]
                    .into_iter()
                    .filter(|&id| {
                        let triangle = triangle(self.faces()[id]);
                        local.overlaps_triangle(triangle, em, sweep)
                            && world.overlaps_triangle(triangle.map(|v| mesh.apply(v)), em, sweep)
                    })
                    .collect()
            } else {
                mesh_pair::query_bounds(
                    &mesh_pair::Faces(self, [em, sweep]),
                    mesh,
                    local.aabb(),
                    world.aabb(),
                    remaining,
                )?
            };
            if previous.is_empty() {
                ids.into_iter().map(|id| (id, None)).collect()
            } else {
                mesh_pair::slots_for_bounds(
                    &mesh_pair::Faces(self, [em, sweep]),
                    mesh,
                    world.aabb(),
                    ids,
                    previous,
                    remaining,
                    |_| {},
                )?
            }
        } else if shell {
            let bounds = core.bounds(&primitive, primitive_margin)?;
            self.faces()
                .iter()
                .enumerate()
                .filter(|(_, face)| bounds.overlaps_triangle(triangle(**face), em, sweep))
                .map(|(id, _)| (id, None))
                .collect()
        } else {
            vec![(0, None)]
        };
        let mut next = ChildHistory::default();
        let mut contacts = Vec::new();
        for (id, old) in slots {
            // Chrono clears triangle/convex contacts on each visit. Only
            // children skipped by the local tree can reuse old witnesses.
            let mut manifold = if let Some(index) = old {
                previous[index].1.clone()
            } else {
                let tri = Core::Triangle(triangle(self.faces()[id]));
                if let Some(hit) = crate::geometry::separated::detect_pair(
                    [tri, core],
                    [mesh, primitive],
                    [mesh_margin, primitive_margin],
                    mesh_first,
                    threshold,
                    true,
                ) {
                    let point =
                        ManifoldPoint::from_world(a, b, hit.point_a, hit.point_b, hit.normal_on_b)?;
                    ContactManifold::from_points(&[CachedContact {
                        point,
                        distance: hit.distance,
                    }])?
                } else {
                    ContactManifold::default()
                }
            };
            for (normal_on_b, refreshed) in
                manifold.report_pair(a, b, f64::from(threshold), report_margin)?
            {
                // The solver always receives mesh first. Undo only the collision
                // envelopes, retaining the physical sweep and rounded corners.
                let (p, q, n) = if mesh_first {
                    (refreshed.point_a, refreshed.point_b, -normal_on_b)
                } else {
                    (refreshed.point_b, refreshed.point_a, normal_on_b)
                };
                // ChCollisionSystemBullet uses ChVector3::Normalize before envelope removal.
                let normal = n * n.norm_squared().sqrt().recip();
                // Empty or unreported slots have no solver row. Record the
                // emitting face before the global dispatcher sorts the hits.
                if let Some(ids) = &mut reported {
                    ids.push(id as u64);
                }
                contacts.push(Contact {
                    normal,
                    point_a: p - normal * f64::from(em),
                    point_b: q + normal * f64::from(ep),
                    depth: refreshed.distance + f64::from(em) + f64::from(ep),
                    effective_radius:
                        crate::collision::CollisionInfo::default_effective_curvature_radius(),
                });
            }
            if history.is_some() && compound.is_some() {
                next.single.push((id, manifold));
            }
        }
        if let Some(history) = history {
            *history = next;
        }
        Some(contacts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn box_and_cylinder() -> [crate::geometry::Primitive; 2] {
        use crate::geometry::{Cuboid, Cylinder, Primitive};
        [
            Primitive::Cuboid(Cuboid::new(Vec3::new(0.5, 0.25, 0.375)).unwrap()),
            Primitive::Cylinder(Cylinder::new(0.1875, 0.5).unwrap()),
        ]
    }

    #[test]
    fn direct_box_cylinder_keeps_then_replaces_bullet_witnesses() {
        // mesh-mixed-direct.csv, calls 6 to 8. The first contact survives
        // the slide into deep overlap. The next call reuses both slots.
        for reverse in [false, true] {
            let mut shapes = box_and_cylinder();
            if reverse {
                shapes.reverse();
            }
            let mut cache = ContactManifold::default();
            let query = |x, y, cache: &mut ContactManifold| {
                let mut frames = [
                    Frame::new(Vec3::new(x, 0.5, 0.1875 + 15. / 512.), Quat::IDENTITY),
                    Frame::new(Vec3::new(y, 0.5, 0.25 + 15. / 512.), Quat::IDENTITY),
                ];
                if reverse {
                    frames.reverse();
                }
                shapes[0]
                    .scalar_direct(shapes[1], frames, [0.; 2], [1. / 128.; 2], cache)
                    .unwrap()
            };
            let initial = query(0.75, 0.31640625, &mut cache);
            assert_eq!(initial.len(), 1);
            assert_eq!(initial[0].depth, -0.0038329369854182005);
            let hits = query(0.5, 0.5, &mut cache);
            assert_eq!(hits.len(), 2, "{hits:?}");
            assert_eq!(hits[0].depth, -0.4374265968799591);
            assert_eq!(
                hits[1].depth,
                if reverse {
                    -0.3124845325946808
                } else {
                    -0.3124845623970032
                }
            );
            let sign = if reverse { 1. } else { -1. };
            assert!(hits[0].normal.x * sign > 0.999);
            assert!(hits[1].normal.y * sign < -0.999);
            assert_eq!(query(0.5, 0.5, &mut cache), hits);
            assert!(query(0.5, 0., &mut cache).is_empty());
            assert!(cache.points().is_empty());
        }
    }

    #[test]
    fn direct_zero_threshold_and_invalid_input() {
        let [block, cylinder] = box_and_cylinder();
        let mut cache = ContactManifold::default();
        let frames = [Frame::IDENTITY, Frame::new(Vec3::Z, Quat::IDENTITY)];
        assert!(block
            .scalar_direct(cylinder, frames, [0.; 2], [0.; 2], &mut cache)
            .unwrap()
            .is_empty());
        let frames = [Frame::IDENTITY, Frame::new(Vec3::Z * 0.42, Quat::IDENTITY)];
        let hits = block
            .scalar_direct(cylinder, frames, [0.03125; 2], [0.; 2], &mut cache)
            .unwrap();
        assert_eq!(hits.len(), 1);
        assert!((hits[0].depth + 0.0175).abs() < 1e-4);
        let original = cache.clone();
        for margin in [-1., f64::NAN, 1.] {
            assert!(block
                .scalar_direct(cylinder, frames, [0.; 2], [0., margin], &mut cache)
                .is_none());
            assert_eq!(cache, original);
        }
    }

    #[test]
    fn direct_spheres_include_tangency_and_clear_the_previous_anchor() {
        let sphere = Primitive::Sphere(crate::geometry::Sphere::new(0.25).unwrap());
        let mut cache = ContactManifold::default();
        let mut query = |x| {
            sphere
                .scalar_direct(
                    sphere,
                    [Frame::IDENTITY, Frame::new(Vec3::X * x, Quat::IDENTITY)],
                    [0.; 2],
                    [0.; 2],
                    &mut cache,
                )
                .unwrap()
        };
        assert_eq!(query(0.5)[0].depth, 0.);
        let hits = query(0.);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].normal, -Vec3::X);
        assert_eq!(hits[0].depth, -0.5);
        assert!(query(0.501).is_empty());
        assert!(cache.points().is_empty());
    }

    #[test]
    fn direct_capsules_keep_valid_anchors_with_coincident_axes() {
        let capsule = Primitive::Capsule(crate::geometry::Capsule::new(0.25, 0.5).unwrap());
        let sphere = Primitive::Sphere(crate::geometry::Sphere::new(0.25).unwrap());
        for (a, b, fallback) in [
            (capsule, capsule, Vec3::Y),
            (capsule, sphere, Vec3::Y),
            (sphere, capsule, Vec3::X),
        ] {
            let mut cache = ContactManifold::default();
            let mut query = |position| {
                a.scalar_direct(
                    b,
                    [Frame::IDENTITY, Frame::new(position, Quat::IDENTITY)],
                    [0.; 2],
                    [0.; 2],
                    &mut cache,
                )
                .unwrap()
            };
            let side = query(Vec3::X * -0.375);
            assert_eq!(side.len(), 1);
            assert_eq!(side[0].normal, -Vec3::X);
            let hits = query(Vec3::ZERO);
            assert_eq!(hits.len(), 2);
            assert_eq!(hits[0].normal, -Vec3::X);
            assert_eq!(hits[1].normal, fallback);
            assert_eq!(hits[1].depth, -0.5);
            assert_eq!(query(Vec3::ZERO), hits);
            assert!(query(Vec3::Z * 2.).is_empty());
        }
    }

    #[test]
    fn direct_capsule_sphere_threshold_refreshes_but_does_not_insert() {
        let capsule = Primitive::Capsule(crate::geometry::Capsule::new(0.3125, 0.5).unwrap());
        let sphere = Primitive::Sphere(crate::geometry::Sphere::new(0.3125).unwrap());
        let mut cache = ContactManifold::default();
        let mut query = |x| {
            capsule
                .scalar_direct(
                    sphere,
                    [Frame::IDENTITY, Frame::new(Vec3::X * x, Quat::IDENTITY)],
                    [0.; 2],
                    [0.; 2],
                    &mut cache,
                )
                .unwrap()
        };
        // 0.3f * 0.3125 rounds to exactly 0.09375 in single precision.
        assert!(query(0.71875).is_empty());
        assert_eq!(query(0.625)[0].depth, 0.);
        assert_eq!(query(0.71875)[0].depth, 0.09375);
        assert!(query(0.719).is_empty());
    }

    #[test]
    fn direct_parallel_capsules_clamp_to_nearest_end_and_restore_envelopes() {
        let capsule = Primitive::Capsule(crate::geometry::Capsule::new(0.25, 0.5).unwrap());
        let mut cache = ContactManifold::default();
        let hits = capsule
            .scalar_direct(
                capsule,
                [
                    Frame::IDENTITY,
                    Frame::new(Vec3::Z * 1.03125, Quat::IDENTITY),
                ],
                [0.015625, 0.03125],
                [0.; 2],
                &mut cache,
            )
            .unwrap();
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].normal, Vec3::Z);
        assert_eq!(hits[0].point_a, Vec3::Z * 0.5);
        assert_eq!(hits[0].point_b, Vec3::Z * 0.53125);
        assert_eq!(hits[0].depth, 0.03125);
    }

    #[test]
    fn direct_rounded_gjk_pairs_keep_physical_witnesses_in_either_order() {
        let [block, cylinder] = box_and_cylinder();
        let sphere = Primitive::Sphere(crate::geometry::Sphere::new(0.25).unwrap());
        let capsule = Primitive::Capsule(crate::geometry::Capsule::new(0.25, 0.5).unwrap());
        for (base, height, shape, extent) in [
            (block, 0.1875, sphere, 0.25),
            (cylinder, 0.25, sphere, 0.25),
            (cylinder, 0.25, capsule, 0.5),
        ] {
            for reverse in [false, true] {
                let mut pair = [base, shape];
                let mut frames = [
                    Frame::IDENTITY,
                    Frame::new(Vec3::Z * (height + extent - 1. / 64.), Quat::IDENTITY),
                ];
                let mut envelopes = [1. / 64., 1. / 128.];
                let mut margins = [1. / 32., 0.25];
                if reverse {
                    pair.reverse();
                    frames.reverse();
                    envelopes.reverse();
                    margins.reverse();
                }
                let mut cache = ContactManifold::default();
                let query = |cache: &mut ContactManifold| {
                    pair[0]
                        .scalar_direct(pair[1], frames, envelopes, margins, cache)
                        .unwrap()
                };
                let hits = query(&mut cache);
                assert_eq!(hits.len(), 1);
                let hit = hits[0];
                let (p, q, n) = if reverse {
                    (hit.point_b, hit.point_a, -hit.normal)
                } else {
                    (hit.point_a, hit.point_b, hit.normal)
                };
                assert!(n.z > 0.99999, "{hit:?}");
                assert!((p.z - height).abs() < 1e-5, "{hit:?}");
                assert!((q.z - height + 1. / 64.).abs() < 1e-5, "{hit:?}");
                assert!((hit.depth + 1. / 64.).abs() < 1e-5, "{hit:?}");
                assert_eq!(query(&mut cache), hits);
                assert_eq!(cache.points().len(), 1);
            }
        }
    }

    #[test]
    fn direct_capsule_cylinder_uses_smaller_safe_margin_for_reporting() {
        let capsule = Primitive::Capsule(crate::geometry::Capsule::new(0.25, 0.5).unwrap());
        let cylinder = box_and_cylinder()[1];
        let mut cache = ContactManifold::default();
        // The cylinder envelope permits a Bullet breaking threshold of
        // 0.0375 m while Chrono reports only gaps smaller than 0.01 m.
        let query = |gap, cache: &mut ContactManifold| {
            cylinder
                .scalar_direct(
                    capsule,
                    [
                        Frame::IDENTITY,
                        Frame::new(Vec3::Z * (0.875 + gap), Quat::IDENTITY),
                    ],
                    [0.125, 0.],
                    [0., 0.25],
                    cache,
                )
                .unwrap()
        };
        assert!(query(1. / 64., &mut cache).is_empty());
        assert_eq!(cache.points().len(), 1);
        let hits = query(1. / 128., &mut cache);
        assert_eq!(hits.len(), 1);
        assert!((hits[0].depth - 0.125 - 1. / 128.).abs() < 1e-5);
        assert!(query(0.1, &mut cache).is_empty());
        assert!(cache.points().is_empty());
    }

    #[test]
    fn rounded_support_and_proxy_envelopes() {
        use crate::geometry::{Capsule, Sphere};
        let sphere = Primitive::Sphere(Sphere::new(0.25).unwrap());
        let capsule = Primitive::Capsule(Capsule::new(0.25, 0.5).unwrap());
        let frame = Frame::new(
            Vec3::X,
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_4),
        );
        let bounds = sphere.scalar_proxy_bounds(frame, 0.125, 0.25).unwrap();
        assert_eq!(bounds.max, Vec3::new(1.375, 0.375, 0.375));
        let bounds = capsule.scalar_proxy_bounds(frame, 0.125, 0.25).unwrap();
        assert_eq!(bounds.max.z, 0.625);
        assert!((bounds.max.y - 0.375 * 2_f64.sqrt()).abs() < 1e-7);
        let (core, margin) = capsule.scalar_core(0.125, 0.25).unwrap();
        assert_eq!(margin, 0.375);
        assert_eq!(core.support(V(0., 1., 0.)).2, 0.25);
        assert_eq!(core.support(V(0., 0., -1.)).2, -0.25);
        assert_eq!(core.support(V(0., 0., -1e-9)).2, 0.25);
    }

    #[test]
    fn scalar_triangle_round_contacts_match_bullet_in_both_orders() {
        use crate::geometry::{Capsule, Sphere};
        use crate::surface::TriangleMesh;
        // mesh-sphere.sh face and mesh-capsule.sh parallel cases. The
        // direction of the initial simplex changes the tied axial witness.
        let mesh = CollisionMesh::new(
            TriangleMesh::new(
                vec![Vec3::ZERO, 2. * Vec3::X, 2. * Vec3::Y],
                vec![[0, 1, 2]],
            )
            .unwrap(),
        )
        .unwrap();
        for mesh_first in [true, false] {
            let pose = Frame::new(
                Vec3::new(0.5, 0.5, 0.2109375),
                Quat::new(0.5, 0.5, 0.5, 0.5),
            );
            let query = |shape| {
                mesh.scalar_query(
                    Frame::IDENTITY,
                    pose,
                    shape,
                    MeshContactOptions {
                        mesh_first: Some(mesh_first),
                        sweep: 1. / 32.,
                        mesh_envelope: 1. / 256.,
                        primitive_envelope: 3. / 256.,
                        rounding: 0.25,
                        primitive_child: None,
                    },
                    &mut 100,
                    None,
                )
                .unwrap()
            };
            let sphere = query(Primitive::Sphere(Sphere::new(0.25).unwrap()));
            assert_eq!(sphere.len(), 1);
            assert!((sphere[0].depth + 0.0703125).abs() < 1e-6);
            assert!((sphere[0].point_a - Vec3::new(0.5, 0.5, 1. / 32.)).norm() < 1e-6);
            let capsule = query(Primitive::Capsule(Capsule::new(0.25, 0.5).unwrap()));
            assert_eq!(capsule.len(), 1);
            assert_eq!(capsule[0].depth, -0.0703125);
            let x = if mesh_first { 0.75 } else { 0.5999999631334234 };
            assert!((capsule[0].point_a.x - x).abs() < 1e-13, "{capsule:?}");
        }
    }

    #[test]
    fn scalar_box_follows_square_fan_tree_order() {
        use crate::surface::TriangleMesh;
        let center = Vec3::new(0.5, 0.5, 0.);
        let query = |mesh: &CollisionMesh, remaining: &mut usize| {
            mesh.scalar_query(
                Frame::IDENTITY,
                Frame::new(
                    center + (0.1875 + 1. / 32. - 1. / 512.) * Vec3::Z,
                    Quat::IDENTITY,
                ),
                box_and_cylinder()[0],
                MeshContactOptions {
                    sweep: 0.03125,
                    mesh_first: Some(false),
                    ..Default::default()
                },
                remaining,
                None,
            )
        };
        let (x, y) = (Vec3::X, Vec3::Y);
        let directions = [-y, x, y, -x];
        // Moving the fan center slightly changes which branch owns face 1.
        for (offset, order) in [(0., [3, 2, 1, 0]), (1. / 32., [1, 3, 2, 0])] {
            let vertices = vec![Vec3::ZERO, x, y, x + y, center + offset * x];
            let faces = vec![[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]];
            let mut mesh = CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap();
            let hits = query(&mesh, &mut 100).unwrap();
            assert_eq!(hits.len(), 4);
            for (hit, id) in hits.iter().zip(order) {
                assert!((hit.point_a - center).dot(directions[id]) > 0.);
            }
            let mut budget = 1;
            assert!(query(&mesh, &mut budget).is_none());
            assert_eq!(budget, 0);
            // Exercise the defensive guard even though surface import rejects empty meshes.
            std::sync::Arc::get_mut(&mut mesh.0).unwrap().faces.clear();
            assert!(query(&mesh, &mut budget).unwrap().is_empty());
        }
    }

    #[test]
    fn skipped_compound_child_refreshes_until_world_separation() {
        // A tilted sheet permits a gap along its normal while its world
        // bounds still overlap the primitive. The far child never runs.
        let mesh = CollisionMesh::new(
            crate::surface::TriangleMesh::new(
                vec![
                    Vec3::new(-2., -2., 0.),
                    Vec3::new(2., -2., 0.),
                    4. * Vec3::Y,
                    10. * Vec3::X,
                    11. * Vec3::X,
                    10. * Vec3::X + Vec3::Y,
                ],
                vec![[0, 1, 2], [3, 4, 5]],
            )
            .unwrap(),
        )
        .unwrap();
        let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_4);
        for cylinder in [false, true] {
            let query = |height: f64, history: &mut ChildHistory, budget: &mut usize| {
                mesh.scalar_query(
                    Frame::new(Vec3::ZERO, rotation),
                    Frame::new(rotation.rotate(height * Vec3::Z), rotation),
                    if cylinder {
                        Primitive::Cylinder(crate::geometry::Cylinder::new(0.25, 0.5).unwrap())
                    } else {
                        Primitive::Cuboid(
                            crate::geometry::Cuboid::new(Vec3::new(0.5, 0.5, 0.5)).unwrap(),
                        )
                    },
                    MeshContactOptions {
                        sweep: 0.0625,
                        rounding: 0.0625,
                        mesh_first: Some(false),
                        ..Default::default()
                    },
                    budget,
                    Some((history, &mut Vec::new())),
                )
            };
            let mut history = ChildHistory::default();
            let first = query(0.30, &mut history, &mut 100).unwrap();
            assert_eq!(first.len(), 1);
            assert!(first[0].depth < 0.);
            let saved = history.clone();
            // A second, still valid contact would survive a normal update.
            // Chrono clears all old points before processing a visited face.
            let mut extra = history.single[0].1.points()[0];
            extra.point.local_a += Vec3::X * 0.125;
            extra.point.local_b += Vec3::X * 0.125;
            history.single[0].1.insert(extra, 0.).unwrap();
            assert_eq!(query(0.30, &mut history, &mut 100).unwrap(), first);
            assert_eq!(history, saved);
            assert!(query(0.32, &mut history, &mut 0).is_none());
            assert_eq!(history, saved);

            // A cold query at the same pose misses the child entirely.
            let mut cold = ChildHistory::default();
            assert!(query(0.32, &mut cold, &mut 100).unwrap().is_empty());
            assert!(cold.single.is_empty());
            let retained = query(0.32, &mut history, &mut 100).unwrap();
            assert_eq!(retained.len(), 1);
            assert!((retained[0].depth - first[0].depth - 0.02).abs() < 1e-5);
            assert_eq!(
                history.single[0].1.points()[0].point,
                saved.single[0].1.points()[0].point
            );

            // Moving beyond the threshold drops the point but keeps the slot.
            assert!(query(0.4, &mut history, &mut 100).unwrap().is_empty());
            assert_eq!(history.single, [(0, ContactManifold::default())]);
            assert!(query(8., &mut history, &mut 100).unwrap().is_empty());
            assert!(history.single.is_empty());
        }
    }

    #[test]
    fn rotated_child_needs_both_local_and_world_bounds() {
        // A broad triangle and a small box, separated along the plane normal.
        // At 45 degrees the projection onto every coordinate axis overlaps.
        for plane_in_world in [false, true] {
            let rotation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_4);
            let mesh = Transform::new(Frame::new(Vec3::new(1., 2., 3.), rotation)).unwrap();
            let mut triangle = [V(-2., -2., 0.), V(2., -2., 0.), V(0., 2., 0.)];
            let mut primitive = Transform::new(Frame::IDENTITY).unwrap();
            let offset = V(0., 0., 0.5);
            if plane_in_world {
                triangle = triangle.map(|p| mesh.inverse_rotate(p));
                primitive.origin = mesh.origin + offset;
            } else {
                primitive.origin = mesh.apply(offset);
            }
            let half = V(0.1, 0.2, 0.1);
            let local = Bounds::primitive(&mesh.inverse_product(&primitive), half);
            let world = Bounds::primitive(&primitive, half);
            let vertices = triangle.map(|v| mesh.apply(v));
            assert_eq!(local.overlaps_triangle(triangle, 0., 0.), plane_in_world);
            assert_eq!(world.overlaps_triangle(vertices, 0., 0.), !plane_in_world);
            assert!(local.overlaps_triangle(triangle, 0.1, 0.4));
            assert!(world.overlaps_triangle(vertices, 0.1, 0.4));
        }
    }
}
