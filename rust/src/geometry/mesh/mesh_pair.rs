//! Connected triangle pair tests from ChCollisionAlgorithmsBullet.cpp.
//! Each vertex and undirected edge belongs to its first triangle, with
//! the neighboring triangle's opposite vertex defining the edge's wing.
use super::{checked_frame, patch, Aabb, CollisionMesh, Contact, Frame, Vec3};
use crate::geometry::{
    scalar::{Transform, V},
    CachedContact, ChildHistory, ContactManifold, ManifoldPoint, RigidPairHits,
    RigidTriangleHistory, RigidXyzHistory,
};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

mod compound;
pub(super) use compound::RayIndex;
pub(super) use compound::{query_bounds, slots_for_bounds, Faces, Leaves};
mod dispatcher;
mod local;
mod rotation;
mod translation;
mod xyz_order;

const EDGE_TOL: f64 = 1e-3;

type BodyHits = Vec<([usize; 3], Contact)>;
/// Two children and the index of their contacts in the history, None for a new narrow phase.
pub(super) type PairSlot = ((usize, usize), Option<usize>);
type IndexedHits = Vec<([usize; 2], Contact)>;

fn edge(a: usize, b: usize) -> [usize; 2] {
    [a.min(b), a.max(b)]
}

struct Wing {
    tangent: Vec3,
    limit: f64,
}

struct Face {
    points: [Vec3; 3],
    normal: Vec3,
    area2: f64,
    owns: [bool; 3],
    wings: [Option<Wing>; 3],
    bounds: Aabb,
}

fn prepare(mesh: &CollisionMesh, vertices: &[Vec3]) -> Option<Vec<Face>> {
    let mut owners = BTreeMap::new();
    for (index, ids) in mesh.faces().iter().enumerate() {
        for i in 0..3 {
            let key = edge(ids[i], ids[(i + 1) % 3]);
            let (first, opposite) = owners.entry(key).or_insert((index, None));
            if *first != index && opposite.is_none() {
                *opposite = Some(ids[(i + 2) % 3]);
            }
        }
    }
    let mut faces = Vec::with_capacity(mesh.faces().len());
    for (index, &ids) in mesh.faces().iter().enumerate() {
        let points = ids.map(|i| vertices[i]);
        let mut bounds = Aabb::default();
        for p in points {
            bounds.include(p);
        }
        let n = (points[1] - points[0]).cross(points[2] - points[0]);
        let area2 = n.norm();
        if !area2.is_normal() {
            return None;
        }
        let normal = n / area2;
        let mut wings = [None, None, None];
        for i in 0..3 {
            let j = (i + 1) % 3;
            let (first, opposite) = owners[&edge(ids[i], ids[j])];
            if first != index {
                continue;
            }
            let tangent = (points[j] - points[i]).cross(normal).normalized();
            let wing = opposite.map_or(-tangent, |id| vertices[id] - points[i]);
            let beta = wing.dot(tangent).atan2(wing.dot(normal)).rem_euclid(TAU);
            if !beta.is_finite() {
                return None;
            }
            let limit = beta - (FRAC_PI_2 + EDGE_TOL);
            if limit > 0. {
                wings[i] = Some(Wing { tangent, limit });
            }
        }
        faces.push(Face {
            points,
            normal,
            area2,
            owns: ids.map(|id| mesh.vertex_faces(id)[0] == index),
            wings,
            bounds,
        });
    }
    Some(faces)
}

impl Face {
    // ChUtilsGeometry::PointTrianglePlaneDistance tests these rounded
    // barycentric coordinates without a tolerance. A projected vertex
    // one ulp past an edge can otherwise add a second manifold point.
    fn scalar_contains(&self, p: Vec3) -> bool {
        let [u, v] = crate::geometry::triangle_uv(self.points, p);
        u >= 0. && v >= 0. && u + v <= 1.
    }

    fn contains(&self, p: Vec3) -> bool {
        (0..3).all(|i| {
            let a = self.points[i];
            let b = self.points[(i + 1) % 3];
            let side = (b - a).cross(p - a).dot(self.normal);
            side.is_finite() && side >= -16. * f64::EPSILON * self.area2
        })
    }
}

// cbtPersistentManifold::sortCachedPoints. Favor the widest spread
// of the retained contacts while protecting a strictly deeper point.
// Strict comparisons retain Bullet's first-slot tie break.
fn replacement(cache: &[Contact], new: &Contact) -> usize {
    let mut deepest = None;
    let mut depth = new.depth;
    for (i, old) in cache.iter().enumerate() {
        if old.depth < depth {
            deepest = Some(i);
            depth = old.depth;
        }
    }
    let mut slot = 0;
    let mut score = 0.;
    for (i, [j, k, l]) in [[1, 2, 3], [0, 2, 3], [0, 1, 3], [0, 1, 2]]
        .into_iter()
        .enumerate()
    {
        if Some(i) == deepest {
            continue;
        }
        let area = (new.point_a - cache[j].point_a).cross(cache[l].point_a - cache[k].point_a);
        let squared = area.dot(area);
        if squared > score {
            score = squared;
            slot = i;
        }
    }
    slot
}

// Connected triangles use double vertices with the individual entries of
// Bullet's scalar world transform widened before matrix multiplication.
fn world_faces(mesh: &CollisionMesh, frame: Frame) -> Option<Vec<Face>> {
    let transform = Transform::new(frame)?;
    let [x, y, z] = transform.rows.map(V::widened);
    let vertices: Vec<_> = mesh
        .vertices()
        .iter()
        .map(|&v| transform.origin.widened() + Vec3::new(x.dot(v), y.dot(v), z.dot(v)))
        .collect();
    prepare(mesh, &vertices)
}

/// The children of two compounds that `cbtCompoundCompoundCollisionAlgorithm` keeps, in the order of its pair cache.
/// None asks for a new narrow phase, an index refers to a pair of `previous` that the trees skipped.
pub(super) fn pair_slots(
    a: &impl Leaves,
    b: &impl Leaves,
    frames: [Frame; 2],
    previous: &[((usize, usize), ContactManifold)],
    remaining: &mut usize,
) -> Option<Vec<PairSlot>> {
    dispatcher::slots(a, b, frames, previous, remaining, None)
}

/// `cbtCompoundShape::getAabb` for the box `local` of its children.
pub(super) fn compound_bounds(local: Aabb, object: &Transform, margin: f32) -> Option<Aabb> {
    local::transformed_with_margin(local, object, margin)
}

/// The world faces of a mesh, prepared for [face_pair].
pub(super) struct WorldFaces(Vec<Face>);

impl WorldFaces {
    pub(super) fn new(mesh: &CollisionMesh, frame: Frame) -> Option<Self> {
        world_faces(mesh, frame).map(Self)
    }
}

/// `cbtCEtriangleShapeCollisionAlgorithm::processCollision` for one face of each surface: fill `manifold` again. The radii
/// include the envelopes, and `threshold` is the breaking distance of the manifold.
pub(super) fn face_pair(
    [(first, i), (second, j)]: [(&WorldFaces, usize); 2],
    frames: [Frame; 2],
    radii: [f64; 2],
    threshold: f32,
    remaining: &mut usize,
    manifold: &mut ContactManifold,
) -> Option<()> {
    let mut pair = Contacts::new(radii[0], radii[1]);
    pair.scalar = Some(ScalarPair {
        frames,
        threshold,
        margin: radii[0] + radii[1],
        manifold: ContactManifold::default(),
    });
    pair.process(
        first.0.get(i)?,
        second.0.get(j)?,
        frames[0],
        remaining,
        &mut Vec::new(),
    )?;
    *manifold = pair.scalar?.manifold;
    Some(())
}

fn valid_margin(margin: &[f64; 2]) -> bool {
    margin.iter().all(|&x| x >= 0. && (x as f32).is_finite())
}

struct ScalarPair {
    frames: [Frame; 2],
    threshold: f32,
    margin: f64,
    manifold: ContactManifold,
}

impl ScalarPair {
    fn new(frames: [Frame; 2], min_sweep: f64, margin: f64) -> Option<Self> {
        let threshold = 0.3 * min_sweep as f32;
        if !(threshold * threshold).is_finite() || !margin.is_finite() {
            return None;
        }
        Some(Self {
            frames,
            threshold,
            margin,
            manifold: ContactManifold::default(),
        })
    }

    // _add_contact narrows the unswept B witness before offsetting it.
    // Bullet reconstructs A from B and the scalar gap, not from vertex A.
    fn insert(&mut self, a: Vec3, b: Vec3, offset_b: f64, depth: f64, inside: bool) -> Option<()> {
        let delta = a - b;
        let length = delta.norm_squared().sqrt();
        let normal = V::narrow(if length < f64::MIN_POSITIVE {
            Vec3::X
        } else {
            delta * length.recip()
        });
        let normal = if inside { -normal } else { normal };
        let pb = V::narrow(b) + normal * offset_b as f32;
        let distance = depth as f32;
        let pa = pb + normal * distance;
        let [fa, fb] = self.frames;
        let point =
            ManifoldPoint::from_world(fa, fb, pa.widened(), pb.widened(), normal.widened())?;
        self.manifold.insert(
            CachedContact {
                point,
                distance: distance.into(),
            },
            self.threshold * self.threshold,
        )
    }

    fn report(&mut self, hits: &mut Vec<Contact>) -> Option<()> {
        let [a, b] = self.frames;
        let threshold = self.threshold.into();
        for (normal_on_b, hit) in self.manifold.report_pair(a, b, threshold, self.margin)? {
            let n = -normal_on_b;
            hits.push(Contact {
                point_a: hit.point_a,
                point_b: hit.point_b,
                normal: n * n.norm_squared().sqrt().recip(),
                depth: hit.distance,
                effective_radius:
                    crate::collision::CollisionInfo::default_effective_curvature_radius(),
            });
        }
        Some(())
    }
}

struct Contacts {
    radius: f64,
    other_radius: f64,
    /// `min_allowed_dist`: the bare triangles of a pair are farther apart than this, m.
    floor: f64,
    cache: Vec<Contact>,
    scalar: Option<ScalarPair>,
}

impl Contacts {
    fn process(
        &mut self,
        a: &Face,
        b: &Face,
        frame: Frame,
        remaining: &mut usize,
        hits: &mut Vec<Contact>,
    ) -> Option<()> {
        if let Some(scalar) = &mut self.scalar {
            scalar.manifold.clear();
        }
        self.vertex_face(a, b, false)?;
        self.vertex_face(b, a, true)?;
        self.edge_edge(a, b)?;
        // Separate pairs may contribute identical seam contacts.
        if let Some(scalar) = &mut self.scalar {
            scalar.report(hits)?;
        }
        if hits.len() + self.cache.len() > CollisionMesh::MAX_ELEMENTS {
            *remaining = 0;
            return None;
        }
        for hit in self.cache.drain(..) {
            hits.push(patch::to_world(hit, frame)?);
        }
        Some(())
    }

    fn new(radius: f64, other_radius: f64) -> Self {
        Self {
            radius,
            other_radius,
            floor: 0.,
            cache: Vec::with_capacity(4),
            scalar: None,
        }
    }

    fn push(&mut self, a: Vec3, b: Vec3, normal: Vec3, distance: f64) -> Option<()> {
        if let Some(scalar) = &mut self.scalar {
            return scalar.insert(
                a,
                b,
                self.other_radius,
                distance - (self.radius + self.other_radius),
                distance < 0.,
            );
        }
        let new = Contact {
            normal,
            point_a: a + normal * self.radius,
            point_b: b - normal * self.other_radius,
            depth: distance - (self.radius + self.other_radius),
            // Default radius of ChCollisionInfo in the Bullet backend.
            effective_radius: crate::collision::CollisionInfo::default_effective_curvature_radius(),
        };
        if !new.point_a.is_finite() || !new.point_b.is_finite() || !new.depth.is_finite() {
            return None;
        }

        // cbtPersistentManifold::getCacheEntry compares swept witnesses
        // in local coordinates of A. No merging at a zero threshold.
        let threshold = 0.3 * self.radius.min(self.other_radius);
        let mut nearest = threshold * threshold;
        let mut slot = None;
        for (i, old) in self.cache.iter().enumerate() {
            let delta = old.point_a - new.point_a;
            let squared = delta.dot(delta);
            if squared < nearest {
                nearest = squared;
                slot = Some(i);
            }
        }
        if let Some(i) = slot {
            self.cache[i] = new;
        } else if self.cache.len() == 4 {
            let i = replacement(&self.cache, &new);
            self.cache[i] = new;
        } else {
            self.cache.push(new);
        }
        Some(())
    }

    fn vertex_face(&mut self, source: &Face, target: &Face, flip: bool) -> Option<()> {
        if target.area2 < 1e-10 {
            return Some(());
        }
        for i in 0..3 {
            if !source.owns[i] {
                continue;
            }
            let p = source.points[i];
            let n = target.normal;
            let distance = (p - target.points[0]).dot(n);
            if distance > self.floor && distance < self.radius + self.other_radius {
                let plane = p - n * distance;
                let inside = if self.scalar.is_some() {
                    target.scalar_contains(plane)
                } else {
                    target.contains(plane)
                };
                if inside {
                    if flip {
                        self.push(plane, p, n, distance)?;
                    } else {
                        self.push(p, plane, -n, distance)?;
                    }
                }
            }
        }
        Some(())
    }

    fn edge_edge(&mut self, a: &Face, b: &Face) -> Option<()> {
        for (i, wa) in a.wings.iter().enumerate() {
            let Some(wa) = wa else { continue };
            let x = a.points[(i + 1) % 3] - a.points[i];
            for (j, wb) in b.wings.iter().enumerate() {
                let Some(wb) = wb else { continue };
                let y = b.points[(j + 1) % 3] - b.points[j];
                let delta = b.points[j] - a.points[i];
                if let Some(scalar) = &mut self.scalar {
                    let Some((u, v)) = edge_parameters(x, y, -delta) else {
                        continue;
                    };
                    let pa = a.points[i] + x * u;
                    let pb = b.points[j] + y * v;
                    let d = pb - pa;
                    let distance = d.norm_squared().sqrt();
                    let outside = wa.accepts(d, a.normal) && wb.accepts(-d, b.normal);
                    let gap = if outside {
                        distance
                    } else if wa.inside(d, a.normal, 0.) && wb.inside(-d, b.normal, EDGE_TOL) {
                        -distance
                    } else {
                        continue;
                    };
                    let sum = self.radius + self.other_radius;
                    if gap > self.floor && gap < sum {
                        scalar.insert(pa, pb, self.other_radius, gap - sum, gap < 0.)?;
                    }
                    continue;
                }
                // ClosestLinesPoints with cross products to avoid subtraction
                // of nearly equal squared lengths for near-parallel edges.
                let cross = x.cross(y);
                let denom = cross.dot(cross);
                if denom < 1e-20 {
                    continue;
                }
                if !denom.is_finite() {
                    return None;
                }
                let u = delta.cross(y).dot(cross) / denom;
                let v = delta.cross(x).dot(cross) / denom;
                if !(0. ..=1.).contains(&u) || !(0. ..=1.).contains(&v) {
                    continue;
                }
                let axis = cross / denom.sqrt();
                let signed = delta.dot(axis);
                let distance = signed.abs();
                if distance == 0. || distance >= self.radius + self.other_radius {
                    continue;
                }
                let normal = axis * signed.signum();
                if wa.accepts(normal, a.normal) && wb.accepts(-normal, b.normal) {
                    self.push(a.points[i] + x * u, b.points[j] + y * v, normal, distance)?;
                }
            }
        }
        Some(())
    }
}

// Match ChUtilsGeometry::ClosestLinesPoints in scalar mode. The two
// reconstructed witnesses determine Bullet's normal. Reordering the dot
// products can change the friction solve even for perpendicular edges.
fn edge_parameters(x: Vec3, y: Vec3, offset: Vec3) -> Option<(f64, f64)> {
    const EPS: f64 = 1e-20;
    let short = |d: Vec3| d.x.abs() < EPS && d.y.abs() < EPS && d.z.abs() < EPS;
    if short(x) || short(y) {
        return None;
    }
    let oy = offset.dot(y);
    let yx = y.dot(x);
    let ox = offset.dot(x);
    let yy = y.dot(y);
    let xx = x.dot(x);
    let denom = xx * yy - yx * yx;
    if denom.abs() < EPS {
        return None;
    }
    let u = (oy * yx - ox * yy) / denom;
    let v = (oy + yx * u) / yy;
    ((0. ..=1.).contains(&u) && (0. ..=1.).contains(&v)).then_some((u, v))
}

impl Wing {
    fn accepts(&self, direction: Vec3, normal: Vec3) -> bool {
        let mut alpha = direction.dot(self.tangent).atan2(direction.dot(normal));
        if alpha < -EDGE_TOL {
            alpha += TAU;
        }
        alpha < self.limit
    }

    /// Whether `direction` enters the solid side of the edge, within `slack` rad.
    fn inside(&self, direction: Vec3, normal: Vec3, slack: f64) -> bool {
        let mut alpha = direction.dot(self.tangent).atan2(direction.dot(normal));
        if alpha < -EDGE_TOL {
            alpha += TAU;
        }
        // limit = beta - pi/2 - EDGE_TOL.
        alpha > PI - EDGE_TOL && alpha < self.limit + PI + EDGE_TOL + slack
    }
}

// Each step may share the same allowance across several body pairs.
// A rejected budget charge leaves zero, including on 32-bit Wasm.
fn charge(remaining: &mut usize, amount: usize) -> Option<()> {
    let result = remaining.checked_sub(amount);
    *remaining = result.unwrap_or(0);
    result.map(|_| ())
}

// Flat pre-order AABB hierarchy on B. Contiguous subtrees let the
// stackless query skip a disjoint node or accept a whole contained one.
struct Node {
    bounds: Aabb,
    range: std::ops::Range<usize>,
    next: usize,
}

struct Tree {
    nodes: Vec<Node>,
    ids: Vec<usize>,
}

impl Tree {
    fn build(faces: &[Face], remaining: &mut usize) -> Option<Self> {
        Self::from_bounds(faces.len(), |i| faces[i].bounds, remaining)
    }

    fn from_bounds(
        count: usize,
        bounds_at: impl Fn(usize) -> Aabb + Copy,
        remaining: &mut usize,
    ) -> Option<Self> {
        let mut tree = Self {
            nodes: Vec::new(),
            ids: (0..count).collect(),
        };
        tree.split(bounds_at, 0..count, remaining)?;
        Some(tree)
    }

    fn split(
        &mut self,
        bounds_at: impl Fn(usize) -> Aabb + Copy,
        range: std::ops::Range<usize>,
        remaining: &mut usize,
    ) -> Option<()> {
        charge(remaining, range.len())?;
        let mut bounds = Aabb::default();
        let mut centers = Aabb::default();
        for &id in &self.ids[range.clone()] {
            bounds = bounds.union(bounds_at(id));
            centers.include(bounds_at(id).center());
        }
        let index = self.nodes.len();
        self.nodes.push(Node {
            bounds,
            range: range.clone(),
            next: index + 1,
        });
        if range.len() > 8 {
            let spread = centers.size();
            let key = |id: usize| {
                let c = bounds_at(id).center();
                if spread.x >= spread.y.max(spread.z) {
                    c.x
                } else if spread.y >= spread.z {
                    c.y
                } else {
                    c.z
                }
            };
            let half = range.len() / 2;
            self.ids[range.clone()]
                .select_nth_unstable_by(half, |&a, &b| key(a).total_cmp(&key(b)).then(a.cmp(&b)));
            let mid = range.start + half;
            self.split(bounds_at, range.start..mid, remaining)?;
            self.split(bounds_at, mid..range.end, remaining)?;
            self.nodes[index].next = self.nodes.len();
        }
        Some(())
    }

    // Return node tests plus candidate face tests. Bound the sum before
    // running any narrow phase on pathologically dense inputs.
    fn query(&self, region: Aabb, mut visit: impl FnMut(&[usize])) -> usize {
        let mut i = 0;
        let mut work = 0;
        while i < self.nodes.len() {
            let node = &self.nodes[i];
            work += 1;
            if !region.overlaps(node.bounds) {
                i = node.next;
            } else if node.next == i + 1
                || (region.contains(node.bounds.min) && region.contains(node.bounds.max))
            {
                work += node.range.len();
                visit(&self.ids[node.range.clone()]);
                i = node.next;
            } else {
                i += 1;
            }
        }
        work
    }
}

// cbtChTriangleShape::getAabb narrows local vertices *before* the
// transform. The narrow phase instead uses the full precision vertices.
fn face_bounds(
    mesh: &CollisionMesh,
    id: usize,
    transform: &Transform,
    [e, r]: [f32; 2],
) -> Option<Aabb> {
    let envelope = V(e, e, e);
    let sweep = V(r, r, r);
    let mut bound = Aabb::default();
    for &vertex in &mesh.faces()[id] {
        let point = transform.world(mesh.vertices()[vertex]);
        let min = (point - envelope - sweep).widened();
        let max = (point + envelope + sweep).widened();
        if !min.is_finite() || !max.is_finite() {
            return None;
        }
        bound.include(min);
        bound.include(max);
    }
    Some(bound)
}

impl CollisionMesh {
    pub(crate) fn scalar_proxy_bounds(
        &self,
        frame: Frame,
        envelope: f32,
        sweep: f32,
    ) -> Option<Aabb> {
        let margins = [envelope, sweep];
        let transform = Transform::new(frame)?;
        if self.faces().len() == 1 {
            return face_bounds(self, 0, &transform, margins);
        }
        if let Some(bounds) = self.cached_ray_bounds(margins) {
            return local::transformed_with_margin(bounds, &transform, envelope + sweep);
        }
        // Bullet rotates the compound's local bounding box as a unit.
        let identity = Transform::new(Frame::IDENTITY)?;
        let mut bounds = Aabb::default();
        for id in 0..self.faces().len() {
            bounds = bounds.union(face_bounds(self, id, &identity, margins)?);
        }
        // InjectTriangleProxy sets the compound margin to envelope plus sweep.
        local::transformed_with_margin(bounds, &transform, envelope + sweep)
    }
}

fn child_bounds(mesh: &CollisionMesh, frame: Frame, margins: [f32; 2]) -> Option<[Aabb; 2]> {
    let transform = Transform::new(frame)?;
    Some([
        face_bounds(mesh, 0, &transform, margins)?,
        face_bounds(mesh, 1, &transform, margins)?,
    ])
}

// For two leaves per tree, MycollideTT's stack pops 11, 01, 10, 00.
// Bullet allocates a manifold even for an empty narrow-phase result.
// It adds new pairs first, then releases stale slots in prior cache order.
fn child_order(old: &[u8], a: [Aabb; 2], b: [Aabb; 2], visited: [bool; 4]) -> Option<Vec<u8>> {
    if old.len() > 4
        || old
            .iter()
            .enumerate()
            .any(|(i, &id)| id >= 4 || old[..i].contains(&id))
    {
        return None;
    }
    let mut order = Vec::with_capacity(4);
    order.extend_from_slice(old);
    let overlaps = |id: u8| {
        let x = a[usize::from(id / 2)];
        let y = b[usize::from(id % 2)];
        // Bullet's test includes touching bounds on both sides.
        x.min.x <= y.max.x
            && y.min.x <= x.max.x
            && x.min.y <= y.max.y
            && y.min.y <= x.max.y
            && x.min.z <= y.max.z
            && y.min.z <= x.max.z
    };
    for id in [3, 1, 2, 0] {
        if visited[usize::from(id)] && overlaps(id) && !order.contains(&id) {
            order.push(id);
        }
    }
    for &id in old {
        if !overlaps(id) {
            order.swap_remove(order.iter().position(|&item| item == id)?);
        }
    }
    Some(order)
}

fn visit_candidates(
    first: &[Face],
    second: &[Face],
    reach: f64,
    remaining: &mut usize,
    mut visit: impl FnMut(usize, usize, &mut usize) -> Option<()>,
) -> Option<()> {
    let margin = Vec3::new(reach, reach, reach);
    // Direct scanning costs less for small inputs. Keep the tree on B
    // for large queries so we never transpose Bullet's local-A cache.
    let tree = if first.len() <= 8 || second.len() <= 8 {
        charge(remaining, first.len() * second.len())?;
        None
    } else {
        let tree = Tree::build(second, remaining)?;
        for a in first {
            charge(remaining, tree.query(a.bounds.inflate(margin), |_| {}))?;
        }
        Some(tree)
    };
    let mut candidates = Vec::new();
    for (index, a) in first.iter().enumerate() {
        let expanded = a.bounds.inflate(margin);
        candidates.clear();
        if let Some(tree) = &tree {
            tree.query(expanded, |ids| {
                candidates.extend(
                    ids.iter()
                        .copied()
                        .filter(|&i| expanded.overlaps(second[i].bounds)),
                )
            });
            // Restore the former nested-loop order regardless of split
            // axis and traversal, including coincident seam witnesses.
            candidates.sort_unstable();
        } else {
            candidates.extend((0..second.len()).filter(|&i| expanded.overlaps(second[i].bounds)));
        }
        for &i in &candidates {
            visit(index, i, remaining)?;
        }
    }
    Some(())
}

impl CollisionMesh {
    /// Local contacts between nonadjacent triangles of this mesh. Both
    /// triangles use the same sweep radius. Face pairs are in ascending
    /// index order and each pair may contribute up to four contacts.
    /// Sharing even one vertex index excludes a pair, as in Chrono's
    /// connected triangle algorithm. [Self::new] welds exact duplicates.
    ///
    /// This is a geometric query only. It does not apply forces. The
    /// work and output limits are the same as for [Self::mesh_contacts].
    pub fn self_contacts(&self, radius: f64) -> Option<Vec<([usize; 2], Contact)>> {
        self.indexed_contacts(None, radius, radius, false)
    }

    /// Contacts of world-space meshes. Equal vertex IDs across distinct
    /// meshes are unrelated. A missing second mesh selects self-contact.
    pub(crate) fn indexed_contacts(
        &self,
        other: Option<&Self>,
        radius: f64,
        other_radius: f64,
        scalar: bool,
    ) -> Option<Vec<([usize; 2], Contact)>> {
        let mut remaining = 1 << 24;
        self.indexed_query_at(other, None, radius, other_radius, scalar, &mut remaining)
    }

    /// Charge the caller's shared work budget. A rigid partner supplies
    /// its pose even at identity so scalar contacts use rigid-first order.
    /// Shell pairs and self-contact retain input order.
    pub(crate) fn indexed_query_at(
        &self,
        other: Option<&Self>,
        rigid_frame: Option<Frame>,
        radius: f64,
        other_radius: f64,
        scalar: bool,
        remaining: &mut usize,
    ) -> Option<Vec<([usize; 2], Contact)>> {
        let mut hits = self.indexed_with_margin(
            other,
            rigid_frame,
            [radius, other_radius],
            scalar.then_some([0.; 2]),
            remaining,
        )?;
        // Shell callers report the shell first, even when Bullet processed
        // the rigid triangle first. Only swap after scalar refresh.
        if scalar && rigid_frame.is_some() {
            for (ids, hit) in &mut hits {
                ids.swap(0, 1);
                std::mem::swap(&mut hit.point_a, &mut hit.point_b);
                hit.normal = -hit.normal;
            }
        }
        Some(hits)
    }

    /// A local rigid mesh against world-space ChContactTriangleXYZ
    /// proxies. Sweeps, envelopes and witnesses follow rigid-first order.
    /// Return the padded witnesses and depth. The caller removes envelopes
    /// after scalar refresh, as in ChCollisionSystemBullet::ReportContacts.
    pub(crate) fn rigid_xyz_contacts(
        &self,
        deformable: &Self,
        frame: Frame,
        radii: [f64; 2],
        envelopes: [f64; 2],
    ) -> Option<Vec<([usize; 2], Contact)>> {
        self.rigid_xyz_query(deformable, frame, radii, envelopes, None)
            .map(|(hits, _)| hits)
    }

    /// Preserve each XYZ proxy's compound child slots even on steps when
    /// local bounds skip dispatch but world-space bounds still overlap.
    pub(crate) fn rigid_xyz_contacts_tracked(
        &self,
        deformable: &Self,
        frame: Frame,
        radii: [f64; 2],
        envelopes: [f64; 2],
        history: &RigidXyzHistory,
    ) -> Option<(IndexedHits, RigidXyzHistory)> {
        self.rigid_xyz_query(deformable, frame, radii, envelopes, Some(history))
    }

    fn rigid_xyz_query(
        &self,
        deformable: &Self,
        frame: Frame,
        [rigid, xyz]: [f64; 2],
        envelopes: [f64; 2],
        history: Option<&RigidXyzHistory>,
    ) -> Option<(IndexedHits, RigidXyzHistory)> {
        let (hits, next, _) = deformable.xyz_query(
            &[(self.clone(), frame)],
            [[rigid, envelopes[0]], [xyz, envelopes[1]]],
            history,
            None,
        )?;
        Some((
            hits.into_iter().map(|([_, i, j], h)| ([i, j], h)).collect(),
            next,
        ))
    }

    /// Rigid meshes against this world-space XYZ skin. Rigid proxies
    /// precede the skin and exclude one another by family. Skin pairs
    /// occupy dispatcher slots but emit no solver contacts here.
    /// Padded witnesses follow [body, rigid face, XYZ face] order.
    pub(crate) fn multiple_xyz_contacts(
        &self,
        rigid: &[(CollisionMesh, Frame)],
        radii: [f64; 2],
        envelopes: [f64; 2],
        history: &RigidTriangleHistory,
    ) -> Option<(BodyHits, RigidTriangleHistory)> {
        self.xyz_query(
            rigid,
            (0..=rigid.len()).map(|id| {
                let side = usize::from(id == rigid.len());
                [radii[side], envelopes[side]]
            }),
            Some(history),
            None,
        )
        .map(|(hits, next, _)| (hits, next))
    }

    #[cfg(test)]
    pub(crate) fn multiple_xyz_stack_contacts(
        &self,
        rigid: &[(CollisionMesh, Frame)],
        radii: [f64; 2],
        envelopes: [f64; 2],
        history: &RigidTriangleHistory,
    ) -> Option<(BodyHits, RigidTriangleHistory, RigidPairHits)> {
        let mut margins = vec![[radii[0], envelopes[0]]; rigid.len()];
        margins.push([radii[1], envelopes[1]]);
        self.multiple_xyz_stack_margins(rigid, &margins, history)
    }

    /// Each body supplies [sweep radius, envelope], followed by one shared
    /// XYZ margin or one per face in input order.
    /// Rigid pairs return physical witnesses in ascending body order. XYZ
    /// witnesses still include padding, as in multiple_xyz_contacts.
    pub(crate) fn multiple_xyz_stack_margins(
        &self,
        rigid: &[(CollisionMesh, Frame)],
        margins: &[[f64; 2]],
        history: &RigidTriangleHistory,
    ) -> Option<(BodyHits, RigidTriangleHistory, RigidPairHits)> {
        self.stack_query(rigid, margins, &[], history)
    }

    /// One (family, mask) per rigid body, followed by a shared XYZ filter
    /// or one filter per XYZ face. Skin margins may vary independently.
    pub(crate) fn multiple_xyz_stack_filtered(
        &self,
        rigid: &[(CollisionMesh, Frame)],
        margins: &[[f64; 2]],
        filters: &[(u8, u16)],
        history: &RigidTriangleHistory,
    ) -> Option<(BodyHits, RigidTriangleHistory, RigidPairHits)> {
        if (filters.len() != rigid.len() + 1 && filters.len() != rigid.len() + self.faces().len())
            || filters
                .iter()
                .any(|&(family, mask)| family >= 15 || mask > 0x7fff)
        {
            return None;
        }
        self.stack_query(rigid, margins, filters, history)
    }

    fn stack_query(
        &self,
        rigid: &[(CollisionMesh, Frame)],
        margins: &[[f64; 2]],
        filters: &[(u8, u16)],
        history: &RigidTriangleHistory,
    ) -> Option<(BodyHits, RigidTriangleHistory, RigidPairHits)> {
        if !(1..=256).contains(&rigid.len())
            || (margins.len() != rigid.len() + 1
                && margins.len() != rigid.len() + self.faces().len())
        {
            return None;
        }
        let (bodies, skin) = margins.split_at(rigid.len());
        // Every rigid/skin interface requires at least one swept side.
        if bodies.iter().any(|m| m[0] == 0.) && skin.iter().any(|m| m[0] == 0.) {
            return None;
        }
        self.xyz_query(rigid, margins.iter().copied(), Some(history), Some(filters))
    }

    fn xyz_query(
        &self,
        rigid: &[(CollisionMesh, Frame)],
        surfaces: impl IntoIterator<Item = [f64; 2]>,
        history: Option<&RigidTriangleHistory>,
        stack_filters: Option<&[(u8, u16)]>,
    ) -> Option<(BodyHits, RigidTriangleHistory, RigidPairHits)> {
        let split = rigid.len();
        if split > Self::MAX_ELEMENTS {
            return None;
        }
        // Bullet's proxy bounds use scalar offsets, while the triangle
        // algorithm keeps the original double sweep and adds a scalar
        // envelope. Only the sweep contributes to the inward safe margin.
        let mut margins = Vec::with_capacity(split + 1);
        let mut width = Vec::with_capacity(split + 1);
        for [radius, envelope] in surfaces {
            if !valid_margin(&[radius, envelope]) {
                return None;
            }
            margins.push([envelope as f32, radius as f32]);
            width.push(radius + f64::from(envelope as f32));
        }
        let mut remaining = 1 << 24;
        let mut bounds = Vec::with_capacity(split + self.faces().len());
        for ((mesh, frame), &[ea, ra]) in rigid.iter().zip(&margins) {
            if mesh.faces().is_empty() {
                return None;
            }
            charge(&mut remaining, mesh.vertices().len() + mesh.faces().len())?;
            bounds.push(mesh.scalar_proxy_bounds(*frame, ea, ra)?);
        }
        charge(&mut remaining, self.vertices().len() + self.faces().len())?;
        xyz_order::append_xyz(&mut bounds, self, &margins[split..])?;
        let mut next = RigidTriangleHistory::default();
        if let Some(filters) = stack_filters {
            if filters.is_empty() {
                next.filters.resize(split + 1, (0, 0x7fff));
            } else {
                next.filters.extend_from_slice(filters);
            }
        }
        let (mut dispatch, pairs) = if let Some(h) = history {
            let excluded = if stack_filters.is_some() { 0 } else { split };
            let (d, p) = xyz_order::Dispatch::begin(h, excluded, &next.filters, &bounds)?;
            (Some(d), p)
        } else {
            // Stateless one-body queries visit skin faces in index order.
            (None, (split..bounds.len()).map(|b| (0, b)).collect())
        };

        let skin = world_faces(self, Frame::IDENTITY)?;
        let mut prepared = BTreeMap::new();
        let mut hits = Vec::new();
        let mut bodies = Vec::new();
        let mut local = Vec::with_capacity(4);
        for (a, b) in pairs {
            if a >= split {
                dispatch.as_mut()?.insert((a, b, 0))?;
                continue;
            }
            // A compound precedes a single triangle. Equal shape classes
            // follow registration order, which can change after a rebind.
            let left = rigid[a].0.faces().len() > 1;
            let right = b < split && rigid[b].0.faces().len() > 1;
            let paired = left && right;
            let reverse = left == right && dispatch.as_ref().is_some_and(|d| d.reversed(a, b));
            let swapped = b < split && (reverse || (!left && right));
            let skin_first = b >= split && reverse;
            let prior = history.filter(|_| !dispatch.as_ref().is_some_and(|d| d.rebound(a, b)));
            let (first, second) = if swapped { (b, a) } else { (a, b) };
            for id in [first, second] {
                if id < split {
                    if let std::collections::btree_map::Entry::Vacant(e) = prepared.entry(id) {
                        let (mesh, pose) = &rigid[id];
                        let tree = if mesh.faces().len() > 1 {
                            Some(compound::XyzTree::new(
                                mesh,
                                *pose,
                                margins[id],
                                &mut remaining,
                            )?)
                        } else {
                            None
                        };
                        e.insert((world_faces(mesh, *pose)?, tree));
                    }
                }
            }
            let (faces, tree) = &prepared[&first];
            let frame = rigid[first].1;
            let (other, pose, j, targets, side) = if second < split {
                let (mesh, pose) = &rigid[second];
                (mesh, *pose, 0, &prepared[&second].0, second)
            } else {
                let j = second - split;
                (
                    self,
                    Frame::IDENTITY,
                    j,
                    &skin,
                    second.min(margins.len() - 1),
                )
            };
            let (x, y, frames) = if skin_first {
                (side, first, [pose, frame])
            } else {
                (first, side, [frame, pose])
            };
            let mut pair = Contacts::new(width[x], width[y]);
            pair.scalar = Some(ScalarPair::new(
                frames,
                width[first].min(width[side]),
                f64::from(margins[first][1]) + f64::from(margins[side][1]),
            )?);
            let previous = prior
                .and_then(|h| h.slots.get(&(a, b)))
                .map_or(&[][..], Vec::as_slice);
            let previous_pairs = prior
                .and_then(|h| h.paired.get(&(a, b)))
                .map_or(&[][..], Vec::as_slice);
            let children = if paired {
                dispatcher::slots(
                    &Faces(&rigid[first].0, margins[first]),
                    &Faces(other, margins[side]),
                    [frame, pose],
                    previous_pairs,
                    &mut remaining,
                    Some((dispatch.as_mut()?, (a, b))),
                )?
            } else if let Some(tree) = tree {
                tree.children(
                    other,
                    pose,
                    margins[side],
                    j,
                    bounds[second],
                    (a, b),
                    swapped,
                    previous,
                    dispatch.as_mut(),
                    &mut remaining,
                )?
                .into_iter()
                .map(|(i, k)| ((i, j), k))
                .collect()
            } else {
                if let Some(d) = &mut dispatch {
                    d.insert((a, b, 0))?;
                }
                vec![((0, j), None)]
            };
            for ((i, j), old) in children {
                charge(&mut remaining, 1)?;
                if let Some(k) = old {
                    let scalar = pair.scalar.as_mut()?;
                    scalar.manifold = if paired {
                        &previous_pairs[k].1
                    } else {
                        &previous[k].1
                    }
                    .clone();
                    scalar.report(&mut local)?;
                } else if skin_first {
                    pair.process(&targets[j], &faces[i], pose, &mut remaining, &mut local)?;
                    for hit in &mut local {
                        std::mem::swap(&mut hit.point_a, &mut hit.point_b);
                        hit.normal = -hit.normal;
                    }
                } else {
                    pair.process(&faces[i], &targets[j], frame, &mut remaining, &mut local)?;
                }
                if history.is_some() && tree.is_some() {
                    let manifold = std::mem::take(&mut pair.scalar.as_mut()?.manifold);
                    if paired {
                        next.paired
                            .entry((a, b))
                            .or_default()
                            .push(((i, j), manifold));
                    } else {
                        next.slots.entry((a, b)).or_default().push((i, manifold));
                    }
                }
                if hits.len() + bodies.len() + local.len() > Self::MAX_ELEMENTS {
                    return None;
                }
                if second < split {
                    let ea = f64::from(margins[first][0]);
                    let eb = f64::from(margins[second][0]);
                    bodies.extend(local.drain(..).map(|mut hit| {
                        hit.point_a -= hit.normal * ea;
                        hit.point_b += hit.normal * eb;
                        hit.depth += ea + eb;
                        if swapped {
                            std::mem::swap(&mut hit.point_a, &mut hit.point_b);
                            hit.normal = -hit.normal;
                            ([a, b, j, i], hit)
                        } else {
                            ([a, b, i, j], hit)
                        }
                    }));
                } else {
                    hits.extend(local.drain(..).map(|hit| ([a, i, j], hit)));
                }
            }
        }
        if let Some(d) = dispatch {
            d.finish_multiple(&mut next, &mut hits, &mut bodies, split);
        }
        Some((hits, next, bodies))
    }

    /// The mixed dispatcher already selected the skin pairs. Running a
    /// second unfiltered search could exhaust the hit budget on vetoed
    /// pairs, and would lose the registration order after a face rebind.
    pub(crate) fn stack_self_contacts(
        &self,
        history: &RigidTriangleHistory,
        split: usize,
        skin_margins: &[[f64; 2]],
    ) -> Option<IndexedHits> {
        if (skin_margins.len() != 1 && skin_margins.len() != self.faces().len())
            || !skin_margins.iter().all(valid_margin)
        {
            return None;
        }
        let mut hits = Vec::new();
        let mut slots = history
            .order
            .iter()
            .filter(|&&(a, _, _)| a >= split)
            .peekable();
        if slots.peek().is_none() {
            return Some(hits);
        }
        let mut remaining = 1 << 24;
        charge(&mut remaining, self.vertices().len() + self.faces().len())?;
        let faces = world_faces(self, Frame::IDENTITY)?;
        let margin = |id: usize| skin_margins[if skin_margins.len() == 1 { 0 } else { id }];
        let mut pair = Contacts::new(0., 0.);
        let mut local = Vec::with_capacity(4);
        for &(a, b, _) in slots {
            charge(&mut remaining, 1)?;
            let (i, j) = (a - split, b - split);
            if self.faces()[i].iter().any(|v| self.faces()[j].contains(v)) {
                continue;
            }
            let forward = history.proxies.proxy_precedes(a, b);
            let (left, right) = if forward { (i, j) } else { (j, i) };
            let [ra, ea] = margin(left);
            let [rb, eb] = margin(right);
            if ra == 0. && rb == 0. {
                continue;
            }
            pair.radius = ra + f64::from(ea as f32);
            pair.other_radius = rb + f64::from(eb as f32);
            pair.scalar = Some(ScalarPair::new(
                [Frame::IDENTITY; 2],
                pair.radius.min(pair.other_radius),
                f64::from(ra as f32) + f64::from(rb as f32),
            )?);
            pair.process(
                &faces[left],
                &faces[right],
                Frame::IDENTITY,
                &mut remaining,
                &mut local,
            )?;
            if hits.len() + local.len() > Self::MAX_ELEMENTS {
                return None;
            }
            for mut hit in local.drain(..) {
                if !forward {
                    std::mem::swap(&mut hit.point_a, &mut hit.point_b);
                    hit.normal = -hit.normal;
                }
                hits.push(([i, j], hit));
            }
        }
        Some(hits)
    }

    /// XYZ contacts use a positive safe margin. A strictly penetrating
    /// candidate can refresh to coincident scalar witnesses and still
    /// support a load. Shell queries retain their strict zero margin.
    pub(crate) fn indexed_xyz_contacts(
        &self,
        other: Option<&Self>,
        envelopes: [f64; 2],
        radii: [f64; 2],
        proxies: Option<&mut crate::broadphase::TriangleProxies>,
    ) -> Option<Vec<([usize; 2], Contact)>> {
        let mut remaining = 1 << 24;
        // InjectTriangleProxy stores each sweep as a float safe margin. The
        // rounding decides whether coincident points of two triangles touch.
        let margin = f64::from(radii[0] as f32) + f64::from(radii[1] as f32);
        let mut hits = self.indexed_with_margin(
            other,
            None,
            [radii[0] + envelopes[0], radii[1] + envelopes[1]],
            Some([margin, radii[0] + radii[1] - margin]),
            &mut remaining,
        )?;
        if let Some(history) = proxies {
            // Include same-surface pairs in the cache. Their slots affect
            // cleanup even though the query returns only cross-surface hits.
            let transform = Transform::new(Frame::IDENTITY)?;
            let mut bounds = Vec::new();
            for (side, mesh) in [self, other?].into_iter().enumerate() {
                let margins = [envelopes[side] as f32, radii[side] as f32];
                for id in 0..mesh.faces().len() {
                    bounds.push(face_bounds(mesh, id, &transform, margins)?);
                }
            }
            let order = history.advance(&bounds)?;
            let split = self.faces().len();
            let ranks: BTreeMap<_, _> = order
                .iter()
                .enumerate()
                .filter(|&(_, &(a, b))| a < split && b >= split)
                .map(|(rank, &(a, b))| ([a, b - split], rank))
                .collect();
            hits.retain(|(pair, _)| ranks.contains_key(pair));
            hits.sort_by_key(|(pair, _)| ranks[pair]);
            return Some(hits);
        }
        // On binding, each later proxy discovers the earlier proxies
        // in tree order. Keep manifold slots stable within each pair.
        if hits.windows(2).any(|pair| pair[0].0 != pair[1].0) && self.faces().len() > 1 {
            let ranks = compound::proxy_ranks(
                self,
                [envelopes[0] as f32, radii[0] as f32],
                &mut remaining,
            )?;
            hits.sort_by_key(|&([i, j], _)| (j, ranks[i]));
        }
        Some(hits)
    }

    // Inputs use self/other order. Results follow collision algorithm
    // order, with a scalar rigid partner always first.
    fn indexed_with_margin(
        &self,
        other: Option<&Self>,
        rigid_frame: Option<Frame>,
        [radius, other_radius]: [f64; 2],
        scalar_margin: Option<[f64; 2]>,
        remaining: &mut usize,
    ) -> Option<Vec<([usize; 2], Contact)>> {
        let other_frame = rigid_frame.unwrap_or(Frame::IDENTITY);
        let reverse = scalar_margin.is_some() && rigid_frame.is_some();
        let reach = radius + other_radius;
        if radius < 0. || other_radius < 0. || !reach.is_finite() {
            return None;
        }
        if reach == 0. || (other.is_none() && self.faces().len() < 2) {
            return Some(Vec::new());
        }
        let mut prepare_world = |mesh: &Self, frame: Frame| {
            charge(remaining, mesh.vertices().len() + mesh.faces().len())?;
            if scalar_margin.is_some() {
                world_faces(mesh, frame)
            } else if frame == Frame::IDENTITY {
                prepare(mesh, mesh.vertices())
            } else {
                let vertices = patch::local_vertices(mesh, checked_frame(frame)?, Frame::IDENTITY)?;
                prepare(mesh, &vertices)
            }
        };
        let first = prepare_world(self, Frame::IDENTITY)?;
        let prepared;
        let second = if let Some(mesh) = other {
            prepared = prepare_world(mesh, other_frame)?;
            &prepared
        } else {
            &first
        };
        // Bullet reconstructs the rigid witness from the deformable point
        // and scalar gap. Reversing this calculation changes moment arms.
        let mut pair = if reverse {
            Contacts::new(other_radius, radius)
        } else {
            Contacts::new(radius, other_radius)
        };
        if let Some([margin, floor]) = scalar_margin {
            pair.floor = floor;
            pair.scalar = Some(ScalarPair::new(
                [other_frame, Frame::IDENTITY],
                radius.min(other_radius),
                margin,
            )?);
        }
        let mut hits = Vec::new();
        let mut local = Vec::with_capacity(4);
        visit_candidates(&first, second, reach, remaining, |i, j, budget| {
            if other.is_none()
                && (i >= j || self.faces()[i].iter().any(|v| self.faces()[j].contains(v)))
            {
                return Some(());
            }
            let (ids, a, b) = if reverse {
                ([j, i], &second[j], &first[i])
            } else {
                ([i, j], &first[i], &second[j])
            };
            pair.process(a, b, Frame::IDENTITY, budget, &mut local)?;

            if hits.len() + local.len() > Self::MAX_ELEMENTS {
                *budget = 0;
                return None;
            }
            hits.extend(local.drain(..).map(|hit| (ids, hit)));
            Some(())
        })?;
        Some(hits)
    }
}

impl CollisionMesh {
    /// Chrono connected triangle contacts with nonnegative sphere sweeps.
    /// Face winding is outward. Only positive gaps strictly below the sum
    /// of sweeps qualify. Two unswept meshes therefore return no contacts.
    /// Returns None on invalid input, more than 65536 hits or exhaustion
    /// of the 2^24 work budget for preparation, search and face tests.
    pub fn mesh_contacts(
        &self,
        frame: Frame,
        other: &CollisionMesh,
        other_frame: Frame,
        radius: f64,
        other_radius: f64,
    ) -> Option<Vec<Contact>> {
        let mut remaining = 1 << 24;
        self.mesh_contacts_with_budget(
            frame,
            other,
            other_frame,
            radius,
            other_radius,
            &mut remaining,
        )
    }

    pub(crate) fn mesh_contacts_with_budget(
        &self,
        frame: Frame,
        other: &CollisionMesh,
        other_frame: Frame,
        radius: f64,
        other_radius: f64,
        remaining: &mut usize,
    ) -> Option<Vec<Contact>> {
        self.mesh_pair_query(
            other,
            [frame, other_frame],
            [radius, other_radius],
            None,
            remaining,
            None,
        )
    }

    pub(crate) fn mesh_pair_query(
        &self,
        other: &CollisionMesh,
        frames: [Frame; 2],
        [radius, other_radius]: [f64; 2],
        scalar_margins: Option<[[f32; 2]; 2]>,
        remaining: &mut usize,
        output: Option<(&mut ChildHistory, &mut Vec<usize>)>,
    ) -> Option<Vec<Contact>> {
        let (history, mut counts) = output.unzip();
        let [frame, other_frame] = frames;
        let frame = checked_frame(frame)?;
        let other_frame = checked_frame(other_frame)?;
        let reach = radius + other_radius;
        if radius < 0. || other_radius < 0. || !reach.is_finite() {
            return None;
        }
        let two_by_two =
            scalar_margins.is_some() && self.faces().len() == 2 && other.faces().len() == 2;
        if reach == 0. && !two_by_two {
            return Some(Vec::new());
        }
        charge(
            remaining,
            self.vertices().len()
                + other.vertices().len()
                + self.faces().len()
                + other.faces().len(),
        )?;
        let mut pair = Contacts::new(radius, other_radius);
        let (first, second) = if let Some([[_, a], [_, b]]) = scalar_margins {
            let margin = f64::from(a) + f64::from(b);
            pair.scalar = Some(ScalarPair::new(
                [frame, other_frame],
                radius.min(other_radius),
                margin,
            )?);
            (world_faces(self, frame)?, world_faces(other, other_frame)?)
        } else {
            let vertices = patch::local_vertices(other, other_frame, frame)?;
            (prepare(self, self.vertices())?, prepare(other, &vertices)?)
        };
        if two_by_two {
            charge(remaining, 4)?;
            let [ma, mb] = scalar_margins?;
            // The local tree controls dispatch. World bounds independently
            // control eviction, so an unvisited pair may still report points.
            let visited = local::overlaps(self, other, [frame, other_frame], [ma, mb])?;
            let mut next = ChildHistory {
                order: child_order(
                    history.as_ref().map_or(&[], |h| h.order.as_slice()),
                    child_bounds(self, frame, ma)?,
                    child_bounds(other, other_frame, mb)?,
                    visited,
                )?,
                ..ChildHistory::default()
            };
            let mut hits = Vec::new();
            for &id in &next.order {
                let start = hits.len();
                let index = usize::from(id);
                if visited[index] {
                    pair.process(
                        &first[index / 2],
                        &second[index % 2],
                        frame,
                        remaining,
                        &mut hits,
                    )?;
                } else {
                    let scalar = pair.scalar.as_mut()?;
                    scalar.manifold = history.as_ref()?.manifolds[index].clone();
                    scalar.report(&mut hits)?;
                }
                if let Some(n) = counts.as_mut() {
                    n.push(hits.len() - start);
                }
                next.manifolds[index] = std::mem::take(&mut pair.scalar.as_mut()?.manifold);
            }
            if let Some(history) = history {
                *history = next;
            }
            return Some(hits);
        }
        if let Some(offsets) = scalar_margins.filter(|_| first.len() > 1) {
            let frames = [frame, other_frame];
            let single = second.len() == 1;
            let mut next = ChildHistory::default();
            let mut hits = Vec::new();
            let slots = if single {
                let old = history.as_ref().map_or(&[][..], |h| h.single.as_slice());
                compound::slots(self, other, frames, offsets, old, remaining)?
                    .into_iter()
                    .map(|(id, old)| ((id, 0), old))
                    .collect()
            } else {
                let old = history.as_ref().map_or(&[][..], |h| h.multiple.as_slice());
                pair_slots(
                    &Faces(self, offsets[0]),
                    &Faces(other, offsets[1]),
                    frames,
                    old,
                    remaining,
                )?
            };
            for ((a, b), old) in slots {
                let start = hits.len();
                if let Some(index) = old {
                    let previous = history.as_ref()?;
                    let scalar = pair.scalar.as_mut()?;
                    scalar.manifold = if single {
                        &previous.single[index].1
                    } else {
                        &previous.multiple[index].1
                    }
                    .clone();
                    scalar.report(&mut hits)?;
                    if hits.len() > Self::MAX_ELEMENTS {
                        *remaining = 0;
                        return None;
                    }
                } else {
                    pair.process(&first[a], &second[b], frame, remaining, &mut hits)?;
                }
                let manifold = std::mem::take(&mut pair.scalar.as_mut()?.manifold);
                if let Some(n) = counts.as_mut() {
                    n.push(hits.len() - start);
                }
                if single {
                    next.single.push((a, manifold));
                } else {
                    next.multiple.push(((a, b), manifold));
                }
            }
            if let Some(history) = history {
                *history = next;
            }
            return Some(hits);
        }
        let mut hits = Vec::new();
        visit_candidates(&first, &second, reach, remaining, |i, j, budget| {
            pair.process(&first[i], &second[j], frame, budget, &mut hits)
        })?;
        Some(hits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, surface::TriangleMesh};

    #[test]
    fn scalar_edge_parameters_include_endpoints_and_reject_parallel_lines() {
        let (x, y) = (Vec3::X, Vec3::Y);
        assert_eq!(edge_parameters(x, y, -x), Some((1., 0.)));
        assert_eq!(
            edge_parameters(x, y, y - x * 0.5 + Vec3::Z),
            Some((0.5, 1.))
        );
        assert!(edge_parameters(x, y, -2. * x).is_none());
        assert!(edge_parameters(x, x, Vec3::Z).is_none());
        assert!(edge_parameters(1e-21 * x, 1e20 * y, Vec3::ZERO).is_none());
    }

    const I: Frame = Frame::IDENTITY;
    const D: f64 = 1. / 32.;

    fn triangle(p: [Vec3; 3]) -> CollisionMesh {
        CollisionMesh::new(TriangleMesh::new(p.to_vec(), vec![[0, 1, 2]]).unwrap()).unwrap()
    }

    #[test]
    fn scalar_projection_distinguishes_a_boundary_from_one_ulp_outside() {
        let points = [Vec3::Y, Vec3::X + Vec3::Y, Vec3::ZERO];
        let face = prepare(&triangle(points), &points).unwrap().remove(0);
        let outside = Vec3::new(0.5, 1. + f64::EPSILON, 0.);
        assert!(face.scalar_contains(0.5 * Vec3::X + Vec3::Y));
        assert!(face.scalar_contains(0.5 * (Vec3::X + Vec3::Y)));
        assert!(!face.scalar_contains(outside));
        assert!(face.contains(outside));
    }

    fn point() -> CollisionMesh {
        triangle([
            Vec3::ZERO,
            (Vec3::X + Vec3::Z) * 0.5,
            (Vec3::Y + Vec3::Z) * 0.5,
        ])
    }

    #[test]
    fn multiple_xyz_uses_body_then_face_ids_in_shared_dispatcher_order() {
        let floor = triangle([
            Vec3::new(-2., -2., 0.),
            Vec3::new(2., -2., 0.),
            Vec3::Y * 2.,
        ]);
        let skin = CollisionMesh::from_nodes(
            vec![
                Vec3::ZERO,
                Vec3::X + Vec3::Z,
                Vec3::Y + Vec3::Z,
                Vec3::X * 0.25,
                Vec3::X + Vec3::Z,
                Vec3::Y + Vec3::Z,
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        let frame = Frame::new(-Vec3::Z * D, Quat::IDENTITY);
        let mut bodies = [(floor.clone(), frame), (floor, frame)];
        let query = |rigid: &[(CollisionMesh, Frame)], past: &RigidTriangleHistory| {
            skin.multiple_xyz_contacts(rigid, [D / 2.; 2], [D / 4., D / 8.], past)
        };
        let (hits, history) = query(&bodies, &RigidTriangleHistory::default()).unwrap();
        // At equal proximity the second registered floor is visited first.
        assert_eq!(hits.len(), 4);
        for ((ids, hit), expected) in hits
            .iter()
            .zip([[1, 0, 0], [0, 0, 0], [1, 0, 1], [0, 0, 1]])
        {
            assert_eq!(*ids, expected);
            let p = skin.vertices()[skin.faces()[ids[2]][0]];
            assert_eq!(hit.normal, Vec3::Z);
            assert_eq!(hit.point_a, p - Vec3::Z * (D / 4.));
            assert_eq!(hit.point_b, p - Vec3::Z * (5. * D / 8.));
            assert_eq!(hit.depth, -3. * D / 8.);
        }
        bodies[0].1.position = -Vec3::Z * 4.;
        let (remaining, _) = query(&bodies, &history).unwrap();
        assert_eq!(remaining.len(), 2);
        assert!(remaining.iter().all(|(ids, _)| ids[0] == 1));
        bodies[0].1.position.x = f64::NAN;
        assert!(query(&bodies, &history).is_none());
    }

    #[test]
    fn stack_reports_physical_rigid_witnesses_before_skin_contacts() {
        use crate::geometry::SurfacePair;
        let panel = |s: f64| {
            triangle([
                Vec3::new(-s, -s, 0.),
                Vec3::new(2. * s, -s, 0.),
                Vec3::new(-s, 2. * s, 0.),
            ])
        };
        let (radius, envelope) = (3. * D, D / 2.);
        let mut rigid = [
            (
                panel(2.),
                Frame::new(-Vec3::Z * (2. * radius), Quat::IDENTITY),
            ),
            (panel(1.), I),
        ];
        let skin = triangle([
            Vec3::Z * (4. * D),
            Vec3::X * 0.25 + Vec3::Z,
            Vec3::Y * 0.25 + Vec3::Z,
        ]);
        let mut history = RigidTriangleHistory::default();
        for gap in [0., D / 4., 1., 0.] {
            rigid[0].1.position.z = -2. * radius - gap;
            let (skin_hits, next, pair) = skin
                .multiple_xyz_stack_contacts(&rigid, [radius, D], [envelope, D / 4.], &history)
                .unwrap();
            assert_eq!(pair.len(), if gap < 1. { 3 } else { 0 });
            let count = pair.len();
            for (id, hit) in &pair {
                assert_eq!(*id, [0, 1, 0, 0]);
                assert_eq!(hit.depth, gap);
                assert_eq!(hit.normal, Vec3::Z);
                assert_eq!(hit.point_a.z, -radius - gap);
                assert_eq!(hit.point_b.z, -radius);
            }
            let merged = next.ordered_contacts(skin_hits, Vec::new(), 2, pair);
            assert_eq!(merged.len(), count + 1);
            if history.order.is_empty() {
                assert!(merged[..count]
                    .iter()
                    .all(|(id, _)| *id == SurfacePair::Bodies(0, 1, 0, 0)));
                assert_eq!(merged[count].0, SurfacePair::Rigid(1, 0, 0));
            }
            history = next;
        }
        let (hits, _, pairs) = skin
            .multiple_xyz_stack_contacts(
                &rigid[1..],
                [radius, D],
                [envelope, D / 4.],
                &RigidTriangleHistory::default(),
            )
            .unwrap();
        assert_eq!(hits.len(), 1);
        assert!(pairs.is_empty());
        assert!(skin
            .multiple_xyz_stack_contacts(&[], [radius, D], [envelope, 0.], &history)
            .is_none());
        assert!(skin
            .multiple_xyz_stack_contacts(&rigid, [radius, D], [f64::NAN, 0.], &history)
            .is_none());
    }

    #[test]
    fn per_body_padding_tracks_the_shape_when_compound_dispatch_swaps() {
        let floor = CollisionMesh::from_nodes(
            vec![
                Vec3::new(-3., -3., 0.),
                Vec3::new(2.5, -3., 0.),
                Vec3::new(-3., 2.5, 0.),
                Vec3::new(2.5, 2.5, 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        let upper = triangle([
            Vec3::new(-1., -1., 0.),
            Vec3::new(2., -1., 0.),
            Vec3::new(-1., 2., 0.),
        ]);
        let skin = triangle([
            Vec3::Z / 8.,
            Vec3::X * 0.25 + Vec3::Z,
            Vec3::Y * 0.25 + Vec3::Z,
        ]);
        let mut rigid = [
            (floor, Frame::new(-Vec3::Z * (11. / 64.), Quat::IDENTITY)),
            (upper, Frame::new(Vec3::Z / 64., Quat::IDENTITY)),
        ];
        let mut margins = [
            [1. / 8., 1. / 128.],
            [1. / 16., 1. / 64.],
            [3. / 64., 1. / 256.],
        ];
        for reversed in [false, true] {
            let mut previous = RigidTriangleHistory::default();
            for _ in 0..2 {
                let (external, next, bodies) = skin
                    .multiple_xyz_stack_margins(&rigid, &margins, &previous)
                    .unwrap();
                assert_eq!(bodies.len(), 3);
                for (([a, b, i, j], hit), child) in bodies.into_iter().zip([1, 1, 0]) {
                    assert_eq!((a, b), (0, 1));
                    assert_eq!((i, j), if reversed { (0, child) } else { (child, 0) });
                    assert_eq!(hit.normal, if reversed { -Vec3::Z } else { Vec3::Z });
                    assert_eq!(hit.depth, 0.);
                    assert_eq!(hit.point_a.z, -3. / 64.);
                    assert_eq!(hit.point_a, hit.point_b);
                }
                // Unlike the rigid pair the skin retains its two distinct envelopes.
                assert_eq!(external.len(), 1);
                let (ids, hit) = external[0];
                assert_eq!(ids, [usize::from(!reversed), 0, 0]);
                assert_eq!(hit.point_a.z, 6. / 64.);
                assert_eq!(hit.point_b.z, 19. / 256.);
                assert_eq!(hit.depth, -5. / 256.);
                previous = next;
            }
            rigid.reverse();
            margins.swap(0, 1);
        }
    }

    #[test]
    fn stack_margin_validation_includes_inactive_bodies_and_skin() {
        let panel = point();
        let rigid = [
            (panel.clone(), I),
            (panel.clone(), Frame::new(Vec3::Z * 10., Quat::IDENTITY)),
        ];
        let valid = |margins: &[[f64; 2]]| {
            panel
                .multiple_xyz_stack_margins(&rigid, margins, &RigidTriangleHistory::default())
                .is_some()
        };
        assert!(valid(&[[D, 0.], [0., 0.], [D, 0.]]));
        assert!(valid(&[[D, 0.], [D, 0.], [0., 0.]]));
        assert!(!valid(&[[D, 0.], [0., D], [0., D]]));
        assert!(!valid(&[[D, 0.]; 2]));
        assert!(!valid(&[[D, 0.]; 4]));
        for bad in [-D, f64::INFINITY, f64::NAN, f64::MAX] {
            assert!(!valid(&[[D, 0.], [bad, 0.], [D, 0.]]));
            assert!(!valid(&[[D, 0.], [D, 0.], [D, bad]]));
        }
    }

    // Four parallel panels, from largest to smallest. Only adjacent
    // heights touch, each with the three corners of the smaller panel.
    fn mixed_stack(
        history: &RigidTriangleHistory,
        bottom_z: f64,
        reversed: bool,
        filters: Option<&[(u8, u16)]>,
    ) -> (
        Vec<(crate::geometry::SurfacePair, Contact)>,
        RigidTriangleHistory,
    ) {
        let panel = |s: f64, z: f64| {
            [
                Vec3::new(-s, -s, z),
                Vec3::new(2. * s, -s, z),
                Vec3::new(-s, 2. * s, z),
            ]
        };
        let step = 1.5 * D;
        let mut rigid = [
            (
                triangle(panel(4., 0.)),
                Frame::new(Vec3::Z * bottom_z, Quat::IDENTITY),
            ),
            (
                triangle(panel(3., 0.)),
                Frame::new(Vec3::Z * step, Quat::IDENTITY),
            ),
        ];
        let mut patches = [panel(2., 2. * step), panel(1., 3. * step)];
        if reversed {
            rigid.reverse();
            patches.reverse();
        }
        let skin = CollisionMesh::from_nodes(patches.concat(), vec![[0, 1, 2], [3, 4, 5]]).unwrap();
        let (external, next, bodies) = match filters {
            Some(f) => skin.multiple_xyz_stack_filtered(&rigid, &[[D, 0.]; 3], f, history),
            None => skin.multiple_xyz_stack_contacts(&rigid, [D; 2], [0.; 2], history),
        }
        .unwrap();
        let internal = skin
            .indexed_xyz_contacts(None, [0.; 2], [D; 2], None)
            .unwrap();
        (
            next.ordered_contacts(external, internal, rigid.len(), bodies),
            next,
        )
    }

    /// Bullet compares the bare distance of two triangles with the sum of the sweeps less that of their float margins:
    /// 0.02 - 2 float(0.01) = 4.5e-10 m, so coincident corners with a sweep of 0.01 m make no contact, while 1/32 m is
    /// a float and keeps the corners a micrometre apart in either case.
    #[test]
    fn coincident_corners_touch_by_the_rounding_of_the_sweep() {
        let count = |gap: f64, sweep: f64| {
            let tip = Vec3::new(0.25, 0.25, gap);
            let points = vec![
                Vec3::ZERO,
                Vec3::X,
                Vec3::Y,
                tip,
                tip + Vec3::new(0.1, 0., 1.),
                tip + Vec3::new(0., 0.1, 1.),
            ];
            CollisionMesh::from_nodes(points, vec![[0, 1, 2], [3, 4, 5]])
                .unwrap()
                .indexed_xyz_contacts(None, [0.; 2], [sweep; 2], None)
                .unwrap()
                .len()
        };
        assert_eq!((count(0., 0.01), count(1e-6, 0.01)), (0, 1));
        assert_eq!((count(0., D), count(1e-6, D)), (0, 1));
        // 0.14 - 2 float(0.07) = -6.0e-10 m: the corner may be as far in the
        // triangle.
        let inside = [0., -4e-10, -1e-9].map(|gap| count(gap, 0.07));
        assert_eq!(inside, [1, 1, 0]);
        assert_eq!(count(-4e-10, 0.01), 0);
    }

    #[test]
    fn mixed_stack_masks_filter_both_directions_and_all_skin_faces() {
        use crate::geometry::SurfacePair::{Bodies, Internal, Rigid};
        let pair = Bodies(0, 1, 0, 0);
        let external = Rigid(1, 0, 0);
        let internal = Internal(0, 1);
        let (lower, upper, skin) = (1, 1 << 7, 1 << 14);
        for (masks, expected) in [
            (
                [upper, lower | skin, upper | skin],
                vec![&pair, &external, &internal],
            ),
            ([0, lower | skin, upper | skin], vec![&external, &internal]),
            ([upper, skin, upper | skin], vec![&external, &internal]),
            ([upper, lower, upper | skin], vec![&pair, &internal]),
            ([upper, lower | skin, skin], vec![&pair, &internal]),
            ([upper, lower | skin, upper], vec![&pair, &external]),
            ([0; 3], vec![]),
        ] {
            let filters = [(0, masks[0]), (7, masks[1]), (14, masks[2])];
            let mut history = RigidTriangleHistory::default();
            for _ in 0..2 {
                let (hits, next) = mixed_stack(&history, 0., false, Some(&filters));
                assert_eq!(next.order.len(), expected.len());
                assert_eq!(hits.len(), 3 * expected.len());
                for (triplet, kind) in hits.as_chunks::<3>().0.iter().zip(&expected) {
                    assert!(triplet.iter().all(|(got, _)| got == *kind));
                }
                history = next;
            }
        }
    }

    #[test]
    fn stack_filters_require_one_valid_entry_per_body_and_one_for_the_skin() {
        let panel = point();
        let rigid = [(panel.clone(), I), (panel.clone(), I)];
        let valid = |f: &[(u8, u16)]| {
            panel
                .multiple_xyz_stack_filtered(
                    &rigid,
                    &[[D, 0.]; 3],
                    f,
                    &RigidTriangleHistory::default(),
                )
                .is_some()
        };
        assert!(valid(&[(14, 0x7fff); 3]));
        assert!(!valid(&[]));
        assert!(!valid(&[(0, 1); 2]));
        assert!(!valid(&[(0, 1); 4]));
        for bad in [(15, 0), (255, 1), (0, 0x8000), (1, 0xffff)] {
            assert!(!valid(&[bad, (0, 0), (0, 0)]));
            assert!(!valid(&[(0, 0), (0, 0), bad]));
        }
    }

    #[test]
    fn equivalent_skin_filter_layouts_preserve_live_proxy_order() {
        let (_, initial) = mixed_stack(&RigidTriangleHistory::default(), 0., false, None);
        let all = (0, 0x7fff);
        let edited = (1, 0x7fff);
        // Rebind the upper body after both skin triangles. Any redundant
        // skin rebind would move the corresponding leaf past body 1.
        let shared = [all, edited, all];
        let expanded = [all, edited, all, all];
        let (expected, mut history) = mixed_stack(&initial, 0., false, Some(&shared));
        assert_eq!(expected.len(), 9);
        for filters in [&expanded[..], &shared[..]] {
            let (hits, next) = mixed_stack(&history, 0., false, Some(filters));
            assert_eq!(hits, expected);
            assert_eq!(next.order, history.order);
            assert!(next.proxies.proxy_precedes(2, 1));
            assert!(next.proxies.proxy_precedes(3, 1));
            history = next;
        }
    }

    #[test]
    fn changing_one_skin_filter_rebinds_only_its_own_triangle() {
        use crate::geometry::SurfacePair::{Bodies, Internal, Rigid};
        let all = (0, 0x7fff);
        let edited = (1, 0x7fff);
        let shared = [all, edited, all];
        let (_, initial) = mixed_stack(&RigidTriangleHistory::default(), 0., false, None);
        let (expected, prior) = mixed_stack(&initial, 0., false, Some(&shared));
        for (id, untouched) in [(2, 3), (3, 2)] {
            let mut filters = [all, edited, all, all];
            filters[id] = (0, 0);
            let (hits, next) = mixed_stack(&prior, 0., false, Some(&filters));
            assert_eq!(hits.len(), if id == 2 { 3 } else { 6 });
            assert!(hits
                .iter()
                .all(|(kind, _)| matches!(kind, Bodies(0, 1, 0, 0) | Rigid(1, 0, 0))));
            assert!(next.proxies.proxy_precedes(1, id));
            assert!(next.proxies.proxy_precedes(untouched, 1));
            // Compacting restores the masked face, leaving the other
            // triangle and its relative registration rank untouched.
            let (restored, after) = mixed_stack(&next, 0., false, Some(&shared));
            assert_eq!(restored.len(), expected.len());
            assert!(after.proxies.proxy_precedes(1, id));
            assert!(after.proxies.proxy_precedes(untouched, 1));
            for kind in [Bodies(0, 1, 0, 0), Rigid(1, 0, 0), Internal(0, 1)] {
                assert_eq!(restored.iter().filter(|(k, _)| *k == kind).count(), 3);
            }
        }
    }

    #[test]
    fn expanded_skin_filters_reject_partial_and_invalid_final_entries() {
        let panel = point();
        let rigid = [(panel.clone(), I), (panel.clone(), I)];
        let skin = CollisionMesh::from_nodes(
            panel.vertices().repeat(3),
            vec![[0, 1, 2], [3, 4, 5], [6, 7, 8]],
        )
        .unwrap();
        let valid = |filters: &[(u8, u16)]| {
            skin.multiple_xyz_stack_filtered(
                &rigid,
                &[[D, 0.]; 3],
                filters,
                &RigidTriangleHistory::default(),
            )
            .is_some()
        };
        let all = (0, 0x7fff);
        assert!(valid(&[all; 3]));
        assert!(valid(&[all; 5]));
        assert!(!valid(&[all; 4]));
        assert!(!valid(&[all; 6]));
        assert!(!valid(&[all, all, all, all, (15, 1)]));
        assert!(!valid(&[all, all, all, all, (0, 0x8000)]));
    }

    #[test]
    fn stack_face_margins_control_proxy_selection_and_padded_witnesses() {
        let floor = triangle([
            Vec3::new(-2., -2., 0.),
            Vec3::new(2., -2., 0.),
            2. * Vec3::Y,
        ]);
        let rigid = [
            (floor, I),
            (point(), Frame::new(10. * Vec3::X, Quat::IDENTITY)),
        ];
        let tip = |x: f64| {
            let p = Vec3::new(x, 0., 2. * D);
            [p, p + Vec3::X + Vec3::Z, p + Vec3::Y + Vec3::Z]
        };
        let skin =
            CollisionMesh::from_nodes([tip(-0.25), tip(0.25)].concat(), vec![[0, 1, 2], [3, 4, 5]])
                .unwrap();
        let mut margins = [[D, 0.], [D, 0.], [D / 4., 0.], [D, D / 4.]];
        let empty = RigidTriangleHistory::default();
        for face in [1, 0] {
            let (hits, _, _) = skin
                .multiple_xyz_stack_margins(&rigid, &margins, &empty)
                .unwrap();
            assert_eq!(hits.len(), 1);
            let (ids, hit) = hits[0];
            assert_eq!(ids, [0, 0, face]);
            assert_eq!(hit.normal, Vec3::Z);
            assert_eq!(hit.point_a.z, D);
            assert_eq!(hit.point_b.z, D * 0.75);
            assert_eq!(hit.depth, -D / 4.);
            margins.swap(2, 3);
        }
        margins[3][1] = f64::NAN;
        assert!(skin
            .multiple_xyz_stack_filtered(&rigid, &margins, &[(0, 0); 3], &empty)
            .is_none());
    }

    #[test]
    fn stack_self_contact_skips_two_unswept_faces_despite_overlapping_envelopes() {
        let skin = CollisionMesh::from_nodes(
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                2. * Vec3::Y,
                D * Vec3::Z,
                Vec3::X + Vec3::Z,
                Vec3::Y + Vec3::Z,
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        let rigid = [
            (point(), Frame::new(10. * Vec3::X, Quat::IDENTITY)),
            (point(), Frame::new(-10. * Vec3::X, Quat::IDENTITY)),
        ];
        for radius in [0., D / 2.] {
            let margins = [[D, 0.], [D, 0.], [0., D], [radius, D]];
            let (_, next, _) = skin
                .multiple_xyz_stack_margins(&rigid, &margins, &RigidTriangleHistory::default())
                .unwrap();
            assert!(next.order.contains(&(2, 3, 0)));
            let hits = skin.stack_self_contacts(&next, 2, &margins[2..]).unwrap();
            if radius == 0. {
                assert!(hits.is_empty());
                assert!(skin
                    .stack_self_contacts(&next, 2, &[[0., D]])
                    .unwrap()
                    .is_empty());
            } else {
                assert_eq!(hits.len(), 1);
                assert_eq!(hits[0].1.depth, -D - radius);
            }
        }
    }

    #[test]
    fn first_skin_rebind_reverses_self_dispatch_but_keeps_public_face_ids() {
        // Each triangle has one vertex strictly inside the other projection.
        // Bullet reports the older proxy's vertex before its partner's.
        let skin = CollisionMesh::from_nodes(
            vec![
                Vec3::new(0., -1., 0.),
                Vec3::new(2., 1., 0.),
                Vec3::new(-2., 1., 0.),
                Vec3::new(0., 0.5, D),
                Vec3::new(2., -1.5, D),
                Vec3::new(-2., -1.5, D),
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        let rigid = [
            (point(), Frame::new(10. * Vec3::X, Quat::IDENTITY)),
            (point(), Frame::new(-10. * Vec3::X, Quat::IDENTITY)),
        ];
        let all = (0, 0x7fff);
        let margins = [[D, 0.], [D, 0.], [D, D / 4.], [D / 2., D / 8.]];
        let mut previous = RigidTriangleHistory::default();
        for family in [0, 1, 1] {
            let filters = [all, all, (family, 0x7fff), all];
            let (_, next, _) = skin
                .multiple_xyz_stack_filtered(&rigid, &margins, &filters, &previous)
                .unwrap();
            assert_eq!(next.proxies.proxy_precedes(2, 3), family == 0);
            let hits = skin
                .stack_self_contacts(&next, rigid.len(), &margins[2..])
                .unwrap();
            let ys = if family == 0 { [-1., 0.5] } else { [0.5, -1.] };
            for (k, y) in ys.into_iter().enumerate() {
                let (ids, hit) = hits[k];
                assert_eq!(ids, [0, 1]);
                assert_eq!(hit.normal, Vec3::Z);
                assert_eq!(hit.point_a, Vec3::new(0., y, D * 1.25));
                assert_eq!(hit.point_b, Vec3::new(0., y, D * 0.375));
                assert_eq!(hit.depth, -D * 0.875);
            }
            previous = next;
        }
    }

    #[test]
    fn single_triangle_rebind_keeps_rigid_skin_witnesses_in_public_order() {
        use crate::geometry::SurfacePair::Rigid;
        let (initial, mut history) = mixed_stack(&RigidTriangleHistory::default(), 0., false, None);
        let skin = |hits: Vec<_>| {
            hits.into_iter()
                .filter(|(kind, _)| *kind == Rigid(1, 0, 0))
                .collect::<Vec<_>>()
        };
        let expected = skin(initial);
        assert_eq!(expected.len(), 3);
        for id in [1, 1, 2] {
            let mut filters = [(0, 0x7fff); 3];
            filters[id].0 = 1;
            let (hits, next) = mixed_stack(&history, 0., false, Some(&filters));
            assert_eq!(skin(hits), expected);
            assert_eq!(next.proxies.proxy_precedes(1, 2), id == 2);
            history = next;
        }
    }

    #[test]
    fn mixed_stack_reentry_appends_after_the_slot_moved_by_separation() {
        use crate::geometry::SurfacePair::{Bodies, Internal, Rigid};
        let pair = Bodies(0, 1, 0, 0);
        let external = Rigid(1, 0, 0);
        let internal = Internal(0, 1);
        let mut history = RigidTriangleHistory::default();
        // Removing the first manifold moves the last (internal) slot to
        // its index. The direct pair rejoins after both surviving slots.
        for (z, expected) in [
            (0., vec![&pair, &external, &internal]),
            (-1., vec![&internal, &external]),
            (0., vec![&internal, &external, &pair]),
            (0., vec![&internal, &external, &pair]),
        ] {
            let (hits, next) = mixed_stack(&history, z, false, None);
            assert_eq!(hits.len(), 3 * expected.len());
            for (triplet, kind) in hits.as_chunks::<3>().0.iter().zip(expected) {
                let s = if kind == &pair {
                    3.
                } else if kind == &external {
                    2.
                } else {
                    1.
                };
                for ((got, hit), (x, y)) in
                    triplet.iter().zip([(-s, -s), (2. * s, -s), (-s, 2. * s)])
                {
                    assert_eq!(got, kind);
                    assert_eq!((hit.point_b.x, hit.point_b.y), (x, y));
                    assert_eq!(hit.normal, Vec3::Z);
                    assert_eq!(hit.depth, -D / 2.);
                }
            }
            history = next;
        }
    }

    #[test]
    fn mixed_stack_reverse_registration_interleaves_internal_before_external() {
        use crate::geometry::SurfacePair::{Bodies, Internal, Rigid};
        // When the lower skin panel registers last, its query visits
        // the upper skin panel before the neighboring rigid body.
        let (hits, _) = mixed_stack(&RigidTriangleHistory::default(), 0., true, None);
        assert_eq!(hits.len(), 9);
        for (triplet, (kind, normal)) in hits.as_chunks::<3>().0.iter().zip([
            (Bodies(0, 1, 0, 0), -Vec3::Z),
            (Internal(0, 1), -Vec3::Z),
            (Rigid(0, 0, 1), Vec3::Z),
        ]) {
            for (got, hit) in triplet {
                assert_eq!(got, &kind);
                assert_eq!(hit.normal, normal);
                assert_eq!(hit.point_b - hit.point_a, normal * (-D / 2.));
            }
        }
    }

    #[test]
    fn compound_stack_reports_child_order_and_physical_witnesses_in_both_orders() {
        use crate::geometry::SurfacePair::{Bodies, Rigid};
        let floor = CollisionMesh::from_nodes(
            vec![
                Vec3::new(-3., -3., 0.),
                Vec3::new(3., -3., 0.),
                Vec3::new(-3., 3., 0.),
                Vec3::new(3., 3., 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        let corners = [
            Vec3::new(-1., -1., 0.),
            Vec3::new(2., -1., 0.),
            Vec3::new(-1., 2., 0.),
        ];
        let skin = triangle([
            Vec3::Z * 4. * D,
            Vec3::X * 0.25 + Vec3::Z,
            Vec3::Y * 0.25 + Vec3::Z,
        ]);
        let mut rigid = [
            (floor.clone(), Frame::new(-Vec3::Z * 6. * D, Quat::IDENTITY)),
            (triangle(corners), I),
        ];
        let empty = RigidTriangleHistory::default();
        let query = |bodies: &[(CollisionMesh, Frame)]| {
            skin.multiple_xyz_stack_contacts(bodies, [3. * D, D], [D / 2., D / 4.], &empty)
        };
        for swapped in [false, true] {
            let (external, next, pair) = query(&rigid).unwrap();
            let hits = next.ordered_contacts(external, Vec::new(), 2, pair);
            assert_eq!(hits.len(), 4);
            for ((kind, hit), k) in hits.iter().zip([1, 2, 0]) {
                let child = usize::from(k != 0);
                assert_eq!(
                    *kind,
                    if swapped {
                        Bodies(0, 1, 0, child)
                    } else {
                        Bodies(0, 1, child, 0)
                    }
                );
                assert_eq!(hit.normal, if swapped { -Vec3::Z } else { Vec3::Z });
                assert_eq!(hit.point_a, corners[k] - Vec3::Z * 3. * D);
                assert_eq!(hit.point_b, hit.point_a);
                assert_eq!(hit.depth, 0.);
            }
            assert_eq!(hits[3].0, Rigid(usize::from(!swapped), 0, 0));
            rigid.reverse();
        }
    }

    #[test]
    fn two_compound_stack_preserves_both_face_indices_and_corner_order() {
        use crate::geometry::SurfacePair::{Bodies, Rigid};
        let quad = |lo: Vec3, hi: Vec3, faces| {
            CollisionMesh::from_nodes(
                vec![lo, Vec3::new(hi.x, lo.y, 0.), Vec3::new(lo.x, hi.y, 0.), hi],
                faces,
            )
            .unwrap()
        };
        let lower = quad(
            Vec3::new(-3., -3., 0.),
            Vec3::new(2.5, 2.5, 0.),
            vec![[0, 1, 2], [1, 3, 2]],
        );
        let upper = quad(
            Vec3::new(-1., -1.125, 0.),
            Vec3::new(1.125, 1., 0.),
            vec![[0, 1, 3], [0, 3, 2]],
        );
        let rigid = [
            (lower, Frame::new(Vec3::Z * (-6. * D), Quat::IDENTITY)),
            (upper, I),
        ];
        let skin = triangle([
            Vec3::Z * 4. * D,
            Vec3::X * 0.25 + Vec3::Z,
            Vec3::Y * 0.25 + Vec3::Z,
        ]);
        let mut previous = RigidTriangleHistory::default();
        for _ in 0..2 {
            let (external, next, bodies) = skin
                .multiple_xyz_stack_contacts(&rigid, [3. * D, D], [D / 2., D / 4.], &previous)
                .unwrap();
            let hits = next.ordered_contacts(external, Vec::new(), 2, bodies);
            assert_eq!(hits.len(), 5);
            // MycollideTT visits 11, 01 (empty), 10, 00. Each top vertex
            // belongs to its first incident face, giving corners 2,1,3,0.
            for ((kind, hit), (i, j, k)) in
                hits.iter()
                    .zip([(1, 1, 2), (1, 0, 1), (1, 0, 3), (0, 0, 0)])
            {
                assert_eq!(*kind, Bodies(0, 1, i, j));
                assert_eq!(hit.point_a, rigid[1].0.vertices()[k] - Vec3::Z * 3. * D);
                assert_eq!(hit.point_b, hit.point_a);
                assert_eq!(hit.normal, Vec3::Z);
                assert_eq!(hit.depth, 0.);
            }
            assert_eq!(hits[4].0, Rigid(1, 1, 0));
            assert_eq!(next.paired[&(0, 1)].len(), 4);
            previous = next;
        }

        // Move proxy 0 behind proxy 1 without vetoing their collision.
        // An asymmetric face pair must still use the original body IDs,
        // including after a repeat and a later teardown.
        let margins = [[3. * D, D / 2.], [3. * D, D / 2.], [D, D / 4.]];
        for mask in [0x7fff, 0x7fff, 0, 0x7fff] {
            let filters = [(1, mask), (0, 0x7fff), (0, 0x7fff)];
            let (external, next, bodies) = skin
                .multiple_xyz_stack_filtered(&rigid, &margins, &filters, &previous)
                .unwrap();
            assert!(!next.proxies.proxy_precedes(0, 1));
            let hits = next.ordered_contacts(external, Vec::new(), 2, bodies);
            if mask == 0 {
                assert_eq!(hits.len(), 1);
                assert!(next.order.iter().all(|&(a, _, _)| a != 0));
            } else {
                assert_eq!(hits.len(), 5);
                assert_eq!(
                    hits.iter()
                        .filter(|(kind, hit)| *kind == Bodies(0, 1, 1, 0) && hit.normal == Vec3::Z)
                        .count(),
                    2
                );
            }
            previous = next;
        }
    }

    #[test]
    fn compound_stack_refreshes_skipped_child_with_both_root_frames() {
        let floor = CollisionMesh::from_nodes(
            vec![
                Vec3::new(-1., -1., 0.),
                Vec3::new(1., -1., 0.),
                Vec3::new(-1., 1., 0.),
                Vec3::new(1., 1., 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        let tip = triangle([
            Vec3::ZERO,
            (Vec3::X + Vec3::Z) * 0.125,
            (Vec3::Y + Vec3::Z) * 0.125,
        ]);
        let skin = triangle([
            Vec3::Z * 10.,
            Vec3::X + Vec3::Z * 10.,
            Vec3::Y + Vec3::Z * 10.,
        ]);
        let rotation = Quat::from_axis_angle(Vec3::Y, 0.5);
        let top = Frame::new(
            rotation.rotate(Vec3::new(-0.5, -0.5, 2. * D - 0.001)),
            rotation,
        );
        let query = |z, history: &RigidTriangleHistory| {
            let base = Frame::new(rotation.rotate(Vec3::Z * z), rotation);
            let (_, next, hits) = skin
                .multiple_xyz_stack_contacts(
                    &[(tip.clone(), top), (floor.clone(), base)],
                    [D; 2],
                    [0.; 2],
                    history,
                )
                .unwrap();
            (next, hits)
        };
        let empty = RigidTriangleHistory::default();
        let (history, first) = query(0., &empty);
        assert_eq!(first.len(), 1);
        assert!(query(-0.002, &empty).1.is_empty());
        let (next, retained) = query(-0.002, &history);
        assert_eq!(retained.len(), 1);
        assert_eq!(retained[0].1.point_a, first[0].1.point_a);
        assert!((retained[0].1.depth - 0.001).abs() < 1e-6);
        assert!(query(-0.02, &next).1.is_empty());
    }

    #[test]
    fn sparse_stack_dispatches_only_registered_pairs_without_renumbering() {
        let floor = triangle([
            Vec3::new(-2., -2., 0.),
            Vec3::new(2., -2., 0.),
            Vec3::Y * 2.,
        ]);
        let tip = point();
        let mut rigid: Vec<_> = (0..256)
            .map(|i| {
                (
                    floor.clone(),
                    Frame::new(Vec3::X * (10. * i as f64), Quat::IDENTITY),
                )
            })
            .collect();
        // Register a pair with a higher first ID before the last body
        // discovers body zero. Sorting the IDs would reverse this order.
        rigid[7] = (
            tip.clone(),
            Frame::new(rigid[2].1.position + Vec3::Z * D, Quat::IDENTITY),
        );
        rigid[255] = (tip, Frame::new(Vec3::Z * D, Quat::IDENTITY));
        let skin = triangle([
            Vec3::Z * 10.,
            Vec3::X + Vec3::Z * 10.,
            Vec3::Y + Vec3::Z * 10.,
        ]);
        let mut history = RigidTriangleHistory::default();
        for _ in 0..2 {
            let (skin_hits, next, hits) = skin
                .multiple_xyz_stack_contacts(&rigid, [D; 2], [0.; 2], &history)
                .unwrap();
            assert!(skin_hits.is_empty());
            assert_eq!(
                hits.iter().map(|(ids, _)| *ids).collect::<Vec<_>>(),
                [[2, 7, 0, 0], [0, 255, 0, 0]]
            );
            assert_eq!(hits[0].1.point_a, Vec3::X * 20. + Vec3::Z * D);
            assert_eq!(hits[1].1.point_a, Vec3::Z * D);
            history = next;
        }
        // The filtered path has identical bounds but no rigid-pair slots.
        let (_, filtered) = skin
            .multiple_xyz_contacts(&rigid, [D; 2], [0.; 2], &RigidTriangleHistory::default())
            .unwrap();
        assert!(filtered.order.is_empty());
        rigid.push((floor, I));
        assert!(skin
            .multiple_xyz_stack_contacts(&rigid, [D; 2], [0.; 2], &history)
            .is_none());
    }

    #[test]
    fn internal_witness_between_two_rigid_bodies_keeps_its_dispatcher_slot() {
        use crate::geometry::SurfacePair::{Internal, Rigid};
        let base = [
            Vec3::new(-2., -2., 0.),
            Vec3::new(2., -2., 0.),
            Vec3::Y * 2.,
        ];
        let floor = CollisionMesh::from_nodes(
            vec![
                base[0],
                base[1],
                Vec3::new(-2., 2., 0.),
                Vec3::new(2., 2., 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        let tip = Vec3::new(0.5, 0., D);
        let skin = CollisionMesh::from_nodes(
            vec![
                base[0],
                base[1],
                base[2],
                tip,
                tip + (Vec3::X + Vec3::Z) * 0.5,
                tip + (Vec3::Y + Vec3::Z) * 0.5,
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        // The skin base joins the branch of the first floor. Visiting
        // the second branch first interleaves the three tip contacts.
        let bodies = [
            (floor, I),
            (triangle(base), Frame::new(Vec3::X * 0.125, Quat::IDENTITY)),
        ];
        let mut history = RigidTriangleHistory::default();
        for _ in 0..2 {
            let (rigid, next) = skin
                .multiple_xyz_contacts(&bodies, [D; 2], [0.; 2], &history)
                .unwrap();
            let internal = skin
                .indexed_xyz_contacts(None, [0.; 2], [D; 2], None)
                .unwrap();
            let hits = next.ordered_contacts(rigid, internal, bodies.len(), Vec::new());
            assert_eq!(
                hits.iter().map(|(pair, _)| pair).collect::<Vec<_>>(),
                [&Rigid(1, 0, 1), &Internal(0, 1), &Rigid(0, 1, 1)]
            );
            assert_eq!(hits[0].1.depth, -D);
            assert_eq!(hits[1].1.depth, -D);
            assert_eq!(hits[2].1.depth, -D);
            history = next;
        }
    }

    #[test]
    fn rigid_xyz_preserves_rigid_first_order_and_world_face_ids() {
        let floor = triangle([
            Vec3::new(-2., -2., 0.),
            Vec3::new(2., -2., 0.),
            Vec3::Y * 2.,
        ]);
        let frame = Frame::new(Vec3::X, Quat::new(0.5, 0.5, 0.5, 0.5));
        // The rotation cycles X -> Y -> Z -> X. Only face 1 is nearby.
        let p = Vec3::X * (1. + D);
        let skin = CollisionMesh::from_nodes(
            vec![
                Vec3::ZERO,
                Vec3::Y,
                Vec3::Z,
                p,
                p + Vec3::X + Vec3::Y,
                p + Vec3::X + Vec3::Z,
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        let hits = floor
            .rigid_xyz_contacts(&skin, frame, [D, D / 2.], [0.; 2])
            .unwrap();
        assert_eq!(hits.len(), 1);
        let (ids, hit) = hits[0];
        assert_eq!(ids, [0, 1]);
        assert_eq!(hit.normal, Vec3::X);
        assert_eq!(hit.point_a, p);
        assert_eq!(hit.point_b, p - Vec3::X * (D / 2.));
        assert_eq!(hit.depth, -D / 2.);
        assert!(floor
            .rigid_xyz_contacts(&skin, frame, [D, -D], [0.; 2])
            .is_none());
    }

    #[test]
    fn rigid_xyz_dispatches_the_second_quad_child_first_for_each_skin_face() {
        let floor = CollisionMesh::from_nodes(
            vec![
                Vec3::new(-1., -1., 0.),
                Vec3::new(1.125, -1., 0.),
                Vec3::new(-1., 1.125, 0.),
                Vec3::new(1.125, 1.125, 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        // Both faces straddle x+y=1/8. Their respective first corners
        // project onto child zero, and their remaining corners onto one.
        let skin = CollisionMesh::from_nodes(
            vec![
                Vec3::ZERO,
                Vec3::X * 0.25,
                Vec3::Y * 0.25,
                Vec3::new(-0.5, 0., 0.),
                Vec3::new(0.5, 0., 0.),
                Vec3::new(-0.5, 0.75, 0.),
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        let frame = Frame::new(-Vec3::Z * (3. * D), Quat::IDENTITY);
        let hits = floor
            .rigid_xyz_contacts(&skin, frame, [3. * D, D], [0.; 2])
            .unwrap();
        assert_eq!(hits.len(), 6);
        for ((ids, hit), id) in hits.iter().zip([1, 2, 0, 4, 5, 3]) {
            assert_eq!(*ids, [usize::from(id % 3 != 0), id / 3]);
            assert_eq!(hit.normal, Vec3::Z);
            assert_eq!(hit.point_a, skin.vertices()[id]);
            assert_eq!(hit.point_b, skin.vertices()[id] - Vec3::Z * D);
            assert_eq!(hit.depth, -D);
        }
    }

    #[test]
    fn rigid_xyz_refreshes_skipped_children_independently_for_each_skin_face() {
        let floor = CollisionMesh::from_nodes(
            vec![
                Vec3::new(-1., -1., 0.),
                Vec3::new(1., -1., 0.),
                Vec3::new(-1., 1., 0.),
                Vec3::new(1., 1., 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        let rotation = Quat::from_axis_angle(Vec3::Y, 0.5);
        let pose = |z| Frame::new(rotation.rotate(Vec3::Z * z), rotation);
        let p = Vec3::new(-0.5, -0.5, 2. * D - 0.001);
        let q = Vec3::new(0.5, 0.5, D);
        let vertices = [p, q]
            .into_iter()
            .flat_map(|tip| {
                [
                    tip,
                    tip + (Vec3::X + Vec3::Z) * 0.125,
                    tip + (Vec3::Y + Vec3::Z) * 0.125,
                ]
            })
            .map(|v| rotation.rotate(v))
            .collect();
        let skin = CollisionMesh::from_nodes(vertices, vec![[0, 1, 2], [3, 4, 5]]).unwrap();
        let query = |z, previous: &RigidXyzHistory| {
            floor
                .rigid_xyz_contacts_tracked(&skin, pose(z), [D; 2], [0.; 2], previous)
                .unwrap()
        };
        let empty = RigidXyzHistory::default();
        let (initial, history) = query(0., &empty);
        assert_eq!(initial.len(), 2);
        // Local separation skips the first face, but its world bounds
        // overlap the tilted floor. Only a tracked pass keeps that point.
        let (fresh, _) = query(-0.002, &empty);
        assert_eq!(fresh.len(), 1);
        let (retained, next) = query(-0.002, &history);
        assert_eq!(retained.len(), 2);
        assert_eq!(retained[0].0, [0, 0]);
        assert_eq!(retained[0].1.point_b, initial[0].1.point_b);
        assert!((retained[0].1.depth - 0.001).abs() < 1e-6);
        assert_eq!(retained[1].0, [1, 1]);
        assert_eq!(retained[1].1.point_a, fresh[0].1.point_a);
        assert!(retained[1].1.depth < 0.);
        // Crossing the breaking threshold discards the first witness.
        let (released, _) = query(-0.02, &next);
        assert_eq!(released.len(), 1);
        assert_eq!(released[0].0, [1, 1]);
        assert!(query(-3., &next).0.is_empty());
    }

    #[test]
    fn rigid_xyz_reports_padded_witnesses_across_a_positive_physical_gap() {
        let floor = triangle([
            Vec3::new(-2., -2., 0.),
            Vec3::new(2., -2., 0.),
            Vec3::Y * 2.,
        ]);
        let skin = point();
        let frame = Frame::new(-Vec3::Z * D, Quat::IDENTITY);
        let radii = [D / 2., D / 4.];
        let query = |envelopes| floor.rigid_xyz_contacts(&skin, frame, radii, envelopes);
        assert!(query([0.; 2]).unwrap().is_empty());
        // Bare gap D equals the combined reach at exact envelope tangency.
        assert!(query([D / 4., 0.]).unwrap().is_empty());
        let hits = query([D / 4., D / 8.]).unwrap();
        assert_eq!(hits.len(), 1);
        let (ids, hit) = hits[0];
        assert_eq!(ids, [0, 0]);
        assert_eq!(hit.normal, Vec3::Z);
        assert_eq!(hit.point_a, -Vec3::Z * (D / 4.));
        assert_eq!(hit.point_b, -Vec3::Z * (3. * D / 8.));
        assert_eq!(hit.depth, -D / 8.);
        assert_eq!(hit.depth + D / 4. + D / 8., D / 4.);
        assert!(query([-D / 4., D]).is_none());
        assert!(query([D, f64::NAN]).is_none());
        assert!(query([f64::MAX, D]).is_none());
    }

    fn check_pair(a: &CollisionMesh, b: &CollisionMesh) {
        for fa in [
            I,
            Frame::new(
                Vec3::new(3., -4., 7.),
                Quat::from_axis_angle(Vec3::X + Vec3::Y, 1.15),
            ),
        ] {
            let fb = Frame::new(fa.transform_point(Vec3::Z * D), fa.rotation);
            for (flip, hits) in [
                (false, a.mesh_contacts(fa, b, fb, D, D / 2.).unwrap()),
                (true, b.mesh_contacts(fb, a, fa, D / 2., D).unwrap()),
            ] {
                assert_eq!(hits.len(), 1, "{hits:?}");
                let hit = hits[0];
                let normal = fa.rotation.rotate(if flip { -Vec3::Z } else { Vec3::Z });
                assert!((hit.normal - normal).norm() < 1e-12);
                assert!((hit.depth + D / 2.).abs() < 1e-12);
                let (p, q) = if flip {
                    (hit.point_b, hit.point_a)
                } else {
                    (hit.point_a, hit.point_b)
                };
                assert!((p - fa.transform_point(Vec3::Z * D)).norm() < 1e-12);
                assert!((q - fa.transform_point(Vec3::Z * (D / 2.))).norm() < 1e-12);
                assert_eq!(hit.effective_radius, 0.1);
            }
        }
    }

    #[test]
    fn vertex_face_uses_positive_signed_gap() {
        let a = Vec3::new(-2., -2., 0.);
        let b = Vec3::new(2., -2., 0.);
        let c = Vec3::Y * 2.;
        let floor = triangle([a, b, c]);
        check_pair(&floor, &point());
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        assert!(triangle([a, c, b])
            .mesh_contacts(I, &point(), raised, D, D)
            .unwrap()
            .is_empty());
        for (frame, r) in [(I, D), (raised, D / 2.), (raised, 0.)] {
            assert!(floor
                .mesh_contacts(I, &point(), frame, r, r)
                .unwrap()
                .is_empty());
        }
    }

    #[test]
    fn skew_edges_use_convex_wings() {
        let a = triangle([-Vec3::X, Vec3::X, Vec3::Y - Vec3::Z]);
        let b = triangle([-Vec3::Y, Vec3::Y, Vec3::X + Vec3::Z]);
        check_pair(&a, &b);
        // Completing the plane removes the convexity of the candidate edge.
        let flat = CollisionMesh::new(
            TriangleMesh::new(
                vec![-Vec3::X, Vec3::X, Vec3::Y - Vec3::Z, Vec3::Z - Vec3::Y],
                vec![[0, 1, 2], [1, 0, 3]],
            )
            .unwrap(),
        )
        .unwrap();
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        assert!(flat.mesh_contacts(I, &b, raised, D, D).unwrap().is_empty());
        assert!(a.mesh_contacts(I, &b, I, D, D).unwrap().is_empty());
    }

    #[test]
    fn xyz_diagonal_target_uses_each_incident_faces_own_margin() {
        // The rigid tip projects exactly onto the shared diagonal. Face
        // ownership restricts source edges and vertices, not target faces.
        let skin = CollisionMesh::from_nodes(
            vec![
                Vec3::new(-1., -1., 0.),
                Vec3::new(1., -1., 0.),
                Vec3::new(-1., 1., 0.),
                Vec3::new(1., 1., 0.),
            ],
            vec![[0, 1, 2], [1, 3, 2]],
        )
        .unwrap();
        let rigid = [
            (point(), Frame::new(D * Vec3::Z, Quat::IDENTITY)),
            (point(), Frame::new(10. * Vec3::X, Quat::IDENTITY)),
        ];
        let mut margins = [[D / 2., 0.], [D, 0.], [D, D / 4.], [D / 2., D / 8.]];
        let query = |m: &[[f64; 2]]| {
            skin.multiple_xyz_stack_margins(&rigid, m, &RigidTriangleHistory::default())
                .unwrap()
                .0
        };
        for _ in 0..2 {
            let mut hits = query(&margins);
            hits.sort_by_key(|hit| hit.0);
            assert_eq!(hits.len(), 2);
            for (i, (ids, hit)) in hits.into_iter().enumerate() {
                let [r, e] = margins[i + 2];
                assert_eq!(ids, [0, 0, i]);
                assert_eq!(hit.normal, -Vec3::Z);
                assert_eq!(hit.point_a, D * 0.5 * Vec3::Z);
                assert_eq!(hit.point_b, (r + e) * Vec3::Z);
                assert_eq!(hit.depth, D / 2. - r - e);
            }
            margins.swap(2, 3);
        }
        // The second face is exactly tangent without its envelope.
        margins[3][1] = 0.;
        let hits = query(&margins);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].0, [0, 0, 0]);
    }

    #[test]
    fn xyz_folded_diagonal_only_the_first_face_owns_the_edge() {
        // A convex folded seam crosses the rigid edge at a right angle.
        // Neither the neighbor's larger sweep nor filtering the owner
        // should cause ownership to move to the second face.
        let rigid = [
            (
                triangle([-Vec3::Y, Vec3::Y, Vec3::X + Vec3::Z]),
                Frame::new(D * Vec3::Z, Quat::IDENTITY),
            ),
            (point(), Frame::new(10. * Vec3::X, Quat::IDENTITY)),
        ];
        let mut faces = [[0, 1, 2], [1, 0, 3]];
        for _ in 0..2 {
            let skin = CollisionMesh::from_nodes(
                vec![-Vec3::X, Vec3::X, Vec3::Y - Vec3::Z, -Vec3::Y - Vec3::Z],
                faces.to_vec(),
            )
            .unwrap();
            let mut margins = [[D / 2., 0.], [D, 0.], [D / 2., D / 4.], [D, D / 2.]];
            let mut filters = [(0, 0x7fff); 4];
            let query = |m: &[[f64; 2]], f: &[(u8, u16)]| {
                skin.multiple_xyz_stack_filtered(&rigid, m, f, &RigidTriangleHistory::default())
                    .unwrap()
                    .0
            };
            let hits = query(&margins, &filters);
            assert_eq!(hits.len(), 1);
            let (ids, hit) = hits[0];
            assert_eq!(ids, [0, 0, 0]);
            assert_eq!(hit.normal, -Vec3::Z);
            assert_eq!(hit.point_a, D * 0.5 * Vec3::Z);
            assert_eq!(hit.point_b, D * 0.75 * Vec3::Z);
            assert_eq!(hit.depth, -D / 4.);
            filters[2].1 = 0;
            assert!(query(&margins, &filters).is_empty());
            filters[2].1 = 0x7fff;
            margins[2][1] = 0.;
            assert!(query(&margins, &filters).is_empty());
            faces.swap(0, 1);
        }
    }

    #[test]
    fn shared_diagonal_has_separate_manifolds() {
        let floor = CollisionMesh::new(
            TriangleMesh::new(
                vec![-Vec3::X, Vec3::X, Vec3::Y, -Vec3::Y],
                vec![[0, 1, 2], [1, 0, 3]],
            )
            .unwrap(),
        )
        .unwrap();
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        let hits = floor.mesh_contacts(I, &point(), raised, D, D).unwrap();
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].point_a, hits[1].point_a);
        assert_eq!(hits[0].point_b, hits[1].point_b);
    }

    #[test]
    fn cache_merges_nearby_local_a_points_only() {
        let floor = triangle([-Vec3::X, Vec3::X, Vec3::Y]);
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        let probe = triangle([
            Vec3::Y * 0.25,
            Vec3::Y * 0.5,
            Vec3::Y * 0.25 + Vec3::X * (D / 4.),
        ]);
        let hits = floor.mesh_contacts(I, &probe, raised, D, D).unwrap();
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].point_a.x, D / 4.);
        assert_eq!(hits[1].point_a.y, 0.5);
        let hits = floor.mesh_contacts(I, &probe, raised, 0., 2. * D).unwrap();
        assert_eq!(hits.len(), 3);
    }

    #[test]
    fn four_slots_protect_deepest_witness_and_spread_points() {
        // Six distinct edge crossings reduce to one four-slot manifold.
        let a = triangle([
            Vec3::new(-2., -1., 0.),
            Vec3::new(2., -1., 0.),
            Vec3::Y * 2.,
        ]);
        let b = triangle([
            Vec3::new(-1.625, 1., 0.),
            Vec3::new(2.125, 1., 0.),
            Vec3::new(0.25, -2., 0.),
        ]);
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        let hits = a.mesh_contacts(I, &b, raised, D, D / 2.).unwrap();
        assert_eq!(hits.len(), 4);
        // Reference points in cbtPersistentManifold slot order.
        let expected = [
            (0.875, -1.),
            (-0.375, -1.),
            (2. / 3., 1.),
            (-36. / 31., 8. / 31.),
        ];
        for (hit, (x, y)) in hits.iter().zip(expected) {
            assert!(
                (hit.point_a - Vec3::new(x, y, D)).norm() < 1e-12,
                "{hits:?}"
            );
        }

        // Candidate replacement scores in order are 1, 1, 9, 16.
        // Keeping the last witness when strictly deeper zeros its score.
        for (distance, slot) in [(1., 3), (0.5, 2)] {
            let mut contacts = Contacts::new(1., 1.);
            for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
                contacts.push(p, p + Vec3::Z, Vec3::Z, 1.).unwrap();
            }
            let corner = Vec3::X + Vec3::Y;
            contacts
                .push(corner, corner + Vec3::Z * distance, Vec3::Z, distance)
                .unwrap();
            let new = Vec3::X * 3. + Vec3::Y;
            contacts.push(new, new + Vec3::Z, Vec3::Z, 1.).unwrap();
            assert_eq!(contacts.cache.len(), 4);
            assert_eq!(contacts.cache[slot].point_a, new + Vec3::Z);
        }
    }

    fn copies(vertices: &[Vec3], offsets: impl Iterator<Item = Vec3>) -> CollisionMesh {
        let mut points = Vec::new();
        let mut faces = Vec::new();
        for offset in offsets {
            let n = points.len();
            points.extend(vertices.iter().map(|&v| v + offset));
            faces.push([n, n + 1, n + 2]);
        }
        CollisionMesh::new(TriangleMesh::new(points, faces).unwrap()).unwrap()
    }

    #[test]
    fn indexed_contacts_preserve_mesh_local_ids_and_witnesses() {
        let floor = copies(
            &[
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::Y * 2.,
            ],
            [0., 8., 16.].into_iter().map(|x| Vec3::X * x),
        );
        let probes = copies(
            point().vertices(),
            [0., 16., 8.].into_iter().map(|x| Vec3::X * x + Vec3::Z * D),
        );
        let hits = floor
            .indexed_contacts(Some(&probes), D, D / 2., false)
            .unwrap();
        assert_eq!(
            hits.iter().map(|h| h.0).collect::<Vec<_>>(),
            [[0, 0], [1, 2], [2, 1]]
        );
        assert_eq!(
            hits.into_iter().map(|h| h.1).collect::<Vec<_>>(),
            floor.mesh_contacts(I, &probes, I, D, D / 2.).unwrap(),
        );
        assert!(floor
            .indexed_contacts(Some(&probes), 0., 0., false)
            .unwrap()
            .is_empty());
        assert!(floor
            .indexed_contacts(Some(&probes), D, -D, false)
            .is_none());
        assert!(floor
            .indexed_contacts(Some(&probes), f64::NAN, D, false)
            .is_none());
    }

    #[test]
    fn indexed_queries_share_the_callers_budget() {
        let a = point();
        let b = copies(a.vertices(), [Vec3::ZERO, Vec3::X * 4.].into_iter());
        // Two faces and six vertices, plus a 2x2 scan for self-contact.
        let mut remaining = 12 + 13;
        assert!(b
            .indexed_query_at(None, None, D, D, false, &mut remaining)
            .is_some());
        assert_eq!(remaining, 13);
        // Pair preparation costs 4 + 8, leaving one unit for two tests.
        assert!(a
            .indexed_query_at(Some(&b), None, D, D, false, &mut remaining)
            .is_none());
        assert_eq!(remaining, 0);
        assert!(b
            .indexed_query_at(None, None, D, D, false, &mut remaining)
            .is_none());
    }

    #[test]
    fn scalar_compounds_keep_slots_even_at_tangency() {
        let floor = copies(
            &[
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::Y * 2.,
            ],
            [Vec3::ZERO, Vec3::Z * (D / 4.)].into_iter(),
        );
        let probes = copies(
            point().vertices(),
            [-Vec3::X * 0.5, Vec3::X * 0.5].into_iter(),
        );
        let mut order = ChildHistory::default();
        let query = |z, order: &mut ChildHistory, remaining: &mut usize| {
            floor.mesh_pair_query(
                &probes,
                [I, Frame::new(Vec3::Z * z, Quat::IDENTITY)],
                [D, D],
                Some([[0., D as f32]; 2]),
                remaining,
                Some((order, &mut Vec::new())),
            )
        };
        let hits = query(D, &mut order, &mut 100).unwrap();
        assert_eq!(order.order, [3, 1, 2, 0]);
        assert_eq!(hits.len(), 4);
        for (hit, &id) in hits.iter().zip(&order.order) {
            assert_eq!(hit.point_a.x, f64::from(id % 2) - 0.5);
            assert_eq!(hit.point_a.z, D + f64::from(id / 2) * D / 4.);
        }
        assert!(query(D * 2.25, &mut order, &mut 100).unwrap().is_empty());
        assert_eq!(order.order, [3, 2]);
        let mut budget = 19;
        assert!(query(D, &mut order, &mut budget).is_none());
        assert_eq!(budget, 0);
        assert_eq!(order.order, [3, 2]);
        let hits = query(D, &mut order, &mut 100).unwrap();
        assert_eq!(order.order, [3, 2, 1, 0]);
        assert_eq!(hits[1].point_a.x, -0.5);
        assert!(query(2., &mut order, &mut 100).unwrap().is_empty());
        assert!(order.order.is_empty());
    }

    #[test]
    fn scalar_compounds_append_before_evicting_by_id() {
        let x = Aabb {
            min: Vec3::ZERO,
            max: Vec3::X,
        };
        let y = Aabb {
            min: Vec3::X * 2.,
            max: Vec3::X * 3.,
        };
        assert_eq!(
            child_order(&[3, 0], [x, y], [y, x], [true; 4]).unwrap(),
            [2, 1]
        );
        assert!(child_order(&[3, 3], [x, y], [y, x], [true; 4]).is_none());
        assert!(child_order(&[4], [x, y], [y, x], [true; 4]).is_none());
    }

    #[test]
    fn sparse_large_query_preserves_both_face_orders() {
        // 33 million potential pairs, just two contacts per floor tile.
        // The first probe is spatially to the right of the second and
        // floor tiles run in decreasing X, opposite to the tree traversal.
        const N: usize = 4097;
        let offset = |i| Vec3::X * (8. * i as f64);
        let floor = copies(
            &[
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::Y * 2.,
            ],
            (0..N).rev().map(offset),
        );
        let probes = copies(
            point().vertices(),
            [0.5, -0.5]
                .into_iter()
                .flat_map(|x| (0..N).map(move |i| offset(i) + Vec3::X * x)),
        );
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        let mut remaining = 1 << 20;
        let hits = floor
            .mesh_contacts_with_budget(I, &probes, raised, D, D / 2., &mut remaining)
            .unwrap();
        assert!(remaining > 0);
        assert_eq!(hits.len(), 2 * N);
        for (i, pair) in hits.as_chunks::<2>().0.iter().enumerate() {
            for (hit, x) in pair.iter().zip([0.5, -0.5]) {
                assert_eq!(hit.point_a, offset(N - 1 - i) + Vec3::X * x + Vec3::Z * D);
            }
        }
        // Identical geometry with a translated gap should prune at the root.
        let distant = Frame::new(Vec3::Z, Quat::IDENTITY);
        assert!(floor
            .mesh_contacts(I, &probes, distant, D, D)
            .unwrap()
            .is_empty());
    }

    #[test]
    fn rotated_tree_queries_agree_with_brute_force_bounds() {
        let offset = |i: usize| Vec3::new((i % 5) as f64, ((i / 5) % 4) as f64, (i / 20) as f64);
        let mesh = copies(point().vertices(), (0..100).map(offset));
        let rotated = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::X + Vec3::Y, 0.7));
        let vertices = patch::local_vertices(&mesh, rotated, I).unwrap();
        let faces = prepare(&mesh, &vertices).unwrap();
        let mut budget = 1 << 20;
        let tree = Tree::build(&faces, &mut budget).unwrap();
        for face in &faces {
            for margin in [
                Vec3::ZERO,
                Vec3::new(0.25, 0.5, 0.75),
                Vec3::new(10., 10., 10.),
            ] {
                let region = face.bounds.inflate(margin);
                let mut ids = Vec::new();
                tree.query(region, |block| ids.extend_from_slice(block));
                ids.retain(|&id| region.overlaps(faces[id].bounds));
                ids.sort_unstable();
                let expected: Vec<_> = (0..faces.len())
                    .filter(|&i| region.overlaps(faces[i].bounds))
                    .collect();
                assert_eq!(ids, expected);
            }
        }
    }

    #[test]
    fn rejects_bad_inputs_and_excess_work() {
        let a = point();
        for r in [-1., f64::NAN, f64::INFINITY, f64::MAX] {
            assert!(a.mesh_contacts(I, &a, I, r, f64::MAX).is_none());
        }
        let invalid = Frame {
            rotation: Quat::new(0., 0., 0., 0.),
            ..I
        };
        assert!(a.mesh_contacts(I, &a, invalid, 0., 0.).is_none());
        let dense = CollisionMesh::new(
            TriangleMesh::new(a.vertices().to_vec(), vec![[0, 1, 2]; 4097]).unwrap(),
        )
        .unwrap();
        assert!(dense.mesh_contacts(I, &dense, I, D, D).is_none());
        let mut remaining = 1 << 24;
        assert!(dense
            .mesh_contacts_with_budget(I, &dense, I, D, D, &mut remaining)
            .is_none());
        assert_eq!(remaining, 0);
        assert!(dense
            .mesh_contacts(I, &dense, I, 0., 0.)
            .unwrap()
            .is_empty());
    }
}
