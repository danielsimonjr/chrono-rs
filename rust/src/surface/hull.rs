//! Point clouds from ChCollisionShapeConvexHull and indexed convex solids.
//! Geometry only. This does not attach materials or select a collision algorithm.
use super::{BTreeMap, MeshMassProperties, TriangleMesh, Vec3};
use crate::geometry::Aabb;

const MAX_POINTS: usize = 4096;
const EPS: f64 = 128. * f64::EPSILON;

#[derive(Clone, Debug)]
pub struct HullPoints {
    points: Vec<Vec3>,
    bounds: Aabb,
}

impl HullPoints {
    pub fn new(points: Vec<Vec3>) -> Option<Self> {
        if points.is_empty() || points.len() > MAX_POINTS {
            return None;
        }
        let mut bounds = Aabb::default();
        for &p in &points {
            if !p.is_finite() {
                return None;
            }
            bounds.include(p);
        }
        Some(Self { points, bounds })
    }

    /// Strict text counterpart of ChCollisionShapeConvexHull::Read.
    /// A line that starts with "hull" separates nonempty clouds. Lines beginning
    /// with # and inline # comments are ignored. Each point needs three numbers.
    pub fn read(text: &str) -> Option<Vec<Self>> {
        if text.len() > 4 * 1024 * 1024 {
            return None;
        }
        let mut clouds = Vec::new();
        let mut points = Vec::new();
        let mut count = 0;
        for line in text.lines().chain(["hull"]) {
            let line = line.split('#').next()?.trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with("hull") {
                if !points.is_empty() {
                    if clouds.len() == 4096 {
                        return None;
                    }
                    clouds.push(Self::new(std::mem::take(&mut points))?);
                }
                continue;
            }
            count += 1;
            if count > 65536 || points.len() == MAX_POINTS {
                return None;
            }
            let mut words = line.split_whitespace();
            let mut read = || words.next()?.parse::<f64>().ok();
            points.push(Vec3::new(read()?, read()?, read()?));
            if words.next().is_some() {
                return None;
            }
        }
        Some(clouds)
    }

    pub fn points(&self) -> &[Vec3] {
        &self.points
    }
    pub fn bounds(&self) -> Aabb {
        self.bounds
    }

    /// Original point index with largest projection. First occurrence wins ties.
    pub fn support(&self, direction: Vec3) -> Option<usize> {
        if direction == Vec3::ZERO || !direction.is_finite() {
            return None;
        }
        let mut best = f64::NEG_INFINITY;
        let mut index = 0;
        for (i, p) in self.points.iter().enumerate() {
            let value = p.dot(direction);
            if !value.is_finite() {
                return None;
            }
            if value > best {
                best = value;
                index = i;
            }
        }
        Some(index)
    }

    /// Build an outward closed surface. Reject deficient rank and numerically
    /// ambiguous horizons instead of fabricating a bounding solid.
    pub fn triangulate(self) -> Option<ConvexHull> {
        let size = self.bounds.size();
        let span = size.x.max(size.y).max(size.z);
        if !span.is_normal() || self.points.len() < 4 {
            return None;
        }
        let p: Vec<_> = self
            .points
            .iter()
            .map(|v| (*v - self.bounds.min) / span)
            .collect();
        let facets = expand(&p)?;
        let mut ids = vec![usize::MAX; p.len()];
        for f in &facets {
            for i in f.ids {
                ids[i] = 0;
            }
        }
        let mut source_ids = Vec::new();
        for (i, id) in ids.iter_mut().enumerate() {
            if *id == 0 {
                *id = source_ids.len();
                source_ids.push(i);
            }
        }
        let vertices = source_ids.iter().map(|&i| self.points[i]).collect();
        let faces = facets.iter().map(|f| f.ids.map(|i| ids[i])).collect();
        let mesh = TriangleMesh::new(vertices, faces).ok()?;
        if !mesh.is_closed()
            || !mesh.area().is_finite()
            || !mesh.signed_volume().is_normal()
            || mesh.signed_volume() < 0.
        {
            return None;
        }
        // Recheck in original coordinates. Thin faces can amplify cancellation
        // during normalization. Never return a surface excluding input points.
        let normals = mesh.face_normals();
        let hull = ConvexHull {
            cloud: self,
            mesh,
            source_ids,
            normals,
            slack: 8. * EPS * span,
        };
        for &v in hull.cloud.points() {
            if !hull.contains(v, 0.)? {
                return None;
            }
        }
        Some(hull)
    }
}

#[derive(Clone, Debug)]
pub struct ConvexHull {
    cloud: HullPoints,
    mesh: TriangleMesh,
    source_ids: Vec<usize>,
    normals: Vec<Vec3>,
    slack: f64,
}

impl ConvexHull {
    pub fn cloud(&self) -> &HullPoints {
        &self.cloud
    }
    pub fn mesh(&self) -> &TriangleMesh {
        &self.mesh
    }
    /// Original point ID for each vertex of the compact mesh.
    pub fn source_ids(&self) -> &[usize] {
        &self.source_ids
    }

    /// Inclusive half-space test. Tolerance expands each supporting plane
    /// in length units, in addition to a small relative roundoff allowance.
    pub fn contains(&self, point: Vec3, tolerance: f64) -> Option<bool> {
        let limit = self.slack + tolerance;
        if !point.is_finite() || !limit.is_finite() || tolerance < 0. {
            return None;
        }
        for (&n, f) in self.normals.iter().zip(self.mesh.faces()) {
            let d = n.dot(point - self.mesh.vertices()[f[0]]);
            if !d.is_finite() {
                return None;
            }
            if d > limit {
                return Some(false);
            }
        }
        Some(true)
    }

    /// Centroidal inertia in the input axes and original center of mass.
    pub fn mass_properties(&self, density: f64) -> Option<MeshMassProperties> {
        self.mesh.solid_properties(density)
    }
}

impl TriangleMesh {
    /// Scale positive, closed unit-density geometry to a physical density.
    pub(crate) fn solid_properties(&self, density: f64) -> Option<MeshMassProperties> {
        if !density.is_finite() || density <= 0. {
            return None;
        }
        let mut props = self.mass_properties(true, 1.)?;
        props.mass *= density;
        if !props.mass.is_normal() || props.mass < 0. {
            return None;
        }
        for (i, row) in props.inertia.iter_mut().enumerate() {
            for x in row.iter_mut() {
                *x *= density;
                if !x.is_finite() {
                    return None;
                }
            }
            if row[i] <= 0. {
                return None;
            }
        }
        Some(props)
    }
}

struct Facet {
    ids: [usize; 3],
    n: Vec3,
    done: bool,
}

impl Facet {
    fn new(ids: [usize; 3], p: &[Vec3], inside: Vec3) -> Option<Self> {
        let [a, b, c] = ids.map(|i| p[i]);
        let n = (b - a).cross(c - a);
        let n = n / n.norm();
        (n.dot(inside - a) < 0.).then_some(Self {
            ids,
            n,
            done: false,
        })
    }
    fn distance(&self, p: &[Vec3], v: Vec3) -> f64 {
        self.n.dot(v - p[self.ids[0]])
    }
}

fn farthest(p: &[Vec3], score: impl Fn(Vec3) -> f64) -> (usize, f64) {
    let mut best = (0, f64::NEG_INFINITY);
    for (i, &v) in p.iter().enumerate() {
        let s = score(v);
        if s > best.1 {
            best = (i, s);
        }
    }
    best
}

// Incremental hull. Start at a well-spaced tetrahedron. Expand one plane
// at a time, keeping an interior witness to check winding on every new face.
fn expand(p: &[Vec3]) -> Option<Vec<Facet>> {
    let a = (0..p.len()).min_by(|&i, &j| {
        let u = p[i];
        let v = p[j];
        [u.x, u.y, u.z].partial_cmp(&[v.x, v.y, v.z]).unwrap()
    })?;
    let b = farthest(p, |v| (v - p[a]).norm()).0;
    let line = p[b] - p[a];
    let c = farthest(p, |v| line.cross(v - p[a]).norm()).0;
    let n = line.cross(p[c] - p[a]);
    let (d, height) = farthest(p, |v| n.dot(v - p[a]).abs());
    if height <= EPS * n.norm() {
        return None;
    }
    let inside = (p[a] + p[b] + p[c] + p[d]) * 0.25;
    let mut faces = Vec::new();
    let mut used = vec![false; p.len()];
    for mut ids in [[a, b, c], [a, c, d], [a, d, b], [b, d, c]] {
        if Facet::new(ids, p, inside).is_none() {
            ids.swap(0, 1);
        }
        faces.push(Facet::new(ids, p, inside)?);
    }
    for id in [a, b, c, d] {
        used[id] = true;
    }
    let mut budget = 1usize << 26;
    while let Some(face) = faces.iter_mut().find(|f| !f.done) {
        budget = budget.checked_sub(p.len())?;
        let (k, distance) = farthest(p, |v| face.distance(p, v));
        if distance <= EPS {
            face.done = true;
            continue;
        }
        if used[k] {
            return None;
        }
        used[k] = true;
        budget = budget.checked_sub(faces.len())?;
        let mut horizon = BTreeMap::new();
        let mut next = Vec::new();
        for f in faces {
            if f.distance(p, p[k]) <= EPS / 8. {
                next.push(f);
                continue;
            }
            let [x, y, z] = f.ids;
            for (i, j) in [(x, y), (y, z), (z, x)] {
                if horizon.remove(&(j, i)).is_none() && horizon.insert((i, j), ()).is_some() {
                    return None;
                }
            }
        }
        if horizon.len() < 3 || next.len() + horizon.len() > 2 * p.len() {
            return None;
        }
        for ((i, j), ()) in horizon {
            next.push(Facet::new([i, j, k], p, inside)?);
        }
        faces = next;
    }
    Some(faces)
}
