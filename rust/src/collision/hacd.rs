//! HACDv2 as Chrono bundles it (src/chrono_thirdparty/HACDv2, by J. Ratcliff
//! after K. Mamou, on the mesh code of J. Jerez): join neighboring faces of a
//! mesh into clusters that are nearly convex, take the convex hull of each
//! and merge hulls down to the requested number.
//!
//! The order of the edges, of equal costs and of the results follows the
//! containers of the library, so that the hulls equal the compiled ones.
//! Parts that `ChConvexDecompositionHACDv2` never reaches are not here:
//! polygons, mesh booleans, normals, texture coordinates, materials and the
//! k-means quantizer.
mod merge;
mod polyhedra;
mod weld;

use super::convex_decomposition::DecompositionHull;
use super::vhacd::{
    googol::{frexp, ldexp},
    hull::{newton_hull, Hull},
};
use crate::math::Vec3;
use merge::{merge, SingleHull};
use polyhedra::Polyhedra;
use std::collections::{HashMap, VecDeque};

/// The settings of `ChConvexDecompositionHACDv2::SetParameters`. Lengths have
/// the unit of the mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HacdParameters {
    /// Clusters of faces to reach, at least one. Joining goes on past
    /// `concavity` until so many are left or no neighbors remain.
    pub max_hulls: u32,
    /// Hulls to reach by merging. More stay where the boxes of the hulls,
    /// enlarged by a tenth, do not meet. Zero merges as far as possible.
    pub max_merged_hulls: u32,
    /// Most vertices of a hull, from 4 to 2^30.
    pub max_hull_vertices: u32,
    /// Clusters are joined while the cost is below this length: the largest
    /// distance of their faces from the hull plus a small term for ragged
    /// outlines. At least 1e-5 is used.
    pub concavity: f32,
    /// Hulls are also merged while the merged volume is below this percentage
    /// of the total.
    pub small_cluster_percent: f32,
    /// Vertices whose coordinates all differ by less than this are one.
    pub fuse_tolerance: f64,
}

impl HacdParameters {
    /// The default arguments of `SetParameters`, which differ from the
    /// settings of a new object in the rounding of `fuse_tolerance`.
    pub const SET_PARAMETERS: Self = Self {
        max_hulls: 256,
        max_merged_hulls: 256,
        max_hull_vertices: 64,
        concavity: 0.2,
        small_cluster_percent: 0.,
        fuse_tolerance: 1e-9_f32 as f64,
    };

    /// Whether every value is in its range.
    pub fn valid(&self) -> bool {
        let length = |x: f64| x.is_finite() && x >= 0.;
        self.max_hulls > 0
            && (4..=1 << 30).contains(&self.max_hull_vertices)
            && length(self.concavity.into())
            && length(self.small_cluster_percent.into())
            && length(self.fuse_tolerance)
    }
}

impl Default for HacdParameters {
    /// The settings of a new `ChConvexDecompositionHACDv2`.
    fn default() -> Self {
        Self {
            fuse_tolerance: 1e-9,
            ..Self::SET_PARAMETERS
        }
    }
}

/// Layers of repeated points for faces that share an edge with two others.
const MAX_LAYERS: usize = 1024;
const MAX_COPIES: usize = 1 << 20;

/// `FuseMesh`: number each corner by the first kept vertex within `tolerance`
/// on every axis. A grid finds the candidates of the C++ linear search.
fn fuse(corners: &[Vec3], tolerance: f64) -> (Vec<Vec3>, Vec<u32>) {
    let mut kept: Vec<Vec3> = Vec::new();
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    let cell = |p: Vec3| [p.x, p.y, p.z].map(|x| (x / (2. * tolerance)).floor() as i64);
    let index = corners.iter().map(|&p| {
        let mut found: Option<u32> = None;
        if tolerance > 0. {
            let [x, y, z] = cell(p);
            for i in 0..27 {
                let key = [
                    x.saturating_add(i / 9 - 1),
                    y.saturating_add(i / 3 % 3 - 1),
                    z.saturating_add(i % 3 - 1),
                ];
                for &k in grid.get(&key).into_iter().flatten() {
                    let d = kept[k as usize] - p;
                    let near = |x: f64| x.abs() < tolerance;
                    if near(d.x) && near(d.y) && near(d.z) && found.is_none_or(|f| k < f) {
                        found = Some(k);
                    }
                }
            }
        }
        found.unwrap_or_else(|| {
            let k = kept.len() as u32;
            kept.push(p);
            if tolerance > 0. {
                grid.entry(cell(p)).or_default().push(k);
            }
            k
        })
    });
    let index = index.collect();
    (kept, index)
}

/// `QuantizeCordinade`: keep 30 bits of the mantissa, rounded down.
fn quantize(p: Vec3) -> Vec3 {
    let round = |x: f64| {
        let (mantissa, exponent) = frexp(x);
        let scale = f64::from(1u32 << 30);
        ldexp((mantissa * scale).floor() * (1. / scale), exponent)
    };
    Vec3::new(round(p.x), round(p.y), round(p.z))
}

/// `BuildFromVertexListIndexList`. A face with an edge that is taken gets its
/// own copy of the points. None with too many copies.
fn build(points: &[Vec3], triangles: &[[u32; 3]]) -> Option<Polyhedra> {
    let mut mesh = Polyhedra::default();
    let layer = |mesh: &mut Polyhedra| mesh.points.extend(points.iter().map(|&p| quantize(p)));
    layer(&mut mesh);
    let mut left: Vec<[u32; 3]> = triangles
        .iter()
        .copied()
        .filter(|[a, b, c]| a != b && b != c && c != a)
        .collect();
    for i in 0..MAX_LAYERS {
        let base = (i * points.len()) as u32;
        left.retain(|t| !mesh.add_triangle(t.map(|v| v + base)));
        if left.is_empty() {
            mesh.finish();
            return Some(mesh);
        }
        if (i + 1) * points.len() > MAX_COPIES {
            return None;
        }
        layer(&mut mesh);
    }
    None
}

#[derive(Clone, Copy)]
struct Face {
    edge: u32,
    normal: Vec3,
}

/// `dgClusterList`: faces to be covered by one hull.
#[derive(Default)]
struct Cluster {
    faces: Vec<Face>,
    area: f64,
    perimeter: f64,
}

/// `dgPairProxi`: two clusters that could be joined across an edge, or none
/// once one of them has changed.
#[derive(Clone, Copy, Default)]
struct Pair {
    edge: Option<u32>,
    area: f64,
    perimeter: f64,
}

/// `dgUpHeap`: the smallest key first. `remove` keeps the C++ behavior that
/// the last entry only moves down from the freed place.
struct Heap(Vec<(f64, usize)>);

impl Heap {
    fn push(&mut self, value: (f64, usize)) {
        self.0.push(value);
        let mut i = self.0.len();
        while i > 1 {
            let parent = self.0[i / 2 - 1];
            if parent.0 < value.0 {
                break;
            }
            self.0[i - 1] = parent;
            i /= 2;
        }
        self.0[i - 1] = value;
    }

    fn remove(&mut self, index: usize) -> Option<(f64, usize)> {
        let removed = self.0.get(index).copied()?;
        let last = self.0.pop()?;
        let count = self.0.len();
        if index == count {
            return Some(removed);
        }
        let mut k = index + 1;
        while k <= count / 2 {
            let mut j = 2 * k;
            if j < count && self.0[j - 1].0 > self.0[j].0 {
                j += 1;
            }
            if last.0 <= self.0[j - 1].0 {
                break;
            }
            self.0[k - 1] = self.0[j - 1];
            k = j;
        }
        self.0[k - 1] = last;
        Some(removed)
    }
}

/// A plane as a unit normal and offset.
type Plane = (Vec3, f64);

struct Clustering {
    mesh: Polyhedra,
    /// By face number, from one.
    clusters: Vec<Cluster>,
    pairs: Vec<Pair>,
    /// Places in `pairs` to use again.
    free: Vec<usize>,
    /// The pair that an edge waits in.
    waiting: Vec<Option<usize>>,
    heap: Heap,
    /// `m_maxCount`.
    capacity: usize,
    /// Weight of the outline in the cost.
    ragged: f64,
    /// Last cluster that saw a point.
    seen: Vec<u32>,
    round: u32,
    quirks: bool,
}

impl Clustering {
    fn new(mut mesh: Polyhedra, concavity: f32, quirks: bool) -> Self {
        let first = mesh.face_edges();
        let mut clusters = vec![Cluster::default()];
        for edge in first {
            let ring: Vec<u32> = mesh.ring(edge).collect();
            let mut perimeter = 0.;
            for &i in &ring {
                let d = mesh.point(i) - mesh.point(mesh.edge(i).previous);
                perimeter += d.norm_squared().sqrt();
                mesh.edges[i as usize].face = clusters.len() as i32;
            }
            let normal = mesh.normal(edge);
            let size = normal.norm_squared().sqrt();
            clusters.push(Cluster {
                faces: vec![Face {
                    edge,
                    normal: normal * (1. / size),
                }],
                area: 0.5 * size,
                perimeter,
            });
        }
        let mut out = Self {
            clusters,
            pairs: Vec::new(),
            free: Vec::new(),
            waiting: vec![None; mesh.edges.len()],
            heap: Heap(Vec::new()),
            capacity: mesh.len() + 1000,
            ragged: f64::from(concavity / 10.),
            seen: vec![0; mesh.points.len()],
            round: 0,
            quirks,
            mesh,
        };
        let mark = out.mesh.next_mark();
        for i in 1..out.clusters.len() {
            out.price(i, mark);
        }
        out
    }

    /// `AddVertexToPool`.
    fn collect(&mut self, cluster: usize, pool: &mut Vec<Vec3>) {
        self.round += 1;
        for face in &self.clusters[cluster].faces {
            for i in self.mesh.ring(face.edge) {
                let v = self.mesh.edge(i).vertex as usize;
                if self.seen[v] != self.round {
                    self.seen[v] = self.round;
                    pool.push(self.mesh.points[v]);
                }
            }
        }
    }

    /// `CalculateConcavity2`: the largest squared distance along the face
    /// normals from the cluster to the hull.
    fn concavity(&self, cluster: usize, hull: &Hull) -> f64 {
        let mut largest = 0.;
        for face in &self.clusters[cluster].faces {
            let mut ring = self.mesh.ring(face.edge).map(|i| self.mesh.point(i));
            let (Some(a), Some(b), Some(c)) = (ring.next(), ring.next(), ring.next()) else {
                continue;
            };
            let value = triangle_concavity(hull, face.normal, [a, b, c]);
            if value > largest {
                largest = value;
            }
        }
        largest
    }

    /// `IsClusterCoplanar`.
    fn coplanar(&self, cluster: usize, plane: Plane) -> bool {
        self.clusters[cluster].faces.iter().all(|face| {
            self.mesh.ring(face.edge).all(|i| {
                let distance = plane.0.dot(self.mesh.point(i)) + plane.1;
                // A face without area has no normal and counts as flat.
                distance.is_nan() || distance.abs() <= f64::from(1e-5_f32)
            })
        })
    }

    /// `IsEdgeConvex`: whether the outline of two joined flat clusters turns
    /// outward at the end of the edge between them.
    fn convex(&self, plane: Plane, edge: u32) -> bool {
        let mesh = &self.mesh;
        let other = mesh.edge(mesh.twin(edge)).face;
        let start = mesh.next(edge);
        let mut at = mesh.next(mesh.twin(start));
        loop {
            if mesh.edge(mesh.twin(at)).face == other {
                let origin = mesh.point(start);
                let e0 = mesh.point(mesh.twin(start)) - origin;
                let e1 = mesh.point(mesh.twin(at)) - origin;
                return e0.cross(e1).dot(plane.0) > 0.;
            }
            at = mesh.next(mesh.twin(at));
            if at == mesh.twin(edge) {
                return true;
            }
        }
    }

    /// `CalculateNodeCost`: put the pairs of a cluster with its neighbors
    /// across the edges without `mark` in the heap.
    fn price(&mut self, cluster: usize, mark: i32) {
        let first = self.clusters[cluster].faces[0];
        let offset = -self.mesh.point(first.edge).dot(first.normal);
        let plane = (first.normal, offset);
        let flat = self.clusters[cluster].faces.len() < 2 || self.coplanar(cluster, plane);
        let mut pool = Vec::new();
        self.collect(cluster, &mut pool);
        let own = pool.len();
        let edges: Vec<u32> = self.clusters[cluster]
            .faces
            .iter()
            .flat_map(|f| self.mesh.ring(f.edge))
            .collect();
        for edge in edges {
            let twin = self.mesh.twin(edge);
            let other = self.mesh.edge(twin).face;
            if self.mesh.edge(edge).mark != mark && other != cluster as i32 && other > 0 {
                let other = other as usize;
                pool.truncate(own);
                self.collect(other, &mut pool);
                let mut cost = 0.;
                if let Some(hull) = newton_hull(&pool, 0., usize::MAX, self.quirks) {
                    let (a, b) = (self.concavity(cluster, &hull), self.concavity(other, &hull));
                    cost = if b > a { b } else { a }.sqrt();
                    if cost < f64::from(1e-3_f32) {
                        cost = 0.;
                    }
                }
                if cost == 0.
                    && flat
                    && self.coplanar(other, plane)
                    && !(self.convex(plane, edge) && self.convex(plane, twin))
                {
                    cost += 1000.;
                }
                let along = self.mesh.point(twin) - self.mesh.point(edge);
                let length = 2. * along.norm_squared().sqrt();
                let (a, b) = (&self.clusters[cluster], &self.clusters[other]);
                let area = a.area + b.area;
                let perimeter = a.perimeter + b.perimeter - length;
                // Four pi with the digits of C++, 4 * 3.141592.
                let round = f64::from(12.566368_f32);
                let outline = perimeter * perimeter / (round * area);
                self.wait(
                    Pair {
                        edge: Some(edge),
                        area,
                        perimeter,
                    },
                    cost + outline * self.ragged,
                );
            }
            self.mesh.edges[edge as usize].mark = mark;
            self.mesh.edges[twin as usize].mark = mark;
        }
    }

    fn wait(&mut self, pair: Pair, cost: f64) {
        if self.heap.0.len() + 20 > self.capacity {
            for i in (0..self.heap.0.len()).rev() {
                let id = self.heap.0[i].1;
                if self.pairs[id].edge.is_none() {
                    self.heap.remove(i);
                    self.free.push(id);
                }
            }
        }
        let id = self.free.pop().unwrap_or_else(|| {
            self.pairs.push(Pair::default());
            self.pairs.len() - 1
        });
        self.pairs[id] = pair;
        if let Some(edge) = pair.edge {
            self.waiting[edge as usize] = Some(id);
            self.waiting[self.mesh.twin(edge) as usize] = Some(id);
        }
        self.heap.push((cost, id));
    }

    /// Join the cheapest pairs while the cost is below `concavity` or more
    /// than `target` clusters are left.
    fn join(&mut self, concavity: f32, target: usize) {
        let mut count = self.clusters.len() - 1;
        while let Some(&(cost, id)) = self.heap.0.first() {
            if !(cost < f64::from(concavity) || count > target) {
                break;
            }
            self.heap.remove(0);
            let pair = std::mem::take(&mut self.pairs[id]);
            if let Some(edge) = pair.edge {
                let a = self.mesh.edge(edge).face as usize;
                let b = self.mesh.edge(self.mesh.twin(edge)).face as usize;
                self.unite(a.min(b), a.max(b), pair);
                count -= 1;
            }
            self.free.push(id);
        }
    }

    /// Move the faces of cluster `b` to `a` and price the neighbors again.
    fn unite(&mut self, a: usize, b: usize, pair: Pair) {
        let moved = std::mem::take(&mut self.clusters[b]).faces;
        let own = a as i32;
        for face in &moved {
            for i in self.mesh.ring(face.edge).collect::<Vec<_>>() {
                self.mesh.edges[i as usize].face = own;
            }
        }
        let cluster = &mut self.clusters[a];
        cluster.faces.extend(moved);
        (cluster.area, cluster.perimeter) = (pair.area, pair.perimeter);
        // One edge to each neighbor stays without the mark.
        let mark = self.mesh.next_mark();
        let edges: Vec<u32> = self.clusters[a]
            .faces
            .iter()
            .flat_map(|f| self.mesh.ring(f.edge))
            .collect();
        for edge in edges {
            let twin = self.mesh.twin(edge);
            if let Some(id) = self.waiting[edge as usize].take() {
                self.pairs[id].edge = None;
            }
            self.waiting[twin as usize] = None;
            let other = self.mesh.edge(twin).face;
            if other == own || other < 0 {
                self.mesh.edges[edge as usize].mark = mark;
                self.mesh.edges[twin as usize].mark = mark;
            }
            if self.mesh.edge(edge).mark != mark {
                for f in 0..self.clusters[other as usize].faces.len() {
                    let first = self.clusters[other as usize].faces[f].edge;
                    let mut i = first;
                    loop {
                        let back = self.mesh.twin(i);
                        if self.mesh.edge(back).face == own {
                            self.mesh.edges[back as usize].mark = mark;
                        }
                        i = self.mesh.next(i);
                        if i == first {
                            break;
                        }
                    }
                }
                self.mesh.edges[edge as usize].mark = mark - 1;
            }
        }
        self.price(a, mark);
    }

    /// The triangles of the hull of every cluster that has a volume, each
    /// hull on its own layer.
    fn hulls(&self) -> Vec<[f64; 4]> {
        let mut out = Vec::new();
        let mut layer = 0f32;
        for cluster in &self.clusters {
            let faces = cluster.faces.iter();
            let points: Vec<Vec3> = faces
                .flat_map(|f| self.mesh.ring(f.edge))
                .map(|i| self.mesh.point(i))
                .collect();
            let Some(hull) = newton_hull(&points, 0., usize::MAX, self.quirks) else {
                continue;
            };
            for t in &hull.triangles {
                // `AddPolygon` drops a triangle without area.
                let corners = t.map(|i| quantize(hull.points[i as usize]));
                let least = 1. / f64::from(1u32 << 30);
                if doubled_area_squared(corners) < least * least {
                    continue;
                }
                out.extend(corners.map(|p| [p.x, p.y, p.z, f64::from(layer)]));
            }
            layer += 1.;
        }
        out
    }
}

fn doubled_area_squared([a, b, c]: [Vec3; 3]) -> f64 {
    (b - a).cross(c - a).norm_squared()
}

/// `CalculateTriangleConcavity2`: cast rays against the normal from outside
/// the hull to the centers of a triangle and its first four parts.
fn triangle_concavity(hull: &Hull, normal: Vec3, triangle: [Vec3; 3]) -> f64 {
    let step = normal * (4. * hull.diagonal);
    let least = 0.125 * 0.125 * 0.5;
    let mut largest = 0.;
    let mut queue = VecDeque::from([triangle]);
    for _ in 0..5 {
        let Some([p0, p1, p2]) = queue.pop_front() else {
            break;
        };
        let center = (p0 + p1 + p2) * f64::from(1_f32 / 3_f32);
        let part = hull.ray_cast(center + step, center);
        let gap = step * (1. - if part > 1. { 1. } else { part });
        let squared = gap.norm_squared();
        if squared > largest {
            largest = squared;
        }
        if doubled_area_squared([p0, p1, p2]) > least {
            let (p01, p12, p20) = ((p0 + p1) * 0.5, (p1 + p2) * 0.5, (p2 + p0) * 0.5);
            queue.extend([[p0, p01, p20], [p1, p12, p01], [p2, p20, p12]]);
        }
    }
    largest
}

/// `dgMeshEffect::EndPolygon` on triangles of rows xyz and layer: weld the
/// corners and connect the faces. None for a mesh that C++ cannot repair.
fn connect(rows: &[[f64; 4]]) -> Option<Polyhedra> {
    let (points, index) = weld::weld(rows, f64::from(1e-5_f32));
    let mut mesh = Polyhedra::default();
    mesh.points
        .extend(points.iter().map(|p| Vec3::new(p[0], p[1], p[2])));
    for &t in index.as_chunks::<3>().0 {
        let corners = t.map(|i| mesh.points[i as usize]);
        if doubled_area_squared(corners) > f64::from(1e-12_f32) && !mesh.add_triangle(t) {
            let base = mesh.points.len() as u32;
            mesh.points.extend(corners);
            mesh.add_triangle([base, base + 1, base + 2]);
        }
    }
    mesh.finish();
    mesh.repair()?;
    Some(mesh)
}

/// `performHACD` on the corners of triangles. None, where C++ runs out of
/// memory or follows a null pointer, for a mesh with too many faces at one
/// edge or hulls that cannot be connected, and for more than `max_parts`
/// hulls before merging.
pub(super) fn decompose(
    corners: &[Vec3],
    p: &HacdParameters,
    max_parts: usize,
    quirks: bool,
) -> Option<Vec<DecompositionHull>> {
    let (points, index) = fuse(corners, p.fuse_tolerance);
    let points: Vec<Vec3> = points
        .iter()
        .map(|p| Vec3::new(single(p.x), single(p.y), single(p.z)))
        .collect();
    let mesh = build(&points, index.as_chunks::<3>().0)?;
    let concavity = p.concavity.max(1e-5);
    let mut clustering = Clustering::new(mesh, concavity, quirks);
    clustering.join(concavity, p.max_hulls as usize);
    let mut mesh = connect(&clustering.hulls())?;
    drop(clustering);
    let parts = mesh.connected_points();
    if parts.len() > max_parts {
        return None;
    }
    let most = p.max_hull_vertices as usize;
    // C++ keeps a hull without points where a part has no volume, and merging
    // then reads memory that it does not own.
    let mut hulls: Vec<SingleHull> = parts
        .iter()
        .filter_map(|part| match newton_hull(part, 0.00001, most, quirks) {
            Some(hull) => Some(SingleHull::from(&hull)),
            None => quirks.then(SingleHull::default),
        })
        .collect();
    let target = p.max_merged_hulls as usize;
    if hulls.len() > target || p.small_cluster_percent != 0. {
        let threshold = p.small_cluster_percent + f32::EPSILON;
        hulls = merge(hulls, target, threshold, most, quirks);
    }
    let double = |[x, y, z]: [f32; 3]| Vec3::new(x.into(), y.into(), z.into());
    Some(
        hulls
            .into_iter()
            .map(|h| DecompositionHull {
                points: h.points.into_iter().map(double).collect(),
                triangles: h.triangles,
            })
            .collect(),
    )
}

fn single(x: f64) -> f64 {
    f64::from(x as f32)
}
