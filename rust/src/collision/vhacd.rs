//! V-HACD 4.1 as Chrono bundles it (src/chrono_thirdparty/VHACD/VHACD.h, by
//! K. Mamou, with the convex hull of J. Jerez): voxelize a mesh, split the
//! voxels by planes until each part nearly fills its convex hull, and merge
//! hulls down to the requested number.
//!
//! The order of equal costs and of the results follows the containers of
//! libstdc++, so that the hulls equal those of the compiled library.
//! `ChConvexDecompositionVHACD` never selects the best-plane search, the
//! surface and ray fill modes or the asynchronous interface; they are not
//! here.
pub(super) mod googol;
pub(super) mod hull;
mod mesh;

use crate::math::Vec3;
use hull::{convex_hull, mesh_volume, norm, Hull};
use mesh::{bounds, grid_size, FaceTree, Grid, Triangles, Welder};

/// Once a part spans at most this many cells on every axis it is not split.
const MIN_EDGE: u32 = 2;
/// Most parts, as `MaxConvexHullFragments`.
const MAX_PARTS: usize = 100_000;
/// Cells along the longest side. The other sides can have two more, and the
/// far corner of the last cell must fit a 10-bit coordinate.
const MAX_CELLS: usize = 1021;

/// The settings of `ChConvexDecompositionVHACD::SetParameters`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DecompositionParameters {
    /// Most hulls to produce, at least one.
    pub max_hulls: u32,
    /// Most vertices of a hull, at least four.
    pub max_hull_vertices: u32,
    /// Voxel resolution. The grid has `1.5 resolution^0.33` cells along the
    /// longest side, and at least 32.
    pub resolution: u32,
    /// A part is done when its voxels fill its hull to this many percent.
    pub volume_error_percent: f64,
    /// Deepest level of splitting, at most 32.
    pub max_recursion_depth: u32,
    /// Move the hull vertices onto the source mesh where it is near.
    pub shrink_wrap: bool,
}

impl DecompositionParameters {
    /// The default arguments of `SetParameters`, which differ from the
    /// settings of a new object in `max_hulls`.
    pub const SET_PARAMETERS: Self = Self {
        max_hulls: 256,
        max_hull_vertices: 64,
        resolution: 1000,
        volume_error_percent: 1.,
        max_recursion_depth: 10,
        shrink_wrap: true,
    };

    /// Whether every value is in its range.
    pub fn valid(&self) -> bool {
        self.max_hulls > 0
            && self.max_hull_vertices > 3
            && self.volume_error_percent.is_finite()
            && self.volume_error_percent >= 0.
            && self.max_recursion_depth <= 32
            && self.cells() <= MAX_CELLS
    }

    /// Cells along the longest side of the voxel grid.
    pub fn cells(&self) -> usize {
        grid_size(self.resolution)
    }
}

impl Default for DecompositionParameters {
    /// The settings of a new `ChConvexDecompositionVHACD`.
    fn default() -> Self {
        Self {
            max_hulls: 512,
            ..Self::SET_PARAMETERS
        }
    }
}

/// A set of voxels, `VoxelHull`.
struct Part {
    lower: [u32; 3],
    upper: [u32; 3],
    depth: u32,
    surface: Vec<[u16; 3]>,
    /// Voxels that a split plane exposed.
    exposed: Vec<[u16; 3]>,
    interior: Vec<[u16; 3]>,
    hull: Option<Hull>,
    volume: f64,
    error_percent: f64,
}

impl Part {
    fn finish(mut self, grid: &Grid) -> Self {
        // Corners of the surface voxels as `(x << 20) | (y << 10) | z`.
        let mut corners: Vec<u32> = self
            .surface
            .iter()
            .chain(&self.exposed)
            .flat_map(|&v| {
                let [x, y, z] = v.map(u32::from);
                (0..8u32).map(move |i| {
                    ((x + (i & 1)) << 20) | ((y + (i >> 1 & 1)) << 10) | (z + (i >> 2))
                })
            })
            .collect();
        corners.sort_unstable();
        corners.dedup();
        let half = grid.scale * 0.5;
        let origin = grid.origin - Vec3::new(half, half, half);
        let points: Vec<Vec3> = corners
            .into_iter()
            .map(|c| {
                let [x, y, z] = [c >> 20, c >> 10 & 1023, c & 1023].map(f64::from);
                Vec3::new(
                    x * grid.scale + origin.x,
                    y * grid.scale + origin.y,
                    z * grid.scale + origin.z,
                )
            })
            .collect();
        self.hull = convex_hull(&points, points.len());
        self.volume = self
            .hull
            .as_ref()
            .map_or(0., |h| mesh_volume(&h.points, &h.triangles));
        let count = self.interior.len() + self.exposed.len() + self.surface.len();
        let voxels = grid.scale * grid.scale * grid.scale * count as f64;
        self.error_percent = (self.volume - voxels).abs() * 100. / voxels;
        self
    }

    fn whole(grid: &Grid) -> Self {
        Self {
            lower: [0; 3],
            upper: grid.size.map(|n| n - 1),
            depth: 0,
            surface: grid.surface.clone(),
            exposed: Vec::new(),
            interior: grid.interior.clone(),
            hull: None,
            volume: 0.,
            error_percent: 0.,
        }
        .finish(grid)
    }

    /// `IsComplete`.
    fn complete(&self, parameters: &DecompositionParameters) -> bool {
        self.hull.is_none()
            || self.error_percent < parameters.volume_error_percent
            || self.depth > parameters.max_recursion_depth
            || (0..3).all(|i| self.upper[i].wrapping_sub(self.lower[i]) <= MIN_EDGE)
    }

    /// `PerformPlaneSplit`: halve the longest side.
    fn split(&self, grid: &Grid) -> [Self; 2] {
        let d = [0, 1, 2].map(|i| self.upper[i] - self.lower[i]);
        let axis = if d[0] >= d[1] && d[0] >= d[2] {
            0
        } else if d[1] >= d[0] && d[1] >= d[2] {
            1
        } else {
            2
        };
        let location = (self.upper[axis] + 1 + self.lower[axis]) / 2;
        [false, true].map(|above| {
            let (mut lower, mut upper) = (self.lower, self.upper);
            // The layer of voxels next to the plane.
            let border = if above {
                lower[axis] = location + 1;
                location + 1
            } else {
                upper[axis] = location;
                location
            };
            let inside =
                |v: &[u16; 3]| (0..3).all(|i| (lower[i]..=upper[i]).contains(&u32::from(v[i])));
            let select =
                |list: &[[u16; 3]]| -> Vec<_> { list.iter().copied().filter(inside).collect() };
            let (mut exposed, interior): (Vec<_>, Vec<_>) = select(&self.interior)
                .into_iter()
                .partition(|v| u32::from(v[axis]) == border);
            exposed.extend(select(&self.exposed));
            let surface = select(&self.surface);
            let (mut low, mut high) = ([0x7FFF_FFFF; 3], [0; 3]);
            for v in surface.iter().chain(&exposed).chain(&interior) {
                for i in 0..3 {
                    low[i] = low[i].min(u32::from(v[i]));
                    high[i] = high[i].max(u32::from(v[i]));
                }
            }
            Self {
                lower: low,
                upper: high,
                depth: self.depth + 1,
                surface,
                exposed,
                interior,
                hull: None,
                volume: 0.,
                error_percent: 0.,
            }
            .finish(grid)
        })
    }
}

/// A hull during merging, with its bounds inflated by a tenth.
struct Candidate {
    hull: Hull,
    volume: f64,
    bounds: [Vec3; 2],
}

impl Candidate {
    fn new(hull: Hull) -> Self {
        let [lower, upper] = bounds(hull.points.iter().copied());
        let r = norm(lower - upper) * 0.5 * 0.1;
        let r = Vec3::new(r, r, r);
        Self {
            volume: centered_volume(&hull),
            bounds: [lower - r, upper + r],
            hull,
        }
    }

    fn combined(&self, other: &Self) -> Self {
        let points: Vec<Vec3> = [&self.hull.points[..], &other.hull.points].concat();
        Self::new(convex_hull(&points, points.len()).unwrap_or_default())
    }

    fn cost(&self, combined_volume: f64, other: &Self, overall: f64) -> f64 {
        (self.volume + other.volume - combined_volume).abs() / overall
    }

    /// `DoFastCost`: the cost of a pair whose bounds do not meet, from the
    /// volume of both bounds together.
    fn distant_cost(&self, other: &Self, overall: f64) -> Option<f64> {
        let ([al, au], [bl, bu]) = (self.bounds, other.bounds);
        let apart = |a: f64, b: f64, c: f64, d: f64| a > d || c > b;
        if !(apart(al.x, au.x, bl.x, bu.x)
            || apart(al.y, au.y, bl.y, bu.y)
            || apart(al.z, au.z, bl.z, bu.z))
        {
            return None;
        }
        let d = hull::max(au, bu) - hull::min(al, bl);
        Some(self.cost(d.x * d.y * d.z, other, overall))
    }

    /// `PerformMergeCostTask`: the cost from the hull of both.
    fn merge_cost(&self, other: &Self, overall: f64) -> f64 {
        self.cost(self.combined(other).volume, other, overall)
    }
}

/// `ComputeConvexHullVolume`: tetrahedra from the mean of the vertices.
fn centered_volume(hull: &Hull) -> f64 {
    let mut center = Vec3::ZERO;
    for &p in &hull.points {
        center += p;
    }
    center /= hull.points.len() as f64;
    let sum = hull.triangles.iter().fold(0., |sum, t| {
        let [a, b, c] = t.map(|i| hull.points[i as usize] - center);
        sum + a.dot(b.cross(c))
    });
    sum / 6.
}

/// `std::priority_queue` of hull pairs with the lowest cost on top, with the
/// heap operations of libstdc++ for equal costs.
#[derive(Default)]
struct Queue(Vec<(u32, u32, f64)>);

impl Queue {
    fn push(&mut self, item: (u32, u32, f64)) {
        self.0.push(item);
        self.raise(self.0.len() - 1, item);
    }

    fn raise(&mut self, mut hole: usize, item: (u32, u32, f64)) {
        while hole > 0 {
            let parent = (hole - 1) / 2;
            if self.0[parent].2 <= item.2 {
                break;
            }
            self.0[hole] = self.0[parent];
            hole = parent;
        }
        self.0[hole] = item;
    }

    fn pop(&mut self) -> Option<(u32, u32, f64)> {
        let item = self.0.pop()?;
        let Some(&top) = self.0.first() else {
            return Some(item);
        };
        let len = self.0.len();
        let (mut hole, mut child) = (0, 0);
        while child < (len - 1) / 2 {
            child = 2 * (child + 1);
            if self.0[child].2 > self.0[child - 1].2 {
                child -= 1;
            }
            self.0[hole] = self.0[child];
            hole = child;
        }
        if len.is_multiple_of(2) && child == (len - 2) / 2 {
            child = 2 * (child + 1);
            self.0[hole] = self.0[child - 1];
            hole = child - 1;
        }
        self.raise(hole, item);
        Some(top)
    }
}

/// `std::unordered_map` keyed by hull ID: libstdc++ keeps one list in which
/// the keys of a bucket are adjacent. A new key goes to the front of its
/// bucket, or of the list if the bucket is empty.
#[derive(Default)]
struct HullMap {
    order: Vec<u32>,
    hulls: Vec<Option<Candidate>>,
    buckets: u32,
}

/// Bucket counts of the libstdc++ growth policy from an empty map.
const BUCKETS: [u32; 15] = [
    13, 29, 59, 127, 257, 541, 1109, 2357, 5087, 10273, 20753, 42043, 85229, 172_933, 351_061,
];

impl HullMap {
    fn place(order: &mut Vec<u32>, buckets: u32, key: u32) {
        let front = order.iter().position(|k| k % buckets == key % buckets);
        order.insert(front.unwrap_or(0), key);
    }

    fn insert(&mut self, key: u32, hull: Candidate) {
        if self.order.len() as u32 >= self.buckets {
            let next = BUCKETS.into_iter().find(|&b| b > self.buckets);
            self.buckets = next.unwrap_or(self.buckets);
            let mut order = Vec::with_capacity(self.order.len() + 1);
            for &key in &self.order {
                Self::place(&mut order, self.buckets, key);
            }
            self.order = order;
        }
        Self::place(&mut self.order, self.buckets, key);
        if self.hulls.len() <= key as usize {
            self.hulls.resize_with(key as usize + 1, || None);
        }
        self.hulls[key as usize] = Some(hull);
    }

    fn get(&self, key: u32) -> Option<&Candidate> {
        self.hulls.get(key as usize)?.as_ref()
    }

    fn remove(&mut self, key: u32) -> Option<Candidate> {
        self.order.retain(|&k| k != key);
        self.hulls.get_mut(key as usize)?.take()
    }

    fn iter(&self) -> impl Iterator<Item = (u32, &Candidate)> {
        self.order.iter().filter_map(|&k| Some((k, self.get(k)?)))
    }
}

/// `VHACD::Compute`: hulls as points and outward triangles. Points closer
/// than a thousandth of the mesh size are welded first. No hulls for a mesh
/// that welds to nothing. The triangles must index the points and the
/// parameters must be valid. None if the splitting makes more than
/// `max_parts` parts; merging needs memory for each pair of them. The merge
/// queue starts with the pairs in `stale`, empty for a fresh object, and the
/// pairs left after merging are put back there.
pub(super) fn decompose(
    points: &[Vec3],
    triangles: &[[u32; 3]],
    parameters: &DecompositionParameters,
    max_parts: usize,
    stale: &mut Vec<(u32, u32, f64)>,
) -> Option<Vec<(Vec<Vec3>, Triangles)>> {
    let [lower, upper] = bounds(points.iter().copied());
    let center = (upper + lower) * 0.5;
    let d = upper - lower;
    let size = d.x.max(d.y).max(d.z);
    if !size.is_finite() || size <= 0. {
        return Some(Vec::new());
    }
    let mut welder = Welder::default();
    let inverse = 1. / size;
    let mut welded = Vec::new();
    for t in triangles {
        let [a, b, c] = t.map(|i| welder.index((points[i as usize] - center) * inverse, 0.001));
        if a != b && a != c && b != c {
            welded.push([a, b, c]);
        }
    }
    let Some(tree) = FaceTree::new(welder.points, welded) else {
        return Some(Vec::new());
    };
    let grid = Grid::new(&tree, parameters.cells());
    let hulls = split(&grid, parameters, max_parts, stale)?;
    let mut output = Vec::new();
    let vertices = parameters.max_hull_vertices as usize;
    let reach = grid.scale * 4.;
    for mut hull in hulls {
        if hull.points.len() > vertices || parameters.shrink_wrap {
            if parameters.shrink_wrap {
                for p in &mut hull.points {
                    if let Some(q) = tree.closest(*p, reach) {
                        *p = q;
                    }
                }
            }
            if let Some(reduced) = convex_hull(&hull.points, vertices) {
                hull = reduced;
            }
        }
        for p in &mut hull.points {
            *p = *p * size + center;
        }
        output.push((hull.points, hull.triangles));
    }
    Some(output)
}

/// `PerformConvexDecomposition` up to the final hulls in unit scale. The
/// merge queue starts from `stale` and its rest is left there.
fn split(
    grid: &Grid,
    parameters: &DecompositionParameters,
    max_parts: usize,
    stale: &mut Vec<(u32, u32, f64)>,
) -> Option<Vec<Hull>> {
    let whole = Part::whole(grid);
    let overall = whole.volume;
    let mut pending = vec![whole];
    let mut done: Vec<Hull> = Vec::new();
    while !pending.is_empty() {
        if pending.len() + done.len() > max_parts {
            return None;
        }
        let full = pending.len() + done.len() > MAX_PARTS;
        for part in std::mem::take(&mut pending) {
            if full || part.complete(parameters) {
                done.extend(part.hull);
            } else {
                pending.extend(part.split(grid));
            }
        }
    }
    let limit = parameters.max_hulls as usize;
    if done.len() <= limit {
        return Some(done);
    }
    let hulls: Vec<Candidate> = done.into_iter().map(Candidate::new).collect();
    let mut queue = Queue(std::mem::take(stale));
    let mut costs = Vec::new();
    for (i, a) in hulls.iter().enumerate() {
        for (j, b) in hulls[..i].iter().enumerate() {
            let ids = (i as u32 + 1, j as u32 + 1);
            match a.distant_cost(b, overall) {
                Some(cost) => queue.push((ids.0, ids.1, cost)),
                None => costs.push((ids.0, ids.1, a.merge_cost(b, overall))),
            }
        }
    }
    costs.into_iter().for_each(|item| queue.push(item));
    let mut next = hulls.len() as u32;
    let mut map = HullMap::default();
    for (i, hull) in hulls.into_iter().enumerate() {
        map.insert(i as u32 + 1, hull);
    }
    while map.order.len() > limit {
        let Some((a, b, _)) = queue.pop() else {
            break;
        };
        // A pair can name hulls that an earlier merge replaced.
        let (Some(first), Some(second)) = (map.get(a), map.get(b)) else {
            continue;
        };
        let combined = first.combined(second);
        map.remove(a);
        map.remove(b);
        next += 1;
        let mut costs = Vec::new();
        for (id, hull) in map.iter() {
            match combined.distant_cost(hull, overall) {
                Some(cost) => queue.push((next, id, cost)),
                None => costs.push((next, id, combined.merge_cost(hull, overall))),
            }
        }
        costs.into_iter().for_each(|item| queue.push(item));
        map.insert(next, combined);
    }
    *stale = queue.0;
    let order = std::mem::take(&mut map.order);
    let hulls = order
        .into_iter()
        .filter_map(|id| map.remove(id).map(|c| c.hull));
    Some(hulls.collect())
}
