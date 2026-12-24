//! Input side of V-HACD: vertex welding (`VertexIndex`), the closest point on
//! the source mesh (`AABBTree`) and the voxel grid (`Volume`).
use super::hull::{max, min};
use crate::math::Vec3;

pub(super) type Triangles = Vec<[u32; 3]>;

fn axis_value(v: Vec3, axis: usize) -> f64 {
    [v.x, v.y, v.z][axis]
}

/// `std::max_element`: the first of equal components.
fn longest_axis(v: Vec3) -> usize {
    let mut axis = 0;
    for i in 1..3 {
        if axis_value(v, axis) < axis_value(v, i) {
            axis = i;
        }
    }
    axis
}

/// Bounds of points, `BoundsAABB`.
pub(super) fn bounds(points: impl IntoIterator<Item = Vec3>) -> [Vec3; 2] {
    let big = f64::from(f32::MAX);
    let start = [Vec3::new(big, big, big), Vec3::new(-big, -big, -big)];
    points
        .into_iter()
        .fold(start, |[lower, upper], p| [min(lower, p), max(upper, p)])
}

/// `VertexIndex` and its `KdTree`: a point within `radius` of an earlier one
/// takes the index of the nearest.
#[derive(Default)]
pub(super) struct Welder {
    pub points: Vec<Vec3>,
    children: Vec<[Option<u32>; 2]>,
}

impl Welder {
    pub fn index(&mut self, p: Vec3, radius: f64) -> u32 {
        if let Some(found) = self.nearest(p, radius) {
            return found;
        }
        let id = self.points.len() as u32;
        self.points.push(p);
        self.children.push([None; 2]);
        if id == 0 {
            return id;
        }
        let (mut at, mut axis) = (0usize, 0);
        loop {
            let position = axis_value(self.points[at], axis);
            let side = usize::from(axis_value(p, axis) > position);
            match self.children[at][side] {
                Some(next) => at = next as usize,
                None => {
                    self.children[at][side] = Some(id);
                    break;
                }
            }
            axis = (axis + 1) % 3;
        }
        id
    }

    fn nearest(&self, p: Vec3, radius: f64) -> Option<u32> {
        let mut found: Option<(u32, f64)> = None;
        let mut stack = Vec::new();
        if !self.points.is_empty() {
            stack.push((0u32, 0usize));
        }
        while let Some((id, axis)) = stack.pop() {
            let d = p - self.points[id as usize];
            let distance = d.norm_squared();
            if distance < radius * radius && found.is_none_or(|(_, best)| distance < best) {
                found = Some((id, distance));
            }
            let along = axis_value(d, axis);
            let [left, right] = self.children[id as usize];
            let (near, far) = if along <= 0. {
                (left, right)
            } else {
                (right, left)
            };
            let next = (axis + 1) % 3;
            // The near side is searched first, so it goes on top.
            stack.extend(far.filter(|_| along.abs() < radius).map(|n| (n, next)));
            stack.extend(near.map(|n| (n, next)));
        }
        found.map(|(id, _)| id)
    }
}

struct Node {
    bounds: [Vec3; 2],
    /// First of two children, or the range of a leaf.
    content: Content,
}

enum Content {
    Children(usize),
    Faces(usize, usize),
}

/// `AABBTree` over the triangles of the source mesh.
pub(super) struct FaceTree {
    points: Vec<Vec3>,
    triangles: Triangles,
    faces: Vec<u32>,
    nodes: Vec<Node>,
}

/// `std::nth_element` of libstdc++ (`__introselect`), so that ties in the
/// closest point query meet the faces in the C++ order.
fn nth_element(items: &mut [u32], nth: usize, less: &impl Fn(u32, u32) -> bool) {
    let (mut first, mut last) = (0, items.len());
    if first == last || nth == last {
        return;
    }
    let mut depth = 2 * items.len().ilog2();
    while last - first > 3 {
        if depth == 0 {
            // C++ selects with a heap here; the order within the halves differs.
            break;
        }
        depth -= 1;
        let (a, b, c) = (first + 1, first + (last - first) / 2, last - 1);
        let (x, y, z) = (items[a], items[b], items[c]);
        let median = if less(x, y) {
            if less(y, z) {
                b
            } else if less(x, z) {
                c
            } else {
                a
            }
        } else if less(x, z) {
            a
        } else if less(y, z) {
            c
        } else {
            b
        };
        items.swap(first, median);
        let pivot = items[first];
        let (mut i, mut j) = (first + 1, last);
        let cut = loop {
            while less(items[i], pivot) {
                i += 1;
            }
            j -= 1;
            while less(pivot, items[j]) {
                j -= 1;
            }
            if i >= j {
                break i;
            }
            items.swap(i, j);
            i += 1;
        };
        if cut <= nth {
            first = cut;
        } else {
            last = cut;
        }
    }
    items[first..last].sort_by(|&a, &b| {
        if less(a, b) {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        }
    });
}

impl FaceTree {
    /// None for a mesh without triangles.
    pub fn new(points: Vec<Vec3>, triangles: Triangles) -> Option<Self> {
        if triangles.is_empty() {
            return None;
        }
        let count = triangles.len();
        let mut tree = Self {
            points,
            faces: (0..count as u32).collect(),
            triangles,
            nodes: Vec::new(),
        };
        tree.nodes.push(tree.node(0, count));
        tree.build(0, 0, count);
        Some(tree)
    }

    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    pub fn corners(&self, face: usize) -> [Vec3; 3] {
        self.triangles[face].map(|i| self.points[i as usize])
    }

    pub fn len(&self) -> usize {
        self.triangles.len()
    }

    fn node(&self, start: usize, count: usize) -> Node {
        let faces = &self.faces[start..start + count];
        Node {
            bounds: bounds(faces.iter().flat_map(|&f| self.corners(f as usize))),
            content: Content::Faces(start, count),
        }
    }

    fn build(&mut self, id: usize, start: usize, count: usize) {
        if count <= 6 {
            return;
        }
        let [lower, upper] = self.nodes[id].bounds;
        let axis = longest_axis(upper - lower);
        let center = |face: u32| {
            let [a, b, c] =
                self.triangles[face as usize].map(|i| axis_value(self.points[i as usize], axis));
            (a + b + c) / 3.
        };
        let less = |a: u32, b: u32| {
            let (x, y) = (center(a), center(b));
            if x == y {
                a < b
            } else {
                x < y
            }
        };
        let half = count / 2;
        nth_element(&mut self.faces[start..start + count], half, &less);
        let first = self.nodes.len();
        for (start, count) in [(start, half), (start + half, count - half)] {
            let node = self.node(start, count);
            self.nodes.push(node);
        }
        self.nodes[id].content = Content::Children(first);
        self.build(first, start, half);
        self.build(first + 1, start + half, count - half);
    }

    /// `GetClosestPointWithinDistance`.
    pub fn closest(&self, p: Vec3, distance: f64) -> Option<Vec3> {
        let mut best = distance * distance;
        let mut found = None;
        self.visit(0, p, &mut best, &mut found);
        found
    }

    fn visit(&self, id: usize, p: Vec3, best: &mut f64, found: &mut Option<Vec3>) {
        match self.nodes[id].content {
            Content::Children(first) => {
                let [a, b] = [first, first + 1].map(|child| {
                    let [lower, upper] = self.nodes[child].bounds;
                    ((p - min(max(p, lower), upper)).norm_squared(), child)
                });
                for (distance, child) in if b.0 < a.0 { [b, a] } else { [a, b] } {
                    if distance < *best {
                        self.visit(child, p, best, found);
                    }
                }
            }
            Content::Faces(start, count) => {
                for &face in &self.faces[start..start + count] {
                    let q = closest_on_triangle(self.corners(face as usize), p);
                    let distance = (q - p).norm_squared();
                    if distance < *best {
                        (*best, *found) = (distance, Some(q));
                    }
                }
            }
        }
    }
}

/// `ClosestPointOnTriangle`, with the C++ arithmetic.
fn closest_on_triangle([a, b, c]: [Vec3; 3], p: Vec3) -> Vec3 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0. && d2 <= 0. {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0. && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. {
        return a + (d1 / (d1 - d3)) * ab;
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0. && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. {
        return a + (d2 / (d2 - d6)) * ac;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0. && (d4 - d3) >= 0. && (d5 - d6) >= 0. {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + w * (c - b);
    }
    let scale = 1. / (va + vb + vc);
    a + ab * (vb * scale) + ac * (vc * scale)
}

/// Grid cells along the longest side for a voxel resolution.
pub(super) fn grid_size(resolution: u32) -> usize {
    ((f64::from(resolution).powf(0.33) * 1.5) as usize).max(32)
}

#[derive(Clone, Copy, PartialEq)]
enum Cell {
    Unknown,
    Outside,
    Surface,
}

/// `Volume` after a flood fill from the outside.
pub(super) struct Grid {
    pub scale: f64,
    pub origin: Vec3,
    pub size: [u32; 3],
    pub surface: Vec<[u16; 3]>,
    pub interior: Vec<[u16; 3]>,
}

impl Grid {
    /// `Volume::Voxelize` with `cells` along the longest side.
    pub fn new(mesh: &FaceTree, cells: usize) -> Self {
        let [origin, upper] = bounds(mesh.points().iter().copied());
        let d = upper - origin;
        let n = cells as f64;
        let other = |x: f64, longest: f64| 2 + (n * x / longest) as usize;
        let (r, size) = if d.x >= d.y && d.x >= d.z {
            (d.x, [cells, other(d.y, d.x), other(d.z, d.x)])
        } else if d.y >= d.x && d.y >= d.z {
            (d.y, [other(d.x, d.y), cells, other(d.z, d.y)])
        } else {
            (d.z, [other(d.x, d.z), other(d.y, d.z), cells])
        };
        let last = (cells - 1) as f64;
        let (scale, inverse) = (r / last, last / r);
        let [ni, nj, nk] = size;
        let at = |i: usize, j: usize, k: usize| k + j * nk + i * nj * nk;
        let mut data = vec![Cell::Unknown; ni * nj * nk];
        let mut surface = Vec::new();
        for face in 0..mesh.len() {
            let p = mesh.corners(face).map(|p| (p - origin) * inverse);
            let range = |axis: usize| {
                let cell = p.map(|p| (axis_value(p, axis) + 0.5) as usize);
                let low = cell.into_iter().min().unwrap_or(0).saturating_sub(1);
                let high = cell.into_iter().max().unwrap_or(0) + 1;
                low..high.min(size[axis])
            };
            for i in range(0) {
                for j in range(1) {
                    for k in range(2) {
                        let center = Vec3::new(i as f64, j as f64, k as f64);
                        if data[at(i, j, k)] == Cell::Unknown && overlaps(center, p) {
                            data[at(i, j, k)] = Cell::Surface;
                            surface.push([i, j, k].map(|x| x as u16));
                        }
                    }
                }
            }
        }
        // The cells that a path of empty cells joins to the border are outside.
        let mut stack = Vec::new();
        for i in 0..ni {
            for j in 0..nj {
                for k in 0..nk {
                    let border = [(i, ni), (j, nj), (k, nk)]
                        .into_iter()
                        .any(|(x, n)| x == 0 || x == n - 1);
                    if border && data[at(i, j, k)] == Cell::Unknown {
                        data[at(i, j, k)] = Cell::Outside;
                        stack.push([i, j, k]);
                    }
                }
            }
        }
        while let Some(cell) = stack.pop() {
            for axis in 0..3 {
                for step in [usize::MAX, 1] {
                    let mut next = cell;
                    next[axis] = next[axis].wrapping_add(step);
                    if next[axis] < size[axis] {
                        let value = &mut data[at(next[0], next[1], next[2])];
                        if *value == Cell::Unknown {
                            *value = Cell::Outside;
                            stack.push(next);
                        }
                    }
                }
            }
        }
        let mut interior = Vec::new();
        for i in 0..ni {
            for j in 0..nj {
                for k in 0..nk {
                    if data[at(i, j, k)] == Cell::Unknown {
                        interior.push([i, j, k].map(|x| x as u16));
                    }
                }
            }
        }
        Self {
            scale,
            origin,
            size: size.map(|x| x as u32),
            surface,
            interior,
        }
    }
}

/// `TriBoxOverlap` for a unit cell: the separating axis test of a triangle.
fn overlaps(center: Vec3, triangle: [Vec3; 3]) -> bool {
    let half = 0.5;
    let v = triangle.map(|p| p - center);
    let e = [v[1] - v[0], v[2] - v[1], v[0] - v[2]];
    // The two vertices that differ along each of the nine cross products.
    let pairs = [
        [[0, 2], [0, 2], [1, 2]],
        [[0, 2], [0, 2], [0, 1]],
        [[0, 1], [0, 1], [1, 2]],
    ];
    for (e, pairs) in e.into_iter().zip(pairs) {
        let [ex, ey, ez] = [e.x.abs(), e.y.abs(), e.z.abs()];
        let axes = [
            (e.z, -e.y, 1, 2, ez, ey),
            (-e.z, e.x, 0, 2, ez, ex),
            (e.y, -e.x, 0, 1, ey, ex),
        ];
        for ((a, b, m, n, fa, fb), [p, q]) in axes.into_iter().zip(pairs) {
            let project = |i: usize| a * axis_value(v[i], m) + b * axis_value(v[i], n);
            let (p, q) = (project(p), project(q));
            let reach = fa * half + fb * half;
            if p.min(q) > reach || p.max(q) < -reach {
                return false;
            }
        }
    }
    for axis in 0..3 {
        let [a, b, c] = v.map(|v| axis_value(v, axis));
        if a.min(b).min(c) > half || a.max(b).max(c) < -half {
            return false;
        }
    }
    // The plane of the triangle against the corners along its normal.
    let normal = e[0].cross(e[1]);
    let corner = |sign: f64| {
        let pick = |n: f64, v: f64| {
            if n > 0. {
                -sign * half - v
            } else {
                sign * half - v
            }
        };
        Vec3::new(
            pick(normal.x, v[0].x),
            pick(normal.y, v[0].y),
            pick(normal.z, v[0].z),
        )
    };
    normal.dot(corner(1.)) <= 0. && normal.dot(corner(-1.)) >= 0.
}
