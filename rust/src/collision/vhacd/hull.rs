//! The incremental convex hull of V-HACD (`ConvexHull` and `QuickHull`), with
//! the vertex tree that finds the farthest point in a direction.
//!
//! `surface::ConvexHull` is the general hull of the library. This one exists
//! because the split and merge decisions depend on V-HACD's own tolerances,
//! face order and exact side test, and the replay compares the hull corners
//! in its order. The test `differs_from_surface_hull` names the inputs on
//! which the two builders give other results.
use super::googol::Googol;
use crate::math::Vec3;
use std::{collections::VecDeque, sync::OnceLock};

const CLUSTER: usize = 8;

/// `QuickHull::ComputeConvexHull`: the vertices and outward triangles of the
/// hull of `cloud`, with at most `max_vertices` vertices. None for a cloud
/// without volume.
pub(super) fn convex_hull(cloud: &[Vec3], max_vertices: usize) -> Option<Hull> {
    if cloud.len() < 4 {
        return None;
    }
    let mut builder = Builder::new(cloud)?;
    builder.expand(1e-4, max_vertices);
    let triangles = builder
        .faces
        .iter()
        .filter(|f| !f.deleted)
        .map(|f| f.index)
        .collect();
    Some(Hull {
        points: builder.hull,
        triangles,
    })
}

#[derive(Clone, Debug, Default)]
pub(super) struct Hull {
    pub points: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

struct Node {
    lower: Vec3,
    upper: Vec3,
    children: Option<[usize; 2]>,
    parent: Option<usize>,
    /// Points of a leaf.
    indices: Vec<u32>,
}

struct Face {
    index: [u32; 3],
    twin: [usize; 3],
    marked: bool,
    deleted: bool,
    /// Still to be visited.
    boundary: bool,
}

struct Builder {
    points: Vec<Vec3>,
    used: Vec<bool>,
    nodes: Vec<Node>,
    diagonal: f64,
    hull: Vec<Vec3>,
    faces: Vec<Face>,
}

fn component(v: Vec3, axis: usize) -> f64 {
    [v.x, v.y, v.z][axis]
}

pub(super) fn norm(v: Vec3) -> f64 {
    v.norm_squared().sqrt()
}

/// `std::min` and `std::max` of each component, which keep the first value
/// of a tie.
pub(super) fn min(a: Vec3, b: Vec3) -> Vec3 {
    let f = |a: f64, b: f64| if b < a { b } else { a };
    Vec3::new(f(a.x, b.x), f(a.y, b.y), f(a.z, b.z))
}

pub(super) fn max(a: Vec3, b: Vec3) -> Vec3 {
    let f = |a: f64, b: f64| if a < b { b } else { a };
    Vec3::new(f(a.x, b.x), f(a.y, b.y), f(a.z, b.z))
}

fn squares(v: Vec3) -> Vec3 {
    Vec3::new(v.x * v.x, v.y * v.y, v.z * v.z)
}

fn splat(x: f64) -> Vec3 {
    Vec3::new(x, x, x)
}

/// 128 directions from two subdivisions of an octahedron, in bit-reversed
/// order so that the first ones are spread out.
fn directions() -> &'static [Vec3; 128] {
    static NORMALS: OnceLock<[Vec3; 128]> = OnceLock::new();
    fn tessellate(level: u32, p: [Vec3; 3], count: &mut u32, out: &mut [Vec3; 128]) {
        let [p0, p1, p2] = p;
        if level == 0 {
            let n = (p1 - p0).cross(p2 - p0);
            out[(*count).reverse_bits() as usize >> 25] = n * (1. / norm(n));
            *count += 1;
            return;
        }
        let middle = |a: Vec3, b: Vec3| {
            let m = a + b;
            m * (1. / norm(m))
        };
        let (p01, p12, p20) = (middle(p0, p1), middle(p1, p2), middle(p2, p0));
        for corner in [
            [p0, p01, p20],
            [p1, p12, p01],
            [p2, p20, p12],
            [p01, p12, p20],
        ] {
            tessellate(level - 1, corner, count, out);
        }
    }
    NORMALS.get_or_init(|| {
        let mut out = [Vec3::ZERO; 128];
        let mut count = 0;
        let (p0, p1) = (Vec3::X, Vec3::new(-1., 0., 0.));
        let (p2, p3) = (Vec3::Y, Vec3::new(0., -1., 0.));
        let (p4, p5) = (Vec3::Z, Vec3::new(0., 0., -1.));
        for face in [
            [p4, p0, p2],
            [p0, p5, p2],
            [p5, p1, p2],
            [p1, p4, p2],
            [p0, p4, p3],
            [p5, p0, p3],
            [p1, p5, p3],
            [p4, p1, p3],
        ] {
            tessellate(2, face, &mut count, &mut out);
        }
        out
    })
}

/// The determinant of three rows with the bound of its rounding error.
fn determinant(m: [Vec3; 3]) -> (f64, f64) {
    let (mut det, mut error) = (0., 0.);
    let [a, b, c] = m;
    let mut term = |p: f64, q: f64, factor: f64, sign: f64| {
        error += (p.abs() + q.abs()) * factor.abs();
        det += sign * ((p - q) * factor);
    };
    term(a.y * b.z, a.z * b.y, c.x, 1.);
    term(a.x * b.z, a.z * b.x, c.y, -1.);
    term(a.x * b.y, a.y * b.x, c.z, 1.);
    (det, error)
}

/// `ComputeMeshVolume`.
pub(super) fn mesh_volume(points: &[Vec3], triangles: &[[u32; 3]]) -> f64 {
    let sum = triangles.iter().fold(0., |sum, t| {
        sum + determinant(t.map(|i| points[i as usize])).0
    });
    (sum * (1. / 6.)).abs()
}

/// Twice the signed area times height of `p` over a face: negative outside.
fn side(hull: &[Vec3], face: &Face, p: Vec3) -> f64 {
    let [p0, p1, p2] = face.index.map(|i| hull[i as usize]);
    let (det, error) = determinant([p2 - p0, p1 - p0, p - p0]);
    if det.abs() > error * (1. / f64::from(1 << 24)) {
        return det;
    }
    let exact = |v: Vec3| [v.x, v.y, v.z].map(Googol::from);
    let origin = exact(p0);
    let from_origin = |v: Vec3| {
        let v = exact(v);
        [v[0] - origin[0], v[1] - origin[1], v[2] - origin[2]]
    };
    let [a, b, c] = [from_origin(p2), from_origin(p1), from_origin(p)];
    let mut det = Googol::from(0.);
    det = det + (a[1] * b[2] - a[2] * b[1]) * c[0];
    det = det - (a[0] * b[2] - a[2] * b[0]) * c[1];
    det = det + (a[0] * b[1] - a[1] * b[0]) * c[2];
    det.into()
}

impl Builder {
    /// Sort and weld equal points, build the vertex tree and find the first
    /// tetrahedron. None if there is none.
    fn new(cloud: &[Vec3]) -> Option<Self> {
        let mut points = cloud.to_vec();
        points.sort_by(|a, b| {
            let order = |a: f64, b: f64| a.partial_cmp(&b).unwrap_or(std::cmp::Ordering::Equal);
            order(a.x, b.x)
                .then_with(|| order(a.y, b.y))
                .then_with(|| order(a.z, b.z))
        });
        points.dedup();
        if points.len() < 4 {
            return None;
        }
        let mut builder = Self {
            used: vec![false; points.len()],
            points,
            nodes: Vec::new(),
            diagonal: 0.,
            hull: Vec::new(),
            faces: Vec::new(),
        };
        let mut root = builder.build_tree(None, 0, builder.points.len());
        let size = builder.nodes[root].upper - builder.nodes[root].lower;
        builder.diagonal = norm(size);
        builder.tetrahedron(&mut root)?;
        Some(builder)
    }

    fn build_tree(&mut self, parent: Option<usize>, start: usize, count: usize) -> usize {
        let id = self.nodes.len();
        let points = &mut self.points[start..start + count];
        let (mut lower, mut upper) = (splat(1e15), splat(-1e15));
        let (mut median, mut variance) = (Vec3::ZERO, Vec3::ZERO);
        for &p in points.iter() {
            lower = min(lower, p);
            upper = max(upper, p);
            median += p;
            variance += squares(p);
        }
        // Inflate the box slightly, by the C++ single-precision constant.
        let slack = splat(f64::from(1e-3_f32));
        let leaf = count <= CLUSTER;
        self.nodes.push(Node {
            lower: lower - slack,
            upper: upper + slack,
            children: None,
            parent,
            indices: if leaf {
                (start as u32..(start + count) as u32).collect()
            } else {
                Vec::new()
            },
        });
        if leaf {
            return id;
        }
        variance = variance * count as f64 - squares(median);
        let (mut axis, mut largest) = (0, -1e10);
        for i in 0..3 {
            if component(variance, i) > largest {
                (axis, largest) = (i, component(variance, i));
            }
        }
        let middle = component(median * (1. / count as f64), axis);
        let (mut i0, mut i1) = (0isize, count as isize - 1);
        loop {
            while i0 <= i1 && component(points[i0 as usize], axis) <= middle {
                i0 += 1;
            }
            while i1 >= i0 && component(points[i1 as usize], axis) >= middle {
                i1 -= 1;
            }
            if i0 < i1 {
                points.swap(i0 as usize, i1 as usize);
                i0 += 1;
                i1 -= 1;
            }
            if i0 > i1 {
                break;
            }
        }
        let mut split = i0 as usize;
        if split == 0 || split >= count - 1 {
            split = count / 2;
        }
        let left = self.build_tree(Some(id), start, split);
        let right = self.build_tree(Some(id), start + split, count - split);
        self.nodes[id].children = Some([left, right]);
        id
    }

    /// `SupportVertex`: the unused point farthest along `direction`. Used
    /// points leave their leaves on the way and empty leaves leave the tree.
    fn support(&mut self, root: &mut usize, direction: Vec3) -> Option<usize> {
        let reach = |node: &Node| {
            let pick = |d: f64, lower: f64, upper: f64| if d > 0. { upper } else { lower };
            Vec3::new(
                pick(direction.x, node.lower.x, node.upper.x),
                pick(direction.y, node.lower.y, node.upper.y),
                pick(direction.z, node.lower.z, node.upper.z),
            )
            .dot(direction)
        };
        let mut stack = vec![(*root, 1e20)];
        let (mut best, mut farthest) = (None, -1e20);
        while let Some((id, bound)) = stack.pop() {
            if bound <= farthest {
                continue;
            }
            if let Some([left, right]) = self.nodes[id].children {
                let (l, r) = (reach(&self.nodes[left]), reach(&self.nodes[right]));
                // The farther box is explored first.
                if r >= l {
                    stack.extend([(left, l), (right, r)]);
                } else {
                    stack.extend([(right, r), (left, l)]);
                }
                continue;
            }
            let mut i = 0;
            while i < self.nodes[id].indices.len() {
                let k = self.nodes[id].indices[i] as usize;
                if self.used[k] {
                    self.nodes[id].indices.swap_remove(i);
                    continue;
                }
                let distance = self.points[k].dot(direction);
                if distance > farthest {
                    (best, farthest) = (Some(k), distance);
                }
                i += 1;
            }
            if self.nodes[id].indices.is_empty() {
                self.unlink(id, root);
            }
        }
        best
    }

    /// Put the sibling of an empty leaf in the place of their parent.
    fn unlink(&mut self, leaf: usize, root: &mut usize) {
        let Some(parent) = self.nodes[leaf].parent else {
            return;
        };
        let Some([left, right]) = self.nodes[parent].children else {
            return;
        };
        let sibling = if left != leaf { left } else { right };
        let grandparent = self.nodes[parent].parent;
        self.nodes[sibling].parent = grandparent;
        match grandparent {
            Some(g) => {
                if let Some(children) = &mut self.nodes[g].children {
                    let slot = usize::from(children[1] == parent);
                    children[slot] = sibling;
                }
            }
            None => *root = sibling,
        }
    }

    fn take(&mut self, index: usize) {
        self.hull.push(self.points[index]);
        self.used[index] = true;
    }

    fn tetrahedron(&mut self, root: &mut usize) -> Option<()> {
        let normals = directions();
        let area = 1e-4 * self.diagonal * self.diagonal;
        let volume = 1e-6 * self.diagonal * self.diagonal;
        let first = self.support(root, normals[0])?;
        self.take(first);
        let origin = self.hull[0];
        let mut e1 = Vec3::ZERO;
        for &n in &normals[1..] {
            let i = self.support(root, n)?;
            e1 = self.points[i] - origin;
            if e1.norm_squared() > area {
                self.take(i);
                break;
            }
        }
        if self.hull.len() < 2 {
            return None;
        }
        let mut normal = Vec3::ZERO;
        for &n in &normals[2..] {
            let i = self.support(root, n)?;
            normal = e1.cross(self.points[i] - origin);
            if norm(normal) > area {
                self.take(i);
                break;
            }
        }
        if self.hull.len() < 3 {
            return None;
        }
        for n in [normal, -normal]
            .into_iter()
            .chain(normals[3..].iter().copied())
        {
            let i = self.support(root, n)?;
            if normal.dot(self.points[i] - origin).abs() > volume {
                self.take(i);
                break;
            }
        }
        let [p0, p1, p2, p3] = self.hull[..] else {
            return None;
        };
        if (p3 - p0).dot((p1 - p0).cross(p2 - p0)) > 0. {
            self.hull.swap(2, 3);
        }
        Some(())
    }

    fn add_face(&mut self, index: [u32; 3]) -> usize {
        self.faces.push(Face {
            index,
            twin: [usize::MAX; 3],
            marked: false,
            deleted: false,
            boundary: true,
        });
        self.faces.len() - 1
    }

    /// `CalculateConvexHull3D`: add the farthest point outside a face until
    /// every face is within `tolerance` of the points or the count is reached.
    fn expand(&mut self, tolerance: f64, max_vertices: usize) {
        let tolerance = tolerance * self.diagonal;
        for index in [[0, 1, 2], [0, 2, 3], [2, 1, 3], [1, 0, 3]] {
            self.add_face(index);
        }
        for (face, twin) in [[3, 2, 1], [0, 2, 3], [0, 3, 1], [0, 1, 2]]
            .into_iter()
            .enumerate()
        {
            self.faces[face].twin = twin;
        }
        // The front receives new faces and the back is visited next.
        let mut boundary: VecDeque<usize> = (0..4).collect();
        // C++ starts from the first node even if a leaf below it was unlinked.
        let mut root = 0;
        let mut left = self.points.len().min(max_vertices).saturating_sub(4);
        while left > 0 {
            let Some(id) = boundary.pop_back() else {
                break;
            };
            if !self.faces[id].boundary {
                continue;
            }
            self.faces[id].boundary = false;
            let [p0, p1, p2] = self.faces[id].index.map(|i| self.hull[i as usize]);
            let normal = (p1 - p0).cross(p2 - p0);
            let offset = -normal.dot(p0);
            let squared = normal.norm_squared();
            if squared <= 1e-16 {
                continue;
            }
            let scale = 1. / squared.sqrt();
            let (normal, offset) = (normal * scale, offset * scale);
            let Some(index) = self.support(&mut root, normal) else {
                continue;
            };
            let p = self.points[index];
            if normal.dot(p) + offset < tolerance || side(&self.hull, &self.faces[id], p) >= 0. {
                continue;
            }
            // The faces that see the point, connected through their twins.
            let mut stack = vec![id];
            let mut visible = Vec::new();
            while let Some(f) = stack.pop() {
                if !self.faces[f].marked && side(&self.hull, &self.faces[f], p) < 0. {
                    visible.push(f);
                    self.faces[f].marked = true;
                    let twins = self.faces[f].twin;
                    stack.extend(twins.into_iter().filter(|&t| !self.faces[t].marked));
                }
            }
            let apex = self.hull.len() as u32;
            self.take(index);
            // A cone of new faces from the point to the visible border.
            let mut cone = Vec::new();
            for &f in &visible {
                for j in 0..3 {
                    let twin = self.faces[f].twin[j];
                    if self.faces[twin].marked {
                        continue;
                    }
                    let [a, b] = [j, (j + 1) % 3].map(|j| self.faces[f].index[j]);
                    let new = self.add_face([apex, a, b]);
                    boundary.push_front(new);
                    self.faces[new].twin[1] = twin;
                    for slot in &mut self.faces[twin].twin {
                        if *slot == f {
                            *slot = new;
                        }
                    }
                    cone.push(new);
                }
            }
            for (i, &a) in cone.iter().enumerate() {
                let index = self.faces[a].index;
                let find = |faces: &[Face], from: usize, to: usize| {
                    cone[i + 1..]
                        .iter()
                        .copied()
                        .find(|&b| faces[b].index[to] == index[from])
                };
                if let Some(b) = find(&self.faces, 2, 1) {
                    self.faces[a].twin[2] = b;
                    self.faces[b].twin[0] = a;
                }
                if let Some(b) = find(&self.faces, 1, 2) {
                    self.faces[a].twin[0] = b;
                    self.faces[b].twin[2] = a;
                }
            }
            for f in visible {
                self.faces[f].boundary = false;
                self.faces[f].deleted = true;
            }
            left -= 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::HullPoints;

    /// Both builders give the same solid, but not the same output, so both
    /// stay. On a cloud where no tolerance or cap acts, the vertex order and
    /// the faces differ: the decomposition replay compares the hull corners
    /// in V-HACD's order bit for bit, which no parameter of the general hull
    /// gives. Beyond that, V-HACD drops a point within 1e-4 of the diagonal
    /// outside a face, caps the vertex count and accepts more than 4096
    /// points.
    #[test]
    fn differs_from_surface_hull() {
        let surface = |cloud: Vec<Vec3>| {
            HullPoints::new(cloud)
                .and_then(HullPoints::triangulate)
                .map(|h| (h.mesh().vertices().to_vec(), h.mesh().faces().len()))
        };
        let vhacd = |cloud: &[Vec3], cap| convex_hull(cloud, cap).map(|h| h.points);
        // A tetrahedron with one point above each face: no point is near a
        // face plane and the cap is not reached.
        let mut cloud = vec![
            Vec3::new(0., 0., 0.),
            Vec3::new(1., 0., 0.),
            Vec3::new(0., 1., 0.),
            Vec3::new(0., 0., 1.),
        ];
        cloud.extend([
            Vec3::new(0.3, 0.3, -0.2),
            Vec3::new(0.3, -0.2, 0.3),
            Vec3::new(-0.2, 0.3, 0.3),
            Vec3::new(0.45, 0.45, 0.45),
        ]);
        let (general, faces) = surface(cloud.clone()).unwrap();
        let ours = vhacd(&cloud, 64).unwrap();
        assert_eq!((general.len(), ours.len(), faces), (8, 8, 12));
        let sorted = |mut v: Vec<Vec3>| {
            v.sort_by(|a, b| [a.x, a.y, a.z].partial_cmp(&[b.x, b.y, b.z]).unwrap());
            v
        };
        assert_eq!(sorted(general.clone()), sorted(ours.clone()));
        assert_ne!(general, ours);

        let cube: Vec<Vec3> = (0..8)
            .map(|i| Vec3::new(f64::from(i & 1), f64::from(i >> 1 & 1), f64::from(i >> 2)))
            .collect();
        // A point 5e-5 above the centre of the top face.
        let mut bump = cube.clone();
        bump.push(Vec3::new(0.5, 0.5, 1. + 5e-5));
        assert_eq!(surface(bump.clone()).map(|h| h.0.len()), Some(9));
        assert_eq!(vhacd(&bump, 64).map(|p| p.len()), Some(8));
        // A vertex cap of 6 on the eight corners.
        assert_eq!(vhacd(&cube, 6).map(|p| p.len()), Some(6));
        // 4097 points on a sphere.
        let sphere: Vec<Vec3> = (0..4097)
            .map(|i| {
                let z = 1. - 2. * (f64::from(i) + 0.5) / 4097.;
                let a = f64::from(i) * 2.399_963_229_728_653;
                let r = (1. - z * z).sqrt();
                Vec3::new(r * a.cos(), r * a.sin(), z)
            })
            .collect();
        assert!(surface(sphere.clone()).is_none());
        assert_eq!(vhacd(&sphere, 64).map(|p| p.len()), Some(64));
    }
}
