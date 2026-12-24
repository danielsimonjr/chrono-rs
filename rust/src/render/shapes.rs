// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Vertex buffers of the display shapes, following `ShapeBuilder` in
//! `chrono_vsg/utils/ChShapeBuilderVSG.cpp` and the Irrlicht barrel mesh.
//!
//! The unit shapes have a radius or half length of one. An instance scales them,
//! so all boxes of a scene share one buffer.
use crate::{math::Vec3, surface::TriangleMesh};
use std::{collections::HashMap, f64::consts::PI};

/// The default number of divisions of `ShapeBuilder`.
pub const DIVISIONS: usize = 24;

/// Largest vertex count of one shape.
pub const MAX_VERTICES: usize = 1 << 22;

/// Indexed triangles with one normal and one texture coordinate per vertex.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Geometry {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uv: Vec<[f32; 2]>,
    pub indices: Vec<u32>,
}

fn xyz(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

impl Geometry {
    fn vertex(&mut self, p: Vec3, n: Vec3, u: f64, v: f64) {
        self.positions.push(xyz(p));
        self.normals.push(xyz(n));
        self.uv.push([u as f32, v as f32]);
    }

    fn triangles<const N: usize>(&mut self, corners: [usize; N]) {
        self.indices.extend(corners.map(|k| k as u32));
    }

    /// Two triangles for each cell of a grid whose second index runs first.
    fn grid(&mut self, first: usize, columns: usize, rows: usize, flip: bool) {
        for i in 0..columns {
            for j in 0..rows {
                let k1 = first + (rows + 1) * i + j;
                let (k2, k4) = (k1 + 1, k1 + rows + 1);
                let k3 = k4 + 1;
                self.triangles(if flip {
                    [k1, k3, k2, k1, k4, k3]
                } else {
                    [k1, k2, k3, k1, k3, k4]
                });
            }
        }
    }

    /// Triangles between two rings of `n + 1` vertices.
    fn wall(&mut self, first: usize, n: usize) {
        for k in first..first + n {
            let top = k + n + 1;
            self.triangles([k, top, k + 1, k + 1, top, top + 1]);
        }
    }

    fn fan(&mut self, first: usize, n: usize, flip: bool) {
        for k in 1..n {
            let (a, b) = if flip { (k + 1, k) } else { (k, k + 1) };
            self.triangles([first, first + a, first + b]);
        }
    }

    /// Whether each value is finite and each index has a vertex.
    pub fn valid(&self) -> bool {
        let n = self.positions.len();
        n <= MAX_VERTICES
            && self.normals.len() == n
            && self.uv.len() == n
            && self.indices.len().is_multiple_of(3)
            && self.indices.iter().all(|&i| (i as usize) < n)
            && self
                .positions
                .iter()
                .chain(&self.normals)
                .flatten()
                .chain(self.uv.iter().flatten())
                .all(|v| v.is_finite())
    }
}

/// The cube with a half length of one, in face order -Y, +Y, -X, +X, -Z, +Z.
fn cube(uv: [[[f64; 2]; 4]; 6]) -> Geometry {
    // The normal, the first corner and the two edges of each face.
    const FACES: [[[f64; 3]; 4]; 6] = [
        [[0., -1., 0.], [-1., -1., -1.], [2., 0., 0.], [0., 0., 2.]],
        [[0., 1., 0.], [1., 1., -1.], [-2., 0., 0.], [0., 0., 2.]],
        [[-1., 0., 0.], [-1., 1., -1.], [0., -2., 0.], [0., 0., 2.]],
        [[1., 0., 0.], [1., -1., -1.], [0., 2., 0.], [0., 0., 2.]],
        [[0., 0., -1.], [1., -1., -1.], [-2., 0., 0.], [0., 2., 0.]],
        [[0., 0., 1.], [-1., -1., 1.], [2., 0., 0.], [0., 2., 0.]],
    ];
    let mut g = Geometry::default();
    for (face, uv) in FACES.into_iter().zip(uv) {
        let [n, p, a, b] = face.map(|[x, y, z]| Vec3::new(x, y, z));
        let k = g.positions.len();
        for (p, [u, v]) in [p, p + a, p + a + b, p + b].into_iter().zip(uv) {
            g.vertex(p, n, u, v);
        }
        g.triangles([k, k + 1, k + 2, k, k + 2, k + 3]);
    }
    g
}

/// `BoxShapeData`: each face shows the whole texture.
pub fn unit_box() -> Geometry {
    cube([[[0., 1.], [1., 1.], [1., 0.], [0., 0.]]; 6])
}

/// `DieShapeData`: a box whose texture holds the six faces in a cross layout.
pub fn unit_die() -> Geometry {
    let cell = |u: f64, v: f64, right: f64, top: f64| [[u, v], [right, v], [right, top], [u, top]];
    let (a, b) = (0.3333, 0.6666);
    cube([
        cell(0.25, 0., 0.5, a),
        cell(0.25, b, 0.5, 1.),
        cell(0., a, 0.25, b),
        cell(0.5, a, 0.75, b),
        cell(0.25, a, 0.5, b),
        cell(0.75, a, 1., b),
    ])
}

/// `SphereShapeData`: radius one, poles on the Z axis.
pub fn unit_sphere(divisions: usize) -> Geometry {
    let (n_theta, n_phi) = (divisions / 2, divisions);
    let (d_theta, d_phi) = (PI / n_theta as f64, 2. * PI / n_phi as f64);
    let mut g = Geometry::default();
    for i in 0..=n_phi {
        let phi = i as f64 * d_phi;
        for j in 0..=n_theta {
            let theta = j as f64 * d_theta;
            let p = Vec3::new(
                theta.sin() * phi.cos(),
                theta.sin() * phi.sin(),
                theta.cos(),
            );
            g.vertex(p, p.normalized(), phi / (2. * PI), theta / PI);
        }
    }
    g.grid(0, n_phi, n_theta, false);
    g
}

// Clockwise circle about Z, as used by the cylinder, cone and capsule walls.
fn ring(n: usize) -> impl Iterator<Item = (f64, Vec3)> {
    (0..=n).map(move |i| {
        let phi = i as f64 * (2. * PI / n as f64);
        (phi, Vec3::new(phi.cos(), -phi.sin(), 0.))
    })
}

/// `CylinderShapeData`: radius one and length one along Z.
pub fn unit_cylinder(divisions: usize) -> Geometry {
    let n = divisions;
    let mut g = Geometry::default();
    for (z, v) in [(-0.5, 0.25), (0.5, 0.)] {
        for (phi, p) in ring(n) {
            g.vertex(p + Vec3::Z * z, p, 1. - phi / PI, v);
        }
    }
    g.wall(0, n);
    for (z, flip) in [(-1., false), (1., true)] {
        let first = g.positions.len();
        for (phi, p) in ring(n) {
            let (s, c) = ((phi.sin() + 1.) / 2., (phi.cos() + 1.) / 2.);
            let (u, v) = if flip { (c, s) } else { (s, c) };
            g.vertex(p + Vec3::Z * (0.5 * z), Vec3::Z * z, u, v);
        }
        g.fan(first, n, flip);
    }
    g
}

/// `ConeShapeData`: base radius one, height one along Z, apex at z = 1/2.
pub fn unit_cone(divisions: usize) -> Geometry {
    let n = divisions;
    let mut g = Geometry::default();
    for apex in [false, true] {
        for (i, (_, p)) in ring(n).enumerate() {
            let (point, v) = if apex {
                (Vec3::Z * 0.5, 0.)
            } else {
                (p - Vec3::Z * 0.5, 1.)
            };
            let u = 1. - i as f64 / n as f64;
            g.vertex(point, (p + Vec3::Z).normalized(), u, v);
        }
    }
    for k in 0..n {
        g.triangles([k, k + n + 1, k + 1]);
    }
    let first = g.positions.len();
    for (phi, p) in ring(n) {
        let uv = [phi.sin(), phi.cos()].map(|t| (t + 1.) / (2. * PI));
        g.vertex(p - Vec3::Z * 0.5, -Vec3::Z, uv[0], uv[1]);
    }
    g.fan(first, n, false);
    g
}

/// `CapsuleShapeData` for a cylinder part of the given length along Z.
///
/// Chrono scales the capsule of radius 1 and length 2 by `(r, r, r/2 + h/4)`. The ends then
/// are ellipsoids and the cylinder part has a wrong length unless h = 2 r. This function
/// follows the documented shape: a cylinder of length h between two hemispheres of radius r.
pub fn capsule(radius: f64, length: f64, divisions: usize) -> Geometry {
    let (n_theta, n_phi) = (divisions / 4, divisions);
    let half = length / 2.;
    let mut g = Geometry::default();
    for (z, v) in [(-half, 1.), (half, 0.)] {
        for (phi, p) in ring(n_phi) {
            g.vertex(p * radius + Vec3::Z * z, p, 1. - phi / (2. * PI), v);
        }
    }
    g.wall(0, n_phi);
    for side in [1., -1.] {
        let first = g.positions.len();
        for i in 0..=n_phi {
            let phi = i as f64 * (2. * PI / n_phi as f64);
            for j in 0..=n_theta {
                let theta = side * (j as f64 * (0.5 * PI / n_theta as f64));
                let p = Vec3::new(
                    theta.cos() * phi.cos(),
                    theta.cos() * phi.sin(),
                    theta.sin(),
                );
                let center = Vec3::Z * (side * half);
                let (u, v) = (phi / (2. * PI), 1. - theta / PI);
                g.vertex(p * radius + center, p.normalized(), u, v);
            }
        }
        g.grid(first, n_phi, n_theta, side > 0.);
    }
    g
}

#[derive(Clone, Copy)]
struct Corner {
    p: [f32; 3],
    n: [f32; 3],
    uv: [f32; 2],
}

/// Triangles whose vertices are shared when all channels agree to five decimals.
#[derive(Default)]
struct Patches {
    out: Geometry,
    seen: HashMap<[i64; 8], u32>,
    cells: Vec<[f32; 4]>,
    next: usize,
}

impl Patches {
    // Shelf packing of the texture rectangles, tallest first. Rectangles of equal height keep
    // their order: std::sort in the C++ leaves that order open.
    fn new(sizes: Vec<[f32; 2]>) -> Self {
        let area: f32 = sizes.iter().map(|[w, h]| w * h).sum();
        let scale = 1. / area.sqrt();
        let mut order: Vec<usize> = (0..sizes.len()).collect();
        order.sort_by(|&a, &b| sizes[b][1].total_cmp(&sizes[a][1]));
        let mut cells = vec![[0.; 4]; sizes.len()];
        let (mut x, mut y, mut row, mut used) = (0f32, 0f32, 0f32, 0f32);
        for i in order {
            let [w, h] = sizes[i].map(|side| side * scale);
            if x > 0. && x + w > 1. {
                y += row;
                x = 0.;
                row = 0.;
            }
            cells[i] = [x, y, w, h];
            x += w;
            row = row.max(h);
            used = used.max(x);
        }
        let fit = 1. / used.max(y + row).max(1e-6);
        Self {
            cells: cells.into_iter().map(|c| c.map(|v| v * fit)).collect(),
            ..Self::default()
        }
    }

    fn patch(&mut self) -> [f32; 4] {
        self.next += 1;
        self.cells[self.next - 1]
    }

    fn vertex(&mut self, c: Corner) -> u32 {
        let mut key = [0; 8];
        for (k, v) in key.iter_mut().zip(c.p.iter().chain(&c.n).chain(&c.uv)) {
            *k = (v * 1e5).round() as i64;
        }
        let g = &mut self.out;
        *self.seen.entry(key).or_insert_with(|| {
            g.positions.push(c.p);
            g.normals.push(c.n);
            g.uv.push(c.uv);
            g.positions.len() as u32 - 1
        })
    }

    /// Orient a triangle to its normals.
    fn triangle(&mut self, a: Corner, mut b: Corner, mut c: Corner) {
        let edge = |q: Corner| -> [f32; 3] { std::array::from_fn(|i| q.p[i] - a.p[i]) };
        let (u, v) = (edge(b), edge(c));
        let face = |i: usize| {
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            (u[j] * v[k] - u[k] * v[j]) * (a.n[i] + b.n[i] + c.n[i])
        };
        if face(0) + face(1) + face(2) < 0. {
            std::mem::swap(&mut b, &mut c);
        }
        for corner in [a, b, c] {
            let index = self.vertex(corner);
            self.out.indices.push(index);
        }
    }

    fn quad(&mut self, [a, b, c, d]: [Corner; 4]) {
        self.triangle(a, b, c);
        self.triangle(a, c, d);
    }
}

const HALF_PI: f32 = std::f32::consts::FRAC_PI_2;

fn inside([x, y, w, h]: [f32; 4], u: f32, v: f32) -> [f32; 2] {
    [x + u * w, y + v * h]
}

/// `RoundedBoxShapeData`: a box with the given side lengths whose edges have a radius.
/// The radius is limited to half of the shortest side.
pub fn rounded_box(lengths: Vec3, radius: f64, divisions: usize) -> Geometry {
    let half = xyz(lengths).map(|l| l / 2.);
    let r = (radius as f32).min(half[0]).min(half[1]).min(half[2]);
    let n = (divisions / 4).max(1);
    let inner = half.map(|l| l - r);
    let signs = [-1f32, 1.];
    let mut sizes = vec![];
    for axis in 0..3 {
        let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
        sizes.extend([[2. * inner[i], 2. * inner[j]]; 2]);
    }
    for side in inner {
        sizes.extend([[2. * side, r * HALF_PI]; 4]);
    }
    sizes.extend([[r * HALF_PI.sqrt(); 2]; 8]);
    let mut mesh = Patches::new(sizes);
    for axis in 0..3 {
        let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
        for s in signs {
            let cell = mesh.patch();
            let corner = |[a, b]: [f32; 2]| {
                let (mut p, mut n) = ([0.; 3], [0.; 3]);
                n[axis] = s;
                p[axis] = s * (inner[axis] + r);
                p[i] = a * inner[i];
                p[j] = b * inner[j];
                let uv = inside(cell, (a + 1.) / 2., (b + 1.) / 2.);
                Corner { p, n, uv }
            };
            mesh.quad([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]].map(corner));
        }
    }
    let angle = |k: usize| HALF_PI * k as f32 / n as f32;
    for axis in 0..3 {
        let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
        for (si, sj) in signs.into_iter().flat_map(|a| signs.map(|b| (a, b))) {
            let cell = mesh.patch();
            let corner = |t: f32, a: f32| {
                let (mut p, mut n) = ([0.; 3], [0.; 3]);
                n[i] = si * a.cos();
                n[j] = sj * a.sin();
                p[axis] = -inner[axis] + t * 2. * inner[axis];
                p[i] = si * inner[i] + r * n[i];
                p[j] = sj * inner[j] + r * n[j];
                let uv = inside(cell, t, a / HALF_PI);
                Corner { p, n, uv }
            };
            for k in 0..n {
                let (a, b) = (angle(k), angle(k + 1));
                mesh.quad([corner(0., a), corner(1., a), corner(1., b), corner(0., b)]);
            }
        }
    }
    for octant in 0..8 {
        let sign: [f32; 3] = [4, 2, 1].map(|bit| if octant & bit == 0 { -1. } else { 1. });
        let cell = mesh.patch();
        let corner = |theta: f32, phi: f32| {
            let n = [
                sign[0] * theta.cos() * phi.cos(),
                sign[1] * phi.sin(),
                sign[2] * theta.sin() * phi.cos(),
            ];
            Corner {
                p: std::array::from_fn(|i| sign[i] * inner[i] + n[i] * r),
                n,
                uv: inside(cell, theta / HALF_PI, phi / HALF_PI),
            }
        };
        for a in 0..n {
            for b in 0..n {
                let (t0, t1, p0, p1) = (angle(a), angle(a + 1), angle(b), angle(b + 1));
                let cell = [(t0, p0), (t1, p0), (t1, p1), (t0, p1)];
                mesh.quad(cell.map(|(theta, phi)| corner(theta, phi)));
            }
        }
    }
    mesh.out
}

/// `RoundedCylinderShapeData`: a cylinder along Z whose two rims have a radius. The radius is
/// limited to the cylinder radius and to half of the height.
///
/// The C++ divides by zero for a rim radius of zero and for a rim radius of half the height,
/// which gives texture coordinates that are not numbers. Here an empty patch has the size zero.
pub fn rounded_cylinder(radius: f64, height: f64, rim: f64, divisions: usize) -> Geometry {
    let pi = std::f32::consts::PI;
    let (radius, height) = (radius as f32, height as f32);
    let r = (rim as f32).min(radius).min(height / 2.);
    let n = (divisions / 4).max(1);
    let inner = radius - r;
    let wall = height / 2. - r;
    let rim_length = r * HALF_PI;
    let rim_area = 2. * pi * r * (inner * HALF_PI + r);
    let rim_size = [if r > 0. { rim_area / rim_length } else { 0. }, rim_length];
    let cap = [2. * inner; 2];
    let side = [2. * pi * radius, 2. * wall];
    let mut mesh = Patches::new(vec![cap, cap, side, rim_size, rim_size]);
    let circle = |k: usize| {
        let theta = 2. * pi * k as f32 / divisions as f32;
        (theta.cos(), theta.sin())
    };
    for side in [-1f32, 1.] {
        let cell = mesh.patch();
        let (n, z) = ([0., 0., side], side * (wall + r));
        let corner = |k: usize| {
            let (c, s) = circle(k);
            let uv = inside(cell, 0.5 + 0.5 * c, 0.5 + 0.5 * s);
            let p = [inner * c, inner * s, z];
            Corner { p, n, uv }
        };
        // The C++ uses the center of the atlas here, not the center of the cell.
        let (p, uv) = ([0., 0., z], [0.5; 2]);
        for k in 0..divisions {
            mesh.triangle(Corner { p, n, uv }, corner(k), corner(k + 1));
        }
    }
    let cell = mesh.patch();
    let corner = |k: usize, z: f32| {
        let (c, s) = circle(k);
        let v = if wall > 0. {
            (z + wall) / (2. * wall)
        } else {
            0.
        };
        Corner {
            p: [radius * c, radius * s, z],
            n: [c, s, 0.],
            uv: inside(cell, k as f32 / divisions as f32, v),
        }
    };
    for k in 0..divisions {
        let cell = [(k, -wall), (k + 1, -wall), (k + 1, wall), (k, wall)];
        mesh.quad(cell.map(|(k, z)| corner(k, z)));
    }
    for side in [-1f32, 1.] {
        let cell = mesh.patch();
        let corner = |k: usize, phi: f32| {
            let (c, s) = circle(k);
            let ring = inner + r * phi.cos();
            Corner {
                p: [ring * c, ring * s, side * (wall + r * phi.sin())],
                n: [phi.cos() * c, phi.cos() * s, side * phi.sin()],
                uv: inside(cell, k as f32 / divisions as f32, phi / HALF_PI),
            }
        };
        let angle = |a: usize| HALF_PI * a as f32 / n as f32;
        for k in 0..divisions {
            for a in 0..n {
                let cell = [(k, a), (k + 1, a), (k + 1, a + 1), (k, a + 1)];
                mesh.quad(cell.map(|(k, a)| corner(k, angle(a))));
            }
        }
    }
    mesh.out
}

/// Arc of an ellipse about the Y axis, `ChVisualShapeBarrel`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Barrel {
    /// Ends of the barrel on the Y axis. An end beyond the ellipse has no disc.
    pub low: f64,
    pub high: f64,
    /// Semiaxes of the ellipse along and across the Y axis.
    pub vertical: f64,
    pub horizontal: f64,
    /// Distance from the Y axis to the center of the ellipse.
    pub offset: f64,
}

impl Barrel {
    /// ChVisualShapeBarrel::GetBoundingBox: the Y range covers the ends
    /// and the ellipse, the X and Z ranges the horizontal semiaxis.
    pub fn bounding_box(&self) -> crate::geometry::Aabb {
        let low = self.low.min(-self.vertical);
        let high = self.high.max(self.vertical);
        let h = self.horizontal;
        crate::geometry::Aabb {
            min: Vec3::new(-h, low, -h),
            max: Vec3::new(h, high, h),
        }
    }
}

/// `createEllipticalMesh` in `ChIrrMeshTools.cpp`, with the 15 by 8 facets of
/// `ChVisualSystemIrrlicht`. Irrlicht calculates the normals of a sphere.
pub fn barrel(shape: Barrel) -> Option<Geometry> {
    let Barrel {
        low,
        high,
        vertical,
        horizontal,
        offset,
    } = shape;
    let [low, high, rv, rh, offset] = [low, high, vertical, horizontal, offset].map(|v| v as f32);
    if ![low, high, rv, rh, offset].iter().all(|v| v.is_finite())
        || rv <= 0.
        || rh <= 0.
        || low >= high
        || high <= -rv
        || low >= rv
    {
        return None;
    }
    let (nx, ny) = (15usize, 8usize);
    let pitch = nx + 1;
    let (disc_high, disc_low) = (high < rv, low > -rv);
    let (top, bottom) = (pitch * ny, pitch * ny + 1);
    let mut g = Geometry::default();
    for level in (0..ny - 1).map(|row| row * pitch) {
        for k in level..level + nx {
            g.triangles([k + pitch, k, k + 1, k + pitch, k + 1, k + 1 + pitch]);
        }
    }
    let discs = bottom + 1;
    let upper = if disc_high { discs } else { 0 };
    let lower = match (disc_low, disc_high) {
        (true, true) => discs + pitch,
        (true, false) => discs,
        _ => (ny - 1) * pitch,
    };
    for k in 0..nx - 1 {
        g.triangles([top, upper + k + 1, upper + k]);
        g.triangles([lower + k, lower + k + 1, bottom]);
    }
    g.triangles([top, upper + nx, upper + nx - 1]);
    g.triangles([lower + nx - 1, lower, bottom]);

    // Irrlicht defines pi in single precision.
    let pi = std::f32::consts::PI;
    let pole = f64::from(pi / 2.);
    // Parameter of the ellipse at a height, as an angle from the horizontal plane.
    let elevation = |y: f32, disc: bool, pole: f64| {
        if !disc {
            return pole;
        }
        let r = f64::from(rh) * (1. - f64::from(y / rv).powi(2)).sqrt();
        (f64::from(rh / rv) * (f64::from(y) / r)).atan()
    };
    let a_high = elevation(high, disc_high, pole);
    let a_low = elevation(low, disc_low, -pole);
    let slices = ny - usize::from(disc_high) - usize::from(disc_low);
    let step = (a_high - a_low) / slices as f64;
    let mut ay = pole - a_high;
    if !disc_high {
        ay += step;
    }
    let mut first_row = vec![];
    for y in 0..ny {
        let (s, c) = ay.sin_cos();
        let row = g.positions.len();
        for x in 0..nx {
            let axz = x as f64 * f64::from(2. * pi / nx as f32);
            let p = [
                (f64::from(rh) * axz.cos() * s) as f32,
                (f64::from(rv) * c) as f32,
                (f64::from(rh) * axz.sin() * s) as f32,
            ];
            // Irrlicht adds the squares in single precision. The texture coordinate below takes
            // the arc cosine near 1, which makes the last bit visible.
            let square: f32 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
            let n = p.map(|c| (f64::from(c) / f64::from(square).sqrt()) as f32);
            if y == 0 {
                let mut u = 0.5f32;
                if n[1].abs() != 1. {
                    u = ((f64::from(n[0]) / s).clamp(-1., 1.).acos() * 0.5 / PI) as f32;
                }
                if n[2] < 0. {
                    u = 1. - u;
                }
                first_row.push(u);
            }
            let shift = [axz.cos(), axz.sin()].map(|t| (f64::from(offset) * t) as f32);
            g.positions
                .push([-(p[0] + shift[0]), p[1], p[2] + shift[1]]);
            g.normals.push([-n[0], n[1], n[2]]);
            g.uv.push([first_row[x], (ay / PI) as f32]);
        }
        g.positions.push(g.positions[row]);
        g.normals.push(g.normals[row]);
        g.uv.push([1., g.uv[row][1]]);
        ay += step;
    }
    for (y, n, v) in [
        (if disc_high { high } else { rv }, 1., 0.),
        (if disc_low { low } else { -rv }, -1., 1.),
    ] {
        g.positions.push([0., y, 0.]);
        g.normals.push([0., n, 0.]);
        g.uv.push([0.5, v]);
    }
    for (disc, row, n) in [(disc_high, 0, 1.), (disc_low, (ny - 1) * pitch, -1.)] {
        if disc {
            for k in row..row + pitch {
                g.positions.push(g.positions[k]);
                g.normals.push([0., n, 0.]);
                g.uv.push(g.uv[k]);
            }
        }
    }
    Some(g)
}

/// `GetSurfaceShapeData`: a surface patch over `[0,1]²` with four sections for each unit of the
/// resolution. The function returns the point and the normal at (u, v).
pub fn surface_patch(
    resolution: [usize; 2],
    mut at: impl FnMut(f64, f64) -> Option<(Vec3, Vec3)>,
) -> Option<Geometry> {
    let [nu, nv] = resolution.map(|n| n.checked_mul(4).unwrap_or(0));
    if nu == 0 || nv == 0 || (nu + 1).checked_mul(nv + 1)? > MAX_VERTICES {
        return None;
    }
    let mut g = Geometry::default();
    for j in 0..=nv {
        for i in 0..=nu {
            let (u, v) = (i as f64 / nu as f64, j as f64 / nv as f64);
            let (p, n) = at(u, v)?;
            g.vertex(p, n, u, v);
            if i > 0 && j > 0 {
                let k = i + j * (nu + 1);
                let below = k - (nu + 1);
                g.triangles([k - 1, below - 1, k, below - 1, below, k]);
            }
        }
    }
    g.valid().then_some(g)
}

/// Separate corners for each face, with geometric normals and no texture coordinates.
pub fn soup(mesh: &TriangleMesh) -> Geometry {
    let mut g = Geometry::default();
    for face in mesh.faces() {
        let [a, b, c] = face.map(|i| mesh.vertices()[i]);
        let n = (b - a).cross(c - a).normalized();
        for p in [a, b, c] {
            g.indices.push(g.positions.len() as u32);
            g.vertex(p, n, 0., 0.);
        }
    }
    g
}

/// The two end points of each line segment.
pub type Segments = Vec<[Vec3; 2]>;

/// The segments of a line strip.
pub fn strip(points: &[Vec3]) -> Segments {
    points.windows(2).map(|w| [w[0], w[1]]).collect()
}

/// `CreateSpringShape`: a helix of radius one about Y with a length of one, centered at the
/// origin. As in the C++, the last point is one step before the upper end.
pub fn unit_spring(points: usize, turns: f64) -> Segments {
    let at = |i: usize| {
        let t = i as f64 / points as f64;
        let phase = turns * 2. * PI * t;
        Vec3::new(phase.cos(), t - 0.5, phase.sin())
    };
    strip(&(0..points).map(at).collect::<Vec<_>>())
}

/// `CreateUnitSegment`: from (0, -1/2, 0) to (0, 1/2, 0).
pub fn unit_segment() -> Segments {
    vec![[Vec3::Y * -0.5, Vec3::Y * 0.5]]
}

/// `createFrameSymbol`: the three unit axes from the origin.
pub fn unit_axes() -> Segments {
    [Vec3::X, Vec3::Y, Vec3::Z].map(|a| [Vec3::ZERO, a]).into()
}

/// `CreateGrid`: lines in the XY plane with `nx / 2` divisions on each side of the origin.
pub fn grid(step: [f64; 2], divisions: [usize; 2]) -> Option<Segments> {
    let [nx, ny] = divisions.map(|n| n / 2);
    if !step.iter().all(|s| s.is_finite()) || nx.max(ny) > MAX_VERTICES / 32 {
        return None;
    }
    let (x, y) = (step[0] * nx as f64, step[1] * ny as f64);
    let lines = |n: usize, s: f64| (0..=2 * n).map(move |i| (i as f64 - n as f64) * s);
    let along = lines(nx, step[0]).map(|u| [Vec3::new(u, y, 0.), Vec3::new(u, -y, 0.)]);
    let across = lines(ny, step[1]).map(|v| [Vec3::new(x, v, 0.), Vec3::new(-x, v, 0.)]);
    Some(along.chain(across).collect())
}

/// Each edge of a triangle mesh once.
pub fn edges(indices: &[u32]) -> Vec<[u32; 2]> {
    let mut pairs: Vec<_> = indices
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|&[a, b, c]| [[a, b], [b, c], [c, a]])
        .map(|[a, b]| [a.min(b), a.max(b)])
        .collect();
    pairs.sort_unstable();
    pairs.dedup();
    pairs
}
