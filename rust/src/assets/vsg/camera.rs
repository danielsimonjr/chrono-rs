//! VSG LookAt and Perspective use a right-handed view and reversed Vulkan depth.
use super::Vec3;

#[derive(Clone, Copy, Debug)]
pub struct Perspective {
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    /// Vertical field of view in degrees, as in vsg::Perspective.
    pub fov_y_deg: f64,
    pub near: f64,
    pub far: f64,
}

#[derive(Debug)]
pub struct RenderedFrame {
    /// RGBA8 in row-major order, starting at the top left.
    pub rgba: Vec<u8>,
    /// One reversed depth value per pixel. 1 is near, 0 is the clear value.
    pub depth: Vec<f32>,
}

impl Perspective {
    pub(crate) fn projection(&self, aspect: f64) -> Option<[[f64; 4]; 4]> {
        let unit = |v: Vec3| {
            let n = v.norm();
            n.is_normal().then(|| v / n)
        };
        let forward = unit(self.target - self.eye)?;
        let side = forward.cross(unit(self.up)?);
        if side.norm() <= 32. * f64::EPSILON {
            return None;
        }
        let side = unit(side)?;
        let up = unit(side.cross(forward))?;
        if !(self.near > 0.
            && self.far > self.near
            && self.far.is_finite()
            && self.fov_y_deg > 0.
            && self.fov_y_deg < 180.)
        {
            return None;
        }
        let f = (0.5 * self.fov_y_deg.to_radians()).tan().recip();
        let r = (self.far - self.near).recip();
        let axes = [
            side * (f / aspect),
            -up * f,
            -forward * (self.near * r),
            forward,
        ];
        let mut rows = axes.map(|a| [a.x, a.y, a.z, -a.dot(self.eye)]);
        rows[2][3] += self.far * self.near * r;
        // Reject projection parameters that collapse in a float shader.
        if ![f, f / aspect, self.near * r, self.far * self.near * r]
            .iter()
            .all(|&x| (x as f32).is_normal())
        {
            return None;
        }
        rows.iter().flatten().all(|x| x.is_finite()).then_some(rows)
    }
}

// Compose in double precision so the camera and model origins cancel before
// the final cast to the float shader matrix.
pub(super) fn mvp(rows: &[[f64; 4]; 4], model: [f64; 16]) -> Option<[f32; 16]> {
    let mut matrix = [0.; 16];
    for (out, col) in matrix
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(model.as_chunks::<4>().0)
    {
        for (v, row) in out.iter_mut().zip(rows) {
            *v = row.iter().zip(col).map(|(a, &b)| a * b).sum::<f64>() as f32;
        }
    }
    matrix.iter().all(|n| n.is_finite()).then_some(matrix)
}

#[derive(Clone, Copy)]
pub(super) struct Vertex {
    pub p: [f64; 4],
    pub color: [f64; 4],
}

impl Vertex {
    pub fn new(m: &[f32; 16], [x, y, z]: [f32; 3], color: [f32; 4]) -> Option<Self> {
        let p =
            std::array::from_fn(|i| f64::from(m[i] * x + m[i + 4] * y + m[i + 8] * z + m[i + 12]));
        p.iter().all(|a| a.is_finite()).then_some(Self {
            p,
            color: color.map(f64::from),
        })
    }

    fn distance(self, plane: usize) -> f64 {
        let [x, y, z, w] = self.p;
        [w + x, w - x, w + y, w - y, z, w - z][plane]
    }

    // Always interpolate from the inside endpoint, so adjoining triangles
    // clipping the same edge in opposite directions produce identical points.
    fn intersection(self, outside: Self, plane: usize) -> Self {
        let a = self.distance(plane);
        let t = a / (a - outside.distance(plane));
        let blend = |p: [f64; 4], q: [f64; 4]| std::array::from_fn(|i| p[i] + t * (q[i] - p[i]));
        let mut p = blend(self.p, outside.p);
        p[plane / 2] = match plane {
            0 | 2 => -p[3],
            4 => 0.,
            _ => p[3],
        };
        Self {
            p,
            color: blend(self.color, outside.color),
        }
    }
}

// Sutherland-Hodgman in homogeneous coordinates before division. A convex
// triangle gains at most one extra corner for each of Vulkan's six planes.
pub(super) fn clip(input: [Vertex; 3], poly: &mut Vec<Vertex>, tmp: &mut Vec<Vertex>) {
    poly.clear();
    poly.extend(input);
    for plane in 0..6 {
        let Some(mut prev) = poly.last().copied() else {
            return;
        };
        let mut a = prev.distance(plane);
        tmp.clear();
        for &v in poly.iter() {
            let b = v.distance(plane);
            if a > 0. && b < 0. {
                tmp.push(prev.intersection(v, plane));
            }
            if a < 0. && b > 0. {
                tmp.push(v.intersection(prev, plane));
            }
            if b >= 0. {
                tmp.push(v);
            }
            prev = v;
            a = b;
        }
        std::mem::swap(poly, tmp);
    }
}
