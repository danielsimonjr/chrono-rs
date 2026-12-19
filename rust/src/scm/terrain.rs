//! Mesh initialization from SCMLoader in chrono_vehicle/terrain/SCMTerrain.cpp.
//! This projection runs once, independently of the moving collision meshes.
use super::{Grid, Soil, Vec3, MAX_NODES, MAX_TESTS};
use crate::{geometry::Aabb, surface::TriangleMesh};

// The requested spacing sets the inset and both division counts. Chrono
// then fits the X extent exactly and uses the same interval on both axes.
fn axis(lo: f64, hi: f64, delta: f64) -> Option<(f64, f64, i32)> {
    let (lo, hi) = (lo + delta, hi - delta);
    let size = hi - lo;
    let n = ((size * 0.5) / delta).ceil();
    if !(1.0..=(MAX_NODES / 2) as f64).contains(&n) {
        return None;
    }
    Some((lo * 0.5 + hi * 0.5, size, n as i32))
}

// Barycentric coordinates in XY, for either winding. A shared edge can
// otherwise fall a few ulps outside both faces and become a deep hole.
fn weights(a: Vec3, b: Vec3, p: Vec3, det: f64) -> Option<[f64; 3]> {
    let u = (b.y * p.x - b.x * p.y) / det;
    let v = (a.x * p.y - a.y * p.x) / det;
    let w = 1. - u - v;
    const EPS: f64 = 8. * f64::EPSILON;
    let near = -EPS..=1. + EPS;
    if !near.contains(&u) || !near.contains(&v) || !near.contains(&w) {
        return None;
    }
    if u.min(v).min(w) < 0. {
        let positive = [u.max(0.), v.max(0.), w.max(0.)];
        let sum: f64 = positive.iter().sum();
        return Some(positive.map(|x| x / sum));
    }
    Some([u, v, w])
}

impl Grid {
    /// Project a Z-up triangle mesh onto a centered SCM grid. `center` sets
    /// the terrain-local XY midpoint and Z reference. The mesh bounds lose one
    /// requested interval (`delta`) at each XY edge. Query [Self::spacing]
    /// for the resulting square-cell spacing.
    ///
    /// Following Chrono, node offsets are the mesh minimum Z **plus** the
    /// interpolated mesh Z. Uncovered nodes use `base_height` (usually
    /// -1000 m) in place of the interpolation. The last covering face wins.
    /// Only the sampled levels are retained. Vertical faces contribute no
    /// samples. Returns None for an empty projection, invalid geometry or
    /// soil, more than 262,144 nodes, vertices or triangles, or more than
    /// 16,777,216 node visits across the projected triangle bounds.
    pub fn from_mesh(
        center: Vec3,
        delta: f64,
        soil: Soil,
        terrain: &TriangleMesh,
        base_height: f64,
    ) -> Option<Self> {
        if !delta.is_finite()
            || delta <= 0.
            || !base_height.is_finite()
            || terrain.vertices().len() > MAX_NODES
            || terrain.faces().len() > MAX_NODES
        {
            return None;
        }
        let mut bounds = Aabb::default();
        for &point in terrain.vertices() {
            bounds.include(point);
        }
        let (cx, width, nx) = axis(bounds.min.x, bounds.max.x, delta)?;
        let (cy, _, ny) = axis(bounds.min.y, bounds.max.y, delta)?;
        let spacing = width / f64::from(2 * nx);
        let origin = center - Vec3::new(f64::from(nx) * spacing, f64::from(ny) * spacing, 0.);
        let columns = (2 * nx + 1) as usize;
        let rows = (2 * ny + 1) as usize;
        let grid = Self::new(origin, columns, rows, spacing, soil)?;
        let min_z = bounds.min.z;
        let base = center.z + (min_z + base_height);
        if !base.is_finite() {
            return None;
        }

        // Keep projected coordinates local even when the world position
        // of the patch is far from the mesh's original coordinates.
        let project = |face: [usize; 3]| {
            let points = face.map(|id| terrain.vertices()[id] - Vec3::new(cx, cy, 0.));
            let mut face_bounds = Aabb::default();
            for point in points {
                face_bounds.include(point);
            }
            let range = |lo: f64, hi: f64, n: i32| {
                let first = ((lo / spacing).floor() as i32).clamp(-n, n);
                let last = ((hi / spacing).ceil() as i32).clamp(-n, n);
                first..last + 1
            };
            let xs = range(face_bounds.min.x, face_bounds.max.x, nx);
            let ys = range(face_bounds.min.y, face_bounds.max.y, ny);
            (points, xs, ys)
        };
        let mut remaining = MAX_TESTS;
        for &face in terrain.faces() {
            let (_, xs, ys) = project(face);
            remaining = remaining.checked_sub(xs.len().checked_mul(ys.len())?)?;
        }

        let mut levels = vec![base; columns * rows];
        let mut covered = false;
        for &face in terrain.faces() {
            let ([a, b, c], xs, ys) = project(face);
            let (ac, bc) = (a - c, b - c);
            let det = ac.x * bc.y - ac.y * bc.x;
            if !det.is_finite() {
                return None;
            }
            if det == 0. {
                continue;
            }
            for j in ys {
                let y = f64::from(j) * spacing;
                for i in xs.clone() {
                    let p = Vec3::new(f64::from(i) * spacing, y, 0.);
                    if let Some([u, v, w]) = weights(ac, bc, p - c, det) {
                        let z = center.z + (min_z + u * a.z + v * b.z + w * c.z);
                        if !z.is_finite() {
                            return None;
                        }
                        levels[(j + ny) as usize * columns + (i + nx) as usize] = z;
                        covered = true;
                    }
                }
            }
        }
        if !covered {
            return None;
        }
        grid.with_initial_levels(levels)
    }
}
