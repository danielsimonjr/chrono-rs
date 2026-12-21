// Copyright (c) 2016, 2021 projectchrono.org. BSD license, see LICENSE.
//! Box feature tests from ChCollisionUtilsPRIMS and ChNarrowphasePRIMS.
use super::BoxHit;
use crate::math::{Quat, Vec3};
use crate::multicore_contact::spheres::{partition, FixedBox};

const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

// Local frame of box A. Test A and B axes then their nine cross
// products. Chrono adds the separation before normalizing a cross axis.
fn axis(a: Vec3, b: Vec3, p: Vec3, q: Quat, pad: f64) -> Option<(Vec3, f64)> {
    let cols = AXES.map(|v| q.rotate(v));
    let mut best = f64::INFINITY;
    let mut dir = Vec3::ZERO;
    let mut test = |n: Vec3, depth: f64| {
        if depth <= 0. {
            return None;
        }
        if depth < best {
            dir = n;
            best = depth;
        }
        Some(())
    };
    for (i, e) in AXES.into_iter().enumerate() {
        let r = Vec3::new(cols[0][i], cols[1][i], cols[2][i]).abs().dot(b);
        test(e, a[i] + r - p[i].abs() + pad)?;
    }
    for (j, n) in cols.into_iter().enumerate() {
        test(n, n.abs().dot(a) + b[j] - n.dot(p).abs() + pad)?;
    }
    for (i, e) in AXES.into_iter().enumerate() {
        for (j, m) in cols.into_iter().enumerate() {
            let n = e.cross(m);
            let d = n.norm_squared();
            if d > 1e-6 {
                let y = (j + 1) % 3;
                let z = (j + 2) % 3;
                let r1 = n.abs().dot(a);
                let r2 = b[y] * cols[z][i].abs() + b[z] * cols[y][i].abs();
                let k = d.sqrt().recip();
                test(n * k, (r1 + r2 - n.dot(p).abs() + pad) * k)?;
            }
        }
    }
    if p.dot(dir) > 0. {
        dir = -dir;
    }
    Some((dir, if best >= pad { -1. } else { 1. }))
}

#[derive(Clone, Copy)]
struct Feature {
    center: Vec3,
    rotation: Quat,
    half: Vec3,
    corner: Vec3,
    // Bit i set if local axis i participates in this feature.
    code: usize,
}
impl Feature {
    fn new(shape: FixedBox, rotation: Quat, dir: Vec3) -> Self {
        let half = shape.half;
        let mut corner = -half;
        let mut code = 0;
        for i in 0..3 {
            if dir[i] < 0. {
                corner[i] = half[i];
            }
            if dir[i].abs() > 0.01 {
                code |= 1 << i;
            }
        }
        Self {
            center: shape.center,
            rotation,
            half,
            corner,
            code,
        }
    }
    fn world(self, p: Vec3) -> Vec3 {
        self.center + self.rotation.rotate(p)
    }
    fn points(self) -> [Vec3; 4] {
        let mut v = [self.corner; 4];
        if self.code.count_ones() == 1 {
            let i = self.code >> 1;
            let a = (i + 1) % 3;
            let b = (i + 2) % 3;
            v[1][a] *= -1.;
            v[2] = v[1];
            v[2][b] *= -1.;
            v[3][b] *= -1.;
        } else if self.code.count_ones() == 2 {
            v[1][(7 ^ self.code) >> 1] *= -1.;
        }
        v
    }
    fn snap(self, p: Vec3) -> Vec3 {
        let mut loc = self.corner;
        for i in 0..3 {
            if self.code & (1 << i) == 0 {
                // snap_to_box_edge uses the unbounded supporting line.
                loc[i] = if self.code.count_ones() == 1 {
                    p[i].clamp(-self.half[i], self.half[i])
                } else {
                    p[i]
                };
            }
        }
        loc
    }
    fn project(self, point: Vec3, pad: f64) -> Option<(Vec3, Vec3, f64)> {
        let i = self.code >> 1;
        let sign = self.corner[i].signum();
        let gap = sign * point[i] - self.half[i];
        let inside = |k: usize| point[k].abs() <= self.half[k];
        if gap > pad || !inside((i + 1) % 3) || !inside((i + 2) % 3) {
            return None;
        }
        let mut loc = point;
        loc[i] = self.corner[i];
        Some((self.world(loc), self.rotation.rotate(sign * AXES[i]), gap))
    }
    fn edge_segment(self, mut edge: Vec3, code: usize, x: Vec3, y: Vec3) -> Option<[Vec3; 2]> {
        let i = (7 ^ code) >> 1;
        let s = y - x;
        let e = s.norm_squared();
        let d = e - s[i] * s[i];
        if d <= 0. || d < 3e-4 * e {
            return None;
        }
        let r = edge - x;
        let t = (s.dot(r) - s[i] * r[i]) / d;
        let eps = 1e-8 * e;
        if t < eps || t > 1. - eps {
            return None;
        }
        edge[i] += s[i] * t - r[i];
        if edge[i].abs() > self.half[i] {
            return None;
        }
        Some([self.world(edge), self.world(x + s * t)])
    }
}

fn pair(ab: [usize; 2], boxes: &[FixedBox], rotations: &[Quat], pad: f64) -> Vec<BoxHit> {
    let [i, j] = ab;
    let p = rotations[i]
        .conjugate()
        .rotate(boxes[j].center - boxes[i].center);
    let q = rotations[i].conjugate() * rotations[j];
    let Some((dir, sign)) = axis(boxes[i].half, boxes[j].half, p, q, pad) else {
        return vec![];
    };
    let a = Feature::new(boxes[i], rotations[i], dir);
    let b = Feature::new(boxes[j], rotations[j], q.conjugate().rotate(-dir));
    let to_a = |v| q.rotate(v) + p;
    let to_b = |v| q.conjugate().rotate(v - p);
    let mut hits = Vec::new();
    let hit = |points, normal, gap| BoxHit {
        boxes: ab,
        points,
        normal,
        gap,
        ..BoxHit::default()
    };
    let along = |[x, y]: [Vec3; 2]| {
        let delta = y - x;
        let dist = delta.norm();
        // At exact tangency C++ can divide by zero or normalize pure
        // tangential roundoff. Project onto the chosen SAT axis when
        // the witness difference is at the precision of its operands.
        let scale = x
            .norm_inf()
            .max(y.norm_inf())
            .max(a.half.norm_inf())
            .max(b.half.norm_inf());
        if dist <= 16. * f64::EPSILON * scale {
            let n = a.rotation.rotate(-dir);
            hit([x, y], n, delta.dot(n))
        } else {
            hit([x, y], sign * delta / dist, sign * dist)
        }
    };
    let na = a.code.count_ones();
    let nb = b.code.count_ones();
    if na == 3 || nb == 3 {
        let x = a.snap(to_a(b.corner));
        let y = b.snap(to_b(a.corner));
        return vec![along([a.world(x), b.world(y)])];
    }
    let ca = a.points();
    let cb = b.points();
    // Test incident corners before clipping against the edges. Keep
    // each face's own normal and gap for nearly parallel features.
    if na == 1 || nb == 1 {
        let count = if na == nb { 4 } else { 2 };
        for k in 0..count {
            if na == 1 {
                if let Some((x, n, d)) = a.project(to_a(cb[k]), pad) {
                    hits.push(hit([x, b.world(cb[k])], n, d));
                }
            }
            if nb == 1 {
                if let Some((y, n, d)) = b.project(to_b(ca[k]), pad) {
                    hits.push(hit([a.world(ca[k]), y], -n, d));
                }
            }
        }
    }
    let mut add = |points: Option<[Vec3; 2]>| {
        if let Some(pts) = points {
            let h = along(pts);
            if h.gap <= pad {
                hits.push(h);
            }
        }
    };
    match (na, nb) {
        (2, 2) => add(a.edge_segment(a.corner, a.code, to_a(cb[0]), to_a(cb[1]))),
        (1, 1) => {
            let next = (a.code | (a.code >> 1) | (a.code << 2)) & 7;
            let prev = (a.code | (a.code << 1) | (a.code >> 2)) & 7;
            for (k, &corner) in ca.iter().enumerate() {
                let code = if k % 2 == 0 { next } else { prev };
                for j in 0..4 {
                    add(a.edge_segment(corner, code, to_a(cb[j]), to_a(cb[(j + 3) % 4])));
                }
            }
        }
        (1, 2) => {
            for k in 0..4 {
                add(b
                    .edge_segment(b.corner, b.code, to_b(ca[k]), to_b(ca[(k + 3) % 4]))
                    .map(|[y, x]| [x, y]));
            }
        }
        (2, 1) => {
            for k in 0..4 {
                add(a.edge_segment(a.corner, a.code, to_a(cb[k]), to_a(cb[(k + 3) % 4])));
            }
        }
        _ => {}
    }
    hits
}

pub(super) fn detect(
    boxes: &[FixedBox],
    rotations: &[Quat],
    pad: f64,
    workers: usize,
) -> Option<Vec<BoxHit>> {
    // At most 64 boxes. Cull by enclosing sphere before the full 15-axis
    // test, in second then first index order regardless of worker count.
    let mut pairs = Vec::new();
    let radii: Vec<_> = boxes.iter().map(|b| b.half.norm()).collect();
    for (j, b) in boxes.iter().enumerate() {
        if !radii[j].is_finite() {
            return None;
        }
        for (i, a) in boxes[..j].iter().enumerate() {
            if (a.center - b.center).norm() <= radii[i] + radii[j] + pad {
                pairs.push([i, j]);
            }
        }
    }
    let mut results = vec![vec![]; pairs.len()];
    partition(&mut results, workers, |i| {
        pair(pairs[i], boxes, rotations, pad)
    })?;
    let hits: Vec<_> = results.into_iter().flatten().collect();
    hits.iter()
        .all(|h| {
            h.gap.is_finite() && h.normal.is_finite() && h.points.iter().all(|x| x.is_finite())
        })
        .then_some(hits)
}
