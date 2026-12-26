/*
 * Box-Box collision detection re-distributed under the ZLib license with permission from Russell L. Smith
 * Original version is from Open Dynamics Engine, Copyright (C) 2001,2002 Russell L. Smith.
 * All rights reserved.  Email: russ@q12.org   Web: www.q12.org
 Bullet Continuous Collision Detection and Physics Library
 Bullet is Copyright (c) 2003-2006 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/
//! Altered Rust port of Bullet's cbtBoxBoxDetector.cpp. The order of
//! separating axes, clipping planes and witnesses affects persistent slots.
use super::scalar::{Transform, V};
use super::ScalarContact;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

struct Obb {
    center: V,
    axes: [V; 3],
    half: [f32; 3],
}

impl Obb {
    fn new(pose: Transform, core: V, margin: f32) -> Option<Self> {
        let [x, y, z] = pose.rows;
        // dBoxBox2 receives full lengths including the Bullet margin.
        let half = [core.0, core.1, core.2].map(|v| 2. * (v + margin) * 0.5);
        if !half.iter().all(|x| x.is_finite()) {
            return None;
        }
        Some(Self {
            center: pose.origin,
            axes: [V(x.0, y.0, z.0), V(x.1, y.1, z.1), V(x.2, y.2, z.2)],
            half,
        })
    }

    fn corner(&self, normal: V, sign: f32) -> V {
        let mut point = self.center;
        for (u, h) in self.axes.into_iter().zip(self.half) {
            let s = if u.dot(normal) > 0. { sign } else { -sign };
            point = point + u * (s * h);
        }
        point
    }
}

fn tangents(axis: usize) -> [usize; 2] {
    match axis {
        0 => [1, 2],
        1 => [0, 2],
        _ => [0, 1],
    }
}

enum Axis {
    Face { second: bool, index: usize },
    Edge(usize, usize),
}

// Return the winning axis, normal from A to B and signed separation.
fn sat(a: &Obb, b: &Obb) -> Option<(Axis, V, f32)> {
    let d = b.center - a.center;
    let p = a.axes.map(|u| u.dot(d));
    let r = a.axes.map(|u| b.axes.map(|v| u.dot(v)));
    let q = r.map(|row| row.map(f32::abs));
    let mut best = -f32::MAX;
    let mut selected = None;
    for (i, &distance) in p.iter().enumerate() {
        let gap = distance.abs()
            - (a.half[i] + b.half[0] * q[i][0] + b.half[1] * q[i][1] + b.half[2] * q[i][2]);
        if gap > 0. {
            return None;
        }
        if gap > best {
            best = gap;
            let n = if distance < 0. { -a.axes[i] } else { a.axes[i] };
            selected = Some((
                Axis::Face {
                    second: false,
                    index: i,
                },
                n,
            ));
        }
    }
    for (j, v) in b.axes.into_iter().enumerate() {
        let distance = v.dot(d);
        let gap = distance.abs()
            - (a.half[0] * q[0][j] + a.half[1] * q[1][j] + a.half[2] * q[2][j] + b.half[j]);
        if gap > 0. {
            return None;
        }
        if gap > best {
            best = gap;
            let n = if distance < 0. { -v } else { v };
            selected = Some((
                Axis::Face {
                    second: true,
                    index: j,
                },
                n,
            ));
        }
    }
    // Bullet adds a small tolerance only for cross axes and favors a
    // face when an edge is less than five percent shallower.
    let q = q.map(|row| row.map(|v| v + 1e-5));
    for i in 0..3 {
        let [u, v] = tangents(i);
        let l = (i + 1) % 3;
        let h = (i + 2) % 3;
        for j in 0..3 {
            let [s, t] = tangents(j);
            let distance = p[h] * r[l][j] - p[l] * r[h][j];
            let gap = distance.abs()
                - (a.half[u] * q[v][j]
                    + a.half[v] * q[u][j]
                    + b.half[s] * q[i][t]
                    + b.half[t] * q[i][s]);
            if gap > f32::EPSILON {
                return None;
            }
            let mut n = [0.; 3];
            n[l] = -r[h][j];
            n[h] = r[l][j];
            let length = V(n[0], n[1], n[2]).len();
            if length > f32::EPSILON && gap / length * 1.05 > best {
                best = gap / length;
                let world = a.axes[0] * (n[0] / length)
                    + a.axes[1] * (n[1] / length)
                    + a.axes[2] * (n[2] / length);
                selected = Some((Axis::Edge(i, j), if distance < 0. { -world } else { world }));
            }
        }
    }
    selected.map(|(axis, n)| (axis, n, best))
}

// dLineClosestApproach uses the infinite edge lines and returns the point
// on B. The manifold result reconstructs the point on A from the depth.
fn edge_point(a: &Obb, b: &Obb, normal: V, i: usize, j: usize) -> V {
    let pa = a.corner(normal, 1.);
    let pb = b.corner(normal, -1.);
    let u = a.axes[i];
    let v = b.axes[j];
    let p = pb - pa;
    let dot = u.dot(v);
    let det = 1. - dot * dot;
    if det <= 1e-4 {
        return pb;
    }
    let beta = (dot * u.dot(p) - v.dot(p)) * det.recip();
    pb + v * beta
}

fn clip(mut points: Vec<[f32; 2]>, half: [f32; 2]) -> Vec<[f32; 2]> {
    let mut out = Vec::with_capacity(8);
    for axis in 0..2 {
        for sign in [-1., 1.] {
            out.clear();
            let bound = sign * half[axis];
            let other = 1 - axis;
            for (i, &p) in points.iter().enumerate() {
                let next = points[(i + 1) % points.len()];
                let inside = sign * p[axis] < half[axis];
                if inside {
                    out.push(p);
                    if out.len() == 8 {
                        return out;
                    }
                }
                if inside != (sign * next[axis] < half[axis]) {
                    let mut q = p;
                    q[axis] = bound;
                    q[other] +=
                        (next[other] - p[other]) / (next[axis] - p[axis]) * (bound - p[axis]);
                    out.push(q);
                    if out.len() == 8 {
                        return out;
                    }
                }
            }
            std::mem::swap(&mut points, &mut out);
        }
    }
    points
}

struct Vertex {
    uv: [f32; 2],
    point: V,
    depth: f32,
}

// For more than four penetrating vertices, start at the deepest one and
// choose the three points closest to quarter turns around the centroid.
fn cull(vertices: &[Vertex]) -> [usize; 4] {
    let mut start = 0;
    let mut area = 0.;
    let mut x = 0.;
    let mut y = 0.;
    for (i, v) in vertices.iter().enumerate() {
        if v.depth > vertices[start].depth {
            start = i;
        }
        let [a, b] = v.uv;
        let [c, d] = vertices[(i + 1) % vertices.len()].uv;
        let weight = a * d - c * b;
        area += weight;
        x += weight * (a + c);
        y += weight * (b + d);
    }
    let scale = if area.abs() > f32::EPSILON {
        (3. * area).recip()
    } else {
        1e18
    };
    let mut angle = [0.; 8];
    for (i, v) in vertices.iter().enumerate() {
        angle[i] = (v.uv[1] - y * scale).atan2(v.uv[0] - x * scale);
    }
    let mut chosen = [start; 4];
    let mut used = [false; 8];
    used[start] = true;
    for (j, index) in chosen.iter_mut().enumerate().skip(1) {
        let mut target = (j as f32) * FRAC_PI_2 + angle[start];
        if target > PI {
            target -= TAU;
        }
        let mut best = 1e9;
        for i in 0..vertices.len() {
            if used[i] {
                continue;
            }
            let mut diff = (angle[i] - target).abs();
            if diff > PI {
                diff = TAU - diff;
            }
            if diff < best {
                best = diff;
                *index = i;
            }
        }
        used[*index] = true;
    }
    chosen
}

fn face_points(reference: &Obb, incident: &Obb, axis: usize, outward: V) -> Vec<Vertex> {
    let nr = incident.axes.map(|v| outward.dot(v));
    let [x, y, z] = nr.map(f32::abs);
    // Ties favor Z, then X.
    let k = if z >= x.max(y) {
        2
    } else if y > x {
        1
    } else {
        0
    };
    let offset = incident.axes[k] * incident.half[k];
    let center = incident.center - reference.center;
    let center = if nr[k] < 0. {
        center + offset
    } else {
        center - offset
    };
    let [u, v] = tangents(axis);
    let [s, t] = tangents(k);
    let c1 = center.dot(reference.axes[u]);
    let c2 = center.dot(reference.axes[v]);
    let m11 = reference.axes[u].dot(incident.axes[s]);
    let m12 = reference.axes[u].dot(incident.axes[t]);
    let m21 = reference.axes[v].dot(incident.axes[s]);
    let m22 = reference.axes[v].dot(incident.axes[t]);
    let (x1, y1) = (m11 * incident.half[s], m21 * incident.half[s]);
    let (x2, y2) = (m12 * incident.half[t], m22 * incident.half[t]);
    let quad = vec![
        [c1 - x1 - x2, c2 - y1 - y2],
        [c1 - x1 + x2, c2 - y1 + y2],
        [c1 + x1 + x2, c2 + y1 + y2],
        [c1 + x1 - x2, c2 + y1 - y2],
    ];
    let clipped = clip(quad, [reference.half[u], reference.half[v]]);
    let inv = (m11 * m22 - m12 * m21).recip();
    let [m11, m12, m21, m22] = [m11, m12, m21, m22].map(|m| m * inv);
    clipped
        .into_iter()
        .filter_map(|uv| {
            let u = m22 * (uv[0] - c1) - m12 * (uv[1] - c2);
            let v = -m21 * (uv[0] - c1) + m11 * (uv[1] - c2);
            let point = center + incident.axes[s] * u + incident.axes[t] * v;
            let depth = reference.half[axis] - outward.dot(point);
            (depth >= 0.).then_some(Vertex { uv, point, depth })
        })
        .collect()
}

pub(super) fn detect(
    [a, b]: [Transform; 2],
    [ha, hb]: [V; 2],
    [ma, mb]: [f32; 2],
) -> Option<Vec<ScalarContact>> {
    let a = Obb::new(a, ha, ma)?;
    let b = Obb::new(b, hb, mb)?;
    let Some((axis, normal, gap)) = sat(&a, &b) else {
        return Some(Vec::new());
    };
    let contact = |point: V, distance: f32| ScalarContact {
        normal_on_b: (-normal).widened(),
        point_b: point.widened(),
        point_a: (point + (-normal) * distance).widened(),
        distance: distance.into(),
    };
    let (second, index) = match axis {
        Axis::Edge(i, j) => return Some(vec![contact(edge_point(&a, &b, normal, i, j), gap)]),
        Axis::Face { second, index } => (second, index),
    };
    let (reference, incident, outward) = if second {
        (&b, &a, -normal)
    } else {
        (&a, &b, normal)
    };
    let vertices = face_points(reference, incident, index, outward);
    let witness = |v: &Vertex| {
        let point = v.point + reference.center;
        let point_b = if second {
            point - normal * v.depth
        } else {
            point
        };
        contact(point_b, -v.depth)
    };
    Some(if vertices.len() > 4 {
        cull(&vertices)
            .into_iter()
            .map(|i| witness(&vertices[i]))
            .collect()
    } else {
        vertices.iter().map(witness).collect()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Frame, Quat, Vec3};
    use std::f64::consts::FRAC_PI_4;

    // cbtBoxBoxDetector::getClosestPoints linked against Chrono_core,
    // single-precision cbtScalar and 1/32 margin on both shapes.
    const M: f32 = 1. / 32.;
    const CUBE: V = V(1. - M, 1. - M, 1. - M);

    #[test]
    fn skew_edges_choose_point_on_b() {
        let a = Frame::new(
            Vec3::ZERO,
            Quat::from_axis_angle(Vec3::new(1., 0.25, 0.), 0.4),
        );
        let b = Frame::new(
            Vec3::new(0.125, 0., 0.375),
            Quat::from_axis_angle(Vec3::new(0., 1., 0.25), 0.75),
        );
        let cores = [V(2. - M, 0.25 - M, 0.25 - M), V(0.25 - M, 2. - M, 0.25 - M)];
        let hits = detect([a, b].map(|f| Transform::new(f).unwrap()), cores, [M; 2]).unwrap();
        assert_eq!(hits.len(), 1);
        assert_eq!(
            hits[0].point_b,
            Vec3::new(
                0.12122786045074463,
                0.15278613567352295,
                0.030972003936767578
            )
        );
        assert_eq!(
            hits[0].normal_on_b,
            Vec3::new(
                -0.09523985534906387,
                0.047781527042388916,
                -0.9943069815635681
            )
        );
        assert_eq!(hits[0].distance, -0.28397953510284424);
    }

    #[test]
    fn octagon_culls_to_four_in_bullet_order() {
        let b = Frame::new(Vec3::Z * 1.75, Quat::from_axis_angle(Vec3::Z, FRAC_PI_4));
        let hits = detect(
            [Frame::IDENTITY, b].map(|f| Transform::new(f).unwrap()),
            [CUBE; 2],
            [M; 2],
        )
        .unwrap();
        let x = 0.41421353816986084;
        assert_eq!(hits.len(), 4);
        for (hit, (u, v)) in hits.iter().zip([(-x, -1.), (1., -x), (x, 1.), (-1., x)]) {
            assert_eq!(hit.point_b, Vec3::new(u, v, 0.75));
            assert_eq!(hit.point_a, Vec3::new(u, v, 1.));
            assert_eq!(hit.distance, -0.25);
        }
    }

    #[test]
    fn tilted_reference_face_on_b_culls_from_deepest_contact() {
        let b = Frame::new(
            Vec3::new(0.0625, -0.03125, 1.625),
            Quat::from_axis_angle(Vec3::new(0.125, 0.25, 1.), 0.5),
        );
        let hits = detect(
            [Frame::IDENTITY, b].map(|f| Transform::new(f).unwrap()),
            [CUBE; 2],
            [M; 2],
        )
        .unwrap();
        assert_eq!(hits.len(), 4);
        assert_eq!(
            hits[0].point_b,
            Vec3::new(0.9326989650726318, -0.6000102162361145, 0.48540955781936646)
        );
        let distances = [
            -0.5191961526870728,
            -0.41765105724334717,
            -0.2240198850631714,
            -0.31866341829299927,
        ];
        for (hit, d) in hits.iter().zip(distances) {
            assert_eq!(hit.distance, d);
        }
    }
}
