//! GJK on the two bare cores. Support order follows Bullet's
//! cbtGjkPairDetector, including the world Y starting direction.
use crate::math::{Frame, Vec3};

#[derive(Clone, Copy, Default)]
struct Support {
    tri: Vec3,
    point: Vec3,
}

impl Support {
    fn delta(self) -> Vec3 {
        self.tri - self.point
    }
}

// Project the origin onto the simplex boundary. A tetrahedron containing
// the origin cannot pass the subsequent separating-plane test. A nearest
// boundary simplex therefore suffices even when adding the fourth point.
fn reduce(points: &mut [Support; 4], count: &mut usize) -> (Support, Vec3) {
    let mut best = f64::INFINITY;
    let mut direction = Vec3::ZERO;
    let mut weights = [0.; 4];
    let mut consider = |d: Vec3, candidate: [f64; 4]| {
        let norm = d.norm_squared();
        if norm < best {
            best = norm;
            direction = d;
            weights = candidate;
        }
    };
    for i in 0..*count {
        let a = points[i].delta();
        let mut w = [0.; 4];
        w[i] = 1.;
        consider(a, w);
        for j in i + 1..*count {
            let b = points[j].delta();
            let ab = b - a;
            if ab == Vec3::ZERO {
                continue;
            }
            let t = -a.dot(ab) / ab.norm_squared();
            if t > 0. && t < 1. {
                let mut w = [0.; 4];
                w[i] = 1. - t;
                w[j] = t;
                consider(a + ab * t, w);
            }
            for k in j + 1..*count {
                let c = points[k].delta();
                let n = ab.cross(c - a);
                let area = n.norm_squared();
                if area == 0. || !area.is_finite() {
                    continue;
                }
                let v = c.cross(a).dot(n) / area;
                let r = a.cross(b).dot(n) / area;
                let u = 1. - v - r;
                if u > 0. && v > 0. && r > 0. {
                    let mut w = [0.; 4];
                    w[i] = u;
                    w[j] = v;
                    w[k] = r;
                    consider(n * (a.dot(n) / area), w);
                }
            }
        }
    }
    let mut pair = Support::default();
    for i in (0..*count).rev() {
        if weights[i] > 0. {
            pair.tri += points[i].tri * weights[i];
            pair.point += points[i].point * weights[i];
        } else {
            *count -= 1;
            points[i] = points[*count];
        }
    }
    (pair, direction)
}

/// Return world witnesses on triangle and box, in that order. Touching,
/// intersecting or indeterminate cores need a separate penetration query.
pub(super) fn closest(
    tri: [Vec3; 3],
    frame: Frame,
    half: Vec3,
    mesh_first: bool,
) -> Option<(Vec3, Vec3)> {
    query(tri, frame, half, mesh_first, false)
}

/// For separating triangles and cylinders, choose a point on a nonunique
/// closest feature. Callers verify separation and project onto the analytic
/// core feature, retaining exact depth even for a grazing cylinder.
pub(super) fn cylinder_closest(
    tri: [Vec3; 3],
    frame: Frame,
    radius: f64,
    half_height: f64,
    mesh_first: bool,
) -> Option<(Vec3, Vec3)> {
    if radius <= 0. || half_height <= 0. {
        return None;
    }
    query(
        tri,
        frame,
        Vec3::new(radius, radius, half_height),
        mesh_first,
        true,
    )
}

fn query(
    tri: [Vec3; 3],
    frame: Frame,
    half: Vec3,
    mesh_first: bool,
    cylinder: bool,
) -> Option<(Vec3, Vec3)> {
    let tri = tri.map(|p| p - frame.position);
    if !tri.iter().all(|p| p.is_finite())
        || !frame.rotation.is_finite()
        || (frame.rotation.norm() - 1.).abs() > 1e-9
        || !half.is_finite()
        || half.x < 0.
        || half.y < 0.
        || half.z < 0.
    {
        return None;
    }
    let scale = tri
        .iter()
        .fold(half.norm_squared(), |s, p| s.max(p.norm_squared()));
    if !scale.is_finite() || scale == 0. {
        return None;
    }
    let tol = 64. * f64::EPSILON * scale;
    let mut direction = if mesh_first { Vec3::Y } else { -Vec3::Y };
    let mut points = [Support::default(); 4];
    let mut count = 0;
    let mut pair = Support::default();
    // Bound work, allowing previously removed support pairs to re-enter.
    // Strict improvement fails for an enclosed origin or a stalled query.
    for iteration in 0..=24 {
        // cbtChTriangleShape takes the last tied vertex. Bullet boxes
        // choose positive local half-lengths at zero support components.
        let mut vertex = 0;
        for i in 1..3 {
            if tri[i].dot(direction) <= tri[vertex].dot(direction) {
                vertex = i;
            }
        }
        let d = frame.rotation.conjugate().rotate(direction);
        let z = if d.z < 0. { -half.z } else { half.z };
        let point = if cylinder {
            // CylinderLocalSupportZ resolves purely axial queries on
            // the positive X rim. A radial query chooses the upper cap.
            let radial = crate::math::hypot(d.x, d.y);
            if radial == 0. {
                Vec3::new(half.x, 0., z)
            } else {
                Vec3::new(d.x / radial * half.x, d.y / radial * half.x, z)
            }
        } else {
            Vec3::new(
                if d.x < 0. { -half.x } else { half.x },
                if d.y < 0. { -half.y } else { half.y },
                z,
            )
        };
        let next = Support {
            tri: tri[vertex],
            point: frame.rotation.rotate(point),
        };
        // The minimum support projection certifies strict separation
        // and bounds the remaining error in the distance.
        let distance2 = direction.norm_squared();
        let projection = direction.dot(next.delta());
        // For a cylinder, use cbtVoronoiSimplexSolver::inSimplex's
        // squared-distance threshold. Further iteration can converge
        // to a different axial point on the same generator. This is an
        // approximate witness only, never a cylinder distance test.
        let repeated = cylinder
            && points[..count]
                .iter()
                .any(|p| (p.delta() - next.delta()).norm_squared() <= 1e-4);
        if count > 0
            && projection > 0.
            && (distance2 - projection <= tol + distance2 * 1e-12 || repeated)
        {
            let a = frame.position + pair.tri;
            let b = frame.position + pair.point;
            return (a.is_finite() && b.is_finite() && a != b).then_some((a, b));
        }
        points[count] = next;
        count += 1;
        (pair, direction) = reduce(&mut points, &mut count);
        if (iteration > 0 && direction.norm_squared() >= distance2)
            || !direction.is_finite()
            || direction.norm_squared() <= tol * (64. * f64::EPSILON)
        {
            return None;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    const TRI: [Vec3; 3] = [Vec3::ZERO, Vec3::new(2., 0., 0.), Vec3::new(0., 2., 0.)];
    const HALF: Vec3 = Vec3::new(0.25, 0.125, 0.1875);

    #[test]
    fn parallel_witness_depends_on_dispatch_order() {
        // ChSystemNSC, one connected mesh face against a yawed zero-margin box.
        let gap = 1. / 128.;
        let frame = Frame::new(
            Vec3::new(0.5, 0.5, HALF.z + gap),
            Quat::from_axis_angle(Vec3::Z, 0.6435011087932844),
        );
        for (mesh_first, expected) in [
            (true, Vec3::new(0.55868542, 0.60563385, 0.)),
            (false, Vec3::new(0.62189037, 0.53233832, 0.)),
        ] {
            let (a, b) = closest(TRI, frame, HALF, mesh_first).unwrap();
            assert!((a - expected).norm() < 3e-7);
            assert!((b - a - Vec3::Z * gap).norm() < 1e-14);
        }
    }

    #[test]
    fn edge_to_edge_can_revisit_discarded_support() {
        let tri = [
            Vec3::new(3., 6., -7.),
            Vec3::new(4., 0., -1.),
            Vec3::new(2., -7., 1.),
        ];
        let half = Vec3::new(1., 2., 3.);
        let (a, b) = closest(tri, Frame::IDENTITY, half, false).unwrap();
        // Project the vertical box edge at (1,-2) onto edge 2 -> 0.
        let expected = tri[2] + (tri[0] - tri[2]) * (64. / 170.);
        assert!((a - expected).norm() < 1e-14);
        assert!((b - Vec3::new(1., -2., expected.z)).norm() < 1e-14);
    }

    #[test]
    fn vertex_and_corner_are_translation_invariant() {
        let offset = Vec3::new(1e9, -1e9, 1e9);
        let frame = Frame::new(offset - HALF * 2., Quat::IDENTITY);
        let (a, b) = closest(TRI.map(|p| p + offset), frame, HALF, true).unwrap();
        assert_eq!(a, offset);
        assert_eq!(b, offset - HALF);
    }

    #[test]
    fn cylinder_cap_and_side_selections_match_bullet() {
        let gap = 1. / 128.;
        let side = Quat {
            w: 0.5,
            x: 0.5,
            y: 0.5,
            z: 0.5,
        };
        let cap = Quat::IDENTITY;
        for (rotation, extent, first, x, y) in [
            (cap, 0.25, true, 0.55171502, 0.54070729),
            (cap, 0.25, false, 0.55043554, 0.54972774),
            (side, 0.1875, true, 0.59999990, 0.50234288),
            (side, 0.1875, false, 0.49939069, 0.50304568),
        ] {
            let frame = Frame::new(Vec3::new(0.5, 0.5, extent + gap), rotation);
            let (a, b) = cylinder_closest(TRI, frame, 0.1875, 0.25, first).unwrap();
            assert!((a - Vec3::new(x, y, 0.)).norm() < 1e-5);
            assert!(crate::math::hypot(b.x - x, b.y - y) < 1e-5);
            assert!((b.z - gap).abs() < 0.0002);
        }
    }

    #[test]
    fn cylinder_rejects_intersections_and_invalid_dimensions() {
        let frame = Frame::new(Vec3::new(0.5, 0.5, 0.2), Quat::IDENTITY);
        for first in [false, true] {
            assert!(cylinder_closest(TRI, frame, 0.1875, 0.25, first).is_none());
            assert!(cylinder_closest(TRI, frame, 0., 0.1, first).is_none());
            assert!(cylinder_closest(TRI, frame, 0.1875, f64::NAN, first).is_none());
        }
    }

    #[test]
    fn crossing_and_touching_need_penetration_query() {
        for z in [0., HALF.z, -HALF.z] {
            let frame = Frame::new(Vec3::new(0.5, 0.5, z), Quat::IDENTITY);
            for first in [true, false] {
                assert!(closest(TRI, frame, HALF, first).is_none());
            }
        }
    }
}
