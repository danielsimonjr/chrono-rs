//! Optional Bullet box-cylinder face query. Uncertified contacts fall back to scalar GJK.
//! See src/tests/rust/box-cylinder-face.sh for the independent reference.
use super::{
    scalar::{Core, Transform, V},
    separated::ScalarContact,
};

// A separating plane of the two cores proves the contact of the rounded shapes
// when the cylinder witness projects inside the box face. Leave edges, caps,
// deep overlaps and near tangencies to the ordinary GJK path.
pub(super) fn cylinder_face(
    shapes: [Core; 2],
    poses: [Transform; 2],
    margins: [f32; 2],
) -> Option<ScalarContact> {
    let i = usize::from(matches!(shapes[1], Core::Cylinder { .. }));
    let j = 1 - i;
    let Core::Cylinder {
        radius,
        half_height,
    } = shapes[i]
    else {
        return None;
    };
    let Core::Box(V(x, y, z)) = shapes[j] else {
        return None;
    };
    if ![radius, half_height, x, y, z, margins[0], margins[1]]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.)
    {
        return None;
    }
    let [cyl, face] = [poses[i], poses[j]];
    let column = |t: Transform, k| {
        let [a, b, c] = t.rows;
        match k {
            0 => V(a.0, b.0, c.0),
            1 => V(a.1, b.1, c.1),
            _ => V(a.2, b.2, c.2),
        }
    };
    let center = face.inverse_rotate(cyl.origin - face.origin);
    let axis = face.inverse_rotate(column(cyl, 2));
    let half = [x, y, z];
    let total = margins[0] + margins[1];
    let scale = [
        center.0.abs(),
        center.1.abs(),
        center.2.abs(),
        x,
        y,
        z,
        half_height,
        radius,
        total,
    ]
    .into_iter()
    .fold(0f32, f32::max);
    let eps = f32::EPSILON * scale;
    let guard = 32. * eps;
    for (k, e) in [V(1., 0., 0.), V(0., 1., 0.), V(0., 0., 1.)]
        .into_iter()
        .enumerate()
    {
        let sign = if center.dot(e) < 0. { -1. } else { 1. };
        let n = e * sign;
        let u = axis.dot(n);
        if u * u >= 0.5 {
            continue;
        }
        // A side parallel to the face has a whole segment of witnesses. Prefer
        // its midpoint when the axial contribution is below scalar resolution.
        let axial = if u.abs() * half_height <= eps {
            0.
        } else {
            half_height.copysign(u)
        };
        let p = center - axis * axial - (n - axis * u) * (radius / (1. - u * u).sqrt());
        let gap = p.dot(n) - half[k];
        if !(gap > guard
            && gap < total - guard
            && [p.0, p.1, p.2]
                .into_iter()
                .enumerate()
                .all(|(l, v)| l == k || v.abs() < half[l] - guard))
        {
            continue;
        }
        let normal_on_b = column(face, k) * if i == 0 { sign } else { -sign };
        let point_b = face.apply(p - n * if i == 0 { gap - margins[j] } else { margins[i] });
        let point_a = point_b + normal_on_b * (gap - total);
        return Some(ScalarContact {
            point_a: point_a.widened(),
            point_b: point_b.widened(),
            normal_on_b: normal_on_b.widened(),
            distance: f64::from(gap - total),
        });
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::separated::detect_pair;
    use crate::math::Vec3;
    fn transform(row: &[f64]) -> Transform {
        let v = |i: usize| V(row[i] as f32, row[i + 1] as f32, row[i + 2] as f32);
        Transform {
            rows: [v(0), v(3), v(6)],
            origin: v(9),
        }
    }

    #[test]
    fn m113_idler_face_support_and_edge_fallback() {
        let data = include_str!("../../tests/diagnostics/models-box-cylinder-face.csv");
        let mut certified = 0;
        let mut baseline = [0.; 2];
        assert_eq!(data.lines().count(), 100);
        for (index, line) in data.lines().enumerate() {
            let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
            assert_eq!(r.len(), 36);
            let reverse = index % 2 == 1;
            assert_eq!(
                &r[..3],
                &[
                    (index / 50) as f64,
                    ((index / 2) % 25) as f64 - 12.,
                    (index % 2) as f64
                ]
            );
            let mut shapes = [
                Core::Cylinder {
                    radius: 0.244_999_99,
                    half_height: 0.022_499_999,
                },
                Core::Box(V(0.04, 0.080_000_006, 0.005_000_001)),
            ];
            let mut poses = [transform(&r[4..]), transform(&r[16..])];
            if reverse {
                shapes.reverse();
                poses.reverse();
            }
            let margins = [0.01; 2];
            let face = cylinder_face(shapes, poses, margins);
            assert_eq!(face.is_some(), r[3] == 1., "row {index}");
            let stock = || detect_pair(shapes, poses, margins, true, 0.02, false).unwrap();
            let hit = if let Some(hit) = face {
                certified += 1;
                assert!((hit.distance - r[29]).abs() < 5e-8, "support row {index}");
                hit
            } else {
                stock()
            };
            let point = if reverse { hit.point_b } else { hit.point_a };
            assert!(
                (hit.distance - r[28]).abs() < 5e-8,
                "distance row {index}: {hit:?}"
            );
            assert!(
                (point - Vec3::new(r[30], r[31], r[32])).norm() < 1.5e-7,
                "point row {index}"
            );
            assert!(
                (hit.normal_on_b - Vec3::new(r[33], r[34], r[35])).norm() < 2e-7,
                "normal row {index}"
            );
            if r[1] == 0. && !reverse {
                baseline[index / 50] = hit.distance;
            }
        }
        assert_eq!(certified, 88);
        assert_eq!(baseline[0], baseline[1]);
    }
}
