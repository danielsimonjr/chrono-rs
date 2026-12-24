use super::geometry::DATA;
use crate::{
    math::{Quat, Vec3},
    quaternion_rate::QuaternionRate,
};

#[no_mangle]
pub extern "C" fn quaternion_rate(mode: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let rate = match (mode, data.as_slice()) {
            (0, [x, y, z]) => {
                let Some(q) = Quat::from_imaginary(Vec3::new(*x, *y, *z)) else {
                    return 0;
                };
                data.clear();
                data.extend(q.components());
                return data.len();
            }
            (1..=3, [w, x, y, z, a, b, c, d, e, f]) => {
                let q = Quat::new(*w, *x, *y, *z);
                let first = Vec3::new(*a, *b, *c);
                let second = Vec3::new(*d, *e, *f);
                match mode {
                    1 => QuaternionRate::from_parent(q, first, second),
                    2 => QuaternionRate::from_local(q, first, second),
                    _ => QuaternionRate::from_imaginary(q, first, second),
                }
            }
            (4, [w, x, y, z, a, b, c, d, e, f, g, h]) => QuaternionRate::from_derivatives(
                Quat::new(*w, *x, *y, *z),
                Quat::new(*a, *b, *c, *d),
                Quat::new(*e, *f, *g, *h),
            ),
            (5, [w, x, y, z, a, b, c, speed, accel]) => QuaternionRate::from_angle_axis(
                Quat::new(*w, *x, *y, *z),
                Vec3::new(*a, *b, *c),
                *speed,
                *accel,
            ),
            _ => None,
        };
        let Some(rate) = rate else { return 0 };
        data.clear();
        for q in [rate.rotation(), rate.dt(), rate.dt2()] {
            data.extend(q.components());
        }
        for (v, a) in [rate.parent(), rate.local()] {
            data.extend([v.x, v.y, v.z, a.x, a.y, a.z]);
        }
        data.len()
    })
}

// Coefficient operations accept any finite WXYZ inputs. Rotation operations
// use the checked unit conversion APIs or explicitly check a unit axis.
fn operation(mode: u32, d: &[f64]) -> Option<Vec<f64>> {
    if d.len() > 9 || !d.iter().all(|x| x.is_finite()) {
        return None;
    }
    let q = |i| Quat::new(d[i], d[i + 1], d[i + 2], d[i + 3]);
    let v = |i| Vec3::new(d[i], d[i + 1], d[i + 2]);
    let quat = |q: Quat| q.components().to_vec();
    let vector = |v: Vec3| vec![v.x, v.y, v.z];
    let result = match (mode, d.len()) {
        (0, 4) => quat(-q(0)),
        (1, 8) => quat(q(0) + q(4)),
        (2, 8) => quat(q(0) - q(4)),
        (3, 8) => quat(q(0) * q(4)),
        (4, 8) => quat(q(0).then(q(4))),
        (5, 8) => quat(q(0).component_div(q(4))?),
        (6, 5) => quat(q(0) * d[4]),
        (7, 5) => quat(q(0) / d[4]),
        (8, 8) => vec![q(0).dot(q(4))],
        (9, 4) => vec![q(0).norm()],
        (10, 4) => vec![q(0).norm_squared()],
        (11, 4) => vec![q(0).norm_inf()],
        (12, 4) => quat(q(0).normalized()),
        (13, 4) => quat(q(0).conjugate()),
        (14, 4) => quat(q(0).inverse()?),
        (15, 8) => {
            let (a, b) = (q(0), q(4));
            [
                a == b,
                a.all_less(b),
                a.all_less_equal(b),
                b.all_less(a),
                b.all_less_equal(a),
            ]
            .map(|x| f64::from(u8::from(x)))
            .to_vec()
        }
        (16, 9) if d[8] >= 0. => vec![f64::from(u8::from(q(0).equals_within(q(4), d[8])))],
        (20 | 21, 7) if (q(0).norm() - 1.).abs() <= 1e-10 => vector(if mode == 20 {
            q(0).rotate(v(4))
        } else {
            q(0).rotate_back(v(4))
        }),
        (22, 4) => q(0)
            .axes()?
            .into_iter()
            .flat_map(|a| [a.x, a.y, a.z])
            .collect(),
        (23, 3) => quat(Quat::from_rotation_vector(v(0))?),
        (24, 4) => vector(q(0).rotation_vector()?),
        (25, 4) if (v(1).norm() - 1.).abs() <= 1e-10 => quat(Quat::from_axis_angle(v(1), d[0])),
        (26, 4) => {
            let (angle, axis) = q(0).angle_axis()?;
            vec![angle, axis.x, axis.y, axis.z]
        }
        (27, 3) => quat(Quat::from_cardan_xyz(v(0))?),
        (28, 4) => vector(q(0).cardan_xyz()?),
        (29, 3) => quat(Quat::from_cardan_zyx(v(0))?),
        (30, 4) => vector(q(0).cardan_zyx()?),
        (31, 0) => [
            Quat::ZERO,
            Quat::IDENTITY,
            Quat::ROTATE_Y_TO_X,
            Quat::ROTATE_Y_TO_Z,
            Quat::ROTATE_X_TO_Y,
            Quat::ROTATE_X_TO_Z,
            Quat::ROTATE_Z_TO_Y,
            Quat::ROTATE_Z_TO_X,
            Quat::FLIP_AROUND_X,
            Quat::FLIP_AROUND_Y,
            Quat::FLIP_AROUND_Z,
        ]
        .into_iter()
        .flat_map(Quat::components)
        .collect(),
        _ => return None,
    };
    result.iter().all(|x| x.is_finite()).then_some(result)
}

/// Modes 0–16 operate on coefficients. Modes 20–30 convert rotations. Mode 31 returns named constants.
/// Reject malformed inputs without replacing the shared input buffer.
#[no_mangle]
pub extern "C" fn quaternion_op(mode: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(values) = operation(mode, data) else {
            return 0;
        };
        *data = values;
        data.len()
    })
}
