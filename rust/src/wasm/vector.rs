use super::geometry::DATA;
use crate::math::Vec3;

/// Use the same operation numbers as planar_vector for common operations.
#[no_mangle]
pub extern "C" fn vector3_op(
    op: u32,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
    s: f64,
) -> usize {
    let a = Vec3::new(x, y, z);
    let b = Vec3::new(u, v, w);
    if !a.is_finite() || !b.is_finite() || !s.is_finite() {
        return 0;
    }
    DATA.with_borrow_mut(|out| {
        out.clear();
        let result = match op {
            0 => a + b,
            1 => a - b,
            2 => a.component_mul(b),
            3 => a.component_div(b),
            4 => a * s,
            5 => a / s,
            6 => -a,
            7 => a.abs(),
            8 => a.with_length(s),
            10 => a.chrono_orthogonal(),
            11 => {
                let mut unit = a;
                out.push(f64::from(unit.normalize()));
                unit
            }
            12 => {
                out.extend([
                    a.norm(),
                    a.norm_squared(),
                    a.norm_inf(),
                    a.chrono_max_component() as f64,
                ]);
                return if out.iter().all(|x| x.is_finite()) {
                    out.len()
                } else {
                    0
                };
            }
            13 if s >= 0. => {
                out.extend(
                    [
                        a == b,
                        a.equals_within(b, s),
                        a.all_lt(b),
                        a.all_le(b),
                        b.all_lt(a),
                        b.all_le(a),
                    ]
                    .map(f64::from),
                );
                return out.len();
            }
            14 if a.dot(b).is_finite() => {
                out.push(a.dot(b));
                return 1;
            }
            15 => a.min(b),
            16 => a.max(b),
            17 => a.cross(b),
            18 => Vec3::from_polar(x, y),
            19 if (a.norm() - 1.).abs() <= 1e-10 => {
                Vec3::new(a.angle_yz(), a.polar_angle(), a.angle_rx())
            }
            _ => return 0,
        };
        if !result.is_finite() {
            return 0;
        }
        out.extend([result.x, result.y, result.z]);
        out.len()
    })
}

/// The ABI buffer uses f64, but conversion, arithmetic and normalization
/// inside the operation are single precision.
#[no_mangle]
pub extern "C" fn single_math(op: u32) -> usize {
    use crate::math::{Mat3f, Quatf, Vec3f};
    DATA.with_borrow_mut(|data| {
        let mut storage = [0f32; 12];
        if data.len() > storage.len() {
            return 0;
        }
        for (dst, &value) in storage.iter_mut().zip(data.iter()) {
            *dst = value as f32;
            if !dst.is_finite() {
                return 0;
            }
        }
        let input = &storage[..data.len()];
        let put = |out: &mut Vec<f64>, values: &[f32]| {
            if !values.iter().all(|v| v.is_finite()) {
                return 0;
            }
            out.clear();
            out.extend(values.iter().copied().map(f64::from));
            out.len()
        };
        match (op, input) {
            (0, [x, y, z]) => put(data, &[*x, *y, *z]),
            (1, [w, x, y, z]) => put(data, &[*w, *x, *y, *z]),
            (2..=5, &[x, y, z, a, b, c]) => {
                let lhs = Vec3f([x, y, z]);
                let rhs = Vec3f([a, b, c]);
                let result = match op {
                    2 => lhs + rhs,
                    3 => lhs - rhs,
                    4 => lhs.cross(rhs),
                    _ => return put(data, &[lhs.dot(rhs)]),
                };
                put(data, &result.0)
            }
            (6, &[x, y, z]) => {
                let mut v = Vec3f([x, y, z]);
                if !v.norm().is_finite() {
                    return 0;
                }
                let ok = v.normalize();
                let [a, b, c] = v.0;
                put(data, &[u8::from(ok) as f32, a, b, c])
            }
            (7, &[w, x, y, z]) => {
                let mut q = Quatf([w, x, y, z]);
                if !q.norm().is_finite() {
                    return 0;
                }
                let ok = q.normalize();
                let [s, a, b, c] = q.0;
                put(data, &[u8::from(ok) as f32, s, a, b, c])
            }
            (8, &[w, x, y, z, s, a, b, c]) => {
                put(data, &(Quatf([w, x, y, z]) * Quatf([s, a, b, c])).0)
            }
            (9 | 10, &[w, x, y, z, a, b, c]) => {
                let q = Quatf([w, x, y, z]);
                let v = Vec3f([a, b, c]);
                let result = if op == 9 {
                    q.rotate(v)
                } else {
                    q.rotate_back(v)
                };
                put(data, &result.0)
            }
            (11, &[w, x, y, z]) => put(data, Mat3f::from(Quatf([w, x, y, z])).0.as_flattened()),
            (12, &[a, b, c, d, e, f, g, h, i, x, y, z]) => {
                let m = Mat3f([[a, b, c], [d, e, f], [g, h, i]]);
                put(data, &(m * Vec3f([x, y, z])).0)
            }
            _ => 0,
        }
    })
}
