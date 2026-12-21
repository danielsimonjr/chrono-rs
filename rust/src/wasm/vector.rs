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
    use crate::math::{Framef, IntVector, Mat3f, Quatf, Vec2f, Vec3f, Wrenchf};
    DATA.with_borrow_mut(|data| {
        // Integer conversion and the C++ double * ChVector3i overload
        // must retain all 32 integer bits and the original f64 factor.
        if (30..=32).contains(&op) {
            let width = if op == 30 { 2 } else { 3 };
            if data.len() != width + usize::from(op == 32)
                || data[..width]
                    .iter()
                    .any(|&x| !x.is_finite() || x as i32 as f64 != x)
            {
                return 0;
            }
            let [x, y] = [data[0] as i32, data[1] as i32];
            if op == 30 {
                data.copy_from_slice(&IntVector([x, y]).mask().map(|b| u8::from(b) as f64));
            } else {
                let v = IntVector([x, y, data[2] as i32]);
                if op == 31 {
                    data.copy_from_slice(&v.mask().map(|b| u8::from(b) as f64));
                } else {
                    let scaled = data[3] * v;
                    if !scaled.is_finite() {
                        return 0;
                    }
                    data.truncate(3);
                    data.copy_from_slice(&[scaled.x, scaled.y, scaled.z]);
                }
            }
            return data.len();
        }
        let mut storage = [0f32; 14];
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
            (13, &[x, y]) => put(data, &[x, y]),
            (14..=17, &[x, y, s, t]) => {
                let a = Vec2f([x, y]);
                let b = Vec2f([s, t]);
                let result = match op {
                    14 => a + b,
                    15 => a - b,
                    16 => a * b,
                    _ => return put(data, &[a.dot(b)]),
                };
                put(data, &result.0)
            }
            (18, &[x, y]) => {
                let mut v = Vec2f([x, y]);
                if !v.norm().is_finite() {
                    return 0;
                }
                let ok = v.normalize();
                put(data, &[u8::from(ok) as f32, v.0[0], v.0[1]])
            }
            (19..=27, coefficients) if coefficients.len() >= 7 => {
                let (head, tail) = coefficients.split_at(7);
                let a = Framef::from_components(head.try_into().unwrap());
                match (op, tail) {
                    (19, []) => put(data, &a.inverse().components()),
                    (20 | 21, other) if other.len() == 7 => {
                        let b = Framef::from_components(other.try_into().unwrap());
                        let c = if op == 20 {
                            a * b
                        } else {
                            a.inverse_transform_coordsys(b)
                        };
                        put(data, &c.components())
                    }
                    (22..=25, &[x, y, z]) => {
                        let v = Vec3f([x, y, z]);
                        let result = match op {
                            22 => a.transform_point(v),
                            23 => a.inverse_transform_point(v),
                            24 => a.transform_direction(v),
                            _ => a.inverse_transform_direction(v),
                        };
                        put(data, &result.0)
                    }
                    (26 | 27, &[x, y, z, r, s, t]) => {
                        let w = Wrenchf {
                            force: Vec3f([x, y, z]),
                            torque: Vec3f([r, s, t]),
                        };
                        let result = if op == 26 {
                            a.transform_wrench(w)
                        } else {
                            a.inverse_transform_wrench(w)
                        };
                        let [fx, fy, fz] = result.force.0;
                        let [tx, ty, tz] = result.torque.0;
                        put(data, &[fx, fy, fz, tx, ty, tz])
                    }
                    _ => 0,
                }
            }
            _ => 0,
        }
    })
}

/// Operate in the buffer allocated once by mesh_values. Never resize it while
/// JS holds views. Read both operands before writing an overlapping output.
#[no_mangle]
pub extern "C" fn mapped_math(
    width: usize,
    op: u32,
    dst: usize,
    lhs: usize,
    rhs: usize,
    scale: f64,
) -> f64 {
    use crate::math::{Quat, Vec2};
    if !scale.is_finite() {
        return f64::NAN;
    }
    DATA.with_borrow_mut(|data| {
        macro_rules! run {
            ($ty:ty, $product:expr) => {{
                let Some(left) = <$ty>::map(data, lhs) else {
                    return f64::NAN;
                };
                let a = left.get();
                let Some(right) = <$ty>::map(data, rhs) else {
                    return f64::NAN;
                };
                let b = right.get();
                if !a.is_finite() || !b.is_finite() {
                    return f64::NAN;
                }
                let Some(mut out) = <$ty>::map(data, dst) else {
                    return f64::NAN;
                };
                let value = match op {
                    0 => a * scale,
                    1 => a + b * scale,
                    2 => a.normalized(),
                    3 => return a.dot(b),
                    4 => ($product)(a, b),
                    _ => return f64::NAN,
                };
                if !value.is_finite() {
                    return f64::NAN;
                }
                out.set(value);
                0.
            }};
        }
        match width {
            2 if op != 4 => run!(Vec2, |a, _| a),
            3 => run!(Vec3, Vec3::cross),
            4 => run!(Quat, core::ops::Mul::mul),
            _ => f64::NAN,
        }
    })
}

/// Fixed single-precision matrix operations. The input buffer is row-major
/// except for read/write block operations with column_major enabled.
#[no_mangle]
pub extern "C" fn single_matrix6(
    op: u32,
    rows: usize,
    cols: usize,
    row: usize,
    col: usize,
    column_major: bool,
) -> usize {
    use crate::matrix::{Mat6f, StorageOrder, MAX_ELEMENTS};
    fn operation(
        op: u32,
        values: &[f32],
        shape: [usize; 2],
        origin: [usize; 2],
        order: StorageOrder,
    ) -> Option<Vec<f32>> {
        let matrix = |data: &[f32]| Mat6f::read_block(data, [6, 6], [0, 0], StorageOrder::RowMajor);
        let flatten = |m: Mat6f| m.0.as_flattened().to_vec();
        match op {
            0 => Some(flatten(Mat6f::read_block(values, shape, origin, order)?)),
            1 => {
                let (input, block) = values.split_at_checked(values.len().checked_sub(36)?)?;
                let mut result = input.to_vec();
                matrix(block)?.write_block(&mut result, shape, origin, order)?;
                Some(result)
            }
            2 => Some(flatten(matrix(values)?.transpose())),
            3 => {
                let (a, b) = values.split_at_checked(36)?;
                Some(flatten(matrix(a)? * matrix(b)?))
            }
            4 => {
                let (a, b) = values.split_at_checked(36)?;
                let x: [f32; 6] = b.try_into().ok()?;
                Some((matrix(a)? * x).to_vec())
            }
            _ => None,
        }
    }
    DATA.with_borrow_mut(|data| {
        if data.len() > MAX_ELEMENTS + 36 || !data.iter().all(|v| (*v as f32).is_finite()) {
            return 0;
        }
        let input: Vec<_> = data.iter().map(|x| *x as f32).collect();
        let order = if column_major {
            StorageOrder::ColumnMajor
        } else {
            StorageOrder::RowMajor
        };
        let Some(result) = operation(op, &input, [rows, cols], [row, col], order) else {
            return 0;
        };
        if !result.iter().all(|x| x.is_finite()) {
            return 0;
        }
        data.clear();
        data.extend(result.into_iter().map(f64::from));
        data.len()
    })
}
