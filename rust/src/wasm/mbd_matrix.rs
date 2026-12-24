//! Bounded row-major multibody matrix operations.
use super::{geometry::DATA, rotation::sequence};
use crate::{
    math::{Quat, Vec3},
    mbd_matrix::{
        double_star33, fm, fp, gl, gl_t_times_v, gl_times_q, gw, star33, star44, Matrix, Matrix33,
        Matrix43,
    },
};

mod frame;

fn run(operation: impl FnOnce(&[f64]) -> Option<Vec<f64>>) -> usize {
    DATA.with_borrow_mut(|data| {
        if data.len() > 32 || !data.iter().all(|v| v.is_finite()) {
            return 0;
        }
        let Some(result) = operation(data) else {
            return 0;
        };
        if !result.iter().all(|v| v.is_finite()) {
            return 0;
        }
        data.clear();
        data.extend(result);
        data.len()
    })
}

fn read<const R: usize, const C: usize>(data: &[f64]) -> Option<Matrix<R, C>> {
    let (rows, tail) = data.as_chunks::<C>();
    if !tail.is_empty() {
        return None;
    }
    Some(Matrix(rows.try_into().ok()?))
}

fn flat<const R: usize, const C: usize>(m: Matrix<R, C>) -> Vec<f64> {
    m.0.as_flattened().to_vec()
}

/// Modes 0..3 construct Fp, Fm, Gl, Gw. Modes 4..8 construct the single
/// and double 3×3 stars, the 4×4 star and its two partial transforms.
/// Modes 9 and 10 apply Gl or its transpose directly.
/// Modes 11..16 construct scale, diagonal, symmetric, tensor product,
/// column and angle-axis matrices. Modes 17 and 18 import and export
/// column-major ChMatrix43 buffers. Modes 20..25 and 30..35 construct
/// and extract rotations using the codes of rotation_convert.
/// Modes 40..42 build raw direction axes, 43 and 44 accept raw quaternion
/// or angle-axis coefficients. 45 reads the lower self-adjoint triangle.
/// Modes 50..55 extract raw rotation coefficients.
#[no_mangle]
pub extern "C" fn mbd_operator(mode: u32) -> usize {
    run(|data| {
        let q = |s: &[f64]| Quat::new(s[0], s[1], s[2], s[3]);
        let v = |s: &[f64]| Vec3::new(s[0], s[1], s[2]);
        Some(match (mode, data.len()) {
            (0, 4) => flat(fp(q(data))),
            (1, 4) => flat(fm(q(data))),
            (2, 4) => flat(gl(q(data))),
            (3, 4) => flat(gw(q(data))),
            (4, 3) => flat(star33(v(data))),
            (5, 6) => flat(double_star33(v(data), v(&data[3..]))),
            (6, 4) => flat(star44(q(data))),
            (7, 16) => flat(read::<4, 4>(data)?.semi_transpose()),
            (8, 16) => flat(read::<4, 4>(data)?.semi_negate()),
            (9, 8) => {
                let r = gl_times_q(q(data), q(&data[4..]));
                vec![r.x, r.y, r.z]
            }
            (10, 7) => {
                let r = gl_t_times_v(q(data), v(&data[4..]));
                vec![r.w, r.x, r.y, r.z]
            }
            (11, 1) => flat(Matrix33::scale(data[0])),
            (12, 3) => flat(Matrix33::diagonal(v(data))),
            (13, 6) => flat(Matrix33::symmetric(v(data), v(&data[3..]))),
            (14, 6) => flat(Matrix33::tensor_product(v(data), v(&data[3..]))),
            (15, 9) => flat(Matrix33::from_columns(
                v(data),
                v(&data[3..]),
                v(&data[6..]),
            )),
            (16, 4) => flat(Matrix33::from_angle_axis(data[0], v(&data[1..]))?),
            (17, 12) => flat(Matrix43::from_column_major(data.try_into().ok()?)),
            (18, 12) => read::<4, 3>(data)?.to_column_major().to_vec(),
            (20, 4) => flat(Matrix33::from_quaternion(q(data))?),
            (21, 3) => flat(Matrix33::from_rodrigues(v(data))?),
            (22..=25, 3) => flat(Matrix33::from_angles(sequence(mode - 20)?, v(data))?),
            (40..=42, 3 | 6) => flat(Matrix33::from_raw_axis(
                (mode - 40) as usize,
                v(data),
                (data.len() == 6).then(|| v(&data[3..])),
            )?),
            (43, 4) => flat(Matrix33::from_raw_quaternion(q(data))?),
            (44, 4) => flat(Matrix33::from_raw_angle_axis(data[0], v(&data[1..]))?),
            (45, 9) => {
                let (values, vectors) = read::<3, 3>(data)?.self_adjoint_eigen()?;
                let mut result = values.to_vec();
                result.extend(vectors.0.into_iter().flatten());
                result
            }
            (30 | 50, 9) => {
                let m = read::<3, 3>(data)?;
                let q = if mode == 30 {
                    m.quaternion()?
                } else {
                    m.raw_quaternion()?
                };
                q.components().to_vec()
            }
            (31..=35 | 51..=55, 9) => {
                let m = read::<3, 3>(data)?;
                let r = match mode {
                    31 => m.rodrigues()?,
                    51 => m.raw_rodrigues()?,
                    32..=35 => m.angles(sequence(mode - 30)?)?,
                    _ => m.raw_angles(sequence(mode - 50)?)?,
                };
                vec![r.x, r.y, r.z]
            }
            _ => return None,
        })
    })
}

fn product<const R: usize, const C: usize>(data: &[f64], width: usize) -> Option<Vec<f64>> {
    let (lhs, rhs) = data.split_at_checked(R * C)?;
    let m = read::<R, C>(lhs)?;
    Some(match width {
        0 if rhs.is_empty() => flat(m.transpose()),
        1 => m.apply(rhs.try_into().ok()?).to_vec(),
        3 => flat(m * read::<C, 3>(rhs)?),
        4 => flat(m * read::<C, 4>(rhs)?),
        _ => return None,
    })
}

/// Append a vector (width 1) or matrix (width 3 or 4) after the left
/// matrix. Width 0 transposes the left matrix with no second input.
#[no_mangle]
pub extern "C" fn mbd_product(rows: usize, cols: usize, width: usize) -> usize {
    run(|data| match (rows, cols) {
        (3, 3) => product::<3, 3>(data, width),
        (3, 4) => product::<3, 4>(data, width),
        (4, 3) => product::<4, 3>(data, width),
        (4, 4) => product::<4, 4>(data, width),
        _ => None,
    })
}
