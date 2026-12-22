//! Small fixed-size matrix helpers for the Reissner shell. Matrices are row
//! major arrays of arrays; a `Matrix3` acts on `Vec3`.
use crate::math::{Quat, Vec3};

pub type Matrix3 = [[f64; 3]; 3];

pub const ZERO3: Matrix3 = [[0.; 3]; 3];
pub const EYE3: Matrix3 = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

pub fn mul(a: &Matrix3, b: &Matrix3) -> Matrix3 {
    let mut r = ZERO3;
    for (i, row) in r.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    r
}

pub fn transpose(a: &Matrix3) -> Matrix3 {
    let mut r = ZERO3;
    for (i, row) in r.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = a[j][i];
        }
    }
    r
}

pub fn add(a: &Matrix3, b: &Matrix3) -> Matrix3 {
    let mut r = *a;
    for (row, other) in r.iter_mut().zip(b) {
        for (v, o) in row.iter_mut().zip(other) {
            *v += o;
        }
    }
    r
}

pub fn sub(a: &Matrix3, b: &Matrix3) -> Matrix3 {
    let mut r = *a;
    for (row, other) in r.iter_mut().zip(b) {
        for (v, o) in row.iter_mut().zip(other) {
            *v -= o;
        }
    }
    r
}

pub fn scale(a: &Matrix3, s: f64) -> Matrix3 {
    let mut r = *a;
    for v in r.iter_mut().flatten() {
        *v *= s;
    }
    r
}

pub fn apply(a: &Matrix3, v: Vec3) -> Vec3 {
    Vec3::new(
        a[0][0] * v.x + a[0][1] * v.y + a[0][2] * v.z,
        a[1][0] * v.x + a[1][1] * v.y + a[1][2] * v.z,
        a[2][0] * v.x + a[2][1] * v.y + a[2][2] * v.z,
    )
}

/// `a^T v`.
pub fn apply_t(a: &Matrix3, v: Vec3) -> Vec3 {
    Vec3::new(
        a[0][0] * v.x + a[1][0] * v.y + a[2][0] * v.z,
        a[0][1] * v.x + a[1][1] * v.y + a[2][1] * v.z,
        a[0][2] * v.x + a[1][2] * v.y + a[2][2] * v.z,
    )
}

pub fn column(a: &Matrix3, j: usize) -> Vec3 {
    Vec3::new(a[0][j], a[1][j], a[2][j])
}

pub fn diagonal(d: f64) -> Matrix3 {
    [[d, 0., 0.], [0., d, 0.], [0., 0., d]]
}

pub fn trace(a: &Matrix3) -> f64 {
    a[0][0] + a[1][1] + a[2][2]
}

/// Matrix of the cross product, `star(a) * b = a x b`.
pub fn star(v: Vec3) -> Matrix3 {
    [[0., -v.z, v.y], [v.z, 0., -v.x], [-v.y, v.x, 0.]]
}

/// Matrix of the double cross product, `star2(a, b) * c = a x (b x c)`.
pub fn star2(a: Vec3, b: Vec3) -> Matrix3 {
    [
        [-a.y * b.y - a.z * b.z, a.y * b.x, a.z * b.x],
        [a.x * b.y, -a.z * b.z - a.x * b.x, a.z * b.y],
        [a.x * b.z, a.y * b.z, -a.x * b.x - a.y * b.y],
    ]
}

/// Outer product `a b^T`.
pub fn outer(a: Vec3, b: Vec3) -> Matrix3 {
    [
        [a.x * b.x, a.x * b.y, a.x * b.z],
        [a.y * b.x, a.y * b.y, a.y * b.z],
        [a.z * b.x, a.z * b.y, a.z * b.z],
    ]
}

/// Rotation matrix of a quaternion, with the arithmetic of `ChMatrix33::SetFromQuaternion`.
pub fn from_quat(q: Quat) -> Matrix3 {
    let (e0e0, e1e1, e2e2, e3e3) = (q.w * q.w, q.x * q.x, q.y * q.y, q.z * q.z);
    let (e0e1, e0e2, e0e3) = (q.w * q.x, q.w * q.y, q.w * q.z);
    let (e1e2, e1e3, e2e3) = (q.x * q.y, q.x * q.z, q.y * q.z);
    [
        [
            (e0e0 + e1e1) * 2. - 1.,
            (e1e2 - e0e3) * 2.,
            (e1e3 + e0e2) * 2.,
        ],
        [
            (e1e2 + e0e3) * 2.,
            (e0e0 + e2e2) * 2. - 1.,
            (e2e3 - e0e1) * 2.,
        ],
        [
            (e1e3 - e0e2) * 2.,
            (e2e3 + e0e1) * 2.,
            (e0e0 + e3e3) * 2. - 1.,
        ],
    ]
}

/// Unit quaternion of a rotation vector, as `ChQuaternion::SetFromRotVec`.
pub fn quat_from_rotation_vector(v: Vec3) -> Quat {
    let theta_squared = v.dot(v);
    if theta_squared > 1e-30 {
        let theta = theta_squared.sqrt();
        let half = theta / 2.;
        let k = half.sin() / theta;
        Quat::new(half.cos(), v.x * k, v.y * k, v.z * k)
    } else {
        Quat::new(1., v.x * 0.5, v.y * 0.5, v.z * 0.5)
    }
}

/// `a b` for `R x K` and `K x C` arrays.
pub fn product<const R: usize, const K: usize, const C: usize>(
    a: &[[f64; K]; R],
    b: &[[f64; C]; K],
) -> [[f64; C]; R] {
    let mut out = [[0.; C]; R];
    for (i, row) in out.iter_mut().enumerate() {
        for (k, a_ik) in a[i].iter().enumerate() {
            if *a_ik != 0. {
                for (v, b_kj) in row.iter_mut().zip(&b[k]) {
                    *v += a_ik * b_kj;
                }
            }
        }
    }
    out
}

/// `a^T b` for `K x R` and `K x C` arrays.
pub fn transposed_product<const R: usize, const K: usize, const C: usize>(
    a: &[[f64; R]; K],
    b: &[[f64; C]; K],
) -> [[f64; C]; R] {
    let mut out = [[0.; C]; R];
    for k in 0..K {
        for (i, a_ki) in a[k].iter().enumerate() {
            if *a_ki != 0. {
                for (v, b_kj) in out[i].iter_mut().zip(&b[k]) {
                    *v += a_ki * b_kj;
                }
            }
        }
    }
    out
}

/// Copy a 3 x 3 block into a matrix with `C` columns.
pub fn put<const C: usize>(m: &mut [[f64; C]], row: usize, col: usize, block: &Matrix3) {
    for (i, r) in block.iter().enumerate() {
        m[row + i][col..col + 3].copy_from_slice(r);
    }
}
