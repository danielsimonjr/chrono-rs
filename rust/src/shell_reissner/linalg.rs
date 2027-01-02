//! Small fixed-size matrix helpers for the Reissner shell. Matrices are row
//! major arrays of arrays; a `Matrix3` acts on `Vec3`.
use crate::math::{Quat, Vec3};
use crate::mbd_matrix::Matrix;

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

/// `a v` (`ChMatrix33 * ChVector3`).
pub fn apply(a: &Matrix3, v: Vec3) -> Vec3 {
    Matrix(*a) * v
}

/// `a^T v`.
pub fn apply_t(a: &Matrix3, v: Vec3) -> Vec3 {
    Matrix(*a).transpose() * v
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

#[cfg(test)]
mod tests {
    use super::*;

    // The row sums that `apply` and `apply_t` replaced, in their order: `a v` and `a^T v`
    // (also the copies of hexa and tetra10).
    fn rows(a: &Matrix3, v: Vec3) -> [f64; 3] {
        [0, 1, 2].map(|i| a[i][0] * v.x + a[i][1] * v.y + a[i][2] * v.z)
    }

    fn columns(a: &Matrix3, v: Vec3) -> [f64; 3] {
        [0, 1, 2].map(|j| a[0][j] * v.x + a[1][j] * v.y + a[2][j] * v.z)
    }

    #[test]
    fn products_keep_every_bit() {
        let special = [
            0.,
            -0.,
            1.,
            -1.,
            f64::MIN_POSITIVE / 3.,
            -5e-324,
            1e308,
            -1e308,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NAN,
            0.1,
            -0.7,
        ];
        // Rust does not specify the sign and payload of a computed NaN, so each NaN counts as the same value.
        let bits = |r: [f64; 3]| r.map(|x| if x.is_nan() { f64::NAN } else { x }.to_bits());
        let mut state = 0x9E37_79B9_7F4A_7C15u64;
        let mut pick = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            special[(state % special.len() as u64) as usize]
        };
        for _ in 0..4000 {
            let a: Matrix3 = std::array::from_fn(|_| std::array::from_fn(|_| pick()));
            let v = Vec3::new(pick(), pick(), pick());
            let (p, q) = (apply(&a, v), apply_t(&a, v));
            assert_eq!(bits([p.x, p.y, p.z]), bits(rows(&a, v)), "{a:?} {v:?}");
            assert_eq!(bits([q.x, q.y, q.z]), bits(columns(&a, v)), "{a:?} {v:?}");
        }
        // Three products of -0 sum to -0, which a sum from +0 would lose.
        let a = [[-0., 1., -0.], [0., 0., 0.], [1., 1., 1.]];
        let p = apply(&a, Vec3::new(1., -0., 1.));
        assert!(p.x == 0. && p.x.is_sign_negative());
        let q = apply_t(&a, Vec3::new(1., -0., -0.));
        assert!(q.x == 0. && q.x.is_sign_negative() && q.z.is_sign_negative());
    }
}
