//! Finite-rotation algebra of the Euler-Rodrigues parameters, following
//! `chrono::fea::rotutils` (adapted from MBDyn). Each coefficient set is a
//! truncated series below a threshold that depends on how many coefficients
//! are requested, and a closed form above it. The series threshold is chosen
//! by the highest coefficient requested, as in Chrono. Matrices are row-major
//! 3×3 arrays; rotation vectors are in radians.
//!
//! The C++ templates take a second vector `p` whose length selects the series
//! or the closed form. Every Chrono call passes `p = phi`, as these functions do.
use crate::math::Vec3;
use crate::shell_reissner::linalg::{
    add, apply, mul, outer, scale, star, star2, sub, trace, transpose, Matrix3, EYE3,
};

/// `SerCoeff`: the denominators of the series of the coefficients a to f.
pub const SERIES: [[f64; 9]; 6] = [
    [
        1.,
        -6.,
        120.,
        -5040.,
        362880.,
        -39916800.,
        6227020800.,
        -1307674368000.,
        355687428096000.,
    ],
    [
        2.,
        -24.,
        720.,
        -40320.,
        3628800.,
        -479001600.,
        87178291200.,
        -20922789888000.,
        6402373705728000.,
    ],
    [
        6.,
        -120.,
        5040.,
        -362880.,
        39916800.,
        -6227020800.,
        1307674368000.,
        -355687428096000.,
        1.21645100408832e17,
    ],
    [
        -12.,
        180.,
        -6720.,
        453600.,
        -47900160.,
        7264857600.,
        -1494484992000.,
        400148356608000.,
        -1.3516122267648e17,
    ],
    [
        -60.,
        1260.,
        -60480.,
        4989600.,
        -622702080.,
        108972864000.,
        -25406244864000.,
        7602818775552000.,
        -2.83838567620608e18,
    ],
    [
        90.,
        -1680.,
        75600.,
        -5987520.,
        726485760.,
        -124540416000.,
        28582025472000.,
        -8447576417280000.,
        3.122224243826688e18,
    ],
];

/// `SerTrunc`: the number of series terms summed for each coefficient
/// (up to phi^16).
pub const TRUNCATION: [usize; 6] = [9; 6];
/// `SerThrsh`: below these rotation angles (rad) the series replaces the
/// closed form of each coefficient.
pub const THRESHOLD: [f64; 6] = [1.1, 1.3, 1.5, 1.6, 1.7, 1.8];

/// `RotCo(count, phi, phi, cf)`: the first `count` coefficients a, b, c, d, e, f of the rotation vector `phi`
/// (`CoeffA` to `CoeffF` for `count` 1 to 6); the others are zero. `None` for a count outside 1 to 6.
pub fn coefficients(count: usize, phi: Vec3) -> Option<[f64; 6]> {
    (1..=6).contains(&count).then(|| series(count, phi))
}

fn series(count: usize, phi: Vec3) -> [f64; 6] {
    let phi2 = phi.dot(phi);
    let mut cf = [0.; 6];
    if phi2.sqrt() < THRESHOLD[count - 1] {
        let mut powers = [1.; 10];
        for j in 1..10 {
            powers[j] = powers[j - 1] * phi2;
        }
        for (k, c) in cf.iter_mut().enumerate().take(count) {
            for j in 0..TRUNCATION[k] {
                *c += powers[j] / SERIES[k][j];
            }
        }
        return cf;
    }
    let angle = phi2.sqrt();
    cf[0] = angle.sin() / angle;
    if count > 1 {
        cf[1] = (1. - angle.cos()) / phi2;
    }
    if count > 2 {
        cf[2] = (1. - cf[0]) / phi2;
    }
    if count > 3 {
        cf[3] = (cf[0] - cf[1] * 2.) / phi2;
    }
    if count > 4 {
        cf[4] = (cf[1] - cf[2] * 3.) / phi2;
    }
    if count > 5 {
        cf[5] = (cf[2] - cf[1] - cf[3] * 4.) / phi2;
    }
    cf
}

/// `CoeffCStar`: `c* = -d / (2 b)` with the four coefficients of `phi`. Infinite at `|phi| = 2 pi`, where `b` vanishes.
pub fn coefficient_c_star(phi: Vec3) -> f64 {
    let c = series(4, phi);
    -c[3] / (c[1] * 2.)
}

/// `CoeffEStar`: `c*` and `e* = -(e + f) / (4 b)` with the six coefficients of `phi`.
pub fn coefficients_e_star(phi: Vec3) -> [f64; 2] {
    let c = series(6, phi);
    [-c[3] / (c[1] * 2.), -(c[4] + c[5]) / (c[1] * 4.)]
}

/// `Rot`: `I + a phi x + b phi x phi x`, the rotation matrix of `phi`.
pub fn rot(phi: Vec3) -> Matrix3 {
    let c = series(2, phi);
    add(&add(&EYE3, &star(phi * c[0])), &star2(phi, phi * c[1]))
}

/// `RotAndDRot`: the rotation matrix and the matrix `G` with `dPhi Phi^T = G dphi`.
pub fn rot_and_drot(phi: Vec3) -> (Matrix3, Matrix3) {
    let c = series(3, phi);
    (
        add(&add(&EYE3, &star(phi * c[0])), &star2(phi, phi * c[1])),
        add(&add(&EYE3, &star(phi * c[1])), &star2(phi, phi * c[2])),
    )
}

/// `DRot`: the matrix `G` with `dPhi Phi^T = G dphi`.
pub fn drot(phi: Vec3) -> Matrix3 {
    rot_and_drot(phi).1
}

/// `DRot_I`: the inverse of `G`, `I - phi x / 2 + c* phi x phi x`.
pub fn drot_inverse(phi: Vec3) -> Matrix3 {
    let starred = coefficient_c_star(phi);
    add(&add(&EYE3, &star(phi * (-0.5))), &star2(phi, phi * starred))
}

/// `DRot_IT`: the transposed inverse of `G`, `I + phi x / 2 + c* phi x phi x`.
pub fn drot_inverse_transpose(phi: Vec3) -> Matrix3 {
    let starred = coefficient_c_star(phi);
    add(&add(&EYE3, &star(phi * 0.5)), &star2(phi, phi * starred))
}

/// `VecRot`: the rotation vector of a rotation matrix, of length in `[0, pi]`.
pub fn vec_rot(m: &Matrix3) -> Vec3 {
    let cosphi = (trace(m) - 1.) / 2.;
    if cosphi > 0. {
        let unit = Vec3::new(
            0.5 * (m[2][1] - m[1][2]),
            0.5 * (m[0][2] - m[2][0]),
            0.5 * (m[1][0] - m[0][1]),
        );
        let sinphi = unit.norm();
        let phi = sinphi.atan2(cosphi);
        let a = series(1, Vec3::new(phi, 0., 0.))[0];
        unit / a
    } else {
        let mt = transpose(m);
        let mut eet = scale(&add(m, &mt), 0.5);
        for (i, row) in eet.iter_mut().enumerate() {
            row[i] -= cosphi;
        }
        let mut maxcol = 0;
        if eet[1][1] > eet[0][0] {
            maxcol = 1;
        }
        if eet[2][2] > eet[maxcol][maxcol] {
            maxcol = 2;
        }
        let col = Vec3::new(eet[0][maxcol], eet[1][maxcol], eet[2][maxcol]);
        let unit = col / (eet[maxcol][maxcol] * (1. - cosphi)).sqrt();
        let sinphi = -trace(&mul(&star(unit), m)) / 2.;
        unit * sinphi.atan2(cosphi)
    }
}

/// `Elle`: the matrix `L(phi, a)` with `dG a = L dphi`.
pub fn elle(phi: Vec3, a: Vec3) -> Matrix3 {
    let c = series(5, phi);
    let mut l = star(a * (-c[1]));
    let sum = add(&star2(phi, a * c[2]), &star(phi.cross(a * c[2])));
    l = sub(&l, &sum);
    let t3 = outer(phi.cross(a), phi * c[3]);
    let t4 = outer(apply(&star2(phi, phi), a), phi * c[4]);
    add(&add(&l, &t3), &t4)
}
