//! `CubicSolve` and `CubicEigen` of SphForceWCSPH.cu:344 and :432, the eigenvalue helpers of the
//! granular kernels. No kernel of the C++ calls them.
//!
//! The compiled `CubicSolve` drops cubics that have three real roots: it takes `acos` for a cosine
//! in [0, 1] only (SphForceWCSPH.cu:414), although the angle exists for all of [-1, 1], so
//! `(x - 1)(x - 2)(x - 4)`, whose cosine is negative for the opposite cubic, gives zeros. It also
//! returns zeros where a coefficient after the first is below 1e-9, writes pi with eight digits and
//! adds 1e-9 under a root. `CubicEigen` offsets a divisor by 1e-9 and divides by zero where the
//! direction has no x component. By default the functions return the roots and the direction
//! themselves; `compiled_quirks` returns the compiled values.
use crate::math::Vec3;
use std::f64::consts::PI;

/// The pi of `CubicSolve`.
#[allow(clippy::approx_constant)]
const COMPILED_PI: f64 = 3.1415926;

/// The three real roots of `a x³ + b x² + c x + d`, in the order of the C++: `2 sqrt(-q)
/// cos((angle + 2 pi k) / 3) - b / (3 a)` for k = 0, 1, 2, the largest first. None where `a` is
/// zero, for a non-finite coefficient, and where two roots are complex. With `compiled_quirks` the
/// zeros of the C++ stand for the cases that it rejects.
pub fn cubic_solve(a: f64, b: f64, c: f64, d: f64, compiled_quirks: bool) -> Option<[f64; 3]> {
    if ![a, b, c, d].iter().all(|x| x.is_finite()) {
        return None;
    }
    let rejected = compiled_quirks.then_some([0.; 3]);
    if a == 0. {
        return rejected;
    }
    let (b, c, d) = (b / a, c / a, d / a);
    if compiled_quirks && [b, c, d].iter().any(|x| x.abs() < 1e-9) {
        return rejected;
    }
    let q = (3. * c - b * b) / 9.;
    let r = (-(27. * d) + b * (9. * c - 2. * (b * b))) / 54.;
    let disc = q * q * q + r * r;
    let shift = b / 3.;
    if disc > 0. {
        return rejected;
    }
    if disc == 0. {
        // The C++ takes the cube root of |r|, which mirrors the roots about the shift for r < 0.
        let r13 = if compiled_quirks {
            r.abs().cbrt()
        } else {
            r.cbrt()
        };
        return Some([-shift + 2. * r13, -(r13 + shift), -(r13 + shift)]);
    }
    let (margin, pi) = if compiled_quirks {
        (1.0e-9, COMPILED_PI)
    } else {
        (0., PI)
    };
    let cosine = r / (-q * -q * -q + margin).sqrt();
    if compiled_quirks && !(0. ..=1.).contains(&cosine) {
        return rejected;
    }
    let angle = cosine.clamp(-1., 1.).acos();
    let size = 2. * (-q).sqrt();
    Some([0., 2., 4.].map(|k| -shift + size * ((angle + k * pi) / 3.).cos()))
}

/// The unit direction that the rows `m1` and `m2` of a singular matrix map to zero (the
/// eigenvector, given the matrix minus the eigenvalue), with a positive x component; None where the
/// rows are parallel or not finite. The third row and the constants that the C++ takes enter no
/// result. With `compiled_quirks` the direction carries the 1e-9 offset of the C++ and is None
/// where that divides by zero.
pub fn cubic_eigen(m1: Vec3, m2: Vec3, compiled_quirks: bool) -> Option<Vec3> {
    let v = if compiled_quirks {
        let b = m1.y + 1.0e-9;
        let z = (-m2.x + m1.x * m2.y / b) / (m2.z - m1.z * m2.y / b);
        Vec3::new(1., (-m1.x - m1.z * z) / b, z)
    } else {
        let v = m1.cross(m2);
        if v.x < 0. {
            -v
        } else {
            v
        }
    };
    let size = super::length(v);
    (v.is_finite() && size.is_finite() && size > 0.).then(|| v / size)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn three_real_roots_are_found_where_the_compiled_solver_gives_zeros() {
        for roots in [
            [4., 2., 1.],
            [-1., -2., -4.],
            [5., 0., -5.],
            [3., -1., -1.],
            [1., 1., -2.],
        ] {
            let [r, s, t]: [f64; 3] = roots;
            let c = [-(r + s + t), r * s + s * t + t * r, -r * s * t];
            let mut x = cubic_solve(2., 2. * c[0], 2. * c[1], 2. * c[2], false).unwrap();
            x.sort_by(|a, b| b.total_cmp(a));
            for (a, e) in x.iter().zip(roots) {
                // A double root is sensitive to the square root of the rounding.
                assert!((a - e).abs() < 1e-7, "{roots:?}: {x:?}");
            }
        }
        assert_eq!(cubic_solve(1., 0., 1., 1., false), None);
        assert_eq!(cubic_solve(0., 1., 1., 1., false), None);
        assert_eq!(cubic_solve(0., 1., 1., 1., true), Some([0.; 3]));
        assert_eq!(cubic_solve(1., f64::NAN, 1., 1., true), None);
        // (x + 1)(x + 2)(x + 4) and (x - 1)(x - 2)(x - 4) mirror each other: one cosine is negative.
        let zeros = [[7., 14., 8.], [-7., 14., -8.]]
            .map(|c| cubic_solve(1., c[0], c[1], c[2], true) == Some([0.; 3]));
        assert_ne!(zeros[0], zeros[1]);
    }

    #[test]
    fn the_direction_is_normal_to_both_rows() {
        let (a, b) = (Vec3::new(0.3, -1.2, 0.5), Vec3::new(2., 0.4, -0.7));
        let v = cubic_eigen(a, b, false).unwrap();
        assert!(v.dot(a).abs() < 1e-15 && v.dot(b).abs() < 1e-15 && v.x > 0.);
        assert!((v.dot(v) - 1.).abs() < 1e-15);
        // No x component: the compiled form, which fixes x to one, divides by zero.
        let (a, b) = (Vec3::new(1., 0., 0.), Vec3::new(1., 1., 0.));
        assert_eq!(cubic_eigen(a, b, false).unwrap(), Vec3::new(0., 0., 1.));
        assert_eq!(cubic_eigen(a, a, false), None);
        assert_eq!(cubic_eigen(a, b, true), None);
    }
}
