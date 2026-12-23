// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The smoothing kernels of Chrono::Multicore (ChFluidKernels.h) that the
//! fluid and MPM containers evaluate. Distances and smoothing lengths are
//! in m; kernels in 1/m^3, gradients in 1/m^4 and Laplacians in 1/m^5
//! (`kernel`, `unormalized_spiky` and `N` are dimensionless). Every
//! function refuses a negative or non-finite distance, a non-finite
//! displacement and a smoothing length that is not finite and positive.
//!
//! The arithmetic follows the macros of the header (`std::pow` as `powf`,
//! left-to-right products), so native results agree with the compiled
//! ones to the last bit. `cubic_spline` and `grad_cubic_spline` are the
//! cubic spline of [`crate::sph::Kernel`], whose products are grouped
//! differently (a few units in the last place).

use crate::math::Vec3;
use crate::sph::{length, Kernel};

/// `F_PI` of the header (the double nearest π).
const F_PI: f64 = std::f64::consts::PI;

fn valid(dist: f64, h: f64) -> bool {
    dist.is_finite() && dist >= 0. && h.is_finite() && h > 0.
}

fn valid3(xij: Vec3, dist: f64, h: f64) -> bool {
    xij.is_finite() && valid(dist, h)
}

// std::pow(x, n) of the header.
fn pow(x: f64, n: f64) -> f64 {
    x.powf(n)
}

// The (d <= h) factor of the header.
fn inside(dist: f64, h: f64) -> f64 {
    if dist <= h {
        1.
    } else {
        0.
    }
}

/// `N`: the cubic B-spline weight of the MPM grid at `dist` from a node of
/// spacing `h`, zero from 2 h.
pub fn mpm_weight(dist: f64, h: f64) -> Option<f64> {
    if !valid(dist, h) {
        return None;
    }
    let x = dist / h;
    let cube = |x: f64| x * x * x;
    Some(if x < 1. {
        0.5 * cube(x) - x * x + 2.0 / 3.0
    } else if x < 2. {
        -(1.0 / 6.0) * cube(x) + x * x - 2.0 * x + 4.0 / 3.0
    } else {
        0.
    })
}

/// `cubic_spline`: W(q) = (2 − q)³ − 4 (1 − q)³ for q < 1 and (2 − q)³ for
/// q < 2, over 4 π h³ ([`Kernel::CubicSpline`]).
pub fn cubic_spline(dist: f64, h: f64) -> Option<f64> {
    valid(dist, h).then(|| Kernel::CubicSpline.value(dist, h))
}

/// `grad_cubic_spline` for the displacement `xij` (its length is the
/// distance), [`Kernel::CubicSpline`]. The SPH kernel returns zero below
/// q = 1e-8, where the header gives −3 xij / (π h⁵).
pub fn grad_cubic_spline(xij: Vec3, h: f64) -> Option<Vec3> {
    valid3(xij, length(xij), h).then(|| Kernel::CubicSpline.gradient(xij, h))
}

/// `poly6` (`KERNEL`): 315 (h² − d²)³ / (64 π h⁹). The header leaves out
/// its `(dist <= h)` factor, so the compiled kernel grows again past h
/// (negative, then large; ChFluidKernels.h:91); with `compiled_quirks`
/// false it is zero there,
/// as the support of the kernel is [0, h].
pub fn poly6(dist: f64, h: f64, compiled_quirks: bool) -> Option<f64> {
    if !valid(dist, h) {
        return None;
    }
    if dist > h && !compiled_quirks {
        return Some(0.);
    }
    // CPOLY6: 64.0 * F_PI * H9, multiplied left to right.
    let den = 64.0 * F_PI * h * h * h * h * h * h * h * h * h;
    Some(315.0 / den * pow(h * h - dist * dist, 3.))
}

/// `grad_poly6`: −945 (h² − d²)² xij / (32 π h⁹), zero past h.
pub fn grad_poly6(xij: Vec3, dist: f64, h: f64) -> Option<Vec3> {
    if !valid3(xij, dist, h) {
        return None;
    }
    let s = inside(dist, h) * -945.0 / (32.0 * F_PI * pow(h, 9.)) * pow(h * h - dist * dist, 2.);
    Some(xij * s)
}

/// `spiky`: 15 (h − d)³ / (π h⁶), zero past h.
pub fn spiky(dist: f64, h: f64) -> Option<f64> {
    valid(dist, h).then(|| inside(dist, h) * 15.0 / (F_PI * pow(h, 6.)) * pow(h - dist, 3.))
}

/// `grad_spiky`: the gradient of [`spiky`], −45 (h − d)² xij / (π h⁶ d),
/// zero past h. The header multiplies `KGSPIKY` by xij itself
/// (ChFluidKernels.h:102), which gives d times the gradient; with
/// `compiled_quirks` true that value is returned. Refused at d = 0 unless
/// `compiled_quirks` is true.
pub fn grad_spiky(xij: Vec3, dist: f64, h: f64, compiled_quirks: bool) -> Option<Vec3> {
    if !valid3(xij, dist, h) || (dist == 0. && !compiled_quirks) {
        return None;
    }
    // CGSPIKY: F_PI * H6, multiplied left to right.
    let den = F_PI * h * h * h * h * h * h;
    let compiled = xij * (inside(dist, h) * -45.0 / den * pow(h - dist, 2.));
    if compiled_quirks {
        return Some(compiled);
    }
    Some(Vec3::new(
        compiled.x / dist,
        compiled.y / dist,
        compiled.z / dist,
    ))
}

/// `unormalized_spiky`: 15 (1 − d/h)² / (π h³), without a cutoff.
pub fn unormalized_spiky(dist: f64, h: f64) -> Option<f64> {
    if !valid(dist, h) {
        return None;
    }
    let k = 15.0 / (F_PI * h * h * h);
    let s = 1.0 - dist / h;
    Some(k * (s * s))
}

/// `unormalized_grad_spiky` (`GRAD_KERNEL`): −15 (1 − d/h) xij / (π h⁴ d),
/// without a cutoff. Refused at d = 0, where the header divides by zero.
pub fn unormalized_grad_spiky(xij: Vec3, dist: f64, h: f64) -> Option<Vec3> {
    if !valid3(xij, dist, h) || dist == 0. {
        return None;
    }
    let k = 15.0 / (F_PI * h * h * h);
    let s = -k * (1.0 - dist / h) / h;
    // real3 / real divides each component.
    Some(Vec3::new(
        s * xij.x / dist,
        s * xij.y / dist,
        s * xij.z / dist,
    ))
}

/// `viscosity`: 15 (−d³/(2h³) + d²/h² + h/(2d) − 1) xij / (2 π h³), zero
/// past h. Refused at d = 0, where the header divides by zero.
pub fn viscosity(xij: Vec3, dist: f64, h: f64) -> Option<Vec3> {
    if !valid3(xij, dist, h) || dist == 0. {
        return None;
    }
    let d = dist;
    let shape = -(d * d * d) / (2. * h * h * h) + (d * d) / (h * h) + h / (2. * d) - 1.;
    let s = inside(d, h) * 15.0 / (2. * F_PI * pow(h, 3.)) * shape;
    Some(xij * s)
}

/// `grad2_viscosity` (`GRAD2_KERNEL`): 45 (h − d) / (π h⁶) in all three
/// components, zero past h. `xij` is not read.
pub fn grad2_viscosity(xij: Vec3, dist: f64, h: f64) -> Option<Vec3> {
    if !valid3(xij, dist, h) {
        return None;
    }
    let s = inside(dist, h) * 45.0 / (F_PI * pow(h, 6.)) * (h - dist);
    Some(Vec3::new(s, s, s))
}

/// `kernel`, of the constraint fluid paper: (1 − (d/h)²)³, zero past h.
pub fn kernel(dist: f64, h: f64) -> Option<f64> {
    if !valid(dist, h) {
        return None;
    }
    if dist > h {
        return Some(0.);
    }
    Some(pow(1. - pow(dist / h, 2.), 3.))
}

/// `grad2_poly6`, the Laplacian of `poly6`:
/// 945 (h² − d²)(7 d² − 3 h²) / (32 π h⁹), zero past h.
pub fn grad2_poly6(dist: f64, h: f64) -> Option<f64> {
    if !valid(dist, h) {
        return None;
    }
    if dist > h {
        return Some(0.);
    }
    let d = dist;
    Some(945.0 / (32.0 * F_PI * pow(h, 9.)) * (h * h - d * d) * (7. * d * d - 3. * h * h))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn invalid_inputs_are_refused() {
        let x = Vec3::new(0.1, 0., 0.);
        for (d, h) in [
            (-0.1, 1.),
            (f64::NAN, 1.),
            (0.1, 0.),
            (0.1, -1.),
            (0.1, f64::INFINITY),
        ] {
            assert_eq!(mpm_weight(d, h), None);
            assert_eq!(cubic_spline(d, h), None);
            assert_eq!(poly6(d, h, false), None);
            assert_eq!(spiky(d, h), None);
            assert_eq!(kernel(d, h), None);
            assert_eq!(grad2_poly6(d, h), None);
            assert_eq!(grad_poly6(x, d, h), None);
            assert_eq!(viscosity(x, d, h), None);
        }
        let nan = Vec3::new(f64::NAN, 0., 0.);
        assert_eq!(grad_spiky(nan, 0.1, 1., true), None);
        assert_eq!(grad_spiky(Vec3::ZERO, 0., 1., false), None);
        assert_eq!(grad_cubic_spline(nan, 1.), None);
        assert_eq!(unormalized_grad_spiky(Vec3::ZERO, 0., 1.), None);
        assert_eq!(viscosity(Vec3::ZERO, 0., 1.), None);
    }
}
