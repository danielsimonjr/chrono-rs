//! Three-dimensional SPH kernels and equations of state from
//! `src/chrono_fsi/sph/physics/SphGeneral.cuh`.
//!
//! All kernels take the smoothing length h. Invalid smoothing lengths,
//! reference densities or sound speeds yield NaN. The expressions follow the
//! operation order of the C++ code, with its truncated constant `INVPI`, so
//! the 64-bit values equal the host build of the upstream functions. See
//! [grid] for the domain, neighbor-grid and rotation helpers of the same header.

use crate::math::Vec3;

pub mod boundary;
pub mod cfd;
pub mod check;
pub mod crm;
pub mod cubic;
pub mod device;
pub mod dynamics;
pub mod fea;
pub mod grid;
pub mod isph;
pub mod logging;
pub mod markers;
pub mod output;
pub mod problem;
pub mod relocator;
pub mod run;
pub mod shifting;
pub mod splashsurf;
pub mod types;
pub mod view;

/// `INVPI` of SphGeneral.cuh: 1/pi cut at 14 digits. It differs from the exact
/// value by 2.1e-15 in relative terms.
#[allow(clippy::approx_constant)]
pub const INVPI: f64 = 0.31830988618379;

/// `EPSILON` of SphGeneral.cuh: the normalized distance below which a kernel gradient vanishes, the
/// least kernel sum and determinant that count, and the least pressure (Pa) of the inertia number.
pub const EPSILON: f64 = 1e-8;

fn cube(a: f64) -> f64 {
    a * a * a
}

fn quartic(a: f64) -> f64 {
    a * a * a * a
}

fn quintic(a: f64) -> f64 {
    a * a * a * a * a
}

/// `length` of SphCustomMath.cuh: the square root of the dot product, not a hypot.
pub(crate) fn length(v: Vec3) -> f64 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

/// IsFluidParticle of SphMarkerType.cuh for the marker code in `rhoPresMu.w`.
pub(crate) fn is_fluid(code: f64) -> bool {
    code < -0.5
}

/// IsBceMarker of SphMarkerType.cuh.
pub(crate) fn is_bce(code: f64) -> bool {
    code > -0.5
}

/// Kernel types in the order of `KernelType` in ChFsiDefinitionsSPH.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kernel {
    Quadratic,
    CubicSpline,
    QuinticSpline,
    Wendland,
}

impl Kernel {
    pub(crate) fn support(self) -> f64 {
        match self {
            Self::QuinticSpline => 3.0,
            _ => 2.0,
        }
    }

    /// Radius beyond which the kernel and gradient vanish.
    pub fn support_radius(self, h: f64) -> f64 {
        if h.is_finite() && h > 0.0 {
            self.support() * h
        } else {
            f64::NAN
        }
    }

    /// W3h of SphGeneral.cuh, normalized to unit integral over all space, in
    /// 1/m^3. `distance` and `h` are in m.
    pub fn value(self, distance: f64, h: f64) -> f64 {
        if !h.is_finite() || h <= 0.0 || !distance.is_finite() {
            return f64::NAN;
        }
        let invh = 1.0 / h;
        let q = distance.abs() * invh;
        match self {
            Self::Quadratic => {
                if q < 2.0 {
                    let alpha = (15.0 * INVPI * cube(invh)) / 16.0;
                    return alpha * (q * q / 4.0 - q + 1.0);
                }
            }
            Self::CubicSpline => {
                let alpha = INVPI * cube(invh) / 4.0;
                if q < 1.0 {
                    return alpha * (cube(2.0 - q) - 4.0 * cube(1.0 - q));
                }
                if q < 2.0 {
                    return alpha * cube(2.0 - q);
                }
            }
            Self::QuinticSpline => {
                let alpha = INVPI * cube(invh) / 120.0;
                if q < 1.0 {
                    return alpha
                        * (quintic(3.0 - q) - 6.0 * quintic(2.0 - q) + 15.0 * quintic(1.0 - q));
                }
                if q < 2.0 {
                    return alpha * (quintic(3.0 - q) - 6.0 * quintic(2.0 - q));
                }
                if q < 3.0 {
                    return alpha * quintic(3.0 - q);
                }
            }
            Self::Wendland => {
                if q < 2.0 {
                    let alpha = 21.0 * INVPI * cube(invh) / 256.0;
                    return alpha * quartic(2.0 - q) * (2.0 * q + 1.0);
                }
            }
        }
        0.0
    }

    /// GradW3h with respect to particle i for displacement x_i - x_j, in
    /// 1/m^4. Retains Chrono's kernel-specific near-coincidence cutoffs
    /// (1e-8 for the quadratic and cubic kernels, 1e-10 for the others).
    ///
    /// The quintic gradient inside q < 1 keeps the upstream form: a difference
    /// of three fourth powers divided by q. The difference cancels, so values
    /// near the cutoff carry a relative error up to 1e-8. The C++ code has the
    /// same error and this function matches it.
    pub fn gradient(self, displacement: Vec3, h: f64) -> Vec3 {
        if !h.is_finite() || h <= 0.0 || !displacement.is_finite() {
            return Vec3::new(f64::NAN, f64::NAN, f64::NAN);
        }
        let invh = 1.0 / h;
        let q = length(displacement) * invh;
        let zero = Vec3::ZERO;
        match self {
            Self::Quadratic => {
                if q.abs() < EPSILON || q >= 2.0 {
                    return zero;
                }
                let beta = (15.0 * INVPI * quintic(invh)) / 32.0;
                displacement * (beta * (1.0 - 2.0 / q))
            }
            Self::CubicSpline => {
                if q.abs() < EPSILON {
                    return zero;
                }
                let beta = 3.0 * INVPI * quintic(invh) / 4.0;
                if q < 1.0 {
                    return displacement * (beta * (3.0 * q - 4.0));
                }
                if q < 2.0 {
                    return displacement * (beta * (4.0 - q - 4.0 / q));
                }
                zero
            }
            Self::QuinticSpline => {
                if q.abs() < 1e-10 {
                    return zero;
                }
                let beta = -5.0 * INVPI * quintic(invh) / 120.0;
                if q < 1.0 {
                    let sum = quartic(3.0 - q) - 6.0 * quartic(2.0 - q) + 15.0 * quartic(1.0 - q);
                    return displacement * ((beta / q) * sum);
                }
                if q < 2.0 {
                    let sum = quartic(3.0 - q) - 6.0 * quartic(2.0 - q);
                    return displacement * ((beta / q) * sum);
                }
                if q < 3.0 {
                    return displacement * ((beta / q) * quartic(3.0 - q));
                }
                zero
            }
            Self::Wendland => {
                if q.abs() < 1e-10 || q >= 2.0 {
                    return zero;
                }
                let beta = -210.0 * INVPI * quintic(invh) / 256.0;
                displacement * (beta * cube(2.0 - q))
            }
        }
    }
}

/// Weakly compressible equations of state in the order of `EosType`. Only
/// Tait uses the base pressure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Eos {
    Tait,
    Isothermal,
}

impl Eos {
    fn valid(self, rho0: f64, sound_speed: f64, base_pressure: f64) -> bool {
        rho0.is_finite()
            && rho0 > 0.0
            && sound_speed.is_finite()
            && sound_speed > 0.0
            && (self == Self::Isothermal || base_pressure.is_finite())
    }

    /// Eos of SphGeneral.cuh: pressure in Pa from density in kg/m^3 and sound
    /// speed in m/s. As in Chrono, densities below rho0 are allowed to yield
    /// tension.
    pub fn pressure(self, rho: f64, rho0: f64, sound_speed: f64, base_pressure: f64) -> f64 {
        if !rho.is_finite() || !self.valid(rho0, sound_speed, base_pressure) {
            return f64::NAN;
        }
        match self {
            Self::Tait => {
                let b = rho0 * sound_speed * sound_speed / 7.0;
                b * ((rho / rho0).powf(7.0) - 1.0) + base_pressure
            }
            Self::Isothermal => sound_speed * sound_speed * (rho - rho0),
        }
    }

    /// InvEos of SphGeneral.cuh. Tait inverts with the signed seventh root, so
    /// a pressure below the base pressure minus B gives a negative density.
    pub fn density(self, pressure: f64, rho0: f64, sound_speed: f64, base_pressure: f64) -> f64 {
        if !pressure.is_finite() || !self.valid(rho0, sound_speed, base_pressure) {
            return f64::NAN;
        }
        match self {
            Self::Tait => {
                let b = rho0 * sound_speed * sound_speed / 7.0;
                let power = (pressure - base_pressure) / b + 1.0;
                if power > 0.0 {
                    rho0 * power.powf(1.0 / 7.0)
                } else {
                    -rho0 * power.abs().powf(1.0 / 7.0)
                }
            }
            Self::Isothermal => pressure / (sound_speed * sound_speed) + rho0,
        }
    }
}

/// FerrariCi of SphGeneral.cuh: speed of sound in m/s from the density, the
/// reference density and the largest expected speed `v_max` (exponent 7,
/// stiffness 100 v_max^2). Invalid inputs yield NaN.
pub fn ferrari_ci(rho: f64, rho0: f64, v_max: f64) -> f64 {
    if !rho.is_finite() || !rho0.is_finite() || rho0 <= 0.0 || !v_max.is_finite() {
        return f64::NAN;
    }
    let b = 100.0 * rho0 * v_max * v_max / 7.0;
    (7.0 * b / rho0).sqrt() * (rho / rho0).powf(0.5 * 6.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    const KERNELS: [Kernel; 4] = [
        Kernel::Quadratic,
        Kernel::CubicSpline,
        Kernel::QuinticSpline,
        Kernel::Wendland,
    ];

    #[test]
    fn center_and_support() {
        for (kernel, center) in
            KERNELS
                .into_iter()
                .zip([15.0 / 16.0, 1.0, 66.0 / 120.0, 21.0 / 16.0])
        {
            assert!((kernel.value(0.0, 0.5) - center * INVPI * 8.0).abs() < 1e-14);
            assert_eq!(kernel.gradient(Vec3::ZERO, 0.5), Vec3::ZERO);
            let radius = kernel.support_radius(0.5);
            assert_eq!(kernel.value(radius, 0.5), 0.0);
            assert_eq!(kernel.gradient(Vec3::X * radius, 0.5), Vec3::ZERO);
            assert!(kernel.value(0.0, 0.0).is_nan());
        }
    }

    #[test]
    fn normalized_in_three_dimensions() {
        let h = 0.37;
        for kernel in KERNELS {
            let dr = kernel.support_radius(h) / 4096.0;
            let integral: f64 = (0..4096)
                .map(|i| {
                    let r = (i as f64 + 0.5) * dr;
                    4.0 * std::f64::consts::PI * r * r * kernel.value(r, h) * dr
                })
                .sum();
            assert!((integral - 1.0).abs() < 1e-11, "{kernel:?}: {integral}");
        }
    }

    #[test]
    fn gradients_match_finite_differences() {
        let h = 0.7;
        let dx = 1e-6;
        for kernel in KERNELS {
            for q in [0.3, 1.0, 1.4, 2.4] {
                let r = Vec3::new(0.6, 0.8, 0.0) * (h * q);
                let grad = kernel.gradient(r, h);
                assert_eq!(grad, -kernel.gradient(-r, h));
                let numeric = (kernel.value((r + Vec3::X * dx).norm(), h)
                    - kernel.value((r - Vec3::X * dx).norm(), h))
                    / (2.0 * dx);
                assert!((grad.x - numeric).abs() < 1e-8, "{kernel:?}: {q}");
            }
        }
    }

    #[test]
    fn pressure_reference_and_inverse() {
        assert_eq!(Eos::Tait.pressure(1000., 1000., 20., 250.), 250.);
        assert_eq!(Eos::Isothermal.pressure(990., 1000., 20., 250.), -4000.);
        for eos in [Eos::Tait, Eos::Isothermal] {
            for rho in [-1000., 970., 1000., 1020.] {
                let pressure = eos.pressure(rho, 1000., 20., 250.);
                assert!((eos.density(pressure, 1000., 20., 250.) - rho).abs() < 1e-10);
            }
            assert!(eos.density(100., 1000., 0., 0.).is_nan());
        }
    }

    #[test]
    fn ferrari_speed_grows_with_density_and_rejects_bad_input() {
        // B = 100 rho0 v^2 / 7, so c(rho0) = sqrt(7 B / rho0) = 10 v.
        assert!((ferrari_ci(1000., 1000., 2.) - 20.).abs() < 1e-12);
        assert!(ferrari_ci(1100., 1000., 2.) > ferrari_ci(1000., 1000., 2.));
        assert!(ferrari_ci(1000., 0., 2.).is_nan());
        assert!(ferrari_ci(f64::NAN, 1000., 2.).is_nan());
    }
}
