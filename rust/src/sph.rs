//! Three-dimensional SPH kernels and equations of state from
//! `src/chrono_fsi/sph/physics/SphGeneral.cuh`.
//!
//! All kernels take the smoothing length h. Invalid smoothing lengths,
//! reference densities or sound speeds yield NaN.

use crate::math::Vec3;
use std::f64::consts::FRAC_1_PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kernel {
    Quadratic,
    CubicSpline,
    QuinticSpline,
    Wendland,
}

impl Kernel {
    fn support(self) -> f64 {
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

    /// W3h, normalized to unit integral over all space.
    pub fn value(self, distance: f64, h: f64) -> f64 {
        if !h.is_finite() || h <= 0.0 || !distance.is_finite() {
            return f64::NAN;
        }
        let q = distance.abs() / h;
        if q >= self.support() {
            return 0.0;
        }
        let shape = match self {
            Self::Quadratic => 15.0 / 64.0 * (2.0 - q).powi(2),
            Self::CubicSpline => ((2.0 - q).powi(3) - 4.0 * (1.0 - q).max(0.0).powi(3)) / 4.0,
            Self::QuinticSpline => {
                ((3.0 - q).powi(5) - 6.0 * (2.0 - q).max(0.0).powi(5)
                    + 15.0 * (1.0 - q).max(0.0).powi(5))
                    / 120.0
            }
            Self::Wendland => 21.0 / 256.0 * (2.0 - q).powi(4) * (2.0 * q + 1.0),
        };
        FRAC_1_PI * shape / h.powi(3)
    }

    /// GradW3h with respect to particle i for displacement x_i - x_j.
    /// Retains Chrono's kernel-specific near-coincidence cutoffs.
    pub fn gradient(self, displacement: Vec3, h: f64) -> Vec3 {
        if !h.is_finite() || h <= 0.0 || !displacement.is_finite() {
            return Vec3::new(f64::NAN, f64::NAN, f64::NAN);
        }
        let q = displacement.norm() / h;
        let epsilon = match self {
            Self::Quadratic | Self::CubicSpline => 1e-8,
            Self::QuinticSpline | Self::Wendland => 1e-10,
        };
        if q < epsilon || q >= self.support() {
            return Vec3::ZERO;
        }

        // Shape derivative divided by q. Expand the innermost spline
        // segments to avoid subtracting nearly equal powers near zero.
        let scale = match self {
            Self::Quadratic => 15.0 / 32.0 * (1.0 - 2.0 / q),
            Self::CubicSpline if q < 1.0 => 0.75 * (3.0 * q - 4.0),
            Self::CubicSpline => -0.75 * (2.0 - q).powi(2) / q,
            Self::QuinticSpline if q < 1.0 => -(24.0 - 24.0 * q.powi(2) + 10.0 * q.powi(3)) / 24.0,
            Self::QuinticSpline => {
                -((3.0 - q).powi(4) - 6.0 * (2.0 - q).max(0.0).powi(4)) / (24.0 * q)
            }
            Self::Wendland => -210.0 / 256.0 * (2.0 - q).powi(3),
        };
        displacement * (FRAC_1_PI * scale / h.powi(5))
    }
}

/// Weakly compressible equations of state. Only Tait uses base pressure.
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

    /// Pressure in Pa from density in kg/m³ and sound speed in m/s.
    /// As in Chrono, densities below rho0 are allowed to yield tension.
    pub fn pressure(self, rho: f64, rho0: f64, sound_speed: f64, base_pressure: f64) -> f64 {
        if !rho.is_finite() || !self.valid(rho0, sound_speed, base_pressure) {
            return f64::NAN;
        }
        let c2 = sound_speed * sound_speed;
        match self {
            Self::Tait => rho0 * c2 / 7.0 * ((rho / rho0).powi(7) - 1.0) + base_pressure,
            Self::Isothermal => c2 * (rho - rho0),
        }
    }

    /// Invert pressure using the real, signed seventh root for Tait.
    pub fn density(self, pressure: f64, rho0: f64, sound_speed: f64, base_pressure: f64) -> f64 {
        if !pressure.is_finite() || !self.valid(rho0, sound_speed, base_pressure) {
            return f64::NAN;
        }
        let c2 = sound_speed * sound_speed;
        match self {
            Self::Tait => {
                let power = (pressure - base_pressure) / (rho0 * c2 / 7.0) + 1.0;
                rho0 * power.abs().powf(1.0 / 7.0).copysign(power)
            }
            Self::Isothermal => pressure / c2 + rho0,
        }
    }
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
            assert!((kernel.value(0.0, 0.5) - center * FRAC_1_PI * 8.0).abs() < 1e-14);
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
}
