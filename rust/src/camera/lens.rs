//! Camera-space optics following Chrono's depth_cam_raygen.cu.
use crate::math::Vec3;
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lens {
    /// Perspective projection.
    Pinhole,
    /// Symmetric field-of-view distortion.
    Fov,
    /// Forward radial distortion coefficients [k1, k2, k3].
    Radial([f64; 3]),
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Projection {
    tangent: f64,
    mapping: Mapping,
}

#[derive(Clone, Copy, Debug)]
enum Mapping {
    Pinhole,
    Fov(f64),
    Radial([f64; 9]),
}

impl Projection {
    pub(crate) fn new(fov: f64, lens: Lens) -> Option<Self> {
        let tangent = (0.5 * fov).tan();
        if !(fov > 0. && fov < PI && tangent > 0.) {
            return None;
        }
        let mapping = match lens {
            Lens::Pinhole => Mapping::Pinhole,
            Lens::Fov => Mapping::Fov(fov),
            Lens::Radial(k) => {
                let inverse = inverse_radial(k);
                if !inverse.iter().all(|v| v.is_finite()) {
                    return None;
                }
                Mapping::Radial(inverse)
            }
        };
        Some(Self { tangent, mapping })
    }

    /// Aspect-corrected screen coordinates, positive right and up. The
    /// camera looks down +X, with +Y to its left and +Z above it.
    /// Kind of the lens, tangent of half the field of view, the field of view and
    /// the inverse coefficients, for the shader.
    pub(crate) fn parameters(&self) -> (u32, f64, f64, [f64; 9]) {
        match self.mapping {
            Mapping::Pinhole => (0, self.tangent, 0., [0.; 9]),
            Mapping::Fov(fov) => (1, self.tangent, fov, [0.; 9]),
            Mapping::Radial(inverse) => (2, self.tangent, 0., inverse),
        }
    }

    pub(crate) fn direction(&self, x: f64, y: f64) -> Option<Vec3> {
        let u = x * self.tangent;
        let v = y * self.tangent;
        let ratio = match &self.mapping {
            Mapping::Pinhole => 1.,
            Mapping::Fov(fov) => {
                let angle = crate::math::hypot(u, v) * fov;
                if angle >= FRAC_PI_2 {
                    return None;
                }
                if angle == 0. {
                    1.
                } else {
                    (angle.tan() / angle) * (fov / (2. * self.tangent))
                }
            }
            Mapping::Radial(coefficients) => {
                let r2 = u * u + v * v;
                let poly = coefficients.iter().rev().fold(0., |p, a| p * r2 + a);
                1. + r2 * poly
            }
        };
        let ray = Vec3::new(1., -u * ratio, v * ratio);
        (ratio > 0. && ray.is_finite()).then(|| ray.normalized())
    }
}

// Compute the nine CalcInvRadialModel coefficients once per projection.
// For P(z) = 1 + k1 z + k2 z² + k3 z³, Lagrange inversion gives the
// coefficient of r^(2n) in the inverse ratio as [z^n] P(z)^(-m) / m,
// m = 2n + 1. Expand B = P^(-m) using P B' = -m P' B.
fn inverse_radial(k: [f64; 3]) -> [f64; 9] {
    std::array::from_fn(|index| {
        let n = index + 1;
        let mut b = [0.; 10];
        b[0] = 1.;
        for i in 1..=n {
            let mut sum = 0.;
            for j in 1..=i.min(3) {
                sum += (i + 2 * n * j) as f64 * k[j - 1] * b[i - j];
            }
            b[i] = -sum / i as f64;
        }
        b[n] / (2 * n + 1) as f64
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pinhole_axes_and_optical_center() {
        for lens in [Lens::Pinhole, Lens::Fov, Lens::Radial([0.1, -0.02, 0.])] {
            let p = Projection::new(FRAC_PI_2, lens).unwrap();
            assert_eq!(p.direction(0., 0.), Some(Vec3::X));
            assert!(p.direction(f64::NAN, 0.).is_none());
        }
        let p = Projection::new(FRAC_PI_2, Lens::Pinhole).unwrap();
        let expected = Vec3::new(1., -1., 0.5).normalized();
        assert!((p.direction(1., 0.5).unwrap() - expected).norm() < 1e-14);
    }

    #[test]
    fn fov_is_symmetric_and_rejects_folded_rays() {
        let p = Projection::new(FRAC_PI_2, Lens::Fov).unwrap();
        for sign in [-1., 1.] {
            let dir = p.direction(0.5 * sign, 0.).unwrap();
            assert!((dir.y / dir.x + 0.5 * sign).abs() < 1e-14);
            assert!(p.direction(sign, 0.5).is_none());
        }
    }

    #[test]
    fn inverse_matches_chrono_coefficients_and_undoes_mild_distortion() {
        assert_eq!(
            inverse_radial([1., -2., 3.]),
            [-1., 5., -31., 215., -1619., 12831., -105468., 890967., -7687975.,]
        );
        let p = Projection::new(FRAC_PI_2, Lens::Radial([0.1, -0.02, 0.003])).unwrap();
        let r = 0.2_f64;
        let rd = r * (1. + 0.1 * r.powi(2) - 0.02 * r.powi(4) + 0.003 * r.powi(6));
        let dir = p.direction(0., rd).unwrap();
        assert!((dir.z / dir.x - r).abs() < 1e-14);
    }

    #[test]
    fn invalid_optics_are_rejected() {
        for fov in [0., -1., PI, f64::NAN, f64::INFINITY] {
            assert!(Projection::new(fov, Lens::Pinhole).is_none());
        }
        for k in [f64::NAN, f64::MAX] {
            assert!(Projection::new(1., Lens::Radial([0., k, 0.])).is_none());
        }
    }
}
