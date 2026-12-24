//! Camera-space optics following Chrono's depth_cam_raygen.cu.
use crate::math::{hypot, Vec3};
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
    fov: f64,
    lens: Lens,
}

#[derive(Clone, Copy, Debug)]
enum Mapping {
    Pinhole,
    Fov(f64),
    Radial([f64; 9]),
}

impl Lens {
    /// `GetCameraIntrinsicMatrix` of `ChCameraSensor` and `ChPhysCameraSensor`:
    /// the 3×3 matrix K, by rows, that maps a point (x right, y down, z along
    /// the view) to pixels from the corner of the image, in f32 as the C++.
    /// The focal length in pixels is the slope of the lens at the image centre:
    /// `(width / 2) / tan(fov / 2)` for the pinhole and the radial lens, whose
    /// distortion has the slope 1 there, and `width / fov` for the FOV lens.
    /// `fov` is the horizontal field of view in radians.
    ///
    /// The compiled function (ChCameraSensor.cpp:80, ChPhysCameraSensor.cpp:191)
    /// multiplies by the tangent, `(width / 2) * tan(fov / 2)`, for every lens,
    /// which equals the pinhole value only at 90 degrees; `compiled_quirks`
    /// gives that result. `None` for a field of view outside (0, π), a radial
    /// lens without an inverse, or a side outside 1..=2^24 pixels.
    pub fn intrinsic_matrix(
        self,
        width: u32,
        height: u32,
        fov: f32,
        compiled_quirks: bool,
    ) -> Option<[[f32; 3]; 3]> {
        let sides = 1..=1 << 24;
        if !sides.contains(&width) || !sides.contains(&height) {
            return None;
        }
        Projection::new(f64::from(fov), self)?;
        let (w, h) = (width as f32, height as f32);
        // tanf of the C++: the f64 tangent rounded once to f32.
        let tangent = f64::from(fov / 2.).tan() as f32;
        let focal = match self {
            _ if compiled_quirks => (w / 2.) * tangent,
            Lens::Fov => w / fov,
            Lens::Pinhole | Lens::Radial(_) => (w / 2.) / tangent,
        };
        Some([[focal, 0., w / 2.], [0., focal, h / 2.], [0., 0., 1.]])
    }
}

/// The horizontal field of view in radians that `ChPhysCameraSensor` derives
/// from the width of its image sensor and its focal length, both in metres:
/// `2 atan(sensor_width / (2 focal_length))` in f32 (ChPhysCameraSensor.cpp:118, 262 and 304).
/// `None` unless both are positive and finite.
pub fn sensor_fov(sensor_width: f32, focal_length: f32) -> Option<f32> {
    let valid = |v: f32| v > 0. && v.is_finite();
    if !valid(sensor_width) || !valid(focal_length) {
        return None;
    }
    // atanf of the C++: the f64 arc tangent rounded once to f32.
    let fov = 2. * f64::from(0.5 * sensor_width / focal_length).atan() as f32;
    (fov > 0.).then_some(fov)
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
        Some(Self {
            tangent,
            mapping,
            fov,
            lens,
        })
    }

    /// The horizontal field of view in radians and the lens of the constructor.
    pub(crate) fn optics(&self) -> (f64, Lens) {
        (self.fov, self.lens)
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
                let angle = hypot(u, v) * fov;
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

/// `CalcInvRadialModel`: the nine coefficients of the inverse ratio of
/// P(z) = 1 + k1 z + k2 z² + k3 z³. The coefficient of r^(2n) is
/// `[z^n] P(z)^(-m) / m` with m = 2n + 1 (Lagrange inversion). The terms are
/// in the order of ChCameraSensor.cpp:104-128, so that the f32 values equal
/// the compiled ones.
pub(crate) fn inverse_radial([k1, k2, k3]: [f64; 3]) -> [f64; 9] {
    let k21 = k1 * k1;
    let k31 = k21 * k1;
    let k41 = k21 * k21;
    let k51 = k31 * k21;
    let k61 = k31 * k31;
    let k71 = k41 * k31;
    let k81 = k41 * k41;
    let k91 = k51 * k41;
    let k22 = k2 * k2;
    let k32 = k2 * k22;
    let k42 = k22 * k22;
    let k23 = k3 * k3;
    let k33 = k23 * k3;
    [
        -k1,
        3. * k21 - k2,
        -12. * k31 + 8. * k1 * k2 - k3,
        55. * k41 - 55. * k21 * k2 + 5. * k22 + 10. * k1 * k3,
        -273. * k51 + 364. * k31 * k2 - 78. * k1 * k22 - 78. * k21 * k3 + 12. * k2 * k3,
        1428. * k61 - 2380. * k41 * k2 + 840. * k21 * k22 - 35. * k32 + 560. * k31 * k3
            - 210. * k1 * k2 * k3
            + 7. * k23,
        -7752. * k71 + 15504. * k51 * k2 - 7752. * k31 * k22 + 816. * k1 * k32 - 3876. * k41 * k3
            + 2448. * k21 * k2 * k3
            - 136. * k22 * k3
            - 136. * k1 * k23,
        43263. * k81 - 100947. * k61 * k2 + 65835. * k41 * k22 - 11970. * k21 * k32
            + 285. * k42
            + 26334. * k51 * k3
            - 23940. * k31 * k2 * k3
            + 3420. * k1 * k22 * k3
            + 1710. * k21 * k23
            - 171. * k2 * k23,
        -246675. * k91 + 657800. * k71 * k2 - 531300. * k51 * k22 + 141680. * k31 * k32
            - 8855. * k1 * k42
            - 177100. * k61 * k3
            + 212520. * k41 * k2 * k3
            - 53130. * k21 * k22 * k3
            + 1540. * k32 * k3
            - 17710. * k31 * k23
            + 4620. * k1 * k2 * k23
            - 70. * k33,
    ]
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
