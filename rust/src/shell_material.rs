//! Linear elastic Kirchhoff–Love shell sections from ChMaterialShellKirchhoff.
//! The component order is 11, 22, 12, with engineering shear and twist.
//! Layer coordinates share a reference surface so membrane forces and
//! bending moments can couple in an asymmetric laminate.

use crate::math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidMaterial,
    InvalidLayer,
    InvalidDamping,
    NonFinite,
}

/// In-plane stiffness in the principal material axes.
#[derive(Clone, Copy, Debug)]
pub struct Material {
    q11: f64,
    q22: f64,
    q12: f64,
    q66: f64,
}

/// Integrated section stiffness, including membrane, coupling and bending blocks.
/// A custom constitutive matrix can be supplied directly, as in
/// ChElasticityKirchhoffGeneric.
#[derive(Clone, Copy, Debug)]
pub struct Layer {
    pub stiffness: [[f64; 6]; 6],
}

impl Material {
    /// Young's modulus in Pa and Poisson ratio of a stable isotropic solid.
    pub fn isotropic(young: f64, poisson: f64) -> Result<Self, Error> {
        if poisson <= -1. || poisson >= 0.5 {
            return Err(Error::InvalidMaterial);
        }
        Self::orthotropic(young, young, poisson, young / (2. * (1. + poisson)))
    }

    /// Moduli in Pa. The reciprocal Poisson ratio is nu_xy * ey / ex.
    pub fn orthotropic(ex: f64, ey: f64, nu_xy: f64, g_xy: f64) -> Result<Self, Error> {
        if [ex, ey, g_xy].iter().any(|&v| !v.is_finite() || v <= 0.) || !nu_xy.is_finite() {
            return Err(Error::InvalidMaterial);
        }
        let nu_yx = nu_xy * (ey / ex);
        let denom = 1. - nu_xy * nu_yx;
        let q11 = ex / denom;
        let q22 = ey / denom;
        let q12 = nu_xy * q22;
        if denom <= 0. || !q11.is_finite() || !q22.is_finite() || !q12.is_finite() {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self {
            q11,
            q22,
            q12,
            q66: g_xy,
        })
    }

    /// Integrate between signed thickness coordinates in metres. The angle
    /// from the shell x axis to the material x axis is in radians.
    pub fn layer(self, z_inf: f64, z_sup: f64, angle: f64) -> Result<Layer, Error> {
        if !angle.is_finite() || !z_inf.is_finite() || !z_sup.is_finite() || z_sup <= z_inf {
            return Err(Error::InvalidLayer);
        }
        let (s, c) = angle.sin_cos();
        let (cc, ss, sc) = (c * c, s * s, s * c);
        // Rows of the material-to-shell stress transformation.
        let t = [
            Vec3::new(cc, ss, -2. * sc),
            Vec3::new(ss, cc, 2. * sc),
            Vec3::new(sc, -sc, cc - ss),
        ];
        // Moments of 1, z and z². Using the centroid avoids cancellation
        // when thin plies lie far from the reference surface.
        let h = z_sup - z_inf;
        let mid = z_inf + h / 2.;
        let moments = [h, h * mid, h * (mid * mid + h * h / 12.)];
        let mut stiffness = [[0.; 6]; 6];
        for (i, a) in t.iter().enumerate() {
            let qa = Vec3::new(
                self.q11 * a.x + self.q12 * a.y,
                self.q12 * a.x + self.q22 * a.y,
                self.q66 * a.z,
            );
            for (j, &b) in t.iter().enumerate().take(i + 1) {
                let q = qa.dot(b);
                for r in 0..2 {
                    for c in 0..2 {
                        let value = q * moments[r + c];
                        stiffness[3 * r + i][3 * c + j] = value;
                        stiffness[3 * r + j][3 * c + i] = value;
                    }
                }
            }
        }
        if stiffness.iter().flatten().any(|v| !v.is_finite()) {
            return Err(Error::NonFinite);
        }
        Ok(Layer { stiffness })
    }
}

impl Layer {
    /// Sum layers already integrated about a common reference surface.
    pub fn laminate(layers: &[Self]) -> Result<Self, Error> {
        if layers.is_empty() {
            return Err(Error::InvalidLayer);
        }
        let mut stiffness = [[0.; 6]; 6];
        for layer in layers {
            for (out, value) in stiffness
                .iter_mut()
                .flatten()
                .zip(layer.stiffness.iter().flatten())
            {
                *out += value;
                if !out.is_finite() {
                    return Err(Error::NonFinite);
                }
            }
        }
        Ok(Self { stiffness })
    }

    /// Force (N/m) and moment (N m/m) resultants per unit length.
    pub fn stress(&self, strain: Vec3, curvature: Vec3) -> (Vec3, Vec3) {
        let x = [
            strain.x,
            strain.y,
            strain.z,
            curvature.x,
            curvature.y,
            curvature.z,
        ];
        let y = self
            .stiffness
            .map(|row| row.iter().zip(x).map(|(k, e)| k * e).sum::<f64>());
        (Vec3::new(y[0], y[1], y[2]), Vec3::new(y[3], y[4], y[5]))
    }

    /// Stiffness-proportional Rayleigh damping. Beta is in seconds.
    pub fn damping(
        &self,
        strain_rate: Vec3,
        curvature_rate: Vec3,
        beta: f64,
    ) -> Result<(Vec3, Vec3), Error> {
        if beta < 0. || !beta.is_finite() {
            return Err(Error::InvalidDamping);
        }
        let (n, m) = self.stress(strain_rate * beta, curvature_rate * beta);
        if !n.is_finite() || !m.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok((n, m))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
    }

    #[test]
    fn centered_isotropic_shell() {
        // E/(1-nu²) = 16, G = 6. Thickness 2, bending factor h³/12.
        let layer = Material::isotropic(15., 0.25)
            .unwrap()
            .layer(-1., 1., 0.)
            .unwrap();
        let (n, m) = layer.stress(Vec3::new(1., 2., 3.), Vec3::new(3., 0., 2.));
        near(n, Vec3::new(48., 72., 36.));
        near(m, Vec3::new(32., 8., 8.));
        let (dn, dm) = layer.damping(Vec3::X, Vec3::Z, 0.5).unwrap();
        near(dn, Vec3::new(16., 4., 0.));
        near(dm, 2. * Vec3::Z);
    }

    #[test]
    fn offset_layer_coupling_and_laminate() {
        let material = Material::isotropic(12., 0.).unwrap();
        let top = material.layer(0., 1., 0.).unwrap();
        let bottom = material.layer(-1., 0., 0.).unwrap();
        let (n, m) = top.stress(Vec3::X, Vec3::Y);
        near(n, Vec3::new(12., 6., 0.));
        near(m, Vec3::new(6., 4., 0.));
        let pair = Layer::laminate(&[top, bottom]).unwrap();
        let centered = material.layer(-1., 1., 0.).unwrap();
        assert_eq!(pair.stiffness, centered.stiffness);
    }

    #[test]
    fn rotated_orthotropic_ply() {
        let material = Material::orthotropic(12., 4., 0., 2.).unwrap();
        let transverse = material.layer(-0.5, 0.5, FRAC_PI_2).unwrap();
        near(transverse.stress(Vec3::X, Vec3::ZERO).0, 4. * Vec3::X);
        let diagonal = material.layer(-0.5, 0.5, FRAC_PI_4).unwrap();
        near(
            diagonal.stress(Vec3::X, Vec3::ZERO).0,
            Vec3::new(6., 2., 2.),
        );
        near(
            diagonal.stress(Vec3::Z, Vec3::ZERO).0,
            Vec3::new(2., 2., 4.),
        );
    }

    #[test]
    fn isotropic_limit_is_angle_independent() {
        let ply = Material::orthotropic(15., 15., 0.25, 6.).unwrap();
        let a = ply.layer(-0.1, 0.3, 0.).unwrap();
        let b = ply.layer(-0.1, 0.3, 0.741).unwrap();
        for (x, y) in a
            .stiffness
            .iter()
            .flatten()
            .zip(b.stiffness.iter().flatten())
        {
            assert!((x - y).abs() < 1e-12);
        }
        assert!(Material::orthotropic(1., 4., 0.5, 1.).is_err());
        assert!(Material::isotropic(1., -1.).is_err());
        assert!(ply.layer(0.2, 0.2, 0.).is_err());
    }
}
