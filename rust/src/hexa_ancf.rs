//! Elasticity matrix of the ANCF hexahedra, following Chrono's
//! `ChMaterialHexaANCF`. Moduli are in pascals, density in kg/m³. The 6 x 6
//! matrix maps the strain vector (xx, yy, zz, yz, xz, xy) to stress, with the
//! shear terms placed as in the original ANCF reference paper, so the shear
//! moduli enter in the order G_yz, G_xz, G_xy on the diagonal.

/// Reasons a material is refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A density, modulus or Poisson ratio is not finite, or a modulus is not positive.
    InvalidMaterial,
    /// The Poisson ratios make the compliance singular or the matrix not finite.
    Unstable,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidMaterial => "invalid density, modulus or Poisson ratio",
            Self::Unstable => "Poisson ratios give a singular elasticity matrix",
        })
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MaterialHexaAncf {
    density: f64,
    d: [[f64; 6]; 6],
}

impl MaterialHexaAncf {
    /// Isotropic material, `G = E / (2 (1 + nu))`.
    pub fn isotropic(density: f64, young: f64, poisson: f64) -> Result<Self, Error> {
        let shear = 0.5 * young / (1. + poisson);
        Self::orthotropic(density, [young; 3], [poisson; 3], [shear; 3])
    }

    /// Orthotropic material with moduli `(E_x, E_y, E_z)`, Poisson ratios
    /// `(nu_xy, nu_xz, nu_yz)` and shear moduli `(G_xy, G_xz, G_yz)`. The
    /// determinant factor `k` must be positive.
    pub fn orthotropic(
        density: f64,
        young: [f64; 3],
        poisson: [f64; 3],
        shear: [f64; 3],
    ) -> Result<Self, Error> {
        let positive = young.iter().chain(&shear).all(|v| v.is_finite() && *v > 0.);
        if !density.is_finite()
            || density < 0.
            || !positive
            || !poisson.iter().all(|v| v.is_finite())
        {
            return Err(Error::InvalidMaterial);
        }
        let (e, g) = (young, shear);
        let [nu_12, nu_13, nu_23] = poisson;
        let nu_21 = nu_12 * e[1] / e[0];
        let nu_31 = nu_13 * e[2] / e[0];
        let nu_32 = nu_23 * e[2] / e[1];
        let k = 1.0
            - nu_23 * nu_32
            - nu_12 * nu_21
            - nu_13 * nu_31
            - nu_12 * nu_23 * nu_31
            - nu_21 * nu_32 * nu_13;
        if !k.is_finite() || k <= 0. {
            return Err(Error::Unstable);
        }
        let mut d = [[0.; 6]; 6];
        d[0][0] = e[0] * (1. - nu_23 * nu_32) / k;
        d[1][0] = e[1] * (nu_13 * nu_32 + nu_12) / k;
        d[2][0] = e[2] * (nu_12 * nu_23 + nu_13) / k;
        d[0][1] = e[0] * (nu_23 * nu_31 + nu_21) / k;
        d[1][1] = e[1] * (1. - nu_13 * nu_31) / k;
        d[2][1] = e[2] * (nu_13 * nu_21 + nu_23) / k;
        d[0][2] = e[0] * (nu_21 * nu_32 + nu_31) / k;
        d[1][2] = e[1] * (nu_12 * nu_31 + nu_32) / k;
        d[2][2] = e[2] * (1. - nu_12 * nu_21) / k;
        d[3][3] = g[2];
        d[4][4] = g[1];
        d[5][5] = g[0];
        if !d.iter().flatten().all(|v| v.is_finite()) {
            return Err(Error::Unstable);
        }
        Ok(Self { density, d })
    }

    /// Mass density in kg/m³.
    pub fn density(&self) -> f64 {
        self.density
    }

    /// The matrix `D` of `Get_D`, in pascals.
    pub fn stiffness(&self) -> &[[f64; 6]; 6] {
        &self.d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isotropic_matrix_has_the_lame_form() {
        let m = MaterialHexaAncf::isotropic(7800., 1.0e5, 0.3).unwrap();
        let d = m.stiffness();
        let lambda = 1.0e5 * 0.3 / (1.3 * 0.4);
        let mu = 0.5e5 / 1.3;
        for (i, row) in d.iter().enumerate().take(3) {
            for (j, &value) in row.iter().enumerate().take(3) {
                let expected = if i == j { lambda + 2. * mu } else { lambda };
                assert!((value - expected).abs() < 1e-8, "{i},{j}");
            }
            assert!((d[3 + i][3 + i] - mu).abs() < 1e-8);
        }
        assert_eq!(m.density(), 7800.);
    }

    #[test]
    fn orthotropic_matrix_is_symmetric_when_ratios_are_reciprocal() {
        let m =
            MaterialHexaAncf::orthotropic(1., [2e5, 1e5, 5e4], [0.2, 0.25, 0.3], [3e4, 2e4, 1e4])
                .unwrap();
        let d = m.stiffness();
        for (i, row) in d.iter().enumerate().take(3) {
            for (j, &value) in row.iter().enumerate().take(3) {
                assert!((value - d[j][i]).abs() < 1e-8 * row[i]);
            }
        }
        assert_eq!([d[3][3], d[4][4], d[5][5]], [1e4, 2e4, 3e4]);
    }

    #[test]
    fn invalid_materials_are_rejected() {
        assert_eq!(
            MaterialHexaAncf::isotropic(1., 0., 0.3).unwrap_err(),
            Error::InvalidMaterial
        );
        assert_eq!(
            MaterialHexaAncf::isotropic(-1., 1., 0.3).unwrap_err(),
            Error::InvalidMaterial
        );
        assert_eq!(
            MaterialHexaAncf::isotropic(1., 1., f64::NAN).unwrap_err(),
            Error::InvalidMaterial
        );
        // nu = 0.5 is accepted by the formula only through a zero determinant: nu = 1 is singular.
        assert_eq!(
            MaterialHexaAncf::isotropic(1., 1., 1.).unwrap_err(),
            Error::Unstable
        );
        assert_eq!(
            MaterialHexaAncf::orthotropic(1., [1.; 3], [0.3; 3], [1., 0., 1.]).unwrap_err(),
            Error::InvalidMaterial
        );
    }
}
