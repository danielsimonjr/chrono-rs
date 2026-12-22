//! Layer constitutive laws of the Reissner shell, following Chrono's
//! `ChMaterialShellReissner`, `ChElasticityReissner*` and
//! `ChDampingReissnerRayleigh`. A layer strain is the 12-vector
//! `{eps_u, eps_v, kur_u, kur_v}` of axial and shear strains and of curvatures
//! along the two surface directions; the stress is `{n_u, n_v, m_u, m_v}`, cut
//! forces in N/m and cut torques in N. Moduli are in pascals, thicknesses and
//! layer coordinates `z` in metres, angles in radians, density in kg/m^3.
//!
//! The isotropic law has two branches in Chrono and they disagree. A layer
//! whose bounds satisfy `z_inf == -z_sup` (a test on floating-point values,
//! reproduced here) takes the simplified branch: transverse shear and drilling
//! stiffness are `alpha G h` and `beta F`, and the Poisson coupling of the
//! curvatures is `-nu D`. Any other layer takes the general branch: those
//! stiffnesses are `2 alpha G h` and `2 beta h3 G`, and the coupling is `+nu`.
//! The orthotropic law matches the general branch. The general isotropic branch
//! also computes the drilling torques `m_u.z` and `m_v.z` from the shear strains
//! `eps_u.z` and `eps_v.z` where its tangent matrix uses the curvatures, so its
//! stress is not the tangent times the strain. All of this is ported as compiled.
use super::{linalg::product, Error};

pub type Matrix12 = [[f64; 12]; 12];
pub type Strain12 = [f64; 12];

/// The elasticity of a layer.
#[derive(Clone, Debug, PartialEq)]
pub enum Elasticity {
    /// `ChElasticityReissnerIsothropic`.
    Isotropic {
        young: f64,
        poisson: f64,
        shear_factor: f64,
        torque_factor: f64,
    },
    /// `ChElasticityReissnerOrthotropic`; `nu_xy` follows `nu_yx E_x = nu_xy E_y`.
    Orthotropic {
        e_x: f64,
        e_y: f64,
        nu_xy: f64,
        g_xy: f64,
        g_xz: f64,
        g_yz: f64,
        shear_factor: f64,
        torque_factor: f64,
    },
    /// `ChElasticityReissnerGeneric`: a constant 12 x 12 matrix.
    Generic(Box<Matrix12>),
}

fn positive(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite() && *v > 0.)
}

fn factors(shear: f64, torque: f64) -> bool {
    shear.is_finite() && torque.is_finite() && shear >= 0. && torque >= 0.
}

impl Elasticity {
    /// Isotropic layer. `shear_factor` and `torque_factor` are `alpha` (default 1) and `beta` (default 0.1) of Chrono.
    pub fn isotropic(
        young: f64,
        poisson: f64,
        shear_factor: f64,
        torque_factor: f64,
    ) -> Result<Self, Error> {
        if !positive(&[young])
            || !poisson.is_finite()
            || poisson <= -1.
            || poisson >= 1.
            || !factors(shear_factor, torque_factor)
        {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self::Isotropic {
            young,
            poisson,
            shear_factor,
            torque_factor,
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn orthotropic(
        e_x: f64,
        e_y: f64,
        nu_xy: f64,
        g_xy: f64,
        g_xz: f64,
        g_yz: f64,
        shear_factor: f64,
        torque_factor: f64,
    ) -> Result<Self, Error> {
        let nu_yx = nu_xy * (e_y / e_x);
        if !positive(&[e_x, e_y, g_xy, g_xz, g_yz])
            || !nu_xy.is_finite()
            || !(1. - nu_xy * nu_yx).is_finite()
            || 1. - nu_xy * nu_yx <= 0.
            || !factors(shear_factor, torque_factor)
        {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self::Orthotropic {
            e_x,
            e_y,
            nu_xy,
            g_xy,
            g_xz,
            g_yz,
            shear_factor,
            torque_factor,
        })
    }

    /// Orthotropic law of an isotropic solid, `G = E / (2 (1 + nu))`.
    pub fn orthotropic_isotropic(
        young: f64,
        poisson: f64,
        shear_factor: f64,
        torque_factor: f64,
    ) -> Result<Self, Error> {
        let g = young / (2. * (1. + poisson));
        Self::orthotropic(young, young, poisson, g, g, g, shear_factor, torque_factor)
    }

    pub fn generic(matrix: Matrix12) -> Result<Self, Error> {
        if matrix.iter().flatten().any(|v| !v.is_finite()) {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self::Generic(Box::new(matrix)))
    }

    /// Cut forces and torques of a strain: `ComputeStress`.
    pub fn stress(&self, strain: &Strain12, z_inf: f64, z_sup: f64, angle: f64) -> Strain12 {
        let c = self.stiffness(z_inf, z_sup, angle);
        let mut out = [0.; 12];
        for (o, row) in out.iter_mut().zip(&c) {
            *o = row.iter().zip(strain).map(|(a, b)| a * b).sum();
        }
        if matches!(self, Self::Isotropic { .. }) && z_inf != -z_sup {
            // The general isotropic branch of Chrono drives the drilling torques with the
            // shear strains eps_u.z and eps_v.z, not with the curvatures that the tangent uses.
            out[8] = c[8][8] * strain[2];
            out[11] = c[11][11] * strain[5];
        }
        out
    }

    /// The tangent matrix `ComputeStiffnessMatrix` of the layer between `z_inf` and `z_sup`.
    pub fn stiffness(&self, z_inf: f64, z_sup: f64, angle: f64) -> Matrix12 {
        match self {
            Self::Isotropic {
                young,
                poisson,
                shear_factor,
                torque_factor,
            } => isotropic_stiffness(
                *young,
                *poisson,
                *shear_factor,
                *torque_factor,
                z_inf,
                z_sup,
            ),
            Self::Orthotropic {
                e_x,
                e_y,
                nu_xy,
                g_xy,
                g_xz,
                g_yz,
                shear_factor,
                torque_factor,
            } => orthotropic_stiffness(
                [
                    *e_x,
                    *e_y,
                    *nu_xy,
                    *g_xy,
                    *g_xz,
                    *g_yz,
                    *shear_factor,
                    *torque_factor,
                ],
                z_inf,
                z_sup,
                angle,
            ),
            Self::Generic(m) => **m,
        }
    }
}

fn isotropic_stiffness(
    young: f64,
    nu: f64,
    alpha: f64,
    beta: f64,
    z_inf: f64,
    z_sup: f64,
) -> Matrix12 {
    let mut c = [[0.; 12]; 12];
    let g = young / (2. * (1. + nu));
    if z_inf == -z_sup {
        let h = z_sup - z_inf;
        let cc = young * h / (1. - nu * nu);
        let d = cc * h * h / 12.;
        let f = g * h * h * h / 12.;
        c[0][0] = cc;
        c[0][4] = nu * cc;
        c[4][0] = nu * cc;
        c[1][1] = 2. * g * h;
        c[2][2] = alpha * g * h;
        c[3][3] = 2. * g * h;
        c[4][4] = cc;
        c[5][5] = alpha * g * h;
        c[6][6] = 2. * f;
        c[7][7] = d;
        c[7][9] = -nu * d;
        c[9][7] = -nu * d;
        c[8][8] = beta * f;
        c[9][9] = d;
        c[10][10] = 2. * f;
        c[11][11] = beta * f;
    } else {
        let q11 = young / (1. - nu * nu);
        let q22 = q11;
        let q12 = nu * q11;
        let q33 = 2. * g;
        let q44 = 2. * g;
        let qss = alpha * 2. * g;
        let qdd = beta * 2. * g;
        let h1 = z_sup - z_inf;
        let h2 = 0.5 * (z_sup.powi(2) - z_inf.powi(2));
        let h3 = (1. / 3.) * (z_sup.powi(3) - z_inf.powi(3));
        c[0][0] = h1 * q11;
        c[0][4] = h1 * q12;
        c[0][7] = h2 * q11;
        c[0][9] = h2 * q12;
        c[1][1] = h1 * q33;
        c[1][6] = h2 * q33;
        c[2][2] = h1 * qss;
        c[3][3] = h1 * q44;
        c[3][10] = h2 * q44;
        c[4][0] = h1 * q12;
        c[4][4] = h1 * q22;
        c[4][7] = h2 * q12;
        c[4][9] = h2 * q22;
        c[5][5] = h1 * qss;
        c[6][1] = h2 * q33;
        c[6][6] = h3 * q33;
        c[7][0] = h2 * q11;
        c[7][4] = h2 * q12;
        c[7][7] = h3 * q11;
        c[7][9] = h3 * q12;
        c[8][8] = h3 * qdd;
        c[9][0] = h2 * q12;
        c[9][4] = h2 * q22;
        c[9][7] = h3 * q12;
        c[9][9] = h3 * q22;
        c[10][3] = h2 * q44;
        c[10][10] = h3 * q44;
        c[11][11] = h3 * qdd;
    }
    c
}

fn orthotropic_stiffness(p: [f64; 8], z_inf: f64, z_sup: f64, angle: f64) -> Matrix12 {
    let [e_x, e_y, nu_xy, g_xy, g_xz, g_yz, alpha, beta] = p;
    let nu_yx = nu_xy * (e_y / e_x);
    let mut qm_local = [[0.; 4]; 4];
    qm_local[0][0] = e_x / (1. - nu_xy * nu_yx);
    qm_local[0][1] = (nu_xy * e_y) / (1. - nu_xy * nu_yx);
    qm_local[1][0] = (nu_yx * e_x) / (1. - nu_xy * nu_yx);
    qm_local[1][1] = e_y / (1. - nu_xy * nu_yx);
    qm_local[2][2] = 2. * g_xy;
    qm_local[3][3] = 2. * g_xy;
    let qs_local = [[2. * g_xz, 0.], [0., 2. * g_yz]];
    let (si, co) = angle.sin_cos();
    let (cc, ss, sc) = (co * co, si * si, si * co);
    let tm = [
        [cc, ss, sc, sc],
        [ss, cc, -sc, -sc],
        [-sc, sc, cc, -ss],
        [-sc, sc, -ss, cc],
    ];
    let tm_t: [[f64; 4]; 4] = std::array::from_fn(|i| std::array::from_fn(|j| tm[j][i]));
    let qm = product(&product(&tm_t, &qm_local), &tm);
    let ts = [[co, -si], [si, co]];
    let ts_t = [[co, si], [-si, co]];
    let qs = product(&product(&ts_t, &qs_local), &ts);

    let mut c = [[0.; 12]; 12];
    let h = z_sup - z_inf;
    // Upper left block (membrane and shear).
    c[0][0] = h * qm[0][0];
    c[0][1] = h * qm[0][2];
    c[0][3] = h * qm[0][3];
    c[0][4] = h * qm[0][1];
    c[1][0] = h * qm[2][0];
    c[1][1] = h * qm[2][2];
    c[1][3] = h * qm[2][3];
    c[1][4] = h * qm[2][1];
    c[3][0] = h * qm[3][0];
    c[3][1] = h * qm[3][2];
    c[3][3] = h * qm[3][3];
    c[3][4] = h * qm[3][1];
    c[4][0] = h * qm[1][0];
    c[4][1] = h * qm[1][2];
    c[4][3] = h * qm[1][3];
    c[4][4] = h * qm[1][1];
    c[2][2] = h * alpha * qs[0][0];
    c[2][5] = h * alpha * qs[0][1];
    c[5][2] = h * alpha * qs[1][0];
    c[5][5] = h * alpha * qs[1][1];
    // Lower right block (bending and drilling).
    let big_h = (1. / 3.) * (z_sup.powi(3) - z_inf.powi(3));
    c[6][6] = big_h * qm[2][2];
    c[6][7] = big_h * qm[2][0];
    c[6][9] = big_h * qm[2][1];
    c[6][10] = big_h * qm[2][3];
    c[7][6] = big_h * qm[0][2];
    c[7][7] = big_h * qm[0][0];
    c[7][9] = big_h * qm[0][1];
    c[7][10] = big_h * qm[0][3];
    c[9][6] = big_h * qm[1][2];
    c[9][7] = big_h * qm[1][0];
    c[9][9] = big_h * qm[1][1];
    c[9][10] = big_h * qm[1][3];
    c[10][6] = big_h * qm[3][2];
    c[10][7] = big_h * qm[3][0];
    c[10][9] = big_h * qm[3][1];
    c[10][10] = big_h * qm[3][3];
    c[8][8] = big_h * beta * qs[0][0];
    c[8][11] = big_h * beta * qs[0][1];
    c[11][8] = big_h * beta * qs[1][0];
    c[11][11] = big_h * beta * qs[1][1];
    // Coupling blocks.
    let hh = 0.5 * (z_sup.powi(2) - z_inf.powi(2));
    c[0][6] = hh * qm[0][2];
    c[0][7] = hh * qm[0][0];
    c[0][9] = hh * qm[0][1];
    c[0][10] = hh * qm[0][3];
    c[1][6] = hh * qm[2][2];
    c[1][7] = hh * qm[2][0];
    c[1][9] = hh * qm[2][1];
    c[1][10] = hh * qm[2][3];
    c[3][6] = hh * qm[3][2];
    c[3][7] = hh * qm[3][0];
    c[3][9] = hh * qm[3][1];
    c[3][10] = hh * qm[3][3];
    c[4][6] = hh * qm[1][2];
    c[4][7] = hh * qm[1][0];
    c[4][9] = hh * qm[1][1];
    c[4][10] = hh * qm[1][3];
    c[6][0] = hh * qm[2][0];
    c[6][1] = hh * qm[2][2];
    c[6][3] = hh * qm[2][3];
    c[6][4] = hh * qm[2][1];
    c[7][0] = hh * qm[0][0];
    c[7][1] = hh * qm[0][2];
    c[7][3] = hh * qm[0][3];
    c[7][4] = hh * qm[0][1];
    c[9][0] = hh * qm[1][0];
    c[9][1] = hh * qm[1][2];
    c[9][3] = hh * qm[1][3];
    c[9][4] = hh * qm[1][1];
    c[10][0] = hh * qm[3][0];
    c[10][1] = hh * qm[3][2];
    c[10][3] = hh * qm[3][3];
    c[10][4] = hh * qm[3][1];
    c
}

/// A layer material: density, elasticity and optional stiffness-proportional
/// Rayleigh damping (`ChDampingReissnerRayleigh`, `n = beta E {e', k'}`).
///
/// Chrono fetches the damping stiffness `E` once, at the first call, with the
/// layer bounds and angle of that call, and keeps it. A damping object that
/// serves layers of different bounds therefore damps with the first layer's
/// matrix, and `ComputeDampingMatrix` called before any stress reads an
/// uninitialised matrix. This port caches at the first use of either and
/// each `Material` serves one layer.
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    density: f64,
    elasticity: Elasticity,
    damping: Option<f64>,
    cached: Option<Matrix12>,
}

impl Material {
    /// `damping` is the stiffness-proportional Rayleigh coefficient `beta` in seconds.
    pub fn new(density: f64, elasticity: Elasticity, damping: Option<f64>) -> Result<Self, Error> {
        if !density.is_finite() || density < 0. {
            return Err(Error::InvalidMaterial);
        }
        if damping.is_some_and(|b| !b.is_finite() || b < 0.) {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self {
            density,
            elasticity,
            damping,
            cached: None,
        })
    }

    pub fn density(&self) -> f64 {
        self.density
    }

    pub fn elasticity(&self) -> &Elasticity {
        &self.elasticity
    }

    pub fn damping(&self) -> Option<f64> {
        self.damping
    }

    pub fn stress(&self, strain: &Strain12, z_inf: f64, z_sup: f64, angle: f64) -> Strain12 {
        self.elasticity.stress(strain, z_inf, z_sup, angle)
    }

    pub fn stiffness(&self, z_inf: f64, z_sup: f64, angle: f64) -> Matrix12 {
        self.elasticity.stiffness(z_inf, z_sup, angle)
    }

    fn damping_base(&mut self, z_inf: f64, z_sup: f64, angle: f64) -> Matrix12 {
        *self
            .cached
            .get_or_insert_with(|| self.elasticity.stiffness(z_inf, z_sup, angle))
    }

    /// Cut forces of the strain rate; zero without damping.
    pub fn damping_stress(
        &mut self,
        rate: &Strain12,
        z_inf: f64,
        z_sup: f64,
        angle: f64,
    ) -> Strain12 {
        let Some(beta) = self.damping else {
            return [0.; 12];
        };
        let e = self.damping_base(z_inf, z_sup, angle);
        let mut out = [0.; 12];
        for (o, row) in out.iter_mut().zip(&e) {
            *o = row.iter().zip(rate).map(|(a, b)| beta * a * b).sum();
        }
        out
    }

    /// `beta E`; zero without damping.
    pub fn damping_matrix(&mut self, z_inf: f64, z_sup: f64, angle: f64) -> Matrix12 {
        let Some(beta) = self.damping else {
            return [[0.; 12]; 12];
        };
        let mut e = self.damping_base(z_inf, z_sup, angle);
        for v in e.iter_mut().flatten() {
            *v *= beta;
        }
        e
    }
}
