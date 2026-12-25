//! Stress materials of the multiphysics finite element framework:
//! ChMaterial3DStress with its hyperelastic subclasses
//! ChMaterial3DStressStVenant, ChMaterial3DStressNeoHookean and
//! ChMaterial3DStressOgden, the viscous ChMaterial3DStressViscoLinear and
//! ChMaterial3DStressViscoNewton, the sum ChMaterial3DStressParallel, and
//! in [plastic] a von Mises material whose history lives in the data of
//! each integration point.
//!
//! Every material maps the deformation gradient F (and, for the viscous
//! laws, the spatial velocity gradient l = dF/dt F⁻¹, in 1/s) to the second
//! Piola–Kirchhoff stress S in Pa. Tensors use the Voigt order of ChTensors.h,
//! `[xx, yy, zz, yz, xz, xy]`. Stress holds the tensor shear components. The
//! tangent C (dS = C dE) and the damping tangent D (dS = D dĖ) act on the
//! engineering Green–Lagrange strain, whose shear entries are twice the tensor
//! components. Matrices are row-major `[[f64; 3]; 3]`.

use crate::eigen3::symmetric_eigen;
use crate::hexa::Matrix3;

pub mod plastic;
pub use plastic::VonMisesPlastic;

/// Symmetric tensor in Voigt order `[xx, yy, zz, yz, xz, xy]`.
pub type Voigt = [f64; 6];
/// 6 × 6 tangent in Voigt order, row-major.
pub type Modulus = [[f64; 6]; 6];

/// Most Ogden terms accepted by [Ogden::new].
pub const MAX_OGDEN_TERMS: usize = 64;
/// Deepest nesting of [StressMaterial::Parallel] accepted by
/// [StressMaterial::validate].
pub const MAX_PARALLEL_DEPTH: usize = 8;

/// Density of every ChMaterial3DDensity after construction, in kg/m³.
pub const DEFAULT_DENSITY: f64 = 1000.;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A modulus, ratio, coefficient or density outside its documented range.
    InvalidParameter,
    /// A nonfinite state (F, l, temperature or node position), det F ≤ 0, a
    /// degenerate element or face, or a right Cauchy–Green tensor that is
    /// not positive definite.
    InvalidDeformation,
    /// The material is viscous and no velocity gradient was given.
    MissingVelocityGradient,
    /// The operation exists only for hyperelastic materials.
    NotHyperelastic,
}

const IDENTITY: Matrix3 = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

/// Product of two 3 × 3 matrices.
pub(crate) fn mul(a: &Matrix3, b: &Matrix3) -> Matrix3 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

fn transpose(a: &Matrix3) -> Matrix3 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
}

fn map2(a: &Matrix3, b: &Matrix3, f: impl Fn(f64, f64) -> f64) -> Matrix3 {
    std::array::from_fn(|i| std::array::from_fn(|j| f(a[i][j], b[i][j])))
}

fn scale(a: &Matrix3, s: f64) -> Matrix3 {
    a.map(|r| r.map(|v| s * v))
}

fn trace(a: &Matrix3) -> f64 {
    a[0][0] + a[1][1] + a[2][2]
}

/// Determinant in the operation order of Eigen's 3 × 3 brute-force rule.
pub fn determinant(m: &Matrix3) -> f64 {
    let part = |a: usize, b: usize, c: usize| m[0][a] * (m[1][b] * m[2][c] - m[1][c] * m[2][b]);
    part(0, 1, 2) - part(1, 0, 2) + part(2, 0, 1)
}

/// Inverse by cofactors, in the operation order of Eigen's 3 × 3 inverse.
/// None for a singular or nonfinite matrix.
pub fn inverse(m: &Matrix3) -> Option<Matrix3> {
    let cofactor = |i: usize, j: usize| {
        let (i1, i2, j1, j2) = ((i + 1) % 3, (i + 2) % 3, (j + 1) % 3, (j + 2) % 3);
        m[i1][j1] * m[i2][j2] - m[i1][j2] * m[i2][j1]
    };
    let det = cofactor(0, 0) * m[0][0] + cofactor(1, 0) * m[1][0] + cofactor(2, 0) * m[2][0];
    let inv = 1. / det;
    let r: Matrix3 = std::array::from_fn(|i| std::array::from_fn(|j| cofactor(j, i) * inv));
    (det != 0. && r.iter().flatten().all(|v| v.is_finite())).then_some(r)
}

/// Symmetric tensor to Voigt order with tensor shear (ChStressTensor).
pub fn to_voigt(m: &Matrix3) -> Voigt {
    [m[0][0], m[1][1], m[2][2], m[1][2], m[0][2], m[0][1]]
}

/// Voigt order with tensor shear back to a symmetric matrix.
pub fn from_voigt(v: &Voigt) -> Matrix3 {
    [[v[0], v[5], v[4]], [v[5], v[1], v[3]], [v[4], v[3], v[2]]]
}

fn check_matrix(m: &Matrix3) -> Result<(), Error> {
    if m.iter().flatten().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(Error::InvalidDeformation)
    }
}

fn check_gradient(f: &Matrix3) -> Result<(), Error> {
    check_matrix(f)?;
    let det = determinant(f);
    if det.is_finite() && det > 0. {
        Ok(())
    } else {
        Err(Error::InvalidDeformation)
    }
}

fn finite(values: &[f64]) -> Result<(), Error> {
    if values.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(Error::InvalidParameter)
    }
}

/// Isotropic linear elasticity shared by ChMaterial3DStressStVenant and
/// ChMaterial3DStressNeoHookean: Young modulus E in Pa, Poisson ratio ν,
/// density in kg/m³ and the Rayleigh coefficients α (1/s) and β (s), which
/// the material only stores. ν must lie in (−1, 0.5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Elastic {
    young: f64,
    poisson: f64,
    density: f64,
    rayleigh_alpha: f64,
    rayleigh_beta: f64,
}

impl Elastic {
    /// E > 0, −1 < ν < 0.5 and density > 0.
    pub fn new(young: f64, poisson: f64, density: f64) -> Result<Self, Error> {
        Self::with_quirks(young, poisson, density, false)
    }

    /// With `compiled_quirks` the density argument is ignored and the
    /// density is 1000 kg/m³, as in the compiled constructors of both
    /// classes, which never pass the argument on.
    pub fn with_quirks(
        young: f64,
        poisson: f64,
        density: f64,
        compiled_quirks: bool,
    ) -> Result<Self, Error> {
        let elastic = Self {
            young,
            poisson,
            density: if compiled_quirks {
                DEFAULT_DENSITY
            } else {
                density
            },
            rayleigh_alpha: 0.,
            rayleigh_beta: 0.,
        };
        elastic.validate()?;
        if !(density.is_finite() && density > 0.) {
            return Err(Error::InvalidParameter);
        }
        Ok(elastic)
    }

    fn validate(&self) -> Result<(), Error> {
        finite(&[
            self.young,
            self.poisson,
            self.density,
            self.rayleigh_alpha,
            self.rayleigh_beta,
        ])?;
        if self.young > 0. && self.poisson > -1. && self.poisson < 0.5 && self.density > 0. {
            Ok(())
        } else {
            Err(Error::InvalidParameter)
        }
    }

    fn update(&mut self, change: impl FnOnce(&mut Self)) -> Result<(), Error> {
        let mut next = *self;
        change(&mut next);
        next.validate()?;
        *self = next;
        Ok(())
    }

    pub fn young_modulus(&self) -> f64 {
        self.young
    }
    pub fn set_young_modulus(&mut self, young: f64) -> Result<(), Error> {
        self.update(|e| e.young = young)
    }
    pub fn poisson_ratio(&self) -> f64 {
        self.poisson
    }
    pub fn set_poisson_ratio(&mut self, poisson: f64) -> Result<(), Error> {
        self.update(|e| e.poisson = poisson)
    }
    /// G = E / (2 (1 + ν)), in Pa.
    pub fn shear_modulus(&self) -> f64 {
        self.young / (2. * (1. + self.poisson))
    }
    /// Keeps E and sets ν = E / (2 G) − 1.
    pub fn set_shear_modulus(&mut self, shear: f64) -> Result<(), Error> {
        self.update(|e| e.poisson = (e.young / (2. * shear)) - 1.)
    }
    /// λ = ν E / ((1 + ν)(1 − 2ν)), in Pa.
    pub fn lame_first(&self) -> f64 {
        (self.poisson * self.young) / ((1. + self.poisson) * (1. - 2. * self.poisson))
    }
    /// K = E / (3 (1 − 2ν)), in Pa.
    pub fn bulk_modulus(&self) -> f64 {
        self.young / (3. * (1. - 2. * self.poisson))
    }
    /// P-wave modulus M = E (1 − ν) / ((1 + ν)(1 − 2ν)), in Pa. With
    /// `compiled_quirks`, the compiled E (1 − ν)(1 − 2ν) / (1 + ν), whose
    /// parentheses multiply by (1 − 2ν) instead of dividing.
    pub fn p_wave_modulus(&self, compiled_quirks: bool) -> f64 {
        let nu = self.poisson;
        if compiled_quirks {
            self.young * ((1. - nu) / (1. + nu) * (1. - 2. * nu))
        } else {
            self.young * (1. - nu) / ((1. + nu) * (1. - 2. * nu))
        }
    }
    pub fn density(&self) -> f64 {
        self.density
    }
    pub fn set_density(&mut self, density: f64) -> Result<(), Error> {
        self.update(|e| e.density = density)
    }
    pub fn rayleigh(&self) -> (f64, f64) {
        (self.rayleigh_alpha, self.rayleigh_beta)
    }
    /// Stored damping coefficients for R = α M + β K. Any finite values.
    pub fn set_rayleigh(&mut self, alpha: f64, beta: f64) -> Result<(), Error> {
        self.update(|e| {
            e.rayleigh_alpha = alpha;
            e.rayleigh_beta = beta;
        })
    }

    /// Constant St Venant–Kirchhoff tangent, the UpdateStressStrainMatrix of
    /// ChMaterial3DStressStVenant, in Pa: λ + 2G and λ on the normal block, G
    /// on the shear diagonal. `hexa::Material::stress_strain_matrix` holds
    /// the same matrix in the operation order of
    /// ChContinuumElastic::ComputeStressStrainMatrix (E (1 − ν) / (1 + ν) /
    /// (1 − 2ν), …), and `tetra` applies it as λ tr ε + 2μ ε in the Voigt
    /// order xx, yy, zz, xy, yz, xz; each rounds as its own class does.
    pub fn stress_strain_matrix(&self) -> Modulus {
        let (lambda, g) = (self.lame_first(), self.shear_modulus());
        let mut c = [[0.; 6]; 6];
        for (i, row) in c.iter_mut().enumerate().take(3) {
            for (j, value) in row.iter_mut().enumerate().take(3) {
                *value = if i == j { lambda + 2. * g } else { lambda };
            }
        }
        for (i, row) in c.iter_mut().enumerate().skip(3) {
            row[i] = g;
        }
        c
    }

    fn st_venant_stress(&self, c: &Matrix3) -> Voigt {
        let e = scale(&map2(c, &IDENTITY, |a, b| a - b), 0.5);
        // ChStrainEngTensor stores twice the shear entry and returns half of it.
        let shear = [
            0.5 * (2. * e[1][2]),
            0.5 * (2. * e[0][2]),
            0.5 * (2. * e[0][1]),
        ];
        let (lambda, g) = (self.lame_first(), self.shear_modulus());
        let (xx, yy, zz) = (e[0][0], e[1][1], e[2][2]);
        [
            xx * (lambda + 2. * g) + yy * lambda + zz * lambda,
            xx * lambda + yy * (lambda + 2. * g) + zz * lambda,
            xx * lambda + yy * lambda + zz * (lambda + 2. * g),
            shear[0] * 2. * g,
            shear[1] * 2. * g,
            shear[2] * 2. * g,
        ]
    }

    fn neo_hookean_parts(c: &Matrix3) -> Result<(f64, [f64; 6]), Error> {
        let j = determinant(c).sqrt();
        let ci = inverse(c).ok_or(Error::InvalidDeformation)?;
        if !(j.is_finite() && j > 0.) {
            return Err(Error::InvalidDeformation);
        }
        Ok((
            j.ln(),
            [ci[0][0], ci[1][1], ci[2][2], ci[1][2], ci[0][2], ci[0][1]],
        ))
    }

    fn neo_hookean_stress(&self, c: &Matrix3) -> Result<Voigt, Error> {
        let (ln_j, v) = Self::neo_hookean_parts(c)?;
        let (mu, lambda) = (self.shear_modulus(), self.lame_first());
        Ok(std::array::from_fn(|i| {
            let identity = if i < 3 { 1. } else { 0. };
            mu * (identity - v[i]) + lambda * ln_j * v[i]
        }))
    }

    fn neo_hookean_tangent(&self, c: &Matrix3) -> Result<Modulus, Error> {
        let (ln_j, v) = Self::neo_hookean_parts(c)?;
        let [c11, c22, c33, c23, c13, c12] = v;
        let (mu, lambda) = (self.shear_modulus(), self.lame_first());
        let fact = 2. * (mu - lambda * ln_j);
        let mut m = [[0.; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value += lambda * v[i] * v[j];
            }
        }
        let full = [
            [
                c11 * c11,
                c12 * c12,
                c13 * c13,
                c12 * c13,
                c11 * c13,
                c11 * c12,
            ],
            [
                c12 * c12,
                c22 * c22,
                c23 * c23,
                c22 * c23,
                c12 * c23,
                c12 * c22,
            ],
            [
                c13 * c13,
                c23 * c23,
                c33 * c33,
                c23 * c33,
                c13 * c33,
                c13 * c23,
            ],
            [c12 * c13, c22 * c23, c23 * c33, 0., 0., 0.],
            [c11 * c13, c12 * c23, c13 * c33, 0., 0., 0.],
            [c11 * c12, c12 * c22, c13 * c23, 0., 0., 0.],
        ];
        let half = [
            [
                c22 * c33 + c23 * c23,
                c12 * c33 + c13 * c23,
                c12 * c23 + c13 * c22,
            ],
            [
                c12 * c33 + c13 * c23,
                c11 * c33 + c13 * c13,
                c11 * c23 + c12 * c13,
            ],
            [
                c12 * c23 + c13 * c22,
                c11 * c23 + c12 * c13,
                c11 * c22 + c12 * c12,
            ],
        ];
        for i in 0..6 {
            for j in 0..6 {
                m[i][j] += if i >= 3 && j >= 3 {
                    fact * 0.5 * half[i - 3][j - 3]
                } else {
                    fact * full[i][j]
                };
            }
        }
        Ok(m)
    }
}

/// Ogden material, ChMaterial3DStressOgden: isochoric terms
/// Σ μₚ/αₚ (Σᵢ λ̄ᵢ^αₚ − 3) with the stretches λ̄ = J^(−1/3) λ, plus the
/// volumetric energy κ/2 (J − 1)². μ and κ in Pa. Every term needs
/// μₚ αₚ > 0, as the class documents for stability.
#[derive(Clone, Debug, PartialEq)]
pub struct Ogden {
    mu: Vec<f64>,
    alpha: Vec<f64>,
    kappa: f64,
    density: f64,
}

impl Ogden {
    /// Pairs (μₚ, αₚ), at most [MAX_OGDEN_TERMS], and κ > 0. Density 1000 kg/m³.
    pub fn new(pairs: &[(f64, f64)], kappa: f64) -> Result<Self, Error> {
        if pairs.len() > MAX_OGDEN_TERMS
            || !(kappa.is_finite() && kappa > 0.)
            || pairs
                .iter()
                .any(|&(mu, alpha)| !(mu.is_finite() && alpha.is_finite() && mu * alpha > 0.))
        {
            return Err(Error::InvalidParameter);
        }
        Ok(Self {
            mu: pairs.iter().map(|p| p.0).collect(),
            alpha: pairs.iter().map(|p| p.1).collect(),
            kappa,
            density: DEFAULT_DENSITY,
        })
    }

    /// SetAsEquivalentNeoHookean: μ = (G/2, −G/2), α = (2, −2) and
    /// κ = E / (3 (1 − 2ν)), so that small strains follow linear elasticity.
    pub fn equivalent_neo_hookean(young: f64, poisson: f64) -> Result<Self, Error> {
        Elastic::new(young, poisson, DEFAULT_DENSITY)?;
        let g0 = young / (2.0 * (1.0 + poisson));
        Self::new(
            &[(g0 / 2.0, 2.), (-g0 / 2.0, -2.)],
            young / (3. * (1.0 - 2.0 * poisson)),
        )
    }

    pub fn coefficients(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.mu.iter().copied().zip(self.alpha.iter().copied())
    }
    pub fn kappa(&self) -> f64 {
        self.kappa
    }
    pub fn density(&self) -> f64 {
        self.density
    }
    pub fn set_density(&mut self, density: f64) -> Result<(), Error> {
        if !(density.is_finite() && density > 0.) {
            return Err(Error::InvalidParameter);
        }
        self.density = density;
        Ok(())
    }

    // Principal data of the symmetrized C: J, C⁻¹, stretches and axes.
    fn principal(c: &Matrix3) -> Result<(f64, Matrix3, [f64; 3], Matrix3), Error> {
        let sym = scale(&map2(c, &transpose(c), |a, b| a + b), 0.5);
        let j = determinant(&sym).sqrt();
        let inv = inverse(&sym).ok_or(Error::InvalidDeformation)?;
        let (squares, axes) = symmetric_eigen(sym).ok_or(Error::InvalidDeformation)?;
        if !(j.is_finite() && j > 0.) || squares.iter().any(|&s| s.is_nan() || s <= 0.) {
            return Err(Error::InvalidDeformation);
        }
        Ok((j, inv, squares.map(f64::sqrt), axes))
    }

    fn stress(&self, c: &Matrix3) -> Result<Voigt, Error> {
        let (j, inv, lambda, axes) = Self::principal(c)?;
        let jm13 = j.powf(-1.0 / 3.0);
        let bar = lambda.map(|l| l * jm13);
        let mut iso = [[0.; 3]; 3];
        for (&mu, &alpha) in self.mu.iter().zip(&self.alpha) {
            let mut sum = 0.0;
            for b in bar {
                sum += b.powf(alpha);
            }
            sum /= 3.0;
            for (i, &b) in bar.iter().enumerate() {
                let bracket = b.powf(alpha) - sum;
                let term = mu * b.powf(-2.0) * bracket;
                for (r, row) in iso.iter_mut().enumerate() {
                    for (s, value) in row.iter_mut().enumerate() {
                        *value += term * (axes[r][i] * axes[s][i]);
                    }
                }
            }
        }
        let iso = scale(&iso, j.powf(-2.0 / 3.0));
        let factor = self.kappa * (j - 1.0) * j;
        let total = map2(&iso, &inv, |a, b| a + factor * b);
        Ok(to_voigt(&total))
    }

    fn energy(&self, c: &Matrix3) -> Result<f64, Error> {
        let (j, _, lambda, _) = Self::principal(c)?;
        let jm13 = j.powf(-1.0 / 3.0);
        let bar = lambda.map(|l| l * jm13);
        let mut w = 0.5 * self.kappa * (j - 1.) * (j - 1.);
        for (&mu, &alpha) in self.mu.iter().zip(&self.alpha) {
            w += mu / alpha * (bar.iter().map(|b| b.powf(alpha)).sum::<f64>() - 3.);
        }
        Ok(w)
    }
}

/// Lamé-type viscous coefficients of ChMaterial3DStressViscoLinear and
/// ChMaterial3DStressViscoNewton, volumetric ζ and deviatoric μ in Pa s.
/// Any finite values. Density 1000 kg/m³.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Viscous {
    pub volumetric: f64,
    pub deviatoric: f64,
    density: f64,
}

impl Viscous {
    pub fn new(volumetric: f64, deviatoric: f64) -> Result<Self, Error> {
        finite(&[volumetric, deviatoric])?;
        Ok(Self {
            volumetric,
            deviatoric,
            density: DEFAULT_DENSITY,
        })
    }
    pub fn density(&self) -> f64 {
        self.density
    }
    pub fn set_density(&mut self, density: f64) -> Result<(), Error> {
        if !(density.is_finite() && density > 0.) {
            return Err(Error::InvalidParameter);
        }
        self.density = density;
        Ok(())
    }

    // Lamé matrix with the deviatoric coefficient on the shear diagonal.
    fn lame_matrix(&self) -> Modulus {
        let (l, m) = (self.volumetric, self.deviatoric);
        let mut d = [[0.; 6]; 6];
        for (i, row) in d.iter_mut().enumerate().take(3) {
            for (j, value) in row.iter_mut().enumerate().take(3) {
                *value = if i == j { l + 2.0 * m } else { l };
            }
        }
        for (i, row) in d.iter_mut().enumerate().skip(3) {
            row[i] = m;
        }
        d
    }

    fn linear_stress(&self, f: &Matrix3, l: &Matrix3) -> Voigt {
        let f_dot = mul(l, f);
        let e_dot = scale(
            &map2(
                &mul(&transpose(f), &f_dot),
                &mul(&transpose(&f_dot), f),
                |a, b| a + b,
            ),
            0.5,
        );
        let volume = self.volumetric * trace(&e_dot);
        let s = map2(
            &scale(&IDENTITY, volume),
            &scale(&e_dot, 2.0 * self.deviatoric),
            |a, b| a + b,
        );
        to_voigt(&s)
    }

    fn newton_stress(&self, f: &Matrix3, l: &Matrix3) -> Result<Voigt, Error> {
        let d = scale(&map2(l, &transpose(l), |a, b| a + b), 0.5);
        let sigma = self.cauchy(&d);
        let finv = inverse(f).ok_or(Error::InvalidDeformation)?;
        let s = mul(
            &mul(&scale(&finv, determinant(f)), &sigma),
            &transpose(&finv),
        );
        Ok(to_voigt(&s))
    }

    fn cauchy(&self, d: &Matrix3) -> Matrix3 {
        map2(
            &scale(&IDENTITY, self.volumetric * trace(d)),
            &scale(d, 2.0 * self.deviatoric),
            |a, b| a + b,
        )
    }

    fn newton_tangent(&self, f: &Matrix3) -> Result<Modulus, Error> {
        const PAIRS: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (1, 2), (0, 2), (0, 1)];
        let j = determinant(f);
        let finv = inverse(f).ok_or(Error::InvalidDeformation)?;
        let finv_t = transpose(&finv);
        let mut out = [[0.; 6]; 6];
        for (col, &(a, b)) in PAIRS.iter().enumerate() {
            let mut rate = [[0.; 3]; 3];
            rate[a][b] = 1.0;
            rate[b][a] = 1.0;
            let d = mul(&mul(&finv_t, &rate), &finv);
            let ds = mul(&mul(&scale(&finv, j), &self.cauchy(&d)), &finv_t);
            for (row, &(i, k)) in PAIRS.iter().enumerate() {
                out[row][col] = if col >= 3 { ds[i][k] * 0.5 } else { ds[i][k] };
            }
        }
        Ok(out)
    }
}

/// Stress material of the multiphysics framework.
#[derive(Clone, Debug, PartialEq)]
pub enum StressMaterial {
    /// ChMaterial3DStressStVenant: S = C : E with constant C.
    StVenant(Elastic),
    /// ChMaterial3DStressNeoHookean: S = μ (I − C⁻¹) + λ ln J C⁻¹.
    NeoHookean(Elastic),
    /// ChMaterial3DStressOgden, with the difference tangent of
    /// ChMaterial3DHyperelastic.
    Ogden(Ogden),
    /// ChMaterial3DStressViscoLinear: S = ζ tr(Ė) I + 2μ Ė, Ė = sym(Fᵀ l F).
    ViscoLinear(Viscous),
    /// ChMaterial3DStressViscoNewton: S = J F⁻¹ (ζ tr(d) I + 2μ d) F⁻ᵀ, d = sym(l).
    ViscoNewton(Viscous),
    /// ChMaterial3DStressParallel: the sum of two materials. Its own density
    /// stays independent of the parts, as in the class.
    Parallel(Box<StressMaterial>, Box<StressMaterial>, f64),
    /// Von Mises plasticity with its plastic strain in the point data; see
    /// [plastic].
    Plastic(VonMisesPlastic),
}

impl StressMaterial {
    /// Two materials in parallel, density 1000 kg/m³.
    pub fn parallel(a: StressMaterial, b: StressMaterial) -> Result<Self, Error> {
        let m = Self::Parallel(Box::new(a), Box::new(b), DEFAULT_DENSITY);
        m.validate()?;
        Ok(m)
    }

    /// GetMaterialA of ChMaterial3DStressParallel; None for other materials.
    pub fn material_a(&self) -> Option<&StressMaterial> {
        match self {
            Self::Parallel(a, _, _) => Some(a),
            _ => None,
        }
    }

    /// GetMaterialB of ChMaterial3DStressParallel; None for other materials.
    pub fn material_b(&self) -> Option<&StressMaterial> {
        match self {
            Self::Parallel(_, b, _) => Some(b),
            _ => None,
        }
    }

    /// The isotropic elastic part: of St Venant, Neo-Hookean and the von
    /// Mises material; None for the others.
    pub fn elastic(&self) -> Option<&Elastic> {
        match self {
            Self::StVenant(e) | Self::NeoHookean(e) => Some(e),
            Self::Plastic(p) => Some(p.elastic()),
            _ => None,
        }
    }

    /// The elastic part to change, as [StressMaterial::elastic].
    pub fn elastic_mut(&mut self) -> Option<&mut Elastic> {
        match self {
            Self::StVenant(e) | Self::NeoHookean(e) => Some(e),
            Self::Plastic(p) => Some(p.elastic_mut()),
            _ => None,
        }
    }

    /// The coefficients of the two viscous laws; None for the others.
    pub fn viscous(&self) -> Option<&Viscous> {
        match self {
            Self::ViscoLinear(v) | Self::ViscoNewton(v) => Some(v),
            _ => None,
        }
    }

    /// Checks the nesting depth of parallel materials.
    pub fn validate(&self) -> Result<(), Error> {
        fn depth(m: &StressMaterial, level: usize) -> Result<(), Error> {
            if level > MAX_PARALLEL_DEPTH {
                return Err(Error::InvalidParameter);
            }
            if let StressMaterial::Parallel(a, b, _) = m {
                depth(a, level + 1)?;
                depth(b, level + 1)?;
            }
            Ok(())
        }
        depth(self, 0)
    }

    /// ChMaterial3DDensity::GetDensity, in kg/m³.
    pub fn density(&self) -> f64 {
        match self {
            Self::StVenant(e) | Self::NeoHookean(e) => e.density(),
            Self::Plastic(p) => p.elastic().density(),
            Self::Ogden(o) => o.density(),
            Self::ViscoLinear(v) | Self::ViscoNewton(v) => v.density(),
            Self::Parallel(_, _, density) => *density,
        }
    }

    /// ChMaterial3DDensity::SetDensity, in kg/m³ (> 0). A parallel
    /// material sets only its own density, as in the class.
    pub fn set_density(&mut self, density: f64) -> Result<(), Error> {
        match self {
            Self::StVenant(e) | Self::NeoHookean(e) => e.set_density(density),
            Self::Plastic(p) => p.elastic_mut().set_density(density),
            Self::Ogden(o) => o.set_density(density),
            Self::ViscoLinear(v) | Self::ViscoNewton(v) => v.set_density(density),
            Self::Parallel(_, _, d) => {
                if !(density.is_finite() && density > 0.) {
                    return Err(Error::InvalidParameter);
                }
                *d = density;
                Ok(())
            }
        }
    }

    /// IsSpatialVelocityGradientNeeded.
    pub fn needs_velocity_gradient(&self) -> bool {
        match self {
            Self::ViscoLinear(_) | Self::ViscoNewton(_) => true,
            Self::Parallel(a, b, _) => a.needs_velocity_gradient() || b.needs_velocity_gradient(),
            _ => false,
        }
    }

    fn velocity<'a>(&self, l: Option<&'a Matrix3>) -> Result<&'a Matrix3, Error> {
        let l = l.ok_or(Error::MissingVelocityGradient)?;
        check_matrix(l)?;
        Ok(l)
    }

    /// ComputeStress: second Piola–Kirchhoff stress in Pa. `l` is needed
    /// only when [Self::needs_velocity_gradient] holds. A material with
    /// point data starts from an empty history.
    pub fn stress(&self, f: &Matrix3, l: Option<&Matrix3>) -> Result<Voigt, Error> {
        let width = self.point_width();
        self.stress_at(f, l, &vec![0.; width], &mut vec![0.; width])
    }

    /// Values of the point data that CreateMaterialPointData gives one
    /// integration point: those of each plastic part, in the order A then B
    /// of the parallel sums. Zero when the material keeps no history.
    pub fn point_width(&self) -> usize {
        match self {
            Self::Plastic(_) => plastic::PLASTIC_WIDTH,
            Self::Parallel(a, b, _) => a.point_width() + b.point_width(),
            _ => 0,
        }
    }

    /// ComputeUpdateEndStep: commits the trial data of any number of
    /// integration points. Refused with `committed` unchanged unless both
    /// slices hold the same whole number of points; a material without
    /// history takes empty slices only.
    pub fn end_step(&self, committed: &mut [f64], trial: &[f64]) -> Result<(), Error> {
        let whole = match self.point_width() {
            0 => trial.is_empty(),
            width => trial.len().is_multiple_of(width),
        };
        if committed.len() != trial.len() || !whole {
            return Err(Error::InvalidParameter);
        }
        committed.copy_from_slice(trial);
        Ok(())
    }

    /// ComputeStress with the committed point data of one integration
    /// point; writes the trial data that ComputeUpdateEndStep would commit.
    /// Both slices hold [Self::point_width] values. On error `trial` is
    /// unspecified.
    pub fn stress_at(
        &self,
        f: &Matrix3,
        l: Option<&Matrix3>,
        committed: &[f64],
        trial: &mut [f64],
    ) -> Result<Voigt, Error> {
        let width = self.point_width();
        if committed.len() != width || trial.len() != width {
            return Err(Error::InvalidParameter);
        }
        check_gradient(f)?;
        match self {
            Self::ViscoLinear(v) => Ok(v.linear_stress(f, self.velocity(l)?)),
            Self::ViscoNewton(v) => v.newton_stress(f, self.velocity(l)?),
            Self::Plastic(p) => {
                let (s, t) = p.stress(&mul(&transpose(f), f), committed)?;
                trial.copy_from_slice(&t);
                Ok(s)
            }
            Self::Parallel(a, b, _) => {
                let n = a.point_width();
                let (ca, cb) = committed.split_at(n);
                let (ta, tb) = trial.split_at_mut(n);
                let sa = a.stress_at(f, l, ca, ta)?;
                let sb = b.stress_at(f, l, cb, tb)?;
                Ok(std::array::from_fn(|i| sa[i] + sb[i]))
            }
            _ => self.elastic_stress(&mul(&transpose(f), f)),
        }
    }

    /// ComputeElasticStress of the hyperelastic materials, from the right
    /// Cauchy–Green tensor C = FᵀF.
    pub fn elastic_stress(&self, c: &Matrix3) -> Result<Voigt, Error> {
        check_matrix(c)?;
        match self {
            Self::StVenant(e) => Ok(e.st_venant_stress(c)),
            Self::NeoHookean(e) => e.neo_hookean_stress(c),
            Self::Ogden(o) => o.stress(c),
            _ => Err(Error::NotHyperelastic),
        }
    }

    /// ComputeTangentModulus: the tangents C (dS = C dE) and D (dS = D dĖ),
    /// in Pa and Pa s. D is zero for hyperelastic materials and C is zero for
    /// the viscous ones. A material with point data starts from an empty
    /// history. Both tangents are always there: the viscous classes write
    /// through a D that the models leave null without a damping factor
    /// (ChMaterial3DStressViscoLinear.h:88, ChMaterial3DStressViscoNewton.h:88)
    /// and so end the program in a static analysis.
    pub fn tangent(&self, f: &Matrix3, l: Option<&Matrix3>) -> Result<(Modulus, Modulus), Error> {
        self.tangent_at(f, l, &vec![0.; self.point_width()])
    }

    /// [Self::tangent] with the committed point data of one integration
    /// point, as [Self::stress_at] takes them.
    pub fn tangent_at(
        &self,
        f: &Matrix3,
        l: Option<&Matrix3>,
        committed: &[f64],
    ) -> Result<(Modulus, Modulus), Error> {
        if committed.len() != self.point_width() {
            return Err(Error::InvalidParameter);
        }
        check_gradient(f)?;
        let zero = [[0.; 6]; 6];
        match self {
            Self::ViscoLinear(v) => {
                self.velocity(l)?;
                Ok((zero, v.lame_matrix()))
            }
            Self::ViscoNewton(v) => {
                self.velocity(l)?;
                Ok((zero, v.newton_tangent(f)?))
            }
            Self::Plastic(p) => Ok((p.tangent(&mul(&transpose(f), f), committed)?, zero)),
            Self::Parallel(a, b, _) => {
                let (ha, hb) = committed.split_at(a.point_width());
                let ((ca, da), (cb, db)) = (a.tangent_at(f, l, ha)?, b.tangent_at(f, l, hb)?);
                let sum = |x: Modulus, y: Modulus| {
                    std::array::from_fn(|i| std::array::from_fn(|j| x[i][j] + y[i][j]))
                };
                // The class starts D at zero and adds the viscous parts in order.
                let d = sum(sum(zero, da), db);
                Ok((sum(ca, cb), d))
            }
            _ => Ok((self.elastic_tangent(&mul(&transpose(f), f))?, zero)),
        }
    }

    /// ComputeElasticTangentModulus from C = FᵀF: analytic for St Venant and
    /// Neo-Hookean, the forward difference of ChMaterial3DHyperelastic for
    /// Ogden.
    pub fn elastic_tangent(&self, c: &Matrix3) -> Result<Modulus, Error> {
        check_matrix(c)?;
        match self {
            Self::StVenant(e) => Ok(e.stress_strain_matrix()),
            Self::NeoHookean(e) => e.neo_hookean_tangent(c),
            Self::Ogden(_) => self.difference_tangent(c),
            _ => Err(Error::NotHyperelastic),
        }
    }

    /// ChMaterial3DHyperelastic::ComputeElasticTangentModulus: forward
    /// differences of the stress with the relative step 1e-6 on the
    /// engineering Voigt entries of C (absolute 1e-6 below 1e-8).
    pub fn difference_tangent(&self, c: &Matrix3) -> Result<Modulus, Error> {
        const EPS: f64 = 1e-6;
        let s0 = self.elastic_stress(c)?;
        let base = [
            c[0][0],
            c[1][1],
            c[2][2],
            2. * c[1][2],
            2. * c[0][2],
            2. * c[0][1],
        ];
        let mut out = [[0.; 6]; 6];
        for i in 0..6 {
            let h = if base[i].abs() > 1e-8 {
                EPS * base[i].abs()
            } else {
                EPS
            };
            let mut v = base;
            v[i] += h;
            let (yz, xz, xy) = (0.5 * v[3], 0.5 * v[4], 0.5 * v[5]);
            let perturbed = [[v[0], xy, xz], [xy, v[1], yz], [xz, yz, v[2]]];
            let s = self.elastic_stress(&perturbed)?;
            for (row, value) in out.iter_mut().enumerate() {
                value[i] = (s[row] - s0[row]) * (2.0 / h);
            }
        }
        Ok(out)
    }

    /// Strain energy density in J/m³ of the hyperelastic materials and of
    /// parallel sums of them, whose derivative with respect to E is S:
    /// ½ E : C : E, μ/2 (tr C − 3) − μ ln J + λ/2 ln² J, and the Ogden energy.
    /// The classes do not provide it.
    pub fn energy(&self, f: &Matrix3) -> Result<f64, Error> {
        check_gradient(f)?;
        let c = mul(&transpose(f), f);
        match self {
            Self::StVenant(e) => {
                let s = e.st_venant_stress(&c);
                let strain = [
                    c[0][0] - 1.,
                    c[1][1] - 1.,
                    c[2][2] - 1.,
                    2. * c[1][2],
                    2. * c[0][2],
                    2. * c[0][1],
                ];
                Ok(0.25 * (0..6).map(|i| s[i] * strain[i]).sum::<f64>())
            }
            Self::NeoHookean(e) => {
                let ln_j = determinant(f).ln();
                let (mu, lambda) = (e.shear_modulus(), e.lame_first());
                Ok(0.5 * mu * (trace(&c) - 3.) - mu * ln_j + 0.5 * lambda * ln_j * ln_j)
            }
            Self::Ogden(o) => o.energy(&c),
            Self::Parallel(a, b, _) => Ok(a.energy(f)? + b.energy(f)?),
            _ => Err(Error::NotHyperelastic),
        }
    }
}

#[cfg(test)]
mod tests;
