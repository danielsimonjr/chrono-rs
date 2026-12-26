//! Brick `ChElementHexaANCF_3813_9`: eight position nodes and one central node with nine curvature coordinates
//! (33 coordinates, eleven shape functions: the trilinear functions of the corners and three quadratic bubble
//! functions that belong to the central node), with the isotropic material `ChContinuumElastic`.
//!
//! Units: metres, kilograms, seconds, pascals. The coordinate vector holds the three components of each of the eleven
//! shape-function nodes, so the eight corners A..H come first (bottom layer, then top layer above it, counter-clockwise)
//! and the curvature vectors `rxx`, `ryy` and `rzz` of the central node follow. `dimensions` are the element lengths of
//! `SetDimensions`; they scale the derivatives of the shape functions and the bubble functions. The strain vector
//! is `(xx, yy, xy, zz, xz, yz)` with engineering shear strains.
//!
//! Both strain formulations of Chrono are ported ([`Formulation`]): Green-Lagrange, and Hencky (logarithmic) strain
//! with an optional multiplicative plasticity law ([`HenckyPlasticity`]: J2, Drucker-Prager, Drucker-Prager with cap),
//! all with Rayleigh-like damping through the strain rate (`SetAlphaDamp`). The forces come from a 2 x 2 x 2 Gauss rule,
//! the mass matrix from a 3 x 3 x 3 rule and the gravity scale from a 2 x 2 x 2 rule, as in Chrono.
//!
//! The Jacobian is the one of the state of the last force evaluation (`m_d`, `m_ddT` and `m_d_dt` are members of the
//! C++ class that `ComputeInternalForces` sets), so a stiffness request needs a force evaluation first. Before the
//! first evaluation the members are uninitialised in Chrono: the port gives only the mass part when no stiffness
//! or damping is requested and [`Error::NotEvaluated`] otherwise.
//!
//! Chrono behaviour that this port keeps: the Green-Lagrange force integrates with the reference determinant
//! `detJ0` while the Hencky branch uses the current one, and `ComputeNF` uses only the three force components. With
//! plasticity, every force evaluation performs the return mapping from the stored plastic state of each Gauss point
//! and stores the result (`m_Alpha_Plast`, `m_CCPinv_Plast`), as Chrono does inside `ComputeInternalForces`; a
//! failed evaluation leaves the stored state unchanged. The Jacobian takes the material part from the elastic matrix
//! `E_eps` even in a plastic step, because the flag `YieldFlagA` that selects the elastoplastic matrix `Dep` is never
//! set in Chrono (ChElementHexaANCF_3813_9.cpp:1603 and :2553), and its geometric part from a second return mapping of
//! the stored state, except for J2 whose Jacobian keeps the trial stress. Chrono starts the plastic state from
//! `m_CCPinv_Plast = 0`, for which the elastic left Cauchy-Green tensor vanishes and the logarithmic strain is
//! infinite unless `SetCCPInitial` is called; this port starts from the identity, the stress-free state.
//! The Hencky branch takes the deformation gradient with respect to the box of the element dimensions (`DefF` is the
//! current gradient of the shape functions, without the inverse reference gradient), so a skewed or curved reference
//! configuration is already strained there, while the Green-Lagrange branch measures strain from the reference.
#![allow(clippy::needless_range_loop)]

use crate::ancf_core::solid::tensor_rule;
use crate::ancf_core::Element;
pub use crate::ancf_core::Error;
use crate::fea::contact::mesh_surface::SurfaceElement;
pub use crate::hexa::Material;
use crate::mbd_matrix::Matrix;
pub use crate::plasticity::hencky::{Branch, ConeMatch, HardeningTable, HenckyPlasticity, Law};

/// Mesh of `ChElementHexaANCF_3813_9` elements; its nodes have three or nine coordinates.
pub type Mesh = crate::ancf_core::Mesh<Hexa3813x9>;

const SHAPES: usize = 11;
const N: usize = 3 * SHAPES;

type Row = [f64; SHAPES];
type Mat33 = [[f64; 3]; 3];

/// The shape functions `N` and their derivatives with respect to x, y and z at the normalised point.
pub fn shape_functions(dimensions: [f64; 3], x: f64, y: f64, z: f64) -> (Row, Row, Row, Row) {
    let [a, b, c] = dimensions;
    let sx = [-1., 1., 1., -1., -1., 1., 1., -1.];
    let sy = [-1., -1., 1., 1., -1., -1., 1., 1.];
    let sz = [-1., -1., -1., -1., 1., 1., 1., 1.];
    let (mut n, mut nx, mut ny, mut nz) = ([0.; SHAPES], [0.; SHAPES], [0.; SHAPES], [0.; SHAPES]);
    for i in 0..8 {
        let (fx, fy, fz) = (1. + sx[i] * x, 1. + sy[i] * y, 1. + sz[i] * z);
        n[i] = 0.125 * fx * fy * fz;
        nx[i] = 0.25 / a * sx[i] * (1. + sy[i] * y) * (1. + sz[i] * z);
        ny[i] = 0.25 / b * (1. + sx[i] * x) * sy[i] * (1. + sz[i] * z);
        nz[i] = 0.25 / c * (1. + sx[i] * x) * (1. + sy[i] * y) * sz[i];
    }
    n[8] = a * a * (-1. / 8.) + a * a * x * x * (1. / 8.);
    n[9] = b * b * (-1. / 8.) + b * b * y * y * (1. / 8.);
    n[10] = c * c * (-1. / 8.) + c * c * z * z * (1. / 8.);
    nx[8] = a * x * (1. / 2.);
    ny[9] = b * y * (1. / 2.);
    nz[10] = c * z * (1. / 2.);
    (n, nx, ny, nz)
}

/// `Row . d` for the coordinate matrix `d` (eleven rows of three).
fn row_times(row: &Row, d: &[[f64; 3]; SHAPES]) -> [f64; 3] {
    std::array::from_fn(|c| (0..SHAPES).map(|i| row[i] * d[i][c]).sum())
}

fn triple(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    a[0] * b[1] * c[2] + b[0] * c[1] * a[2] + c[0] * a[1] * b[2]
        - a[2] * b[1] * c[0]
        - b[2] * c[1] * a[0]
        - c[2] * a[1] * b[0]
}

/// Inverse of a 3 x 3 matrix by cofactors, `None` when it is singular.
fn inverse3(a: &Mat33) -> Option<Mat33> {
    let c = |i: usize, j: usize| {
        let (r0, r1) = ((i + 1) % 3, (i + 2) % 3);
        let (c0, c1) = ((j + 1) % 3, (j + 2) % 3);
        a[r0][c0] * a[r1][c1] - a[r0][c1] * a[r1][c0]
    };
    let det = a[0][0] * c(0, 0) + a[0][1] * c(0, 1) + a[0][2] * c(0, 2);
    if det == 0. || !det.is_finite() {
        return None;
    }
    let inv = 1. / det;
    Some(std::array::from_fn(|i| {
        std::array::from_fn(|j| c(j, i) * inv)
    }))
}

fn outer(e: [f64; 3]) -> Mat33 {
    std::array::from_fn(|i| std::array::from_fn(|j| e[i] * e[j]))
}

/// `j0` of Chrono: the cofactors of the reference gradients divided by `detJ0`.
fn inverse_gradient(x: [f64; 3], y: [f64; 3], z: [f64; 3], det: f64) -> Mat33 {
    [
        [
            (y[1] * z[2] - z[1] * y[2]) / det,
            (y[2] * z[0] - y[0] * z[2]) / det,
            (y[0] * z[1] - z[0] * y[1]) / det,
        ],
        [
            (z[1] * x[2] - x[1] * z[2]) / det,
            (z[2] * x[0] - x[2] * z[0]) / det,
            (z[0] * x[1] - z[1] * x[0]) / det,
        ],
        [
            (x[1] * y[2] - y[1] * x[2]) / det,
            (y[0] * x[2] - x[0] * y[2]) / det,
            (x[0] * y[1] - y[0] * x[1]) / det,
        ],
    ]
}

/// Quantities of one Gauss point of the reference configuration.
#[derive(Clone, Debug)]
struct Point {
    nx: Row,
    ny: Row,
    nz: Row,
    j0: Mat33,
    det0: f64,
    weight: f64,
}

/// State of the last force evaluation.
#[derive(Clone, Debug)]
struct Evaluated {
    d: [[f64; 3]; SHAPES],
    d_dt: Vec<f64>,
}

/// Strain formulation of `SetStrainFormulation`, with the plasticity of the Hencky branch (`SetPlasticity`,
/// `SetPlasticityFormulation` and the parameters of the law). Chrono ignores the plasticity settings in the
/// Green-Lagrange branch, so this port has none there.
#[derive(Clone, Debug, PartialEq)]
pub enum Formulation {
    /// `StrainFormulation::GreenLagrange`.
    GreenLagrange,
    /// `StrainFormulation::Hencky`, elastic with `None`.
    Hencky(Option<HenckyPlasticity>),
}

/// Plastic state of one Gauss point: the hardening variable `alpha` (`m_Alpha_Plast`) and the inverse of the plastic
/// right Cauchy-Green tensor `(F_p^T F_p)^-1` (`m_CCPinv_Plast`, row-major).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlasticPoint {
    pub alpha: f64,
    pub ccp_inverse: [f64; 9],
}

impl Default for PlasticPoint {
    /// The stress-free state: `alpha = 0` and the identity.
    fn default() -> Self {
        Self {
            alpha: 0.,
            ccp_inverse: [1., 0., 0., 0., 1., 0., 0., 0., 1.],
        }
    }
}

/// Per Gauss point: the stress vector, the strain derivative, the volume factor and the updated plastic state.
struct PointResult {
    stress: [f64; 6],
    strain_d: Vec<[f64; N]>,
    factor: f64,
    plastic: Option<(PlasticPoint, Branch)>,
}

/// An element `ChElementHexaANCF_3813_9`.
#[derive(Clone, Debug)]
pub struct Hexa3813x9 {
    material: Material,
    formulation: Formulation,
    plastic: [PlasticPoint; 8],
    branches: [Branch; 8],
    alpha: f64,
    scaling: f64,
    d0: [[f64; 3]; SHAPES],
    points: Vec<Point>,
    mass: Vec<f64>,
    gravity: [f64; SHAPES],
    dimensions: [f64; 3],
    state: Option<Evaluated>,
}

fn coordinates(x: &[f64]) -> [[f64; 3]; SHAPES] {
    std::array::from_fn(|i| [x[3 * i], x[3 * i + 1], x[3 * i + 2]])
}

impl Hexa3813x9 {
    /// Create an element on the 33 reference coordinates `reference` (eight corners, then the three curvature
    /// vectors), the element dimensions, the material and the damping coefficient `alpha` (`SetAlphaDamp`).
    pub fn new(
        reference: &[f64],
        dimensions: [f64; 3],
        material: &Material,
        alpha: f64,
    ) -> Result<Self, Error> {
        if reference.len() != N
            || !reference.iter().all(|v| v.is_finite())
            || !dimensions.iter().all(|l| l.is_finite() && *l > 0.)
        {
            return Err(Error::InvalidGeometry);
        }
        if !(alpha.is_finite() && alpha >= 0.) || material.validate().is_err() {
            return Err(Error::InvalidMaterial);
        }
        let d0 = coordinates(reference);
        let scaling = dimensions[0] * dimensions[1] * dimensions[2] / 8.;
        let reference_point = |r: [f64; 4]| -> Result<(Point, Row), Error> {
            let (n, nx, ny, nz) = shape_functions(dimensions, r[0], r[1], r[2]);
            let (gx, gy, gz) = (
                row_times(&nx, &d0),
                row_times(&ny, &d0),
                row_times(&nz, &d0),
            );
            let det0 = triple(gx, gy, gz);
            if !(det0.is_finite() && det0 > 0.) {
                return Err(Error::InvalidGeometry);
            }
            let j0 = inverse_gradient(gx, gy, gz, det0);
            Ok((
                Point {
                    nx,
                    ny,
                    nz,
                    j0,
                    det0,
                    weight: r[3],
                },
                n,
            ))
        };
        let points = tensor_rule([2, 2, 2])?
            .into_iter()
            .map(|r| reference_point(r).map(|p| p.0))
            .collect::<Result<Vec<_>, _>>()?;
        let mut gravity = [0.; SHAPES];
        for r in tensor_rule([2, 2, 2])? {
            let (p, n) = reference_point(r)?;
            for i in 0..SHAPES {
                gravity[i] += p.weight * (p.det0 * scaling * n[i]);
            }
        }
        for g in &mut gravity {
            *g *= material.density;
        }
        let mut mass = vec![0.; N * N];
        for r in tensor_rule([3, 3, 3])? {
            let (p, n) = reference_point(r)?;
            let factor = p.det0 * scaling;
            for i in 0..SHAPES {
                for j in 0..SHAPES {
                    for c in 0..3 {
                        mass[(3 * i + c) * N + 3 * j + c] += p.weight * (factor * n[i] * n[j]);
                    }
                }
            }
        }
        for m in &mut mass {
            *m *= material.density;
        }
        Ok(Self {
            material: *material,
            formulation: Formulation::GreenLagrange,
            plastic: [PlasticPoint::default(); 8],
            branches: [Branch::Elastic; 8],
            alpha,
            scaling,
            d0,
            points,
            mass,
            gravity,
            dimensions,
            state: None,
        })
    }

    /// The element dimensions in m (`GetDimensions`).
    pub fn dimensions(&self) -> [f64; 3] {
        self.dimensions
    }

    /// Density in kg/m^3.
    pub fn density(&self) -> f64 {
        self.material.density
    }

    /// Select the strain formulation and the plasticity law. The plastic state returns to the stress-free state and
    /// a new force evaluation is needed before the next stiffness request.
    pub fn with_formulation(mut self, formulation: Formulation) -> Self {
        self.formulation = formulation;
        self.plastic = [PlasticPoint::default(); 8];
        self.branches = [Branch::Elastic; 8];
        self.state = None;
        self
    }

    pub fn formulation(&self) -> &Formulation {
        &self.formulation
    }

    /// The plastic state of the eight Gauss points, in the order of Chrono's integration loop (x outermost, z
    /// innermost).
    pub fn plastic_state(&self) -> &[PlasticPoint; 8] {
        &self.plastic
    }

    /// The return taken at each Gauss point by the last force evaluation (all elastic without plasticity).
    pub fn branches(&self) -> &[Branch; 8] {
        &self.branches
    }

    /// Replace the plastic state (`SetCCPInitial` and the hardening variables). Non-finite values are refused.
    pub fn set_plastic_state(&mut self, state: &[PlasticPoint; 8]) -> Result<(), Error> {
        if !state
            .iter()
            .all(|p| p.alpha.is_finite() && p.ccp_inverse.iter().all(|v| v.is_finite()))
        {
            return Err(Error::InvalidInput);
        }
        self.plastic = *state;
        Ok(())
    }

    /// The numbers that `SaveInternalState` writes: `m_Alpha_Plast` as an 8 x 1 matrix, then `m_CCPinv_Plast` as a
    /// 9 x 8 matrix, each preceded by its dimensions and stored column by column (84 values).
    pub fn checkpoint(&self) -> Vec<f64> {
        let mut out = vec![8., 1.];
        out.extend(self.plastic.iter().map(|p| p.alpha));
        out.extend([9., 8.]);
        for p in &self.plastic {
            out.extend(p.ccp_inverse);
        }
        out
    }

    /// Restore what [`Self::checkpoint`] wrote (`LoadInternalState`). A wrong size, wrong dimensions or a non-finite
    /// value leaves the state unchanged.
    pub fn restore(&mut self, data: &[f64]) -> Result<(), Error> {
        if data.len() != 84 || data[..2] != [8., 1.] || data[10..12] != [9., 8.] {
            return Err(Error::InvalidInput);
        }
        let state: [PlasticPoint; 8] = std::array::from_fn(|i| PlasticPoint {
            alpha: data[2 + i],
            ccp_inverse: std::array::from_fn(|k| data[12 + 9 * i + k]),
        });
        self.set_plastic_state(&state)
    }

    /// The mass matrix (row-major, 33 x 33).
    pub fn mass_matrix(&self) -> Vec<f64> {
        self.mass.clone()
    }

    /// Generalised gravity force for the acceleration `g` (`ComputeGravityForces`).
    pub fn gravity_forces(&self, g: [f64; 3]) -> Vec<f64> {
        (0..N).map(|k| self.gravity[k / 3] * g[k % 3]).collect()
    }

    /// The shape functions and their derivatives with respect to x, y and z at the normalised point.
    pub fn shape(&self, point: [f64; 3]) -> Result<(Row, Row, Row, Row), Error> {
        if !point.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        Ok(shape_functions(
            self.dimensions,
            point[0],
            point[1],
            point[2],
        ))
    }

    /// Generalised force of a force at the normalised point and the volume factor `det(J)` there (`ComputeNF`);
    /// the moment is not used.
    pub fn load(&self, point: [f64; 3], f: &[f64; 6]) -> Result<(Vec<f64>, f64), Error> {
        if !point.iter().chain(f).all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let (n, nx, ny, nz) = shape_functions(self.dimensions, point[0], point[1], point[2]);
        let det = triple(
            row_times(&nx, &self.d0),
            row_times(&ny, &self.d0),
            row_times(&nz, &self.d0),
        ) * (self.dimensions[0] * self.dimensions[1] * self.dimensions[2] / 8.);
        Ok(((0..N).map(|k| n[k / 3] * f[k % 3]).collect(), det))
    }

    /// Stress, strain derivative and volume factor of one Gauss point for the coordinates `d` and velocities `d_dt`.
    /// `jacobian` selects the integrand of the Jacobian, which differs from the force in the J2 law only.
    fn evaluate_point(
        &self,
        p: &Point,
        d: &[[f64; 3]; SHAPES],
        d_dt: &[f64],
        plastic: &PlasticPoint,
        jacobian: bool,
    ) -> Result<PointResult, Error> {
        let e_eps = self.coefficients();
        let plasticity = match &self.formulation {
            Formulation::GreenLagrange => {
                let (mut strain, strain_d, rate) = self.strain_terms(p, d, d_dt);
                for r in 0..6 {
                    strain[r] += rate[r] * self.alpha;
                }
                let stress = std::array::from_fn(|r| (0..6).map(|c| e_eps[r][c] * strain[c]).sum());
                return Ok(PointResult {
                    stress,
                    strain_d,
                    factor: p.det0 * self.scaling,
                    plastic: None,
                });
            }
            Formulation::Hencky(plasticity) => plasticity.as_ref(),
        };
        let (gx, gy, gz) = (
            row_times(&p.nx, d),
            row_times(&p.ny, d),
            row_times(&p.nz, d),
        );
        let det = triple(gx, gy, gz);
        let def_f: Mat33 = std::array::from_fn(|r| [gx[r], gy[r], gz[r]]);
        let ccp: Mat33 = if plasticity.is_some() {
            std::array::from_fn(|r| std::array::from_fn(|c| plastic.ccp_inverse[3 * r + c]))
        } else {
            [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
        };
        let betri = (Matrix(def_f) * Matrix(ccp) * Matrix(def_f).transpose()).0;
        let (values, vectors) =
            crate::eigen3::symmetric_eigen(betri).ok_or(Error::NumericalFailure)?;
        let column = |c: usize| [vectors[0][c], vectors[1][c], vectors[2][c]];
        // Chrono's order: e1 and e2 are the middle and the largest eigenvalue, e3 the smallest.
        let mm = [outer(column(1)), outer(column(2)), outer(column(0))];
        let log_strain = [
            0.5 * values[1].ln(),
            0.5 * values[2].ln(),
            0.5 * values[0].ln(),
        ];
        let fi = inverse3(&def_f).ok_or(Error::NumericalFailure)?;
        let strain_d = Self::hencky_strain_d(p, &fi);
        let row = |r: usize| {
            e_eps[r][0] * log_strain[0] + e_eps[r][1] * log_strain[1] + e_eps[r][3] * log_strain[2]
        };
        let mut principal = [row(0), row(1), row(3)];
        let mut updated = None;
        if let Some(law) = plasticity {
            let r = law
                .return_map(
                    self.material.young,
                    self.material.poisson,
                    log_strain,
                    principal,
                    plastic.alpha,
                )
                .map_err(|_| Error::NumericalFailure)?;
            if !(jacobian && matches!(law.law(), Law::J2)) {
                principal = r.stress;
            }
            let mut point = *plastic;
            if r.branch != Branch::Elastic {
                let lambda = r.log_strain.map(|l| (2.0 * l).exp());
                let beup: Mat33 = std::array::from_fn(|i| {
                    std::array::from_fn(|j| {
                        lambda[0] * mm[0][i][j] + lambda[1] * mm[1][i][j] + lambda[2] * mm[2][i][j]
                    })
                });
                let c = (Matrix(fi) * Matrix(beup) * Matrix(fi).transpose()).0;
                point = PlasticPoint {
                    alpha: r.alpha,
                    ccp_inverse: std::array::from_fn(|k| c[k / 3][k % 3]),
                };
            }
            updated = Some((point, r.branch));
        }
        let tau: Mat33 = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                principal[0] * mm[0][i][j] + principal[1] * mm[1][i][j] + principal[2] * mm[2][i][j]
            })
        });
        let rate: [f64; 6] =
            std::array::from_fn(|r| (0..N).map(|k| strain_d[r][k] * d_dt[k]).sum());
        let damp: [f64; 6] = std::array::from_fn(|r| {
            self.alpha * (0..6).map(|c| e_eps[r][c] * rate[c]).sum::<f64>()
        });
        let stress = [
            tau[0][0] + damp[0],
            tau[1][1] + damp[1],
            0.5 * (tau[1][0] + tau[0][1]) + damp[2],
            tau[2][2] + damp[3],
            0.5 * (tau[2][0] + tau[0][2]) + damp[4],
            0.5 * (tau[2][1] + tau[1][2]) + damp[5],
        ];
        Ok(PointResult {
            stress,
            strain_d,
            factor: det * self.scaling,
            plastic: updated,
        })
    }

    /// `ComputeStrainD_Brick9`: the derivative of the strain with respect to the coordinates in the Hencky branch,
    /// from the inverse deformation gradient `fi` and the inverse reference gradient `j0`.
    fn hencky_strain_d(p: &Point, fi: &Mat33) -> Vec<[f64; N]> {
        let m = |r: usize, c: usize| {
            fi[0][c] * p.j0[r][0] + fi[1][c] * p.j0[r][1] + fi[2][c] * p.j0[r][2]
        };
        let b: [Row; 3] = std::array::from_fn(|c| {
            let (tx, ty, tz) = (m(0, c), m(1, c), m(2, c));
            std::array::from_fn(|i| p.nx[i] * tx + p.ny[i] * ty + p.nz[i] * tz)
        });
        let mut strain_d = vec![[0.; N]; 6];
        for i in 0..SHAPES {
            strain_d[0][3 * i] = b[0][i];
            strain_d[1][3 * i + 1] = b[1][i];
            strain_d[2][3 * i] = b[1][i];
            strain_d[2][3 * i + 1] = b[0][i];
            strain_d[3][3 * i + 2] = b[2][i];
            strain_d[4][3 * i] = b[2][i];
            strain_d[4][3 * i + 2] = b[0][i];
            strain_d[5][3 * i + 1] = b[2][i];
            strain_d[5][3 * i + 2] = b[1][i];
        }
        strain_d
    }

    /// The matrix of elastic coefficients `E_eps` for the strain order `(xx, yy, xy, zz, xz, yz)`.
    fn coefficients(&self) -> [[f64; 6]; 6] {
        let (e, nu) = (self.material.young, self.material.poisson);
        let c1 = e * nu / ((1. + nu) * (1. - 2. * nu));
        let c2 = e / (2. * (1. + nu));
        let mut m = [[0.; 6]; 6];
        for i in [0, 1, 3] {
            m[i][i] = c1 + 2. * c2;
            for j in [0, 1, 3] {
                if i != j {
                    m[i][j] = c1;
                }
            }
        }
        for i in [2, 4, 5] {
            m[i][i] = c2;
        }
        m
    }

    /// Strain of the Green-Lagrange formulation (without damping), its derivative `strainD` (6 x 33) with respect to
    /// the coordinates and the rate `DEPS`.
    fn strain_terms(
        &self,
        p: &Point,
        d: &[[f64; 3]; SHAPES],
        d_dt: &[f64],
    ) -> ([f64; 6], Vec<[f64; N]>, [f64; 6]) {
        let mut dd = [[0.; SHAPES]; SHAPES];
        let mut d0d0 = [[0.; SHAPES]; SHAPES];
        for i in 0..SHAPES {
            for j in 0..SHAPES {
                dd[i][j] = (0..3).map(|c| d[i][c] * d[j][c]).sum();
                d0d0[i][j] = (0..3).map(|c| self.d0[i][c] * self.d0[j][c]).sum();
            }
        }
        let quad = |a: &Row, b: &Row, m: &[[f64; SHAPES]; SHAPES]| -> f64 {
            (0..SHAPES)
                .map(|i| a[i] * (0..SHAPES).map(|j| m[i][j] * b[j]).sum::<f64>())
                .sum()
        };
        let strain = [
            0.5 * (quad(&p.nx, &p.nx, &dd) - quad(&p.nx, &p.nx, &d0d0)),
            0.5 * (quad(&p.ny, &p.ny, &dd) - quad(&p.ny, &p.ny, &d0d0)),
            quad(&p.nx, &p.ny, &dd) - quad(&p.nx, &p.ny, &d0d0),
            0.5 * (quad(&p.nz, &p.nz, &dd) - quad(&p.nz, &p.nz, &d0d0)),
            quad(&p.nx, &p.nz, &dd) - quad(&p.nx, &p.nz, &d0d0),
            quad(&p.ny, &p.nz, &dd) - quad(&p.ny, &p.nz, &d0d0),
        ];
        let (gx, gy, gz) = (
            row_times(&p.nx, d),
            row_times(&p.ny, d),
            row_times(&p.nz, d),
        );
        let mut strain_d = vec![[0.; N]; 6];
        for i in 0..SHAPES {
            for j in 0..3 {
                let k = 3 * i + j;
                strain_d[0][k] = gx[j] * p.nx[i];
                strain_d[1][k] = gy[j] * p.ny[i];
                strain_d[2][k] = gy[j] * p.nx[i] + gx[j] * p.ny[i];
                strain_d[3][k] = gz[j] * p.nz[i];
                strain_d[4][k] = gz[j] * p.nx[i] + gx[j] * p.nz[i];
                strain_d[5][k] = gz[j] * p.ny[i] + gy[j] * p.nz[i];
            }
        }
        let rate: [f64; 6] =
            std::array::from_fn(|r| (0..N).map(|k| strain_d[r][k] * d_dt[k]).sum());
        (strain, strain_d, rate)
    }
}

impl Element for Hexa3813x9 {
    fn internal_state(&self) -> Vec<f64> {
        self.checkpoint()
    }

    fn load_internal_state(&mut self, block: &[f64]) -> Result<(), Error> {
        self.restore(block)
    }

    fn node_count(&self) -> usize {
        9
    }

    fn node_dofs(&self) -> usize {
        3
    }

    fn slot_has_position(&self, slot: usize) -> bool {
        slot < 8
    }

    fn surface_element(&self, ids: &[usize]) -> SurfaceElement {
        ids.first_chunk()
            .map_or(SurfaceElement::Other, |n| SurfaceElement::Hexahedron(*n))
    }

    fn reports_nodal_mass(&self) -> bool {
        false
    }

    fn slot_dofs(&self, slot: usize) -> usize {
        if slot < 8 {
            3
        } else {
            9
        }
    }

    /// Internal forces `Fi` for the coordinates `x` and velocities `v` (33 each). Keeps the state for `krm` and,
    /// with plasticity, stores the plastic state of the return mapping; on failure nothing changes.
    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        if x.len() != N || v.len() != N || !x.iter().chain(v).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let d = coordinates(x);
        let mut result = vec![0.; N];
        let mut plastic = self.plastic;
        let mut branches = [Branch::Elastic; 8];
        for (n, p) in self.points.iter().enumerate() {
            let r = self.evaluate_point(p, &d, v, &self.plastic[n], false)?;
            for k in 0..N {
                let g: f64 = (0..6).map(|q| r.strain_d[q][k] * r.stress[q]).sum();
                result[k] += p.weight * (r.factor * g);
            }
            if let Some((point, branch)) = r.plastic {
                plastic[n] = point;
                branches[n] = branch;
            }
        }
        let fi: Vec<f64> = result.iter().map(|r| -r).collect();
        if !fi.iter().all(|a| a.is_finite())
            || !plastic
                .iter()
                .all(|p| p.alpha.is_finite() && p.ccp_inverse.iter().all(|c| c.is_finite()))
        {
            return Err(Error::NumericalFailure);
        }
        self.plastic = plastic;
        self.branches = branches;
        self.state = Some(Evaluated {
            d,
            d_dt: v.to_vec(),
        });
        Ok(fi)
    }

    /// `Kfactor K + Rfactor R + Mfactor M` for the state of the last force evaluation, row-major.
    fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        if ![k, r, m].iter().all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let first = k + r * self.alpha;
        let mut h: Vec<f64> = self.mass.iter().map(|v| m * v).collect();
        if k == 0. && first == 0. {
            return Ok(h);
        }
        let state = self.state.as_ref().ok_or(Error::NotEvaluated)?;
        let e_eps = self.coefficients();
        for (n, p) in self.points.iter().enumerate() {
            let pr = self.evaluate_point(p, &state.d, &state.d_dt, &self.plastic[n], true)?;
            let (stress, strain_d) = (pr.stress, &pr.strain_d);
            let sigma = [
                [stress[0], stress[2], stress[4]],
                [stress[2], stress[1], stress[5]],
                [stress[4], stress[5], stress[3]],
            ];
            // G_d maps the coordinates to the nine entries of the displacement gradient in the reference frame.
            let gd: [[f64; 3]; SHAPES] = std::array::from_fn(|i| {
                std::array::from_fn(|c| {
                    p.j0[0][c] * p.nx[i] + p.j0[1][c] * p.ny[i] + p.j0[2][c] * p.nz[i]
                })
            });
            let es: Vec<[f64; N]> = (0..6)
                .map(|q| {
                    std::array::from_fn(|col| (0..6).map(|c| e_eps[q][c] * strain_d[c][col]).sum())
                })
                .collect();
            let factor = pr.factor;
            for a in 0..N {
                for b in 0..N {
                    let kte1: f64 = (0..6).map(|q| strain_d[q][a] * es[q][b]).sum();
                    let kte2 = if a % 3 == b % 3 {
                        let (i, j) = (a / 3, b / 3);
                        (0..3)
                            .map(|s| {
                                (0..3)
                                    .map(|t| gd[i][s] * sigma[s][t] * gd[j][t])
                                    .sum::<f64>()
                            })
                            .sum()
                    } else {
                        0.
                    };
                    h[a * N + b] += p.weight * ((kte1 * first + kte2 * k) * factor);
                }
            }
        }
        if h.iter().all(|a| a.is_finite()) {
            Ok(h)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error> {
        Ok(Hexa3813x9::gravity_forces(self, g))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const L: [f64; 3] = [0.4, 0.2, 0.1];

    fn corners() -> [[f64; 3]; 8] {
        [
            [0., 0., 0.],
            [L[0], 0., 0.],
            [L[0], L[1], 0.],
            [0., L[1], 0.],
            [0., 0., L[2]],
            [L[0], 0., L[2]],
            [L[0], L[1], L[2]],
            [0., L[1], L[2]],
        ]
    }

    fn reference() -> Vec<f64> {
        let mut x: Vec<f64> = corners().concat();
        x.extend([0.; 9]);
        x
    }

    fn element(alpha: f64) -> Hexa3813x9 {
        let m = Material::new(2.0e7, 0.3, 1200.).unwrap();
        Hexa3813x9::new(&reference(), L, &m, alpha).unwrap()
    }

    #[test]
    fn the_corner_shape_functions_are_a_partition_of_unity() {
        for p in [[0.3, -0.7, 0.9], [-1., 1., -1.], [0., 0., 0.]] {
            let (n, nx, ny, nz) = shape_functions(L, p[0], p[1], p[2]);
            assert!((n[..8].iter().sum::<f64>() - 1.).abs() < 1e-14);
            for d in [nx, ny, nz] {
                assert!(d[..8].iter().sum::<f64>().abs() < 1e-13);
            }
        }
    }

    #[test]
    fn a_rigid_motion_produces_no_force() {
        let mut e = element(0.);
        let (c, s) = (0.6f64.cos(), 0.6f64.sin());
        let mut x = vec![];
        for p in corners() {
            x.extend([
                c * p[0] - s * p[1] + 1.,
                s * p[0] + c * p[1] - 2.,
                p[2] + 0.5,
            ]);
        }
        x.extend([0.; 9]);
        let f = e.internal_forces(&x, &[0.; 33]).unwrap();
        // The Green-Lagrange strain is a difference of products of coordinates, so a translation of the
        // whole element leaves a rounding error of about 1e-14 in the strain: compare with the force
        // of a strain of 1e-12.
        let tolerance = 1e-12 * 2.0e7 * L[0] * L[1] * L[2] / L[2];
        assert!(f.iter().all(|v| v.abs() < tolerance), "{f:?}");
    }

    #[test]
    fn the_internal_forces_balance_and_the_stiffness_is_their_derivative() {
        let mut e = element(0.);
        let mut x = reference();
        // A smooth, non-uniform state with curvature coordinates.
        for (i, v) in x.iter_mut().enumerate() {
            *v += 0.01 * ((i as f64 * 1.7).sin())
                + if i >= 24 { 0.02 * (i as f64).cos() } else { 0. };
        }
        let zero = [0.; 33];
        let f = e.internal_forces(&x, &zero).unwrap();
        for c in 0..3 {
            let sum: f64 = (0..8).map(|i| f[3 * i + c]).sum();
            assert!(
                sum.abs() < 1e-8 * f.iter().fold(1f64, |m, v| m.max(v.abs())),
                "{c}: {sum}"
            );
        }
        let k = e.krm(1., 0., 0.).unwrap();
        let top = k.iter().fold(0f64, |m, v| m.max(v.abs()));
        let h = 1e-6;
        let mut worst = 0f64;
        for col in 0..33 {
            let (mut a, mut b) = (x.clone(), x.clone());
            a[col] += h;
            b[col] -= h;
            let fa = e.internal_forces(&a, &zero).unwrap();
            let fb = e.internal_forces(&b, &zero).unwrap();
            for row in 0..33 {
                let fd = (fa[row] - fb[row]) / (2. * h);
                // The Jacobian is the derivative of the stress force, the negative of the force.
                worst = worst.max((k[row * 33 + col] + fd).abs());
            }
        }
        assert!(worst < 1e-5 * top, "worst {worst} against {top}");
    }

    #[test]
    fn a_uniform_stretch_loads_the_end_face_with_the_analytic_force() {
        let (young, nu, lambda) = (2.0e7, 0.3, 1.05);
        let mut e = element(0.);
        let mut x: Vec<f64> = corners()
            .iter()
            .flat_map(|p| [lambda * p[0], p[1], p[2]])
            .collect();
        x.extend([0.; 9]);
        let f = e.internal_forces(&x, &[0.; 33]).unwrap();
        // Constrained stretch: S_xx = (lambda_L + 2 mu) E_xx with E_xx = (lambda^2 - 1) / 2; the first
        // Piola-Kirchhoff stress is lambda S_xx and the end face of the reference has the area L_y L_z.
        let c1 = young * nu / ((1. + nu) * (1. - 2. * nu));
        let mu = young / (2. * (1. + nu));
        let s = (c1 + 2. * mu) * 0.5 * (lambda * lambda - 1.);
        let end: f64 = [1, 2, 5, 6].iter().map(|&i| f[3 * i]).sum();
        let want = -lambda * s * L[1] * L[2];
        assert!(
            (end - want).abs() < 1e-9 * want.abs(),
            "{end} against {want}"
        );
    }

    #[test]
    fn the_mass_matrix_has_the_total_mass_and_gravity_the_weight() {
        let e = element(0.);
        let m = e.mass_matrix();
        let corner_x: f64 = (0..8)
            .flat_map(|i| (0..8).map(move |j| (i, j)))
            .map(|(i, j)| m[(3 * i) * 33 + 3 * j])
            .sum();
        let volume = L[0] * L[1] * L[2];
        // The mass of the corner block is the total mass minus what the bubble shape functions carry.
        assert!(corner_x < 1200. * volume && corner_x > 0.8 * 1200. * volume);
        let g = e.gravity_forces([0., 0., -9.81]);
        let weight: f64 = (0..8).map(|i| g[3 * i + 2]).sum();
        assert!(
            (weight + 1200. * volume * 9.81).abs() < 1e-9 * 1200. * volume * 9.81,
            "{weight}"
        );
        assert!(g
            .iter()
            .enumerate()
            .all(|(i, v)| i % 3 == 2 || v.abs() < 1e-12));
    }

    #[test]
    fn the_stiffness_needs_a_state_and_bad_input_is_refused() {
        let mut e = element(0.01);
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        assert!(e.krm(0., 0., 1.).is_ok());
        let mut bad = reference();
        bad[4] = f64::NAN;
        assert_eq!(e.internal_forces(&bad, &[0.; 33]), Err(Error::InvalidInput));
        assert_eq!(
            e.internal_forces(&reference()[..30], &[0.; 33]),
            Err(Error::InvalidInput)
        );
        let m = Material::new(2.0e7, 0.3, 1200.).unwrap();
        assert!(Hexa3813x9::new(&reference(), [0., 1., 1.], &m, 0.).is_err());
        assert!(Hexa3813x9::new(&reference(), L, &m, -1.).is_err());
        assert!(Hexa3813x9::new(&reference()[..30], L, &m, 0.).is_err());
    }

    #[test]
    fn a_mixed_mesh_checks_the_size_of_every_node() {
        let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
        let x = reference();
        let ids: Vec<usize> = (0..8)
            .map(|i| {
                mesh.add_node(&x[3 * i..3 * i + 3], &[0.; 3], i < 4)
                    .unwrap()
            })
            .collect();
        let short = mesh.add_node(&x[24..27], &[0.; 3], true).unwrap();
        let full = mesh.add_node(&x[24..33], &[0.; 9], false).unwrap();
        // A node of any size can exist in a mixed mesh, but an element accepts only the sizes of its slots.
        let odd = mesh.add_node(&x[24..30], &[0.; 6], true).unwrap();
        assert!(mesh.set_velocity(full, &[0.; 3]).is_err());
        assert!(mesh.set_velocity(short, &[0.; 3]).is_ok());
        let mut nodes = ids.clone();
        nodes.push(short);
        assert!(mesh.add_element(&nodes, element(0.)).is_err());
        nodes[8] = odd;
        assert!(mesh.add_element(&nodes, element(0.)).is_err());
        nodes[8] = full;
        assert!(mesh.add_element(&nodes, element(0.)).is_ok());
        mesh.solve_static_linear().unwrap();
    }

    /// The mass and its center come from the corners: the coordinates of the central node are curvatures, not a position.
    /// The compiled mesh counts no mass, as the element does not override `ComputeNodalMass`.
    #[test]
    fn the_mass_properties_leave_the_curvature_node_out() {
        let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
        let x = reference();
        let mut nodes: Vec<usize> = (0..8)
            .map(|i| {
                mesh.add_node(&x[3 * i..3 * i + 3], &[0.; 3], false)
                    .unwrap()
            })
            .collect();
        nodes.push(mesh.add_node(&[7.; 9], &[0.; 9], false).unwrap());
        let e = Hexa3813x9::new(&x, L, &Material::new(2.0e7, 0.3, 1200.).unwrap(), 0.).unwrap();
        mesh.add_element(&nodes, e).unwrap();
        let p = mesh.mass_properties().unwrap();
        let mass = 1200. * L[0] * L[1] * L[2];
        assert!((p.mass - mass).abs() < 1e-9 * mass, "{} {mass}", p.mass);
        for (j, c) in p.center.iter().enumerate() {
            let middle = (0..8).map(|i| x[3 * i + j]).sum::<f64>() / 8.;
            assert!((c - middle).abs() < 1e-9, "{c} {middle}");
        }
        mesh.set_compiled_quirks(true);
        assert_eq!(mesh.mass_properties().unwrap().mass, 0.);
        // NO_ACCUMULATOR of ChMesh.
        let slots = mesh.add_accumulators().unwrap();
        assert_eq!(slots, [vec![Some(0); 8], vec![None]].concat());
    }

    /// A brick that is clamped at its face x = 0 sags as a beam of constant curvature: the element cannot hold
    /// the parabolic moment of the weight, so its curvature is the mean w L^2 / (6 E I) and the tip sinks by
    /// w L^4 / (12 E I), plus the shear part w L^2 / (2 G A).
    #[test]
    fn a_clamped_brick_sags_under_its_weight() {
        let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
        let x = reference();
        let mut nodes: Vec<usize> = (0..8)
            .map(|i| {
                mesh.add_node(&x[3 * i..3 * i + 3], &[0.; 3], [0, 3, 4, 7].contains(&i))
                    .unwrap()
            })
            .collect();
        nodes.push(mesh.add_node(&x[24..33], &[0.; 9], false).unwrap());
        mesh.add_element(&nodes, element(0.)).unwrap();
        mesh.solve_static_linear().unwrap();
        let (young, shear, weight) = (2.0e7, 2.0e7 / 2.6, 1200. * 9.81);
        let want =
            weight * L[0].powi(4) / (young * L[2] * L[2]) + weight * L[0] * L[0] / (2. * shear);
        for i in [1, 2, 5, 6] {
            let sag = x[3 * i + 2] - mesh.node(nodes[i]).unwrap().0[2];
            assert!(
                (sag - want).abs() < 0.05 * want,
                "node {i}: {sag} against {want}"
            );
        }
    }

    /// A cantilever of ten bricks under a tip load against Timoshenko beam theory. With Poisson's ratio zero the
    /// clamp adds no transverse constraint, and the quadratic bubbles of the central node let each brick bend. The
    /// tolerance of 2 % of the tip deflection is set before the comparison; it covers the shear-lag of the clamped
    /// face and of the loaded corners, which beam theory ignores.
    #[test]
    fn a_cantilever_under_a_tip_load_follows_beam_theory() {
        let (length, b, h, young, load, count) = (1.0, 0.1, 0.1, 2.0e9, 1.0e3, 10);
        let a = length / count as f64;
        let m = Material::new(young, 0., 0.).unwrap();
        for formulation in [Formulation::GreenLagrange, Formulation::Hencky(None)] {
            let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
            // Four nodes per cross-section at x = i a: (y, z) = (0, 0), (b, 0), (b, h), (0, h).
            let section = |i: usize| -> [[f64; 3]; 4] {
                let x = i as f64 * a;
                [[x, 0., 0.], [x, b, 0.], [x, b, h], [x, 0., h]]
            };
            let mut ids = vec![];
            for i in 0..=count {
                let row: Vec<usize> = section(i)
                    .iter()
                    .map(|p| mesh.add_node(p, &[0.; 3], i == 0).unwrap())
                    .collect();
                ids.push(row);
            }
            for row in &ids[count] {
                mesh.set_force(*row, [0., 0., -load / 4.]).unwrap();
            }
            for i in 0..count {
                let (l, r) = (&ids[i], &ids[i + 1]);
                // Corners A..D at z = 0 counter-clockwise, then E..H above them.
                let corners = [l[0], r[0], r[1], l[1], l[3], r[3], r[2], l[2]];
                let mut nodes = corners.to_vec();
                nodes.push(mesh.add_node(&[0.; 9], &[0.; 9], false).unwrap());
                let reference = mesh.gather(&nodes).unwrap();
                let e = Hexa3813x9::new(&reference, [a, b, h], &m, 0.)
                    .unwrap()
                    .with_formulation(formulation.clone());
                mesh.add_element(&nodes, e).unwrap();
            }
            mesh.solve_static_linear().unwrap();
            let inertia = b * h.powi(3) / 12.;
            let shear = young / 2.;
            let want = load * length.powi(3) / (3. * young * inertia)
                + load * length / (5. / 6. * shear * b * h);
            let deflection: f64 = ids[count]
                .iter()
                .zip(section(count))
                .map(|(&n, p)| p[2] - mesh.node(n).unwrap().0[2])
                .sum::<f64>()
                / 4.;
            assert!(
                (deflection - want).abs() < 0.02 * want,
                "{formulation:?}: tip deflection {deflection} against {want}"
            );
        }
    }
}
