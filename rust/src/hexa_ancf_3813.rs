//! Eight-node brick `ChElementHexaANCF_3813` with enhanced assumed strain (EAS): trilinear shape
//! functions, three coordinates per node (24 coordinates), the isotropic material
//! [`crate::hexa::Material`] (`ChContinuumElastic`) and an optional Mooney-Rivlin law.
//!
//! Units: metres, kilograms, seconds, pascals. The nodes A, B, C, D (bottom layer) and E, F, G, H
//! (top layer above them) are numbered counter-clockwise; the element lengths `lengthX`, `lengthY` and
//! `lengthZ` scale the derivatives of the shape functions (`SetInertFlexVec`). The strain and stress vectors
//! of this element are ordered `(xx, yy, xy, zz, xz, yz)` with the engineering shear strains, as in Chrono.
//!
//! The compatible strain is the Green-Lagrange strain in the frame of the reference configuration at each
//! Gauss point (the matrix `beta` rotates it onto the tangent frame), and nine enhanced parameters `alpha` add
//! the strain `G alpha` with `G = T0 M detJ0C / detJ0` (`M` is the basis of the enhanced modes, `T0` the
//! transformation at the element centre). The internal forces solve `H(alpha) = 0` for `alpha` with a
//! Newton iteration that starts at the parameters of the previous call (`m_stock_alpha_EAS`) and ends when
//! `|H| < 1e-5`; the Jacobian `K = K_TE - G_d^T K_alpha^-1 G_d` is the one of the last call. The stored
//! parameters are the state of the element: [`Hexa3813::eas_parameters`] reads them and
//! [`Hexa3813::set_eas_parameters`] writes them. The stiffness comes from 2 x 2 x 2 Gauss points for the
//! internal forces, the mass matrix and the gravity force.
//!
//! Before the first force evaluation the stiffness of Chrono is uninitialised memory: the port returns the mass part
//! when the stiffness factor `k + r beta` is zero and [`Error::NotEvaluated`] otherwise.
//!
//! The internal forces do not depend on the velocities. The damping matrix is `R = beta K` with the
//! stiffness-proportional Rayleigh coefficient of the material.
//!
//! Chrono behaviour that this port changes or keeps:
//! - `m_stock_alpha_EAS` is never initialised in the C++ class, so the first force evaluation reads whatever
//!   the memory holds. The port starts from zero.
//! - The `while (fail == 1)` loop of `ComputeInternalForces` (`ChElementHexaANCF_3813.cpp:1277`) never ends when
//!   `|H|` is not a number or does not fall below the threshold. The port stops after 100 iterations and
//!   returns [`Error::NumericalFailure`]; the state is unchanged.
//! - A material with the Poisson ratio 0.5 divides by zero in the elastic coefficient `E (1 - v) / ((1 + v) (1 - 2 v))`
//!   (`:230`); the port refuses it.
//! - The row of the strain derivative that belongs to `zz` uses `strainD_til(5)` where the other rows use
//!   `strainD_til(5, ii)` (`:398`): in Chrono's row-major storage this reads the entry in row 0, column 5 for every
//!   column. The port keeps this as compiled, so the internal forces of an element whose reference frame is not
//!   aligned with its parametric directions differ from the derivative of the strain energy.
//! - The Mooney-Rivlin penalty uses the fixed Poisson ratio 0.49 for its bulk modulus, not the one of the material
//!   (`:482`), and the tangent of the stress comes from forward differences with the step `1e-6`.
//! - The branches that Chrono disables with constants (`use_numerical_differentiation`, `m_flag_HE == NUMERICAL`) are
//!   not ported.
//! - `ComputeNF` uses only the three force components of its argument.
#![allow(clippy::needless_range_loop)]

use crate::ancf_core::solid::tensor_rule;
pub use crate::ancf_core::Error;
use crate::ancf_core::{invert, solve_dense, Element};
use crate::fea::contact::mesh_surface::SurfaceElement;
pub use crate::hexa::Material;

/// Dense mesh of `ChElementHexaANCF_3813` elements (three coordinates per node).
pub type Mesh = crate::ancf_core::Mesh<Hexa3813>;

/// Largest number of enhanced-parameter iterations of one force evaluation.
const MAX_ITERATIONS: usize = 100;
/// The iteration ends when the norm of the enhanced-strain residual falls below this value.
const RESIDUAL_TOLERANCE: f64 = 1e-5;
/// Forward-difference step of the Mooney-Rivlin tangent.
const DIFFERENCE_STEP: f64 = 1e-6;
/// Poisson ratio that the Mooney-Rivlin penalty assumes.
const PENALTY_POISSON: f64 = 0.49;

type Mat3 = [[f64; 3]; 3];
type Nodes = [[f64; 3]; 8];

/// Stress law of the element.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Law {
    /// Linear elastic isotropic material of the [`Material`].
    LinearElastic,
    /// Mooney-Rivlin material with the coefficients `c1` (`C10`) and `c2` (`C01`) in pascals
    /// (`SetMooneyRivlin(true)` and `SetMRCoefficients`).
    MooneyRivlin {
        /// First coefficient.
        c1: f64,
        /// Second coefficient.
        c2: f64,
    },
}

/// Shape functions and their derivatives with respect to the physical element coordinates at the
/// normalised point `(x, y, z)`: `(N, N_x, N_y, N_z)`.
pub fn shape_functions(
    lengths: [f64; 3],
    x: f64,
    y: f64,
    z: f64,
) -> ([f64; 8], [f64; 8], [f64; 8], [f64; 8]) {
    let sx = [-1., 1., 1., -1., -1., 1., 1., -1.];
    let sy = [-1., -1., 1., 1., -1., -1., 1., 1.];
    let sz = [-1., -1., -1., -1., 1., 1., 1., 1.];
    let (mut n, mut nx, mut ny, mut nz) = ([0.; 8], [0.; 8], [0.; 8], [0.; 8]);
    for i in 0..8 {
        let (fx, fy, fz) = (1. + sx[i] * x, 1. + sy[i] * y, 1. + sz[i] * z);
        n[i] = 0.125 * fx * fy * fz;
        nx[i] = 2. / lengths[0] * 0.125 * sx[i] * fy * fz;
        ny[i] = 2. / lengths[1] * 0.125 * fx * sy[i] * fz;
        nz[i] = 2. / lengths[2] * 0.125 * fx * fy * sz[i];
    }
    (n, nx, ny, nz)
}

fn determinant(m: &Mat3) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// The matrix `[N_x, N_y, N_z]^T d` of the position gradient for the nodal positions `d`.
fn gradient(d: &Nodes, nx: &[f64; 8], ny: &[f64; 8], nz: &[f64; 8]) -> Mat3 {
    let mut m = [[0.; 3]; 3];
    for r in 0..3 {
        for i in 0..8 {
            m[r][0] += d[i][r] * nx[i];
            m[r][1] += d[i][r] * ny[i];
            m[r][2] += d[i][r] * nz[i];
        }
    }
    m
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The determinant, the inverse and the nine entries `beta` of the reference gradient `rd0`.
fn frame(rd0: &Mat3) -> Result<(f64, Mat3, [f64; 9]), Error> {
    let det = determinant(rd0);
    let j0 = invert(rd0).ok_or(Error::InvalidGeometry)?;
    let col = |c: usize| [rd0[0][c], rd0[1][c], rd0[2][c]];
    let (g1, g2) = (col(0), col(1));
    let g12 = cross(g1, g2);
    let l1 = (g1[0] * g1[0] + g1[1] * g1[1] + g1[2] * g1[2]).sqrt();
    let l3 = (g12[0] * g12[0] + g12[1] * g12[1] + g12[2] * g12[2]).sqrt();
    let a1 = g1.map(|v| v / l1);
    let a3 = g12.map(|v| v / l3);
    let a2 = cross(a3, a1);
    // The direction angle of the orthotropy is zero: the three axes are the tangent frame.
    let axes = [a1, a2, a3];
    let mut beta = [0.; 9];
    for row in 0..3 {
        let j = [j0[row][0], j0[row][1], j0[row][2]];
        for (k, a) in axes.iter().enumerate() {
            beta[3 * row + k] = dot(*a, j);
        }
    }
    if !(det.is_finite() && det > 0. && beta.iter().all(|b| b.is_finite())) {
        return Err(Error::InvalidGeometry);
    }
    Ok((det, j0, beta))
}

/// The transformation `T0` of the strain order `(xx, yy, xy, zz, xz, yz)` by the entries `b` of `beta`.
fn transformation(b: &[f64; 9]) -> [[f64; 6]; 6] {
    let mut t = [[0.; 6]; 6];
    let columns = [
        [
            b[0] * b[0],
            b[1] * b[1],
            2. * b[0] * b[1],
            b[2] * b[2],
            2. * b[0] * b[2],
            2. * b[1] * b[2],
        ],
        [
            b[3] * b[3],
            b[4] * b[4],
            2. * b[3] * b[4],
            b[5] * b[5],
            2. * b[3] * b[5],
            2. * b[4] * b[5],
        ],
        [
            b[0] * b[3],
            b[1] * b[4],
            b[0] * b[4] + b[1] * b[3],
            b[2] * b[5],
            b[0] * b[5] + b[2] * b[3],
            b[2] * b[4] + b[1] * b[5],
        ],
        [
            b[6] * b[6],
            b[7] * b[7],
            2. * b[6] * b[7],
            b[8] * b[8],
            2. * b[6] * b[8],
            2. * b[7] * b[8],
        ],
        [
            b[0] * b[6],
            b[1] * b[7],
            b[0] * b[7] + b[6] * b[1],
            b[2] * b[8],
            b[0] * b[8] + b[2] * b[6],
            b[1] * b[8] + b[2] * b[7],
        ],
        [
            b[3] * b[6],
            b[4] * b[7],
            b[3] * b[7] + b[4] * b[6],
            b[5] * b[8],
            b[3] * b[8] + b[6] * b[5],
            b[4] * b[8] + b[5] * b[7],
        ],
    ];
    for (c, column) in columns.iter().enumerate() {
        for (r, v) in column.iter().enumerate() {
            t[r][c] = *v;
        }
    }
    t
}

/// The basis `M` of the enhanced modes.
fn basis(x: f64, y: f64, z: f64) -> [[f64; 9]; 6] {
    let mut m = [[0.; 9]; 6];
    m[0][0] = x;
    m[1][1] = y;
    m[2][2] = x;
    m[2][3] = y;
    m[3][4] = z;
    m[4][5] = x;
    m[4][6] = z;
    m[5][7] = y;
    m[5][8] = z;
    m
}

/// The strain `t` of the parametric frame rotated by `beta`, in the order `(xx, yy, xy, zz, xz, yz)`.
/// `last3` is the value of the sixth term of the `zz` row.
fn rotate(t: &[f64; 6], b: &[f64; 9], last3: f64) -> [f64; 6] {
    [
        t[0] * b[0] * b[0]
            + t[1] * b[3] * b[3]
            + t[2] * b[0] * b[3]
            + t[3] * b[6] * b[6]
            + t[4] * b[0] * b[6]
            + t[5] * b[3] * b[6],
        t[0] * b[1] * b[1]
            + t[1] * b[4] * b[4]
            + t[2] * b[1] * b[4]
            + t[3] * b[7] * b[7]
            + t[4] * b[1] * b[7]
            + t[5] * b[4] * b[7],
        t[0] * 2. * b[0] * b[1]
            + t[1] * 2. * b[3] * b[4]
            + t[2] * (b[1] * b[3] + b[0] * b[4])
            + t[3] * 2. * b[6] * b[7]
            + t[4] * (b[1] * b[6] + b[0] * b[7])
            + t[5] * (b[4] * b[6] + b[3] * b[7]),
        t[0] * b[2] * b[2]
            + t[1] * b[5] * b[5]
            + t[2] * b[2] * b[5]
            + t[3] * b[8] * b[8]
            + t[4] * b[2] * b[8]
            + last3 * b[5] * b[8],
        t[0] * 2. * b[0] * b[2]
            + t[1] * 2. * b[3] * b[5]
            + t[2] * (b[2] * b[3] + b[0] * b[5])
            + t[3] * 2. * b[6] * b[8]
            + t[4] * (b[2] * b[6] + b[0] * b[8])
            + t[5] * (b[5] * b[6] + b[3] * b[8]),
        t[0] * 2. * b[1] * b[2]
            + t[1] * 2. * b[4] * b[5]
            + t[2] * (b[2] * b[4] + b[1] * b[5])
            + t[3] * 2. * b[7] * b[8]
            + t[4] * (b[2] * b[7] + b[1] * b[8])
            + t[5] * (b[5] * b[7] + b[4] * b[8]),
    ]
}

/// The linear elastic coefficients `E_eps` of Chrono for the strain order `(xx, yy, xy, zz, xz, yz)`.
fn linear_coefficients(young: f64, poisson: f64) -> [[f64; 6]; 6] {
    let (e, v) = (young, poisson);
    let dd = e * (1. - v) / ((1. + v) * (1. - 2. * v));
    let c = v / (1. - v);
    let s = (1. - 2. * v) / (2. * (1. - v));
    let mut m = [[0.; 6]; 6];
    for i in 0..6 {
        m[i][i] = 1.;
    }
    m[0][1] = c;
    m[0][3] = c;
    m[1][0] = c;
    m[1][3] = c;
    m[2][2] = s;
    m[3][0] = c;
    m[3][1] = c;
    m[4][4] = s;
    m[5][5] = s;
    for row in &mut m {
        for v in row {
            *v *= dd;
        }
    }
    m
}

/// The second Piola-Kirchhoff stress of the Mooney-Rivlin law (with Chrono's penalty) for the strain `s`,
/// in the order `(xx, yy, xy, zz, xz, yz)`.
fn mooney_stress(s: &[f64; 6], c1: f64, c2: f64) -> [f64; 6] {
    let cg = [
        [2. * s[0] + 1., s[2], s[4]],
        [s[2], 2. * s[1] + 1., s[5]],
        [s[4], s[5], 2. * s[3] + 1.],
    ];
    let inv = invert(&cg).unwrap_or([[f64::NAN; 3]; 3]);
    let i1 = cg[0][0] + cg[1][1] + cg[2][2];
    let squares: f64 = cg.iter().flatten().map(|v| v * v).sum();
    let i2 = 0.5 * (i1 * i1 - squares);
    let i3 = determinant(&cg);
    let cbrt_inv = 1. / i3.cbrt();
    let j = i3.sqrt();
    let c3 = 2. * (c1 + c2) / (1. - 2. * PENALTY_POISSON);
    let third = 1. / 3.;
    let two_thirds = 2. / 3.;
    let mut str = [[0.; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            let id = f64::from(u8::from(r == c));
            let i1pc = (id - inv[r][c] * third * i1) * cbrt_inv;
            let i2pc = ((id * i1 - cg[r][c]) - inv[r][c] * two_thirds * i2) * cbrt_inv * cbrt_inv;
            let jpc = inv[r][c] * (j / 2.);
            str[r][c] = i1pc * (c1 * 2.) + i2pc * (c2 * 2.) + jpc * (c3 * (j - 1.) * 2.);
        }
    }
    [
        str[0][0], str[1][1], str[0][1], str[2][2], str[0][2], str[1][2],
    ]
}

#[derive(Clone, Debug)]
struct Point {
    nx: [f64; 8],
    ny: [f64; 8],
    nz: [f64; 8],
    /// `d0 d0^T N_x`, `N_y` and `N_z`.
    d0d0n: [[f64; 8]; 3],
    j0: Mat3,
    det: f64,
    beta: [f64; 9],
    /// The matrix `G` of the enhanced strain.
    g: [[f64; 9]; 6],
    weight: f64,
}

/// The integrals of one force evaluation.
struct Integrals {
    fint: [f64; 24],
    he: [f64; 9],
    gdepsp: [[f64; 24]; 9],
    kalpha: [[f64; 9]; 9],
    kte: Vec<f64>,
}

/// How the element treats its enhanced parameters in a force evaluation (`JacobianType`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum JacobianType {
    /// Iterate the enhanced parameters, store them and the stiffness with their condensed part. Chrono always uses this
    /// one: its flag has no setter.
    #[default]
    Analytical,
    /// Evaluate the forces once at the stored parameters and store nothing: the mode for a stiffness from differences of
    /// the forces.
    Numerical,
}

/// An eight-node brick element `ChElementHexaANCF_3813` with enhanced assumed strain.
#[derive(Clone, Debug)]
pub struct Hexa3813 {
    lengths: [f64; 3],
    material: Material,
    law: Law,
    d0: Nodes,
    points: Vec<Point>,
    mass: Vec<f64>,
    gravity: [f64; 8],
    alpha: [f64; 9],
    stiffness: Option<Vec<f64>>,
    number: i32,
    jacobian: JacobianType,
}

impl Hexa3813 {
    /// Create an element on the reference coordinates `reference` (24 values, node by node), with the
    /// element lengths along x, y and z (`SetInertFlexVec`), the material and the stress law.
    /// The enhanced parameters start at zero.
    pub fn new(
        reference: &[f64],
        lengths: [f64; 3],
        material: &Material,
        law: Law,
    ) -> Result<Self, Error> {
        if reference.len() != 24
            || !reference.iter().all(|v| v.is_finite())
            || !lengths.iter().all(|l| l.is_finite() && *l > 0.)
        {
            return Err(Error::InvalidGeometry);
        }
        let law_ok = match law {
            Law::LinearElastic => true,
            Law::MooneyRivlin { c1, c2 } => c1.is_finite() && c2.is_finite(),
        };
        if !law_ok || material.validate().is_err() {
            return Err(Error::InvalidMaterial);
        }
        let d0: Nodes =
            std::array::from_fn(|i| [reference[3 * i], reference[3 * i + 1], reference[3 * i + 2]]);
        // The transformation and the Jacobian at the element centre.
        let (_, cx, cy, cz) = shape_functions(lengths, 0., 0., 0.);
        let (det_center, _, center_beta) = frame(&gradient(&d0, &cx, &cy, &cz))?;
        let t0 = transformation(&center_beta);
        let mut dd0 = [[0.; 8]; 8];
        for i in 0..8 {
            for j in 0..8 {
                dd0[i][j] = (0..3).map(|c| d0[i][c] * d0[j][c]).sum();
            }
        }
        let volume = lengths[0] / 2. * (lengths[1] / 2.) * (lengths[2] / 2.);
        let mut points = Vec::new();
        let mut mass = vec![0.; 24 * 24];
        let mut gravity = [0.; 8];
        for r in tensor_rule([2, 2, 2])? {
            let (n, nx, ny, nz) = shape_functions(lengths, r[0], r[1], r[2]);
            let (det, j0, beta) = frame(&gradient(&d0, &nx, &ny, &nz))?;
            let m = basis(r[0], r[1], r[2]);
            let mut g = [[0.; 9]; 6];
            for i in 0..6 {
                for j in 0..9 {
                    g[i][j] = (0..6).map(|k| t0[i][k] * m[k][j]).sum::<f64>() * (det_center / det);
                }
            }
            let apply = |n: &[f64; 8]| -> [f64; 8] {
                std::array::from_fn(|i| (0..8).map(|j| dd0[i][j] * n[j]).sum())
            };
            let factor = det * volume;
            for i in 0..8 {
                gravity[i] += r[3] * factor * n[i] * material.density;
                for j in 0..8 {
                    let v = r[3] * factor * n[i] * n[j] * material.density;
                    for c in 0..3 {
                        mass[(3 * i + c) * 24 + 3 * j + c] += v;
                    }
                }
            }
            points.push(Point {
                nx,
                ny,
                nz,
                d0d0n: [apply(&nx), apply(&ny), apply(&nz)],
                j0,
                det,
                beta,
                g,
                weight: r[3],
            });
        }
        Ok(Self {
            lengths,
            material: *material,
            law,
            d0,
            points,
            mass,
            gravity,
            alpha: [0.; 9],
            stiffness: None,
            number: 0,
            jacobian: JacobianType::Analytical,
        })
    }

    /// The element number of `GetElemNum`, zero until [`Hexa3813::set_number`]. Chrono prints it when the iteration of the
    /// enhanced parameters is slow; no result depends on it.
    pub fn number(&self) -> i32 {
        self.number
    }

    /// Set the element number (`SetElemNum`).
    pub fn set_number(&mut self, number: i32) {
        self.number = number;
    }

    /// The reference positions in m of the eight nodes (`GetInitialPos`).
    pub fn initial_positions(&self) -> [[f64; 3]; 8] {
        self.d0
    }

    /// The element lengths in m along x, y and z (`GetLengthX`, `GetLengthY`, `GetLengthZ`).
    pub fn lengths(&self) -> [f64; 3] {
        self.lengths
    }

    /// Select the treatment of the enhanced parameters.
    pub fn set_jacobian_type(&mut self, kind: JacobianType) {
        self.jacobian = kind;
    }

    /// The stored enhanced parameters (`m_stock_alpha_EAS`).
    pub fn eas_parameters(&self) -> [f64; 9] {
        self.alpha
    }

    /// Set the stored enhanced parameters (`SetStockAlpha`).
    pub fn set_eas_parameters(&mut self, alpha: [f64; 9]) -> Result<(), Error> {
        if !alpha.iter().all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        self.alpha = alpha;
        Ok(())
    }

    /// Internal forces `Fi` for the positions `x` and the velocities `v` (not used by the forces): iterates the
    /// enhanced parameters from the stored ones and keeps the result for [`Hexa3813::krm`]. On an error nothing
    /// is stored.
    pub fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        <Self as Element>::internal_forces(self, x, v)
    }

    /// `(Kfactor + Rfactor beta) K + Mfactor M` (row-major) for the state of the last force evaluation.
    pub fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        <Self as Element>::krm(self, k, r, m)
    }

    /// The shape functions and their derivatives with respect to x, y and z at the normalised point
    /// (`ShapeFunctions`, `ShapeFunctionsDerivativeX`, `ShapeFunctionsDerivativeY`, `ShapeFunctionsDerivativeZ`).
    #[allow(clippy::type_complexity)]
    pub fn shape(
        &self,
        point: [f64; 3],
    ) -> Result<([f64; 8], [f64; 8], [f64; 8], [f64; 8]), Error> {
        if !point.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        Ok(shape_functions(self.lengths, point[0], point[1], point[2]))
    }

    /// Density in kg/m^3 (`GetDensity`).
    pub fn density(&self) -> f64 {
        self.material.density
    }

    /// The mass matrix (row-major, 24 x 24).
    pub fn mass_matrix(&self) -> Vec<f64> {
        self.mass.clone()
    }

    /// Generalised gravity force for the acceleration `g` (`ComputeGravityForces`).
    pub fn gravity_forces(&self, g: [f64; 3]) -> Vec<f64> {
        (0..24).map(|k| self.gravity[k / 3] * g[k % 3]).collect()
    }

    /// Generalised force of the point force `f[..3]` (the moment is not used, as in Chrono) at the normalised
    /// point `(u, v, w)` and the volume factor `det(J)` there (`ComputeNF`).
    pub fn load(&self, point: [f64; 3], f: &[f64; 6]) -> Result<(Vec<f64>, f64), Error> {
        if !point.iter().chain(f).all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let (n, nx, ny, nz) = shape_functions(self.lengths, point[0], point[1], point[2]);
        let det = determinant(&gradient(&self.d0, &nx, &ny, &nz))
            * (self.lengths[0] * self.lengths[1] * self.lengths[2] / 8.);
        let qi = (0..24).map(|k| n[k / 3] * f[k % 3]).collect();
        Ok((qi, det))
    }

    /// Evaluate the integrals over the Gauss points for the nodal positions `d` and the enhanced parameters.
    fn integrate(&self, d: &Nodes, alpha: &[f64; 9]) -> Integrals {
        let mut out = Integrals {
            fint: [0.; 24],
            he: [0.; 9],
            gdepsp: [[0.; 24]; 9],
            kalpha: [[0.; 9]; 9],
            kte: vec![0.; 24 * 24],
        };
        let mut dd = [[0.; 8]; 8];
        for i in 0..8 {
            for j in 0..8 {
                dd[i][j] = (0..3).map(|c| d[i][c] * d[j][c]).sum();
            }
        }
        let volume = self.lengths[0] / 2. * (self.lengths[1] / 2.) * (self.lengths[2] / 2.);
        let (young, poisson) = (self.material.young, self.material.poisson);
        for p in &self.points {
            let ns = [&p.nx, &p.ny, &p.nz];
            // Strain of the parametric frame: 0.5 N_x.(d d^T - d0 d0^T) N_x and the mixed terms.
            let diff = |k: usize| -> [f64; 8] {
                std::array::from_fn(|i| {
                    (0..8).map(|j| dd[i][j] * ns[k][j]).sum::<f64>() - p.d0d0n[k][i]
                })
            };
            let (dx, dy, dz) = (diff(0), diff(1), diff(2));
            let sum = |n: &[f64; 8], v: &[f64; 8]| -> f64 { (0..8).map(|i| n[i] * v[i]).sum() };
            let til = [
                0.5 * sum(&p.nx, &dx),
                0.5 * sum(&p.ny, &dy),
                sum(&p.nx, &dy),
                0.5 * sum(&p.nz, &dz),
                sum(&p.nx, &dz),
                sum(&p.ny, &dz),
            ];
            let mut strain = rotate(&til, &p.beta, til[5]);
            let eas: [f64; 6] = std::array::from_fn(|r| (0..9).map(|c| p.g[r][c] * alpha[c]).sum());
            // Derivative of the parametric strain with respect to the 24 coordinates.
            let a: [[f64; 3]; 3] = std::array::from_fn(|k| {
                std::array::from_fn(|c| (0..8).map(|i| ns[k][i] * d[i][c]).sum())
            });
            let mut strain_d = [[0.; 24]; 6];
            for col in 0..24 {
                let (i, c) = (col / 3, col % 3);
                let til_col = [
                    a[0][c] * p.nx[i],
                    a[1][c] * p.ny[i],
                    a[0][c] * p.ny[i] + a[1][c] * p.nx[i],
                    a[2][c] * p.nz[i],
                    a[0][c] * p.nz[i] + a[2][c] * p.nx[i],
                    a[1][c] * p.nz[i] + a[2][c] * p.ny[i],
                ];
                // The `zz` row of Chrono reads the entry in row 0 and column 5 (node 1, component z) instead of the one in
                // column `col`.
                let last = a[0][2] * p.nx[1];
                let column = rotate(&til_col, &p.beta, last);
                for r in 0..6 {
                    strain_d[r][col] = column[r];
                }
            }
            for r in 0..6 {
                strain[r] += eas[r];
            }
            // Material: coefficients and the stress vector.
            let (e_eps, stress): ([[f64; 6]; 6], [f64; 6]) = match self.law {
                Law::LinearElastic => {
                    let e = linear_coefficients(young, poisson);
                    let s = std::array::from_fn(|r| (0..6).map(|c| e[r][c] * strain[c]).sum());
                    (e, s)
                }
                Law::MooneyRivlin { c1, c2 } => {
                    let s0 = mooney_stress(&strain, c1, c2);
                    let mut e = [[0.; 6]; 6];
                    for j in 0..6 {
                        let mut shifted = strain;
                        shifted[j] += DIFFERENCE_STEP;
                        let s1 = mooney_stress(&shifted, c1, c2);
                        for k in 0..6 {
                            e[j][k] = (s1[k] - s0[k]) / DIFFERENCE_STEP;
                        }
                    }
                    (e, s0)
                }
            };
            let temp: [[f64; 6]; 9] = std::array::from_fn(|i| {
                std::array::from_fn(|k| (0..6).map(|r| p.g[r][i] * e_eps[r][k]).sum())
            });
            let factor = p.det * volume;
            // Internal force and enhanced force.
            for col in 0..24 {
                let v: f64 = match self.law {
                    Law::LinearElastic => (0..6)
                        .map(|k| {
                            (0..6).map(|r| strain_d[r][col] * e_eps[r][k]).sum::<f64>() * strain[k]
                        })
                        .sum(),
                    Law::MooneyRivlin { .. } => (0..6).map(|r| strain_d[r][col] * stress[r]).sum(),
                };
                out.fint[col] += p.weight * v * factor;
            }
            for i in 0..9 {
                let v: f64 = match self.law {
                    Law::LinearElastic => (0..6).map(|k| temp[i][k] * strain[k]).sum(),
                    Law::MooneyRivlin { .. } => (0..6).map(|r| p.g[r][i] * stress[r]).sum(),
                };
                out.he[i] += p.weight * v * factor;
            }
            // Jacobian terms.
            let es: [[f64; 24]; 6] = std::array::from_fn(|r| {
                std::array::from_fn(|col| (0..6).map(|k| e_eps[r][k] * strain_d[k][col]).sum())
            });
            let sm = [
                [stress[0], stress[2], stress[4]],
                [stress[2], stress[1], stress[5]],
                [stress[4], stress[5], stress[3]],
            ];
            let gg: [[f64; 8]; 3] = std::array::from_fn(|a| {
                std::array::from_fn(|i| {
                    p.j0[0][a] * p.nx[i] + p.j0[1][a] * p.ny[i] + p.j0[2][a] * p.nz[i]
                })
            });
            for a in 0..24 {
                for b in 0..24 {
                    let mut v: f64 = (0..6).map(|r| strain_d[r][a] * es[r][b]).sum();
                    if a % 3 == b % 3 {
                        let (i, j) = (a / 3, b / 3);
                        for s in 0..3 {
                            for t in 0..3 {
                                v += gg[s][i] * sm[s][t] * gg[t][j];
                            }
                        }
                    }
                    out.kte[a * 24 + b] += p.weight * v * factor;
                }
            }
            for i in 0..9 {
                for col in 0..24 {
                    out.gdepsp[i][col] += p.weight
                        * (factor * (0..6).map(|k| temp[i][k] * strain_d[k][col]).sum::<f64>());
                }
                for j in 0..9 {
                    out.kalpha[i][j] +=
                        p.weight * (factor * (0..6).map(|k| temp[i][k] * p.g[k][j]).sum::<f64>());
                }
            }
        }
        out
    }

    fn nodes_of(x: &[f64]) -> Nodes {
        std::array::from_fn(|i| [x[3 * i], x[3 * i + 1], x[3 * i + 2]])
    }
}

impl Element for Hexa3813 {
    /// `m_stock_alpha_EAS`: rows, columns and the nine enhanced parameters.
    fn internal_state(&self) -> Vec<f64> {
        [&[9., 1.], &self.alpha[..]].concat()
    }

    fn load_internal_state(&mut self, block: &[f64]) -> Result<(), Error> {
        match block.split_first_chunk() {
            Some((&[9., 1.], alpha)) => {
                self.set_eas_parameters(alpha.try_into().map_err(|_| Error::InvalidInput)?)
            }
            _ => Err(Error::InvalidInput),
        }
    }

    fn surface_element(&self, ids: &[usize]) -> SurfaceElement {
        ids.first_chunk()
            .map_or(SurfaceElement::Other, |n| SurfaceElement::Hexahedron(*n))
    }

    fn reports_nodal_mass(&self) -> bool {
        false
    }

    fn node_count(&self) -> usize {
        8
    }

    fn node_dofs(&self) -> usize {
        3
    }

    /// Internal forces `Fi` for the positions `x` (the velocities are not used). Iterates the enhanced
    /// parameters from the stored ones and keeps the result for `krm`; on an error nothing is stored.
    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        if x.len() != 24 || v.len() != 24 || !x.iter().chain(v).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let d = Self::nodes_of(x);
        if self.jacobian == JacobianType::Numerical {
            let fi: Vec<f64> = self
                .integrate(&d, &self.alpha)
                .fint
                .iter()
                .map(|f| -f)
                .collect();
            return if fi.iter().all(|a| a.is_finite()) {
                Ok(fi)
            } else {
                Err(Error::NumericalFailure)
            };
        }
        let mut alpha = self.alpha;
        let mut residual = [0.; 9];
        for _ in 0..MAX_ITERATIONS {
            for i in 0..9 {
                alpha[i] -= residual[i];
            }
            let it = self.integrate(&d, &alpha);
            let norm = it.he.iter().map(|h| h * h).sum::<f64>().sqrt();
            if norm < RESIDUAL_TOLERANCE {
                let flat: Vec<f64> = it.kalpha.iter().flatten().copied().collect();
                let mut inverse = [[0.; 9]; 9];
                for col in 0..9 {
                    let mut unit = vec![0.; 9];
                    unit[col] = 1.;
                    let s = solve_dense(flat.clone(), unit, 9).map_err(|_| Error::Degenerate)?;
                    for r in 0..9 {
                        inverse[r][col] = s[r];
                    }
                }
                let mut k = it.kte.clone();
                for a in 0..24 {
                    for b in 0..24 {
                        let mut eas = 0.;
                        for i in 0..9 {
                            for j in 0..9 {
                                eas += it.gdepsp[i][a] * inverse[i][j] * it.gdepsp[j][b];
                            }
                        }
                        k[a * 24 + b] -= eas;
                    }
                }
                let fi: Vec<f64> = it.fint.iter().map(|f| -f).collect();
                if !(fi.iter().chain(&k).all(|a| a.is_finite())) {
                    return Err(Error::NumericalFailure);
                }
                self.alpha = alpha;
                self.stiffness = Some(k);
                return Ok(fi);
            }
            let flat: Vec<f64> = it.kalpha.iter().flatten().copied().collect();
            let step = solve_dense(flat, it.he.to_vec(), 9).map_err(|_| Error::NumericalFailure)?;
            residual.copy_from_slice(&step);
        }
        Err(Error::NumericalFailure)
    }

    /// `(Kfactor + Rfactor beta) K + Mfactor M` for the state of the last force evaluation.
    fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        if ![k, r, m].iter().all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let kr = k + r * self.material.damping.beta;
        let h: Vec<f64> = match (&self.stiffness, kr == 0.) {
            (Some(stiffness), _) => (0..24 * 24)
                .map(|i| kr * stiffness[i] + m * self.mass[i])
                .collect(),
            // Chrono reads uninitialised memory for the stiffness before the first force evaluation, so only
            // the mass part is defined.
            (None, true) => self.mass.iter().map(|v| m * v).collect(),
            (None, false) => return Err(Error::NotEvaluated),
        };
        if h.iter().all(|a| a.is_finite()) {
            Ok(h)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error> {
        Ok(Hexa3813::gravity_forces(self, g))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const L: [f64; 3] = [0.4, 0.2, 0.1];

    fn block() -> Vec<f64> {
        let (a, b, c) = (L[0], L[1], L[2]);
        let corners = [
            [0., 0., 0.],
            [a, 0., 0.],
            [a, b, 0.],
            [0., b, 0.],
            [0., 0., c],
            [a, 0., c],
            [a, b, c],
            [0., b, c],
        ];
        corners.iter().flatten().copied().collect()
    }

    fn rubber() -> Material {
        Material::new(1e7, 0.3, 1000.).unwrap()
    }

    fn element(law: Law) -> (Vec<f64>, Hexa3813) {
        let x = block();
        let e = Hexa3813::new(&x, L, &rubber(), law).unwrap();
        (x, e)
    }

    fn stretch(x: &[f64], s: f64) -> Vec<f64> {
        x.iter()
            .enumerate()
            .map(|(k, v)| if k % 3 == 0 { v * (1. + s) } else { *v })
            .collect()
    }

    #[test]
    fn shape_functions_partition_unity_and_match_finite_differences() {
        let (x, y, z, h) = (0.3, -0.4, 0.2, 1e-6);
        let (n, nx, ny, nz) = shape_functions(L, x, y, z);
        assert!((n.iter().sum::<f64>() - 1.).abs() < 1e-15);
        for d in [&nx, &ny, &nz] {
            assert!(d.iter().sum::<f64>().abs() < 1e-14);
        }
        let at = |a: f64, b: f64, c: f64| shape_functions(L, a, b, c).0;
        let (p, m) = (at(x + h, y, z), at(x - h, y, z));
        let (q, r) = (at(x, y + h, z), at(x, y - h, z));
        let (s, t) = (at(x, y, z + h), at(x, y, z - h));
        for i in 0..8 {
            assert!(
                ((p[i] - m[i]) / (2. * h) * 2. / L[0] * 0.5 * L[0] - nx[i] * 0.5 * L[0]).abs()
                    < 1e-6
            );
            assert!(((q[i] - r[i]) / (2. * h) - ny[i] * 0.5 * L[1]).abs() < 1e-6);
            assert!(((s[i] - t[i]) / (2. * h) - nz[i] * 0.5 * L[2]).abs() < 1e-6);
        }
    }

    #[test]
    fn reference_state_is_stress_free_and_the_mass_is_exact() {
        for law in [
            Law::LinearElastic,
            Law::MooneyRivlin {
                c1: 5.5e5,
                c2: 1.4e5,
            },
        ] {
            let (x, mut e) = element(law);
            let f = e.internal_forces(&x, &[0.; 24]).unwrap();
            assert!(f.iter().all(|v| v.abs() < 1e-8), "{law:?}");
            assert!(e.eas_parameters().iter().all(|a| a.abs() < 1e-12));
            assert_eq!(e.krm(1., 0., 0.).unwrap().len(), 576);
        }
        let (_, e) = element(Law::LinearElastic);
        let g = e.gravity_forces([0., 0., -1.]);
        assert!((g.iter().sum::<f64>() + 1000. * 0.4 * 0.2 * 0.1).abs() < 1e-9);
        let m = e.mass_matrix();
        assert!((m.iter().sum::<f64>() / 3. - 1000. * 0.4 * 0.2 * 0.1).abs() < 1e-9);
        assert_eq!(e.density(), 1000.);
    }

    #[test]
    fn uniaxial_stretch_has_the_analytic_nodal_force() {
        // F = diag(1 + s, 1, 1): E_xx = s + s^2 / 2, S_xx = D E_xx and the force on the node at the origin is
        // S_xx (1 + s) b c / 4 in the direction of x. The constant strain needs no enhanced strain.
        let (x, mut e) = element(Law::LinearElastic);
        let s = 0.03;
        let f = e.internal_forces(&stretch(&x, s), &[0.; 24]).unwrap();
        let dd = 1e7 * 0.7 / (1.3 * 0.4);
        let want = dd * (s + 0.5 * s * s) * (1. + s) * L[1] * L[2] / 4.;
        assert!((f[0] - want).abs() < 1e-8 * want, "{} against {want}", f[0]);
        for c in 0..3 {
            let sum: f64 = (0..8).map(|i| f[3 * i + c]).sum();
            assert!(sum.abs() < 1e-8 * want, "component {c}");
        }
        assert!(e.eas_parameters().iter().all(|a| a.abs() < 1e-12));
    }

    #[test]
    fn rigid_rotation_leaves_the_forces_at_zero() {
        let (x, mut e) = element(Law::LinearElastic);
        let (c, s) = (0.6f64, 0.8f64);
        let y: Vec<f64> = x
            .chunks(3)
            .flat_map(|p| {
                [
                    c * p[0] - s * p[1] + 0.2,
                    s * p[0] + c * p[1] - 0.1,
                    p[2] + 0.3,
                ]
            })
            .collect();
        let f = e.internal_forces(&y, &[0.; 24]).unwrap();
        assert!(f.iter().all(|v| v.abs() < 1e-7));
    }

    #[test]
    fn the_stiffness_is_symmetric_and_the_enhanced_parameters_are_kept() {
        let (x, mut e) = element(Law::LinearElastic);
        let y: Vec<f64> = x
            .iter()
            .enumerate()
            .map(|(k, v)| v + 0.01 * (0.7 * k as f64).sin() * L[k % 3])
            .collect();
        e.internal_forces(&y, &[0.; 24]).unwrap();
        let kk = e.krm(1., 0., 0.).unwrap();
        for i in 0..24 {
            for j in 0..24 {
                assert!(
                    (kk[i * 24 + j] - kk[j * 24 + i]).abs() < 1e-6 * (1. + kk[i * 24 + j].abs())
                );
            }
        }
        assert!(e.eas_parameters().iter().any(|a| a.abs() > 1e-9));
        let alpha = e.eas_parameters();
        e.set_eas_parameters([0.; 9]).unwrap();
        assert_eq!(e.eas_parameters(), [0.; 9]);
        e.internal_forces(&y, &[0.; 24]).unwrap();
        for (a, b) in alpha.iter().zip(e.eas_parameters()) {
            assert!(
                (a - b).abs() < 1e-9 * (1. + a.abs()),
                "linear material: one Newton step"
            );
        }
    }

    #[test]
    fn a_skewed_reference_breaks_the_equilibrium_of_the_nodal_forces_as_in_chrono() {
        // The zz row of Chrono's strain derivative reads one entry for every column (see the module notes), so
        // the forces of a uniformly stretched element do not sum to zero when beta(5) beta(8) is not zero.
        let sum_of_forces = |reference: &[f64]| {
            let mut e = Hexa3813::new(reference, L, &rubber(), Law::LinearElastic).unwrap();
            let f = e
                .internal_forces(&stretch(reference, 0.05), &[0.; 24])
                .unwrap();
            let top = f.iter().fold(0f64, |m, v| m.max(v.abs()));
            (0..3)
                .map(|c| (0..8).map(|i| f[3 * i + c]).sum::<f64>().abs())
                .fold(0., f64::max)
                / top
        };
        assert!(sum_of_forces(&block()) < 1e-9);
        let skewed: Vec<f64> = block()
            .chunks(3)
            .flat_map(|p| {
                [
                    p[0] + 0.3 * p[2],
                    p[1] + 0.2 * p[2] + 0.1 * p[0],
                    p[2] + 0.1 * p[0],
                ]
            })
            .collect();
        assert!(sum_of_forces(&skewed) > 1e-6, "{}", sum_of_forces(&skewed));
    }

    #[test]
    fn a_singular_mooney_rivlin_state_ends_with_an_error_instead_of_a_loop() {
        let (x, mut e) = element(Law::MooneyRivlin {
            c1: 5.5e5,
            c2: 1.4e5,
        });
        let flat: Vec<f64> = x
            .iter()
            .enumerate()
            .map(|(k, v)| if k % 3 == 2 { 0. } else { *v })
            .collect();
        let before = e.eas_parameters();
        assert_eq!(
            e.internal_forces(&flat, &[0.; 24]),
            Err(Error::NumericalFailure)
        );
        assert_eq!(e.eas_parameters(), before);
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
    }

    #[test]
    fn rejects_bad_input() {
        let x = block();
        let m = rubber();
        let make = |x: &[f64], l: [f64; 3]| Hexa3813::new(x, l, &m, Law::LinearElastic).err();
        assert_eq!(make(&x[..23], L), Some(Error::InvalidGeometry));
        let mut nan = x.clone();
        nan[4] = f64::NAN;
        assert_eq!(make(&nan, L), Some(Error::InvalidGeometry));
        assert_eq!(make(&x, [0., 0.2, 0.1]), Some(Error::InvalidGeometry));
        assert_eq!(
            make(&x, [0.4, f64::INFINITY, 0.1]),
            Some(Error::InvalidGeometry)
        );
        let mut flipped = x.clone();
        for p in flipped.chunks_mut(3) {
            p[2] = -p[2];
        }
        assert_eq!(make(&flipped, L), Some(Error::InvalidGeometry));
        let mut bad = m;
        bad.poisson = 0.5;
        assert_eq!(
            Hexa3813::new(&x, L, &bad, Law::LinearElastic).err(),
            Some(Error::InvalidMaterial)
        );
        assert_eq!(
            Hexa3813::new(
                &x,
                L,
                &m,
                Law::MooneyRivlin {
                    c1: f64::NAN,
                    c2: 1.
                }
            )
            .err(),
            Some(Error::InvalidMaterial)
        );
        let mut e = Hexa3813::new(&x, L, &m, Law::LinearElastic).unwrap();
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        assert_eq!(e.internal_forces(&nan, &[0.; 24]), Err(Error::InvalidInput));
        assert_eq!(
            e.internal_forces(&x[..23], &[0.; 23]),
            Err(Error::InvalidInput)
        );
        e.internal_forces(&x, &[0.; 24]).unwrap();
        assert_eq!(e.krm(f64::NAN, 0., 0.), Err(Error::InvalidInput));
        assert!(e.krm(1., 0.5, 1.).is_ok());
        assert_eq!(
            e.set_eas_parameters([f64::NAN; 9]),
            Err(Error::InvalidInput)
        );
        assert!(e.load([0.; 3], &[f64::NAN; 6]).is_err());
        let (q, det) = e.load([0.1, 0.2, 0.3], &[1., 2., 3., 0., 0., 0.]).unwrap();
        assert_eq!(q.len(), 24);
        assert!((det - L[0] * L[1] * L[2] / 8.).abs() < 1e-15);
    }
}
