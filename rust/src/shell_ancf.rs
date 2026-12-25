//! ANCF shell `ChElementShellANCF_3423` and its layer material
//! `ChMaterialShellANCF`: a four-node element with the position and one slope
//! vector at each node (24 coordinates), a layered cross section, assumed
//! natural strain (ANS) for the thickness and transverse-shear strains,
//! enhanced assumed strain (EAS) with five parameters per layer, structural
//! damping and gravity.
//!
//! Units: metres, kilograms, seconds, pascals. The coordinates of an element
//! are the position and slope of nodes A, B, C and D (6 values per node). The
//! element occupies `[-1, 1]` in each normalised direction, with the lengths
//! `len_x` and `len_y` and the summed layer thickness along the slope. The
//! strain and stress vectors are ordered `(xx, yy, xy, zz, xz, yz)`.
//!
//! As in Chrono, the EAS parameters and their Jacobians of the last force
//! evaluation are kept: the next evaluation starts its Newton iteration from
//! them, and the matrices of `krm` use them together with the geometry of the
//! last evaluation. Call `internal_forces` before `krm`.
//!
//! Chrono quirks that are reproduced as compiled:
//! - `ChElementShellANCF_3423.cpp:563` and `:905` read `strainD_til(5)`, which for the
//!   row-major matrix is row 0, column 5, where the `zz` strain derivative of
//!   column `ii` needs `strainD_til(5, ii)`. The error only changes results when
//!   the coefficients `beta(5) beta(8)` are not zero, that is when the slope
//!   vector is not normal to the mid-surface. A rigid motion of such an element
//!   with structural damping then gives a non-zero force.
//! - `ShapeFunctionsDerivativeZ` does not scale by the half thickness.
#![allow(clippy::needless_range_loop)]

pub use crate::ancf_core::Error;
use crate::ancf_core::{
    integrate_box, invert, mat_mul, mat_vec, solve_dense, transpose, Element as MeshElement,
    Mesh as CoreMesh,
};

/// A 24 x 24 element matrix.
pub type Matrix24 = [[f64; 24]; 24];
type Shape = [f64; 8];
type LayerForce = ([f64; 24], [f64; 5], [[f64; 5]; 5]);

const EAS_TOLERANCE: f64 = 1e-5;
const EAS_ITERATIONS: usize = 100;
const GAUSS_ORDER: usize = 2;

/// Layer material of `ChMaterialShellANCF`: density and the 6 x 6 matrix of
/// elastic coefficients for the strain order `(xx, yy, xy, zz, xz, yz)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    density: f64,
    e_eps: [[f64; 6]; 6],
}

impl Material {
    /// Isotropic material, `G = E / (2 (1 + nu))`.
    pub fn isotropic(density: f64, young: f64, poisson: f64) -> Result<Self, Error> {
        let shear = 0.5 * young / (1. + poisson);
        Self::orthotropic(density, [young; 3], [poisson; 3], [shear; 3])
    }

    /// Orthotropic material with moduli `(E_x, E_y, E_z)`, Poisson ratios
    /// `(nu_xy, nu_xz, nu_yz)` and shear moduli `(G_xy, G_xz, G_yz)`.
    pub fn orthotropic(
        density: f64,
        e: [f64; 3],
        nu: [f64; 3],
        g: [f64; 3],
    ) -> Result<Self, Error> {
        let moduli = e.iter().chain(&g).all(|m| m.is_finite() && *m > 0.);
        if !density.is_finite() || density <= 0. || !moduli || !nu.iter().all(|n| n.is_finite()) {
            return Err(Error::InvalidMaterial);
        }
        let delta = 1.
            - (nu[0] * nu[0]) * e[1] / e[0]
            - (nu[1] * nu[1]) * e[2] / e[0]
            - (nu[2] * nu[2]) * e[2] / e[1]
            - 2. * nu[0] * nu[1] * nu[2] * e[2] / e[0];
        if !delta.is_finite() || delta <= 0. {
            return Err(Error::InvalidMaterial);
        }
        let mut m = [[0.; 6]; 6];
        m[0][0] = e[0] * (1. - (nu[2] * nu[2]) * e[2] / e[1]) / delta;
        m[1][1] = e[1] * (1. - (nu[1] * nu[1]) * e[2] / e[0]) / delta;
        m[3][3] = e[2] * (1. - (nu[0] * nu[0]) * e[1] / e[0]) / delta;
        m[0][1] = e[1] * (nu[0] + nu[1] * nu[2] * e[2] / e[1]) / delta;
        m[0][3] = e[2] * (nu[1] + nu[2] * nu[0]) / delta;
        m[1][0] = e[1] * (nu[0] + nu[1] * nu[2] * e[2] / e[1]) / delta;
        m[1][3] = e[2] * (nu[2] + nu[1] * nu[0] * e[1] / e[0]) / delta;
        m[3][0] = e[2] * (nu[1] + nu[2] * nu[0]) / delta;
        m[3][1] = e[2] * (nu[2] + nu[1] * nu[0] * e[1] / e[0]) / delta;
        m[2][2] = g[0];
        m[4][4] = g[1];
        m[5][5] = g[2];
        if !m.iter().flatten().all(|v| v.is_finite()) {
            return Err(Error::InvalidMaterial);
        }
        Ok(Self { density, e_eps: m })
    }

    /// Density in kg/m^3.
    pub fn density(&self) -> f64 {
        self.density
    }

    /// The matrix of elastic coefficients.
    pub fn matrix(&self) -> &[[f64; 6]; 6] {
        &self.e_eps
    }
}

/// One layer of the cross section, listed from the bottom to the top.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layer {
    /// Thickness in metres.
    pub thickness: f64,
    /// Fibre angle in radians.
    pub angle: f64,
    /// Layer material.
    pub material: Material,
}

#[derive(Clone, Debug)]
struct LayerData {
    thickness: f64,
    theta: f64,
    material: Material,
    t0: [[f64; 6]; 6],
    det_j0c: f64,
}

/// Geometry state of the last force evaluation.
#[derive(Clone, Debug)]
struct Cache {
    d: [[f64; 3]; 8],
    d_dt: [f64; 24],
    ddt: [[f64; 8]; 8],
    ans: [f64; 8],
    ans_d: [[f64; 24]; 8],
}

struct Grad {
    nx: Shape,
    ny: Shape,
    nz: Shape,
    nx_d0: [f64; 3],
    ny_d0: [f64; 3],
    nz_d0: [f64; 3],
    det: f64,
}

struct Kinematics {
    grad: Grad,
    n: Shape,
    s_ans: [f64; 4],
    j0: [[f64; 3]; 3],
    beta: [f64; 9],
    strain_geo: [f64; 6],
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

fn dot8(a: &Shape, b: &Shape) -> f64 {
    (0..8).map(|i| a[i] * b[i]).sum()
}

fn row_times(shape: &Shape, d: &[[f64; 3]; 8]) -> [f64; 3] {
    std::array::from_fn(|c| (0..8).map(|k| shape[k] * d[k][c]).sum())
}

fn quad_form(a: &Shape, m: &[[f64; 8]; 8], b: &Shape) -> f64 {
    let mb: [f64; 8] = mat_vec(m, b);
    dot8(a, &mb)
}

/// Contravariant transformation `beta` (nine coefficients) of the strain from
/// the element frame into the fibre frame rotated by `theta`; also returns the
/// inverse of the reference gradient `j0` (rows are `j01`, `j02`, `j03`).
fn contravariant(g: &Grad, theta: f64) -> ([[f64; 3]; 3], [f64; 9]) {
    let g1xg2 = cross(g.nx_d0, g.ny_d0);
    let g1dotg1 = dot(g.nx_d0, g.nx_d0);
    let a1 = g.nx_d0.map(|v| v / g1dotg1.sqrt());
    let len = dot(g1xg2, g1xg2).sqrt();
    let a3 = g1xg2.map(|v| v / len);
    let a2 = cross(a3, a1);
    let (s, c) = theta.sin_cos();
    let aa1: [f64; 3] = std::array::from_fn(|i| a1[i] * c + a2[i] * s);
    let aa2: [f64; 3] = std::array::from_fn(|i| -a1[i] * s + a2[i] * c);
    let aa3 = a3;
    let (nx, ny, nz) = (g.nx_d0, g.ny_d0, g.nz_d0);
    let mut j0 = [[0.; 3]; 3];
    j0[0][0] = ny[1] * nz[2] - nz[1] * ny[2];
    j0[0][1] = ny[2] * nz[0] - ny[0] * nz[2];
    j0[0][2] = ny[0] * nz[1] - nz[0] * ny[1];
    j0[1][0] = nz[1] * nx[2] - nx[1] * nz[2];
    j0[1][1] = nz[2] * nx[0] - nx[2] * nz[0];
    j0[1][2] = nz[0] * nx[1] - nz[1] * nx[0];
    j0[2][0] = nx[1] * ny[2] - ny[1] * nx[2];
    j0[2][1] = ny[0] * nx[2] - nx[0] * ny[2];
    j0[2][2] = nx[0] * ny[1] - ny[0] * nx[1];
    for row in &mut j0 {
        for v in row {
            *v /= g.det;
        }
    }
    let mut beta = [0.; 9];
    for (r, row) in j0.iter().enumerate() {
        beta[3 * r] = dot(aa1, *row);
        beta[3 * r + 1] = dot(aa2, *row);
        beta[3 * r + 2] = dot(aa3, *row);
    }
    (j0, beta)
}

fn determinant(n: [f64; 3], m: [f64; 3], l: [f64; 3]) -> f64 {
    n[0] * m[1] * l[2] + m[0] * l[1] * n[2] + l[0] * n[1] * m[2]
        - n[2] * m[1] * l[0]
        - m[2] * l[1] * n[0]
        - l[2] * n[1] * m[0]
}

/// One row of the transformation of a strain-like vector `t` by `beta`.
fn transform_row(t: &[f64; 6], b: &[f64; 9], row: usize) -> f64 {
    match row {
        0 => {
            t[0] * b[0] * b[0]
                + t[1] * b[3] * b[3]
                + t[2] * b[0] * b[3]
                + t[3] * b[6] * b[6]
                + t[4] * b[0] * b[6]
                + t[5] * b[3] * b[6]
        }
        1 => {
            t[0] * b[1] * b[1]
                + t[1] * b[4] * b[4]
                + t[2] * b[1] * b[4]
                + t[3] * b[7] * b[7]
                + t[4] * b[1] * b[7]
                + t[5] * b[4] * b[7]
        }
        2 => {
            t[0] * 2.0 * b[0] * b[1]
                + t[1] * 2.0 * b[3] * b[4]
                + t[2] * (b[1] * b[3] + b[0] * b[4])
                + t[3] * 2.0 * b[6] * b[7]
                + t[4] * (b[1] * b[6] + b[0] * b[7])
                + t[5] * (b[4] * b[6] + b[3] * b[7])
        }
        3 => {
            t[0] * b[2] * b[2]
                + t[1] * b[5] * b[5]
                + t[2] * b[2] * b[5]
                + t[3] * b[8] * b[8]
                + t[4] * b[2] * b[8]
                + t[5] * b[5] * b[8]
        }
        4 => {
            t[0] * 2.0 * b[0] * b[2]
                + t[1] * 2.0 * b[3] * b[5]
                + t[2] * (b[2] * b[3] + b[0] * b[5])
                + t[3] * 2.0 * b[6] * b[8]
                + t[4] * (b[2] * b[6] + b[0] * b[8])
                + t[5] * (b[5] * b[6] + b[3] * b[8])
        }
        _ => {
            t[0] * 2.0 * b[1] * b[2]
                + t[1] * 2.0 * b[4] * b[5]
                + t[2] * (b[2] * b[4] + b[1] * b[5])
                + t[3] * 2.0 * b[7] * b[8]
                + t[4] * (b[2] * b[7] + b[1] * b[8])
                + t[5] * (b[5] * b[7] + b[4] * b[8])
        }
    }
}

/// An ANCF shell element `ChElementShellANCF_3423`.
#[derive(Clone, Debug)]
pub struct Element {
    len_x: f64,
    len_y: f64,
    thickness: f64,
    alpha_damp: f64,
    d0: [[f64; 3]; 8],
    d0d0t: [[f64; 8]; 8],
    layers: Vec<LayerData>,
    gauss_z: Vec<f64>,
    gauss_scaling: f64,
    mass: Matrix24,
    grav_scale: Shape,
    alpha_eas: Vec<[f64; 5]>,
    k_alpha: Vec<[[f64; 5]; 5]>,
    cache: Option<Cache>,
    compiled_quirks: bool,
}

fn coordinate_matrix(x: &[f64; 24]) -> [[f64; 3]; 8] {
    std::array::from_fn(|k| [x[3 * k], x[3 * k + 1], x[3 * k + 2]])
}

impl Element {
    /// Build an element from the 24 reference coordinates, its dimensions,
    /// the structural damping coefficient `alpha_damp` (seconds) and its layers.
    pub fn new(
        reference: &[f64; 24],
        len_x: f64,
        len_y: f64,
        layers: &[Layer],
        alpha_damp: f64,
    ) -> Result<Self, Error> {
        if !reference.iter().all(|v| v.is_finite())
            || ![len_x, len_y].iter().all(|l| l.is_finite() && *l > 0.)
        {
            return Err(Error::InvalidGeometry);
        }
        if layers.is_empty()
            || !layers
                .iter()
                .all(|l| l.thickness.is_finite() && l.thickness > 0. && l.angle.is_finite())
            || !alpha_damp.is_finite()
            || alpha_damp < 0.
        {
            return Err(Error::InvalidLayer);
        }
        let d0 = coordinate_matrix(reference);
        let d0d0t = mat_mul(&d0, &transpose(&d0));
        let thickness: f64 = layers.iter().map(|l| l.thickness).sum();
        let mut e = Self {
            len_x,
            len_y,
            thickness,
            alpha_damp,
            d0,
            d0d0t,
            layers: Vec::new(),
            gauss_z: vec![-1.],
            gauss_scaling: len_x * len_y * thickness / 8.,
            mass: [[0.; 24]; 24],
            grav_scale: [0.; 8],
            alpha_eas: vec![[0.; 5]; layers.len()],
            k_alpha: vec![[[0.; 5]; 5]; layers.len()],
            cache: None,
            compiled_quirks: false,
        };
        let mut z = 0.;
        for l in layers {
            z += l.thickness;
            e.gauss_z.push(2. * z / thickness - 1.);
            let data = e.layer_setup(l)?;
            e.layers.push(data);
        }
        e.setup_mass()?;
        Ok(e)
    }

    fn layer_setup(&self, layer: &Layer) -> Result<LayerData, Error> {
        let g = self.grad(0., 0., 0.);
        if !g.det.is_finite() || g.det <= 0. {
            return Err(Error::InvalidGeometry);
        }
        let (_, b) = contravariant(&g, layer.angle);
        let mut t0 = [[0.; 6]; 6];
        t0[0][0] = b[0].powi(2);
        t0[1][0] = b[1].powi(2);
        t0[2][0] = 2.0 * b[0] * b[1];
        t0[3][0] = b[2].powi(2);
        t0[4][0] = 2.0 * b[0] * b[2];
        t0[5][0] = 2.0 * b[1] * b[2];
        t0[0][1] = b[3].powi(2);
        t0[1][1] = b[4].powi(2);
        t0[2][1] = 2.0 * b[3] * b[4];
        t0[3][1] = b[5].powi(2);
        t0[4][1] = 2.0 * b[3] * b[5];
        t0[5][1] = 2.0 * b[4] * b[5];
        t0[0][2] = b[0] * b[3];
        t0[1][2] = b[1] * b[4];
        t0[2][2] = b[0] * b[4] + b[1] * b[3];
        t0[3][2] = b[2] * b[5];
        t0[4][2] = b[0] * b[5] + b[2] * b[3];
        t0[5][2] = b[2] * b[4] + b[1] * b[5];
        t0[0][3] = b[6].powi(2);
        t0[1][3] = b[7].powi(2);
        t0[2][3] = 2.0 * b[6] * b[7];
        t0[3][3] = b[8].powi(2);
        t0[4][3] = 2.0 * b[6] * b[8];
        t0[5][3] = 2.0 * b[7] * b[8];
        t0[0][4] = b[0] * b[6];
        t0[1][4] = b[1] * b[7];
        t0[2][4] = b[0] * b[7] + b[6] * b[1];
        t0[3][4] = b[2] * b[8];
        t0[4][4] = b[0] * b[8] + b[2] * b[6];
        t0[5][4] = b[1] * b[8] + b[2] * b[7];
        t0[0][5] = b[3] * b[6];
        t0[1][5] = b[4] * b[7];
        t0[2][5] = b[3] * b[7] + b[4] * b[6];
        t0[3][5] = b[5] * b[8];
        t0[4][5] = b[3] * b[8] + b[6] * b[5];
        t0[5][5] = b[4] * b[8] + b[5] * b[7];
        Ok(LayerData {
            thickness: layer.thickness,
            theta: layer.angle,
            material: layer.material,
            t0,
            det_j0c: g.det,
        })
    }

    fn setup_mass(&mut self) -> Result<(), Error> {
        let mut mass = [[0.; 24]; 24];
        let mut grav = [0.; 8];
        for kl in 0..self.layers.len() {
            let rho = self.layers[kl].material.density;
            let limits = [-1., 1., -1., 1., self.gauss_z[kl], self.gauss_z[kl + 1]];
            let m = integrate_box::<576>(limits, GAUSS_ORDER, |x, y, z| {
                let det = self.grad(x, y, z).det;
                if !det.is_finite() || det <= 0. {
                    return Err(Error::InvalidGeometry);
                }
                let n = self.shape_functions(x, y, z);
                let mut out = [0.; 576];
                for i in 0..8 {
                    for j in 0..8 {
                        let v = det * self.gauss_scaling * (n[i] * n[j]);
                        for c in 0..3 {
                            out[(3 * i + c) * 24 + 3 * j + c] = v;
                        }
                    }
                }
                Ok(out)
            })?;
            let g = integrate_box::<8>(limits, GAUSS_ORDER, |x, y, z| {
                let det = self.grad(x, y, z).det;
                let n = self.shape_functions(x, y, z);
                Ok(n.map(|v| det * self.gauss_scaling * v))
            })?;
            for i in 0..24 {
                for j in 0..24 {
                    mass[i][j] += rho * m[i * 24 + j];
                }
            }
            for i in 0..8 {
                grav[i] += rho * g[i];
            }
        }
        self.mass = mass;
        self.grav_scale = grav;
        Ok(())
    }

    /// EAS parameters of every layer from the last force evaluation.
    pub fn eas_parameters(&self) -> &[[f64; 5]] {
        &self.alpha_eas
    }

    /// Return the compiled results of [`Element::section_displacement`] and [`Element::section_velocity_norm`] in place of
    /// the documented ones.
    pub fn with_compiled_quirks(mut self, on: bool) -> Self {
        self.compiled_quirks = on;
        self
    }

    /// The mass in kg that `ComputeNodalMass` adds to each node: the row sum of the mass matrix over the positions.
    pub fn nodal_masses(&self) -> [f64; 4] {
        std::array::from_fn(|n| (0..4).map(|m| self.mass[6 * n][6 * m]).sum())
    }

    /// The numbers of the checkpoint block of `SaveInternalState`: the number of layers, then for every layer the enhanced
    /// strain parameters (rows, columns, values) and their Jacobian (rows, columns, values column by column) of the last
    /// force evaluation. The parameters are the first guess of the next evaluation.
    pub fn internal_state(&self) -> Vec<f64> {
        let mut out = vec![self.layers.len() as f64];
        for (alpha, k) in self.alpha_eas.iter().zip(&self.k_alpha) {
            out.extend([5., 1.]);
            out.extend(alpha);
            out.extend([5., 5.]);
            out.extend(transpose(k).as_flattened());
        }
        out
    }

    /// Load a block of [`Element::internal_state`] (`LoadInternalState`). Refuses a block of another number of layers or
    /// other matrix sizes, a wrong length and values that are not finite; the element keeps its state then.
    pub fn load_internal_state(&mut self, block: &[f64]) -> Result<(), Error> {
        const LAYER: usize = 34;
        let (count, rows) = block.split_first().ok_or(Error::InvalidInput)?;
        let layers = self.layers.len();
        let (rows, rest) = rows.as_chunks::<LAYER>();
        if *count != layers as f64
            || rows.len() != layers
            || !rest.is_empty()
            || !rows.as_flattened().iter().all(|v| v.is_finite())
            || !rows
                .iter()
                .all(|r| [r[0], r[1], r[7], r[8]] == [5., 1., 5., 5.])
        {
            return Err(Error::InvalidInput);
        }
        for (l, r) in rows.iter().enumerate() {
            self.alpha_eas[l] = std::array::from_fn(|i| r[2 + i]);
            self.k_alpha[l] = std::array::from_fn(|i| std::array::from_fn(|j| r[9 + 5 * j + i]));
        }
        Ok(())
    }

    fn check_point(x: &[f64; 24], u: f64, v: f64) -> Result<(), Error> {
        if x.iter().chain(&[u, v]).all(|a| a.is_finite()) {
            Ok(())
        } else {
            Err(Error::InvalidInput)
        }
    }

    /// Position in m of the mid-surface point `(u, v)` for the coordinates `x` (`EvaluateSectionPoint`). With the rates of
    /// the coordinates in place of `x` it is the velocity of the point.
    pub fn section_point(&self, x: &[f64; 24], u: f64, v: f64) -> Result<[f64; 3], Error> {
        Self::check_point(x, u, v)?;
        Ok(row_times(
            &self.shape_functions(u, v, 0.),
            &coordinate_matrix(x),
        ))
    }

    /// Position and orientation of the section at `(u, v)` for the coordinates `x` (`EvaluateSectionFrame`): the X axis is
    /// the gradient along `u`, the Y axis follows the gradient along `v`.
    pub fn section_frame(
        &self,
        x: &[f64; 24],
        u: f64,
        v: f64,
    ) -> Result<([f64; 3], crate::math::Quat), Error> {
        let point = self.section_point(x, u, v)?;
        let d = coordinate_matrix(x);
        let rotation = crate::ancf_core::solid::gradient_frame(
            row_times(&self.shape_derivative_x(u, v, 0.), &d),
            row_times(&self.shape_derivative_y(u, v, 0.), &d),
        )?;
        if !point.iter().all(|a| a.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        Ok((point, rotation))
    }

    /// Displacement in m and rotation vector in rad of the section at `(u, v)`, in global axes and measured from the
    /// reference coordinates (`EvaluateSectionDisplacement`). The compiled method returns the absolute position of the point
    /// and a zero rotation: see [`Element::with_compiled_quirks`].
    pub fn section_displacement(
        &self,
        x: &[f64; 24],
        u: f64,
        v: f64,
    ) -> Result<[[f64; 3]; 2], Error> {
        if self.compiled_quirks {
            return Ok([self.section_point(x, u, v)?, [0.; 3]]);
        }
        let to = self.section_frame(x, u, v)?;
        let reference = std::array::from_fn(|i| self.d0[i / 3][i % 3]);
        let from = self.section_frame(&reference, u, v)?;
        crate::ancf_core::solid::frame_displacement(from, to)
    }

    /// Velocity in m/s of the mid-surface point `(u, v)` for the rates `rates` of the coordinates
    /// (`EvaluateSectionVelNorm`). `incoming` is the value of the output argument before the call, to which the compiled
    /// method adds: see [`Element::with_compiled_quirks`].
    pub fn section_velocity_norm(
        &self,
        rates: &[f64; 24],
        u: f64,
        v: f64,
        incoming: [f64; 3],
    ) -> Result<[f64; 3], Error> {
        let velocity = self.section_point(rates, u, v)?;
        if self.compiled_quirks {
            return Ok(std::array::from_fn(|c| incoming[c] + velocity[c]));
        }
        Ok(velocity)
    }

    /// Length in m of the mean displacement of the four nodes from the reference coordinates to `x`
    /// (`EvaluateDeflection`).
    pub fn deflection(&self, x: &[f64; 24]) -> Result<f64, Error> {
        Self::check_point(x, 0., 0.)?;
        let mean: [f64; 3] = std::array::from_fn(|c| {
            let sum = |d: &[[f64; 3]; 8]| (0..4).map(|i| d[2 * i][c]).sum::<f64>();
            (sum(&coordinate_matrix(x)) - sum(&self.d0)) / 4.
        });
        let length = dot(mean, mean).sqrt();
        if length.is_finite() {
            Ok(length)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    /// Total thickness of the layers.
    pub fn thickness(&self) -> f64 {
        self.thickness
    }

    /// Element length along the first direction.
    pub fn length_x(&self) -> f64 {
        self.len_x
    }

    /// Element length along the second direction.
    pub fn length_y(&self) -> f64 {
        self.len_y
    }

    /// Number of layers.
    pub fn layer_count(&self) -> usize {
        self.layers.len()
    }

    /// Thickness-weighted average density, `GetDensity`.
    pub fn density(&self) -> f64 {
        self.layers
            .iter()
            .map(|l| l.material.density * l.thickness)
            .sum::<f64>()
            / self.thickness
    }

    /// Mass matrix of the element.
    pub fn mass_matrix(&self) -> &Matrix24 {
        &self.mass
    }

    /// Shape functions `N` at the normalised point `(x, y, z)`.
    pub fn shape_functions(&self, x: f64, y: f64, z: f64) -> Shape {
        let c = self.thickness;
        let f = [
            0.25 * (1.0 - x) * (1.0 - y),
            0.25 * (1.0 + x) * (1.0 - y),
            0.25 * (1.0 + x) * (1.0 + y),
            0.25 * (1.0 - x) * (1.0 + y),
        ];
        std::array::from_fn(|k| {
            if k % 2 == 0 {
                f[k / 2]
            } else {
                z * c / 2.0 * f[k / 2]
            }
        })
    }

    /// Derivative of the shape functions along the first direction.
    pub fn shape_derivative_x(&self, x: f64, y: f64, z: f64) -> Shape {
        let _ = x;
        let (a, c) = (self.len_x, self.thickness);
        let f = [
            0.25 * (-2.0 / a) * (1.0 - y),
            0.25 * (2.0 / a) * (1.0 - y),
            0.25 * (2.0 / a) * (1.0 + y),
            0.25 * (-2.0 / a) * (1.0 + y),
        ];
        std::array::from_fn(|k| {
            if k % 2 == 0 {
                f[k / 2]
            } else {
                z * c / 2.0 * f[k / 2]
            }
        })
    }

    /// Derivative of the shape functions along the second direction.
    pub fn shape_derivative_y(&self, x: f64, y: f64, z: f64) -> Shape {
        let _ = y;
        let (b, c) = (self.len_y, self.thickness);
        let f = [
            0.25 * (1.0 - x) * (-2.0 / b),
            0.25 * (1.0 + x) * (-2.0 / b),
            0.25 * (1.0 + x) * (2.0 / b),
            0.25 * (1.0 - x) * (2.0 / b),
        ];
        std::array::from_fn(|k| {
            if k % 2 == 0 {
                f[k / 2]
            } else {
                z * c / 2.0 * f[k / 2]
            }
        })
    }

    /// Derivative of the shape functions along the third direction (no thickness factor).
    pub fn shape_derivative_z(&self, x: f64, y: f64) -> Shape {
        let f = [
            0.250 * (1.0 - x) * (1.0 - y),
            0.250 * (1.0 + x) * (1.0 - y),
            0.250 * (1.0 + x) * (1.0 + y),
            0.250 * (1.0 - x) * (1.0 + y),
        ];
        std::array::from_fn(|k| if k % 2 == 0 { 0.0 } else { f[k / 2] })
    }

    /// Determinant of the reference gradient at `(x, y, z)`.
    pub fn reference_jacobian(&self, x: f64, y: f64, z: f64) -> f64 {
        self.grad(x, y, z).det
    }

    fn grad(&self, x: f64, y: f64, z: f64) -> Grad {
        let nx = self.shape_derivative_x(x, y, z);
        let ny = self.shape_derivative_y(x, y, z);
        let nz = self.shape_derivative_z(x, y);
        let nx_d0 = row_times(&nx, &self.d0);
        let ny_d0 = row_times(&ny, &self.d0);
        let nz_d0 = row_times(&nz, &self.d0);
        Grad {
            det: determinant(nx_d0, ny_d0, nz_d0),
            nx,
            ny,
            nz,
            nx_d0,
            ny_d0,
            nz_d0,
        }
    }

    fn build_cache(&self, x: &[f64; 24], v: &[f64; 24]) -> Cache {
        let d = coordinate_matrix(x);
        let ddt = mat_mul(&d, &transpose(&d));
        let knots = [
            (-1., -1.),
            (1., -1.),
            (-1., 1.),
            (1., 1.),
            (-1., 0.),
            (1., 0.),
            (0., -1.),
            (0., 1.),
        ];
        let mut ans = [0.; 8];
        let mut ans_d = [[0.; 24]; 8];
        for (kk, &(kx, ky)) in knots.iter().enumerate() {
            let nx = self.shape_derivative_x(kx, ky, 0.);
            let ny = self.shape_derivative_y(kx, ky, 0.);
            let nz = self.shape_derivative_z(kx, ky);
            let tmp_x = row_times(&nx, &d);
            let tmp_y = row_times(&ny, &d);
            let tmp_z = row_times(&nz, &d);
            match kk {
                0..=3 => {
                    ans[kk] = 0.5 * (quad_form(&nz, &ddt, &nz) - quad_form(&nz, &self.d0d0t, &nz));
                    for i in 0..8 {
                        for j in 0..3 {
                            ans_d[kk][i * 3 + j] = tmp_z[j] * nz[i];
                        }
                    }
                }
                4 | 5 => {
                    ans[kk] = quad_form(&ny, &ddt, &nz) - quad_form(&ny, &self.d0d0t, &nz);
                    for i in 0..8 {
                        for j in 0..3 {
                            ans_d[kk][i * 3 + j] = tmp_y[j] * nz[i] + tmp_z[j] * ny[i];
                        }
                    }
                }
                _ => {
                    ans[kk] = quad_form(&nx, &ddt, &nz) - quad_form(&nx, &self.d0d0t, &nz);
                    for i in 0..8 {
                        for j in 0..3 {
                            ans_d[kk][i * 3 + j] = tmp_x[j] * nz[i] + tmp_z[j] * nx[i];
                        }
                    }
                }
            }
        }
        Cache {
            d,
            d_dt: *v,
            ddt,
            ans,
            ans_d,
        }
    }

    fn kinematics(&self, c: &Cache, x: f64, y: f64, z: f64, theta: f64) -> Kinematics {
        let n = self.shape_functions(x, y, z);
        let grad = self.grad(x, y, z);
        let s_ans = [-0.5 * x + 0.5, 0.5 * x + 0.5, -0.5 * y + 0.5, 0.5 * y + 0.5];
        let (j0, beta) = contravariant(&grad, theta);
        let til = [
            0.5 * (quad_form(&grad.nx, &c.ddt, &grad.nx)
                - quad_form(&grad.nx, &self.d0d0t, &grad.nx)),
            0.5 * (quad_form(&grad.ny, &c.ddt, &grad.ny)
                - quad_form(&grad.ny, &self.d0d0t, &grad.ny)),
            quad_form(&grad.nx, &c.ddt, &grad.ny) - quad_form(&grad.nx, &self.d0d0t, &grad.ny),
            n[0] * c.ans[0] + n[2] * c.ans[1] + n[4] * c.ans[2] + n[6] * c.ans[3],
            s_ans[2] * c.ans[6] + s_ans[3] * c.ans[7],
            s_ans[0] * c.ans[4] + s_ans[1] * c.ans[5],
        ];
        let strain_geo = std::array::from_fn(|r| transform_row(&til, &beta, r));
        Kinematics {
            grad,
            n,
            s_ans,
            j0,
            beta,
            strain_geo,
        }
    }

    /// Strain derivative with respect to the 24 coordinates in the fibre frame.
    fn strain_derivative(&self, c: &Cache, k: &Kinematics) -> [[f64; 24]; 6] {
        let g = &k.grad;
        let tmp_x = row_times(&g.nx, &c.d);
        let tmp_y = row_times(&g.ny, &c.d);
        let mut til = [[0.; 24]; 6];
        for i in 0..8 {
            for j in 0..3 {
                til[0][i * 3 + j] = tmp_x[j] * g.nx[i];
                til[1][i * 3 + j] = tmp_y[j] * g.ny[i];
                til[2][i * 3 + j] = tmp_y[j] * g.nx[i] + tmp_x[j] * g.ny[i];
            }
        }
        for i in 0..4 {
            for col in 0..24 {
                til[3][col] += k.n[i * 2] * c.ans_d[i][col];
            }
        }
        for i in 0..2 {
            for col in 0..24 {
                til[4][col] += k.s_ans[i + 2] * c.ans_d[i + 6][col];
                til[5][col] += k.s_ans[i] * c.ans_d[i + 4][col];
            }
        }
        let mut out = [[0.; 24]; 6];
        for col in 0..24 {
            let t: [f64; 6] = std::array::from_fn(|r| til[r][col]);
            for row in 0..6 {
                out[row][col] = if row == 3 {
                    // Chrono reads strainD_til(5), the entry of row 0 and column 5 of the
                    // row-major matrix, where column `col` of row 5 is meant.
                    let mut typo = t;
                    typo[5] = til[0][5];
                    transform_row(&typo, &k.beta, 3)
                } else {
                    transform_row(&t, &k.beta, row)
                };
            }
        }
        out
    }

    /// EAS matrix `G = T0 M detJ0C / detJ0` of a layer at `(x, y, z)`.
    fn eas_matrix(&self, kl: usize, det: f64, x: f64, y: f64, z: f64) -> [[f64; 5]; 6] {
        let l = &self.layers[kl];
        let ratio = l.det_j0c / det;
        let mut g = [[0.; 5]; 6];
        for r in 0..6 {
            g[r][0] = l.t0[r][0] * x * ratio;
            g[r][1] = l.t0[r][1] * y * ratio;
            g[r][2] = l.t0[r][2] * x * ratio;
            g[r][3] = l.t0[r][2] * y * ratio;
            g[r][4] = l.t0[r][3] * z * ratio;
        }
        g
    }

    /// Total strain of a layer point: geometric part, EAS part and structural damping.
    fn total_strain(
        &self,
        c: &Cache,
        k: &Kinematics,
        sd: &[[f64; 24]; 6],
        g: &[[f64; 5]; 6],
        alpha: &[f64; 5],
    ) -> [f64; 6] {
        let eas: [f64; 6] = mat_vec(g, alpha);
        let mut strain = k.strain_geo;
        for r in 0..6 {
            strain[r] += eas[r];
        }
        let deps: [f64; 6] = mat_vec(sd, &c.d_dt);
        for r in 0..6 {
            strain[r] += deps[r] * self.alpha_damp;
        }
        strain
    }

    /// Internal forces `Fi` of the 24 coordinates `x` with velocities `v`.
    /// Solves the EAS parameters of every layer and keeps them for `krm`.
    pub fn internal_forces(&mut self, x: &[f64; 24], v: &[f64; 24]) -> Result<[f64; 24], Error> {
        if !x.iter().chain(v).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let cache = self.build_cache(x, v);
        let mut fi = [0.; 24];
        let mut alphas = Vec::new();
        let mut kalphas = Vec::new();
        for kl in 0..self.layers.len() {
            let (fint, alpha, kalpha) = self.layer_force(&cache, kl)?;
            for i in 0..24 {
                fi[i] -= fint[i];
            }
            alphas.push(alpha);
            kalphas.push(kalpha);
        }
        if !fi.iter().all(|a| a.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        self.alpha_eas = alphas;
        self.k_alpha = kalphas;
        self.cache = Some(cache);
        Ok(fi)
    }

    fn layer_force(&self, c: &Cache, kl: usize) -> Result<LayerForce, Error> {
        let limits = [-1., 1., -1., 1., self.gauss_z[kl], self.gauss_z[kl + 1]];
        let mut alpha = self.alpha_eas[kl];
        let mut count = 0;
        loop {
            let r = integrate_box::<54>(limits, GAUSS_ORDER, |x, y, z| {
                Ok(self.force_integrand(c, kl, &alpha, x, y, z))
            })?;
            let fint: [f64; 24] = std::array::from_fn(|i| r[i]);
            let he: [f64; 5] = std::array::from_fn(|i| r[24 + i]);
            let kalpha: [[f64; 5]; 5] =
                std::array::from_fn(|i| std::array::from_fn(|j| r[29 + 5 * i + j]));
            let norm = he.iter().map(|a| a * a).sum::<f64>().sqrt();
            if !norm.is_finite() {
                return Err(Error::NumericalFailure);
            }
            if norm < EAS_TOLERANCE {
                return Ok((fint, alpha, kalpha));
            }
            let flat: Vec<f64> = kalpha.iter().flatten().copied().collect();
            let sol = solve_dense(flat, he.to_vec(), 5).map_err(|_| Error::Degenerate)?;
            for i in 0..5 {
                alpha[i] -= sol[i];
            }
            count += 1;
            if count >= EAS_ITERATIONS {
                return Ok((fint, alpha, kalpha));
            }
        }
    }

    fn force_integrand(
        &self,
        c: &Cache,
        kl: usize,
        alpha: &[f64; 5],
        x: f64,
        y: f64,
        z: f64,
    ) -> [f64; 54] {
        let layer = &self.layers[kl];
        let k = self.kinematics(c, x, y, z, layer.theta);
        let sd = self.strain_derivative(c, &k);
        let g = self.eas_matrix(kl, k.grad.det, x, y, z);
        let strain = self.total_strain(c, &k, &sd, &g, alpha);
        let e = &layer.material.e_eps;
        let scale = k.grad.det * self.gauss_scaling;
        let es: [f64; 6] = mat_vec(e, &strain);
        let mut out = [0.; 54];
        for j in 0..24 {
            out[j] = (0..6).map(|r| sd[r][j] * es[r]).sum::<f64>() * scale;
        }
        let temp56 = mat_mul(&transpose(&g), e);
        let he: [f64; 5] = mat_vec(&temp56, &strain);
        let ka = mat_mul(&temp56, &g);
        for i in 0..5 {
            out[24 + i] = he[i] * scale;
            for j in 0..5 {
                out[29 + 5 * i + j] = ka[i][j] * scale;
            }
        }
        out
    }

    /// Matrix `Kfactor K + Rfactor R` of the last evaluated state, with the EAS
    /// contribution condensed into the stiffness part.
    pub fn jacobian(&self, k_factor: f64, r_factor: f64) -> Result<Matrix24, Error> {
        let c = self.cache.as_ref().ok_or(Error::NotEvaluated)?;
        let mut jac = [[0.; 24]; 24];
        for kl in 0..self.layers.len() {
            let limits = [-1., 1., -1., 1., self.gauss_z[kl], self.gauss_z[kl + 1]];
            let r = integrate_box::<696>(limits, GAUSS_ORDER, |x, y, z| {
                Ok(self.jacobian_integrand(c, kl, k_factor, r_factor, x, y, z))
            })?;
            let kinv = invert(&self.k_alpha[kl]).ok_or(Error::Degenerate)?;
            let gd: [[f64; 24]; 5] =
                std::array::from_fn(|i| std::array::from_fn(|j| r[576 + 24 * i + j]));
            let kg = mat_mul(&mat_mul(&transpose(&gd), &kinv), &gd);
            for i in 0..24 {
                for j in 0..24 {
                    jac[i][j] += r[24 * i + j] - k_factor * kg[i][j];
                }
            }
        }
        if jac.iter().flatten().all(|v| v.is_finite()) {
            Ok(jac)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn jacobian_integrand(
        &self,
        c: &Cache,
        kl: usize,
        k_factor: f64,
        r_factor: f64,
        x: f64,
        y: f64,
        z: f64,
    ) -> [f64; 696] {
        let layer = &self.layers[kl];
        let k = self.kinematics(c, x, y, z, layer.theta);
        let sd = self.strain_derivative(c, &k);
        let g = self.eas_matrix(kl, k.grad.det, x, y, z);
        let strain = self.total_strain(c, &k, &sd, &g, &self.alpha_eas[kl]);
        let e = &layer.material.e_eps;
        let stress: [f64; 6] = mat_vec(e, &strain);
        let scale = k.grad.det * self.gauss_scaling;
        let gr = &k.grad;
        // Rows of Gd: derivative of the reference gradient with respect to the coordinates.
        let gv: [[f64; 8]; 3] = std::array::from_fn(|a| {
            std::array::from_fn(|i| {
                k.j0[0][a] * gr.nx[i] + k.j0[1][a] * gr.ny[i] + k.j0[2][a] * gr.nz[i]
            })
        });
        let sym = [
            [stress[0], stress[2], stress[4]],
            [stress[2], stress[1], stress[5]],
            [stress[4], stress[5], stress[3]],
        ];
        let es = mat_mul(e, &sd);
        let a = mat_mul(&transpose(&sd), &es);
        let c1 = k_factor + r_factor * self.alpha_damp;
        let mut out = [0.; 696];
        for i in 0..24 {
            for j in 0..24 {
                let mut v = a[i][j] * c1;
                if i % 3 == j % 3 {
                    let (bi, bj) = (i / 3, j / 3);
                    let mut s = 0.;
                    for p in 0..3 {
                        for q in 0..3 {
                            s += sym[p][q] * gv[p][bi] * gv[q][bj];
                        }
                    }
                    v += s * k_factor;
                }
                out[24 * i + j] = v * scale;
            }
        }
        let temp56 = mat_mul(&transpose(&g), e);
        let gd = mat_mul(&temp56, &sd);
        for i in 0..5 {
            for j in 0..24 {
                out[576 + 24 * i + j] = gd[i][j] * scale;
            }
        }
        out
    }

    /// `Kfactor K + Rfactor R + Mfactor M` of the last evaluated state.
    pub fn krm(&self, k: f64, r: f64, m: f64) -> Result<Matrix24, Error> {
        let mut h = self.jacobian(k, r)?;
        for i in 0..24 {
            for j in 0..24 {
                h[i][j] += m * self.mass[i][j];
            }
        }
        Ok(h)
    }

    /// Generalised gravity force for the acceleration `g` (`ComputeGravityForces`).
    pub fn gravity_forces(&self, g: [f64; 3]) -> [f64; 24] {
        std::array::from_fn(|k| self.grav_scale[k / 3] * g[k % 3])
    }

    /// Strain and stress of layer `layer` at the normalised point `loc`
    /// (`EvaluateSectionStrainStress`), using the state of the last force
    /// evaluation and ignoring the fibre angle, as Chrono does.
    pub fn section_strain_stress(
        &self,
        loc: [f64; 3],
        layer: usize,
    ) -> Result<([f64; 6], [f64; 6]), Error> {
        let c = self.cache.as_ref().ok_or(Error::NotEvaluated)?;
        let l = self.layers.get(layer).ok_or(Error::InvalidInput)?;
        if !loc.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let k = self.kinematics(c, loc[0], loc[1], loc[2], 0.);
        let stress = mat_vec(&l.material.e_eps, &k.strain_geo);
        Ok((k.strain_geo, stress))
    }

    /// Unit normal of the mid-surface at `(u, v)` for the coordinates `x`.
    pub fn normal(&self, u: f64, v: f64, x: &[f64; 24]) -> Result<[f64; 3], Error> {
        let d = coordinate_matrix(x);
        let rx = row_times(&self.shape_derivative_x(u, v, 0.), &d);
        let ry = row_times(&self.shape_derivative_y(u, v, 0.), &d);
        let n = cross(rx, ry);
        let len = dot(n, n).sqrt();
        if !len.is_finite() || len == 0. {
            return Err(Error::Degenerate);
        }
        Ok(n.map(|a| a / len))
    }

    /// Generalised force `Qi = N' F` of the load `f` (force, then moment, in
    /// global axes) at `(u, v)` on the mid-surface, with the area factor
    /// (`ComputeNF`), for the coordinates `x`.
    pub fn surface_load(
        &self,
        x: &[f64; 24],
        u: f64,
        v: f64,
        f: &[f64; 6],
    ) -> Result<([f64; 24], f64), Error> {
        let (qi, j) = self.load_at(x, u, v, 0., f)?;
        let area = cross([j[0][0], j[1][0], j[2][0]], [j[0][1], j[1][1], j[2][1]]);
        Ok((qi, dot(area, area).sqrt()))
    }

    /// Same as `surface_load` for a point `(u, v, w)` of the volume; the last
    /// value is the determinant of the element Jacobian.
    pub fn volume_load(
        &self,
        x: &[f64; 24],
        u: f64,
        v: f64,
        w: f64,
        f: &[f64; 6],
    ) -> Result<([f64; 24], f64), Error> {
        let (qi, j) = self.load_at(x, u, v, w, f)?;
        let det = determinant(
            [j[0][0], j[0][1], j[0][2]],
            [j[1][0], j[1][1], j[1][2]],
            [j[2][0], j[2][1], j[2][2]],
        );
        Ok((qi, det))
    }

    fn load_at(
        &self,
        x: &[f64; 24],
        u: f64,
        v: f64,
        w: f64,
        f: &[f64; 6],
    ) -> Result<([f64; 24], [[f64; 3]; 3]), Error> {
        if !x.iter().chain(f).chain(&[u, v, w]).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let n = self.shape_functions(u, v, w);
        let nx = self.shape_derivative_x(u, v, w);
        let ny = self.shape_derivative_y(u, v, w);
        let nz = self.shape_derivative_z(u, v);
        let mut sxi = [[0.; 3]; 8];
        for i in 0..8 {
            sxi[i] = [
                nx[i] * self.len_x / 2.,
                ny[i] * self.len_y / 2.,
                nz[i] * self.thickness / 2.,
            ];
        }
        let e_bar = coordinate_matrix(x);
        let j = mat_mul(&transpose(&e_bar), &sxi);
        let jinv = invert(&j).ok_or(Error::Degenerate)?;
        let g: [[f64; 8]; 3] = std::array::from_fn(|col| {
            std::array::from_fn(|i| {
                sxi[i][0] * jinv[0][col] + sxi[i][1] * jinv[1][col] + sxi[i][2] * jinv[2][col]
            })
        });
        let (ga, gb, gc) = (&g[0], &g[1], &g[2]);
        let m = [0.5 * f[3], 0.5 * f[4], 0.5 * f[5]];
        let mut qi = [0.; 24];
        for i in 0..8 {
            for c in 0..3 {
                qi[3 * i + c] = n[i] * f[c];
            }
            qi[3 * i] += m[1] * gc[i] - m[2] * gb[i];
            qi[3 * i + 1] += m[2] * ga[i] - m[0] * gc[i];
            qi[3 * i + 2] += m[0] * gb[i] - m[1] * ga[i];
        }
        Ok((qi, j))
    }
}

impl MeshElement for Element {
    /// The number of layers, then for every layer the enhanced strain parameters (rows, columns, values) and their Jacobian
    /// (rows, columns, values column by column) of the last force evaluation.
    fn internal_state(&self) -> Vec<f64> {
        let mut out = vec![self.layers.len() as f64];
        for (alpha, k) in self.alpha_eas.iter().zip(&self.k_alpha) {
            out.extend([5., 1.]);
            out.extend(alpha);
            out.extend([5., 5.]);
            out.extend((0..25).map(|i| k[i % 5][i / 5]));
        }
        out
    }

    fn load_internal_state(&mut self, block: &[f64]) -> Result<(), Error> {
        let (count, layers) = block.split_first().ok_or(Error::InvalidInput)?;
        let (layers, rest) = layers.as_chunks::<34>();
        if *count != self.layers.len() as f64
            || layers.len() != self.layers.len()
            || !rest.is_empty()
            || !block.iter().all(|x| x.is_finite())
            || !layers
                .iter()
                .all(|l| [l[0], l[1], l[7], l[8]] == [5., 1., 5., 5.])
        {
            return Err(Error::InvalidInput);
        }
        self.alpha_eas = layers
            .iter()
            .map(|l| std::array::from_fn(|i| l[2 + i]))
            .collect();
        self.k_alpha = layers
            .iter()
            .map(|l| std::array::from_fn(|i| std::array::from_fn(|j| l[9 + 5 * j + i])))
            .collect();
        Ok(())
    }

    fn node_count(&self) -> usize {
        4
    }

    fn node_dofs(&self) -> usize {
        6
    }

    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        let xa: &[f64; 24] = x.try_into().map_err(|_| Error::InvalidInput)?;
        let va: &[f64; 24] = v.try_into().map_err(|_| Error::InvalidInput)?;
        Element::internal_forces(self, xa, va).map(|f| f.to_vec())
    }

    fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        Element::krm(self, k, r, m).map(|h| h.iter().flatten().copied().collect())
    }

    fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error> {
        Ok(Element::gravity_forces(self, g).to_vec())
    }
}

/// Dense mesh of ANCF shells with position and slope nodes.
pub type Mesh = CoreMesh<Element>;

#[cfg(test)]
mod tests {
    use super::*;

    fn plate() -> ([f64; 24], Element) {
        let (a, b, t) = (0.4, 0.2, 0.02);
        let mut x = [0.; 24];
        for (n, (px, py)) in [
            (-a / 2., -b / 2.),
            (a / 2., -b / 2.),
            (a / 2., b / 2.),
            (-a / 2., b / 2.),
        ]
        .into_iter()
        .enumerate()
        {
            x[6 * n] = px;
            x[6 * n + 1] = py;
            x[6 * n + 5] = 1.;
        }
        let m = Material::isotropic(1000., 1e7, 0.3).unwrap();
        let layer = Layer {
            thickness: t,
            angle: 0.,
            material: m,
        };
        (x, Element::new(&x, a, b, &[layer], 0.).unwrap())
    }

    #[test]
    fn reference_state_has_no_force_and_the_mass_is_exact() {
        let (x, mut e) = plate();
        let f = e.internal_forces(&x, &[0.; 24]).unwrap();
        assert!(f.iter().all(|v| v.abs() < 1e-9));
        // Total mass is density times volume: the position-position x block of M sums to it.
        let total: f64 = (0..8)
            .step_by(2)
            .flat_map(|i| (0..8).step_by(2).map(move |j| (i, j)))
            .map(|(i, j)| e.mass_matrix()[3 * i][3 * j])
            .sum();
        assert!((total - 1000. * 0.4 * 0.2 * 0.02).abs() < 1e-9);
        let g = e.gravity_forces([0., 0., -9.81]);
        let weight: f64 = (0..8).map(|i| g[3 * i + 2]).sum();
        assert!((weight + 1000. * 0.4 * 0.2 * 0.02 * 9.81).abs() < 1e-9);
    }

    #[test]
    fn jacobian_before_forces_and_bad_input_are_rejected() {
        let (x, mut e) = plate();
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        let mut bad = x;
        bad[3] = f64::NAN;
        assert_eq!(e.internal_forces(&bad, &[0.; 24]), Err(Error::InvalidInput));
        assert_eq!(e.krm(1., 0., 0.), Err(Error::NotEvaluated));
        let layer = Layer {
            thickness: -1.,
            angle: 0.,
            material: Material::isotropic(1., 1e6, 0.3).unwrap(),
        };
        assert_eq!(
            Element::new(&x, 0.4, 0.2, &[layer], 0.).err(),
            Some(Error::InvalidLayer)
        );
        assert!(Material::isotropic(1., 1e6, -1.).is_err());
        assert!(Material::isotropic(0., 1e6, 0.3).is_err());
    }
}
