//! Continuum evaluator of the ANCF solid, shell and beam elements whose shape
//! functions are listed as a compact vector (`ChElementShellANCF_3443`,
//! `ChElementShellANCF_3833`, `ChElementBeamANCF_3243`, `ChElementBeamANCF_3333`,
//! `ChElementHexaANCF_3843`).
//!
//! These Chrono elements differ in their shape functions, quadrature rules and
//! elasticity matrices only. They share one formulation: the deformation
//! gradient `F = e S_D J0^-1` (`e` is the 3 x N matrix of the nodal
//! coordinates), the Green-Lagrange strain in the order
//! `(E11, E22, E33, 2 E23, 2 E13, 2 E12)`, the second Piola-Kirchhoff stress
//! `S = D (E + alpha dE/dt)` of a linear Kelvin-Voigt material and the internal
//! force `Fi = - sum w det(J0) S_D (F S)^T`. Chrono evaluates them in two
//! styles, "continuous integration" and "pre-integration"; both sum over the
//! same Gauss points and give the same numbers up to rounding, and the element
//! keeps the style only to follow the one that Chrono's Jacobian uses for a
//! damping coefficient below its threshold.
//!
//! A [`Group`] is a set of Gauss points with one matrix `D`: a layer of a
//! shell, or a part of the beam material. Coordinates are ordered shape
//! function by shape function: entry `3 i + c` is component `c` of the
//! coordinate vector that belongs to shape function `i` (a node contributes
//! its position and then its slope vectors). Units are metres, seconds, newtons
//! and pascals.
#![allow(clippy::needless_range_loop)]

use super::{invert, mat_vec, Element as MeshElement, Error};
use crate::quadrature::GaussLegendre;
use std::sync::Arc;

mod section;
pub(crate) use section::{frame_displacement, gradient_frame};

/// A 6 x 6 matrix of elastic coefficients for the strain order `(xx, yy, zz, yz, xz, xy)`.
pub type Voigt = [[f64; 6]; 6];

/// Chrono switches the damping terms off when `|alpha|` is not above this value.
pub const DAMPING_THRESHOLD: f64 = 1e-10;

/// Shape functions and their derivatives at one point.
#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    /// The shape functions `S_i`.
    pub s: Vec<f64>,
    /// Derivatives `[dS/dxi, dS/deta, dS/dzeta]` of every shape function.
    pub d: Vec<[f64; 3]>,
}

/// The part of the element thickness that a shape function evaluation refers
/// to: its thickness and the offset argument of Chrono's `Calc_Sxi_*`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slab {
    /// Thickness of the slab.
    pub thickness: f64,
    /// The offset argument of the shape functions.
    pub zoffset: f64,
}

/// The shape functions of one element family.
pub trait Kit: std::fmt::Debug + Send + Sync {
    /// Number of shape functions (`NSF`).
    fn shape_count(&self) -> usize;
    /// Number of nodes.
    fn nodes(&self) -> usize;
    /// Shape functions and derivatives at the normalised point `(xi, eta, zeta)`.
    fn shape(&self, xi: f64, eta: f64, zeta: f64, slab: Slab) -> Shape;
}

/// Internal force calculation style of Chrono (`IntFrcMethod`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    /// "Continuous integration": the integrals run at every call.
    ContInt,
    /// "Pre-integration": the shape-function integrals are summed once.
    PreInt,
}

/// Points `(xi, eta, zeta, weight)` of the tensor Gauss rule with the given orders, `xi` outermost.
pub fn tensor_rule(orders: [usize; 3]) -> Result<Vec<[f64; 4]>, Error> {
    let rules: Vec<GaussLegendre> = orders
        .iter()
        .map(|&o| GaussLegendre::new(o).ok_or(Error::InvalidInput))
        .collect::<Result<_, _>>()?;
    let mut out = Vec::new();
    for a in rules[0].points() {
        for b in rules[1].points() {
            for c in rules[2].points() {
                out.push([a[0], b[0], c[0], a[1] * b[1] * c[1]]);
            }
        }
    }
    Ok(out)
}

/// Coordinates `x` as one vector per shape function.
pub fn columns(x: &[f64]) -> Vec<[f64; 3]> {
    (0..x.len() / 3)
        .map(|i| [x[3 * i], x[3 * i + 1], x[3 * i + 2]])
        .collect()
}

fn jacobian0(ebar0: &[[f64; 3]], d: &[[f64; 3]]) -> [[f64; 3]; 3] {
    let mut j = [[0.; 3]; 3];
    for (e, s) in ebar0.iter().zip(d) {
        for r in 0..3 {
            for c in 0..3 {
                j[r][c] += e[r] * s[c];
            }
        }
    }
    j
}

/// Determinant of the reference Jacobian `ebar0 S_D` for the shape-function derivatives `d`.
pub fn reference_determinant(ebar0: &[[f64; 3]], d: &[[f64; 3]]) -> f64 {
    det3(&jacobian0(ebar0, d))
}

fn det3(j: &[[f64; 3]; 3]) -> f64 {
    j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
        - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
        + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0])
}

/// Shape-function derivatives with respect to the reference coordinates,
/// `S_D J0^-1`, and the determinant of `J0`.
pub fn reference_gradient(
    ebar0: &[[f64; 3]],
    d: &[[f64; 3]],
) -> Result<(Vec<[f64; 3]>, f64), Error> {
    let j = jacobian0(ebar0, d);
    let det = det3(&j);
    let inv = invert(&j).ok_or(Error::InvalidGeometry)?;
    if !det.is_finite() || det <= 0. {
        return Err(Error::InvalidGeometry);
    }
    let sd = d
        .iter()
        .map(|row| std::array::from_fn(|n| (0..3).map(|c| row[c] * inv[c][n]).sum()))
        .collect();
    Ok((sd, det))
}

#[derive(Clone, Debug)]
struct Point {
    sd: Vec<[f64; 3]>,
    /// Gauss weight times the determinant of `J0`.
    k: f64,
}

/// Gauss points that share the matrix of elastic coefficients `d`.
#[derive(Clone, Debug)]
pub struct Group {
    d: Voigt,
    points: Vec<Point>,
}

impl Group {
    /// The group of the rule `rule` (see [`tensor_rule`]) for the reference coordinates
    /// `ebar0`. `shape` gives the shape functions at a normalised point.
    pub fn new(
        d: Voigt,
        ebar0: &[[f64; 3]],
        rule: &[[f64; 4]],
        shape: impl Fn(f64, f64, f64) -> Shape,
    ) -> Result<Self, Error> {
        if !d.iter().flatten().all(|v| v.is_finite()) {
            return Err(Error::InvalidMaterial);
        }
        let mut points = Vec::with_capacity(rule.len());
        for r in rule {
            let sh = shape(r[0], r[1], r[2]);
            let (sd, det) = reference_gradient(ebar0, &sh.d)?;
            points.push(Point { sd, k: r[3] * det });
        }
        Ok(Self { d, points })
    }
}

type Grad = [[f64; 3]; 3];

fn gradient(sd: &[[f64; 3]], e: &[f64]) -> Grad {
    let mut f = [[0.; 3]; 3];
    for (i, row) in sd.iter().enumerate() {
        for c in 0..3 {
            let ec = e[3 * i + c];
            for m in 0..3 {
                f[c][m] += ec * row[m];
            }
        }
    }
    f
}

fn column_dot(a: &Grad, b: &Grad, m: usize, n: usize) -> f64 {
    (0..3).map(|c| a[c][m] * b[c][n]).sum()
}

/// Green-Lagrange strain and, scaled by `alpha`, its time derivative, in the strain order of [`Voigt`].
fn strain(f: &Grad, fd: &Grad, alpha: f64) -> [f64; 6] {
    let diag = |m: usize| 0.5 * (column_dot(f, f, m, m) - 1.) + alpha * column_dot(f, fd, m, m);
    let shear = |m: usize, n: usize| {
        column_dot(f, f, m, n) + alpha * (column_dot(fd, f, m, n) + column_dot(f, fd, m, n))
    };
    [
        diag(0),
        diag(1),
        diag(2),
        shear(1, 2),
        shear(0, 2),
        shear(0, 1),
    ]
}

fn stress_matrix(s: &[f64; 6]) -> Grad {
    [[s[0], s[5], s[4]], [s[5], s[1], s[3]], [s[4], s[3], s[2]]]
}

/// Derivative of the strain of `strain` with respect to every coordinate (rows), for the gradient `f`.
fn strain_derivative(sd: &[[f64; 3]], f: &Grad) -> Vec<[f64; 6]> {
    let mut out = Vec::with_capacity(3 * sd.len());
    for row in sd {
        for c in 0..3 {
            out.push([
                row[0] * f[c][0],
                row[1] * f[c][1],
                row[2] * f[c][2],
                row[2] * f[c][1] + row[1] * f[c][2],
                row[2] * f[c][0] + row[0] * f[c][2],
                row[1] * f[c][0] + row[0] * f[c][1],
            ]);
        }
    }
    out
}

/// The integration groups, the damping coefficient and the evaluation of the internal forces and their Jacobian.
#[derive(Clone, Debug)]
pub struct Engine {
    shapes: usize,
    alpha: f64,
    groups: Vec<Group>,
}

impl Engine {
    /// An engine over `shapes` shape functions with the damping coefficient `alpha`.
    pub fn new(shapes: usize, alpha: f64, groups: Vec<Group>) -> Result<Self, Error> {
        if shapes == 0 || groups.is_empty() || !alpha.is_finite() || alpha < 0. {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            shapes,
            alpha,
            groups,
        })
    }

    /// The damping coefficient that the internal forces use: zero below Chrono's threshold.
    pub fn effective_alpha(&self) -> f64 {
        if self.alpha.abs() > DAMPING_THRESHOLD {
            self.alpha
        } else {
            0.
        }
    }

    /// Internal forces `Fi` (the negative of the elastic and damping force) for the coordinates `e` and their rates `ed`.
    pub fn internal_forces(&self, e: &[f64], ed: &[f64]) -> Vec<f64> {
        let alpha = self.effective_alpha();
        let mut fi = vec![0.; 3 * self.shapes];
        for g in &self.groups {
            for p in &g.points {
                let f = gradient(&p.sd, e);
                let fd = if alpha != 0. {
                    gradient(&p.sd, ed)
                } else {
                    [[0.; 3]; 3]
                };
                let s = mat_vec(&g.d, &strain(&f, &fd, alpha));
                let sm = stress_matrix(&s);
                // pm[n][c] = sum_m F[c][m] S[m][n]
                let pm: Grad = std::array::from_fn(|n| {
                    std::array::from_fn(|c| (0..3).map(|m| f[c][m] * sm[m][n]).sum())
                });
                for (i, row) in p.sd.iter().enumerate() {
                    for c in 0..3 {
                        fi[3 * i + c] -=
                            p.k * (row[0] * pm[0][c] + row[1] * pm[1][c] + row[2] * pm[2][c]);
                    }
                }
            }
        }
        fi
    }

    /// `Kfactor K + Rfactor R` (row-major, without the mass) for the state `(e, ed)`. `alpha_dense` is
    /// the damping coefficient of the dense part; the stress that scales the sparse part always uses
    /// the effective coefficient.
    pub fn jacobian(
        &self,
        e: &[f64],
        ed: &[f64],
        k_factor: f64,
        r_factor: f64,
        alpha_dense: f64,
    ) -> Vec<f64> {
        let n = 3 * self.shapes;
        let alpha = self.effective_alpha();
        let mut h = vec![0.; n * n];
        for g in &self.groups {
            for p in &g.points {
                let f = gradient(&p.sd, e);
                let fd = gradient(&p.sd, ed);
                let s = mat_vec(&g.d, &strain(&f, &fd, alpha));
                let sm = stress_matrix(&s);
                let c1 = k_factor + alpha_dense * r_factor;
                let c2 = alpha_dense * k_factor;
                let fs: Grad =
                    std::array::from_fn(|c| std::array::from_fn(|m| c1 * f[c][m] + c2 * fd[c][m]));
                let bf = strain_derivative(&p.sd, &f);
                let bg = strain_derivative(&p.sd, &fs);
                let db: Vec<[f64; 6]> = bg
                    .iter()
                    .map(|row| std::array::from_fn(|k| (0..6).map(|l| g.d[k][l] * row[l]).sum()))
                    .collect();
                for a in 0..n {
                    for b in 0..n {
                        let v: f64 = (0..6).map(|k| bf[a][k] * db[b][k]).sum();
                        h[a * n + b] += p.k * v;
                    }
                }
                for i in 0..self.shapes {
                    for j in 0..self.shapes {
                        let mut v = 0.;
                        for r in 0..3 {
                            for q in 0..3 {
                                v += p.sd[i][r] * sm[r][q] * p.sd[j][q];
                            }
                        }
                        let v = k_factor * p.k * v;
                        for c in 0..3 {
                            h[(3 * i + c) * n + 3 * j + c] += v;
                        }
                    }
                }
            }
        }
        h
    }
}

/// Add the mass and gravity terms of one Gauss point: `weight` is the Gauss weight times the
/// density and the determinant of `J0`, `s` the shape functions.
pub fn accumulate_mass(mass: &mut [f64], gravity: &mut [f64], weight: f64, s: &[f64]) {
    let n = s.len();
    for i in 0..n {
        gravity[i] += weight * s[i];
        for j in 0..n {
            mass[i * n + j] += weight * s[i] * s[j];
        }
    }
}

/// One slab of the cross section with its elasticity matrix, for the stress queries of an element.
#[derive(Clone, Copy, Debug)]
pub struct Section {
    /// The slab of the shape functions of this part of the section.
    pub slab: Slab,
    /// Its matrix of elastic coefficients.
    pub d: Voigt,
}

/// An ANCF element with compact shape functions: the evaluator of its internal forces plus mass,
/// gravity, loads and strain queries.
#[derive(Clone, Debug)]
pub struct Solid {
    kit: Arc<dyn Kit>,
    engine: Engine,
    method: Method,
    whole: Slab,
    sections: Vec<Section>,
    ebar0: Vec<[f64; 3]>,
    mass: Vec<f64>,
    gravity: Vec<f64>,
    density: f64,
    cache: Option<(Vec<f64>, Vec<f64>)>,
    dimensions: [f64; 3],
    compiled_quirks: bool,
}

impl Solid {
    /// Assemble an element. `mass` is the `N x N` matrix of the shape functions (row-major) and
    /// `gravity` its row sums weighted as in `ComputeMassMatrixAndGravityForce`.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        kit: Arc<dyn Kit>,
        engine: Engine,
        method: Method,
        whole: Slab,
        sections: Vec<Section>,
        ebar0: Vec<[f64; 3]>,
        (mass, gravity): (Vec<f64>, Vec<f64>),
        density: f64,
    ) -> Result<Self, Error> {
        let n = kit.shape_count();
        let finite = mass.iter().chain(&gravity).all(|v| v.is_finite());
        if mass.len() != n * n
            || gravity.len() != n
            || ebar0.len() != n
            || !finite
            || sections.is_empty()
        {
            return Err(Error::InvalidInput);
        }
        Ok(Self {
            kit,
            engine,
            method,
            whole,
            sections,
            ebar0,
            mass,
            gravity,
            density,
            cache: None,
            dimensions: [0.; 3],
            compiled_quirks: false,
        })
    }

    /// Number of coordinates of the element.
    pub fn size(&self) -> usize {
        3 * self.kit.shape_count()
    }

    /// The internal force calculation style.
    pub fn method(&self) -> Method {
        self.method
    }

    /// Thickness-weighted density (`GetDensity`).
    pub fn density(&self) -> f64 {
        self.density
    }

    /// Number of sections (layers).
    pub fn section_count(&self) -> usize {
        self.sections.len()
    }

    /// Shape functions and derivatives at a point, and the determinant of the reference Jacobian there.
    pub fn shape_at(&self, xi: f64, eta: f64, zeta: f64, slab: Slab) -> (Shape, f64) {
        let sh = self.kit.shape(xi, eta, zeta, slab);
        let det = det3(&jacobian0(&self.ebar0, &sh.d));
        (sh, det)
    }

    fn check_state(&self, x: &[f64], v: &[f64]) -> Result<(), Error> {
        let n = self.size();
        if x.len() != n || v.len() != n || !x.iter().chain(v).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        Ok(())
    }

    /// Internal forces `Fi` for the coordinates `x` and velocities `v`; keeps the state for `krm`.
    pub fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        self.check_state(x, v)?;
        let fi = self.engine.internal_forces(x, v);
        if !fi.iter().all(|a| a.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        self.cache = Some((x.to_vec(), v.to_vec()));
        Ok(fi)
    }

    /// The mass matrix (row-major, `N x N` over the coordinates).
    pub fn mass_matrix(&self) -> Vec<f64> {
        let (n, s) = (self.size(), self.kit.shape_count());
        let mut m = vec![0.; n * n];
        for i in 0..s {
            for j in 0..s {
                for c in 0..3 {
                    m[(3 * i + c) * n + 3 * j + c] = self.mass[i * s + j];
                }
            }
        }
        m
    }

    /// `Kfactor K + Rfactor R + Mfactor M` (row-major) for the state of the last force evaluation.
    pub fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        let (x, v) = self.cache.as_ref().ok_or(Error::NotEvaluated)?;
        if ![k, r, m].iter().all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let alpha_dense = match self.method {
            Method::ContInt => self.engine.effective_alpha(),
            Method::PreInt => self.engine.alpha,
        };
        let mut h = self.engine.jacobian(x, v, k, r, alpha_dense);
        let n = self.size();
        let s = self.kit.shape_count();
        for i in 0..s {
            for j in 0..s {
                for c in 0..3 {
                    h[(3 * i + c) * n + 3 * j + c] += m * self.mass[i * s + j];
                }
            }
        }
        if h.iter().all(|a| a.is_finite()) {
            Ok(h)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    /// Generalised gravity force for the acceleration `g` (`ComputeGravityForces`).
    pub fn gravity_forces(&self, g: [f64; 3]) -> Vec<f64> {
        (0..self.size())
            .map(|k| self.gravity[k / 3] * g[k % 3])
            .collect()
    }

    fn deformation(
        &self,
        x: &[f64],
        xi: f64,
        eta: f64,
        zeta: f64,
        slab: Slab,
    ) -> Result<Grad, Error> {
        if x.len() != self.size() || !x.iter().chain(&[xi, eta, zeta]).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let sh = self.kit.shape(xi, eta, zeta, slab);
        let (sd, _) = reference_gradient(&self.ebar0, &sh.d)?;
        Ok(gradient(&sd, x))
    }

    /// Green-Lagrange strain tensor (row-major) at `(xi, eta, zeta)` of the element (`GetGreenLagrangeStrain`).
    pub fn green_lagrange(
        &self,
        x: &[f64],
        xi: f64,
        eta: f64,
        zeta: f64,
    ) -> Result<[f64; 9], Error> {
        let f = self.deformation(x, xi, eta, zeta, self.whole)?;
        let mut out = [0.; 9];
        for m in 0..3 {
            for n in 0..3 {
                out[3 * m + n] = 0.5 * (column_dot(&f, &f, m, n) - f64::from(u8::from(m == n)));
            }
        }
        Ok(out)
    }

    /// Second Piola-Kirchhoff stress tensor and the deformation gradient of a section at the
    /// layer coordinates `(xi, eta, layer_zeta)` (`GetPK2Stress`), with the damping of the state `(x, v)`.
    pub fn pk2_stress(
        &self,
        x: &[f64],
        v: &[f64],
        section: usize,
        point: [f64; 3],
    ) -> Result<([f64; 9], [f64; 9]), Error> {
        self.check_state(x, v)?;
        let sec = self.sections.get(section).ok_or(Error::InvalidInput)?;
        let f = self.deformation(x, point[0], point[1], point[2], sec.slab)?;
        let alpha = self.engine.effective_alpha();
        let fd = if alpha != 0. {
            self.deformation(v, point[0], point[1], point[2], sec.slab)?
        } else {
            [[0.; 3]; 3]
        };
        let s = mat_vec(&sec.d, &strain(&f, &fd, alpha));
        let sm = stress_matrix(&s);
        let flat = |m: &Grad| -> [f64; 9] { std::array::from_fn(|k| m[k / 3][k % 3]) };
        Ok((flat(&sm), flat(&f)))
    }

    /// Von Mises stress of a section at the layer coordinates (`GetVonMissesStress`).
    pub fn von_mises(
        &self,
        x: &[f64],
        v: &[f64],
        section: usize,
        point: [f64; 3],
    ) -> Result<f64, Error> {
        let (s, f) = self.pk2_stress(x, v, section, point)?;
        let sm: Grad = std::array::from_fn(|r| std::array::from_fn(|c| s[3 * r + c]));
        let fm: Grad = std::array::from_fn(|r| std::array::from_fn(|c| f[3 * r + c]));
        let det = det3(&fm);
        // Cauchy stress F S F^T / det F
        let fs: Grad = std::array::from_fn(|r| {
            std::array::from_fn(|c| (0..3).map(|k| fm[r][k] * sm[k][c]).sum())
        });
        let cs: Grad = std::array::from_fn(|r| {
            std::array::from_fn(|c| (0..3).map(|k| fs[r][k] * fm[c][k]).sum::<f64>() / det)
        });
        let vm = (0.5
            * ((cs[0][0] - cs[1][1]).powi(2)
                + (cs[1][1] - cs[2][2]).powi(2)
                + (cs[2][2] - cs[0][0]).powi(2))
            + 3. * (cs[1][2] * cs[1][2] + cs[2][0] * cs[2][0] + cs[0][1] * cs[0][1]))
            .sqrt();
        if vm.is_finite() {
            Ok(vm)
        } else {
            Err(Error::NumericalFailure)
        }
    }

    /// Position of the point `(xi, eta, zeta)` (`EvaluateSectionPoint` at `zeta = 0`) for the coordinates `x`.
    pub fn point(&self, x: &[f64], xi: f64, eta: f64, zeta: f64) -> Result<[f64; 3], Error> {
        if x.len() != self.size() || !x.iter().chain(&[xi, eta, zeta]).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let sh = self.kit.shape(xi, eta, zeta, self.whole);
        Ok(std::array::from_fn(|c| {
            (0..sh.s.len()).map(|i| x[3 * i + c] * sh.s[i]).sum()
        }))
    }

    /// Unit normal `normalize(e S_zeta)` at `(xi, eta)` (`ComputeNormal`) for the coordinates `x`.
    pub fn normal(&self, x: &[f64], xi: f64, eta: f64) -> Result<[f64; 3], Error> {
        if x.len() != self.size() || !x.iter().chain(&[xi, eta]).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let sh = self.kit.shape(xi, eta, 0., self.whole);
        let r: [f64; 3] =
            std::array::from_fn(|c| (0..sh.d.len()).map(|i| x[3 * i + c] * sh.d[i][2]).sum());
        let len = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
        if !len.is_finite() || len == 0. {
            return Err(Error::Degenerate);
        }
        Ok(r.map(|a| a / len))
    }

    /// Unit tangent `normalize(e S_xi)` of the axis at `(xi, 0, 0)` (`ComputeTangent` of the beams) for the
    /// coordinates `x`.
    pub fn tangent(&self, x: &[f64], xi: f64) -> Result<[f64; 3], Error> {
        if x.len() != self.size() || !x.iter().chain(&[xi]).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let sh = self.kit.shape(xi, 0., 0., self.whole);
        let r: [f64; 3] =
            std::array::from_fn(|c| (0..sh.d.len()).map(|i| x[3 * i + c] * sh.d[i][0]).sum());
        let len = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
        if !len.is_finite() || len == 0. {
            return Err(Error::Degenerate);
        }
        Ok(r.map(|a| a / len))
    }

    /// Generalised force `Qi = N' F` of a force and a moment (`f`, six values in global axes) at the
    /// point `(xi, eta, zeta)` of the element (`ComputeNF`), and the determinant `det J` of the
    /// current Jacobian (`surface`: the length of the cross product of its first two columns).
    pub fn load(
        &self,
        x: &[f64],
        point: [f64; 3],
        f: &[f64; 6],
        surface: bool,
    ) -> Result<(Vec<f64>, f64), Error> {
        let measure = if surface {
            Measure::Surface
        } else {
            Measure::Volume
        };
        self.load_measured(x, point, f, measure)
    }

    /// The line form of `ComputeNF` of the beams at `(xi, 0, 0)`: the generalised force and the length of the
    /// first column of the current Jacobian.
    pub fn line_load(&self, x: &[f64], xi: f64, f: &[f64; 6]) -> Result<(Vec<f64>, f64), Error> {
        self.load_measured(x, [xi, 0., 0.], f, Measure::Line)
    }

    fn load_measured(
        &self,
        x: &[f64],
        point: [f64; 3],
        f: &[f64; 6],
        measure: Measure,
    ) -> Result<(Vec<f64>, f64), Error> {
        if x.len() != self.size() || !x.iter().chain(f).chain(&point).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let sh = self.kit.shape(point[0], point[1], point[2], self.whole);
        let s = sh.s.len();
        let ebar = columns(x);
        let j = jacobian0(&ebar, &sh.d);
        let jinv = invert(&j).ok_or(Error::Degenerate)?;
        let gcol = |col: usize| -> Vec<f64> {
            (0..s)
                .map(|i| (0..3).map(|r| sh.d[i][r] * jinv[r][col]).sum())
                .collect()
        };
        let (ga, gb, gc) = (gcol(0), gcol(1), gcol(2));
        let m = [0.5 * f[3], 0.5 * f[4], 0.5 * f[5]];
        let mut qi = vec![0.; 3 * s];
        for i in 0..s {
            for c in 0..3 {
                qi[3 * i + c] = sh.s[i] * f[c];
            }
            qi[3 * i] += m[1] * gc[i] - m[2] * gb[i];
            qi[3 * i + 1] += m[2] * ga[i] - m[0] * gc[i];
            qi[3 * i + 2] += m[0] * gb[i] - m[1] * ga[i];
        }
        let a = [j[0][0], j[1][0], j[2][0]];
        let det = match measure {
            Measure::Surface => {
                let b = [j[0][1], j[1][1], j[2][1]];
                let cr = [
                    a[1] * b[2] - a[2] * b[1],
                    a[2] * b[0] - a[0] * b[2],
                    a[0] * b[1] - a[1] * b[0],
                ];
                (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt()
            }
            Measure::Line => (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt(),
            Measure::Volume => det3(&j),
        };
        Ok((qi, det))
    }
}

/// The factor of a load: the volume, area or length of the parametric point.
#[derive(Clone, Copy)]
enum Measure {
    Volume,
    Surface,
    Line,
}

impl MeshElement for Solid {
    fn node_count(&self) -> usize {
        self.kit.nodes()
    }

    fn node_dofs(&self) -> usize {
        self.size() / self.kit.nodes()
    }

    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        Solid::internal_forces(self, x, v)
    }

    fn krm(&self, k: f64, r: f64, m: f64) -> Result<Vec<f64>, Error> {
        Solid::krm(self, k, r, m)
    }

    fn gravity_forces(&self, g: [f64; 3]) -> Result<Vec<f64>, Error> {
        Ok(Solid::gravity_forces(self, g))
    }
}

/// Dense mesh of [`Solid`] elements of one kind.
pub type Mesh = super::Mesh<Solid>;
