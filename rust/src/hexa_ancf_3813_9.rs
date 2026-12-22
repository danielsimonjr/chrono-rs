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
//! This module has the Green-Lagrange strain formulation (`StrainFormulation::GreenLagrange`) with Rayleigh-like
//! damping through the strain rate (`SetAlphaDamp`). The forces come from a 2 x 2 x 2 Gauss rule, the mass
//! matrix from a 3 x 3 x 3 rule and the gravity scale from a 2 x 2 x 2 rule, as in Chrono. The Hencky strain and the
//! plasticity laws (J2, Drucker-Prager and Drucker-Prager with cap) are not ported yet.
//!
//! The Jacobian is the one of the state of the last force evaluation (`m_d`, `m_ddT` and `m_d_dt` are members of the
//! C++ class that `ComputeInternalForces` sets), so a stiffness request needs a force evaluation first. Before the
//! first evaluation the members are uninitialised in Chrono: the port gives only the mass part when no stiffness
//! or damping is requested and [`Error::NotEvaluated`] otherwise.
//!
//! Chrono behaviour that this port keeps: the Green-Lagrange force integrates with the reference determinant
//! `detJ0` (the Hencky branch uses the current one), and `ComputeNF` uses only the three force components.
#![allow(clippy::needless_range_loop)]

use crate::ancf_core::solid::tensor_rule;
use crate::ancf_core::Element;
pub use crate::ancf_core::Error;
pub use crate::hexa::Material;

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

/// An element `ChElementHexaANCF_3813_9` with the Green-Lagrange strain formulation.
#[derive(Clone, Debug)]
pub struct Hexa3813x9 {
    material: Material,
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

    /// Density in kg/m^3.
    pub fn density(&self) -> f64 {
        self.material.density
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
    fn node_count(&self) -> usize {
        9
    }

    fn node_dofs(&self) -> usize {
        3
    }

    fn slot_dofs(&self, slot: usize) -> usize {
        if slot < 8 {
            3
        } else {
            9
        }
    }

    /// Internal forces `Fi` for the coordinates `x` and velocities `v` (33 each). Keeps the state for `krm`.
    fn internal_forces(&mut self, x: &[f64], v: &[f64]) -> Result<Vec<f64>, Error> {
        if x.len() != N || v.len() != N || !x.iter().chain(v).all(|a| a.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let d = coordinates(x);
        let e_eps = self.coefficients();
        let mut result = vec![0.; N];
        for p in &self.points {
            let (mut strain, strain_d, rate) = self.strain_terms(p, &d, v);
            for r in 0..6 {
                strain[r] += rate[r] * self.alpha;
            }
            let stress: [f64; 6] =
                std::array::from_fn(|r| (0..6).map(|c| e_eps[r][c] * strain[c]).sum());
            let factor = p.det0 * self.scaling;
            for k in 0..N {
                let g: f64 = (0..6).map(|r| strain_d[r][k] * stress[r]).sum();
                result[k] += p.weight * (factor * g);
            }
        }
        let fi: Vec<f64> = result.iter().map(|r| -r).collect();
        if !fi.iter().all(|a| a.is_finite()) {
            return Err(Error::NumericalFailure);
        }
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
        for p in &self.points {
            let (mut strain, strain_d, rate) = self.strain_terms(p, &state.d, &state.d_dt);
            for q in 0..6 {
                strain[q] += rate[q] * self.alpha;
            }
            let stress: [f64; 6] =
                std::array::from_fn(|q| (0..6).map(|c| e_eps[q][c] * strain[c]).sum());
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
            let factor = p.det0 * self.scaling;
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
}
