//! Corotational ten-node tetrahedron, `ChElementTetraCorot_10`, with the
//! isotropic `ChContinuumElastic` material and its Rayleigh damping.
//!
//! The local stiffness is integrated once in the reference configuration
//! with the four-point rule. The element rotation `A` is the orthogonal
//! factor of the polar decomposition of the deformation gradient of the
//! four corners ([`crate::fea::polar`] at the 1e-6 tolerance of Chrono);
//! when that factor is a reflection, Chrono negates it, and so does this
//! port. Displacements in the element frame are `A^T p - X0`. Mass is
//! lumped, `V rho / 10` on every node. SI units.

use super::{compiled, lame};
use crate::{
    fea::polar::{polar_decomposition, Options},
    linear::LinearError,
    math::Vec3,
    mbd_matrix::Matrix,
    quadratic,
};

/// `ChContinuumElastic` with Rayleigh damping `R = alpha M + beta K`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// Young's modulus in Pa.
    pub young: f64,
    pub poisson: f64,
    /// kg/m³.
    pub density: f64,
    /// Mass-proportional Rayleigh coefficient in 1/s.
    pub rayleigh_alpha: f64,
    /// Stiffness-proportional Rayleigh coefficient in s.
    pub rayleigh_beta: f64,
}

/// Barycentric coordinates of the four Gauss points, exact
/// `(5 - sqrt 5) / 20` and `1 - 3 low`.
fn exact_rule() -> (f64, f64) {
    let low = (5.0 - 5.0_f64.sqrt()) / 20.;
    (low, 1. - 3. * low)
}

/// The eight-digit values typed in `ChElementTetraCorot_10::ComputeStiffnessMatrix`.
pub const COMPILED_RULE: (f64, f64) = (0.1381966, 0.58541020);

/// `ChElementTetraCorot_10` in its reference configuration. Nodes are the
/// four corners and the edges 01, 12, 02, 03, 13, 23.
#[derive(Clone, Debug)]
pub struct Corotational {
    reference: [Vec3; 10],
    material: Material,
    volume: f64,
    stiffness: Vec<f64>,
    // Rows of the inverse of the corner edge matrix [X1-X0, X2-X0, X3-X0].
    corners_inverse: [Vec3; 3],
    compiled_quirks: bool,
}

// ChContinuumElastic::ComputeStressStrainMatrix, in its operation order.
fn elasticity(young: f64, nu: f64) -> [[f64; 6]; 6] {
    let normal = (young * (1. - nu)) / (1. + nu) / (1. - 2. * nu);
    let coupling = (young * nu) / (1. + nu) / (1. - 2. * nu);
    let shear = (young * (1. - 2. * nu)) / (1. + nu) / (1. - 2. * nu) / 2.;
    let mut d = [[0.; 6]; 6];
    for (i, row) in d.iter_mut().enumerate().take(3) {
        for (j, value) in row.iter_mut().enumerate().take(3) {
            *value = if i == j { normal } else { coupling };
        }
    }
    for (i, row) in d.iter_mut().enumerate().skip(3) {
        row[i] = shear;
    }
    d
}

// B^T D B of one compiled Gauss point.
fn add_compiled_point(stiffness: &mut [f64], b: &[[f64; 30]; 6], d: &[[f64; 6]; 6], weight: f64) {
    let db: [[f64; 30]; 6] =
        std::array::from_fn(|r| std::array::from_fn(|c| (0..6).map(|k| d[r][k] * b[k][c]).sum()));
    for i in 0..30 {
        for j in 0..30 {
            stiffness[i * 30 + j] += weight * (0..6).map(|k| b[k][i] * db[k][j]).sum::<f64>();
        }
    }
}

/// `ChElementTetraCorot_10::ShapeFunctions` at the volume coordinates
/// `r, s, t` of nodes 1, 2, 3.
pub fn shape_functions(r: f64, s: f64, t: f64) -> [f64; 10] {
    let u = 1.0 - r - s - t;
    [
        u * (2.0 * u - 1.0),
        r * (2.0 * r - 1.0),
        s * (2.0 * s - 1.0),
        t * (2.0 * t - 1.0),
        4.0 * u * r,
        4.0 * r * s,
        4.0 * s * u,
        4.0 * u * t,
        4.0 * r * t,
        4.0 * s * t,
    ]
}

fn rows_inverse(e: [Vec3; 3]) -> Option<[Vec3; 3]> {
    // Columns e0, e1, e2; the inverse rows are the scaled cross products.
    let det = e[0].dot(e[1].cross(e[2]));
    if !det.is_normal() {
        return None;
    }
    Some([
        e[1].cross(e[2]) / det,
        e[2].cross(e[0]) / det,
        e[0].cross(e[1]) / det,
    ])
}

impl Corotational {
    /// Integrate the isoparametric stiffness with the exact four-point rule
    /// or, with `compiled_quirks`, the compiled Jacobian and B matrix (see
    /// `compiled.rs`) with the eight-digit rule that Chrono types. The two
    /// agree for straight edges up to the rule (about 1e-9) and differ for
    /// curved ones. Rejects invalid material data, Rayleigh
    /// coefficients that are negative or not finite, collapsed corners and
    /// folded quadratic geometry.
    pub fn new(
        reference: [Vec3; 10],
        material: Material,
        compiled_quirks: bool,
    ) -> Result<Self, LinearError> {
        let (lambda, mu) = lame(material.young, material.poisson)?;
        if !(material.density.is_finite() && material.density > 0.)
            || ![material.rayleigh_alpha, material.rayleigh_beta]
                .iter()
                .all(|x| x.is_finite() && *x >= 0.)
            || !reference.iter().all(|p| p.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        let edges = [1, 2, 3].map(|i| reference[i] - reference[0]);
        let corners_inverse = rows_inverse(edges).ok_or(LinearError::InvalidInput)?;
        let volume = (edges[0].dot(edges[1].cross(edges[2])) / 6.).abs();
        let (low, high) = if compiled_quirks {
            COMPILED_RULE
        } else {
            exact_rule()
        };
        let mut stiffness = vec![0.; 900];
        if compiled_quirks {
            // ComputeStiffnessMatrix: sum of (detJ / 6 / 16) B^T D B, halved.
            let d = elasticity(material.young, material.poisson);
            for point in 0..4 {
                let mut z = [low; 4];
                z[point] = high;
                let (b, det) = compiled::matrix_b(&reference, z);
                add_compiled_point(&mut stiffness, &b, &d, det / 6.0 / 16.0);
            }
            stiffness.iter_mut().for_each(|x| *x /= 2.);
        } else {
            for point in 0..4 {
                let mut bary = [low; 4];
                bary[point] = high;
                let sample = quadratic::evaluate(&reference, bary)?;
                let weight = sample.weight / 24.;
                let g = sample.gradient.map(|v| [v.x, v.y, v.z]);
                for i in 0..10 {
                    for j in 0..10 {
                        // B_i^T D B_j = lambda g_i g_j^T + mu (g_j g_i^T + (g_i . g_j) I).
                        let dot = sample.gradient[i].dot(sample.gradient[j]);
                        for a in 0..3 {
                            for b in 0..3 {
                                let diagonal = if a == b { dot } else { 0. };
                                stiffness[(3 * i + a) * 30 + 3 * j + b] += weight
                                    * (lambda * g[i][a] * g[j][b]
                                        + mu * (g[i][b] * g[j][a] + diagonal));
                            }
                        }
                    }
                }
            }
        }
        if !stiffness.iter().all(|x| x.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(Self {
            reference,
            material,
            volume,
            stiffness,
            corners_inverse,
            compiled_quirks,
        })
    }

    /// The ten reference node positions.
    pub fn reference(&self) -> &[Vec3; 10] {
        &self.reference
    }

    /// `GetMaterial`.
    pub fn material(&self) -> &Material {
        &self.material
    }

    /// `GetMatrB(point)`: the strain matrix in 1/m of the reference shape at one of the four Gauss points of the
    /// stiffness, rows xx, yy, zz, xy, yz, xz with the engineering shear. `None` for another point.
    ///
    /// The compiled class computes this matrix from the corner nodes and its own Jacobian; the two agree for straight
    /// edges and differ for curved ones (see `compiled.rs`). An element with `compiled_quirks` returns the compiled one.
    pub fn strain_matrix(&self, point: usize) -> Option<[[f64; 30]; 6]> {
        let (low, high) = if self.compiled_quirks {
            COMPILED_RULE
        } else {
            exact_rule()
        };
        let mut z = [low; 4];
        *z.get_mut(point)? = high;
        if self.compiled_quirks {
            return Some(compiled::matrix_b(&self.reference, z).0);
        }
        let mut b = [[0.; 30]; 6];
        let g = quadratic::evaluate(&self.reference, z).ok()?.gradient;
        for (n, g) in g.iter().enumerate() {
            let [x, y, z] = [3 * n, 3 * n + 1, 3 * n + 2];
            (b[0][x], b[1][y], b[2][z]) = (g.x, g.y, g.z);
            (b[3][x], b[3][y]) = (g.y, g.x);
            (b[4][y], b[4][z]) = (g.z, g.y);
            (b[5][x], b[5][z]) = (g.z, g.x);
        }
        Some(b)
    }

    /// Volume of the corner tetrahedron in m³ (`GetVolume`).
    pub fn volume(&self) -> f64 {
        self.volume
    }

    /// Local stiffness matrix, 30 x 30 row-major in N/m (`StiffnessMatrix`).
    pub fn stiffness(&self) -> &[f64] {
        &self.stiffness
    }

    fn lumped_mass(&self) -> f64 {
        self.volume * self.material.density / 10.
    }

    /// Element rotation `A`, row-major (`UpdateRotation`).
    pub fn rotation(&self, positions: &[Vec3; 10]) -> Result<[[f64; 3]; 3], LinearError> {
        if !positions.iter().all(|p| p.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let d = [1, 2, 3].map(|i| positions[i] - positions[0]);
        // F = [p1-p0, p2-p0, p3-p0] [X1-X0, X2-X0, X3-X0]^-1.
        let f = std::array::from_fn(|r| {
            std::array::from_fn(|c| (0..3).map(|k| d[k][r] * self.corners_inverse[k][c]).sum())
        });
        let polar =
            polar_decomposition(&f, Options::default()).ok_or(LinearError::NumericalBreakdown)?;
        let sign = if polar.det < 0. { -1. } else { 1. };
        Ok(polar.q.map(|row| row.map(|x| sign * x)))
    }

    fn times_stiffness(&self, d: &[f64; 30]) -> [f64; 30] {
        std::array::from_fn(|i| (0..30).map(|j| self.stiffness[i * 30 + j] * d[j]).sum())
    }

    fn displacement(
        a: &[[f64; 3]; 3],
        positions: &[Vec3; 10],
        reference: &[Vec3; 10],
    ) -> [f64; 30] {
        std::array::from_fn(|i| {
            let u = Matrix(*a).transpose() * positions[i / 3] - reference[i / 3];
            [u.x, u.y, u.z][i % 3]
        })
    }

    /// Internal forces in N: `-C (K u + beta K u' + alpha m u')` with the
    /// local displacements and velocities (`ComputeInternalForces`).
    pub fn internal_forces(
        &self,
        positions: &[Vec3; 10],
        velocities: &[Vec3; 10],
    ) -> Result<[f64; 30], LinearError> {
        if !velocities.iter().all(|v| v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let a = self.rotation(positions)?;
        let u = Self::displacement(&a, positions, &self.reference);
        let v: [f64; 30] = std::array::from_fn(|i| {
            let w = Matrix(a).transpose() * velocities[i / 3];
            [w.x, w.y, w.z][i % 3]
        });
        let ku = self.times_stiffness(&u);
        let kv = self.times_stiffness(&v);
        let damping_mass = self.lumped_mass() * self.material.rayleigh_alpha;
        let local: [f64; 30] = std::array::from_fn(|i| {
            -(ku[i] + (self.material.rayleigh_beta * kv[i] + damping_mass * v[i]))
        });
        let mut out = [0.; 30];
        for n in 0..10 {
            let f = Matrix(a) * Vec3::new(local[3 * n], local[3 * n + 1], local[3 * n + 2]);
            out[3 * n..3 * n + 3].copy_from_slice(&[f.x, f.y, f.z]);
        }
        out.iter()
            .all(|x| x.is_finite())
            .then_some(out)
            .ok_or(LinearError::NumericalBreakdown)
    }

    /// `(Kfactor + Rfactor beta) C K C^T + (Mfactor + Rfactor alpha) m I`,
    /// 30 x 30 row-major (`ComputeKRMmatricesGlobal`).
    pub fn krm(
        &self,
        positions: &[Vec3; 10],
        kfactor: f64,
        rfactor: f64,
        mfactor: f64,
    ) -> Result<Vec<f64>, LinearError> {
        if ![kfactor, rfactor, mfactor].iter().all(|x| x.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let a = self.rotation(positions)?;
        let factor = kfactor + rfactor * self.material.rayleigh_beta;
        let mut h = vec![0.; 900];
        for bi in 0..10 {
            for bj in 0..10 {
                // A K_ij A^T for the 3 x 3 block.
                let block = |r: usize, c: usize| self.stiffness[(3 * bi + r) * 30 + 3 * bj + c];
                let ak: [[f64; 3]; 3] = std::array::from_fn(|r| {
                    std::array::from_fn(|c| (0..3).map(|k| a[r][k] * block(k, c)).sum())
                });
                for r in 0..3 {
                    for c in 0..3 {
                        let akat: f64 = (0..3).map(|k| ak[r][k] * a[c][k]).sum();
                        h[(3 * bi + r) * 30 + 3 * bj + c] = factor * akat;
                    }
                }
            }
        }
        let mass = mfactor + rfactor * self.material.rayleigh_alpha;
        if mass != 0. {
            let lumped = self.lumped_mass();
            for i in 0..30 {
                h[i * 31] += mass * lumped;
            }
        }
        h.iter()
            .all(|x| x.is_finite())
            .then_some(h)
            .ok_or(LinearError::NumericalBreakdown)
    }

    /// Engineering strain `[xx, yy, zz, xy, yz, xz]` (the row order of the
    /// B matrix; `ChStrainTensor` names entries 3 and 5 YZ and XY) in the
    /// reference frame at volume coordinates `z` (corner order), and the
    /// stress `D` times it in Pa (`GetStrain`, `GetStress`).
    pub fn strain_stress(
        &self,
        positions: &[Vec3; 10],
        z: [f64; 4],
    ) -> Result<([f64; 6], [f64; 6]), LinearError> {
        let a = self.rotation(positions)?;
        let u = Self::displacement(&a, positions, &self.reference);
        if self.compiled_quirks {
            if !z.iter().all(|x| x.is_finite()) {
                return Err(LinearError::InvalidInput);
            }
            // ComputeJacobian reads the current node positions, so GetStrain
            // applies the B matrix of the deformed and rotated shape to the
            // displacements of the reference frame (ChElementTetraCorot_10.cpp:118, 506).
            let (b, _) = compiled::matrix_b(positions, z);
            let e: [f64; 6] = std::array::from_fn(|r| (0..30).map(|c| b[r][c] * u[c]).sum());
            let d = elasticity(self.material.young, self.material.poisson);
            let s: [f64; 6] = std::array::from_fn(|r| (0..6).map(|c| d[r][c] * e[c]).sum());
            // A singular compiled Jacobian at these coordinates divides by zero.
            if !e.iter().chain(&s).all(|x| x.is_finite()) {
                return Err(LinearError::NumericalBreakdown);
            }
            return Ok((e, s));
        }
        let g = quadratic::evaluate(&self.reference, z)?.gradient;
        let mut e = [0.; 6];
        for (n, grad) in g.iter().enumerate() {
            let d = Vec3::new(u[3 * n], u[3 * n + 1], u[3 * n + 2]);
            e[0] += grad.x * d.x;
            e[1] += grad.y * d.y;
            e[2] += grad.z * d.z;
            e[3] += grad.y * d.x + grad.x * d.y;
            e[4] += grad.z * d.y + grad.y * d.z;
            e[5] += grad.z * d.x + grad.x * d.z;
        }
        let (lambda, mu) = lame(self.material.young, self.material.poisson)?;
        let trace = e[0] + e[1] + e[2];
        let s = [
            lambda * trace + 2. * mu * e[0],
            lambda * trace + 2. * mu * e[1],
            lambda * trace + 2. * mu * e[2],
            mu * e[3],
            mu * e[4],
            mu * e[5],
        ];
        Ok((e, s))
    }

    /// `ComputeNF`: the load `N^T F` of a force density at volume coordinates
    /// `u, v, w` in 0..1, and `detJ = 6 V`.
    pub fn load(&self, u: f64, v: f64, w: f64, force: Vec3) -> Option<([f64; 30], f64)> {
        if ![u, v, w].iter().all(|x| x.is_finite()) || !force.is_finite() {
            return None;
        }
        let n = shape_functions(u, v, w);
        let q = std::array::from_fn(|i| n[i / 3] * [force.x, force.y, force.z][i % 3]);
        Some((q, 6. * self.volume))
    }
}
