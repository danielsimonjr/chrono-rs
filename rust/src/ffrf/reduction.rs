//! Craig–Bampton reduction of a displacement-only FE model to the constant operators of a floating frame of reference
//! body, and the offline recovery of its deformed state (ChFfrfReduction.h, ChFfrfReduction.cpp; Project Chrono,
//! BSD-3-Clause).
//!
//! Units are those of the model and nothing is converted: positions, mass, stiffness and moduli must use one coherent
//! unit system, with angles in radians. The full mass and stiffness are held densely; this port accepts up to
//! [MAX_FULL_COORDINATES] FE coordinates, [MAX_INTERNAL_COORDINATES] internal coordinates and [MAX_REDUCED_COORDINATES]
//! reduced coordinates (the size that [crate::ffrf::Model] evaluates). The C++ solves the fixed-interface modes
//! densely up to 64 internal coordinates and with its Lanczos solver above; this port solves them densely in both
//! cases, keeps the C++ rules for completing a repeated cutoff group and for rejecting a request near the end of the
//! spectrum above 64 internal coordinates, and so returns the same basis to the accuracy of the eigensolvers.
use super::surface::SurfaceBuilder;
use crate::{
    cms::matrix::Mat,
    dense::Cholesky,
    ffrf::measured_limit,
    math::{Frame, Quat, Vec3, Wrench},
};
use std::fmt;

mod mesh;
pub use mesh::{SourceElement, SourceMesh, SourceNode};

/// Largest number of FE velocity coordinates of a reduced model (the rows of `Psi`).
pub const MAX_FULL_COORDINATES: usize = 512;
/// Largest number of internal (not retained) coordinates, solved densely.
pub const MAX_INTERNAL_COORDINATES: usize = 256;
/// Largest number of reduced coordinates `nq`, the limit of the online evaluation [crate::ffrf::Model].
pub const MAX_REDUCED_COORDINATES: usize = crate::dense::MAX_DOF / 3;
/// Internal coordinate count up to which the C++ solves the fixed-interface modes densely (ChFfrfReduction.cpp:782).
pub const DENSE_EIGEN_LIMIT: usize = 64;
/// Relative eigenvalue tolerance of a repeated cutoff group (ChFfrfReduction.cpp:781).
pub const GROUP_TOLERANCE: f64 = 1e-6;

/// Entries `(row, column, value)` of a square sparse matrix of `size` rows; repeated entries add
/// (`ChSparseMatrix` input of ChFfrfReduction::BuildFromMatrices).
#[derive(Clone, Copy, Debug)]
pub struct Triplets<'a> {
    /// Rows and columns.
    pub size: usize,
    /// The entries.
    pub entries: &'a [(usize, usize, f64)],
}

/// A rejected reduction: the message of the C++ exception, or of a limit of this port.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReductionError(pub String);

impl fmt::Display for ReductionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ReductionError {}

pub(super) fn fail<T>(text: impl Into<String>) -> Result<T, ReductionError> {
    Err(ReductionError(text.into()))
}

/// `ChFfrfReducedModel`: the constant online data of a floating-frame body. With `nq` reduced coordinates
/// (`q` = boundary coordinates in boundary order, then fixed-interface amplitudes, then gravity-shape amplitudes),
/// every matrix is row-major.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ReducedModel {
    /// `boundary_reference`: one reference position per boundary node, in frame coordinates.
    pub boundary_reference: Vec<Vec3>,
    /// `boundary_rotations`: reference orientations of xyzrot boundaries; empty for xyz boundaries.
    pub boundary_rotations: Vec<Quat>,
    /// `Mbar`: `nq x nq` reduced mass `Psi^T M Psi`.
    pub mbar: Vec<f64>,
    /// `Kbar`: `nq x nq` reference stiffness `Psi^T K Psi`.
    pub kbar: Vec<f64>,
    /// `Rbar`: `nq x nq` deformation damping; empty means zero.
    pub rbar: Vec<f64>,
    /// `Gamma`: `nq x 6` unnormalized mean axes, `Gamma^T q = 0`.
    pub gamma: Vec<f64>,
    /// `M0`: `(6 + nq)` square `W0^T M W0`, `W0 = [U0, Psi]`.
    pub m0: Vec<f64>,
    /// `C`: `3 nq x (6 + nq)`, the stacked `D_k^T M W0`.
    pub c: Vec<f64>,
    /// `H`: `3 nq` square, the 3 x 3 blocks `D_k^T M D_l`.
    pub h: Vec<f64>,
}

impl ReducedModel {
    /// Number of reduced coordinates `nq`.
    pub fn num_coordinates(&self) -> usize {
        self.kbar.len().isqrt()
    }

    /// The online evaluation of this model ([crate::ffrf::Model], ChFfrfBody::Evaluate).
    pub fn online(&self) -> crate::ffrf::Model<'_> {
        crate::ffrf::Model {
            boundary: &self.boundary_reference,
            rotations: &self.boundary_rotations,
            stiffness: &self.kbar,
            damping: &self.rbar,
            gamma: &self.gamma,
            m0: &self.m0,
            c: &self.c,
            h: &self.h,
        }
    }
}

/// `ChFfrfTetrahedron`: a four-node tetrahedron of a model given as matrices, for stress recovery.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tetrahedron {
    /// `nodes`: node-table indices.
    pub nodes: [u32; 4],
    /// `young_modulus` (a stress).
    pub young_modulus: f64,
    /// `poisson_ratio`, in (-1, 0.5).
    pub poisson_ratio: f64,
}

/// `ChFfrfSolidRecovery`: the constant stress of a linear tetrahedron as a linear map of its nodal displacements.
#[derive(Clone, Debug, PartialEq)]
pub struct SolidRecovery {
    /// `element_index`: source element index, or position in the supplied tetrahedron list.
    pub element_index: u32,
    /// `nodes`: node-table indices.
    pub nodes: [u32; 4],
    /// `stress`: `sigma = stress u_e`, 6 x 12 row-major, order xx, yy, zz, xy, yz, zx in the frame basis.
    pub stress: [[f64; 12]; 6],
}

/// `ChFfrfBeamRecovery`: the linear end loads of an Euler beam as a function of its end displacements and elastic
/// rotation vectors.
#[derive(Clone, Debug, PartialEq)]
pub struct BeamRecovery {
    /// `element_index`: source element index in the mesh.
    pub element_index: u32,
    /// `node_a`, `node_b`: node-table indices of the two ends (both 6-DOF nodes).
    pub node_a: u32,
    pub node_b: u32,
    /// `reference_rotation`: element axes (x along the beam) in the frame basis.
    pub reference_rotation: Quat,
    /// `stiffness`: 12 x 12 element stiffness in element axes, end a then end b, each translation then rotation.
    pub stiffness: [[f64; 12]; 12],
    /// `section_shape`: the section outline for display as polylines of (y, z) points in section axes (the
    /// `ChBeamSectionShape` of the C++, held by its points); empty without a shape.
    pub section_shape: Vec<Vec<[f64; 2]>>,
}

/// `ChFfrfRecoveredBeam`: the end loads and the current section axes of one beam.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RecoveredBeam {
    /// `end_a`, `end_b`: force and moment that the element applies to each end node, in that end's current section
    /// axes (forces in the units of the model, moments in force times length).
    pub end_a: Wrench,
    pub end_b: Wrench,
    /// `rotation_a`, `rotation_b`: absolute orientation of the section axes at each end.
    pub rotation_a: Quat,
    pub rotation_b: Quat,
}

fn section_eta(eta: f64) -> Result<(), ReductionError> {
    if !(-1.0..=1.0).contains(&eta) {
        return fail(format!(
            "FFRF section coordinate eta={} is outside the element",
            crate::cxx_text::fixed_point(eta, 6)
        ));
    }
    Ok(())
}

impl RecoveredBeam {
    /// `Section`: the section load at the element coordinate `eta` in [-1, 1], linear between the positive section
    /// faces of the two ends, so that -1 and 1 return `-end_a` and `end_b` exactly.
    pub fn section(&self, eta: f64) -> Result<Wrench, ReductionError> {
        section_eta(eta)?;
        let (a, b) = (0.5 * (1. - eta), 0.5 * (1. + eta));
        Ok(Wrench {
            force: -self.end_a.force * a + self.end_b.force * b,
            torque: -self.end_a.torque * a + self.end_b.torque * b,
        })
    }

    /// `SectionRotation`: the normalized blend of the two end orientations at `eta`, on the hemisphere of `rotation_a`.
    pub fn section_rotation(&self, eta: f64) -> Result<Quat, ReductionError> {
        section_eta(eta)?;
        let b = if self.rotation_a.dot(self.rotation_b) < 0. {
            self.rotation_b * -1.
        } else {
            self.rotation_b
        };
        let (wa, wb) = (0.5 * (1. - eta), 0.5 * (1. + eta));
        let a = self.rotation_a;
        Ok(Quat {
            w: a.w * wa + b.w * wb,
            x: a.x * wa + b.x * wb,
            y: a.y * wa + b.y * wb,
            z: a.z * wa + b.z * wb,
        }
        .normalized())
    }
}

impl BeamRecovery {
    /// `Recover`: the end loads and section axes at the frame and the end vector `u` (displacement and elastic rotation
    /// vector of end a, then of end b, in frame axes). The moment is `L(theta)` times the moment part of `K u` in the
    /// current section axes, `L` the inverse left Jacobian ([crate::ffrf::inverse_left]).
    pub fn recover(&self, frame: &Frame, u: &[f64; 12]) -> Result<RecoveredBeam, ReductionError> {
        let r = self.reference_rotation;
        let part = |k: usize| Vec3::new(u[k], u[k + 1], u[k + 2]);
        let mut local = [0.; 12];
        let mut theta = [Vec3::ZERO; 2];
        for i in 0..2 {
            theta[i] = part(6 * i + 3);
            if exceeds(theta[i].norm(), std::f64::consts::PI - 1e-6) {
                let node = [self.node_a, self.node_b][i];
                return fail(format!("FFRF recovery: elastic rotation of node {node} reaches the principal chart cut"));
            }
            for (k, v) in [
                r.conjugate().rotate(part(6 * i)),
                r.conjugate().rotate(theta[i]),
            ]
            .into_iter()
            .enumerate()
            {
                local[6 * i + 3 * k..6 * i + 3 * k + 3].copy_from_slice(&[v.x, v.y, v.z]);
            }
        }
        let gradient = self.stiffness.map(|row| crate::dense::dot(&row, &local));
        let mut ends = [(Wrench::default(), Quat::IDENTITY); 2];
        for (i, end) in ends.iter_mut().enumerate() {
            let elastic = crate::rotation_spline::from_rot_vec(theta[i]);
            let g = |k: usize| r.rotate(Vec3::new(gradient[k], gradient[k + 1], gradient[k + 2]));
            let (force, moment) = (g(6 * i), g(6 * i + 3));
            let l = crate::ffrf::inverse_left(theta[i])
                .ok_or_else(|| ReductionError("FFRF recovery: nonfinite rotation".into()))?;
            let lm = Vec3::new(
                l[0][0] * moment.x + l[0][1] * moment.y + l[0][2] * moment.z,
                l[1][0] * moment.x + l[1][1] * moment.y + l[1][2] * moment.z,
                l[2][0] * moment.x + l[2][1] * moment.y + l[2][2] * moment.z,
            );
            end.0 = Wrench {
                force: r.conjugate().rotate(elastic.conjugate().rotate(force)),
                torque: r.conjugate().rotate(lm),
            };
            end.1 = frame.rotation * elastic * r;
        }
        Ok(RecoveredBeam {
            end_a: ends[0].0,
            end_b: ends[1].0,
            rotation_a: ends[0].1,
            rotation_b: ends[1].1,
        })
    }
}

/// `ChFfrfRecoveredState`: the deformed state recovered from a frame and the elastic coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct RecoveredState {
    /// `nodes`: absolute frames in source node order; orientation is meaningful only for xyzrot nodes.
    pub nodes: Vec<Frame>,
    /// `beams`: loads and section axes per [BeamRecovery].
    pub beams: Vec<RecoveredBeam>,
    /// `solids`: stress per [SolidRecovery], frame basis.
    pub solids: Vec<[f64; 6]>,
}

/// `ChFfrfReductionResult`: the reduced model with the offline reduction and recovery data.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ReductionResult {
    /// `model`: the online invariant operators.
    pub model: ReducedModel,
    /// `reference_center`: the source absolute mass center, the origin of the reference frame.
    pub reference_center: Vec3,
    /// `reference_positions`: reference node positions relative to `reference_center`.
    pub reference_positions: Vec<Vec3>,
    /// `reference_rotations`: source orientations, identity for xyz nodes.
    pub reference_rotations: Vec<Quat>,
    /// `M`: full reference mass in common reference axes, row-major (empty after `ChFfrfReduction::ReadFile`).
    pub m: Vec<f64>,
    /// `K`: full reference stiffness, same layout (empty after `ChFfrfReduction::ReadFile`).
    pub k: Vec<f64>,
    /// `Psi`: FE velocity-coordinate rows x `nq` recovery basis, row-major.
    pub psi: Vec<f64>,
    /// `boundary_indices`: source indices in boundary order.
    pub boundary_indices: Vec<u32>,
    /// `node_dof_offsets`: FE row offsets of the nodes, with the terminal size.
    pub node_dof_offsets: Vec<u32>,
    /// `num_gravity_shapes`: independent gravity columns after the dynamic modes.
    pub num_gravity_shapes: u32,
    /// `num_requested_modes`: the requested fixed-interface count.
    pub num_requested_modes: u32,
    /// `num_dynamic_modes`: the retained count after completing the cutoff group.
    pub num_dynamic_modes: u32,
    /// `fixed_interface_eigenvalues`: the retained squared angular frequencies.
    pub fixed_interface_eigenvalues: Vec<f64>,
    /// `beam_recovery`: Euler beams.
    pub beam_recovery: Vec<BeamRecovery>,
    /// `solid_recovery`: linear tetrahedra.
    pub solid_recovery: Vec<SolidRecovery>,
    /// `surface`: the outer triangles of the solid elements ([SurfaceBuilder]).
    pub surface: Vec<[u32; 3]>,
}

fn skew(a: Vec3) -> Mat {
    Mat::from_rows(3, 3, crate::ffrf::skew(a).as_flattened()).unwrap_or_else(|| Mat::zeros(3, 3))
}

// Eigen's stableNorm of the bounding-box diagonal.
fn bounding_box_diagonal(points: &[Vec3]) -> f64 {
    let mut low = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut high = -low;
    for p in points {
        low = Vec3::new(low.x.min(p.x), low.y.min(p.y), low.z.min(p.z));
        high = Vec3::new(high.x.max(p.x), high.y.max(p.y), high.z.max(p.z));
    }
    let d = high - low;
    crate::math::hypot(crate::math::hypot(d.x, d.y), d.z)
}

fn reference_length(points: &[Vec3]) -> Result<f64, ReductionError> {
    let length = bounding_box_diagonal(points);
    if !(length > 0. && length.is_finite()) {
        return fail("FFRF reference bounding box has a nonpositive or nonfinite diagonal");
    }
    Ok(length)
}

// diag(1 / inverse_scale) rigid, with the rotation columns divided by length.
fn scaled_rigid_basis(rigid: &Mat, inverse_scale: &[f64], length: f64) -> Mat {
    let mut s = rigid.clone();
    for (i, &w) in inverse_scale.iter().enumerate() {
        for j in 0..6 {
            let v = s.get(i, j) * (1. / w);
            s.set(i, j, if j >= 3 { v / length } else { v });
        }
    }
    s
}

fn scale_operator(a: &Mat, inverse_scale: &[f64]) -> Mat {
    let mut s = a.clone();
    for i in 0..a.rows() {
        for j in 0..a.cols() {
            let v = s.get(i, j);
            if v != 0. {
                s.set(i, j, v * (inverse_scale[i] * inverse_scale[j]));
            }
        }
    }
    s
}

fn select(a: &Mat, rows: &[usize], cols: &[usize]) -> Mat {
    let mut s = Mat::zeros(rows.len(), cols.len());
    for (i, &r) in rows.iter().enumerate() {
        for (j, &c) in cols.iter().enumerate() {
            s.set(i, j, a.get(r, c));
        }
    }
    s
}

fn factor(a: &Mat, limit: usize) -> Option<Cholesky> {
    Cholesky::with_limit(a.data(), limit).ok()
}

/// A Cholesky factor whose every pivot exceeds 64 n epsilon times its diagonal entry: an exactly singular matrix is
/// refused whatever the sign of its roundoff pivot. The compiled sparse LDLT refuses only a nonpositive pivot, so its
/// outcome on a singular matrix depends on rounding (a positive roundoff pivot passes and the reduction then fails the
/// rigid-motion check); the documented outcome, "singular or indefinite", is the one kept here.
fn factor_definite(a: &Mat, limit: usize) -> Option<Cholesky> {
    let f = factor(a, limit)?;
    let n = a.rows();
    let l = f.lower();
    (0..n)
        .all(|i| l[i * n + i] * l[i * n + i] > 64. * n as f64 * f64::EPSILON * a.get(i, i).abs())
        .then_some(f)
}

fn solve_columns(f: &Cholesky, b: &Mat) -> Option<Mat> {
    let mut x = Mat::zeros(b.rows(), b.cols());
    for j in 0..b.cols() {
        x.set_col(j, &f.solve(&b.col(j)).ok()?);
    }
    Some(x)
}

fn symmetrized(a: &Mat) -> Mat {
    a.add(&a.transpose()).scale(0.5)
}

/// Eigenvalues in ascending order and the mass-orthonormal eigenvectors (columns) of `K phi = lambda M phi`,
/// by the dense modes of [crate::modal::modes]; each eigenvalue is the Rayleigh quotient of its vector.
fn generalized_eigen(k: &Mat, m: &Mat) -> Option<(Vec<f64>, Mat)> {
    let n = k.rows();
    let modes = crate::modal::modes(symmetrized(k).data(), symmetrized(m).data(), n).ok()?;
    let mut vectors = Mat::zeros(n, n);
    let mut values = Vec::with_capacity(n);
    for (j, mode) in modes.iter().enumerate() {
        vectors.set_col(j, &mode.shape);
        let kv = k.mul_vec(&mode.shape);
        let mv = m.mul_vec(&mode.shape);
        values.push(crate::dense::dot(&mode.shape, &kv) / crate::dense::dot(&mode.shape, &mv));
    }
    Some((values, vectors))
}

/// True when `measured` is not within `limit` (also for NaN), the `!(measured <= limit)` of the C++ checks.
fn exceeds(measured: f64, limit: f64) -> bool {
    !matches!(
        measured.partial_cmp(&limit),
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
    )
}

fn same_group(a: f64, b: f64) -> bool {
    (a - b).abs() <= GROUP_TOLERANCE * a.abs().max(b.abs())
}

/// The constant stress operator of a linear isotropic tetrahedron (ChFfrfReduction.cpp:111, AppendSolidRecovery):
/// `sigma = D B u`, engineering shear strains.
fn append_solid_recovery(
    result: &mut ReductionResult,
    tetrahedra: &[Tetrahedron],
    elements: &[u32],
) -> Result<(), ReductionError> {
    let n = result.reference_positions.len();
    for (t, (tet, &element)) in tetrahedra.iter().zip(elements).enumerate() {
        let (e, nu) = (tet.young_modulus, tet.poisson_ratio);
        let mut a = [[0.; 4]; 4];
        for (i, &node) in tet.nodes.iter().enumerate() {
            let node = node as usize;
            if node >= n || result.node_dof_offsets[node + 1] - result.node_dof_offsets[node] != 3 {
                return fail(format!(
                    "FFRF tetrahedron {t} references a node outside the table or with rotations"
                ));
            }
            let p = result.reference_positions[node];
            a[i] = [1., p.x, p.y, p.z];
        }
        let det = determinant4(&a);
        let volume = det.abs() / 6.;
        let mut extent = 0_f64;
        for k in 1..4 {
            let (lo, hi) = a
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), r| {
                    (l.min(r[k]), h.max(r[k]))
                });
            extent = extent.max(hi - lo);
        }
        if !e.is_finite()
            || e <= 0.
            || !nu.is_finite()
            || nu <= -1.
            || nu >= 0.5
            || !matches!(
                volume.partial_cmp(&(1e-12 * extent.powi(3))),
                Some(std::cmp::Ordering::Greater)
            )
        {
            return fail(format!(
                "FFRF tetrahedron {t} is degenerate or has an invalid material; need E > 0, -1 < nu < 0.5 and a nonzero volume"
            ));
        }
        let g = inverse4(&a, det);
        let mut b = [[0.; 12]; 6];
        for i in 0..4 {
            let (gx, gy, gz) = (g[1][i], g[2][i], g[3][i]);
            b[0][3 * i] = gx;
            b[1][3 * i + 1] = gy;
            b[2][3 * i + 2] = gz;
            b[3][3 * i] = gy;
            b[3][3 * i + 1] = gx;
            b[4][3 * i + 1] = gz;
            b[4][3 * i + 2] = gy;
            b[5][3 * i] = gz;
            b[5][3 * i + 2] = gx;
        }
        let lambda = e * nu / ((1. + nu) * (1. - 2. * nu));
        let mu = e / (2. * (1. + nu));
        let mut d = [[0.; 6]; 6];
        for (i, row) in d.iter_mut().enumerate().take(3) {
            row[..3].fill(lambda);
            row[i] = lambda + 2. * mu;
        }
        for (i, row) in d.iter_mut().enumerate().skip(3) {
            row[i] = mu;
        }
        let mut stress = [[0.; 12]; 6];
        for i in 0..6 {
            for j in 0..12 {
                stress[i][j] = (0..6).map(|k| d[i][k] * b[k][j]).sum();
            }
        }
        result.solid_recovery.push(SolidRecovery {
            element_index: element,
            nodes: tet.nodes,
            stress,
        });
    }
    Ok(())
}

fn minor3(a: &[[f64; 4]; 4], skip_row: usize, skip_col: usize) -> f64 {
    let r: Vec<usize> = (0..4).filter(|&i| i != skip_row).collect();
    let c: Vec<usize> = (0..4).filter(|&j| j != skip_col).collect();
    let m = |i: usize, j: usize| a[r[i]][c[j]];
    m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1))
        - m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0))
        + m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0))
}

fn determinant4(a: &[[f64; 4]; 4]) -> f64 {
    (0..4)
        .map(|j| if j % 2 == 0 { 1. } else { -1. } * a[0][j] * minor3(a, 0, j))
        .sum()
}

// The cofactor inverse; column i holds the coefficients of shape function i.
fn inverse4(a: &[[f64; 4]; 4], det: f64) -> [[f64; 4]; 4] {
    let mut inv = [[0.; 4]; 4];
    for (i, row) in inv.iter_mut().enumerate() {
        for (j, x) in row.iter_mut().enumerate() {
            let sign = if (i + j) % 2 == 0 { 1. } else { -1. };
            *x = sign * minor3(a, j, i) / det;
        }
    }
    inv
}

/// `ChFfrfReduction`: Craig–Bampton reduction of an unconstrained, unstressed FE model, given as matrices or as a
/// [SourceMesh].
pub struct Reduction;

impl Reduction {
    /// `BuildFromMatrices`: reduce a displacement-only model given as matrices, for example assembled by a
    /// Nastran-family code. `positions`: N absolute reference node positions. `mass`, `stiffness`: the 3N square
    /// reference mass and stiffness, row and column `3 i + k` for node `i` and
    /// axis `k`; repeated entries add. `boundary`: node indices to retain, in boundary order. `num_modes`
    /// fixed-interface modes are retained (more when the cutoff falls inside a repeated group); with `gravity_shapes`,
    /// up to three mass-orthonormal residual gravity shapes follow. `tetrahedra` add stress recovery and the surface.
    pub fn build_from_matrices(
        positions: &[Vec3],
        mass: Triplets,
        stiffness: Triplets,
        boundary: &[u32],
        num_modes: u32,
        gravity_shapes: bool,
        tetrahedra: &[Tetrahedron],
    ) -> Result<ReductionResult, ReductionError> {
        let n = positions.len();
        if !positions.iter().all(|p| p.is_finite()) || boundary.len() < 3 || boundary.len() > n {
            return fail(
                "FFRF node table is not a finite N x 3 array or the boundary count is out of range",
            );
        }
        let size = 3 * n;
        if size > MAX_FULL_COORDINATES
            || mass.size > MAX_FULL_COORDINATES
            || stiffness.size > MAX_FULL_COORDINATES
        {
            return fail(format!(
                "FFRF model has {size} FE coordinates, above the limit {MAX_FULL_COORDINATES} of this port"
            ));
        }
        let assemble = |t: Triplets| -> Option<Mat> {
            if t.size != size {
                return None;
            }
            let mut a = Mat::zeros(size, size);
            for &(r, c, v) in t.entries {
                if r >= size || c >= size || !v.is_finite() {
                    return None;
                }
                a.add_at(r, c, v);
            }
            a.is_finite().then_some(a)
        };
        let (Some(m), Some(k)) = (assemble(mass), assemble(stiffness)) else {
            return fail("FFRF mass or stiffness is nonfinite or does not match the node table; expected 3N x 3N, row 3i + k for node i and axis k");
        };
        let length = reference_length(positions)?;
        let mut mean = Vec3::ZERO;
        for &p in positions {
            mean += p;
        }
        mean /= n as f64;
        let mut rigid = Mat::zeros(size, 6);
        for (i, &p) in positions.iter().enumerate() {
            rigid.set_block(3 * i, 0, &Mat::identity(3));
            rigid.set_block(3 * i, 3, &skew((p - mean) / length).scale(-1.));
        }
        let rigid_error = k.mul(&rigid).norm();
        let rigid_limit = 1e-10 * k.norm() * rigid.norm();
        if exceeds(rigid_error, rigid_limit) {
            return fail(format!(
                "FFRF stiffness does not annihilate all six rigid motions of the node table{}",
                measured_limit(rigid_error, rigid_limit)
            ));
        }
        let mut result = ReductionResult {
            reference_positions: positions.to_vec(),
            reference_rotations: vec![Quat::IDENTITY; n],
            node_dof_offsets: (0..=n as u32).map(|i| 3 * i).collect(),
            m: m.data().to_vec(),
            k: k.data().to_vec(),
            ..Default::default()
        };
        let order: Vec<u32> = (0..tetrahedra.len() as u32).collect();
        append_solid_recovery(&mut result, tetrahedra, &order)?;
        let points: Vec<[f64; 3]> = positions.iter().map(|p| [p.x, p.y, p.z]).collect();
        let mut surface = SurfaceBuilder::default();
        for tet in tetrahedra {
            surface.add_tetrahedron(tet.nodes, &points);
        }
        result.surface = surface.build(&points).unwrap_or_default();
        let mut retained = vec![false; n];
        for (index, &id) in boundary.iter().enumerate() {
            if id as usize >= n || retained[id as usize] {
                return fail(format!(
                    "FFRF boundary node {index} is out of range or duplicated"
                ));
            }
            retained[id as usize] = true;
            result.boundary_indices.push(id);
        }
        Self::reduce(result, m, k, num_modes, gravity_shapes, false, length)
    }

    /// `Reduce`: the shared reduction of assembled operators (ChFfrfReduction.cpp:681).
    fn reduce(
        mut result: ReductionResult,
        m: Mat,
        k: Mat,
        num_modes: u32,
        gravity_shapes: bool,
        boundary_rotations: bool,
        length: f64,
    ) -> Result<ReductionResult, ReductionError> {
        let n = result.reference_positions.len();
        let offsets: Vec<usize> = result
            .node_dof_offsets
            .iter()
            .map(|&o| o as usize)
            .collect();
        let nv = offsets[n];
        let stride = if boundary_rotations { 6 } else { 3 };
        let nb = stride * result.boundary_indices.len();
        if !m.is_finite() || !k.is_finite() || m.norm() == 0. || k.norm() == 0. {
            return fail("FFRF assembled element operators are zero or nonfinite");
        }
        let mut inverse_scale = vec![1.; nv];
        for i in 0..n {
            if offsets[i + 1] - offsets[i] == 6 {
                inverse_scale[offsets[i] + 3..offsets[i] + 6].fill(1. / length);
            }
        }
        for (matrix, name) in [(&m, "mass"), (&k, "stiffness")] {
            let scaled = scale_operator(matrix, &inverse_scale);
            let error = scaled.sub(&scaled.transpose()).norm();
            let limit = 1e-12 * scaled.norm();
            if exceeds(error, limit) {
                return fail(format!(
                    "FFRF assembled reference {name} is nonsymmetric{}",
                    measured_limit(error, limit)
                ));
            }
        }
        let m = symmetrized(&m);
        let k = symmetrized(&k);
        // Exact translational kinetic energy requires scalar-times-identity blocks.
        let mut owner = vec![0; nv];
        let mut component = vec![0; nv];
        for i in 0..n {
            for row in offsets[i]..offsets[i + 1] {
                owner[row] = i;
                component[row] = row - offsets[i];
            }
        }
        let mut weights = vec![0.; n];
        let mass_tolerance = 1e-12 * scale_operator(&m, &inverse_scale).norm();
        let mut checked = std::collections::HashSet::new();
        for row in 0..nv {
            for col in 0..nv {
                let value = m.get(row, col);
                if value == 0. {
                    continue;
                }
                let (i, j, a, b) = (owner[row], owner[col], component[row], component[col]);
                if a < 3 && b < 3 {
                    if checked.insert((i, j)) {
                        let (ri, rj) = (offsets[i], offsets[j]);
                        let scalar = m.get(ri, rj);
                        for x in 0..3 {
                            for y in 0..3 {
                                let error = (m.get(ri + x, rj + y)
                                    - if x == y { scalar } else { 0. })
                                .abs();
                                if exceeds(error, mass_tolerance) {
                                    return fail(format!(
                                        "FFRF node pair ({i}, {j}) has anisotropic translational mass{}",
                                        measured_limit(error, mass_tolerance)
                                    ));
                                }
                            }
                        }
                    }
                    if a == 0 && b == 0 {
                        weights[j] += value;
                    }
                } else if a < 3 || b < 3 {
                    let error = value.abs() * inverse_scale[row] * inverse_scale[col];
                    if exceeds(error, mass_tolerance) {
                        return fail(format!(
                            "FFRF node pair ({i}, {j}) has translation-rotation mass coupling{}",
                            measured_limit(error, mass_tolerance)
                        ));
                    }
                }
            }
        }
        if factor(&m, MAX_FULL_COORDINATES).is_none() {
            return fail("FFRF assembled FE mass is not positive definite");
        }
        let total: f64 = weights.iter().sum();
        let mut center = Vec3::ZERO;
        for (p, w) in result.reference_positions.iter().zip(&weights) {
            center += *p * *w;
        }
        result.reference_center = center / total;
        let c = result.reference_center;
        result.reference_positions.iter_mut().for_each(|p| *p -= c);
        let mut retained = vec![false; n];
        let mut b = Vec::new();
        for &id in &result.boundary_indices {
            retained[id as usize] = true;
            b.extend((0..stride).map(|x| offsets[id as usize] + x));
        }
        let mut internal = Vec::new();
        for i in 0..n {
            for kk in offsets[i]..offsets[i + 1] {
                if !retained[i] || kk >= offsets[i] + stride {
                    internal.push(kk);
                }
            }
        }
        let mut num_modes = num_modes as usize;
        if num_modes > internal.len() {
            return fail("FFRF requested mode count exceeds the internal coordinate count");
        }
        if internal.len() > MAX_INTERNAL_COORDINATES {
            return fail(format!(
                "FFRF model has {} internal coordinates, above the limit {MAX_INTERNAL_COORDINATES} of this port",
                internal.len()
            ));
        }
        let planned = nb + num_modes + if gravity_shapes { 3 } else { 0 };
        if planned > MAX_REDUCED_COORDINATES && nb + num_modes > MAX_REDUCED_COORDINATES {
            return fail(format!(
                "FFRF reduced coordinate count {} exceeds the limit {MAX_REDUCED_COORDINATES} of this port",
                nb + num_modes
            ));
        }
        result.num_requested_modes = num_modes as u32;
        let requested = num_modes;
        let mut psi = Mat::zeros(nv, nb);
        for (i, &row) in b.iter().enumerate() {
            psi.set(row, i, 1.);
        }
        if !internal.is_empty() {
            let kii = select(&k, &internal, &internal);
            let Some(fk) = factor_definite(&kii, MAX_INTERNAL_COORDINATES) else {
                return fail("FFRF fixed-interface stiffness is singular or indefinite; the boundary must restrain all internal rigid motions and mechanisms");
            };
            let kib = select(&k, &internal, &b).scale(-1.);
            let singular = || {
                ReductionError("FFRF fixed-interface stiffness is singular or indefinite; the boundary must restrain all internal rigid motions and mechanisms".into())
            };
            let mut si = solve_columns(&fk, &kib).ok_or_else(singular)?;
            // One step of iterative refinement, as compiled (ChFfrfReduction.cpp:774).
            let residual = kib.sub(&kii.mul(&si));
            si = si.add(&solve_columns(&fk, &residual).ok_or_else(singular)?);
            for (i, &row) in internal.iter().enumerate() {
                for j in 0..nb {
                    psi.set(row, j, si.get(i, j));
                }
            }
            let mii = select(&m, &internal, &internal);
            let mut modes = Mat::zeros(internal.len(), 0);
            if num_modes > 0 {
                let ni = internal.len();
                if ni > DENSE_EIGEN_LIMIT && num_modes >= ni - 1 {
                    return fail("FFRF sparse eigensolution has fewer than two unretained internal coordinates");
                }
                let Some((values, vectors)) = generalized_eigen(&kii, &mii) else {
                    return fail(if ni <= DENSE_EIGEN_LIMIT {
                        "FFRF tiny fixed-interface eigensolution failed"
                    } else {
                        "FFRF sparse fixed-interface eigensolution did not converge"
                    });
                };
                if ni <= DENSE_EIGEN_LIMIT {
                    while num_modes < ni && same_group(values[requested - 1], values[num_modes]) {
                        num_modes += 1;
                    }
                } else {
                    // The lookahead of the Lanczos path (ChFfrfReduction.cpp:811-831) over the complete spectrum.
                    let mut probe = num_modes;
                    loop {
                        let next = (ni - 2).min(probe + 4);
                        if next <= probe {
                            return fail("FFRF cutoff group reaches the uncertifiable end of the sparse spectrum; request fewer modes");
                        }
                        probe = next;
                        let mut complete = requested;
                        while complete < probe
                            && same_group(values[requested - 1], values[complete])
                        {
                            complete += 1;
                        }
                        if complete == probe {
                            continue;
                        }
                        num_modes = num_modes.max(complete);
                        break;
                    }
                }
                if !values[..num_modes].iter().all(|v| v.is_finite()) || values[0] <= 0. {
                    return fail("FFRF fixed-interface eigensolution is nonpositive or nonfinite");
                }
                if nb + num_modes > MAX_REDUCED_COORDINATES {
                    return fail(format!(
                        "FFRF reduced coordinate count {} exceeds the limit {MAX_REDUCED_COORDINATES} of this port",
                        nb + num_modes
                    ));
                }
                result.num_dynamic_modes = num_modes as u32;
                result.fixed_interface_eigenvalues = values[..num_modes].to_vec();
                modes = vectors.block(0, 0, ni, num_modes);
                // The sign of each mode makes its largest entry (the first of equal ones) positive.
                for j in 0..num_modes {
                    let col = modes.col(j);
                    let pivot =
                        (0..ni).fold(0, |p, i| if col[i].abs() > col[p].abs() { i } else { p });
                    if col[pivot] < 0. {
                        modes.set_col(j, &col.iter().map(|v| -v).collect::<Vec<_>>());
                    }
                }
            }
            let mut columns = modes.clone();
            if gravity_shapes {
                let mut fi = Mat::zeros(internal.len(), 3);
                for (i, &row) in internal.iter().enumerate() {
                    for axis in 0..3 {
                        // Row of M times the translation field of the axis.
                        let mut load = 0.;
                        for &offset in &offsets[..n] {
                            load += m.get(row, offset + axis);
                        }
                        fi.set(i, axis, load);
                    }
                }
                let responses = solve_columns(&fk, &fi).ok_or_else(singular)?;
                let mut gravity = Vec::new();
                for axis in 0..3 {
                    let mut shape = responses.col(axis);
                    let norm = |s: &[f64]| crate::dense::dot(s, &mii.mul_vec(s));
                    let original = norm(&shape).sqrt();
                    for _ in 0..2 {
                        let projection = columns.tr_mul_vec(&mii.mul_vec(&shape));
                        let correction = columns.mul_vec(&projection);
                        shape.iter_mut().zip(&correction).for_each(|(s, c)| *s -= c);
                    }
                    let residual = norm(&shape).max(0.).sqrt();
                    if residual > 1e-10 * original {
                        let unit: Vec<f64> = shape.iter().map(|v| v / residual).collect();
                        let mut grown = Mat::zeros(internal.len(), columns.cols() + 1);
                        grown.set_block(0, 0, &columns);
                        grown.set_col(columns.cols(), &unit);
                        columns = grown;
                        gravity.push(unit);
                    }
                }
                result.num_gravity_shapes = gravity.len() as u32;
            }
            let mut grown = Mat::zeros(nv, nb + columns.cols());
            grown.set_block(0, 0, &psi);
            for (i, &row) in internal.iter().enumerate() {
                for j in 0..columns.cols() {
                    grown.set(row, nb + j, columns.get(i, j));
                }
            }
            psi = grown;
        }
        let nq = psi.cols();
        if nq > MAX_REDUCED_COORDINATES {
            return fail(format!(
                "FFRF reduced coordinate count {nq} exceeds the limit {MAX_REDUCED_COORDINATES} of this port"
            ));
        }
        let mut u0 = Mat::zeros(nv, 6);
        for (i, &p) in result.reference_positions.iter().enumerate() {
            let row = offsets[i];
            u0.set_block(row, 0, &Mat::identity(3));
            u0.set_block(row, 3, &skew(p).scale(-1.));
            if offsets[i + 1] - row == 6 {
                u0.set_block(row + 3, 3, &Mat::identity(3));
            }
        }
        let mut ubar = Mat::zeros(nq, 6);
        result.model.boundary_reference = result
            .boundary_indices
            .iter()
            .map(|&id| result.reference_positions[id as usize])
            .collect();
        for (i, &id) in result.boundary_indices.iter().enumerate() {
            ubar.set_block(stride * i, 0, &u0.block(offsets[id as usize], 0, stride, 6));
        }
        let rigid_residual = scaled_rigid_basis(&psi.mul(&ubar).sub(&u0), &inverse_scale, length)
            .norm()
            / scaled_rigid_basis(&u0, &inverse_scale, length).norm();
        if exceeds(rigid_residual, 1e-8) {
            return fail(format!(
                "FFRF recovery basis cannot reproduce all six rigid motions{}; on a very fine mesh between boundary nodes this is roundoff in the static shapes: split the body (substructuring) or coarsen the mesh; otherwise check for incompatible reference elements or a boundary that does not determine a frame",
                measured_limit(rigid_residual, 1e-8)
            ));
        }
        let mbar = psi.tr_mul(&m.mul(&psi));
        let kbar = psi.tr_mul(&k.mul(&psi));
        let gamma = mbar.mul(&ubar);
        if Cholesky::new(symmetrized(&ubar.tr_mul(&gamma)).data()).is_err() {
            return fail("FFRF rigid-body mass matrix is singular; give the body mass in three dimensions or rotary inertia");
        }
        let mut w0 = Mat::zeros(nv, 6 + nq);
        w0.set_block(0, 0, &u0);
        w0.set_block(0, 6, &psi);
        let mut d = Mat::zeros(nv, 3 * nq);
        for kk in 0..nq {
            for &row in &offsets[..n] {
                let v = Vec3::new(psi.get(row, kk), psi.get(row + 1, kk), psi.get(row + 2, kk));
                d.set_block(row, 3 * kk, &skew(v).scale(-1.));
            }
        }
        let mw = m.mul(&w0);
        result.model.m0 = w0.tr_mul(&mw).data().to_vec();
        result.model.c = d.tr_mul(&mw).data().to_vec();
        result.model.h = d.tr_mul(&m.mul(&d)).data().to_vec();
        result.model.mbar = mbar.data().to_vec();
        result.model.kbar = kbar.data().to_vec();
        result.model.gamma = gamma.data().to_vec();
        result.psi = psi.data().to_vec();
        result.m = m.data().to_vec();
        result.k = k.data().to_vec();
        Ok(result)
    }

    /// `SetRayleighDamping`: `Rbar = alpha Mbar + beta Kbar`, symmetrized, with `alpha` an inverse time and `beta` a
    /// time. Rejects a negative or non-finite coefficient with the model unchanged.
    pub fn set_rayleigh_damping(
        model: &mut ReducedModel,
        alpha: f64,
        beta: f64,
    ) -> Result<(), ReductionError> {
        if !alpha.is_finite() || !beta.is_finite() || alpha < 0. || beta < 0. {
            return fail("FFRF Rayleigh alpha or beta is negative or nonfinite");
        }
        let nq = model.num_coordinates();
        let (Some(mbar), Some(kbar)) = (
            Mat::from_rows(nq, nq, &model.mbar),
            Mat::from_rows(nq, nq, &model.kbar),
        ) else {
            return fail("FFRF damping operators have invalid dimensions or nonfinite values");
        };
        model.rbar = symmetrized(&mbar.scale(alpha).add(&kbar.scale(beta)))
            .data()
            .to_vec();
        Ok(())
    }

    /// `SetModalDamping`: a uniform damping ratio on the free-free, mean-axis-constrained elastic modes, with zero
    /// rigid damping. Rejects invalid input with the model unchanged.
    pub fn set_modal_damping(
        model: &mut ReducedModel,
        damping_ratio: f64,
    ) -> Result<(), ReductionError> {
        if !damping_ratio.is_finite() || damping_ratio < 0. {
            return fail("FFRF damping ratio is negative or nonfinite");
        }
        let nq = model.num_coordinates();
        let (Some(mbar), Some(kbar), Some(gamma)) = (
            Mat::from_rows(nq, nq, &model.mbar),
            Mat::from_rows(nq, nq, &model.kbar),
            Mat::from_rows(nq, 6, &model.gamma),
        ) else {
            return fail("FFRF damping operators have invalid dimensions or nonfinite values");
        };
        if nq < 6 || nq * nq != model.kbar.len() {
            return fail("FFRF damping operators have invalid dimensions or nonfinite values");
        }
        // Normalized mean-axis rows, then an orthonormal basis of their span and of its complement.
        let mut axes: Vec<Vec<f64>> = Vec::new();
        let mut rows = Vec::new();
        for i in 0..6 {
            let row = gamma.col(i);
            let norm = row.iter().fold(0_f64, |s, v| crate::math::hypot(s, *v));
            if !row.iter().all(|v| v.is_finite()) || norm == 0. {
                return fail(format!("FFRF mean-axis row {i} is invalid"));
            }
            rows.push(row.iter().map(|v| v / norm).collect::<Vec<f64>>());
        }
        let orthogonalize = |v: &mut Vec<f64>, basis: &[Vec<f64>]| {
            for _ in 0..2 {
                for q in basis {
                    let overlap = crate::dense::dot(q, v);
                    v.iter_mut().zip(q).for_each(|(x, y)| *x -= overlap * y);
                }
            }
            crate::dense::dot(v, v).sqrt()
        };
        for row in &rows {
            let mut v = row.clone();
            let norm = orthogonalize(&mut v, &axes);
            if norm <= 1e-12 * nq as f64 {
                return fail("FFRF damping found dependent mean axes");
            }
            axes.push(v.iter().map(|x| x / norm).collect());
        }
        if nq == 6 {
            model.rbar = vec![0.; nq * nq];
            return Ok(());
        }
        let mut null: Vec<Vec<f64>> = Vec::new();
        for j in 0..nq {
            let mut v = vec![0.; nq];
            v[j] = 1.;
            let mut basis = axes.clone();
            basis.extend(null.iter().cloned());
            let norm = orthogonalize(&mut v, &basis);
            if norm > 0.5 {
                null.push(v.iter().map(|x| x / norm).collect());
            }
            if null.len() == nq - 6 {
                break;
            }
        }
        let mut basis = Mat::zeros(nq, null.len());
        for (j, v) in null.iter().enumerate() {
            basis.set_col(j, v);
        }
        let kr = basis.tr_mul(&kbar.mul(&basis));
        let mr = basis.tr_mul(&mbar.mul(&basis));
        let Some((values, vectors)) = generalized_eigen(&kr, &mr) else {
            return fail("FFRF damping found a nonpositive or nonfinite elastic eigensolution");
        };
        if !values.iter().all(|v| v.is_finite()) || values[0] <= 0. {
            return fail("FFRF damping found a nonpositive or nonfinite elastic eigensolution");
        }
        let mass_modes = mbar.mul(&basis).mul(&vectors);
        let mut scaled = mass_modes.clone();
        for (j, &v) in values.iter().enumerate() {
            let s = 2. * damping_ratio * v.sqrt();
            scaled.set_col(
                j,
                &mass_modes.col(j).iter().map(|x| x * s).collect::<Vec<_>>(),
            );
        }
        let rbar = symmetrized(&scaled.mul(&mass_modes.transpose()));
        if !rbar.is_finite() {
            return fail("FFRF damping matrix is nonfinite");
        }
        model.rbar = rbar.data().to_vec();
        Ok(())
    }
}

impl ReductionResult {
    /// Number of reduced coordinates `nq` (the columns of `Psi`).
    pub fn num_coordinates(&self) -> usize {
        self.model.num_coordinates()
    }

    /// `Psi q`: the FE displacements and small rotations of all nodes in frame axes.
    pub fn displacements(&self, q: &[f64]) -> Option<Vec<f64>> {
        let nq = self.num_coordinates();
        let rows = *self.node_dof_offsets.last()? as usize;
        if q.len() != nq || !q.iter().all(|x| x.is_finite()) || self.psi.len() != rows * nq {
            return None;
        }
        Some(
            self.psi
                .chunks_exact(nq.max(1))
                .take(rows)
                .map(|row| crate::dense::dot(row, q))
                .collect(),
        )
    }

    /// `Recover`: positions `x_F + R_F (X + Psi q)` and orientations `R_F Exp(theta) R_0` of the nodes and the
    /// constant stresses of the tetrahedra, at the frame and the complete elastic coordinates `q`.
    pub fn recover(&self, frame: &Frame, q: &[f64]) -> Result<RecoveredState, ReductionError> {
        let Some(u) = self.displacements(q) else {
            return fail("FFRF recovery q is nonfinite or incomplete");
        };
        let mut nodes = Vec::with_capacity(self.reference_positions.len());
        for (i, &x) in self.reference_positions.iter().enumerate() {
            let row = self.node_dof_offsets[i] as usize;
            let local = x + Vec3::new(u[row], u[row + 1], u[row + 2]);
            let mut rotation = frame.rotation;
            if self.node_dof_offsets[i + 1] as usize - row == 6 {
                let elastic = crate::rotation_spline::from_rot_vec(Vec3::new(
                    u[row + 3],
                    u[row + 4],
                    u[row + 5],
                ));
                rotation = rotation * elastic * self.reference_rotations[i];
            }
            nodes.push(Frame::new(
                frame.position + frame.rotation.rotate(local),
                rotation,
            ));
        }
        let mut beams = Vec::with_capacity(self.beam_recovery.len());
        for beam in &self.beam_recovery {
            let mut ends = [0.; 12];
            for (i, node) in [beam.node_a, beam.node_b].into_iter().enumerate() {
                let row = self.node_dof_offsets[node as usize] as usize;
                ends[6 * i..6 * i + 6].copy_from_slice(&u[row..row + 6]);
            }
            beams.push(beam.recover(frame, &ends)?);
        }
        let solids = self
            .solid_recovery
            .iter()
            .map(|s| {
                let mut local = [0.; 12];
                for (i, &node) in s.nodes.iter().enumerate() {
                    let row = self.node_dof_offsets[node as usize] as usize;
                    local[3 * i..3 * i + 3].copy_from_slice(&u[row..row + 3]);
                }
                s.stress.map(|r| crate::dense::dot(&r, &local))
            })
            .collect();
        Ok(RecoveredState {
            nodes,
            beams,
            solids,
        })
    }

    /// `WriteVTK`: the recovered state as a legacy ASCII VTK unstructured grid (points in absolute coordinates, beams
    /// as lines and tetrahedra as cells; point displacements in frame axes; cell axial force, von Mises stress and
    /// stress tensor in the frame basis), returned as text in place of the C++ file. Numbers use 17 significant digits.
    pub fn write_vtk(&self, frame: &Frame, q: &[f64]) -> Result<String, ReductionError> {
        use std::fmt::Write;
        let state = self.recover(frame, q)?;
        let u = self.displacements(q).unwrap_or_default();
        let g = |x: f64| crate::cxx_text::general(x, 17);
        let n = self.reference_positions.len();
        let (nb, ns) = (self.beam_recovery.len(), self.solid_recovery.len());
        let cells = nb + ns;
        let mut out = format!("# vtk DataFile Version 3.0\nChFfrf recovered state\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS {n} double\n");
        for node in &state.nodes {
            let p = node.position;
            let _ = writeln!(out, "{} {} {}", g(p.x), g(p.y), g(p.z));
        }
        let _ = writeln!(out, "CELLS {cells} {}", 3 * nb + 5 * ns);
        for beam in &self.beam_recovery {
            let _ = writeln!(out, "2 {} {}", beam.node_a, beam.node_b);
        }
        for solid in &self.solid_recovery {
            let [a, b, c, d] = solid.nodes;
            let _ = writeln!(out, "4 {a} {b} {c} {d}");
        }
        let _ = writeln!(out, "CELL_TYPES {cells}");
        out.push_str(&"3\n".repeat(nb));
        out.push_str(&"10\n".repeat(ns));
        let _ = write!(out, "POINT_DATA {n}\nVECTORS displacement double\n");
        for &row in &self.node_dof_offsets[..n] {
            let row = row as usize;
            let _ = writeln!(out, "{} {} {}", g(u[row]), g(u[row + 1]), g(u[row + 2]));
        }
        if cells == 0 {
            return Ok(out);
        }
        let _ = write!(
            out,
            "CELL_DATA {cells}\nSCALARS beam_axial_force double 1\nLOOKUP_TABLE default\n"
        );
        for beam in &state.beams {
            let _ = writeln!(out, "{}", g(beam.section(0.)?.force.x));
        }
        out.push_str(&"0\n".repeat(ns));
        out.push_str("SCALARS von_mises_stress double 1\nLOOKUP_TABLE default\n");
        out.push_str(&"0\n".repeat(nb));
        for s in &state.solids {
            let von_mises = (0.5
                * ((s[0] - s[1]) * (s[0] - s[1])
                    + (s[1] - s[2]) * (s[1] - s[2])
                    + (s[2] - s[0]) * (s[2] - s[0]))
                + 3. * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]))
                .sqrt();
            let _ = writeln!(out, "{}", g(von_mises));
        }
        out.push_str("TENSORS stress double\n");
        out.push_str(&"0 0 0 0 0 0 0 0 0\n".repeat(nb));
        for s in &state.solids {
            let t = [s[0], s[3], s[5], s[3], s[1], s[4], s[5], s[4], s[2]].map(g);
            let _ = writeln!(out, "{}", t.join(" "));
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `same_group` of ChFfrfReduction.cpp:781: a tolerance relative to the larger eigenvalue, of either sign.
    #[test]
    fn a_mode_group_ends_at_its_relative_tolerance() {
        for scale in [1e-3, 1., 1e9] {
            for (step, same) in [(0., true), (0.99e-6, true), (1.01e-6, false)] {
                let (a, b) = (scale, scale * (1. + step));
                assert_eq!([same_group(a, b), same_group(b, a)], [same; 2], "{step}");
                assert_eq!(same_group(-a, -b), same);
            }
            assert!(!same_group(scale, -scale) && !same_group(scale, f64::NAN));
        }
        assert!(same_group(0., 0.));
    }
}
