//! Component mode synthesis of an assembly with a floating frame of reference (Chrono
//! `ChCmsAssembly`, after Sonneville et al., Multibody Syst Dyn 51, 2021).
//!
//! The assembly is given by the matrices of its full model in the absolute frame, as
//! `ChCmsAssembly::DoModalReduction(full_M, full_K, full_Cq, ...)` takes them. Every item, boundary
//! items first, has 6 velocity coordinates (translation in the absolute frame, rotation in the item
//! frame) and 7 position coordinates (position, unit quaternion WXYZ). The rows of the constraint
//! Jacobian hold the boundary constraints first, then the internal ones. SI units.
use super::{
    damping::{CmsDamping, CmsQuirks},
    matrix::Mat,
};
pub(super) mod archive;

use crate::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix,
    modal_eigen::{KrylovSchurSolver, ModalError, ModeRequest, SparseMatrix},
    rotation::raw_quat_matrix,
    rotation_spline::from_rot_vec,
    timer::{run_now, Timer},
    timestepper::StateLayout,
};
use std::f64::consts::TAU;

/// Direct solver of the internal stiffness with the internal constraints, `K_IIc`, for the static
/// modes, the mode-acceleration shapes and the static correction mode (`SetModalSolver`,
/// `GetModalSolver`). The default is that of `ChCmsAssembly`, `ChSolverSparseQR`
/// (ChCmsAssembly.cpp:74). Both give the same solution up to roundoff.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ModalSolver {
    /// Sparse QR (`ChSolverSparseQR`), [crate::linear::SparseQr].
    #[default]
    SparseQr,
    /// Sparse LU (`ChSolverSparseLU`), [crate::linear::SparseLu].
    SparseLu,
}

/// Factors of `K_IIc` by the chosen [ModalSolver].
#[derive(Clone, Debug)]
enum InteriorFactor {
    Qr(crate::linear::SparseQr),
    Lu(crate::linear::SparseLu),
}

impl PartialEq for InteriorFactor {
    // The factors are a cache of the stored matrices; two factors of one kind compare equal.
    fn eq(&self, other: &Self) -> bool {
        matches!(
            (self, other),
            (Self::Qr(_), Self::Qr(_)) | (Self::Lu(_), Self::Lu(_))
        )
    }
}

impl InteriorFactor {
    fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, CmsError> {
        let x = match self {
            Self::Qr(qr) => qr.solve(rhs).map(|ls| ls.x),
            Self::Lu(lu) => lu.solve(rhs),
        }
        .map_err(|_| CmsError::Singular)?;
        if x.iter().all(|v| v.is_finite()) {
            Ok(x)
        } else {
            Err(CmsError::Singular)
        }
    }
}

/// The timers of a reduction (`GetTimeMatrixAssembly`, `GetTimeSetup`, `GetTimeModalSolver`), in
/// seconds, read from a clock that the caller gives in nanoseconds ([crate::timer::Timer]).
#[derive(Clone, Copy, Debug, Default)]
struct CmsTimers {
    matrix_assembly: Timer,
    setup: Timer,
    modal_solver: Timer,
}

impl PartialEq for CmsTimers {
    // Wall-clock diagnostics, not part of the model.
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// Modal basis of the reduction (`ChCmsAssembly::ReductionType`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ReductionType {
    /// Free-free modes of the whole assembly, the first six of them rigid-body modes (`HERTING`).
    Herting,
    /// Modes of the internal items with the boundary clamped (`CRAIG_BAMPTON`, the default).
    #[default]
    CraigBampton,
}

/// Failure of a reduction or of an update. The assembly stays unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CmsError {
    /// A size, an index or a value is wrong.
    InvalidInput,
    /// The Herting reduction needs at least six modes, for the rigid-body modes.
    TooFewModes,
    /// A boundary constraint acts on internal coordinates (Chrono forbids `AddLink` on internal items).
    BoundaryLinkOnInternalItem,
    /// The internal stiffness with the internal constraints, or a 6 x 6 system of the floating
    /// frame, cannot be factorized.
    Singular,
    /// The eigenvalue solver failed.
    Modes(ModalError),
    /// The Newton iteration of the floating frame did not converge in 10 increments.
    NotConverged,
}

/// Full model of the assembly: the inputs of `DoModalReduction(full_M, full_K, full_Cq, ...)`.
#[derive(Clone, Debug, PartialEq)]
pub struct FullModel {
    pub boundary_items: usize,
    pub internal_items: usize,
    pub boundary_constraints: usize,
    pub internal_constraints: usize,
    /// Mass (kg, kg m²) and stiffness matrices, row-major, of size 6 (items). The damping of the
    /// reduced model comes from its [CmsDamping] model.
    pub mass: Vec<f64>,
    pub stiffness: Vec<f64>,
    /// Constraint Jacobian, row-major, constraints by 6 (items).
    pub jacobian: Vec<f64>,
    /// Initial positions and unit quaternions of the items, 7 per item.
    pub positions: Vec<f64>,
    /// Initial floating frame F0. Chrono places it at the center of mass, along the principal axes
    /// of inertia, or at the first boundary item of a massless assembly.
    pub frame_position: Vec3,
    pub frame_rotation: Quat,
}

/// Settings of the reduced assembly. The default is that of `ChCmsAssembly`: Craig-Bampton, no
/// static correction, no internal update, and automatic gravity on (ChCmsAssembly.h:734).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CmsSettings {
    pub reduction: ReductionType,
    /// One static correction mode for loads on internal items (`SetUseStaticCorrection`). It is
    /// used only with `internal_nodes_update`, as in Chrono.
    pub static_correction: bool,
    /// Recover the internal items at each update (`SetInternalNodesUpdate`).
    pub internal_nodes_update: bool,
    /// Gravity on all items in the reduced state (`SetModalAutomaticGravity`).
    pub automatic_gravity: bool,
    /// Direct solver of `K_IIc` (`SetModalSolver`).
    pub modal_solver: ModalSolver,
    pub quirks: CmsQuirks,
}

impl Default for CmsSettings {
    fn default() -> Self {
        Self {
            reduction: ReductionType::default(),
            static_correction: false,
            internal_nodes_update: false,
            automatic_gravity: true,
            modal_solver: ModalSolver::default(),
            quirks: CmsQuirks::default(),
        }
    }
}

/// Undamped modes of the reduction: eigenvalues `-w²` and the position parts of the eigenvectors.
#[derive(Clone, Debug, PartialEq)]
pub struct Modes {
    pub eigenvalues: Vec<f64>,
    pub vectors: Vec<Vec<f64>>,
}

/// Moving floating frame: position, rotation, velocity and angular velocity in the frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloatingFrame {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
}

/// Local deformations of `ChCmsAssembly::GetLocalDeformations`, in the floating frame.
#[derive(Clone, Debug, PartialEq)]
pub struct LocalDeformations {
    /// Corotated displacement from the initial configuration.
    pub displacement: Vec<f64>,
    /// Elastic displacement `[qB; eta]`.
    pub elastic: Vec<f64>,
    /// Elastic velocity.
    pub elastic_velocity: Vec<f64>,
}

/// Tangent matrices of the reduced coordinates (`ChCmsAssembly::GetModalMassMatrix` and its siblings).
#[derive(Clone, Debug, PartialEq)]
pub struct TangentMatrices {
    pub mass: Mat,
    pub stiffness: Mat,
    pub damping: Mat,
}

type M3 = [[f64; 3]; 3];

fn rot(q: Quat) -> M3 {
    raw_quat_matrix(q)
}

/// `m v` (`ChMatrix33 * ChVector3`).
fn apply(m: &M3, v: Vec3) -> Vec3 {
    Matrix(*m) * v
}

/// `m^T v`.
fn apply_t(m: &M3, v: Vec3) -> Vec3 {
    Matrix(*m).transpose() * v
}

fn m3(m: &M3) -> Mat {
    let mut a = Mat::zeros(3, 3);
    for (i, row) in m.iter().enumerate() {
        for (j, v) in row.iter().enumerate() {
            a.set(i, j, *v);
        }
    }
    a
}

fn star(v: Vec3) -> Mat {
    Mat::from_rows(3, 3, &[0., -v.z, v.y, v.z, 0., -v.x, -v.y, v.x, 0.]).unwrap_or(Mat::zeros(3, 3))
}

fn vec3(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}

fn quat(x: &[f64]) -> Quat {
    Quat::new(x[0], x[1], x[2], x[3])
}

fn put(v: &mut [f64], at: usize, x: Vec3) {
    v[at..at + 3].copy_from_slice(&[x.x, x.y, x.z]);
}

fn norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

// Inverse right Jacobian of SO(3) at the rotation vector p: d log(R exp(d)) = J⁻¹ d.
fn inverse_right_jacobian(p: Vec3) -> M3 {
    let t = p.norm();
    let k = star(p);
    let k2 = k.mul(&k);
    // 1/t² - (1 + cos t) / (2 t sin t), with its series below 1e-4.
    let c = if t < 1e-4 {
        1. / 12. + t * t / 720.
    } else {
        1. / (t * t) - (1. + t.cos()) / (2. * t * t.sin())
    };
    let j = Mat::identity(3).add(&k.scale(0.5)).add(&k2.scale(c));
    [0, 1, 2].map(|a| [0, 1, 2].map(|b| j.get(a, b)))
}

// Rotation vector of a unit quaternion by angle and axis (ChQuaternion::GetAngleAxis).
fn angle_axis_vector(q: Quat) -> Vec3 {
    let v = q.vector();
    let s2 = v.norm_squared();
    if s2.is_nan() || s2 <= 0. {
        return Vec3::ZERO;
    }
    let s = s2.sqrt();
    let mut angle = 2. * s.atan2(q.w);
    let axis = (v * (1. / s)).normalized();
    if angle > std::f64::consts::PI {
        angle -= TAU;
    } else if angle < -std::f64::consts::PI {
        angle += TAU;
    }
    axis * angle
}

/// Reduced assembly of `ChCmsAssembly` after `DoModalReduction`, with its reduced state: the
/// boundary items and the modal coordinates.
#[derive(Clone, Debug)]
pub struct CmsAssembly {
    settings: CmsSettings,
    nb: usize,
    ni: usize,
    nci: usize,
    nm: usize,
    nsc: usize,
    x0: Vec<f64>,
    f0: FloatingFrame,
    f: FloatingFrame,
    full_x: Vec<f64>,
    full_v: Vec<f64>,
    frequencies: Vec<f64>,
    modes: Modes,
    m_loc: Mat,
    m_ii: Mat,
    k_ii: Mat,
    k_iic: InteriorFactor,
    // Scaled rows of the internal constraints on the internal coordinates, nonzero entries.
    cq_ii: Vec<(usize, usize, f64)>,
    scale_cq: f64,
    psi: Mat,
    psi_s: Mat,
    psi_d: Mat,
    psi_cor: Mat,
    psi_cor_l: Mat,
    mbi_psist_mii: Mat,
    m_red: Mat,
    k_red: Mat,
    r_red: Mat,
    // Local full velocity matrix for updating projected static damping under internal loads.
    r_loc: Option<Mat>,
    u0: Mat,
    q0: Mat,
    p_perp: Mat,
    p_f: Mat,
    n_red: [Mat; 3],
    c_red: Mat,
    ptkp: Option<Mat>,
    ptrp: Option<Mat>,
    tangent: TangentMatrices,
    tol_cf: f64,
    res_cf: Vec<f64>,
    forces_internal: Vec<f64>,
    // Reduced state.
    xb: Vec<f64>,
    vb: Vec<f64>,
    q: Vec<f64>,
    qd: Vec<f64>,
    qdd: Vec<f64>,
    timers: CmsTimers,
}

/// The members of a [CmsAssembly] that its state, updates, forces and tangent matrices change; the
/// matrices of the reduction stay constant. Restoring one undoes a failed step without a copy of
/// the whole assembly.
#[derive(Clone, Debug)]
pub(crate) struct Snapshot {
    f: FloatingFrame,
    full_x: Vec<f64>,
    full_v: Vec<f64>,
    psi: Mat,
    psi_cor: Mat,
    psi_cor_l: Mat,
    m_red: Mat,
    k_red: Mat,
    r_red: Mat,
    p_f: Mat,
    n_red: [Mat; 3],
    c_red: Mat,
    ptkp: Option<Mat>,
    ptrp: Option<Mat>,
    tangent: TangentMatrices,
    tol_cf: f64,
    res_cf: Vec<f64>,
    forces_internal: Vec<f64>,
    xb: Vec<f64>,
    vb: Vec<f64>,
    q: Vec<f64>,
    qd: Vec<f64>,
    qdd: Vec<f64>,
}

impl CmsAssembly {
    pub(crate) fn snapshot(&self) -> Snapshot {
        Snapshot {
            f: self.f,
            full_x: self.full_x.clone(),
            full_v: self.full_v.clone(),
            psi: self.psi.clone(),
            psi_cor: self.psi_cor.clone(),
            psi_cor_l: self.psi_cor_l.clone(),
            m_red: self.m_red.clone(),
            k_red: self.k_red.clone(),
            r_red: self.r_red.clone(),
            p_f: self.p_f.clone(),
            n_red: self.n_red.clone(),
            c_red: self.c_red.clone(),
            ptkp: self.ptkp.clone(),
            ptrp: self.ptrp.clone(),
            tangent: self.tangent.clone(),
            tol_cf: self.tol_cf,
            res_cf: self.res_cf.clone(),
            forces_internal: self.forces_internal.clone(),
            xb: self.xb.clone(),
            vb: self.vb.clone(),
            q: self.q.clone(),
            qd: self.qd.clone(),
            qdd: self.qdd.clone(),
        }
    }

    pub(crate) fn restore(&mut self, s: Snapshot) {
        self.f = s.f;
        self.full_x = s.full_x;
        self.full_v = s.full_v;
        self.psi = s.psi;
        self.psi_cor = s.psi_cor;
        self.psi_cor_l = s.psi_cor_l;
        self.m_red = s.m_red;
        self.k_red = s.k_red;
        self.r_red = s.r_red;
        self.p_f = s.p_f;
        self.n_red = s.n_red;
        self.c_red = s.c_red;
        self.ptkp = s.ptkp;
        self.ptrp = s.ptrp;
        self.tangent = s.tangent;
        self.tol_cf = s.tol_cf;
        self.res_cf = s.res_cf;
        self.forces_internal = s.forces_internal;
        self.xb = s.xb;
        self.vb = s.vb;
        self.q = s.q;
        self.qd = s.qd;
        self.qdd = s.qdd;
    }

    /// Reduce the full model with `num_modes` modes (`DoModalReduction` with
    /// `ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur>(num_modes)`): the lowest modes
    /// of the internal items with the boundary clamped (Craig-Bampton) or of the whole assembly
    /// (Herting), constraints scaled.
    pub fn reduce(
        model: &FullModel,
        settings: CmsSettings,
        damping: &CmsDamping,
        num_modes: usize,
        solver: &KrylovSchurSolver,
    ) -> Result<Self, CmsError> {
        Self::reduce_with_clock(model, settings, damping, num_modes, solver, &mut || 0)
    }

    /// [Self::reduce] with the timers read from `clock` (nanoseconds, not decreasing; natively
    /// from `std::time::Instant`, in JavaScript from `performance.now`): the modal solver times the
    /// eigenvalue solve (`GetTimeModalSolver`), the matrix assembly the full matrices in F
    /// (`GetTimeMatrixAssembly`) and the setup the reduction after the solve (`GetTimeSetup`).
    /// Chrono declares the last two timers but never starts them (ChCmsAssembly.h:773-775,
    /// started only at ChCmsAssembly.h:793); `compiled_quirks` keeps them at zero. A clock that
    /// runs backwards is rejected.
    pub fn reduce_with_clock(
        model: &FullModel,
        settings: CmsSettings,
        damping: &CmsDamping,
        num_modes: usize,
        solver: &KrylovSchurSolver,
        clock: &mut dyn FnMut() -> u64,
    ) -> Result<Self, CmsError> {
        let clock = async || Some(clock());
        run_now(Self::reduce_timed(
            model, settings, damping, num_modes, solver, clock,
        ))
        .unwrap_or(Err(CmsError::InvalidInput))
    }

    /// [Self::reduce_with_clock] with a clock that may wait for its caller, or end the reduction with None.
    pub(crate) async fn reduce_timed(
        model: &FullModel,
        settings: CmsSettings,
        damping: &CmsDamping,
        num_modes: usize,
        solver: &KrylovSchurSolver,
        mut clock: impl AsyncFnMut() -> Option<u64>,
    ) -> Option<Result<Self, CmsError>> {
        let mut times = [0; 6];
        times[0] = clock().await?;
        let parts = match Parts::new(model) {
            Ok(parts) => parts,
            Err(e) => return Some(Err(e)),
        };
        times[1] = clock().await?;
        times[2] = clock().await?;
        let modes = match Self::lowest_modes(&parts, settings.reduction, num_modes, solver) {
            Ok(modes) => modes,
            Err(e) => return Some(Err(e)),
        };
        times[3] = clock().await?;
        times[4] = clock().await?;
        let mut assembly = match Self::from_parts(model, parts, settings, damping, modes) {
            Ok(assembly) => assembly,
            Err(e) => return Some(Err(e)),
        };
        times[5] = clock().await?;
        let timers = &mut assembly.timers;
        let phases = [
            &mut timers.matrix_assembly,
            &mut timers.modal_solver,
            &mut timers.setup,
        ];
        for (i, timer) in phases.into_iter().enumerate() {
            if i == 1 || !settings.quirks.compiled_quirks {
                timer.start_at(times[2 * i], false);
                if timer.stop_at(times[2 * i + 1]).is_none() {
                    return Some(Err(CmsError::InvalidInput));
                }
            }
        }
        Some(Ok(assembly))
    }

    // The modal analysis of the reduction.
    fn lowest_modes(
        parts: &Parts,
        reduction: ReductionType,
        num_modes: usize,
        solver: &KrylovSchurSolver,
    ) -> Result<Modes, CmsError> {
        if reduction == ReductionType::Herting && num_modes < 6 {
            return Err(CmsError::TooFewModes);
        }
        let (m, k, cq) = match reduction {
            ReductionType::Herting => (&parts.m_loc, &parts.k_loc, &parts.cq_loc),
            ReductionType::CraigBampton => (&parts.m_ii, &parts.k_ii, &parts.cq_ii),
        };
        let sparse = |a: &Mat| {
            SparseMatrix::from_triplets(
                a.rows(),
                a.cols(),
                (0..a.rows()).flat_map(|i| (0..a.cols()).map(move |j| (i, j, a.get(i, j)))),
            )
            .map_err(CmsError::Modes)
        };
        let request = [ModeRequest {
            count: num_modes,
            frequency: 0.,
        }];
        let solution = solver
            .solve_undamped(&sparse(m)?, &sparse(k)?, &sparse(cq)?, &request, true, true)
            .map_err(CmsError::Modes)?;
        Ok(Modes {
            eigenvalues: solution.eigenvalues.iter().map(|z| z.re).collect(),
            vectors: solution
                .eigenvectors
                .iter()
                .map(|v| v.iter().map(|z| z.re).collect())
                .collect(),
        })
    }

    /// Reduce the full model with given modes, as `DoModalReduction` does after its modal analysis.
    pub fn reduce_with_modes(
        model: &FullModel,
        settings: CmsSettings,
        damping: &CmsDamping,
        modes: Modes,
    ) -> Result<Self, CmsError> {
        let parts = Parts::new(model)?;
        Self::from_parts(model, parts, settings, damping, modes)
    }

    fn from_parts(
        model: &FullModel,
        p: Parts,
        settings: CmsSettings,
        damping: &CmsDamping,
        modes: Modes,
    ) -> Result<Self, CmsError> {
        let (nb6, ni6, nci) = (6 * p.nb, 6 * p.ni, p.nci);
        let herting = settings.reduction == ReductionType::Herting;
        let rows = if herting { nb6 + ni6 } else { ni6 };
        let count = modes.eigenvalues.len();
        if modes.vectors.len() != count
            || modes.vectors.iter().any(|v| v.len() != rows)
            || !modes.eigenvalues.iter().all(|v| v.is_finite())
            || !modes.vectors.iter().flatten().all(|v| v.is_finite())
        {
            return Err(CmsError::InvalidInput);
        }
        if herting && count < 6 {
            return Err(CmsError::TooFewModes);
        }
        let nsc = usize::from(settings.static_correction && settings.internal_nodes_update);
        let nm = count + nsc;
        let n_red = nb6 + nm;
        let frequencies: Vec<f64> = modes
            .eigenvalues
            .iter()
            .map(|l| l.abs().sqrt() / TAU)
            .collect();
        // Boundary constraints on internal coordinates.
        for i in 0..p.ncb {
            if (nb6..nb6 + ni6).any(|j| p.cq_loc.get(i, j) != 0.) {
                return Err(CmsError::BoundaryLinkOnInternalItem);
            }
        }
        let cq_ii: Vec<(usize, usize, f64)> = (0..nci)
            .flat_map(|i| (0..ni6).map(move |j| (i, j)))
            .filter_map(|(i, j)| {
                let v = p.cq_ii.get(i, j) * p.scale_cq;
                (v != 0.).then_some((i, j, v))
            })
            .collect();
        let lu = interior_factor(&p.k_ii, nci, &cq_ii, settings.modal_solver)?;
        let solve = |rhs: &[f64]| -> Result<Vec<f64>, CmsError> { lu.solve(rhs) };
        // 1) Static modes.
        let mut rhs_static = Mat::zeros(ni6 + nci, nb6);
        rhs_static.set_block(0, 0, &p.k_ib);
        rhs_static.set_block(ni6, 0, &p.cq_ib.scale(p.scale_cq));
        let (psi_s, psi_s_l) = interface_modes(&rhs_static, ni6, solve)?;
        // 2) Dynamic modes; the Herting basis starts with the exact rigid-body modes.
        let mut v = Mat::zeros(rows, count);
        for (j, column) in modes.vectors.iter().enumerate() {
            v.set_col(j, column);
        }
        if herting {
            let u_b = rigid_modes(&model.positions[..7 * p.nb], &p.f0);
            let u_i = rigid_modes(&model.positions[7 * p.nb..], &p.f0);
            v.set_block(0, 0, &u_b);
            v.set_block(nb6, 0, &u_i);
        }
        let rhs_dyn = if herting {
            p.m_ib
                .mul(&v.block(0, 0, nb6, count))
                .add(&p.m_ii.mul(&v.block(nb6, 0, ni6, count)))
        } else {
            p.m_ii.mul(&v)
        };
        let mut rhs = Mat::zeros(ni6 + nci, count);
        rhs.set_block(0, 0, &rhs_dyn);
        let (mut psi_d, mut psi_d_l) = interface_modes(&rhs, ni6, solve)?;
        let m_ss = p
            .m_bb
            .add(&p.m_bi.mul(&psi_s))
            .add(&psi_s.tr_mul(&p.m_ib))
            .add(&psi_s.tr_mul(&p.m_ii.mul(&psi_s)));
        let expected = m_ss.diagonal_mean();
        normalize_modes(&mut psi_d, &mut psi_d_l, &p.m_ii, |d| {
            if d != 0. {
                (expected / d).sqrt()
            } else {
                1.
            }
        });
        // 3) Static correction mode, from a unit force on the internal coordinates.
        let mut psi_cor = Mat::zeros(ni6, nsc);
        let mut psi_cor_l = Mat::zeros(nci, nsc);
        if nsc > 0 {
            let mut rhs = vec![1.; ni6];
            rhs.resize(ni6 + nci, 0.);
            let x = solve(&rhs)?;
            psi_cor.set_col(0, &x[..ni6]);
            psi_cor_l.set_col(0, &x[ni6..]);
            let m_rr = psi_cor.tr_mul(&p.m_ii.mul(&psi_cor)).get(0, 0);
            let s = (expected / m_rr).sqrt();
            psi_cor = psi_cor.scale(s);
            psi_cor_l = psi_cor_l.scale(s);
        }
        let mut psi = Mat::zeros(nb6 + ni6 + nci, n_red);
        psi.set_block(0, 0, &Mat::identity(nb6));
        psi.set_block(nb6, 0, &psi_s);
        psi.set_block(nb6, nb6, &psi_d);
        psi.set_block(nb6, nb6 + count, &psi_cor);
        psi.set_block(nb6 + ni6, 0, &psi_s_l);
        psi.set_block(nb6 + ni6, nb6, &psi_d_l);
        psi.set_block(nb6 + ni6, nb6 + count, &psi_cor_l);
        let mbi_psist_mii = p.m_bi.add(&psi_s.tr_mul(&p.m_ii));
        let mut m_red = Mat::zeros(n_red, n_red);
        m_red.set_block(0, 0, &m_ss);
        let mbd = mbi_psist_mii.mul(&psi_d);
        m_red.set_block(0, nb6, &mbd);
        m_red.set_block(nb6, 0, &mbd.transpose());
        m_red.set_block(nb6, nb6, &psi_d.tr_mul(&p.m_ii.mul(&psi_d)));
        let mut k_red = Mat::zeros(n_red, n_red);
        k_red.set_block(
            0,
            0,
            &p.k_bb
                .add(&p.k_bi.mul(&psi_s))
                .add(&psi_s.tr_mul(&p.k_ib))
                .add(&psi_s.tr_mul(&p.k_ii.mul(&psi_s))),
        );
        k_red.set_block(nb6, nb6, &psi_d.tr_mul(&p.k_ii.mul(&psi_d)));
        let mut assembly = Self {
            settings,
            nb: p.nb,
            ni: p.ni,
            nci,
            nm,
            nsc,
            x0: model.positions.clone(),
            f0: p.f0,
            f: p.f0,
            full_x: model.positions.clone(),
            full_v: vec![0.; nb6 + ni6],
            frequencies,
            modes,
            m_loc: p.m_loc,
            m_ii: p.m_ii,
            k_ii: p.k_ii,
            k_iic: lu,
            cq_ii,
            scale_cq: p.scale_cq,
            psi,
            psi_s,
            psi_d,
            psi_cor,
            psi_cor_l,
            mbi_psist_mii,
            m_red,
            k_red,
            r_red: Mat::zeros(n_red, n_red),
            r_loc: None,
            u0: Mat::zeros(n_red, 6),
            q0: Mat::zeros(6, n_red),
            p_perp: Mat::zeros(n_red, n_red),
            p_f: Mat::identity(6),
            n_red: [
                Mat::zeros(n_red, n_red),
                Mat::zeros(n_red, n_red),
                Mat::zeros(n_red, n_red),
            ],
            c_red: Mat::zeros(n_red, 9),
            ptkp: None,
            ptrp: None,
            tangent: TangentMatrices {
                mass: Mat::zeros(n_red, n_red),
                stiffness: Mat::zeros(n_red, n_red),
                damping: Mat::zeros(n_red, n_red),
            },
            tol_cf: 0.,
            res_cf: vec![0.; 6],
            forces_internal: vec![0.; ni6],
            xb: model.positions[..7 * p.nb].to_vec(),
            vb: vec![0.; nb6],
            q: vec![0.; nm],
            qd: vec![0.; nm],
            qdd: vec![0.; nm],
            timers: CmsTimers::default(),
        };
        assembly.static_correction_blocks();
        let mut r_red = damping
            .reduced(
                nb6,
                (&assembly.m_red, &assembly.k_red),
                &assembly.psi,
                nb6 + ni6,
                &assembly.frequencies,
                settings.quirks,
            )
            .ok_or(CmsError::InvalidInput)?;
        if r_red.rows() != n_red || r_red.cols() != n_red {
            return Err(CmsError::InvalidInput);
        }
        // Copy the lower triangle to the upper one, for strict symmetry.
        for a in [&mut assembly.m_red, &mut assembly.k_red, &mut r_red] {
            for row in 0..n_red {
                for col in row + 1..n_red {
                    a.set(row, col, a.get(col, row));
                }
            }
        }
        assembly.r_red = r_red;
        if nsc > 0 && !settings.quirks.compiled_quirks {
            if let CmsDamping::ReductionR { full } = damping {
                assembly.r_loc = Mat::from_rows(nb6 + ni6, nb6 + ni6, full);
            }
        }
        assembly.p_f = assembly.frame_matrix();
        assembly.u0 = assembly.boundary_modes();
        let utmu = assembly.u0.tr_mul(&assembly.m_red.mul(&assembly.u0));
        assembly.q0 = utmu
            .solve(&assembly.u0.tr_mul(&assembly.m_red))
            .ok_or(CmsError::Singular)?;
        assembly.p_perp = Mat::identity(n_red).sub(&assembly.u0.mul(&assembly.q0));
        assembly.inertia_invariants(0);
        assembly.tangent = assembly.tangent_matrices(1., 1., 1.)?;
        if !assembly.m_red.is_finite() || !assembly.k_red.is_finite() || !assembly.r_red.is_finite()
        {
            return Err(CmsError::InvalidInput);
        }
        Ok(assembly)
    }

    // Static correction blocks of the reduced mass and stiffness matrices.
    fn static_correction_blocks(&mut self) {
        if self.nsc == 0 {
            return;
        }
        let (nb6, c) = (6 * self.nb, 6 * self.nb + self.nm - 1);
        let top = self.mbi_psist_mii.mul(&self.psi_cor);
        let mid = self.psi_d.tr_mul(&self.m_ii.mul(&self.psi_cor));
        self.m_red.set_block(0, c, &top);
        self.m_red.set_block(nb6, c, &mid);
        self.m_red.set_block(c, 0, &top.transpose());
        self.m_red.set_block(c, nb6, &mid.transpose());
        self.m_red
            .set_block(c, c, &self.psi_cor.tr_mul(&self.m_ii.mul(&self.psi_cor)));
        let kmid = self.psi_d.tr_mul(&self.k_ii.mul(&self.psi_cor));
        self.k_red.set_block(nb6, c, &kmid);
        self.k_red.set_block(c, nb6, &kmid.transpose());
        self.k_red
            .set_block(c, c, &self.psi_cor.tr_mul(&self.k_ii.mul(&self.psi_cor)));
    }

    fn frame_matrix(&self) -> Mat {
        let mut p = Mat::identity(6);
        p.set_block(0, 0, &m3(&rot(self.f.rotation)));
        p
    }

    // Rigid-body modes of the boundary items in the current frame F, padded with zero modal rows
    // (m_U_locred of UpdateTransformationMatrix and ComputeProjectionMatrix).
    fn boundary_modes(&self) -> Mat {
        let mut u = Mat::zeros(6 * self.nb + self.nm, 6);
        u.set_block(0, 0, &rigid_modes(&self.xb, &self.f));
        u
    }

    /// Number of boundary items, internal items and modal coordinates (with the static correction).
    pub fn sizes(&self) -> (usize, usize, usize) {
        (self.nb, self.ni, self.nm)
    }

    /// Reduction matrix `Psi`: velocities of all items and multipliers of the internal constraints
    /// from the reduced velocities (`GetModalReductionMatrix`).
    pub fn reduction_matrix(&self) -> &Mat {
        &self.psi
    }

    /// Reduced mass, stiffness and damping matrices in the floating frame (`m_M_red`, `m_K_red`,
    /// `m_R_red`).
    pub fn reduced_matrices(&self) -> (&Mat, &Mat, &Mat) {
        (&self.m_red, &self.k_red, &self.r_red)
    }

    /// Mapping of the reduced velocities to the velocity of the floating frame (`m_Q_0`) and the
    /// projector on the elastic motion (`m_P_perp_0`).
    pub fn projections(&self) -> (&Mat, &Mat) {
        (&self.q0, &self.p_perp)
    }

    /// Inertia invariants `N_k` and `C` of the quadratic velocity terms (see
    /// [Self::quadratic_velocity_terms]).
    pub fn inertia_invariants_matrices(&self) -> (&[Mat; 3], &Mat) {
        (&self.n_red, &self.c_red)
    }

    /// Tangent matrices of the last [Self::tangent_matrices] call or of the reduction
    /// (`GetModalMassMatrix`, `GetModalStiffnessMatrix`, `GetModalDampingMatrix`).
    pub fn modal_matrices(&self) -> &TangentMatrices {
        &self.tangent
    }

    /// Undamped frequencies (Hz) of the modes of the reduction.
    pub fn frequencies(&self) -> &[f64] {
        &self.frequencies
    }

    /// Eigenvalues of the modal analysis the reduction was built on, of the internal items with the
    /// boundary clamped (Craig-Bampton) or of the whole assembly (Herting) (`GetEigenValues`). The
    /// undamped analysis gives real values; Chrono stores them as complex numbers with zero
    /// imaginary parts. Chrono clears them once the reduction is complete
    /// (ChCmsAssembly.cpp:899-902), as they are not the modes of the reduced assembly; they are kept
    /// here, as [Self::frequencies], to describe the basis.
    pub fn eigenvalues(&self) -> &[f64] {
        &self.modes.eigenvalues
    }

    /// Position parts of the eigenvectors of the same modal analysis, one vector per mode, before
    /// the mode-acceleration transformation scales them into the reduction matrix
    /// (`GetEigenVectors`, cleared by Chrono after the reduction as [Self::eigenvalues]).
    pub fn eigenvectors(&self) -> &[Vec<f64>] {
        &self.modes.vectors
    }

    /// Damping ratios of the modal coordinates (`GetDampingRatios`), damping over critical
    /// damping as ChCmsAssembly.h:232 documents them: `zeta_j = R_jj / (2 sqrt(K_jj M_jj))` from
    /// the diagonal of the reduced matrices in the floating frame, one per dynamic mode (the static
    /// correction coordinate has none), the critical damping of coordinate `j` alone being
    /// `2 sqrt(K_jj M_jj)`. It is the port's own definition: it ignores the off-diagonal coupling
    /// of `R`, `K` and `M`, so it equals the ratio `-Re(λ) / |λ|` of the damped modes (as
    /// `modal_eigen` gives it for `ChModalSolverDamped`) only when the modal blocks are diagonal,
    /// as for Rayleigh damping of Craig-Bampton modes. For
    /// Craig-Bampton modes `K_jj / M_jj` is the eigenvalue, so Rayleigh damping gives
    /// `alpha / (2 w) + beta w / 2`. `None` where `K_jj M_jj` is not positive. Chrono never computes
    /// them and returns an empty vector (ChCmsAssembly.h:233); with `compiled_quirks` the result is
    /// empty as well.
    pub fn damping_ratios(&self) -> Vec<Option<f64>> {
        if self.settings.quirks.compiled_quirks {
            return Vec::new();
        }
        let nb6 = 6 * self.nb;
        (nb6..nb6 + self.nm - self.nsc)
            .map(|j| {
                let km = self.k_red.get(j, j) * self.m_red.get(j, j);
                (km > 0. && km.is_finite()).then(|| self.r_red.get(j, j) / (2. * km.sqrt()))
            })
            .collect()
    }

    /// Settings the reduction was built with (`GetModalAutomaticGravity` is
    /// `settings().automatic_gravity`).
    pub fn settings(&self) -> &CmsSettings {
        &self.settings
    }

    /// Whether the reduced assembly has the static correction coordinate
    /// (`IsUsingStaticCorrection`): it was asked for and the internal items are updated, as
    /// `SetUseStaticCorrection` keeps it only with `SetInternalNodesUpdate(true)`.
    pub fn uses_static_correction(&self) -> bool {
        self.nsc > 0
    }

    /// Modal coordinates and their rates, the static correction coordinate last
    /// (`GetModalCoordinatesPosLevel`, `GetModalCoordinatesVelLevel`).
    pub fn modal_coordinates(&self) -> (&[f64], &[f64]) {
        (&self.q, &self.qd)
    }

    /// Scale of the internal constraint rows (the mean diagonal of the stiffness in F).
    pub fn constraint_scale(&self) -> f64 {
        self.scale_cq
    }

    /// Floating frame F and the residual of its six constraint equations (`GetFloatingFrameOfReference`,
    /// `GetConstraintsResidualF`).
    pub fn floating_frame(&self) -> (FloatingFrame, &[f64]) {
        (self.f, &self.res_cf)
    }

    /// Initial floating frame F0.
    pub fn initial_frame(&self) -> FloatingFrame {
        self.f0
    }

    /// Reduced state: positions and quaternions of the boundary items then the modal coordinates,
    /// and the velocities (translation absolute, rotation local) then the modal velocities.
    pub fn state(&self) -> (Vec<f64>, Vec<f64>) {
        let mut x = self.xb.clone();
        x.extend(&self.q);
        let mut v = self.vb.clone();
        v.extend(&self.qd);
        (x, v)
    }

    /// Set the reduced state and update the assembly (`IntStateScatter`). Rejects wrong sizes,
    /// non-finite values and non-unit quaternions.
    pub fn set_state(&mut self, x: &[f64], v: &[f64]) -> Result<(), CmsError> {
        let (nb7, nb6) = (7 * self.nb, 6 * self.nb);
        if x.len() != nb7 + self.nm
            || v.len() != nb6 + self.nm
            || !x.iter().chain(v).all(|a| a.is_finite())
            || (0..self.nb).any(|i| (quat(&x[7 * i + 3..]).norm() - 1.).abs() > 1e-9)
        {
            return Err(CmsError::InvalidInput);
        }
        let saved = self.snapshot();
        self.xb.copy_from_slice(&x[..nb7]);
        self.q.copy_from_slice(&x[nb7..]);
        self.vb.copy_from_slice(&v[..nb6]);
        self.qd.copy_from_slice(&v[nb6..]);
        if let Err(e) = self.update() {
            self.restore(saved);
            return Err(e);
        }
        Ok(())
    }

    /// `ChCmsAssembly::Update` in the reduced state: recover the internal items (with the floating
    /// frame of the last update, as Chrono does) if they are updated, then find the floating frame.
    pub fn update(&mut self) -> Result<(), CmsError> {
        if self.settings.internal_nodes_update {
            self.update_internal_state();
        }
        self.update_floating_frame()
    }

    /// Reduced velocities with the boundary translations rotated to F
    /// (`TransformAbsToCorotational` of the state velocities).
    pub fn local_velocities(&self) -> Vec<f64> {
        let r = rot(self.f.rotation);
        let mut v = self.vb.clone();
        v.extend(&self.qd);
        for i in 0..self.nb {
            put(&mut v, 6 * i, apply_t(&r, vec3(&self.vb[6 * i..])));
        }
        v
    }

    // Newton iteration for C_F = 0 (UpdateFloatingFrameOfReference): at most 10 full increments,
    // stop below 1e-8 |M_red|. Chrono's Jacobian -U0ᵀ M_red U P_Fᵀ takes the rotation rows of the
    // boundary modes as the derivative of the elastic rotations, which is exact at zero elastic
    // rotation, that is at the root of a rigid motion; it converges in a few increments for large
    // rigid motions. Its full increments overshoot when the rotational block is nearly singular,
    // as for a flat shell rotated by 0.3 rad in one step: Chrono then accepts a diverged frame
    // (ChCmsAssembly.cpp:379-407). By default Chrono's iteration runs first; if it does not
    // converge, the iteration restarts from the frame of the last update with the rotation rows
    // multiplied by the inverse right Jacobian of SO(3) at the elastic rotation (the exact
    // derivative at the current frame), each increment halved until the residual decreases, for up
    // to 50 increments; an iteration that does not converge then is an error. `compiled_quirks`
    // keeps Chrono's iteration alone and accepts its last iterate.
    fn update_floating_frame(&mut self) -> Result<(), CmsError> {
        if self.tol_cf == 0. {
            self.tol_cf = 1e-8 * self.m_red.norm();
        }
        let quirks = self.settings.quirks.compiled_quirks;
        let saved = (self.f, self.p_f.clone(), self.res_cf.clone());
        let mut converged = self.frame_newton(false, 10);
        if !converged && !quirks {
            (self.f, self.p_f, self.res_cf) = saved.clone();
            converged = self.frame_newton(true, 50);
        }
        // The frame velocity uses the rotation matrix of the last residual, before the last increment.
        let w = self.q0.mul_vec(&self.local_velocities());
        let vel = self.p_f.mul_vec(&w);
        self.f.velocity = vec3(&vel);
        self.f.angular_velocity = vec3(&vel[3..]);
        self.res_cf = self.frame_residual();
        let finite = self.res_cf.iter().all(|v| v.is_finite()) && self.f.rotation.is_finite();
        let accepted = converged || quirks;
        if finite && accepted {
            Ok(())
        } else {
            (self.f, self.p_f, self.res_cf) = saved;
            Err(if finite {
                CmsError::NotConverged
            } else {
                CmsError::Singular
            })
        }
    }

    // Increments of the floating frame until the residual is below the tolerance, at most
    // `max_iterations`: Chrono's full increments, or with `exact` the exact Jacobian and halved
    // increments. Returns whether the residual converged; the frame is left at the last iterate.
    fn frame_newton(&mut self, exact: bool, max_iterations: usize) -> bool {
        let mut iterations = 0;
        let mut converged = false;
        while !converged && iterations < max_iterations {
            let (c, e) = self.frame_residual_and_elastic();
            let mut u = self.boundary_modes();
            if exact {
                for i in 0..self.nb {
                    let j = inverse_right_jacobian(vec3(&e[6 * i + 3..]));
                    let rows = u.block(6 * i + 3, 0, 3, 6);
                    u.set_block(6 * i + 3, 0, &m3(&j).mul(&rows));
                }
            }
            let jac = self
                .u0
                .tr_mul(&self.m_red.mul(&u))
                .mul(&self.p_f.transpose())
                .scale(-1.);
            let rhs = Mat::from_rows(6, 1, &c.iter().map(|v| -v).collect::<Vec<_>>());
            converged = norm(&c) < self.tol_cf;
            let Some(delta) = rhs.and_then(|rhs| jac.solve(&rhs)) else {
                // A non-finite residual or a singular Jacobian: no further increment.
                return false;
            };
            let d = delta.data();
            let start = self.f;
            let mut step = 1.;
            loop {
                self.f.position = start.position + vec3(d) * step;
                self.f.rotation = start.rotation * from_rot_vec(vec3(&d[3..]) * step);
                // Backtrack until the residual decreases (not in Chrono).
                if !exact || step < 1e-3 || norm(&self.frame_residual()) < norm(&c) {
                    break;
                }
                step *= 0.5;
            }
            iterations += 1;
        }
        converged
    }

    // C_F = U0ᵀ M_red e, with the transformation matrices of the current frame.
    fn frame_residual(&mut self) -> Vec<f64> {
        self.frame_residual_and_elastic().0
    }

    fn frame_residual_and_elastic(&mut self) -> (Vec<f64>, Vec<f64>) {
        self.p_f = self.frame_matrix();
        let e = self.local_deformations().elastic;
        (self.u0.tr_mul_vec(&self.m_red.mul_vec(&e)), e)
    }

    /// Local deformations of the reduced state (`GetLocalDeformations`).
    pub fn local_deformations(&self) -> LocalDeformations {
        let n = 6 * self.nb + self.nm;
        let mut u = vec![0.; n];
        let mut e = vec![0.; n];
        let mut edt = vec![0.; n];
        let nb6 = 6 * self.nb;
        u[nb6..].copy_from_slice(&self.q);
        e[nb6..].copy_from_slice(&self.q);
        edt[nb6..].copy_from_slice(&self.qd);
        let (rf, rf0) = (rot(self.f.rotation), rot(self.f0.rotation));
        for i in 0..self.nb {
            let r_b = vec3(&self.xb[7 * i..]);
            let r_b0 = vec3(&self.x0[7 * i..]);
            let q_b = quat(&self.xb[7 * i + 3..]);
            let q_b0 = quat(&self.x0[7 * i + 3..]);
            put(&mut u, 6 * i, apply_t(&rf, r_b) - apply_t(&rf0, r_b0));
            let rel = q_b0.conjugate() * self.f0.rotation * self.f.rotation.conjugate() * q_b;
            let delta = angle_axis_vector(rel);
            put(&mut u, 6 * i + 3, delta);
            let r_bf0 = apply_t(&rf0, r_b0 - self.f0.position);
            put(&mut e, 6 * i, apply_t(&rf, r_b - self.f.position) - r_bf0);
            put(&mut e, 6 * i + 3, delta);
            let v_b = vec3(&self.vb[6 * i..]);
            let r_bf = apply_t(&rf, r_b - self.f.position);
            let w = self.f.angular_velocity;
            put(
                &mut edt,
                6 * i,
                apply_t(&rf, v_b - self.f.velocity) + r_bf.cross(w),
            );
            let w_parent = apply(&rf, w);
            let w_b = vec3(&self.vb[6 * i + 3..]);
            put(&mut edt, 6 * i + 3, w_b - apply_t(&rot(q_b), w_parent));
        }
        LocalDeformations {
            displacement: u,
            elastic: e,
            elastic_velocity: edt,
        }
    }

    // Initial position in F0 and rotation from F0 to the initial frame of an item.
    fn initial_item_frame(&self, item: usize) -> (Vec3, M3) {
        let p0 = vec3(&self.x0[7 * item..]);
        let q0 = quat(&self.x0[7 * item + 3..]);
        let pos = apply_t(&rot(self.f0.rotation), p0 - self.f0.position);
        (pos, rot(q0.conjugate() * self.f0.rotation))
    }

    /// Compute the inertia invariants from the reduced coordinate `first` on
    /// (`ComputeInertiaInvariants`).
    fn inertia_invariants(&mut self, first: usize) {
        let items = self.nb + self.ni;
        let n = 6 * self.nb + self.nm;
        let new = n - first;
        let psi = self.psi.block(0, 0, 6 * items, n);
        let psi_new = psi.block(0, first, 6 * items, new);
        let mpsi_new = self.m_loc.mul(&psi_new);
        let frames: Vec<(Vec3, M3)> = (0..items).map(|i| self.initial_item_frame(i)).collect();
        let inertia: Vec<Mat> = (0..items)
            .map(|i| self.m_loc.block(6 * i + 3, 6 * i + 3, 3, 3))
            .collect();
        if first == 0 {
            self.n_red = [Mat::zeros(n, n), Mat::zeros(n, n), Mat::zeros(n, n)];
            self.c_red = Mat::zeros(n, 9);
        }
        for k in 0..3 {
            let mut e_k = [0.; 3];
            e_k[k] = 1.;
            let e_k = vec3(&e_k);
            let mut epsi = Mat::zeros(6 * items, new);
            let mut spsi = Mat::zeros(6 * items, new);
            for (i, (_, a0)) in frames.iter().enumerate() {
                let e_t = star(e_k);
                let e_r = star(apply(a0, e_k));
                let jv =
                    inertia[i].mul_vec(&[apply(a0, e_k).x, apply(a0, e_k).y, apply(a0, e_k).z]);
                let j_k = star(vec3(&jv));
                let pt = psi_new.block(6 * i, 0, 3, new);
                let pr = psi_new.block(6 * i + 3, 0, 3, new);
                epsi.set_block(6 * i, 0, &e_t.mul(&pt));
                epsi.set_block(6 * i + 3, 0, &e_r.mul(&pr));
                spsi.set_block(6 * i, 0, &e_t.mul(&mpsi_new.block(6 * i, 0, 3, new)));
                spsi.set_block(
                    6 * i + 3,
                    0,
                    &e_r.mul(&mpsi_new.block(6 * i + 3, 0, 3, new))
                        .sub(&j_k.mul(&pr)),
                );
            }
            let spsi = spsi.add(&self.m_loc.mul(&epsi));
            let n_new = psi.tr_mul(&spsi);
            let corner = n_new.block(first, 0, new, new);
            let nk = &mut self.n_red[k];
            nk.set_block(0, first, &n_new);
            nk.set_block(first, 0, &n_new.transpose().scale(-1.));
            nk.set_block(first, first, &corner.sub(&corner.transpose()).scale(0.5));
        }
        let mut c_full = Mat::zeros(6 * items, 9);
        let mut d_full = Mat::zeros(6 * items, 9);
        for k in 0..3 {
            for l in 0..3 {
                let (mut ek, mut el) = ([0.; 3], [0.; 3]);
                ek[k] = 1.;
                el[l] = 1.;
                let (ek, el) = (vec3(&ek), vec3(&el));
                for (i, (x0, a0)) in frames.iter().enumerate() {
                    let c = ek.cross(el.cross(*x0));
                    let ael = apply(a0, el);
                    let jl = inertia[i].mul_vec(&[ael.x, ael.y, ael.z]);
                    let d = apply(a0, ek).cross(vec3(&jl));
                    for (r, v) in [c.x, c.y, c.z].into_iter().enumerate() {
                        c_full.set(6 * i + r, 3 * k + l, v);
                    }
                    for (r, v) in [d.x, d.y, d.z].into_iter().enumerate() {
                        d_full.set(6 * i + 3 + r, 3 * k + l, v);
                    }
                }
            }
        }
        let c_new = mpsi_new.tr_mul(&c_full).add(&psi_new.tr_mul(&d_full));
        self.c_red.set_block(first, 0, &c_new);
    }

    // h_B of the quadratic velocity terms and the products of the angular velocity of F.
    fn quadratic_parts(&self, v_loc: &[f64]) -> (Vec<f64>, [f64; 9]) {
        let w = self.f.angular_velocity;
        let mut h = vec![0.; v_loc.len()];
        for i in 0..self.nb {
            let (x0, a0) = self.initial_item_frame(i);
            let vt = vec3(&v_loc[6 * i..]);
            let vr = vec3(&v_loc[6 * i + 3..]);
            put(&mut h, 6 * i, w.cross(vt) * 2. - w.cross(w.cross(x0)));
            put(&mut h, 6 * i + 3, apply(&a0, w).cross(vr));
        }
        let wv = [w.x, w.y, w.z];
        let mut ww = [0.; 9];
        for k in 0..3 {
            for l in 0..3 {
                ww[3 * k + l] = wv[k] * wv[l];
            }
        }
        (h, ww)
    }

    /// Quadratic velocity terms of the inertial forces in F (`ComputeQuadraticVelocityTerms`):
    /// `g = Σ w_k N_k v - Σ w_k w_l C_kl - M_red h_B`, for the reduced velocities `v_loc` with the
    /// boundary translations rotated to F.
    pub fn quadratic_velocity_terms(&self, v_loc: &[f64]) -> Result<Vec<f64>, CmsError> {
        let n = 6 * self.nb + self.nm;
        if v_loc.len() != n || !v_loc.iter().all(|v| v.is_finite()) {
            return Err(CmsError::InvalidInput);
        }
        let w = self.f.angular_velocity;
        let (h, ww) = self.quadratic_parts(v_loc);
        let mut g = vec![0.; n];
        for (k, wk) in [w.x, w.y, w.z].into_iter().enumerate() {
            let nv = self.n_red[k].mul_vec(v_loc);
            g.iter_mut().zip(nv).for_each(|(g, x)| *g += wk * x);
        }
        let cw = self.c_red.mul_vec(&ww);
        let mh = self.m_red.mul_vec(&h);
        Ok(g.iter()
            .zip(cw)
            .zip(mh)
            .map(|((g, c), m)| g - c - m)
            .collect())
    }

    /// Jacobian of [Self::quadratic_velocity_terms] with respect to the velocities, the angular
    /// velocity of F included through `Q_0` (`ComputeQuadraticVelocityJacobian`).
    pub fn quadratic_velocity_jacobian(&self, v_loc: &[f64]) -> Result<Mat, CmsError> {
        let n = 6 * self.nb + self.nm;
        if v_loc.len() != n || !v_loc.iter().all(|v| v.is_finite()) {
            return Err(CmsError::InvalidInput);
        }
        let w = self.f.angular_velocity;
        let mut dh_dv = Mat::zeros(n, n);
        let mut dh_dw = Mat::zeros(n, 3);
        for i in 0..self.nb {
            let (x0, a0) = self.initial_item_frame(i);
            let vt = vec3(&v_loc[6 * i..]);
            let vr = vec3(&v_loc[6 * i + 3..]);
            dh_dv.set_block(6 * i, 6 * i, &star(w).scale(2.));
            dh_dv.set_block(6 * i + 3, 6 * i + 3, &star(apply(&a0, w)));
            let wx = [w.x, w.y, w.z];
            let xx = [x0.x, x0.y, x0.z];
            let mut b = star(vt).scale(-2.);
            for r in 0..3 {
                b.add_at(r, r, -w.dot(x0));
                for c in 0..3 {
                    b.add_at(r, c, -wx[r] * xx[c] + 2. * xx[r] * wx[c]);
                }
            }
            dh_dw.set_block(6 * i, 0, &b);
            dh_dw.set_block(6 * i + 3, 0, &star(vr).mul(&m3(&a0)).scale(-1.));
        }
        let wv = [w.x, w.y, w.z];
        let mut dww = Mat::zeros(9, 3);
        for k in 0..3 {
            for l in 0..3 {
                dww.add_at(3 * k + l, k, wv[l]);
                dww.add_at(3 * k + l, l, wv[k]);
            }
        }
        let mut dg_dw = Mat::zeros(n, 3);
        for (k, n_k) in self.n_red.iter().enumerate() {
            dg_dw.set_col(k, &n_k.mul_vec(v_loc));
        }
        let dg_dw = dg_dw.sub(&self.c_red.mul(&dww).add(&self.m_red.mul(&dh_dw)));
        let mut jac = self.n_red[0]
            .scale(w.x)
            .add(&self.n_red[1].scale(w.y))
            .add(&self.n_red[2].scale(w.z));
        jac = jac
            .sub(&self.m_red.mul(&dh_dv))
            .add(&dg_dw.mul(&self.q0.block(3, 0, 3, n)));
        Ok(jac)
    }

    // P_W H P_Wᵀ (GetCorotationalTransformation).
    fn corotate(&self, h: &Mat) -> Mat {
        let rf = m3(&rot(self.f.rotation));
        let rt = rf.transpose();
        let mut out = h.clone();
        let nb = self.nb;
        let nm = h.cols() - 6 * nb;
        for r in 0..nb {
            for c in 0..nb {
                out.set_block(6 * r, 6 * c, &rf.mul(&h.block(6 * r, 6 * c, 3, 3)).mul(&rt));
                out.set_block(6 * r + 3, 6 * c, &h.block(6 * r + 3, 6 * c, 3, 3).mul(&rt));
                out.set_block(6 * r, 6 * c + 3, &rf.mul(&h.block(6 * r, 6 * c + 3, 3, 3)));
            }
        }
        for i in 0..nb {
            out.set_block(6 * i, 6 * nb, &rf.mul(&h.block(6 * i, 6 * nb, 3, nm)));
            out.set_block(6 * nb, 6 * i, &h.block(6 * nb, 6 * i, nm, 3).mul(&rt));
        }
        out
    }

    fn rotate_boundary(&self, v: &mut [f64], back: bool) {
        let r = rot(self.f.rotation);
        for i in 0..self.nb {
            let x = vec3(&v[6 * i..]);
            put(v, 6 * i, if back { apply_t(&r, x) } else { apply(&r, x) });
        }
    }

    /// Tangent mass, stiffness and damping matrices of the reduced coordinates with the given
    /// factors (`ComputeModalKRMmatricesGlobal`): the reduced matrices rotated by F, the geometric
    /// stiffness of the floating frame and the gyroscopic damping of the quadratic velocity terms.
    /// A zero factor leaves its matrix zero.
    pub fn tangent_matrices(
        &mut self,
        kf: f64,
        rf: f64,
        mf: f64,
    ) -> Result<TangentMatrices, CmsError> {
        if ![kf, rf, mf].iter().all(|v| v.is_finite()) {
            return Err(CmsError::InvalidInput);
        }
        let n = 6 * self.nb + self.nm;
        if self.nsc > 0 {
            self.static_correction_blocks();
            self.inertia_invariants(n - self.nsc);
        }
        let mut t = TangentMatrices {
            mass: Mat::zeros(n, n),
            stiffness: Mat::zeros(n, n),
            damping: Mat::zeros(n, n),
        };
        if mf != 0. {
            t.mass = self.corotate(&self.m_red);
        }
        if self.nsc > 0 || self.ptkp.is_none() {
            self.ptkp = Some(self.p_perp.tr_mul(&self.k_red.mul(&self.p_perp)));
        }
        if self.nsc > 0 || self.ptrp.is_none() {
            self.ptrp = Some(self.p_perp.tr_mul(&self.r_red.mul(&self.p_perp)));
        }
        let ptkp = self.ptkp.clone().unwrap_or(Mat::zeros(n, n));
        if kf != 0. {
            t.stiffness = self.corotate(&ptkp);
        }
        if rf != 0. {
            t.damping = self.corotate(self.ptrp.as_ref().unwrap_or(&Mat::zeros(n, n)));
        }
        if kf != 0. {
            let d = self.local_deformations();
            let g = self.p_perp.tr_mul_vec(&self.k_red.mul_vec(&d.elastic));
            let mut v1 = Mat::zeros(n, 6);
            let mut v2 = Mat::zeros(n, 6);
            for i in 0..self.nb {
                v1.set_block(6 * i, 3, &star(vec3(&g[6 * i..])));
                v2.set_block(6 * i, 3, &star(vec3(&d.displacement[6 * i..])));
            }
            let geometric = v1
                .scale(-1.)
                .add(&ptkp.mul(&v2))
                .mul(&self.p_f)
                .mul(&self.q0);
            t.stiffness = t.stiffness.add(&self.corotate(&geometric));
        }
        if rf != 0. {
            let mut v = self.vb.clone();
            v.extend(&self.qd);
            self.rotate_boundary(&mut v, true);
            let jac = self.quadratic_velocity_jacobian(&v)?;
            t.damping = t.damping.add(&self.corotate(&jac));
        }
        self.tangent = t.clone();
        Ok(t)
    }

    /// Generalized forces on the reduced coordinates (the reduced part of `IntLoadResidual_F`):
    /// elastic and damping forces, quadratic velocity terms, gravity `g` (m/s²) on all items if
    /// automatic gravity is set, and the loads `applied` on the internal items (6 per item: force in
    /// the absolute frame, torque in the item frame), with the update of the static correction mode.
    /// Forces of the boundary items themselves are not included.
    pub fn forces(&mut self, gravity: Vec3, applied: &[f64]) -> Result<Vec<f64>, CmsError> {
        let (nb6, ni6) = (6 * self.nb, 6 * self.ni);
        let n = nb6 + self.nm;
        if applied.len() != ni6 || !applied.iter().all(|v| v.is_finite()) || !gravity.is_finite() {
            return Err(CmsError::InvalidInput);
        }
        let d = self.local_deformations();
        let ke = self.k_red.mul_vec(&d.elastic);
        let re = self.r_red.mul_vec(&d.elastic_velocity);
        let sum: Vec<f64> = ke.iter().zip(&re).map(|(a, b)| a + b).collect();
        let mut f = self.p_perp.tr_mul_vec(&sum);
        self.rotate_boundary(&mut f, false);
        let mut out: Vec<f64> = f.iter().map(|v| -v).collect();
        let mut v = self.vb.clone();
        v.extend(&self.qd);
        self.rotate_boundary(&mut v, true);
        let mut g = self.quadratic_velocity_terms(&v)?;
        self.rotate_boundary(&mut g, false);
        out.iter_mut().zip(&g).for_each(|(o, g)| *o -= g);
        let mut internal = applied.to_vec();
        if self.settings.automatic_gravity {
            let r = rot(self.f.rotation);
            let gl = apply_t(&r, gravity);
            let mut acc = vec![0.; nb6 + ni6];
            for i in 0..self.nb + self.ni {
                put(&mut acc, 6 * i, gl);
            }
            let mut fg = self.m_loc.mul_vec(&acc);
            for i in 0..self.nb + self.ni {
                let x = apply(&r, vec3(&fg[6 * i..]));
                put(&mut fg, 6 * i, x);
                fg[6 * i + 3..6 * i + 6].fill(0.);
            }
            internal
                .iter_mut()
                .zip(&fg[nb6..])
                .for_each(|(a, b)| *a += b);
            out.iter_mut().zip(&fg[..nb6]).for_each(|(o, b)| *o += b);
        }
        self.forces_internal = internal.clone();
        if internal.iter().any(|v| *v != 0.) {
            let mut f_loc = internal;
            self.rotate_internal(&mut f_loc, true);
            let mut fs = self.psi_s.tr_mul_vec(&f_loc);
            self.rotate_boundary(&mut fs, false);
            out.iter_mut().zip(&fs).for_each(|(o, x)| *o += x);
            let fd = self.psi_d.tr_mul_vec(&f_loc);
            out[nb6..n - self.nsc]
                .iter_mut()
                .zip(&fd)
                .for_each(|(o, x)| *o += x);
            if self.nsc > 0 {
                self.update_static_correction(&f_loc)?;
                out[n - 1] += self.psi_cor.tr_mul_vec(&f_loc)[0];
            }
        }
        Ok(out)
    }

    /// Loads on the internal items of the last [Self::forces] call, gravity included
    /// (`m_full_forces_internal`).
    pub fn internal_forces(&self) -> &[f64] {
        &self.forces_internal
    }

    fn rotate_internal(&self, v: &mut [f64], back: bool) {
        let r = rot(self.f.rotation);
        for i in 0..self.ni {
            let x = vec3(&v[6 * i..]);
            put(v, 6 * i, if back { apply_t(&r, x) } else { apply(&r, x) });
        }
    }

    // UpdateStaticCorrectionMode for the internal loads in F.
    fn update_static_correction(&mut self, f_loc: &[f64]) -> Result<(), CmsError> {
        let ni6 = 6 * self.ni;
        let mut rhs = f_loc.to_vec();
        rhs.resize(ni6 + self.nci, 0.);
        let x = self.k_iic.solve(&rhs)?;
        let nb6 = 6 * self.nb;
        let expected = self.m_red.block(0, 0, nb6, nb6).diagonal_mean();
        let mut cor = Mat::zeros(ni6, 1);
        cor.set_col(0, &x[..ni6]);
        let m_rr = cor.tr_mul(&self.m_ii.mul(&cor)).get(0, 0);
        let s = (expected / m_rr).sqrt();
        if !s.is_finite() {
            return Err(CmsError::Singular);
        }
        self.psi_cor = cor.scale(s);
        let mut l = Mat::zeros(self.nci, 1);
        l.set_col(0, &x[ni6..]);
        self.psi_cor_l = l.scale(s);
        let c = nb6 + self.nm - 1;
        self.psi.set_block(nb6, c, &self.psi_cor);
        self.psi.set_block(nb6 + ni6, c, &self.psi_cor_l);
        if let Some(full) = &self.r_loc {
            // Only the last column of Psi has changed. Update the last row and mirror it,
            // excluding the constraint multipliers as in the initial projection.
            let mut weighted = full.tr_mul_vec(&self.psi.col(c)[..nb6 + ni6]);
            weighted.resize(self.psi.rows(), 0.);
            for (j, value) in self.psi.tr_mul_vec(&weighted).into_iter().enumerate() {
                self.r_red.set(c, j, value);
                self.r_red.set(j, c, value);
            }
        }
        Ok(())
    }

    /// Recover the positions and velocities of the internal items from the reduced state
    /// (`UpdateInternalState`), with the current floating frame.
    pub fn update_internal_state(&mut self) {
        let (nb6, ni6) = (6 * self.nb, 6 * self.ni);
        let count = self.nm - self.nsc;
        let e = self.local_deformations().elastic;
        let mut dx = self.psi_s.mul_vec(&e[..nb6]);
        let dd = self.psi_d.mul_vec(&e[nb6..nb6 + count]);
        dx.iter_mut().zip(dd).for_each(|(a, b)| *a += b);
        if self.nsc > 0 {
            let dc = self.psi_cor.mul_vec(&e[nb6 + count..]);
            dx.iter_mut().zip(dc).for_each(|(a, b)| *a += b);
        }
        let (rf, rf0) = (rot(self.f.rotation), rot(self.f0.rotation));
        let mut x = self.xb.clone();
        x.resize(7 * (self.nb + self.ni), 0.);
        for i in 0..self.ni {
            let at = 7 * (self.nb + i);
            let r_if0 = apply_t(&rf0, vec3(&self.x0[at..]) - self.f0.position);
            let r_i = self.f.position + apply(&rf, r_if0 + vec3(&dx[6 * i..]));
            x[at..at + 3].copy_from_slice(&[r_i.x, r_i.y, r_i.z]);
            let delta = from_rot_vec(vec3(&dx[6 * i + 3..]));
            let q =
                self.f.rotation * self.f0.rotation.conjugate() * quat(&self.x0[at + 3..]) * delta;
            x[at + 3..at + 7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
        }
        let mut vloc = self.vb.clone();
        self.rotate_boundary(&mut vloc, true);
        let mut vi = self.psi_s.mul_vec(&vloc);
        let vd = self.psi_d.mul_vec(&self.qd[..count]);
        vi.iter_mut().zip(vd).for_each(|(a, b)| *a += b);
        self.rotate_internal(&mut vi, false);
        if self.nsc > 0 {
            let mut vc = self.psi_cor.mul_vec(&self.qd[count..]);
            self.rotate_internal(&mut vc, false);
            vi.iter_mut().zip(vc).for_each(|(a, b)| *a += b);
        }
        let mut v = self.vb.clone();
        v.extend(vi);
        debug_assert_eq!(v.len(), nb6 + ni6);
        self.full_x = x;
        self.full_v = v;
    }

    /// Full state of all items, boundary then internal: positions and quaternions (7 per item) and
    /// velocities (6 per item), from the last recovery of the internal items (`GetDeformedState`).
    /// Together with the full model this is the switch back to the full assembly.
    pub fn full_state(&self) -> (&[f64], &[f64]) {
        (&self.full_x, &self.full_v)
    }

    /// Initial positions of all items (`GetInitialState`).
    pub fn initial_state(&self) -> &[f64] {
        &self.x0
    }

    /// Stop the reduced assembly (`ForceToRest`): zero velocities of the boundary items and zero
    /// modal velocities, positions kept, then the update of [Self::set_state].
    pub fn force_to_rest(&mut self) -> Result<(), CmsError> {
        let (x, v) = self.state();
        self.set_state(&x, &vec![0.; v.len()])?;
        self.qdd.fill(0.);
        Ok(())
    }

    /// Modal accelerations, the static correction coordinate last (`GetModalCoordinatesAccLevel`):
    /// those of the last step of [super::CmsSystem], zero after a reduction and [Self::force_to_rest].
    pub fn modal_accelerations(&self) -> &[f64] {
        &self.qdd
    }

    // Set by the step of the system; the length is that of the modal coordinates.
    pub(crate) fn set_modal_accelerations(&mut self, qdd: Vec<f64>) {
        if qdd.len() == self.nm {
            self.qdd = qdd;
        }
    }

    /// Whether the assembly can be saved by a `ChSystem` checkpoint (`SupportsCheckpoint`): never
    /// for a reduced assembly (ChCmsAssembly.cpp:1904-1906); it is saved by
    /// [Self::save_reduced_model]. [super::CmsItems::supports_checkpoint] answers for the items
    /// before the reduction.
    pub fn supports_checkpoint(&self) -> bool {
        false
    }

    /// Increment `Dv` from the reduced state `x` to `x_new` (`IntStateGetIncrement`, with
    /// `ChBody::IntStateGetIncrement` for the boundary items): position differences, the rotation
    /// vector of `q⁻¹ q_new` in the item frame for each boundary item, and the differences of the
    /// modal coordinates. Both states have [Self::state] layout; rejects other lengths and
    /// non-finite values.
    pub fn state_increment(&self, x_new: &[f64], x: &[f64]) -> Result<Vec<f64>, CmsError> {
        if x.len() != 7 * self.nb + self.nm {
            return Err(CmsError::InvalidInput);
        }
        self.layout()?
            .get_increment(x_new, x)
            .map_err(|_| CmsError::InvalidInput)
    }

    /// Reduced state `x` advanced by the increment `dv` (`IntStateIncrement`): positions added,
    /// rotations of the boundary items by `q exp(dv)`, modal coordinates added.
    pub fn state_add(&self, x: &[f64], dv: &[f64]) -> Result<Vec<f64>, CmsError> {
        if x.len() != 7 * self.nb + self.nm {
            return Err(CmsError::InvalidInput);
        }
        self.layout()?
            .increment(x, dv)
            .map_err(|_| CmsError::InvalidInput)
    }

    fn layout(&self) -> Result<StateLayout, CmsError> {
        let offsets: Vec<usize> = (0..self.nb).map(|i| 6 * i).collect();
        StateLayout::new(6 * self.nb + self.nm, &offsets).map_err(|_| CmsError::InvalidInput)
    }

    /// Multipliers of the internal constraints recovered from the reduced state, in the order of
    /// the internal constraint rows (`IntStateScatterReactions` in the reduced state,
    /// ChCmsAssembly.cpp:2398-2437): `-s Psi_L e`, with `Psi_L` the multiplier rows
    /// `[Psi_S_LambdaI, Psi_D_LambdaI, Psi_Cor_LambdaI]` of [Self::reduction_matrix], `e` the
    /// elastic coordinates of [Self::local_deformations] and `s` [Self::constraint_scale]. `None`
    /// without internal update or without internal constraints, where Chrono leaves the reactions
    /// of the internal links unchanged.
    pub fn internal_reactions(&self) -> Option<Vec<f64>> {
        if !self.settings.internal_nodes_update || self.nci == 0 {
            return None;
        }
        let e = self.local_deformations().elastic;
        let first = 6 * (self.nb + self.ni);
        Some(
            (0..self.nci)
                .map(|i| {
                    -self.scale_cq
                        * (0..e.len())
                            .map(|j| self.psi.get(first + i, j) * e[j])
                            .sum::<f64>()
                })
                .collect(),
        )
    }

    /// Cumulative time of the eigenvalue solve, in seconds (`GetTimeModalSolver`).
    pub fn time_modal_solver(&self) -> f64 {
        self.timers
            .modal_solver
            .read_at(0)
            .map_or(0., |r| r.seconds)
    }

    /// Cumulative time of the full matrices in F, in seconds (`GetTimeMatrixAssembly`).
    pub fn time_matrix_assembly(&self) -> f64 {
        self.timers
            .matrix_assembly
            .read_at(0)
            .map_or(0., |r| r.seconds)
    }

    /// Cumulative time of the reduction after the solve, in seconds (`GetTimeSetup`).
    pub fn time_setup(&self) -> f64 {
        self.timers.setup.read_at(0).map_or(0., |r| r.seconds)
    }

    /// Set the three timers to zero (`ResetTimers`).
    pub fn reset_timers(&mut self) {
        self.timers = CmsTimers::default();
    }

    /// Add the lumped mass of the reduced assembly, `c` times the diagonal of the modal mass
    /// matrix of the last tangent, to `md` from `offset` (`IntLoadLumpedMass_Md`, boundary
    /// velocities then modal ones), and add to `err` the sum of the upper off-diagonal entries of
    /// the modal mass matrix, which the lumping drops (unscaled, as `ChBody` adds the upper
    /// off-diagonal entries of its inertia, ChBody.cpp:250). Chrono at 47d2a9b0d1 added
    /// `Md.sum() - Md.diagonal().sum()` (ChCmsAssembly.cpp:2812).
    /// the diagonal of a vector is its first entry, so `err` grows by the sum of every entry of
    /// `md` but the first, the masses of all other items included; `compiled_quirks` keeps that.
    /// Rejects an `md` too short, a non-finite `c` or `err`, and leaves both unchanged then.
    pub fn load_lumped_mass(
        &self,
        md: &mut [f64],
        offset: usize,
        err: &mut f64,
        c: f64,
        compiled_quirks: bool,
    ) -> Result<(), CmsError> {
        let m = &self.tangent.mass;
        let n = m.rows();
        if offset.checked_add(n).is_none_or(|end| end > md.len())
            || !c.is_finite()
            || !err.is_finite()
        {
            return Err(CmsError::InvalidInput);
        }
        for (i, value) in md[offset..offset + n].iter_mut().enumerate() {
            *value += c * m.get(i, i);
        }
        *err += if compiled_quirks {
            md.iter().sum::<f64>() - md[0]
        } else {
            (0..n)
                .flat_map(|i| (i + 1..n).map(move |j| m.get(i, j)))
                .sum::<f64>()
        };
        Ok(())
    }

    /// Reset the reduced state to the initial configuration at rest: boundary items at their initial
    /// positions, zero modal coordinates, F = F0 and the internal items at their initial positions.
    /// `SetFullStateReset` of Chrono does nothing in the reduced state, where the size of its
    /// snapshot differs from that of the state (ChCmsAssembly.cpp:1457); `compiled_quirks` keeps
    /// that behaviour.
    pub fn reset(&mut self, compiled_quirks: bool) {
        if compiled_quirks {
            return;
        }
        let nb7 = 7 * self.nb;
        self.xb.copy_from_slice(&self.x0[..nb7]);
        self.vb.fill(0.);
        self.q.fill(0.);
        self.qd.fill(0.);
        self.f = self.f0;
        self.full_x = self.x0.clone();
        self.full_v.fill(0.);
        self.res_cf = vec![0.; 6];
    }
}

/// Factors of `K_IIc = [K_II, s Cq_II'; s Cq_II, 0]` from the internal stiffness and the nonzero
/// entries `(row, column, s Cq)` of the scaled internal constraint rows.
fn interior_factor(
    k_ii: &Mat,
    nci: usize,
    cq_ii: &[(usize, usize, f64)],
    solver: ModalSolver,
) -> Result<InteriorFactor, CmsError> {
    let ni6 = k_ii.rows();
    let mut kiic = Mat::zeros(ni6 + nci, ni6 + nci);
    kiic.set_block(0, 0, k_ii);
    for &(i, j, v) in cq_ii {
        kiic.set(ni6 + i, j, v);
        kiic.set(j, ni6 + i, v);
    }
    match solver {
        ModalSolver::SparseLu => kiic.factor().map(InteriorFactor::Lu),
        ModalSolver::SparseQr => kiic.factor_qr().map(InteriorFactor::Qr),
    }
    .ok_or(CmsError::Singular)
}

/// Columns `-K⁻¹ b` for each column `b` of `rhs`: the static modes (`b` from `[K_IB; s Cq_IB]`)
/// and the mode-acceleration shapes (`b` from `[M_II V; 0]`) of
/// `ChCmsAssembly::ApplyModeAccelerationTransformation`, steps 1 and 2. `solve` applies the inverse
/// of the interior stiffness, with the constraint rows if there are any. Returns the first
/// `interior` rows of the columns and the remaining rows, the constraint multipliers. The one
/// implementation of the fixed-interface subspace, used by [CmsAssembly] and [super::Component].
pub(crate) fn interface_modes<E>(
    rhs: &Mat,
    interior: usize,
    solve: impl Fn(&[f64]) -> Result<Vec<f64>, E>,
) -> Result<(Mat, Mat), E> {
    let extra = rhs.rows() - interior;
    let mut psi = Mat::zeros(interior, rhs.cols());
    let mut psi_l = Mat::zeros(extra, rhs.cols());
    for j in 0..rhs.cols() {
        let x = solve(&rhs.col(j))?;
        psi.set_col(j, &x[..interior].iter().map(|v| -v).collect::<Vec<_>>());
        psi_l.set_col(j, &x[interior..].iter().map(|v| -v).collect::<Vec<_>>());
    }
    Ok((psi, psi_l))
}

/// Scale each mode column of `psi` and of its multiplier rows `psi_l` by `factor(d)`, where `d`
/// is its modal mass `ψᵀ M_II ψ`.
pub(crate) fn normalize_modes(
    psi: &mut Mat,
    psi_l: &mut Mat,
    m_ii: &Mat,
    factor: impl Fn(f64) -> f64,
) {
    let m_dd = psi.tr_mul(&m_ii.mul(psi));
    for j in 0..psi.cols() {
        let s = factor(m_dd.get(j, j));
        for i in 0..psi.rows() {
            psi.set(i, j, psi.get(i, j) * s);
        }
        for i in 0..psi_l.rows() {
            psi_l.set(i, j, psi_l.get(i, j) * s);
        }
    }
}

// Rigid-body modes in the frame F of items at positions and rotations x (7 per item):
// [I, -X~; 0, R_itemᵀ R_F] for each item.
fn rigid_modes(x: &[f64], f: &FloatingFrame) -> Mat {
    let items = x.len() / 7;
    let mut u = Mat::zeros(6 * items, 6);
    let rf = rot(f.rotation);
    for i in 0..items {
        for k in 0..3 {
            u.set(6 * i + k, k, 1.);
        }
        let xb = apply_t(&rf, vec3(&x[7 * i..]) - f.position);
        u.set(6 * i, 4, xb.z);
        u.set(6 * i, 5, -xb.y);
        u.set(6 * i + 1, 3, -xb.z);
        u.set(6 * i + 1, 5, xb.x);
        u.set(6 * i + 2, 3, xb.y);
        u.set(6 * i + 2, 4, -xb.x);
        let r = rot(quat(&x[7 * i + 3..]).conjugate() * f.rotation);
        for (a, row) in r.iter().enumerate() {
            for (b, v) in row.iter().enumerate() {
                u.set(6 * i + 3 + a, 3 + b, *v);
            }
        }
    }
    u
}

// Matrices of the full model in the floating frame F0, partitioned (ComputeLocalFullKMCqMatrices and
// PartitionLocalSystemMatrices).
struct Parts {
    nb: usize,
    ni: usize,
    ncb: usize,
    nci: usize,
    f0: FloatingFrame,
    m_loc: Mat,
    k_loc: Mat,
    cq_loc: Mat,
    m_bb: Mat,
    m_bi: Mat,
    m_ib: Mat,
    m_ii: Mat,
    k_bb: Mat,
    k_bi: Mat,
    k_ib: Mat,
    k_ii: Mat,
    cq_ib: Mat,
    cq_ii: Mat,
    scale_cq: f64,
}

impl Parts {
    fn new(model: &FullModel) -> Result<Self, CmsError> {
        let (nb, ni, ncb, nci) = (
            model.boundary_items,
            model.internal_items,
            model.boundary_constraints,
            model.internal_constraints,
        );
        let items = nb.checked_add(ni).ok_or(CmsError::InvalidInput)?;
        let nc = ncb.checked_add(nci).ok_or(CmsError::InvalidInput)?;
        if nb == 0 || ni == 0 || items > 2000 || nc > 12000 {
            return Err(CmsError::InvalidInput);
        }
        let n = 6 * items;
        let m = Mat::from_rows(n, n, &model.mass).ok_or(CmsError::InvalidInput)?;
        let k = Mat::from_rows(n, n, &model.stiffness).ok_or(CmsError::InvalidInput)?;
        let cq = Mat::from_rows(nc, n, &model.jacobian).ok_or(CmsError::InvalidInput)?;
        if model.positions.len() != 7 * items
            || !model.positions.iter().all(|v| v.is_finite())
            || (0..items).any(|i| (quat(&model.positions[7 * i + 3..]).norm() - 1.).abs() > 1e-9)
            || !model.frame_position.is_finite()
            || !model.frame_rotation.is_finite()
            || (model.frame_rotation.norm() - 1.).abs() > 1e-9
        {
            return Err(CmsError::InvalidInput);
        }
        let f0 = FloatingFrame {
            position: model.frame_position,
            rotation: model.frame_rotation,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        };
        // L = diag(R_F, I) for each item.
        let rf = m3(&rot(f0.rotation));
        let mut l = Mat::zeros(n, n);
        for i in 0..items {
            l.set_block(6 * i, 6 * i, &rf);
            l.set_block(6 * i + 3, 6 * i + 3, &Mat::identity(3));
        }
        let m_loc = l.tr_mul(&m.mul(&l));
        let k_loc = l.tr_mul(&k.mul(&l));
        let cq_loc = cq.mul(&l);
        let (b6, i6) = (6 * nb, 6 * ni);
        let scale_cq = if nci > 0 { k_loc.diagonal_mean() } else { 1. };
        Ok(Self {
            nb,
            ni,
            ncb,
            nci,
            f0,
            m_bb: m_loc.block(0, 0, b6, b6),
            m_bi: m_loc.block(0, b6, b6, i6),
            m_ib: m_loc.block(b6, 0, i6, b6),
            m_ii: m_loc.block(b6, b6, i6, i6),
            k_bb: k_loc.block(0, 0, b6, b6),
            k_bi: k_loc.block(0, b6, b6, i6),
            k_ib: k_loc.block(b6, 0, i6, b6),
            k_ii: k_loc.block(b6, b6, i6, i6),
            cq_ib: cq_loc.block(ncb, 0, nci, b6),
            cq_ii: cq_loc.block(ncb, b6, nci, i6),
            m_loc,
            k_loc,
            cq_loc,
            scale_cq,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_settings_are_those_of_ch_cms_assembly() {
        let s = CmsSettings::default();
        assert_eq!(s.reduction, ReductionType::CraigBampton);
        assert!(!s.static_correction && !s.internal_nodes_update && !s.quirks.compiled_quirks);
        assert!(s.automatic_gravity);
    }

    // d log(exp(p) exp(d)) = J⁻¹(p) d, by central differences of step 1e-6 on both branches of the
    // coefficient. The truncation of the differences is about 1e-12 and their roundoff
    // eps / 1e-6 = 2e-10: 1e-8 is declared.
    #[test]
    fn inverse_right_jacobian_is_the_derivative_of_the_rotation_vector() {
        let quat_of = |v: Vec3| from_rot_vec(v);
        for p in [
            Vec3::new(2e-5, -1e-5, 3e-5),
            Vec3::new(0.3, -0.2, 0.4),
            Vec3::new(1.5, 1.0, -1.2),
        ] {
            let j = inverse_right_jacobian(p);
            for d in [Vec3::X, Vec3::Y, Vec3::Z] {
                let s = 1e-6;
                let plus = angle_axis_vector(quat_of(p) * quat_of(d * s));
                let minus = angle_axis_vector(quat_of(p) * quat_of(d * -s));
                let numeric = (plus - minus) * (0.5 / s);
                let exact = apply(&j, d);
                assert!(
                    (numeric - exact).norm() < 1e-8,
                    "{p:?} {d:?}: {numeric:?} {exact:?}"
                );
            }
        }
    }
}
