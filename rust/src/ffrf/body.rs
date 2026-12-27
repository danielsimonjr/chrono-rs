//! `ChFfrfBody` (ChFfrfBody.h, ChFfrfBody.cpp; Project Chrono, BSD-3-Clause): a reduced flexible body with an
//! explicit floating frame, six mean-axis constraints and its boundary nodes in absolute coordinates, as an
//! [Integrable] system that the implicit timesteppers of [crate::timestepper] advance.
//!
//! The state follows the C++ state vector of the body: the boundary nodes (position, or position and orientation
//! quaternion for xyzrot nodes; velocity, or velocity and local angular velocity), then the frame position and
//! quaternion and the modal coordinates (frame velocity in absolute axes, angular velocity in frame axes, modal rates).
//! The body owns its boundary nodes, which carry no mass of their own (the boundary mass is in the coupled mass), and
//! the gravitational acceleration of its system. Units are those of the reduced model; angles are in radians.
//!
//! The instantaneous mass, forces and constraints come from [crate::ffrf::Model::evaluate]; this module adds the
//! boundary coordinates of the nodes, the evaluation cache and its statistics, the modified Newton tangent of
//! `Evaluate(true)`, the damping block, the state increments and the linear solve of a step. The C++ solves the
//! step with the direct solver of its system; this port solves the dense saddle-point system of the body.
use super::reduction::ReducedModel;
use crate::ffrf::{inverse_left, left_coefficients, measured_limit};
use crate::linear::LinearError;
use crate::math::{Frame, Quat, Vec3};
use crate::timer::Timer;
use crate::timestepper::{Correction, Integrable};
use std::fmt;

mod contact;
pub use contact::{ContactMaterial, ContactSettings, MeshContact};

/// An error of the body, with the message of the C++ exception.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BodyError(pub String);

impl fmt::Display for BodyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for BodyError {}

fn fail<T>(text: impl Into<String>) -> Result<T, BodyError> {
    Err(BodyError(text.into()))
}

type M3 = [[f64; 3]; 3];

// `x > 0` and finite, false for NaN.
fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.
}
// `error <= limit`, false for NaN.
fn within(error: f64, limit: f64) -> bool {
    matches!(
        error.partial_cmp(&limit),
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
    )
}

fn v3(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}
fn put(out: &mut [f64], v: Vec3) {
    out[..3].copy_from_slice(&[v.x, v.y, v.z]);
}
fn skew(a: Vec3) -> M3 {
    crate::ffrf::skew(a)
}
fn mat(q: Quat) -> M3 {
    let c = [Vec3::X, Vec3::Y, Vec3::Z].map(|u| q.rotate(u));
    std::array::from_fn(|i| std::array::from_fn(|j| [c[j].x, c[j].y, c[j].z][i]))
}
fn mul(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
fn tr(a: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
}
fn apply(a: &M3, x: Vec3) -> Vec3 {
    let r = |i: usize| a[i][0] * x.x + a[i][1] * x.y + a[i][2] * x.z;
    Vec3::new(r(0), r(1), r(2))
}
fn add(a: &M3, b: &M3, s: f64) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[i][j] + s * b[i][j]))
}
fn invert3(a: &M3) -> Option<M3> {
    let c = |i: usize, j: usize| {
        let (r0, r1) = ((i + 1) % 3, (i + 2) % 3);
        let (c0, c1) = ((j + 1) % 3, (j + 2) % 3);
        a[r0][c0] * a[r1][c1] - a[r0][c1] * a[r1][c0]
    };
    let det = a[0][0] * c(0, 0) + a[0][1] * c(0, 1) + a[0][2] * c(0, 2);
    (det != 0. && det.is_finite())
        .then(|| std::array::from_fn(|i| std::array::from_fn(|j| c(j, i) / det)))
}

// `InverseLeftDerivative`: the derivative of L(theta) along `direction`.
fn inverse_left_derivative(theta: Vec3, direction: Vec3) -> Option<M3> {
    let (a, b) = left_coefficients(theta)?;
    let (s, h) = (skew(theta), skew(direction));
    let hs = add(&mul(&h, &s), &mul(&s, &h), 1.);
    let ss = mul(&s, &s);
    let k = b * theta.dot(direction);
    Some(std::array::from_fn(|i| {
        std::array::from_fn(|j| -0.5 * h[i][j] + a * hs[i][j] + k * ss[i][j])
    }))
}

// `RotationVector`: the principal rotation vector of a relative rotation, refused at the chart cut.
fn rotation_vector(q: Quat, node: usize) -> Result<Vec3, BodyError> {
    let mut q = q.normalized();
    if q.w < 0. {
        q *= -1.;
    }
    let v = Vec3::new(q.x, q.y, q.z);
    let length = v.norm();
    let theta = if length < 1e-12 {
        v * 2.
    } else {
        v * (2. * length.atan2(q.w) / length)
    };
    if theta.norm() > std::f64::consts::PI - 1e-6 {
        return fail(format!(
            "FFRF boundary node {node} rotation reaches the principal chart cut"
        ));
    }
    Ok(theta)
}

/// A boundary node of the body (`ChNodeFEAxyz` or `ChNodeFEAxyzrot` without mass), in absolute coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BoundaryNode {
    /// Position, velocity and acceleration.
    pub position: Vec3,
    pub velocity: Vec3,
    pub acceleration: Vec3,
    /// Orientation, and angular velocity and acceleration in node axes; identity and zero for xyz nodes.
    pub rotation: Quat,
    pub angular_velocity: Vec3,
    pub angular_acceleration: Vec3,
    /// `GetForce` and `GetTorque`: the applied load, the force in absolute axes and the torque in node axes; see
    /// [Body::set_boundary_load].
    pub force: Vec3,
    pub torque: Vec3,
}

/// `ChFfrfBody::Evaluation`: the instantaneous terms of the body at its state. Matrices are row-major.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Evaluation {
    /// `q`, `qd`: the nq elastic coordinates and rates in reduced-model order.
    pub q: Vec<f64>,
    pub qd: Vec<f64>,
    /// `z`: frame-basis translation and angular velocity, then `qd` (6 + nq).
    pub z: Vec<f64>,
    /// `conv`: the convective acceleration, `zdot = B a + conv`.
    pub conv: Vec<f64>,
    /// `force`: the generalized residual forces in solver order (nv).
    pub force: Vec<f64>,
    /// `constraint`, `constraint_rate`: the normalized mean-axis residuals and their rates.
    pub constraint: [f64; 6],
    pub constraint_rate: [f64; 6],
    /// `R`: frame-to-absolute rotation.
    pub r: [[f64; 3]; 3],
    /// `B`: (6 + nq) x nv solver-speed-to-z map; `Mz`: (6 + nq) square inertia in z coordinates.
    pub b: Vec<f64>,
    pub mz: Vec<f64>,
    /// `mass`: nv square coupled solver mass `B^T Mz B`; `jac`: 6 x nv mean-axis derivative.
    pub mass: Vec<f64>,
    pub jac: Vec<f64>,
    /// `stiffness`: nv square modified Newton elastic tangent; empty unless asked for.
    pub stiffness: Vec<f64>,
}

/// `ChFfrfBody::EvaluationStatistics`: the counters of [Body::evaluate] and the times of its parts in seconds, which
/// stay zero without a clock ([Body::reset_evaluation_statistics]).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EvaluationStatistics {
    /// `requests`: calls of evaluate; `evaluations`: calls that found a changed state; `tangents`: tangent
    /// computations.
    pub requests: u64,
    pub evaluations: u64,
    pub tangents: u64,
    /// `lookup`: building and comparing the state key.
    pub lookup: f64,
    /// `mapping`: the kinematic map and the convective terms, with the checks of the model.
    pub mapping: f64,
    /// `invariants`: the inertia invariants and the generalized forces.
    pub invariants: f64,
    /// `projection`: the mass, forces and constraints in solver order.
    pub projection: f64,
    /// `tangent`: the stiffness.
    pub tangent: f64,
}

/// The kinematics of the state of a [Body].
#[derive(Clone, Debug)]
struct Trial {
    rotation: Quat,
    gravity: Vec3,
    q: Vec<f64>,
    speed: Vec<f64>,
    kinematics: super::Kinematics,
}

/// The part of [Body::evaluate] that ran last, with the data of the next one.
#[derive(Clone, Debug, Default)]
enum Part {
    #[default]
    None,
    Lookup(Vec<f64>),
    Mapping(Vec<f64>, Trial),
    Invariants(Vec<f64>, Trial, (Vec<f64>, Vec<f64>)),
    Projection,
    Tangent,
}

/// `ChFfrfBody`.
#[derive(Clone, Debug)]
pub struct Body {
    model: ReducedModel,
    nq: usize,
    nd: usize,
    nb: usize,
    per_node: usize,
    length: f64,
    inverse_elastic_scale: Vec<f64>,
    mean_axes: Vec<f64>,
    scaled_mean_axes: Vec<f64>,
    pose: Vec<f64>,
    speed: Vec<f64>,
    acceleration: Vec<f64>,
    reactions: [f64; 6],
    nodes: Vec<BoundaryNode>,
    gravity: Vec3,
    time: f64,
    statistics: EvaluationStatistics,
    time_evaluation: bool,
    clock: Option<fn() -> u64>,
    timer: Timer,
    part: Part,
    cache: Option<(Vec<f64>, Evaluation)>,
    tangent_valid: bool,
    contact: contact::BoundaryContact,
}

fn outside_limits() -> BodyError {
    BodyError("FFRF evaluation is nonfinite or outside the limits of this port".into())
}

// Rank of a row-major matrix by Gaussian elimination with full pivoting and Eigen's FullPivLU threshold.
fn full_pivot_rank(mut a: Vec<f64>, rows: usize, cols: usize) -> usize {
    let size = rows.min(cols);
    let mut pivots = Vec::with_capacity(size);
    for k in 0..size {
        let (mut best, mut at) = (0., (k, k));
        for i in k..rows {
            for j in k..cols {
                if a[i * cols + j].abs() > best {
                    best = a[i * cols + j].abs();
                    at = (i, j);
                }
            }
        }
        pivots.push(best);
        if best == 0. {
            break;
        }
        for j in 0..cols {
            a.swap(k * cols + j, at.0 * cols + j);
        }
        for i in 0..rows {
            a.swap(i * cols + k, i * cols + at.1);
        }
        for i in k + 1..rows {
            let f = a[i * cols + k] / a[k * cols + k];
            for j in k..cols {
                a[i * cols + j] -= f * a[k * cols + j];
            }
        }
    }
    let largest = pivots.first().copied().unwrap_or(0.);
    let threshold = f64::EPSILON * size as f64 * largest;
    pivots.iter().filter(|&&p| p > threshold).count()
}

impl Body {
    /// `ChFfrfBody(model)`: the body of a reduced model, its boundary nodes at the reference configuration of a
    /// frame at the origin. Refuses the inconsistent models the C++ refuses, with its messages, and models outside
    /// the limits of [crate::ffrf::Model] (6 to 85 elastic coordinates).
    pub fn new(model: ReducedModel) -> Result<Self, BodyError> {
        let rotations = !model.boundary_rotations.is_empty();
        let per_node = if rotations { 6 } else { 3 };
        let n = model.boundary_reference.len();
        let nq = model.kbar.len().isqrt();
        let nb = per_node * n;
        let nd = nq as i64 - nb as i64;
        let finite = |v: &[f64], len: usize| v.len() == len && v.iter().all(|x| x.is_finite());
        if nb < (if rotations { 6 } else { 9 })
            || nd < 0
            || !model.boundary_reference.iter().all(|p| p.is_finite())
            || !finite(&model.mbar, nq * nq)
            || !finite(&model.kbar, nq * nq)
            || !finite(&model.gamma, nq * 6)
            || !finite(&model.m0, (6 + nq) * (6 + nq))
            || !finite(&model.c, 3 * nq * (6 + nq))
            || !finite(&model.h, 9 * nq * nq)
        {
            return fail("FFRF reduced model has incompatible dimensions or nonfinite data");
        }
        let nd = nd as usize;
        let d = 6 + nq;
        let mass = (model.m0[0] + model.m0[d + 1] + model.m0[2 * d + 2]) / 3.;
        if !positive(mass) {
            return fail("FFRF reference mass is nonpositive or nonfinite");
        }
        let mut trace = 0.;
        let mut squared = 0.;
        for i in 0..3 {
            trace += model.m0[(3 + i) * d + 3 + i];
            for j in 3..6 {
                squared += model.m0[i * d + j] * model.m0[i * d + j];
            }
        }
        let length = ((trace - squared / mass) / mass).sqrt();
        if !positive(length) {
            return fail("FFRF reference radius of gyration is nonpositive or nonfinite");
        }
        let mut inverse_elastic_scale = vec![1.; nq];
        if rotations {
            for offset in (0..nb).step_by(6) {
                inverse_elastic_scale[offset + 3..offset + 6].fill(1. / length);
            }
        }
        inverse_elastic_scale[nb..].fill(mass.sqrt());
        if !model.rbar.is_empty() {
            if !finite(&model.rbar, nq * nq) {
                return fail("FFRF Rbar is nonfinite or incorrectly sized");
            }
            let s = &inverse_elastic_scale;
            let scaled = |i: usize, j: usize| s[i] * model.rbar[i * nq + j] * s[j];
            let (mut error, mut norm) = (0., 0.);
            for i in 0..nq {
                for j in 0..nq {
                    error += (scaled(i, j) - scaled(j, i)).powi(2);
                    norm += scaled(i, j).powi(2);
                }
            }
            let (error, limit) = (error.sqrt(), 1e-12 * norm.sqrt());
            if !within(error, limit) {
                return fail(format!(
                    "FFRF Rbar is nonsymmetric{}",
                    measured_limit(error, limit)
                ));
            }
        }
        if rotations && model.boundary_rotations.len() != n {
            return fail("FFRF reference orientation count does not match the boundary node count");
        }
        for (i, q) in model.boundary_rotations.iter().enumerate() {
            let length = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
            if !q.is_finite() || (length - 1.).abs() > 1e-10 {
                return fail(format!(
                    "FFRF boundary node {i} has an invalid reference orientation"
                ));
            }
        }
        // m_mean_axes: Gamma^T with each row normalized.
        let mut mean_axes = vec![0.; 6 * nq];
        for i in 0..6 {
            let row: Vec<f64> = (0..nq).map(|k| model.gamma[6 * k + i]).collect();
            let scale = crate::dense::dot(&row, &row).sqrt();
            if scale == 0. {
                return fail(format!("FFRF mean-axis row {i} has zero norm"));
            }
            for k in 0..nq {
                mean_axes[i * nq + k] = row[k] / scale;
            }
        }
        if full_pivot_rank(mean_axes.clone(), 6, nq) != 6 {
            return fail("FFRF mean-axis matrix has rank below six");
        }
        let mut scaled_mean_axes = mean_axes.clone();
        for row in scaled_mean_axes.chunks_exact_mut(nq) {
            for (x, s) in row.iter_mut().zip(&inverse_elastic_scale) {
                *x *= s;
            }
            let norm = crate::dense::dot(row, row).sqrt();
            if norm > 0. {
                row.iter_mut().for_each(|x| *x /= norm);
            }
        }
        if model.online().validate().is_none() {
            return fail("FFRF reduced model is outside the limits of this port (6 to 85 elastic coordinates)");
        }
        let nodes = model
            .boundary_reference
            .iter()
            .enumerate()
            .map(|(i, &p)| BoundaryNode {
                position: p,
                rotation: model
                    .boundary_rotations
                    .get(i)
                    .copied()
                    .unwrap_or(Quat::IDENTITY),
                ..BoundaryNode::default()
            })
            .collect();
        let mut pose = vec![0.; 7 + nd];
        pose[3] = 1.;
        Ok(Self {
            model,
            nq,
            nd,
            nb,
            per_node,
            length,
            inverse_elastic_scale,
            mean_axes,
            scaled_mean_axes,
            pose,
            speed: vec![0.; 6 + nd],
            acceleration: vec![0.; 6 + nd],
            reactions: [0.; 6],
            nodes,
            gravity: Vec3::ZERO,
            time: 0.,
            statistics: EvaluationStatistics::default(),
            time_evaluation: false,
            clock: None,
            timer: Timer::default(),
            part: Part::None,
            cache: None,
            tangent_valid: false,
            contact: contact::BoundaryContact::default(),
        })
    }

    /// `Clone()`: refused, as in the C++, where a copy would keep the solver references of the original; use
    /// [Body::new] on the reduced model (the Rust value itself can be cloned).
    pub fn clone_item(&self) -> Result<Self, BodyError> {
        fail("FFRF cloning would retain solver references to the original body; create a new body from the reduced model")
    }

    /// `ArchiveOut`: refused, as in the C++.
    pub fn archive_out(&self) -> Result<(), BodyError> {
        fail("FFRF serialization would omit reduced data and boundary references")
    }

    /// `ArchiveIn`: refused, as in the C++.
    pub fn archive_in(&mut self) -> Result<(), BodyError> {
        fail("FFRF deserialization cannot restore reduced data and boundary references")
    }

    /// `IntLoadLumpedMass_Md`: refused, as in the C++; the mass is coupled.
    pub fn load_lumped_mass(&self) -> Result<(), BodyError> {
        fail("FFRF bodies have a coupled, nondiagonal mass; explicit integrators are not supported")
    }

    /// `GetReducedModel`.
    pub fn reduced_model(&self) -> &ReducedModel {
        &self.model
    }

    /// `GetBoundaryNodesXYZ` and `GetBoundaryNodesXYZrot`: the boundary nodes in the model's boundary order.
    pub fn boundary_nodes(&self) -> &[BoundaryNode] {
        &self.nodes
    }

    /// `GetNumCoordinatesModal`: the modal tail `nd = nq - nb`.
    pub fn num_coordinates_modal(&self) -> usize {
        self.nd
    }

    /// The gravitational acceleration of the system of the body (`ChSystem::SetGravitationalAcceleration`).
    pub fn set_gravity(&mut self, gravity: Vec3) -> Result<(), BodyError> {
        if !gravity.is_finite() {
            return fail("FFRF gravity is nonfinite");
        }
        self.gravity = gravity;
        Ok(())
    }

    /// `SetForce` and `SetTorque` of boundary node `index`: a force (absolute axes) and, for a node with rotations, a
    /// torque (node axes) that act until they are changed. Refused, with the load unchanged, for an unknown node,
    /// nonfinite values and a torque on a node without rotations.
    pub fn set_boundary_load(
        &mut self,
        index: usize,
        force: Vec3,
        torque: Vec3,
    ) -> Result<(), BodyError> {
        let rotations = self.per_node == 6;
        if !force.is_finite() || !torque.is_finite() || (!rotations && torque != Vec3::ZERO) {
            return fail("FFRF boundary load is nonfinite or a torque on a node without rotations");
        }
        let Some(node) = self.nodes.get_mut(index) else {
            return fail("FFRF boundary load is on an unknown node");
        };
        (node.force, node.torque) = (force, torque);
        Ok(())
    }

    /// `IntLoadResidual_F_applied`: `r += c F` with the loads on the boundary nodes only, without the forces of the
    /// body itself.
    pub fn load_residual_f_applied(&self, r: &mut [f64], c: f64) {
        for (node, r) in self.nodes.iter().zip(r.chunks_exact_mut(self.per_node)) {
            let load = [node.force, node.torque];
            for (out, f) in r.iter_mut().zip(load.iter().flat_map(|v| [v.x, v.y, v.z])) {
                *out += c * f;
            }
        }
    }

    /// The time of the state (`ChPhysicsItem::GetChTime`), in seconds.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// `GetFrame`.
    pub fn frame(&self) -> Frame {
        Frame {
            position: v3(&self.pose),
            rotation: Quat::new(self.pose[3], self.pose[4], self.pose[5], self.pose[6]),
        }
    }

    /// `SetState`: the frame, the modal coordinates `eta`, and the frame velocity and acceleration (absolute
    /// translation, angular in frame axes, then the modal rates). The boundary nodes are left as they are.
    pub fn set_state(
        &mut self,
        frame: &Frame,
        eta: &[f64],
        velocity: &[f64],
        acceleration: &[f64],
    ) -> Result<(), BodyError> {
        let q = frame.rotation;
        let finite = |v: &[f64], len: usize| v.len() == len && v.iter().all(|x| x.is_finite());
        if !frame.position.is_finite() {
            return fail("FFRF frame position contains nonfinite components");
        }
        if !q.is_finite()
            || ((q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt() - 1.).abs() > 1e-10
        {
            return fail("FFRF frame quaternion is nonfinite or nonunit");
        }
        if !finite(eta, self.nd) {
            return fail("FFRF eta has an incorrect size or nonfinite components");
        }
        if !finite(velocity, 6 + self.nd) {
            return fail("FFRF velocity has an incorrect size or nonfinite components");
        }
        if !finite(acceleration, 6 + self.nd) {
            return fail("FFRF acceleration has an incorrect size or nonfinite components");
        }
        put(&mut self.pose, frame.position);
        self.pose[3..7].copy_from_slice(&[q.w, q.x, q.y, q.z]);
        self.pose[7..].copy_from_slice(eta);
        self.speed.copy_from_slice(velocity);
        self.acceleration.copy_from_slice(acceleration);
        Ok(())
    }

    /// `Initialize`: place the body at the frame with the linear and angular velocity (absolute, and in frame axes)
    /// and the elastic coordinates and rates, each empty (zero), the modal tail (the boundary part then follows from
    /// the mean axes) or the complete vector. Sets the boundary nodes, clears the accelerations and reactions.
    /// Refuses elastic vectors that violate the mean axes, with the C++ messages; the body is unchanged then.
    pub fn initialize(
        &mut self,
        frame: &Frame,
        linear_velocity: Vec3,
        angular_velocity: Vec3,
        elastic: &[f64],
        elastic_velocity: &[f64],
    ) -> Result<(), BodyError> {
        let (nq, nb, nd) = (self.nq, self.nb, self.nd);
        // weighted = Mbb^-1 Gb^T, Gb the boundary columns of the normalized mean axes.
        let mbb: Vec<f64> = (0..nb)
            .flat_map(|i| self.model.mbar[i * nq..i * nq + nb].to_vec())
            .collect();
        let chol = crate::dense::Cholesky::with_limit(&mbb, nb)
            .map_err(|_| BodyError("FFRF boundary mass block is not positive definite".into()))?;
        let mut weighted = vec![0.; nb * 6];
        for k in 0..6 {
            let column = chol
                .solve(&self.mean_axes[k * nq..k * nq + nb])
                .map_err(|_| {
                    BodyError("FFRF boundary mass block is not positive definite".into())
                })?;
            for i in 0..nb {
                weighted[i * 6 + k] = column[i];
            }
        }
        let mut gw = vec![0.; 36];
        for i in 0..6 {
            for j in 0..6 {
                gw[i * 6 + j] = (0..nb)
                    .map(|k| self.mean_axes[i * nq + k] * weighted[k * 6 + j])
                    .sum();
            }
        }
        let complete = |value: &[f64], roundoff: f64| -> Result<Vec<f64>, BodyError> {
            let mut q = vec![0.; nq];
            if value.len() == nq {
                q.copy_from_slice(value);
            } else if value.len() == nd && nd > 0 {
                q[nb..].copy_from_slice(value);
                let rhs: Vec<f64> = (0..6)
                    .map(|i| -crate::dense::dot(&self.mean_axes[i * nq + nb..(i + 1) * nq], value))
                    .collect();
                if let Some(y) = crate::dense::solve_general(&gw, &rhs, 6) {
                    for i in 0..nb {
                        q[i] = (0..6).map(|k| weighted[i * 6 + k] * y[k]).sum();
                    }
                } else {
                    q.fill(f64::NAN);
                }
            } else if !value.is_empty() {
                return fail("FFRF elastic vector has an unsupported size; expected empty, the modal tail, or the complete vector");
            }
            if !q.iter().all(|x| x.is_finite()) {
                return fail("FFRF elastic vector is nonfinite");
            }
            let scaled: Vec<f64> = q
                .iter()
                .zip(&self.inverse_elastic_scale)
                .map(|(x, s)| x / s)
                .collect();
            let error = (0..6)
                .map(|i| {
                    crate::dense::dot(&self.scaled_mean_axes[i * nq..(i + 1) * nq], &scaled).abs()
                })
                .fold(0., f64::max);
            let limit = roundoff.max(1e-11 * crate::dense::dot(&scaled, &scaled).sqrt());
            if !within(error, limit) {
                return fail(format!(
                    "FFRF elastic vector violates the mean axes{}",
                    measured_limit(error, limit)
                ));
            }
            Ok(q)
        };
        let q = complete(elastic, f64::EPSILON * self.length)?;
        let qd = complete(elastic_velocity, 0.)?;
        if !linear_velocity.is_finite() || !angular_velocity.is_finite() {
            return fail("FFRF velocity has an incorrect size or nonfinite components");
        }
        let mut nodes = self.nodes.clone();
        let r = frame.rotation;
        let rm = mat(r);
        for (i, node) in nodes.iter_mut().enumerate() {
            let row = self.per_node * i;
            let a = self.model.boundary_reference[i] + v3(&q[row..]);
            node.position = frame.position + apply(&rm, a);
            node.velocity =
                linear_velocity + apply(&rm, angular_velocity.cross(a) + v3(&qd[row..]));
            node.acceleration = Vec3::ZERO;
            if self.per_node == 6 {
                let theta = v3(&q[row + 3..]);
                if theta.norm() >= std::f64::consts::PI - 1e-6 {
                    return fail(format!(
                        "FFRF boundary node {i} initial rotation reaches the principal chart cut"
                    ));
                }
                node.rotation = r
                    * crate::rotation_spline::from_rot_vec(theta)
                    * self.model.boundary_rotations[i];
                let relative = mul(&tr(&rm), &mat(node.rotation));
                let l = inverse_left(theta)
                    .and_then(|l| invert3(&l))
                    .ok_or_else(|| BodyError("FFRF elastic vector is nonfinite".into()))?;
                node.angular_velocity = apply(
                    &tr(&relative),
                    angular_velocity + apply(&l, v3(&qd[row + 3..])),
                );
                node.angular_acceleration = Vec3::ZERO;
            }
        }
        let mut velocity = vec![0.; 6 + nd];
        put(&mut velocity, linear_velocity);
        put(&mut velocity[3..], angular_velocity);
        velocity[6..].copy_from_slice(&qd[nb..]);
        self.set_state(frame, &q[nb..], &velocity, &vec![0.; 6 + nd])?;
        self.nodes = nodes;
        self.reactions = [0.; 6];
        Ok(())
    }

    /// `ForceToRest`: zero velocities and accelerations of the frame, the modes and the boundary nodes.
    pub fn force_to_rest(&mut self) {
        for node in &mut self.nodes {
            node.velocity = Vec3::ZERO;
            node.acceleration = Vec3::ZERO;
            node.angular_velocity = Vec3::ZERO;
            node.angular_acceleration = Vec3::ZERO;
        }
        self.speed.fill(0.);
        self.acceleration.fill(0.);
    }

    /// `GetLocalSpeed`: the solver speeds (boundary velocities, with local angular velocities for xyzrot nodes,
    /// then the frame and modal speeds).
    pub fn local_speed(&self) -> Vec<f64> {
        let mut s = vec![0.; self.nb + 6 + self.nd];
        for (i, node) in self.nodes.iter().enumerate() {
            let row = self.per_node * i;
            put(&mut s[row..], node.velocity);
            if self.per_node == 6 {
                put(&mut s[row + 3..], node.angular_velocity);
            }
        }
        s[self.nb..].copy_from_slice(&self.speed);
        s
    }

    /// `ResetEvaluationStatistics`: zero the counters and times (the cached evaluation stays valid).
    /// `time_evaluation` times the parts of the evaluations until the next reset, with the clock of
    /// [Self::set_evaluation_clock].
    pub fn reset_evaluation_statistics(&mut self, time_evaluation: bool) {
        self.statistics = EvaluationStatistics::default();
        self.time_evaluation = time_evaluation;
    }

    /// The monotonic clock of the timed evaluations, in nanoseconds; the C++ reads `std::chrono::steady_clock`. The
    /// times stay zero without a clock.
    pub fn set_evaluation_clock(&mut self, clock: Option<fn() -> u64>) {
        self.clock = clock;
    }

    /// `GetEvaluationStatistics`.
    pub fn evaluation_statistics(&self) -> EvaluationStatistics {
        self.statistics
    }

    fn state_key(&self) -> Vec<f64> {
        let mut key = self.pose.clone();
        key.extend(self.local_speed());
        key.extend([self.gravity.x, self.gravity.y, self.gravity.z]);
        for node in &self.nodes {
            key.extend([node.position.x, node.position.y, node.position.z]);
            if self.per_node == 6 {
                key.extend([
                    node.rotation.w,
                    node.rotation.x,
                    node.rotation.y,
                    node.rotation.z,
                ]);
            }
        }
        key
    }

    /// `Evaluate`: the instantaneous terms at the state, recomputed only when the state or the gravity changed, and
    /// the tangent when `with_stiffness` asks for it. Refuses a boundary rotation at the chart cut.
    pub fn evaluate(&mut self, with_stiffness: bool) -> Result<&Evaluation, BodyError> {
        self.start_evaluation();
        let clock = self.clock.filter(|_| self.time_evaluation);
        while self.evaluate_part(with_stiffness, clock.map(|c| c()))? {}
        self.evaluation()
    }

    /// The last evaluation, without a request to [Self::evaluate]; refused when the state has changed since.
    pub(crate) fn evaluation(&self) -> Result<&Evaluation, BodyError> {
        let key = self.state_key();
        match &self.cache {
            Some((cached, e)) if *cached == key => Ok(e),
            _ => fail("FFRF evaluation is missing"),
        }
    }

    /// Drop an evaluation in parts that was not finished.
    pub(crate) fn start_evaluation(&mut self) {
        self.part = Part::None;
    }

    /// Run the next part of [Self::evaluate], for a caller that reads the clock itself: `now` in nanoseconds ends the
    /// part of the call before and starts this one. True while a part is left or its time is open. The state must stay
    /// the same between the calls, or the evaluation is refused.
    pub(crate) fn evaluate_part(
        &mut self,
        with_stiffness: bool,
        now: Option<u64>,
    ) -> Result<bool, BodyError> {
        let mut seconds = 0.;
        if let Some(now) = now.filter(|_| self.time_evaluation) {
            if !matches!(self.part, Part::None) {
                seconds = self.timer.read_at(now).map_or(0., |r| r.seconds);
            }
            self.timer.start_at(now, true);
        }
        match std::mem::take(&mut self.part) {
            Part::None => {
                self.statistics.requests += 1;
                self.part = Part::Lookup(self.state_key());
            }
            Part::Lookup(key) => {
                self.statistics.lookup += seconds;
                if self
                    .cache
                    .as_ref()
                    .is_some_and(|(cached, _)| *cached == key)
                {
                    return self.start_tangent(with_stiffness);
                }
                if key != self.state_key() {
                    return fail("FFRF state changed during an evaluation");
                }
                self.statistics.evaluations += 1;
                self.cache = None;
                self.tangent_valid = false;
                self.part = Part::Mapping(key, self.trial()?);
            }
            Part::Mapping(key, trial) => {
                self.statistics.mapping += seconds;
                let loads = self.loads(&trial);
                self.part = Part::Invariants(key, trial, loads);
            }
            Part::Invariants(key, trial, loads) => {
                self.statistics.invariants += seconds;
                let e = self.project(trial, loads)?;
                self.cache = Some((key, e));
                self.part = Part::Projection;
            }
            Part::Projection => {
                self.statistics.projection += seconds;
                return self.start_tangent(with_stiffness);
            }
            Part::Tangent => {
                self.statistics.tangent += seconds;
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn start_tangent(&mut self, with_stiffness: bool) -> Result<bool, BodyError> {
        if !with_stiffness || self.tangent_valid {
            return Ok(false);
        }
        self.statistics.tangents += 1;
        let stiffness = self.tangent()?;
        if let Some((_, e)) = self.cache.as_mut() {
            e.stiffness = stiffness;
        }
        self.tangent_valid = true;
        self.part = Part::Tangent;
        Ok(true)
    }

    fn compute(&self) -> Result<Evaluation, BodyError> {
        let trial = self.trial()?;
        let loads = self.loads(&trial);
        self.project(trial, loads)
    }

    fn trial(&self) -> Result<Trial, BodyError> {
        let (nq, nb) = (self.nq, self.nb);
        let frame = self.frame();
        let rt = frame.rotation.normalized().conjugate();
        let mut q = vec![0.; nq];
        q[nb..].copy_from_slice(&self.pose[7..]);
        for (i, node) in self.nodes.iter().enumerate() {
            let row = self.per_node * i;
            let a = rt.rotate(node.position - frame.position);
            put(&mut q[row..], a - self.model.boundary_reference[i]);
            if self.per_node == 6 {
                let relative = rt * node.rotation;
                put(
                    &mut q[row + 3..],
                    rotation_vector(relative * self.model.boundary_rotations[i].conjugate(), i)?,
                );
            }
        }
        let speed = self.local_speed();
        let kinematics = self
            .model
            .online()
            .kinematics(frame.rotation.normalized(), &q, &speed)
            .ok_or_else(outside_limits)?;
        Ok(Trial {
            rotation: frame.rotation.normalized(),
            gravity: self.gravity,
            q,
            speed,
            kinematics,
        })
    }

    fn loads(&self, trial: &Trial) -> (Vec<f64>, Vec<f64>) {
        let online = self.model.online();
        online.loads(&trial.kinematics, trial.rotation, trial.gravity, &trial.q)
    }

    fn project(&self, trial: Trial, loads: (Vec<f64>, Vec<f64>)) -> Result<Evaluation, BodyError> {
        let Trial {
            rotation,
            q,
            speed,
            kinematics,
            ..
        } = trial;
        let e = self
            .model
            .online()
            .project(kinematics, loads, &q, &speed)
            .ok_or_else(outside_limits)?;
        Ok(Evaluation {
            qd: e.elastic_rate,
            z: e.z,
            conv: e.convective,
            force: e.force,
            constraint: e.constraint,
            constraint_rate: e.constraint_rate,
            r: mat(rotation),
            b: e.map,
            mz: e.local_mass,
            mass: e.mass,
            jac: e.jacobian,
            stiffness: Vec::new(),
            q,
        })
    }

    // The modified Newton elastic tangent of `Evaluate(true)`.
    fn tangent(&self) -> Result<Vec<f64>, BodyError> {
        let (nq, nb) = (self.nq, self.nb);
        let nv = nb + 6 + self.nd;
        let e = self.evaluation()?;
        let bq = &e.b[6 * nv..];
        let q = &e.q;
        let elastic: Vec<f64> = self
            .model
            .kbar
            .chunks_exact(nq)
            .map(|row| crate::dense::dot(row, q))
            .collect();
        let mut kb = vec![0.; nq * nv];
        for i in 0..nq {
            for k in 0..nq {
                let kik = self.model.kbar[i * nq + k];
                if kik != 0. {
                    for j in 0..nv {
                        kb[i * nv + j] += kik * bq[k * nv + j];
                    }
                }
            }
        }
        let mut s = vec![0.; nv * nv];
        for k in 0..nq {
            for i in 0..nv {
                let b = bq[k * nv + i];
                if b != 0. {
                    for j in 0..nv {
                        s[i * nv + j] += b * kb[k * nv + j];
                    }
                }
            }
        }
        let r = e.r;
        let rt = tr(&r);
        let block = |s: &mut [f64], row: usize, col: usize, m: &M3, sign: f64| {
            for i in 0..3 {
                for j in 0..3 {
                    s[(row + i) * nv + col + j] += sign * m[i][j];
                }
            }
        };
        let w = nb + 3;
        for (i, node) in self.nodes.iter().enumerate() {
            let row = self.per_node * i;
            let a = self.model.boundary_reference[i] + v3(&q[row..]);
            let sf = skew(v3(&elastic[row..]));
            block(&mut s, row, w, &mul(&r, &sf), -1.);
            block(&mut s, nb, w, &mul(&r, &sf), 1.);
            block(&mut s, w, row, &mul(&sf, &rt), 1.);
            block(&mut s, w, nb, &mul(&sf, &rt), -1.);
            block(&mut s, w, w, &mul(&sf, &skew(a)), 1.);
            if self.per_node == 6 {
                let relative = mul(&rt, &mat(node.rotation));
                let theta = v3(&q[row + 3..]);
                let f = v3(&elastic[row + 3..]);
                let l = inverse_left(theta)
                    .ok_or_else(|| BodyError("FFRF evaluation is nonfinite".into()))?;
                let moment = apply(&tr(&l), f);
                for side in 0..2 {
                    for axis in 0..3 {
                        let unit = [Vec3::X, Vec3::Y, Vec3::Z][axis];
                        let direction = if side == 0 {
                            -unit
                        } else {
                            apply(&relative, unit)
                        };
                        let dr = if side == 0 {
                            mul(&skew(-unit), &relative)
                        } else {
                            mul(&relative, &skew(unit))
                        };
                        let derivative = inverse_left_derivative(theta, apply(&l, direction))
                            .ok_or_else(|| BodyError("FFRF evaluation is nonfinite".into()))?;
                        let dm = apply(&tr(&derivative), f);
                        let col = if side == 0 { w } else { row + 3 } + axis;
                        let top = apply(&tr(&dr), moment) + apply(&tr(&relative), dm);
                        for (k, (t, m)) in [(top.x, dm.x), (top.y, dm.y), (top.z, dm.z)]
                            .into_iter()
                            .enumerate()
                        {
                            s[(row + 3 + k) * nv + col] += t;
                            s[(w + k) * nv + col] -= m;
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    fn num_velocities_total(&self) -> usize {
        self.nb + 6 + self.nd
    }

    /// The six mean-axis reactions (Lagrange multipliers) of the last step.
    pub fn reactions(&self) -> [f64; 6] {
        self.reactions
    }

    /// `IntStateGetIncrement` (ChFfrfBody.cpp:653): the speed-level increment `dv` that takes the position state `x`
    /// to `x_new`, the inverse of the timestepper increment. Positions and modal coordinates are differences; each
    /// rotation (of an xyzrot boundary node and of the frame) is the rotation vector of `q⁻¹ q_new`, in local axes.
    /// Both states have [Integrable::num_positions] values (wxyz quaternions); other lengths and nonfinite values are
    /// refused. Uses the rigid blocks of [crate::timestepper::StateLayout].
    pub fn state_get_increment(&self, x_new: &[f64], x: &[f64]) -> Result<Vec<f64>, BodyError> {
        let bad =
            || BodyError("FFRF state increment has an invalid size or nonfinite values".into());
        let np = self.num_positions();
        if x.len() != np || x_new.len() != np {
            return Err(bad());
        }
        let mut blocks: Vec<usize> = if self.per_node == 6 {
            (0..self.nodes.len()).map(|k| 6 * k).collect()
        } else {
            vec![]
        };
        blocks.push(self.nb);
        crate::timestepper::StateLayout::new(self.num_velocities_total(), &blocks)
            .and_then(|layout| layout.get_increment(x_new, x))
            .map_err(|_| bad())
    }
}

impl Integrable for Body {
    fn num_positions(&self) -> usize {
        self.nodes.len() * if self.per_node == 6 { 7 } else { 3 } + 7 + self.nd
    }

    fn num_velocities(&self) -> usize {
        self.num_velocities_total()
    }

    fn num_constraints(&self) -> usize {
        6
    }

    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        let (mut ox, mut ov) = (0, 0);
        for node in &self.nodes {
            put(&mut x[ox..], node.position);
            put(&mut v[ov..], node.velocity);
            if self.per_node == 6 {
                let r = node.rotation;
                x[ox + 3..ox + 7].copy_from_slice(&[r.w, r.x, r.y, r.z]);
                put(&mut v[ov + 3..], node.angular_velocity);
                ox += 7;
                ov += 6;
            } else {
                ox += 3;
                ov += 3;
            }
        }
        x[ox..ox + self.pose.len()].copy_from_slice(&self.pose);
        v[ov..ov + self.speed.len()].copy_from_slice(&self.speed);
        self.time
    }

    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, _full: bool) {
        let (mut ox, mut ov) = (0, 0);
        let rotations = self.per_node == 6;
        for node in &mut self.nodes {
            node.position = v3(&x[ox..]);
            node.velocity = v3(&v[ov..]);
            if rotations {
                node.rotation = Quat::new(x[ox + 3], x[ox + 4], x[ox + 5], x[ox + 6]);
                node.angular_velocity = v3(&v[ov + 3..]);
                ox += 7;
                ov += 6;
            } else {
                ox += 3;
                ov += 3;
            }
        }
        let (np, ns) = (self.pose.len(), self.speed.len());
        self.pose.copy_from_slice(&x[ox..ox + np]);
        self.speed.copy_from_slice(&v[ov..ov + ns]);
        self.time = time;
    }

    fn state_gather_acceleration(&self, a: &mut [f64]) {
        let mut o = 0;
        for node in &self.nodes {
            put(&mut a[o..], node.acceleration);
            if self.per_node == 6 {
                put(&mut a[o + 3..], node.angular_acceleration);
            }
            o += self.per_node;
        }
        a[o..o + self.acceleration.len()].copy_from_slice(&self.acceleration);
    }

    fn state_scatter_acceleration(&mut self, a: &[f64]) {
        let mut o = 0;
        let rotations = self.per_node == 6;
        for node in &mut self.nodes {
            node.acceleration = v3(&a[o..]);
            if rotations {
                node.angular_acceleration = v3(&a[o + 3..]);
            }
            o += if rotations { 6 } else { 3 };
        }
        let n = self.acceleration.len();
        self.acceleration.copy_from_slice(&a[o..o + n]);
    }

    fn state_gather_reactions(&self, l: &mut [f64]) {
        l[..6].copy_from_slice(&self.reactions);
    }

    fn state_scatter_reactions(&mut self, l: &[f64]) {
        self.reactions.copy_from_slice(&l[..6]);
    }

    fn state_increment_x(&self, x_new: &mut [f64], x: &[f64], dx: &[f64]) {
        let (mut ox, mut ov) = (0, 0);
        let rotations = self.per_node == 6;
        for _ in &self.nodes {
            for k in 0..3 {
                x_new[ox + k] = x[ox + k] + dx[ov + k];
            }
            if rotations {
                let old = Quat::new(x[ox + 3], x[ox + 4], x[ox + 5], x[ox + 6]);
                let r = old * crate::rotation_spline::from_rot_vec(v3(&dx[ov + 3..]));
                x_new[ox + 3..ox + 7].copy_from_slice(&[r.w, r.x, r.y, r.z]);
                ox += 7;
                ov += 6;
            } else {
                ox += 3;
                ov += 3;
            }
        }
        for k in 0..3 {
            x_new[ox + k] = x[ox + k] + dx[ov + k];
        }
        let old = Quat::new(x[ox + 3], x[ox + 4], x[ox + 5], x[ox + 6]);
        let r = old * crate::rotation_spline::from_rot_vec(v3(&dx[ov + 3..]));
        x_new[ox + 3..ox + 7].copy_from_slice(&[r.w, r.x, r.y, r.z]);
        for k in 0..self.nd {
            x_new[ox + 7 + k] = x[ox + 7 + k] + dx[ov + 6 + k];
        }
    }

    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        let Some(force) = self.evaluated().map(|e| e.force.clone()) else {
            return;
        };
        for (out, f) in r.iter_mut().zip(force) {
            *out += c * f;
        }
        self.load_residual_f_applied(r, c);
        self.load_contact_forces(r, c);
    }

    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        let Some(e) = self.evaluated() else { return };
        let nv = self.num_velocities_total();
        for (i, out) in r.iter_mut().enumerate().take(nv) {
            *out += c * crate::dense::dot(&e.mass[i * nv..(i + 1) * nv], &w[..nv]);
        }
    }

    fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        let Some(e) = self.evaluated() else { return };
        let nv = self.num_velocities_total();
        for k in 0..6 {
            for j in 0..nv {
                r[j] += c * e.jac[k * nv + j] * l[k];
            }
        }
    }

    fn load_constraint_c(&self, qc: &mut [f64], c: f64, _c_vel: f64, clamp: Option<f64>) {
        let Some(e) = self.evaluated() else { return };
        for (out, residual) in qc.iter_mut().zip(e.constraint) {
            let term = c * residual;
            *out += clamp.map_or(term, |limit| term.clamp(-limit, limit));
        }
    }

    fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], c: f64) {
        let Some(e) = self.evaluated() else { return };
        let nv = self.num_velocities_total();
        for (k, out) in qc.iter_mut().enumerate().take(6) {
            *out += c * crate::dense::dot(&e.jac[k * nv..(k + 1) * nv], &w[..nv]);
        }
    }

    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        let [c_a, c_v, c_x] = system.factors;
        // LoadKRMMatrices(-c_x, -c_v, c_a): H = m mass + k stiffness + r Bq^T Rbar Bq.
        let (k, r) = (-c_x, -c_v);
        let nv = self.num_velocities_total();
        let nq = self.nq;
        let e = self
            .evaluate(k != 0.)
            .map_err(|_| LinearError::NumericalBreakdown)?
            .clone();
        let mut h: Vec<f64> = e.mass.iter().map(|m| c_a * m).collect();
        if k != 0. {
            for (out, s) in h.iter_mut().zip(&e.stiffness) {
                *out += k * s;
            }
        }
        if r != 0. && !self.model.rbar.is_empty() {
            let bq = &e.b[6 * nv..];
            let mut rb = vec![0.; nq * nv];
            for i in 0..nq {
                for m in 0..nq {
                    let v = self.model.rbar[i * nq + m];
                    if v != 0. {
                        for j in 0..nv {
                            rb[i * nv + j] += v * bq[m * nv + j];
                        }
                    }
                }
            }
            for m in 0..nq {
                for i in 0..nv {
                    let b = bq[m * nv + i];
                    if b != 0. {
                        for j in 0..nv {
                            h[i * nv + j] += r * b * rb[m * nv + j];
                        }
                    }
                }
            }
        }
        // [H, Cq^T; Cq, 0] [Dv; -L] = [R; -Qc].
        let size = nv + 6;
        let mut a = vec![0.; size * size];
        for i in 0..nv {
            a[i * size..i * size + nv].copy_from_slice(&h[i * nv..(i + 1) * nv]);
        }
        for c in 0..6 {
            for j in 0..nv {
                a[(nv + c) * size + j] = e.jac[c * nv + j];
                a[j * size + nv + c] = e.jac[c * nv + j];
            }
        }
        let b: Vec<f64> = system.residual[..nv]
            .iter()
            .copied()
            .chain(system.constraints[..6].iter().map(|q| -q))
            .collect();
        if !b.iter().all(|x| x.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let z = crate::dense::solve_general(&a, &b, size).ok_or(LinearError::NumericalBreakdown)?;
        dv[..nv].copy_from_slice(&z[..nv]);
        for (out, w) in l[..6].iter_mut().zip(&z[nv..]) {
            *out = -w;
        }
        Ok(())
    }
}

impl Body {
    // The evaluation at the last scattered state, for the `load` methods that take `&self`: computed afresh when the
    // cache is stale (the timesteppers evaluate first through `state_solve_correction`, which updates the cache).
    fn evaluated(&self) -> Option<std::borrow::Cow<'_, Evaluation>> {
        let key = self.state_key();
        match &self.cache {
            Some((cached, e)) if *cached == key => Some(std::borrow::Cow::Borrowed(e)),
            _ => self.compute().ok().map(std::borrow::Cow::Owned),
        }
    }
}

/// Largest history text of the WebAssembly export, in bytes (16 MiB).
pub const MAX_HISTORY_BYTES: usize = 16 << 20;

/// `ChFfrfHistoryWriter`: the history of a body as CSV text, one row per [HistoryWriter::write] (the C++ writes the
/// file as it goes; here the text is kept and returned by [HistoryWriter::close]).
#[derive(Clone, Debug)]
pub struct HistoryWriter {
    text: String,
}

impl HistoryWriter {
    /// `ChFfrfHistoryWriter(body, file)`: the header row (time, frame position and quaternion, frame velocity in
    /// absolute axes, angular velocity in frame axes, q and qd of every elastic coordinate, kinetic and elastic energy).
    pub fn new(body: &Body) -> Self {
        let mut text = String::from("t,x,y,z,e0,e1,e2,e3,vx,vy,vz,wx,wy,wz");
        let nq = body.nq;
        for k in 0..nq {
            text.push_str(&format!(",q{k}"));
        }
        for k in 0..nq {
            text.push_str(&format!(",qd{k}"));
        }
        text.push_str(",kinetic_energy,elastic_energy\n");
        Self { text }
    }

    /// `Write`: one row for the current state of the body at `time`, numbers with 17 significant digits.
    pub fn write(&mut self, body: &mut Body, time: f64) -> Result<(), BodyError> {
        let frame = body.frame();
        let kbar = body.model.kbar.clone();
        let nq = body.nq;
        let e = body.evaluate(false)?;
        let v = mat(frame.rotation);
        let v = apply(&v, v3(&e.z));
        let r = frame.rotation;
        let g = |x: f64| crate::cxx_text::general(x, 17);
        let mut fields = vec![
            time,
            frame.position.x,
            frame.position.y,
            frame.position.z,
            r.w,
            r.x,
            r.y,
            r.z,
            v.x,
            v.y,
            v.z,
            e.z[3],
            e.z[4],
            e.z[5],
        ];
        fields.extend(&e.q);
        fields.extend(&e.qd);
        let d = e.z.len();
        let kinetic = 0.5
            * (0..d)
                .map(|i| e.z[i] * crate::dense::dot(&e.mz[i * d..(i + 1) * d], &e.z))
                .sum::<f64>();
        let elastic = 0.5
            * (0..nq)
                .map(|i| e.q[i] * crate::dense::dot(&kbar[i * nq..(i + 1) * nq], &e.q))
                .sum::<f64>();
        fields.extend([kinetic, elastic]);
        let row: Vec<String> = fields.into_iter().map(g).collect();
        self.text.push_str(&row.join(","));
        self.text.push('\n');
        Ok(())
    }

    /// [Self::write] when the text stays within `max_bytes`; otherwise refused with the text unchanged. The C++ writes
    /// to a file; a text in memory needs this bound (the WebAssembly export uses [MAX_HISTORY_BYTES]).
    pub fn write_within(
        &mut self,
        body: &mut Body,
        time: f64,
        max_bytes: usize,
    ) -> Result<(), BodyError> {
        let before = self.text.len();
        self.write(body, time)?;
        if self.text.len() > max_bytes {
            self.text.truncate(before);
            return fail(format!(
                "FFRF history text would exceed {max_bytes} bytes, the limit of this port"
            ));
        }
        Ok(())
    }

    /// The length of the history text in bytes.
    pub fn text_len(&self) -> usize {
        self.text.len()
    }

    /// `Close`: the text of the history.
    pub fn close(self) -> String {
        self.text
    }
}
