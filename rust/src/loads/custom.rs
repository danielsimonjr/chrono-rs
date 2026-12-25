//! The load hooks of chrono/physics: `ChLoadable` (as `ChBody` implements it), `ChLoadJacobians`, `ChLoadCustom` and
//! `ChLoadCustomMultiple` (a user `ComputeQ` with finite-difference or analytic Jacobians), `ChLoadContainer` and
//! `ChLoadBodyInertia`.
//!
//! A [LoadCustom] evaluates the generalized load `Q(x, w)` of its loadables and its Jacobians `K = -dQ/dx`,
//! `R = -dQ/dw` and `M = -dQ/da`, and loads them into the residual, the lumped mass and the KRM block with the
//! offsets of the loadables, as the C++ hooks do. The rigid step of `physics::System` takes its loads through
//! [super::BodyLoad], [super::Bushing] and `System::add_custom_load`, which steps the loads of this module.
//!
//! Three C++ behaviours are not copied. `ChLoadBodyInertia` computes its force rows in body axes and loads them as
//! world forces (see [BodyInertiaLoad::compiled_quirks]). `ChLoadCustom::ComputeJacobian` (and `ChLoad::ComputeJacobian`) leaves `Q` at
//! its last perturbed evaluation `Q(x, w + δ e_n)`, which `ChLoadBase::Update` then loads into the residual of a stiff
//! load; [LoadCustom::compute_jacobian] restores `Q(x, w)`. `ChLoadCustom::LoadIntLoadLumpedMass_Md` assigns the
//! lumping error instead of adding to it, so `ChLoadContainer` reports the error of its last load only;
//! [LoadContainer::load_lumped_mass] adds the errors of its loads.
use std::fmt;

use super::{Loadable, MAX_LOAD_COORDS};
use crate::math::{Quat, Vec3};
use crate::rotation_spline::from_rot_vec;

/// Step of the finite-difference Jacobians of `ChLoadCustom::ComputeJacobian`.
pub const LOAD_FD_DELTA: f64 = 1e-8;
/// Largest number of loadables of one load.
pub const MAX_LOADABLES: usize = 16;

type M3 = [[f64; 3]; 3];

/// `ChQuaternion` product in the order of its operands, as `ChQuaternion::Cross` computes it.
fn product(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] - a[3] * b[2] + a[2] * b[3],
        a[0] * b[2] + a[2] * b[0] + a[3] * b[1] - a[1] * b[3],
        a[0] * b[3] + a[3] * b[0] - a[2] * b[1] + a[1] * b[2],
    ]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// `ChStarMatrix33(v)`: the matrix of `v ×`.
fn star(v: [f64; 3]) -> M3 {
    [[0., -v[2], v[1]], [v[2], 0., -v[0]], [-v[1], v[0], 0.]]
}

fn mat_vec(m: &M3, v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

fn mat_mat(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j])
    })
}

fn rotation_matrix(q: [f64; 4]) -> M3 {
    crate::rotation::raw_quat_matrix(Quat::new(q[0], q[1], q[2], q[3]))
}

/// `ChLoadable` of a `ChBody`: position and quaternion (7 coordinates), velocity in world axes and angular velocity in
/// body axes (6), 6 field coordinates (force and torque), one block of 6 at the body offset in the system state, active
/// unless the body is fixed, density 0. The accelerations (world linear, body angular) serve the Jacobians of
/// `ChLoadBodyInertia`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyLoadable {
    x: [f64; 7],
    w: [f64; 6],
    acceleration: [f64; 3],
    angular_acceleration: [f64; 3],
    offset: usize,
    active: bool,
}

impl BodyLoadable {
    /// A body at the state `x` (m and quaternion), `w` (m/s world, rad/s body), with the acceleration (m/s², world)
    /// and the angular acceleration (rad/s², body), at velocity offset `offset`. None for a non-finite value or a zero
    /// quaternion.
    pub fn new(
        x: [f64; 7],
        w: [f64; 6],
        acceleration: [f64; 3],
        angular_acceleration: [f64; 3],
        offset: usize,
        active: bool,
    ) -> Option<Self> {
        let finite = x
            .iter()
            .chain(&w)
            .chain(&acceleration)
            .chain(&angular_acceleration)
            .all(|v| v.is_finite());
        let norm = x[3..].iter().map(|v| v * v).sum::<f64>();
        (finite && norm.is_normal() && offset <= u32::MAX as usize).then_some(Self {
            x,
            w,
            acceleration,
            angular_acceleration,
            offset,
            active,
        })
    }

    /// The loadable of a body of a system at velocity offset `offset`: its center of mass frame, speeds and
    /// accelerations, active unless fixed.
    pub fn from_body(body: &crate::physics::Body, offset: usize) -> Option<Self> {
        let (p, q) = (body.position, body.orientation);
        let local = |v: Vec3| q.conjugate().rotate(v);
        let (w, a) = (
            local(body.angular_velocity),
            local(body.angular_acceleration),
        );
        let v = body.velocity;
        let acc = body.acceleration;
        Self::new(
            [p.x, p.y, p.z, q.w, q.x, q.y, q.z],
            [v.x, v.y, v.z, w.x, w.y, w.z],
            [acc.x, acc.y, acc.z],
            [a.x, a.y, a.z],
            offset,
            !body.fixed,
        )
    }

    /// `ChLoadable::GetLoadableNumCoordsPosLevel`: 7.
    pub fn loadable_num_coords_pos_level(&self) -> usize {
        7
    }

    /// `ChLoadable::GetLoadableNumCoordsVelLevel`: 6.
    pub fn loadable_num_coords_vel_level(&self) -> usize {
        6
    }

    /// `ChLoadable::LoadableGetStateBlockPosLevel`.
    pub fn loadable_state_block_x(&self) -> [f64; 7] {
        self.x
    }

    /// `ChLoadable::LoadableGetStateBlockVelLevel`.
    pub fn loadable_state_block_w(&self) -> [f64; 6] {
        self.w
    }

    /// `ChLoadable::LoadableStateIncrement` (`ChBody::IntStateIncrement`): the position plus `dw[0..3]`, the
    /// quaternion times the rotation of the body-axes vector `dw[3..6]`.
    pub fn loadable_state_increment(&self, x: &[f64], dw: &[f64]) -> [f64; 7] {
        let q = product([x[3], x[4], x[5], x[6]], {
            let r = from_rot_vec(Vec3::new(dw[3], dw[4], dw[5]));
            [r.w, r.x, r.y, r.z]
        });
        [
            x[0] + dw[0],
            x[1] + dw[1],
            x[2] + dw[2],
            q[0],
            q[1],
            q[2],
            q[3],
        ]
    }

    /// `ChLoadable::GetNumFieldCoords`: 6.
    pub fn num_field_coords(&self) -> usize {
        6
    }

    /// `ChLoadable::GetNumSubBlocks`: 1.
    pub fn num_sub_blocks(&self) -> usize {
        1
    }

    /// `ChLoadable::GetSubBlockOffset`: the velocity offset of the body.
    pub fn sub_block_offset(&self, _block: usize) -> usize {
        self.offset
    }

    /// `ChLoadable::GetSubBlockSize`: 6.
    pub fn sub_block_size(&self, _block: usize) -> usize {
        6
    }

    /// `ChLoadable::IsSubBlockActive`: the body is not fixed.
    pub fn is_sub_block_active(&self, _block: usize) -> bool {
        self.active
    }

    /// `ChLoadableUVW::GetDensity` of `ChBody`: 0.
    pub fn density(&self) -> f64 {
        0.
    }
}

/// `ChLoadJacobians`: `K = -dQ/dx`, `R = -dQ/dw` and `M = -dQ/da`, square of the velocity size, row-major.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadJacobians {
    pub size: usize,
    pub k: Vec<f64>,
    pub r: Vec<f64>,
    pub m: Vec<f64>,
}

impl LoadJacobians {
    /// Zero matrices of `size` × `size` (`ChLoadBase::CreateJacobianMatrices`).
    pub fn zeros(size: usize) -> Self {
        Self {
            size,
            k: vec![0.; size * size],
            r: vec![0.; size * size],
            m: vec![0.; size * size],
        }
    }

    /// The KRM block of `ChLoadBase::LoadKRMMatrices`: `Kfactor K + Rfactor R + Mfactor M`, summed in that order.
    pub fn krm(&self, k_factor: f64, r_factor: f64, m_factor: f64) -> Vec<f64> {
        (0..self.k.len())
            .map(|i| 0. + self.k[i] * k_factor + self.r[i] * r_factor + self.m[i] * m_factor)
            .collect()
    }
}

/// The `ComputeQ` of a `ChLoadCustom` or `ChLoadCustomMultiple`, with optional analytic Jacobians.
pub trait LoadModel<L = BodyLoadable>: fmt::Debug + Send {
    /// A boxed copy.
    fn clone_model(&self) -> Box<dyn LoadModel<L>>;
    /// `ChLoadBase::IsStiff`: an update computes the Jacobians.
    fn is_stiff(&self) -> bool {
        false
    }
    /// `ChLoadBase::SupportsCheckpoint`: false unless the model says otherwise.
    fn supports_checkpoint(&self) -> bool {
        false
    }
    /// The parameters of a [BodyInertiaLoad], which a checkpoint of the system stores; None for a model that is code.
    fn inertia_load(&self) -> Option<BodyInertiaLoad> {
        None
    }
    /// `ComputeQ`: write `Q` (velocity size) at the states `x` and `w` of the loadables; None refuses the state.
    fn compute_q(&self, loadables: &[L], x: &[f64], w: &[f64], q: &mut [f64]) -> Option<()>;
    /// An analytic `ComputeJacobian` written into `jacobians`; Some(false) asks for finite differences.
    fn compute_jacobian(
        &self,
        _loadables: &[L],
        _x: &[f64],
        _w: &[f64],
        _jacobians: &mut LoadJacobians,
    ) -> Option<bool> {
        Some(false)
    }
    /// An own `LoadIntLoadResidual_Mv` (R += c M w at the offsets of the loadables); Some(false) uses `M`.
    fn load_residual_mv(
        &self,
        _loadables: &[L],
        _r: &mut [f64],
        _w: &[f64],
        _c: f64,
    ) -> Option<bool> {
        Some(false)
    }
}

impl<L> Clone for Box<dyn LoadModel<L>> {
    fn clone(&self) -> Self {
        self.clone_model()
    }
}

/// `ChLoadBodyInertia`: a mass `mass` (kg) at `offset` (m, body axes) and an inertia tensor `inertia` (kg m², body
/// axes) added to a body. `Q` holds the centrifugal force and the gyroscopic torque, `M` the mass matrix of the
/// offset mass, `R` and `K` the inertial damping and stiffness. The three switches are the static flags of the C++
/// class (all true there).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyInertiaLoad {
    pub offset: Vec3,
    pub mass: f64,
    pub inertia: [[f64; 3]; 3],
    /// `ChLoadBodyInertia::use_inertial_damping_matrix_R`.
    pub damping_matrix: bool,
    /// `ChLoadBodyInertia::use_inertial_stiffness_matrix_K`.
    pub stiffness_matrix: bool,
    /// `ChLoadBodyInertia::use_gyroscopic_torque`.
    pub gyroscopic_torque: bool,
    /// Off (the default): the force rows of `Q`, `M`, `R` and `K` are in world axes and the torque rows read the linear
    /// acceleration in body axes, as the coordinates of a `ChBody` need. On: the terms of the compiled class, which
    /// computes them in body axes and loads them without a rotation (ChLoadsBody.cpp:221-227, :257-259, :265, :274-276,
    /// :293-296). The two agree on a body without a rotation.
    pub compiled_quirks: bool,
}

impl BodyInertiaLoad {
    /// `ChLoadBodyInertia(body, offset, m, IXX, IXY)` with the C++ flags. None for non-finite values.
    pub fn new(offset: Vec3, mass: f64, inertia_xx: Vec3, inertia_xy: Vec3) -> Option<Self> {
        let mut load = Self {
            offset,
            mass,
            inertia: [[0.; 3]; 3],
            damping_matrix: true,
            stiffness_matrix: true,
            gyroscopic_torque: true,
            compiled_quirks: false,
        };
        load.set_inertia_xx(inertia_xx)?;
        load.set_inertia_xy(inertia_xy)?;
        (offset.is_finite() && mass.is_finite()).then_some(load)
    }

    /// `ChLoadBodyInertia::SetInertia`. None for a non-finite tensor, unchanged.
    pub fn set_inertia(&mut self, tensor: [[f64; 3]; 3]) -> Option<()> {
        tensor
            .as_flattened()
            .iter()
            .all(|v| v.is_finite())
            .then(|| self.inertia = tensor)
    }

    /// `ChLoadBodyInertia::GetInertia`.
    pub fn inertia(&self) -> [[f64; 3]; 3] {
        self.inertia
    }

    /// `ChLoadBodyInertia::SetInertiaXX`.
    pub fn set_inertia_xx(&mut self, moments: Vec3) -> Option<()> {
        moments.is_finite().then(|| {
            self.inertia[0][0] = moments.x;
            self.inertia[1][1] = moments.y;
            self.inertia[2][2] = moments.z;
        })
    }

    /// `ChLoadBodyInertia::GetInertiaXX`.
    pub fn inertia_xx(&self) -> Vec3 {
        Vec3::new(self.inertia[0][0], self.inertia[1][1], self.inertia[2][2])
    }

    /// `ChLoadBodyInertia::SetInertiaXY`: xy, xz, yz, mirrored.
    pub fn set_inertia_xy(&mut self, products: Vec3) -> Option<()> {
        products.is_finite().then(|| {
            let i = &mut self.inertia;
            (i[0][1], i[0][2], i[1][2]) = (products.x, products.y, products.z);
            (i[1][0], i[2][0], i[2][1]) = (products.x, products.y, products.z);
        })
    }

    /// `ChLoadBodyInertia::GetInertiaXY`.
    pub fn inertia_xy(&self) -> Vec3 {
        Vec3::new(self.inertia[0][1], self.inertia[0][2], self.inertia[1][2])
    }

    fn c(&self) -> [f64; 3] {
        [self.offset.x, self.offset.y, self.offset.z]
    }

    /// The matrix from the axes of the offset to those of the force rows, at the state `x`: the rotation of the body,
    /// or the identity with `compiled_quirks`.
    fn force_axes(&self, x: &[f64]) -> M3 {
        if self.compiled_quirks {
            [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
        } else {
            rotation_matrix([x[3], x[4], x[5], x[6]])
        }
    }
}

impl LoadModel for BodyInertiaLoad {
    fn clone_model(&self) -> Box<dyn LoadModel> {
        Box::new(*self)
    }

    /// `ChLoadBodyInertia::IsStiff`: true, for its M, R and K.
    fn is_stiff(&self) -> bool {
        true
    }

    /// `ChLoadBodyInertia::SupportsCheckpoint`: true.
    fn supports_checkpoint(&self) -> bool {
        true
    }

    fn inertia_load(&self) -> Option<BodyInertiaLoad> {
        Some(*self)
    }

    /// `ChLoadBodyInertia::ComputeQ`: nothing for an inactive body.
    fn compute_q(
        &self,
        loadables: &[BodyLoadable],
        x: &[f64],
        w: &[f64],
        q: &mut [f64],
    ) -> Option<()> {
        if !loadables.first()?.active {
            return Some(());
        }
        let v_w = [w[3], w[4], w[5]];
        let c = self.c();
        let centrifugal = cross(v_w, cross(v_w, c)).map(|v| self.mass * v);
        let quadratic_x = mat_vec(&self.force_axes(x), centrifugal);
        let quadratic_w = if self.gyroscopic_torque {
            cross(v_w, mat_vec(&self.inertia, v_w))
        } else {
            [0.; 3]
        };
        for i in 0..3 {
            q[i] = -quadratic_x[i];
            q[3 + i] = -quadratic_w[i];
        }
        Some(())
    }

    /// `ChLoadBodyInertia::ComputeJacobian`, analytic.
    fn compute_jacobian(
        &self,
        loadables: &[BodyLoadable],
        x: &[f64],
        w: &[f64],
        j: &mut LoadJacobians,
    ) -> Option<bool> {
        let body = loadables.first()?;
        let v_w = [w[3], w[4], w[5]];
        let transpose =
            |a: &M3| -> M3 { std::array::from_fn(|i| std::array::from_fn(|k| a[k][i])) };
        let rot = rotation_matrix([body.x[3], body.x[4], body.x[5], body.x[6]]);
        let a_x = mat_vec(&transpose(&rot), body.acceleration);
        let axes = self.force_axes(x);
        let a_w = body.angular_acceleration;
        let (wt, c) = (star(v_w), self.c());
        let ct = star(c);
        let m = self.mass;
        let set = |mat: &mut Vec<f64>, row: usize, col: usize, block: &M3| {
            for i in 0..3 {
                for k in 0..3 {
                    mat[(row + i) * 6 + col + k] = block[i][k];
                }
            }
        };
        let scale = |s: f64, a: &M3| -> M3 {
            std::array::from_fn(|i| std::array::from_fn(|k| s * a[i][k]))
        };
        *j = LoadJacobians::zeros(6);
        for i in 0..3 {
            j.m[i * 6 + i] = m;
        }
        let offset = scale(m, &star(c.map(|v| -v)));
        set(&mut j.m, 0, 3, &mat_mat(&axes, &offset));
        let offset = scale(m, &star(c));
        set(&mut j.m, 3, 0, &mat_mat(&offset, &transpose(&axes)));
        set(&mut j.m, 3, 3, &self.inertia);
        if self.damping_matrix {
            let wc = mat_mat(&wt, &ct);
            let s = star(mat_vec(&wt, c));
            let sum: M3 = std::array::from_fn(|i| std::array::from_fn(|k| wc[i][k] + s[i][k]));
            set(&mut j.r, 0, 3, &mat_mat(&axes, &scale(-m, &sum)));
            let wi = mat_mat(&wt, &self.inertia);
            let s = star(mat_vec(&self.inertia, v_w));
            set(
                &mut j.r,
                3,
                3,
                &std::array::from_fn(|i| std::array::from_fn(|k| wi[i][k] - s[i][k])),
            );
        }
        if self.stiffness_matrix {
            let at = star(a_w);
            let s1 = star(mat_vec(&at, c));
            let s2 = star(mat_vec(&wt, mat_vec(&wt, c)));
            let force: M3 =
                std::array::from_fn(|i| std::array::from_fn(|k| -m * s1[i][k] - m * s2[i][k]));
            set(&mut j.k, 0, 3, &mat_mat(&axes, &force));
            set(&mut j.k, 3, 3, &mat_mat(&scale(m, &ct), &star(a_x)));
        }
        Some(true)
    }

    /// `ChLoadBodyInertia::LoadIntLoadResidual_Mv`.
    fn load_residual_mv(
        &self,
        loadables: &[BodyLoadable],
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Option<bool> {
        let body = loadables.first()?;
        if !body.active {
            return Some(true);
        }
        let o = body.offset;
        let (a_x, a_w) = ([w[o], w[o + 1], w[o + 2]], [w[o + 3], w[o + 4], w[o + 5]]);
        let cm = self.c();
        let axes = self.force_axes(&body.x);
        let aw_c = mat_vec(&axes, cross(a_w, cm));
        // The transpose of `axes` takes a_x to body axes.
        let local: [f64; 3] = std::array::from_fn(|i| {
            axes[0][i] * a_x[0] + axes[1][i] * a_x[1] + axes[2][i] * a_x[2]
        });
        let c_ax = cross(cm, local);
        let ia = mat_vec(&self.inertia, a_w);
        for i in 0..3 {
            r[o + i] += c * (self.mass * (a_x[i] + aw_c[i]));
            r[o + 3 + i] += c * (self.mass * c_ax[i] + ia[i]);
        }
        Some(true)
    }
}

/// The `ChLoadCustom` of the load-hooks fixture: on one body, `Q = -k d - k3 |d|² d - c v` on the center with
/// `d = x - rest`, and `-kr q_v - cr w` on the rotation (`q_v` the vector part of the quaternion, `w` in body axes).
/// Stiff.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CenterSpringLoad {
    pub rest: Vec3,
    pub stiffness: f64,
    pub cubic: f64,
    pub damping: f64,
    pub rotational_stiffness: f64,
    pub rotational_damping: f64,
}

impl LoadModel for CenterSpringLoad {
    fn clone_model(&self) -> Box<dyn LoadModel> {
        Box::new(*self)
    }

    fn is_stiff(&self) -> bool {
        true
    }

    fn compute_q(&self, _: &[BodyLoadable], x: &[f64], w: &[f64], q: &mut [f64]) -> Option<()> {
        let d = [x[0] - self.rest.x, x[1] - self.rest.y, x[2] - self.rest.z];
        let length2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        for i in 0..3 {
            q[i] = -self.stiffness * d[i] - self.cubic * length2 * d[i] - self.damping * w[i];
            q[3 + i] = -self.rotational_stiffness * x[4 + i] - self.rotational_damping * w[3 + i];
        }
        Some(())
    }
}

/// The `ChLoadCustomMultiple` of the load-hooks fixture: a spring-damper between the centers of two bodies,
/// `f = -k (xA - xB - rest) - c (vA - vB)` on A and `-f` on B, without torques. Stiff.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PairSpringLoad {
    pub rest: Vec3,
    pub stiffness: f64,
    pub damping: f64,
}

impl LoadModel for PairSpringLoad {
    fn clone_model(&self) -> Box<dyn LoadModel> {
        Box::new(*self)
    }

    fn is_stiff(&self) -> bool {
        true
    }

    fn compute_q(
        &self,
        loadables: &[BodyLoadable],
        x: &[f64],
        w: &[f64],
        q: &mut [f64],
    ) -> Option<()> {
        if loadables.len() != 2 {
            return None;
        }
        let rest = [self.rest.x, self.rest.y, self.rest.z];
        q.fill(0.);
        for i in 0..3 {
            let d = x[i] - x[7 + i] - rest[i];
            let v = w[i] - w[6 + i];
            let f = -self.stiffness * d - self.damping * v;
            q[i] = f;
            q[6 + i] = -f;
        }
        Some(())
    }
}

/// `ChLoadCustom` (one loadable) and `ChLoadCustomMultiple` (several): the load `Q` of a [LoadModel] on its
/// loadables, with its Jacobians. The loadables are bodies unless another [Loadable] is named; `ChLoad` is the same
/// type with a [super::Loader] as its model ([super::Load]).
#[derive(Debug, Clone)]
pub struct LoadCustom<L = BodyLoadable> {
    loadables: Vec<L>,
    model: Box<dyn LoadModel<L>>,
    q: Vec<f64>,
    jacobians: Option<LoadJacobians>,
    compiled_quirks: bool,
}

impl<L: Loadable> LoadCustom<L> {
    /// A load of `model` on 1 to [MAX_LOADABLES] loadables of at most [MAX_LOAD_COORDS] velocity coordinates, with `Q`
    /// zero and no Jacobians.
    pub fn new(loadables: Vec<L>, model: Box<dyn LoadModel<L>>) -> Option<Self> {
        if loadables.is_empty() || loadables.len() > MAX_LOADABLES {
            return None;
        }
        let n: usize = loadables
            .iter()
            .map(|l| l.loadable_num_coords_vel_level())
            .sum();
        if n > MAX_LOAD_COORDS {
            return None;
        }
        Some(Self {
            loadables,
            model,
            q: vec![0.; n],
            jacobians: None,
            compiled_quirks: false,
        })
    }

    /// Off (the default): a finite-difference [Self::compute_jacobian] leaves `Q` at `Q(x, w)`, the load at the
    /// state, as `ChLoadBase::Update` intends. On: `Q` keeps the value of the last perturbation, `Q(x, w + δ e_n)`,
    /// as the compiled `ChLoadCustom::ComputeJacobian` (ChLoad.cpp:238-277) and `ChLoadCustomMultiple::ComputeJacobian`
    /// leave `load_Q`.
    ///
    /// Off, each active block takes its own rows of `Q` and `M`. On, the rows of the inactive blocks are not skipped, so
    /// an active block behind an inactive one takes the rows of that one, as in the compiled residual and mass hooks of
    /// `ChLoad` (ChLoad.cpp:142-201) and `ChLoadCustom` (:280-339) and in the mass hooks of `ChLoadCustomMultiple`
    /// (:477-535; its `LoadIntLoadResidual_F` skips them).
    ///
    /// Off, a fixed FEA node takes no rows. On, it takes those at its offset ([Loadable::is_sub_block_fixed]).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Whether [Self::set_compiled_quirks] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// The loadables (`ChLoadCustom::loadable`, `ChLoadCustomMultiple::loadables`).
    pub fn loadables(&self) -> &[L] {
        &self.loadables
    }

    /// Replace the loadables by as many of the same sizes (new states or offsets). None with no change otherwise.
    pub fn set_loadables(&mut self, loadables: Vec<L>) -> Option<()> {
        let sizes = |l: &L| {
            (
                l.loadable_num_coords_pos_level(),
                l.loadable_num_coords_vel_level(),
            )
        };
        (loadables.len() == self.loadables.len()
            && loadables
                .iter()
                .zip(&self.loadables)
                .all(|(a, b)| sizes(a) == sizes(b)))
        .then(|| self.loadables = loadables)
    }

    /// The model: the `ComputeQ` of the class, or the loader of a `ChLoad`.
    pub fn model(&self) -> &dyn LoadModel<L> {
        self.model.as_ref()
    }

    /// Another model on the same loadables, with `Q` zero until the next evaluation.
    pub(super) fn set_model(&mut self, model: Box<dyn LoadModel<L>>) {
        self.model = model;
        self.q.fill(0.);
    }

    /// `ChLoadBase::SupportsCheckpoint`: whether the class of the model has one.
    pub fn supports_checkpoint(&self) -> bool {
        self.model.supports_checkpoint()
    }

    /// `ChLoadBase::LoadGetNumCoordsPosLevel`.
    pub fn num_coords_pos_level(&self) -> usize {
        self.loadables
            .iter()
            .map(L::loadable_num_coords_pos_level)
            .sum()
    }

    /// `ChLoadBase::LoadGetNumCoordsVelLevel`.
    pub fn num_coords_vel_level(&self) -> usize {
        self.loadables
            .iter()
            .map(L::loadable_num_coords_vel_level)
            .sum()
    }

    /// `ChLoadBase::LoadGetStateBlock_x`.
    pub fn state_block_x(&self) -> Vec<f64> {
        self.loadables
            .iter()
            .flat_map(|l| l.loadable_state_block_x())
            .collect()
    }

    /// `ChLoadBase::LoadGetStateBlock_w`.
    pub fn state_block_w(&self) -> Vec<f64> {
        self.loadables
            .iter()
            .flat_map(|l| l.loadable_state_block_w())
            .collect()
    }

    /// `ChLoadBase::LoadStateIncrement`: each loadable increments its block. None for wrong sizes.
    pub fn state_increment(&self, x: &[f64], dw: &[f64]) -> Option<Vec<f64>> {
        if x.len() != self.num_coords_pos_level() || dw.len() != self.num_coords_vel_level() {
            return None;
        }
        let (mut x, mut dw) = (x, dw);
        let mut out = Vec::with_capacity(x.len());
        for l in &self.loadables {
            let (block, rest) = x.split_at(l.loadable_num_coords_pos_level());
            let (step, others) = dw.split_at(l.loadable_num_coords_vel_level());
            out.extend(l.loadable_state_increment(block, step)?);
            (x, dw) = (rest, others);
        }
        Some(out)
    }

    /// `ChLoadBase::LoadGetNumFieldCoords`: those of the first loadable.
    pub fn num_field_coords(&self) -> usize {
        self.loadables[0].num_field_coords()
    }

    /// `ChLoadBase::IsStiff`.
    pub fn is_stiff(&self) -> bool {
        self.model.is_stiff()
    }

    /// `ChLoadCustom::GetQ`: the load of the last [Self::compute_q].
    pub fn q(&self) -> &[f64] {
        &self.q
    }

    /// `ChLoadBase::GetJacobians`, once created.
    pub fn jacobians(&self) -> Option<&LoadJacobians> {
        self.jacobians.as_ref()
    }

    /// `ChLoadBase::CreateJacobianMatrices`: zero K, R and M.
    pub fn create_jacobian_matrices(&mut self) {
        self.jacobians = Some(LoadJacobians::zeros(self.num_coords_vel_level()));
    }

    fn sizes(&self, x: &[f64], w: &[f64]) -> Option<()> {
        let finite = x.iter().chain(w).all(|v| v.is_finite());
        (finite && x.len() == self.num_coords_pos_level() && w.len() == self.num_coords_vel_level())
            .then_some(())
    }

    /// `ChLoadBase::ComputeQ` at the states `x` and `w`. A refused or non-finite load leaves `Q` unchanged.
    pub fn compute_q(&mut self, x: &[f64], w: &[f64]) -> Option<()> {
        self.sizes(x, w)?;
        let mut q = self.q.clone();
        self.model.compute_q(&self.loadables, x, w, &mut q)?;
        q.iter().all(|v| v.is_finite()).then(|| self.q = q)
    }

    /// `ChLoadBase::ComputeJacobian` at `x` and `w`: the analytic Jacobians of the model, else the backward
    /// differences of `ChLoadCustom::ComputeJacobian` (step [LOAD_FD_DELTA]; `w` is perturbed in place and restored
    /// by subtraction, as there). Creates the matrices when missing. `Q` ends at `Q(x, w)`, or with
    /// [Self::set_compiled_quirks] at the last perturbed value. A refused evaluation leaves the load unchanged.
    pub fn compute_jacobian(&mut self, x: &[f64], w: &[f64]) -> Option<()> {
        self.sizes(x, w)?;
        let n = self.num_coords_vel_level();
        let mut jacobians = LoadJacobians::zeros(n);
        if let Some(j) = &self.jacobians {
            jacobians.clone_from(j);
        }
        let mut q0 = self.q.clone();
        if !self
            .model
            .compute_jacobian(&self.loadables, x, w, &mut jacobians)?
        {
            self.model.compute_q(&self.loadables, x, w, &mut q0)?;
            let scale = -1.0 / LOAD_FD_DELTA;
            let mut dx = vec![0.; n];
            let mut q1 = q0.clone();
            for i in 0..n {
                dx[i] += LOAD_FD_DELTA;
                let moved = self.state_increment(x, &dx)?;
                self.model.compute_q(&self.loadables, &moved, w, &mut q1)?;
                dx[i] -= LOAD_FD_DELTA;
                for row in 0..n {
                    jacobians.k[row * n + i] = (q1[row] - q0[row]) * scale;
                }
            }
            let mut w = w.to_vec();
            for i in 0..n {
                w[i] += LOAD_FD_DELTA;
                self.model.compute_q(&self.loadables, x, &w, &mut q1)?;
                w[i] -= LOAD_FD_DELTA;
                for row in 0..n {
                    jacobians.r[row * n + i] = (q1[row] - q0[row]) * scale;
                }
            }
            if self.compiled_quirks {
                q0 = q1;
            }
        } else {
            self.model.compute_q(&self.loadables, x, w, &mut q0)?;
        }
        let finite = jacobians
            .k
            .iter()
            .chain(&jacobians.r)
            .chain(&jacobians.m)
            .chain(&q0)
            .all(|v| v.is_finite());
        finite.then(|| {
            self.jacobians = Some(jacobians);
            self.q = q0;
        })
    }

    /// `ChLoadBase::Update`: `Q` at the current state of the loadables, and the Jacobians of a stiff load.
    pub fn update(&mut self) -> Option<()> {
        let (x, w) = (self.state_block_x(), self.state_block_w());
        let saved = (self.q.clone(), self.jacobians.clone());
        let result = self.compute_q(&x, &w).and_then(|()| {
            if self.is_stiff() {
                self.compute_jacobian(&x, &w)
            } else {
                Some(())
            }
        });
        if result.is_none() {
            (self.q, self.jacobians) = saved;
        }
        result
    }

    /// The rows of `Q` or `M` and their system offsets, active blocks only; a fixed node has none unless
    /// [Self::set_compiled_quirks] is on ([Loadable::is_sub_block_fixed]). `compact` numbers the rows of the active
    /// blocks alone (see [Self::set_compiled_quirks]).
    fn rows(&self, compact: bool) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        let mut row = 0;
        for l in &self.loadables {
            for block in 0..l.num_sub_blocks() {
                let fixed = !self.compiled_quirks && l.is_sub_block_fixed(block);
                if l.is_sub_block_active(block) && !fixed {
                    for k in 0..l.sub_block_size(block) {
                        out.push((row, l.sub_block_offset(block) + k));
                        row += 1;
                    }
                } else if !compact {
                    row += l.sub_block_size(block);
                }
            }
        }
        out
    }

    fn fits(&self, size: usize) -> Option<()> {
        self.rows(false)
            .iter()
            .all(|&(_, at)| at < size)
            .then_some(())
    }

    /// `ChLoadBase::LoadIntLoadResidual_F`: `R += c Q` at the offsets of the active blocks. None for a residual too
    /// short, unchanged.
    pub fn load_residual_f(&self, r: &mut [f64], c: f64) -> Option<()> {
        self.fits(r.len())?;
        for (row, at) in self.rows(self.compiled_quirks && self.loadables.len() == 1) {
            r[at] += self.q[row] * c;
        }
        Some(())
    }

    /// `ChLoadBase::LoadIntLoadResidual_Mv`: `R += c M w` with `w` taken at the offsets of the active blocks; nothing
    /// without Jacobians.
    pub fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) -> Option<()> {
        self.fits(r.len().min(w.len()))?;
        let Some(j) = &self.jacobians else {
            return Some(());
        };
        if self.model.load_residual_mv(&self.loadables, r, w, c)? {
            return Some(());
        }
        let n = j.size;
        let rows = self.rows(self.compiled_quirks);
        let mut grouped = vec![0.; n];
        for &(row, at) in &rows {
            grouped[row] = w[at];
        }
        for &(row, at) in &rows {
            let product: f64 = (0..n).map(|k| j.m[row * n + k] * grouped[k]).sum();
            r[at] += c * product;
        }
        Some(())
    }

    /// `ChLoadBase::LoadIntLoadLumpedMass_Md`: `Md += c diag(M)` at the offsets of the active blocks; returns the
    /// lumping error (sum of the off-diagonal entries of `M`), zero without Jacobians.
    pub fn load_lumped_mass(&self, md: &mut [f64], c: f64) -> Option<f64> {
        self.fits(md.len())?;
        let Some(j) = &self.jacobians else {
            return Some(0.);
        };
        let n = j.size;
        for (row, at) in self.rows(self.compiled_quirks) {
            md[at] += c * j.m[row * n + row];
        }
        let total: f64 = j.m.iter().sum();
        let diagonal: f64 = (0..n).map(|i| j.m[i * n + i]).sum();
        Some(total - diagonal)
    }

    /// `ChLoadBase::LoadKRMMatrices`: the KRM block, None without Jacobians.
    pub fn load_krm(&self, k_factor: f64, r_factor: f64, m_factor: f64) -> Option<Vec<f64>> {
        Some(self.jacobians.as_ref()?.krm(k_factor, r_factor, m_factor))
    }
}

/// `ChLoadContainer`: a list of loads whose hooks it sums.
#[derive(Debug, Clone, Default)]
pub struct LoadContainer {
    loads: Vec<LoadCustom>,
    compiled_quirks: bool,
}

impl LoadContainer {
    /// Largest number of loads.
    pub const MAX_LOADS: usize = 4096;
    /// Largest sum over the loads of the squared velocity size: each of the K, R and M matrices of the container
    /// then holds at most 2²⁰ entries (8 MiB).
    pub const MAX_JACOBIAN_ENTRIES: usize = 1 << 20;

    /// `ChLoadContainer::Add`. Returns the load index, or None (with the container unchanged) when it holds
    /// [Self::MAX_LOADS] loads or the Jacobians of the loads would exceed [Self::MAX_JACOBIAN_ENTRIES].
    pub fn add(&mut self, load: LoadCustom) -> Option<usize> {
        let square = |l: &LoadCustom| l.num_coords_vel_level().pow(2);
        let entries: usize = self.loads.iter().map(square).sum::<usize>() + square(&load);
        (self.loads.len() < Self::MAX_LOADS && entries <= Self::MAX_JACOBIAN_ENTRIES).then(|| {
            self.loads.push(load);
            self.loads.len() - 1
        })
    }

    /// Off (the default): [Self::load_lumped_mass] returns the sum of the lumping errors of the loads, as the `err`
    /// argument of `ChPhysicsItem::IntLoadLumpedMass_Md` documents. On: the error of the last load with Jacobians,
    /// as the compiled `ChLoadCustom::LoadIntLoadLumpedMass_Md` (ChLoad.cpp:338) assigns `err` in place of adding to
    /// it, so `ChLoadContainer::IntLoadLumpedMass_Md` keeps the last one.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Whether [Self::set_compiled_quirks] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// `ChLoadContainer::GetLoadList`.
    pub fn loads(&self) -> &[LoadCustom] {
        &self.loads
    }

    /// Mutable access to one load.
    pub fn load_mut(&mut self, index: usize) -> Option<&mut LoadCustom> {
        self.loads.get_mut(index)
    }

    /// `ChLoadContainer::GetNumLoads`.
    pub fn num_loads(&self) -> usize {
        self.loads.len()
    }

    /// `ChLoadContainer::Update`: every load. None leaves the loads unchanged.
    pub fn update(&mut self) -> Option<()> {
        let mut next = self.loads.clone();
        next.iter_mut().try_for_each(LoadCustom::update)?;
        self.loads = next;
        Some(())
    }

    /// `ChLoadContainer::IntLoadResidual_F`. None for a residual too short, unchanged.
    pub fn load_residual_f(&self, r: &mut [f64], c: f64) -> Option<()> {
        self.loads.iter().try_for_each(|l| l.fits(r.len()))?;
        self.loads.iter().try_for_each(|l| l.load_residual_f(r, c))
    }

    /// `ChLoadContainer::IntLoadResidual_Mv`.
    pub fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) -> Option<()> {
        self.loads
            .iter()
            .try_for_each(|l| l.fits(r.len().min(w.len())))?;
        self.loads
            .iter()
            .try_for_each(|l| l.load_residual_mv(r, w, c))
    }

    /// `ChLoadContainer::IntLoadLumpedMass_Md`: the lumped masses and the sum of the lumping errors of the loads (see
    /// [Self::set_compiled_quirks]).
    pub fn load_lumped_mass(&self, md: &mut [f64], c: f64) -> Option<f64> {
        self.loads.iter().try_for_each(|l| l.fits(md.len()))?;
        let mut total = 0.;
        let mut last = 0.;
        for l in &self.loads {
            let err = l.load_lumped_mass(md, c)?;
            total += err;
            if l.jacobians().is_some() {
                last = err;
            }
        }
        Some(if self.compiled_quirks { last } else { total })
    }
}
