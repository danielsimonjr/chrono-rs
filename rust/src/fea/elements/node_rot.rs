// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChNodeFEAxyzrot`: an FEA node with a position (m) and a rotation, as a
//! `ChBodyFrame` with its quaternion and its first and second time
//! derivatives, and a 6-DOF solver proxy (`ChVariablesBodyOwnMass`) whose
//! speeds are the velocity in world axes and the angular velocity in node
//! axes. The mass (kg) and the inertia (kg m²) start at zero, as in C++;
//! [`crate::variables::Variables`] refuses a zero body mass, so the node keeps
//! its own [`BodyProxy`].
//!
//! The hooks read and write the vectors at the offsets of the C++ calls and
//! return `None`, with the vectors and the node unchanged, when a vector is
//! too short or an input is not finite. Quaternion products follow the
//! operation order of `ChQuaternion::Cross`.

use crate::math::{Frame, Quat, Vec3};
use crate::mbd_matrix::gl_times_q;
use crate::rotation::raw_quat_matrix;
use crate::rotation_spline::{from_rot_vec, rot_vec};
use crate::squad::product;
use crate::variables::archive_number;
use crate::vehicle_json::Object;

/// The largest number of wrench accumulators of one node.
pub const MAX_ACCUMULATORS: usize = 64;
const MAX_ARCHIVE: usize = 1 << 16;
const VECTOR: &str = "_version_N6chrono9ChVector3IdEE";
const QUATERNION: &str = "_version_N6chrono12ChQuaternionIdEE";
const COORDSYS: &str = "_version_N6chrono10ChCoordsysIdEE";
const VERSIONS: [&str; 5] = [
    "_version_N6chrono3fea15ChNodeFEAxyzrotE",
    "_version_N6chrono10ChNodeBaseE",
    "_version_N6chrono11ChBodyFrameE",
    "_version_N6chrono13ChFrameMovingIdEE",
    "_version_N6chrono7ChFrameIdEE",
];

/// The `ChVariablesBodyOwnMass` of the node: speeds and forces (velocity, then angular velocity in node axes), the
/// lock, the mass (kg) and the inertia (kg m², node axes).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyProxy {
    pub state: [f64; 6],
    pub force: [f64; 6],
    pub disabled: bool,
    pub mass: f64,
    pub inertia: [[f64; 3]; 3],
}

/// One `ChNodeFEAxyzrot`. See the module documentation.
#[derive(Clone, Debug, PartialEq)]
pub struct FeaFrameNode {
    pos: Vec3,
    rot: Quat,
    pos_dt: Vec3,
    rot_dt: Quat,
    pos_dtdt: Vec3,
    rot_dtdt: Quat,
    proxy: BodyProxy,
    x0: Frame,
    force: Vec3,
    torque: Vec3,
    // ChBodyFrame accumulators: a force in world axes and a torque in node axes.
    accumulators: Vec<(Vec3, Vec3)>,
    index: u32,
    offset_x: u32,
    offset_w: u32,
    total_mass: f64,
}

const QNULL: Quat = Quat::new(0., 0., 0., 0.);

fn mat_vec(m: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    let row = |r: &[f64; 3]| r[0] * v.x + r[1] * v.y + r[2] * v.z;
    Vec3::new(row(&m[0]), row(&m[1]), row(&m[2]))
}

// ChQuaternion::RotateBack: the transposed rotation matrix of the quaternion.
fn rotate_back(q: Quat, v: Vec3) -> Vec3 {
    mat_vec(&raw_quat_matrix(q.conjugate()), v)
}

fn scale(q: Quat, s: f64) -> Quat {
    Quat::new(q.w * s, q.x * s, q.y * s, q.z * s)
}

fn add(a: Quat, b: Quat) -> Quat {
    Quat::new(a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z)
}

fn get3(s: &[f64], i: usize) -> Vec3 {
    Vec3::new(s[i], s[i + 1], s[i + 2])
}

fn put3(s: &mut [f64], i: usize, v: Vec3) {
    s[i] = v.x;
    s[i + 1] = v.y;
    s[i + 2] = v.z;
}

fn get4(s: &[f64], i: usize) -> Quat {
    Quat::new(s[i], s[i + 1], s[i + 2], s[i + 3])
}

fn put4(s: &mut [f64], i: usize, q: Quat) {
    s[i] = q.w;
    s[i + 1] = q.x;
    s[i + 2] = q.y;
    s[i + 3] = q.z;
}

fn fits(s: &[f64], off: usize, n: usize) -> Option<()> {
    (off.checked_add(n)? <= s.len()).then_some(())
}

fn finite_slice(s: &[f64]) -> Option<()> {
    s.iter().all(|x| x.is_finite()).then_some(())
}

fn finite3(v: Vec3) -> Option<Vec3> {
    v.is_finite().then_some(v)
}

fn finite4(q: Quat) -> Option<Quat> {
    q.is_finite().then_some(q)
}

impl Default for FeaFrameNode {
    fn default() -> Self {
        Self::new(Frame::IDENTITY).expect("finite identity")
    }
}

impl FeaFrameNode {
    /// `ChNodeFEAxyzrot(initialf)`: the frame is also the reference `X0`; speeds, mass, inertia, force and torque
    /// are zero. Refused for a frame that is not finite.
    pub fn new(frame: Frame) -> Option<Self> {
        finite3(frame.position)?;
        finite4(frame.rotation)?;
        Some(Self {
            pos: frame.position,
            rot: frame.rotation,
            pos_dt: Vec3::ZERO,
            rot_dt: QNULL,
            pos_dtdt: Vec3::ZERO,
            rot_dtdt: QNULL,
            proxy: BodyProxy::default(),
            x0: frame,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            accumulators: Vec::new(),
            index: 0,
            offset_x: 0,
            offset_w: 0,
            total_mass: 0.,
        })
    }

    /// `Frame`: the pose of the node (m and a unit quaternion).
    pub fn frame(&self) -> Frame {
        Frame::new(self.pos, self.rot)
    }
    pub fn pos(&self) -> Vec3 {
        self.pos
    }
    /// `SetPos`.
    pub fn set_pos(&mut self, v: Vec3) -> Option<()> {
        self.pos = finite3(v)?;
        Some(())
    }
    pub fn rot(&self) -> Quat {
        self.rot
    }
    /// `SetRot`; the quaternion is kept as given, as in C++.
    pub fn set_rot(&mut self, q: Quat) -> Option<()> {
        self.rot = finite4(q)?;
        Some(())
    }
    /// `GetPosDt` (m/s).
    pub fn pos_dt(&self) -> Vec3 {
        self.pos_dt
    }
    pub fn set_pos_dt(&mut self, v: Vec3) -> Option<()> {
        self.pos_dt = finite3(v)?;
        Some(())
    }
    /// `GetRotDt`: the quaternion derivative (1/s).
    pub fn rot_dt(&self) -> Quat {
        self.rot_dt
    }
    pub fn set_rot_dt(&mut self, q: Quat) -> Option<()> {
        self.rot_dt = finite4(q)?;
        Some(())
    }
    /// `GetPosDt2` (m/s²).
    pub fn pos_dt2(&self) -> Vec3 {
        self.pos_dtdt
    }
    pub fn set_pos_dt2(&mut self, v: Vec3) -> Option<()> {
        self.pos_dtdt = finite3(v)?;
        Some(())
    }
    /// `GetRotDt2` (1/s²).
    pub fn rot_dt2(&self) -> Quat {
        self.rot_dtdt
    }
    pub fn set_rot_dt2(&mut self, q: Quat) -> Option<()> {
        self.rot_dtdt = finite4(q)?;
        Some(())
    }
    /// `GetAngVelLocal`: `Gl(q) q̇` (rad/s, node axes).
    pub fn ang_vel_local(&self) -> Vec3 {
        gl_times_q(self.rot, self.rot_dt)
    }
    /// `SetAngVelLocal`: `q̇ = ½ q (0, w)`.
    pub fn set_ang_vel_local(&mut self, w: Vec3) -> Option<()> {
        let w = finite3(w)?;
        self.rot_dt = scale(product(self.rot, Quat::new(0., w.x, w.y, w.z)), 0.5);
        Some(())
    }
    /// `GetAngAccLocal`: `Gl(q) q̈` (rad/s², node axes).
    pub fn ang_acc_local(&self) -> Vec3 {
        gl_times_q(self.rot, self.rot_dtdt)
    }
    /// `SetAngAccLocal`: `q̈ = q̇ q* q̇ + ½ q (0, a)`.
    pub fn set_ang_acc_local(&mut self, a: Vec3) -> Option<()> {
        let a = finite3(a)?;
        let first = product(product(self.rot_dt, self.rot.conjugate()), self.rot_dt);
        let second = scale(product(self.rot, Quat::new(0., a.x, a.y, a.z)), 0.5);
        self.rot_dtdt = add(first, second);
        Some(())
    }

    /// `GetMass` (kg).
    pub fn mass(&self) -> f64 {
        self.proxy.mass
    }
    /// `SetMass`. Refused when not finite; zero is the C++ default.
    pub fn set_mass(&mut self, m: f64) -> Option<()> {
        m.is_finite().then(|| self.proxy.mass = m)
    }
    /// `GetInertia` (kg m², node axes).
    pub fn inertia(&self) -> [[f64; 3]; 3] {
        self.proxy.inertia
    }
    /// Write the matrix that `GetInertia` returns by reference. Refused when an entry is not finite.
    pub fn set_inertia(&mut self, m: [[f64; 3]; 3]) -> Option<()> {
        m.iter()
            .flatten()
            .all(|x| x.is_finite())
            .then(|| self.proxy.inertia = m)
    }
    /// `Variables`: the solver proxy.
    pub fn variables(&self) -> &BodyProxy {
        &self.proxy
    }
    /// `GetX0`: the reference frame.
    pub fn x0(&self) -> Frame {
        self.x0
    }
    /// `GetX0ref`: the reference frame for writing; [`Self::set_x0`] checks the values.
    pub fn x0_ref(&mut self) -> &mut Frame {
        &mut self.x0
    }
    /// `SetX0`. Refused for a frame that is not finite.
    pub fn set_x0(&mut self, f: Frame) -> Option<()> {
        finite3(f.position)?;
        finite4(f.rotation)?;
        self.x0 = f;
        Some(())
    }
    /// `GetForce` (N, world axes).
    pub fn force(&self) -> Vec3 {
        self.force
    }
    /// `SetForce`.
    pub fn set_force(&mut self, f: Vec3) -> Option<()> {
        self.force = finite3(f)?;
        Some(())
    }
    /// `GetTorque` (N m, node axes).
    pub fn torque(&self) -> Vec3 {
        self.torque
    }
    /// `SetTorque`.
    pub fn set_torque(&mut self, t: Vec3) -> Option<()> {
        self.torque = finite3(t)?;
        Some(())
    }
    /// `ChNodeFEAbase::GetIndex`.
    pub fn index(&self) -> u32 {
        self.index
    }
    /// `ChNodeFEAbase::SetIndex`.
    pub fn set_index(&mut self, i: u32) {
        self.index = i;
    }
    /// `NodeGetOffsetPosLevel` and `NodeGetOffsetVelLevel`.
    pub fn offsets(&self) -> (u32, u32) {
        (self.offset_x, self.offset_w)
    }
    /// `NodeSetOffsetPosLevel` and `NodeSetOffsetVelLevel`.
    pub fn set_offsets(&mut self, x: u32, w: u32) {
        (self.offset_x, self.offset_w) = (x, w);
    }
    /// `m_TotalMass` (kg).
    pub fn total_mass(&self) -> f64 {
        self.total_mass
    }
    pub fn set_total_mass(&mut self, m: f64) -> Option<()> {
        m.is_finite().then(|| self.total_mass = m)
    }

    /// `SetFixed`.
    pub fn set_fixed(&mut self, fixed: bool) {
        self.proxy.disabled = fixed;
    }
    /// `IsFixed`.
    pub fn is_fixed(&self) -> bool {
        self.proxy.disabled
    }
    /// `Relax`: the current pose becomes the reference, then [`Self::force_to_rest`].
    pub fn relax(&mut self) {
        self.x0 = self.frame();
        self.force_to_rest();
    }
    /// `ForceToRest`: zero speeds and accelerations, with null quaternion derivatives.
    pub fn force_to_rest(&mut self) {
        (self.pos_dt, self.rot_dt, self.pos_dtdt, self.rot_dtdt) =
            (Vec3::ZERO, QNULL, Vec3::ZERO, QNULL);
    }
    /// `SupportsCheckpoint`: true.
    pub fn supports_checkpoint(&self) -> bool {
        true
    }
    /// `SaveInternalState`: the quaternion derivatives `GetRotDt` and `GetRotDt2`, which the state vectors do not hold.
    pub fn save_internal_state(&self) -> Vec<f64> {
        let (a, b) = (self.rot_dt, self.rot_dtdt);
        vec![a.w, a.x, a.y, a.z, b.w, b.x, b.y, b.z]
    }
    /// `LoadInternalState`: the eight values of [`Self::save_internal_state`].
    pub fn load_internal_state(&mut self, v: &[f64]) -> Option<()> {
        (v.len() == 8).then_some(())?;
        finite_slice(v)?;
        (self.rot_dt, self.rot_dtdt) = (get4(v, 0), get4(v, 4));
        Some(())
    }

    /// `GetNumCoordsPosLevel`: 7 (position and quaternion).
    pub fn num_coords_pos_level(&self) -> usize {
        7
    }
    /// `GetNumCoordsVelLevel`: 6.
    pub fn num_coords_vel_level(&self) -> usize {
        6
    }
    /// `GetNumCoordsPosLevelActive` of ChNodeBase: all 7.
    pub fn num_coords_pos_level_active(&self) -> usize {
        7
    }
    /// `GetNumCoordsVelLevelActive`: all 6.
    pub fn num_coords_vel_level_active(&self) -> usize {
        6
    }
    /// `IsAllCoordsActive`: true.
    pub fn is_all_coords_active(&self) -> bool {
        true
    }
    /// `GetLoadableNumCoordsPosLevel`: 7.
    pub fn loadable_num_coords_pos_level(&self) -> usize {
        7
    }
    /// `GetLoadableNumCoordsVelLevel`: 6.
    pub fn loadable_num_coords_vel_level(&self) -> usize {
        6
    }
    /// `GetNumFieldCoords`: 6 (force and torque).
    pub fn num_field_coords(&self) -> usize {
        6
    }
    /// `GetNumSubBlocks`: 1.
    pub fn num_sub_blocks(&self) -> usize {
        1
    }
    /// `GetSubBlockOffset`: the speed offset of the node.
    pub fn sub_block_offset(&self, _block: usize) -> u32 {
        self.offset_w
    }
    /// `GetSubBlockSize`: 6.
    pub fn sub_block_size(&self, _block: usize) -> usize {
        6
    }
    /// `IsSubBlockActive`: true.
    pub fn is_sub_block_active(&self, _block: usize) -> bool {
        true
    }
    /// `GetDensity`: one.
    pub fn density(&self) -> f64 {
        1.
    }

    /// `NodeIntStateGather`: position and quaternion at `off_x`, velocity and local angular velocity at `off_v`.
    pub fn node_int_state_gather(
        &self,
        off_x: usize,
        x: &mut [f64],
        off_v: usize,
        v: &mut [f64],
    ) -> Option<()> {
        fits(x, off_x, 7)?;
        fits(v, off_v, 6)?;
        put3(x, off_x, self.pos);
        put4(x, off_x + 3, self.rot);
        put3(v, off_v, self.pos_dt);
        put3(v, off_v + 3, self.ang_vel_local());
        Some(())
    }
    /// `NodeIntStateScatter`: `SetCoordsys`, `SetPosDt` and `SetAngVelLocal`.
    pub fn node_int_state_scatter(
        &mut self,
        off_x: usize,
        x: &[f64],
        off_v: usize,
        v: &[f64],
    ) -> Option<()> {
        fits(x, off_x, 7)?;
        fits(v, off_v, 6)?;
        finite_slice(&x[off_x..off_x + 7])?;
        finite_slice(&v[off_v..off_v + 6])?;
        self.pos = get3(x, off_x);
        self.rot = get4(x, off_x + 3);
        self.pos_dt = get3(v, off_v);
        self.set_ang_vel_local(get3(v, off_v + 3))
    }
    /// `NodeIntStateGatherAcceleration`: acceleration and local angular acceleration.
    pub fn node_int_state_gather_acceleration(&self, off_a: usize, a: &mut [f64]) -> Option<()> {
        fits(a, off_a, 6)?;
        put3(a, off_a, self.pos_dtdt);
        put3(a, off_a + 3, self.ang_acc_local());
        Some(())
    }
    /// `NodeIntStateScatterAcceleration`: `SetPosDt2` and `SetAngAccLocal`.
    pub fn node_int_state_scatter_acceleration(&mut self, off_a: usize, a: &[f64]) -> Option<()> {
        fits(a, off_a, 6)?;
        finite_slice(&a[off_a..off_a + 6])?;
        self.pos_dtdt = get3(a, off_a);
        self.set_ang_acc_local(get3(a, off_a + 3))
    }
    /// `NodeIntStateIncrement`: add the position increment and turn the quaternion by the rotation vector of the
    /// increment in node axes, `q_new = q_old q(Δθ)`.
    pub fn node_int_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Option<()> {
        fits(x_new, off_x, 7)?;
        fits(x, off_x, 7)?;
        fits(dv, off_v, 6)?;
        for i in 0..3 {
            x_new[off_x + i] = x[off_x + i] + dv[off_v + i];
        }
        let q = product(get4(x, off_x + 3), from_rot_vec(get3(dv, off_v + 3)));
        put4(x_new, off_x + 3, q);
        Some(())
    }
    /// `NodeIntStateGetIncrement`: the position difference and the rotation vector of `q_old* q_new`.
    pub fn node_int_state_get_increment(
        &self,
        off_x: usize,
        x_new: &[f64],
        x: &[f64],
        off_v: usize,
        dv: &mut [f64],
    ) -> Option<()> {
        fits(x_new, off_x, 7)?;
        fits(x, off_x, 7)?;
        fits(dv, off_v, 6)?;
        for i in 0..3 {
            dv[off_v + i] = x_new[off_x + i] - x[off_x + i];
        }
        let rel = product(get4(x, off_x + 3).conjugate(), get4(x_new, off_x + 3));
        put3(dv, off_v + 3, rot_vec(rel));
        Some(())
    }
    // The force and torque with the accumulators.
    fn wrench(&self) -> (Vec3, Vec3) {
        self.accumulators
            .iter()
            .fold((self.force, self.torque), |(f, t), &(a, b)| (f + a, t + b))
    }
    // The gyroscopic torque `w × (J w)` in node axes.
    fn gyro(&self) -> Vec3 {
        let w = self.ang_vel_local();
        w.cross(mat_vec(&self.proxy.inertia, w))
    }
    /// `NodeIntLoadResidual_F`: `R += c [F; T - w × J w]` with the accumulated force and torque.
    pub fn node_int_load_residual_f(&self, off: usize, r: &mut [f64], c: f64) -> Option<()> {
        c.is_finite().then_some(())?;
        fits(r, off, 6)?;
        let gyro = self.gyro();
        let (f, t) = self.wrench();
        put3(r, off, get3(r, off) + f * c);
        put3(r, off + 3, get3(r, off + 3) + (t - gyro) * c);
        Some(())
    }
    /// `NodeIntLoadResidual_F_applied`: `R += c [F; T]` without the gyroscopic torque.
    pub fn node_int_load_residual_f_applied(
        &self,
        off: usize,
        r: &mut [f64],
        c: f64,
    ) -> Option<()> {
        c.is_finite().then_some(())?;
        fits(r, off, 6)?;
        let (f, t) = self.wrench();
        put3(r, off, get3(r, off) + f * c);
        put3(r, off + 3, get3(r, off + 3) + t * c);
        Some(())
    }
    /// `NodeIntLoadResidual_Mv`: `R += c [m w_lin; J w_ang]`.
    pub fn node_int_load_residual_mv(
        &self,
        off: usize,
        r: &mut [f64],
        w: &[f64],
        c: f64,
    ) -> Option<()> {
        c.is_finite().then_some(())?;
        fits(r, off, 6)?;
        fits(w, off, 6)?;
        for i in 0..3 {
            r[off + i] += c * self.proxy.mass * w[off + i];
        }
        let jw = mat_vec(&self.proxy.inertia, get3(w, off + 3));
        put3(r, off + 3, get3(r, off + 3) + jw * c);
        Some(())
    }
    /// `NodeIntLoadLumpedMass_Md`: the mass and the inertia diagonal; `error` grows by the upper off-diagonal terms.
    pub fn node_int_load_lumped_mass_md(
        &self,
        off: usize,
        md: &mut [f64],
        error: &mut f64,
        c: f64,
    ) -> Option<()> {
        c.is_finite().then_some(())?;
        fits(md, off, 6)?;
        let j = &self.proxy.inertia;
        for i in 0..3 {
            md[off + i] += c * self.proxy.mass;
            md[off + 3 + i] += c * j[i][i];
        }
        *error += j[0][1] + j[0][2] + j[1][2];
        Some(())
    }
    /// `NodeIntToDescriptor`: the proxy speeds from `v` and forces from `R`.
    pub fn node_int_to_descriptor(&mut self, off_v: usize, v: &[f64], r: &[f64]) -> Option<()> {
        fits(v, off_v, 6)?;
        fits(r, off_v, 6)?;
        finite_slice(&v[off_v..off_v + 6])?;
        finite_slice(&r[off_v..off_v + 6])?;
        self.proxy.state.copy_from_slice(&v[off_v..off_v + 6]);
        self.proxy.force.copy_from_slice(&r[off_v..off_v + 6]);
        Some(())
    }
    /// `NodeIntFromDescriptor`: the proxy speeds into `v`.
    pub fn node_int_from_descriptor(&self, off_v: usize, v: &mut [f64]) -> Option<()> {
        fits(v, off_v, 6)?;
        v[off_v..off_v + 6].copy_from_slice(&self.proxy.state);
        Some(())
    }
    /// `InjectVariables`: the one proxy, as its degrees of freedom.
    pub fn inject_variables(&self) -> Vec<usize> {
        vec![6]
    }
    /// `LoadableGetVariables`: the one proxy.
    pub fn loadable_get_variables(&self) -> Vec<usize> {
        vec![6]
    }
    /// `VariablesFbReset`.
    pub fn variables_fb_reset(&mut self) {
        self.proxy.force = [0.; 6];
    }
    /// `VariablesFbLoadForces`: the proxy force becomes `factor [F; T - w × J w]` (assigned, not added, as in C++).
    pub fn variables_fb_load_forces(&mut self, factor: f64) -> Option<()> {
        factor.is_finite().then_some(())?;
        let gyro = self.gyro();
        let (f, t) = self.wrench();
        let (a, b) = (f * factor, (t - gyro) * factor);
        self.proxy.force = [a.x, a.y, a.z, b.x, b.y, b.z];
        Some(())
    }
    /// `VariablesQbLoadSpeed`: velocity and local angular velocity into the proxy.
    pub fn variables_qb_load_speed(&mut self) {
        let (v, w) = (self.pos_dt, self.ang_vel_local());
        self.proxy.state = [v.x, v.y, v.z, w.x, w.y, w.z];
    }
    /// `VariablesQbSetSpeed`: the proxy speeds into the node; a nonzero `step` (s) sets the accelerations to the
    /// change of the velocity and of the quaternion derivative over the step.
    pub fn variables_qb_set_speed(&mut self, step: f64) -> Option<()> {
        step.is_finite().then_some(())?;
        let (old_v, old_q) = (self.pos_dt, self.rot_dt);
        let s = self.proxy.state;
        self.pos_dt = get3(&s, 0);
        self.set_ang_vel_local(get3(&s, 3))?;
        if step != 0. {
            // ChVector3 and ChQuaternion divide by multiplying with the reciprocal.
            let inv = 1. / step;
            self.pos_dtdt = (self.pos_dt - old_v) * inv;
            self.rot_dtdt = scale(add(self.rot_dt, scale(old_q, -1.)), inv);
        }
        Some(())
    }
    /// `VariablesFbIncrementMq`: add `[m v; J w]` of the proxy speeds to the proxy force.
    pub fn variables_fb_increment_mq(&mut self) {
        let s = self.proxy.state;
        for i in 0..3 {
            self.proxy.force[i] += self.proxy.mass * s[i];
        }
        let jw = mat_vec(&self.proxy.inertia, get3(&s, 3));
        let f = &mut self.proxy.force;
        (f[3], f[4], f[5]) = (f[3] + jw.x, f[4] + jw.y, f[5] + jw.z);
    }
    /// `VariablesQbIncrementPosition`: move by the proxy velocity times `step` and turn by the proxy angular velocity,
    /// taken to world axes, times `step`.
    pub fn variables_qb_increment_position(&mut self, step: f64) -> Option<()> {
        step.is_finite().then_some(())?;
        let s = self.proxy.state;
        self.pos += get3(&s, 0) * step;
        let mut axis = mat_vec(&raw_quat_matrix(self.rot), get3(&s, 3));
        let length = axis.norm_squared().sqrt();
        let angle = length * step;
        // ChVector3::Normalize: +X for a zero vector, else a scale by the reciprocal of the length.
        axis = if length < f64::MIN_POSITIVE {
            Vec3::X
        } else {
            axis * (1. / length)
        };
        let half = angle / 2.;
        let sin = half.sin();
        let delta = Quat::new(half.cos(), axis.x * sin, axis.y * sin, axis.z * sin);
        self.rot = product(delta, self.rot);
        Some(())
    }

    /// `LoadableGetStateBlockPosLevel`: position and quaternion.
    pub fn loadable_get_state_block_pos_level(&self, off: usize, s: &mut [f64]) -> Option<()> {
        fits(s, off, 7)?;
        put3(s, off, self.pos);
        put4(s, off + 3, self.rot);
        Some(())
    }
    /// `LoadableGetStateBlockVelLevel`: velocity and local angular velocity.
    pub fn loadable_get_state_block_vel_level(&self, off: usize, s: &mut [f64]) -> Option<()> {
        fits(s, off, 6)?;
        put3(s, off, self.pos_dt);
        put3(s, off + 3, self.ang_vel_local());
        Some(())
    }
    /// `LoadableStateIncrement`: [`Self::node_int_state_increment`].
    pub fn loadable_state_increment(
        &self,
        off_x: usize,
        x_new: &mut [f64],
        x: &[f64],
        off_v: usize,
        dv: &[f64],
    ) -> Option<()> {
        self.node_int_state_increment(off_x, x_new, x, off_v, dv)
    }
    /// `ComputeNF`: a world force `F[0..3]` at the world point and a world torque `F[3..6]` give `Qi = [F; q* (T +
    /// (p - x) × F)]` in node axes; `state_x` (7 values) replaces the pose of the node. Returns `detJ`, which is one.
    pub fn compute_nf(
        &self,
        point: Vec3,
        qi: &mut [f64],
        f: &[f64],
        state_x: Option<&[f64]>,
    ) -> Option<f64> {
        (qi.len() >= 6 && f.len() >= 6).then_some(())?;
        finite_slice(&f[..6])?;
        finite3(point)?;
        let (pos, rot) = match state_x {
            Some(s) => {
                (s.len() >= 7).then_some(())?;
                finite_slice(&s[..7])?;
                (get3(s, 0), get4(s, 3))
            }
            None => (self.pos, self.rot),
        };
        let (force, torque) = (get3(f, 0), get3(f, 3));
        let local = rotate_back(rot, torque + (point - pos).cross(force));
        put3(qi, 0, force);
        put3(qi, 3, local);
        Some(1.)
    }

    /// `ChBodyFrame::AddAccumulator`: a zero wrench; returns its index. Refused above [`MAX_ACCUMULATORS`].
    pub fn add_accumulator(&mut self) -> Option<usize> {
        (self.accumulators.len() < MAX_ACCUMULATORS).then_some(())?;
        self.accumulators.push((Vec3::ZERO, Vec3::ZERO));
        Some(self.accumulators.len() - 1)
    }
    /// `ChBodyFrame::EmptyAccumulator`.
    pub fn empty_accumulator(&mut self, idx: usize) -> Option<()> {
        *self.accumulators.get_mut(idx)? = (Vec3::ZERO, Vec3::ZERO);
        Some(())
    }
    /// Add a world force at the node origin and a torque in node axes to an accumulator (`AccumulateForce` at the
    /// node position, `AccumulateTorque` with `local` true).
    pub fn accumulate_wrench(&mut self, idx: usize, force: Vec3, torque: Vec3) -> Option<()> {
        let (force, torque) = (finite3(force)?, finite3(torque)?);
        let slot = self.accumulators.get_mut(idx)?;
        slot.0 += force;
        slot.1 += torque;
        Some(())
    }
    /// The force (world axes) and torque (node axes) of an accumulator.
    pub fn accumulated_wrench(&self, idx: usize) -> Option<(Vec3, Vec3)> {
        self.accumulators.get(idx).copied()
    }

    /// `ArchiveOut` in a `ChArchiveOutJSON` under `name` as compact text with sorted keys: the class versions, the
    /// pose and its two derivatives (`m_csys`, `m_csys_dt`, `m_csys_dtdt`), the reference frame `X0`, the force and
    /// the torque. `None` for an empty name or one above 64 bytes.
    pub fn archive_json(&self, name: &str) -> Option<String> {
        (!name.is_empty() && name.len() <= 64).then_some(())?;
        let vector = |v: Vec3, first: bool| {
            let mut o = Object::archive_components([]);
            archive_number(&mut o, "x", v.x);
            archive_number(&mut o, "y", v.y);
            archive_number(&mut o, "z", v.z);
            if first {
                o.insert_integer(VECTOR, 0);
            }
            o
        };
        let quaternion = |q: Quat, first: bool| {
            let mut o = Object::archive_components([]);
            for (k, x) in [("e0", q.w), ("e1", q.x), ("e2", q.y), ("e3", q.z)] {
                archive_number(&mut o, k, x);
            }
            if first {
                o.insert_integer(QUATERNION, 0);
            }
            o
        };
        let coords = |p: Vec3, q: Quat, first: bool| {
            let mut o =
                Object::archive_record([("pos", vector(p, first)), ("rot", quaternion(q, first))]);
            if first {
                o.insert_integer(COORDSYS, 0);
            }
            o
        };
        let mut record = Object::archive_components([]);
        for v in VERSIONS {
            record.insert_integer(v, 0);
        }
        record.insert_object("m_csys", coords(self.pos, self.rot, true));
        record.insert_object("m_csys_dt", coords(self.pos_dt, self.rot_dt, false));
        record.insert_object("m_csys_dtdt", coords(self.pos_dtdt, self.rot_dtdt, false));
        record.insert_object(
            "X0",
            Object::archive_record([("m_csys", coords(self.x0.position, self.x0.rotation, false))]),
        );
        record.insert_object("Force", vector(self.force, false));
        record.insert_object("Torque", vector(self.torque, false));
        Object::archive_record([(name, record)]).to_archive()
    }

    /// `ArchiveIn` from the JSON text of `ChArchiveOutJSON` (or of [`Self::archive_json`]) under `name`. Refused, with
    /// the node unchanged, for text above 64 KiB, other keys or versions, or numbers that are not finite.
    pub fn read_archive(&mut self, text: &str, name: &str) -> Option<()> {
        (text.len() <= MAX_ARCHIVE).then_some(())?;
        let root = Object::parse_archive(text)?;
        let r = root.object(name).filter(|_| root.only_keys(&[name]))?;
        let mut keys = VERSIONS.to_vec();
        keys.extend([
            "m_csys",
            "m_csys_dt",
            "m_csys_dtdt",
            "X0",
            "Force",
            "Torque",
        ]);
        (r.only_keys(&keys) && keys.iter().all(|k| r.contains(k))).then_some(())?;
        VERSIONS.iter().all(|v| r.id(v) == Some(0)).then_some(())?;
        let vector = |o: &Object, first: bool| {
            let allowed: &[&str] = if first {
                &["x", "y", "z", VECTOR]
            } else {
                &["x", "y", "z"]
            };
            (o.only_keys(allowed) && (!first || o.id(VECTOR) == Some(0))).then_some(())?;
            finite3(Vec3::new(o.number("x")?, o.number("y")?, o.number("z")?))
        };
        let quaternion = |o: &Object, first: bool| {
            let allowed: &[&str] = if first {
                &["e0", "e1", "e2", "e3", QUATERNION]
            } else {
                &["e0", "e1", "e2", "e3"]
            };
            (o.only_keys(allowed) && (!first || o.id(QUATERNION) == Some(0))).then_some(())?;
            finite4(Quat::new(
                o.number("e0")?,
                o.number("e1")?,
                o.number("e2")?,
                o.number("e3")?,
            ))
        };
        let coords = |o: &Object, first: bool| {
            let allowed: &[&str] = if first {
                &["pos", "rot", COORDSYS]
            } else {
                &["pos", "rot"]
            };
            (o.only_keys(allowed) && (!first || o.id(COORDSYS) == Some(0))).then_some(())?;
            Some((
                vector(o.object("pos")?, first)?,
                quaternion(o.object("rot")?, first)?,
            ))
        };
        let (pos, rot) = coords(r.object("m_csys")?, true)?;
        let (pos_dt, rot_dt) = coords(r.object("m_csys_dt")?, false)?;
        let (pos_dtdt, rot_dtdt) = coords(r.object("m_csys_dtdt")?, false)?;
        let x0 = r.object("X0").filter(|o| o.only_keys(&["m_csys"]))?;
        let (x0p, x0r) = coords(x0.object("m_csys")?, false)?;
        let force = vector(r.object("Force")?, false)?;
        let torque = vector(r.object("Torque")?, false)?;
        (
            self.pos,
            self.rot,
            self.pos_dt,
            self.rot_dt,
            self.pos_dtdt,
            self.rot_dtdt,
        ) = (pos, rot, pos_dt, rot_dt, pos_dtdt, rot_dtdt);
        (self.x0, self.force, self.torque) = (Frame::new(x0p, x0r), force, torque);
        Some(())
    }
}
