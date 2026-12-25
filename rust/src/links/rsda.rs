//! ChLinkRSDA, from src/chrono/physics/ChLinkRSDA.cpp: a rotational spring-damper-actuator about the Z axis of a frame
//! on body 1, with a linear law or a torque functor.
//!
//! [LinkRsda::update] is `ChLinkRSDA::Update` on two body states: the angle with its full turns, its rate, the torque
//! and, for a stiff link, the Jacobians `K = dQ/dx` and `R = dQ/dv` by forward differences. A functor outside of Rust
//! evaluates the same samples: [LinkRsda::samples] and [LinkRsda::finish].
//!
//! Units: radians, seconds, newton metres. The angle is measured from the X axis of frame 1 to that of frame 2, and a
//! positive torque acts on body 2 along the axis.
use super::difference::{perturbed, Jacobians};
use crate::{
    archive::{Reader, Writer},
    joints::LockBodyState,
    json::Value,
    math::{Frame, Vec3},
    torque_functors::TorqueFunctor,
};
use std::{
    f64::consts::{FRAC_PI_2, PI, TAU},
    rc::Rc,
};

/// The angle in [-π, π] of `ChLinkRSDA::CalcAngle` from the projections of the X axis of frame 2 on the Y and X axes of
/// frame 1. C++ takes the arc sine of `s` as it is, which is not a number where rounding makes `s` larger than one.
pub(crate) fn angle(s: f64, c: f64) -> f64 {
    let a = s.clamp(-1., 1.).asin();
    if c >= 0. {
        a
    } else if s >= 0. {
        PI - a
    } else {
        -PI - a
    }
}

/// The arguments of `ChLinkRSDA::TorqueFunctor::evaluate`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RsdaSample {
    /// Current time in seconds.
    pub time: f64,
    /// Undeformed angle in radians.
    pub rest_angle: f64,
    /// Relative angle of rotation in radians, with the full turns as [LinkRsda::angle] gives it; without them under the
    /// compiled quirks.
    pub angle: f64,
    /// Relative angular speed in rad/s.
    pub velocity: f64,
}

/// `ChLinkRSDA::TorqueFunctor`.
pub trait RsdaTorque {
    /// The spring-damper torque in N·m at `sample`.
    fn evaluate(&self, sample: &RsdaSample) -> f64;
    /// `exportJSON`: None, the JSON null of the C++ base class, unless the functor describes itself.
    fn export_json(&self) -> Option<Value> {
        None
    }
}

/// The torque functors of `ChForceFunctors.h`.
impl RsdaTorque for TorqueFunctor {
    fn evaluate(&self, s: &RsdaSample) -> f64 {
        TorqueFunctor::evaluate(self, s.time, s.rest_angle, s.angle, s.velocity)
    }
    fn export_json(&self) -> Option<Value> {
        Some(self.to_json())
    }
}

/// ChLinkRSDA between body 1 and body 2.
#[derive(Clone)]
pub struct LinkRsda {
    frames: [Frame; 2],
    turns: i32,
    auto_rest_angle: bool,
    rest_angle: f64,
    last_angle: f64,
    angle: f64,
    angle_dt: f64,
    axis: Vec3,
    torque: f64,
    k: f64,
    r: f64,
    t: f64,
    stiff: bool,
    disabled: bool,
    broken: bool,
    compiled: bool,
    functor: Option<Rc<dyn RsdaTorque>>,
    /// Torques on body 1 and body 2 in their axes.
    q: [Vec3; 2],
    jacobians: Option<Jacobians>,
}

impl std::fmt::Debug for LinkRsda {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LinkRsda")
            .field("frames", &self.frames)
            .field("angle", &self.angle())
            .field("torque", &self.torque)
            .field("stiff", &self.stiff)
            .finish_non_exhaustive()
    }
}

impl Default for LinkRsda {
    fn default() -> Self {
        Self::new()
    }
}

/// The angle in [-π, π], the axis in world axes and the relative angular speed about it.
fn measure(frames: &[Frame; 2], bodies: &[LockBodyState; 2]) -> (f64, Vec3, f64) {
    let [a, b] = [0, 1].map(|i| bodies[i].rotation * frames[i].rotation);
    let x = b.rotate(Vec3::X);
    let raw = angle(a.rotate(Vec3::Y).dot(x), a.rotate(Vec3::X).dot(x));
    let axis = a.rotate(Vec3::Z);
    let [w1, w2] = bodies.map(|b| b.rotation.rotate(b.angular_velocity));
    (raw, axis, axis.dot(w2 - w1))
}

impl LinkRsda {
    /// `ChLinkRSDA()`: no torque, automatic rest angle, no turns, not stiff.
    pub fn new() -> Self {
        Self {
            frames: [Frame::IDENTITY; 2],
            turns: 0,
            auto_rest_angle: true,
            rest_angle: 0.,
            last_angle: 0.,
            angle: 0.,
            angle_dt: 0.,
            axis: Vec3::Z,
            torque: 0.,
            k: 0.,
            r: 0.,
            t: 0.,
            stiff: false,
            disabled: false,
            broken: false,
            compiled: false,
            functor: None,
            q: [Vec3::ZERO; 2],
            jacobians: None,
        }
    }

    /// `Initialize(body1, body2, frame)`: one frame in world axes, for an angle of zero. The conditions of
    /// [Self::initialize_frames].
    pub fn initialize(&mut self, bodies: &[LockBodyState; 2], frame: Frame) -> bool {
        self.initialize_frames(bodies, false, [frame; 2])
    }

    /// `Initialize(body1, body2, local, frame1, frame2)`: the frames in the axes of their bodies (`local`) or in world
    /// axes. Without [Self::set_rest_angle] the rest angle becomes the current angle, without its turns. False, with
    /// the link unchanged, for a value that is not finite or a rotation that is not a unit quaternion.
    pub fn initialize_frames(
        &mut self,
        bodies: &[LockBodyState; 2],
        local: bool,
        frames: [Frame; 2],
    ) -> bool {
        if !bodies.iter().all(LockBodyState::valid) || !frames.iter().all(valid_frame) {
            return false;
        }
        let frames = if local {
            frames
        } else {
            [0, 1].map(|i| {
                let b = Frame::new(bodies[i].position, bodies[i].rotation);
                Frame::new(
                    b.inverse_transform_point(frames[i].position),
                    b.rotation.conjugate() * frames[i].rotation,
                )
            })
        };
        let (raw, axis, speed) = measure(&frames, bodies);
        if !frames.iter().all(|f| f.position.is_finite()) || !speed.is_finite() {
            return false;
        }
        (self.frames, self.axis, self.angle_dt) = (frames, axis, speed);
        (self.angle, self.last_angle) = (raw, raw);
        if self.auto_rest_angle {
            self.rest_angle = raw;
        }
        true
    }

    /// `SetRestAngle` in radians: ends the automatic rest angle. False, unchanged, for an angle that is not finite.
    pub fn set_rest_angle(&mut self, angle: f64) -> bool {
        if angle.is_finite() {
            (self.auto_rest_angle, self.rest_angle) = (false, angle);
        }
        angle.is_finite()
    }

    /// `SetNumInitRevolutions`: full turns added to the angle, positive or negative.
    pub fn set_num_init_revolutions(&mut self, turns: i32) {
        self.turns = turns;
    }

    /// `SetSpringCoefficient` in N·m/rad for the linear law, which acts without a functor. False, unchanged, for a value
    /// that is not finite.
    pub fn set_spring_coefficient(&mut self, k: f64) -> bool {
        if k.is_finite() {
            self.k = k;
        }
        k.is_finite()
    }

    /// `SetDampingCoefficient` in N·m·s/rad; see [Self::set_spring_coefficient].
    pub fn set_damping_coefficient(&mut self, r: f64) -> bool {
        if r.is_finite() {
            self.r = r;
        }
        r.is_finite()
    }

    /// `SetActuatorTorque` in N·m; see [Self::set_spring_coefficient].
    pub fn set_actuator_torque(&mut self, t: f64) -> bool {
        if t.is_finite() {
            self.t = t;
        }
        t.is_finite()
    }

    /// `IsStiff(val)`: a stiff link evaluates its Jacobians at each update. A link that is no longer stiff has none;
    /// with the compiled quirks it keeps the last ones, which `LoadKRMMatrices` goes on to load.
    pub fn set_stiff(&mut self, stiff: bool) {
        self.stiff = stiff;
        if !stiff && !self.compiled {
            self.jacobians = None;
        }
    }

    /// The flag of [Self::set_stiff].
    pub fn stiff(&self) -> bool {
        self.stiff
    }

    /// `SetDisabled`: a disabled link gives no load to the solver.
    pub fn set_disabled(&mut self, disabled: bool) {
        self.disabled = disabled;
    }

    /// `SetBroken`: a broken link gives no load to the solver.
    pub fn set_broken(&mut self, broken: bool) {
        self.broken = broken;
    }

    /// `IsActive`: neither disabled nor broken.
    pub fn is_active(&self) -> bool {
        !self.disabled && !self.broken
    }

    /// Give the results of the compiled class where they differ from its documentation: a functor gets the angle
    /// without the full turns (ChLinkRSDA.cpp, `CalcTorque`), so its torque jumps where [Self::angle] is
    /// continuous; `AdjustAngle` loses turns when the angle comes back through zero after three or more; and the
    /// Jacobians stay after `IsStiff(false)`.
    pub fn set_compiled_quirks(&mut self, compiled: bool) {
        self.compiled = compiled;
    }

    /// The flag of [Self::set_compiled_quirks].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled
    }

    /// `RegisterTorqueFunctor`; None restores the linear law.
    pub fn register_torque_functor(&mut self, functor: Option<Rc<dyn RsdaTorque>>) {
        self.functor = functor;
    }

    /// `GetTorqueFunctor`.
    pub fn torque_functor(&self) -> Option<&Rc<dyn RsdaTorque>> {
        self.functor.as_ref()
    }

    /// `GetSpringCoefficient` in N·m/rad.
    pub fn spring_coefficient(&self) -> f64 {
        self.k
    }
    /// `GetDampingCoefficient` in N·m·s/rad.
    pub fn damping_coefficient(&self) -> f64 {
        self.r
    }
    /// `GetActuatorTorque` in N·m.
    pub fn actuator_torque(&self) -> f64 {
        self.t
    }
    /// `GetRestAngle` in radians.
    pub fn rest_angle(&self) -> f64 {
        self.rest_angle
    }
    /// `GetAngle` in radians, with the full turns.
    pub fn angle(&self) -> f64 {
        TAU * f64::from(self.turns) + self.angle
    }
    /// `GetDeformation` in radians: the angle less the rest angle.
    pub fn deformation(&self) -> f64 {
        TAU * f64::from(self.turns) + self.angle - self.rest_angle
    }
    /// `GetVelocity` in rad/s.
    pub fn velocity(&self) -> f64 {
        self.angle_dt
    }
    /// `GetTorque` in N·m, on body 2 along the axis.
    pub fn torque(&self) -> f64 {
        self.torque
    }
    /// The Z axis of frame 1 in world axes at the last update.
    pub fn axis(&self) -> Vec3 {
        self.axis
    }
    /// `GetFrame1Rel` and `GetFrame2Rel`: each frame in the axes of its body.
    pub fn frames_rel(&self) -> [Frame; 2] {
        self.frames
    }
    /// `GetVisualModelFrame`: frame 1 in world axes.
    pub fn visual_model_frame(&self, body1: &LockBodyState) -> Frame {
        let b = Frame::new(body1.position, body1.rotation);
        Frame::new(
            b.transform_point(self.frames[0].position),
            b.rotation * self.frames[0].rotation,
        )
    }

    /// The torques of the last update on body 1 and body 2 in their axes, the rotational part of `Q`.
    pub fn generalized_torques(&self) -> [Vec3; 2] {
        self.q
    }
    /// The Jacobians `[dQ/dx, dQ/dv]` of the last update of a stiff link: 12 × 12, row by row.
    pub fn jacobians(&self) -> Option<[&[f64]; 2]> {
        self.jacobians.as_ref().map(|j| [&j.k[..], &j.r[..]])
    }

    /// `AdjustAngle`: the full turns and the remaining angle for a new angle `raw` in [-π, π].
    fn adjust(&self, raw: f64) -> Option<(i32, f64)> {
        if !self.compiled {
            // The angle nearest to the last one.
            let last = f64::from(self.turns) + self.last_angle / TAU;
            let turns = (last - raw / TAU).round_ties_even();
            return (turns.abs() <= f64::from(i32::MAX)).then_some((turns as i32, raw));
        }
        let (mut turns, mut angle, last) = (self.turns, raw, self.last_angle);
        if last > FRAC_PI_2 && angle < 0. {
            angle += TAU;
        }
        if last < -FRAC_PI_2 && angle > 0. {
            angle -= TAU;
        }
        if last - angle > PI {
            turns = turns.checked_add(1)?;
        }
        if last - angle < -PI {
            turns = turns.checked_sub(1)?;
        }
        // The two loops of C++, which move all turns into the angle, in one step.
        if (angle < 0. && turns > 0) || (angle > 0. && turns < 0) {
            angle += TAU * f64::from(turns);
            turns = 0;
        }
        Some((turns, angle))
    }

    /// The samples at which [Self::finish] needs a torque: the current state, then for a stiff link the 24 states of
    /// the forward differences. None for a body state or a time that is not finite.
    pub fn samples(&self, time: f64, bodies: &[LockBodyState; 2]) -> Option<Vec<RsdaSample>> {
        if !time.is_finite() || !bodies.iter().all(LockBodyState::valid) {
            return None;
        }
        let (current, ..) = measure(&self.frames, bodies);
        let (turns, angle) = self.adjust(current)?;
        let samples: Vec<_> = perturbed(bodies, &[], self.stiff)?
            .iter()
            .map(|(b, _)| {
                let (raw, _, velocity) = measure(&self.frames, b);
                // The small change from the current angle.
                let mut delta = raw - current;
                if delta > PI {
                    delta -= TAU;
                }
                if delta < -PI {
                    delta += TAU;
                }
                let full = if self.compiled {
                    0.
                } else {
                    TAU * f64::from(turns)
                };
                RsdaSample {
                    time,
                    rest_angle: self.rest_angle,
                    angle: full + (angle + delta),
                    velocity,
                }
            })
            .collect();
        samples
            .iter()
            .all(|s| s.velocity.is_finite())
            .then_some(samples)
    }

    /// The second half of `Update`: the torque and the Jacobians from the torques at the samples of [Self::samples], in
    /// the same order. None takes the linear law. None, with the link unchanged, for another count or a value that
    /// is not finite.
    pub fn finish(
        &mut self,
        time: f64,
        bodies: &[LockBodyState; 2],
        torques: Option<&[f64]>,
    ) -> Option<()> {
        let samples = self.samples(time, bodies)?;
        if torques.is_some_and(|t| t.len() != samples.len()) {
            return None;
        }
        let (raw, axis, speed) = measure(&self.frames, bodies);
        let (turns, angle) = self.adjust(raw)?;
        // The linear law always takes the full turns.
        let missing = if self.compiled {
            TAU * f64::from(turns)
        } else {
            0.
        };
        let torque: Vec<f64> = match torques {
            Some(t) => t.to_vec(),
            None => samples
                .iter()
                .map(|s| {
                    self.t - self.k * (missing + s.angle - self.rest_angle) - self.r * s.velocity
                })
                .collect(),
        };
        let loads: Vec<_> = perturbed(bodies, &[], self.stiff)?
            .iter()
            .zip(&torque)
            .map(|((b, _), &t)| {
                let world = measure(&self.frames, b).1 * t;
                [
                    -b[0].rotation.conjugate().rotate(world),
                    b[1].rotation.conjugate().rotate(world),
                ]
            })
            .collect();
        let flat = |q: &[Vec3; 2]| {
            let mut v = vec![0.; 12];
            for i in 0..3 {
                (v[3 + i], v[9 + i]) = (q[0][i], q[1][i]);
            }
            v
        };
        let q = flat(&loads[0]);
        if !q.iter().all(|v| v.is_finite()) || !torque[0].is_finite() {
            return None;
        }
        let jacobians = if self.stiff {
            let moved: Vec<_> = loads[1..].iter().map(flat).collect();
            Some(Jacobians::new(&q, &moved)?)
        } else if self.compiled {
            self.jacobians.take()
        } else {
            None
        };
        (self.turns, self.angle, self.last_angle) = (turns, angle, angle);
        (self.axis, self.angle_dt, self.torque) = (axis, speed, torque[0]);
        (self.q, self.jacobians) = (loads[0], jacobians);
        Some(())
    }

    /// `ChLinkRSDA::Update(time)` at two body states, with the registered functor. Between two updates the angle must
    /// change by less than π. None, with the link unchanged, for an input or a result that is not finite.
    pub fn update(&mut self, time: f64, bodies: &[LockBodyState; 2]) -> Option<()> {
        let torques = match self.functor.clone() {
            Some(f) => {
                let samples = self.samples(time, bodies)?;
                Some(samples.iter().map(|s| f.evaluate(s)).collect::<Vec<_>>())
            }
            None => None,
        };
        self.finish(time, bodies, torques.as_deref())
    }

    /// `IntLoadResidual_F`: `c` times the torques on body 1 and body 2 in their axes, with zero for a body that is not
    /// `active` and for an inactive link. `ConstraintsFbLoadForces(factor)` is the same with both bodies active.
    pub fn load_residual_f(&self, c: f64, active: [bool; 2]) -> [Vec3; 2] {
        [0, 1].map(|i| {
            if self.is_active() && active[i] {
                self.q[i] * c
            } else {
                Vec3::ZERO
            }
        })
    }

    /// `LoadKRMMatrices`: `-(Kfactor dQ/dx + Rfactor dQ/dv)`, 12 × 12 row by row. None for a link without Jacobians.
    pub fn load_krm(&self, kfactor: f64, rfactor: f64) -> Option<Vec<f64>> {
        Some(self.jacobians.as_ref()?.load_krm(kfactor, rfactor))
    }

    /// `SaveInternalState`: the full turns and the remaining angle at the last update.
    pub fn save_internal_state(&self) -> (i32, f64) {
        (self.turns, self.last_angle)
    }

    /// `LoadInternalState`: the next update counts its turns from these values. False, unchanged, for an angle that is
    /// not finite.
    pub fn load_internal_state(&mut self, turns: i32, last_angle: f64) -> bool {
        if last_angle.is_finite() {
            (self.turns, self.last_angle) = (turns, last_angle);
        }
        last_angle.is_finite()
    }

    /// `ArchiveOut`: the members that C++ writes. As there, the functor is not saved.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"RSDA");
        let ok = (|| {
            for f in self.frames {
                w.vec3(f.position)?;
                w.quat(f.rotation)?;
            }
            w.i64(i64::from(self.turns))?;
            for v in [
                self.rest_angle,
                self.last_angle,
                self.angle,
                self.angle_dt,
                self.k,
                self.r,
                self.t,
            ] {
                w.f64(v)?;
            }
            for v in [
                self.auto_rest_angle,
                self.stiff,
                self.disabled,
                self.broken,
                self.compiled,
            ] {
                w.bool(v)?;
            }
            Some(())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`. None for a damaged archive.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"RSDA")?;
        let mut link = Self::new();
        for f in &mut link.frames {
            f.position = r.vec3()?;
            f.rotation = r.quat()?;
        }
        link.turns = i32::try_from(r.i64()?).ok()?;
        for v in [
            &mut link.rest_angle,
            &mut link.last_angle,
            &mut link.angle,
            &mut link.angle_dt,
            &mut link.k,
            &mut link.r,
            &mut link.t,
        ] {
            *v = r.f64()?;
        }
        for v in [
            &mut link.auto_rest_angle,
            &mut link.stiff,
            &mut link.disabled,
            &mut link.broken,
            &mut link.compiled,
        ] {
            *v = r.bool()?;
        }
        (link.frames.iter().all(valid_frame) && r.done()).then_some(link)
    }
}

/// A finite frame whose rotation has the length 1 as it comes: [Frame::new] would normalize it.
fn valid_frame(f: &Frame) -> bool {
    f.position.is_finite() && f.rotation.is_finite() && (f.rotation.norm() - 1.).abs() <= 1e-10
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The archive refuses the frames that `initialize_frames` refuses.
    #[test]
    fn an_archive_with_a_frame_that_is_no_rotation_is_refused() {
        let mut link = LinkRsda::new();
        assert!(LinkRsda::read_archive(&link.write_archive()).is_some());
        for i in 0..2 {
            link.frames = [Frame::IDENTITY; 2];
            link.frames[i].rotation.w = 2.;
            assert!(LinkRsda::read_archive(&link.write_archive()).is_none());
        }
    }
}
