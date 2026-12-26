//! The stepped system of the Curiosity and Viper rovers: `Update` and
//! `DoStepDynamics` of `src/chrono_models/robot/{curiosity,viper}`.
//!
//! Each rover is a rigid-body system with its drive motors (a six-row
//! `ChLinkMotorRotationSpeed` under a speed driver, or a revolute lock under
//! DC motor control), its `ChLinkMotorRotationAngle` steering and lift
//! motors with a `ChFunctionConst` (a revolute lock and a drive row about
//! the motor axis) and its drive shafts (`ChShaft` with a
//! `ChShaftBodyRotation` to each wheel). [`RoverSystem::step`] runs the
//! driver update at the simulation time with the shaft speeds, writes the
//! commands and advances the system and the shafts together. Units are
//! meters, kilograms, seconds and radians.

use super::{
    motor::MotorGauge,
    rover::{RoverCommand, RoverControl},
    rover_parts::RoverParts,
};
use crate::{
    coupled::{Coupling, Couplings},
    drive::Drive,
    joints::{Joint, Rotation, Solver},
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::{checkpoint::Train, Shaft},
};

/// Largest steering or lift angle in rad that a step accepts. The drive row
/// of an angle motor measures the relative rotation in (-pi, pi).
pub const MAX_MOTOR_ANGLE: f64 = 3.;
/// Rotational inertia of each drive shaft in kg m^2 (`J` of `Initialize`).
pub const SHAFT_INERTIA: f64 = 0.1;

/// The system of `Viper::new`: Chrono's `ChSystemNSC` contact settings, gravity 9.81 m/s^2 along -Z, the recovery speed 0.6
/// m/s and the Barzilai-Borwein solve to convergence.
pub fn default_system() -> System {
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    system.set_nsc(Some(Nsc::default()));
    system.set_max_penetration_recovery_speed(Some(0.6));
    system.joint_solver = Solver::BarzilaiBorwein;
    system
}

/// Command slot that an angle motor follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Angle {
    /// `RoverCommand::steer[i]`
    Steer(usize),
    /// `RoverCommand::lift[i]`
    Lift(usize),
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct AngleMotor {
    // Joint index of the drive row.
    drive: usize,
    source: Angle,
    gauge: MotorGauge,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct DriveMotor {
    // Joint index of the speed motor or of the revolute lock.
    joint: usize,
    gauge: MotorGauge,
}

/// The rigid-body system, shafts and motor handles of a rover.
#[derive(Clone, Debug)]
pub struct RoverSystem {
    pub(crate) system: System,
    pub(crate) shapes: RoverParts,
    pub(crate) train: Train,
    couplings: Couplings,
    // System index of the first rover body, and the number of rover bodies
    // that are `ChBodyAuxRef` parts.
    pub(crate) first: usize,
    parts: usize,
    speed_motors: bool,
    drives: Vec<DriveMotor>,
    angles: Vec<AngleMotor>,
    // Center of mass acceleration and quaternion second derivative of each
    // part at the end of the previous step, for the compiled part getters.
    previous: Vec<(Vec3, Quat)>,
    // Angles that the angle motors held in the last step, and whether that
    // step had contacts.
    held: Option<([f64; 4], [f64; 4])>,
    contacted: bool,
}

// Second derivative of the rotation quaternion of `body`, as
// `ChBody::IntStateScatterAcceleration` stores it with `SetAngAccLocal`.
fn qddot(body: &Body) -> Quat {
    let q = body.orientation;
    let w = q.conjugate().rotate(body.angular_velocity) * 0.5;
    let a = q.conjugate().rotate(body.angular_acceleration) * 0.5;
    let dt = q * Quat::new(0., w.x, w.y, w.z);
    let linear = q * Quat::new(0., a.x, a.y, a.z);
    let quadratic = dt * (q.conjugate() * dt);
    Quat::new(
        linear.w + quadratic.w,
        linear.x + quadratic.x,
        linear.y + quadratic.y,
        linear.z + quadratic.z,
    )
}

impl RoverSystem {
    /// The rover in `system`, whose bodies from `first` on are the rover
    /// bodies, the first `parts` of them `ChBodyAuxRef` parts.
    pub(crate) fn new(
        system: System,
        first: usize,
        shapes: RoverParts,
        parts: usize,
        speed_motors: bool,
    ) -> RoverSystem {
        RoverSystem {
            system,
            shapes,
            train: Train::default(),
            couplings: Couplings::default(),
            first,
            parts,
            speed_motors,
            drives: Vec::new(),
            angles: Vec::new(),
            previous: vec![(Vec3::ZERO, Quat::new(0., 0., 0., 0.)); parts],
            held: None,
            contacted: false,
        }
    }

    /// Appends a joint and returns its index.
    pub fn push(&mut self, joint: Option<Joint>) -> Option<usize> {
        self.system.joints.push(joint?);
        Some(self.system.joints.len() - 1)
    }

    /// `ChLinkLockRevolute` between rover bodies `a` and `b` at the world frame `frame`.
    pub fn revolute(&mut self, a: usize, b: usize, frame: Frame) -> Option<usize> {
        let (a, b) = (self.first + a, self.first + b);
        let joint = Joint::lock_revolute(a, b, frame, self.system.bodies());
        self.push(joint)
    }

    /// `ChLinkUniversal` between rover bodies `a` and `b` at the world frame
    /// `frame`: free about its X axis on `a` and its Y axis on `b`.
    pub fn universal(&mut self, a: usize, b: usize, frame: Frame) -> Option<usize> {
        let joint = Joint::universal(
            self.first + a,
            self.first + b,
            frame.position,
            frame.rotation.rotate(Vec3::X),
            frame.rotation.rotate(Vec3::Y),
            self.system.bodies(),
        );
        self.push(joint)
    }

    /// `ChLinkMotorRotationAngle` with a `ChFunctionConst` between rover
    /// bodies `a` (C++ body 1) and `b` at the world frame `frame`, following
    /// the command slot `source`. Returns its index among the angle motors.
    pub(crate) fn angle_motor(
        &mut self,
        a: usize,
        b: usize,
        frame: Frame,
        source: Angle,
    ) -> Option<usize> {
        let (a, b) = (self.first + a, self.first + b);
        let axis = frame.rotation.rotate(Vec3::Z);
        let bodies = self.system.bodies();
        let gauge = MotorGauge::new(a, b, frame, bodies)?;
        let drive = Drive::angular_constant(a, b, axis, MAX_MOTOR_ANGLE, bodies)?;
        self.push(Joint::lock_revolute(a, b, frame, bodies))?;
        let drive = self.push(Some(Joint::Drive(drive)))?;
        self.angles.push(AngleMotor {
            drive,
            source,
            gauge,
        });
        Some(self.angles.len() - 1)
    }

    /// `ChLinkLock::Lock` of the revolute joint `joint`: with `locked` the joint
    /// keeps its current angle, else it turns about its Z axis again. As
    /// `RebuildLink` does, the marker on the second body moves to the marker on
    /// the first one, so an error of the joint before the call stays. The change
    /// updates the system (`ForceUpdate`, `ChLinkLock.cpp:1935`), so the next step
    /// has no late motor angle. False for a joint that is not a revolute lock.
    pub fn lock(&mut self, joint: usize, locked: bool) -> bool {
        let bodies = self.system.bodies();
        let Some(&Joint::Anchored {
            a,
            b,
            local_a,
            rotation,
            ..
        }) = self.system.joints.get(joint)
        else {
            return false;
        };
        let (Rotation::LockRevolute { marker_a, .. } | Rotation::LockFixed { marker_a, .. }) =
            rotation
        else {
            return false;
        };
        let (Some(first), Some(second)) = (bodies.get(a), bodies.get(b)) else {
            return false;
        };
        let marker = second.frame().inverse() * (first.frame() * Frame::new(local_a, marker_a));
        let marker_b = marker.rotation;
        self.system.joints[joint] = Joint::Anchored {
            a,
            b,
            local_a,
            local_b: marker.position,
            rotation: if locked {
                Rotation::LockFixed { marker_a, marker_b }
            } else {
                Rotation::LockRevolute { marker_a, marker_b }
            },
        };
        self.held = None;
        true
    }

    /// Indices of the bodies behind the parts, the steering rods of a Viper.
    pub fn rods(&self) -> std::ops::Range<usize> {
        self.parts..self.parts + if self.parts == 17 { 4 } else { 0 }
    }

    /// The drive of a wheel between `rotor` (C++ body 1) and `wheel` at the
    /// world frame `frame`: a speed motor under a speed driver, else a
    /// revolute lock. Returns the drive index.
    pub fn drive(&mut self, rotor: usize, wheel: usize, frame: Frame) -> Option<usize> {
        let (rotor, wheel) = (self.first + rotor, self.first + wheel);
        let bodies = self.system.bodies();
        let gauge = MotorGauge::new(rotor, wheel, frame, bodies)?;
        let joint = if self.speed_motors {
            Joint::rotation_speed(rotor, wheel, frame, 0., 0., bodies)
        } else {
            Joint::lock_revolute(rotor, wheel, frame, bodies)
        };
        let joint = self.push(joint)?;
        self.drives.push(DriveMotor { joint, gauge });
        Some(self.drives.len() - 1)
    }

    /// Adds the drive shafts of the drives in drive order, as `Initialize`
    /// does after the joints, each coupled to its wheel about `axis`.
    pub fn shafts(&mut self, axis: Vec3) -> Option<()> {
        for drive in self.drives.clone() {
            self.train.shafts.push(Shaft {
                inertia: SHAFT_INERTIA,
                ..Shaft::default()
            });
            let link = Coupling::Rotation {
                shaft: self.train.shafts.len() - 1,
                body: drive.gauge.bodies.1,
                axis,
            };
            self.couplings.add(link, &self.system, &self.train)?;
        }
        Some(())
    }

    /// `Update` and `DoStepDynamics(step)`. The angle motors take the new
    /// angles in this step, as `ChLinkMotorRotationAngle` documents (the
    /// angle is `f(t)`); with `late` they take them one step late without
    /// contacts, as compiled (see the comment in the body). Rejects a step
    /// that is not positive and finite, a command that the motors do not
    /// take (an angle beyond [`MAX_MOTOR_ANGLE`]) or a failed solve, and
    /// keeps the state, `control` included.
    pub fn step(
        &mut self,
        control: &mut RoverControl,
        step: f64,
        late: bool,
    ) -> Option<RoverCommand> {
        if !(step.is_finite() && step > 0.) {
            return None;
        }
        let mut next = control.clone();
        let command = next.update(self.system.time(), &self.shaft_speeds())?;
        let mut system = self.system.clone();
        let mut train = self.train.clone();
        let mut couplings = self.couplings.clone();
        // ChLinkMotorRotationAngle takes its position residual from the
        // last Update. DoStepDynamics updates afresh on the first step and
        // when this step or the last one has NSC contacts
        // (ChSystem.cpp:1660-1672); otherwise the residual is that of the
        // end of the last step, which holds the angles of the last command.
        // A ChFunctionConst has no rate, so the new angles act one step late.
        // The header of ChLinkMotorRotationAngle imposes the angle f(t), so
        // the new angles act at once unless `late` asks for the compiled one.
        // Contacts of a ChSystemSMC do not refresh it.
        let contacted =
            system.smc().is_none() && system.contacts().is_ok_and(|hits| !hits.is_empty());
        let (steer, lift) = match self.held {
            Some(held) if late && !contacted && !self.contacted => held,
            _ => (command.steer, command.lift),
        };
        for motor in &self.angles {
            let (held, commanded) = match motor.source {
                Angle::Steer(i) => (steer[i], command.steer[i]),
                Angle::Lift(i) => (lift[i], command.lift[i]),
            };
            let set = match system.joints.get_mut(motor.drive) {
                Some(Joint::Drive(d)) => d.set_steering(-held / MAX_MOTOR_ANGLE),
                _ => false,
            };
            if !set || commanded.abs() > MAX_MOTOR_ANGLE {
                return None;
            }
        }
        for (i, drive) in self.drives.iter().enumerate() {
            if let Some(speed) = command.drive.get(i) {
                let joint = system.joints.get_mut(drive.joint)?;
                if !joint.set_rotation_speed(speed[0]) {
                    return None;
                }
            }
            if let (Some(shaft), Some(&load)) = (train.shafts.get_mut(i), command.shaft_load.get(i))
            {
                shaft.torque = load;
            }
        }
        couplings.step(&mut system, &mut train, step).ok()?;
        let mut drives = self.drives.clone();
        for gauge in drives.iter_mut().map(|d| &mut d.gauge) {
            gauge.angle = gauge.counted(system.bodies())?;
        }
        let mut angles = self.angles.clone();
        for gauge in angles.iter_mut().map(|m| &mut m.gauge) {
            gauge.angle = gauge.counted(system.bodies())?;
        }
        let parts = self
            .system
            .bodies()
            .get(self.first..self.first + self.parts)?;
        self.previous = parts.iter().map(|b| (b.acceleration, qddot(b))).collect();
        self.held = Some((command.steer, command.lift));
        self.contacted = contacted;
        self.system = system;
        self.train = train;
        self.couplings = couplings;
        self.drives = drives;
        self.angles = angles;
        *control = next;
        Some(command)
    }

    /// Pose and motion of the reference frame of rover body `index`. The
    /// accelerations are those of the last step; with `compiled` those of
    /// the step before for a part, as compiled: `ChBodyAuxRef::Update`
    /// composes the reference frame in `StateScatter`, before
    /// `StateScatterAcceleration` stores the new center of mass acceleration
    /// (`ChTimestepperImplicit.cpp:594-595`).
    pub fn motion(&self, index: usize, compiled: bool) -> Option<MovingFrame> {
        let body = self.system.body(self.first + index)?;
        let mut motion = body.reference_moving_frame();
        if compiled && index < self.parts {
            let (a, qdd) = *self.previous.get(index)?;
            // ChFrameMoving::TransformLocalToParent with the stale second
            // derivatives and the current pose and first derivatives.
            let q = body.orientation;
            let w = q.conjugate().rotate(body.angular_velocity) * 0.5;
            let qdt = q * Quat::new(0., w.x, w.y, w.z);
            let r = body.reference_to_com.position;
            let p = Quat::new(0., r.x, r.y, r.z);
            motion.acceleration = a
                + (qdd * p * q.conjugate()).vector() * 2.
                + (qdt * p * qdt.conjugate()).vector() * 2.;
            let q_ref = q * body.reference_to_com.rotation;
            let qdd_ref = qdd * body.reference_to_com.rotation;
            motion.angular_acceleration = (qdd_ref * q_ref.conjugate()).vector() * 2.;
        }
        Some(motion)
    }

    /// `ChShaft::GetPosDt` of each drive shaft in rad/s.
    pub fn shaft_speeds(&self) -> Vec<f64> {
        self.train.shafts.iter().map(|s| s.speed).collect()
    }

    /// `ChShaft::GetAppliedLoad` of drive shaft `i` in N m.
    pub fn shaft_load(&self, i: usize) -> Option<f64> {
        self.train.shafts.get(i).map(|s| s.torque)
    }

    /// Contact force in world axes and torque in center of mass axes on
    /// rover body `index`, zero without contacts.
    pub fn contact(&self, index: usize) -> (Vec3, Vec3) {
        self.system
            .contact_load(self.first + index)
            .map_or((Vec3::ZERO, Vec3::ZERO), |c| (c.force, c.torque))
    }

    /// `ChSystem::GetBodyAppliedForce` (world axes) and
    /// `GetBodyAppliedTorque` (center of mass axes) of rover body `index`.
    pub fn applied(&self, index: usize) -> Option<(Vec3, Vec3)> {
        self.system
            .applied_load(self.first + index)
            .map(|a| (a.force, a.torque))
    }

    /// `GetMotorTorque` of drive `i` in N m after the last step; zero under
    /// DC motor control and before the first step, as the C++ reports then.
    pub fn traction_torque(&self, i: usize) -> f64 {
        let Some(drive) = self.drives.get(i).filter(|_| self.speed_motors) else {
            return 0.;
        };
        let joint = self.system.joints.get(drive.joint);
        joint
            .zip(self.system.link_reaction(drive.joint))
            .and_then(|(j, r)| j.rotation_speed_torque(&r, self.system.bodies()))
            .unwrap_or(0.)
    }

    /// `GetMotorAngle` and `GetMotorAngleDt` of drive `i`; `None` under DC
    /// motor control, where the C++ drive motor pointer is empty.
    pub fn drive_motor(&self, i: usize) -> Option<(f64, f64)> {
        let gauge = self.drives.get(i).filter(|_| self.speed_motors)?.gauge;
        Some((gauge.angle, gauge.rate(self.system.bodies())?))
    }

    /// `GetMotorAngle` and `GetMotorAngleDt` of angle motor `k`.
    pub fn angle_motor_state(&self, k: usize) -> Option<(f64, f64)> {
        let gauge = self.angles.get(k)?.gauge;
        Some((gauge.angle, gauge.rate(self.system.bodies())?))
    }
}
