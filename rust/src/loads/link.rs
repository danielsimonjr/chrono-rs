//! Persistent loads tied to a guide joint, a linear motor or a body mesh. All
//! are evaluated once per step, from the state at its start.
//!
//! * [LinkLoad::Slide] is the `ForceZ` (ChLinkForce) and `LimitZ` cushion
//!   (ChLinkLimit) of a `ChLinkLockPrismatic`. The coordinate is the slider
//!   marker travel along the guide axis in metres. Hard stops belong to the
//!   joint; see `System::set_prismatic_limits`. The force acts at the slider
//!   marker with equal and opposite forces, as `ChLinkMarkers::IntLoadResidual_F`.
//! * [LinkLoad::MotorForce] is `ChLinkMotorLinearForce`: a force of
//!   `modulation(t)` newtons along the guide axis. The guide joint is separate.
//! * [LinkLoad::MotorTorque] is `ChLinkMotorRotationTorque`: a torque of `modulation(t)` N m about the motor axis.
//!   The spindle joint is separate.
//! * [LinkLoad::MotorSpeed] is the speed function of a `ChLinkMotorRotationSpeed` or `ChLinkMotorLinearSpeed`: no load,
//!   but the speed that the joint takes for each step. [LinkLoad::MotorAngle] is the angle function of a
//!   `ChLinkMotorRotationAngle` in the same way.
//! * [LinkLoad::Mesh] is `ChLoadBodyMesh`: a triangle mesh fixed to a body,
//!   with one absolute force per loaded vertex.
//!
//! The C++ call `Initialize(slider, guide, frame)` maps to the guide as joint body A and the slider as body B.

use super::Modulation;
use crate::{
    archive::{Reader, Writer},
    joints::Joint,
    links::{LinkForce, LinkLimit},
    math::Vec3,
    physics::{Body, System},
    shaft::MotorFunction,
};

// A system holds a handful of these loads, so boxing the largest variant would only add indirection.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum LinkLoad {
    /// Spring-damper-actuator and cushion on the travel of a prismatic joint.
    Slide {
        /// Index of the `Joint::Prismatic` or `Joint::LimitedPrismatic`.
        joint: usize,
        force: LinkForce,
        limit: LinkLimit,
    },
    /// Axial force of a linear motor.
    MotorForce {
        guide: usize,
        slider: usize,
        /// Unit axis in the guide frame.
        axis: Vec3,
        /// Application point in the slider frame, in metres.
        point: Vec3,
        /// Force in newtons as a function of time in seconds.
        modulation: Modulation,
    },
    /// Torque of a rotation motor.
    MotorTorque {
        /// C++ body 1, which takes the torque, and body 2, which takes the opposite one.
        bodies: [usize; 2],
        /// Unit axis in the frame of body 2.
        axis: Vec3,
        /// Torque in newton-metres as a function of time in seconds.
        modulation: Modulation,
    },
    /// Speed of a motor joint, in rad/s or m/s as a function of time in seconds.
    MotorSpeed {
        joint: usize,
        modulation: Modulation,
    },
    /// Angle of a [Joint::rotation_speed], in rad: a constant, a ramp or a sine of the time in seconds.
    MotorAngle {
        joint: usize,
        modulation: Modulation,
    },
    /// Mesh fixed to a body. `forces` holds (vertex, absolute force in N) pairs.
    Mesh {
        body: usize,
        /// Vertices in the body frame, in metres.
        vertices: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
        forces: Vec<(usize, Vec3)>,
    },
}

fn slide(joint: &Joint) -> Option<(usize, usize, Vec3, Vec3, Vec3)> {
    match *joint {
        Joint::Prismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            ..
        }
        | Joint::LimitedPrismatic {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            ..
        } => Some((a, b, local_a, local_b, axis_a)),
        _ => None,
    }
}

fn usable(bodies: &[Body], id: usize) -> bool {
    bodies
        .get(id)
        .is_some_and(|b| b.position.is_finite() && b.orientation.norm().is_normal())
}

fn pair(bodies: &[Body], guide: usize, slider: usize) -> Option<()> {
    (guide != slider
        && usable(bodies, guide)
        && usable(bodies, slider)
        && !(bodies[guide].fixed && bodies[slider].fixed))
        .then_some(())
}

fn point_velocity(body: &Body, point: Vec3) -> Vec3 {
    if body.fixed {
        Vec3::ZERO
    } else {
        body.velocity + body.angular_velocity.cross(point - body.position)
    }
}

impl LinkLoad {
    /// The joint that the load reads.
    pub(crate) fn joint(&self) -> Option<usize> {
        match self {
            Self::Slide { joint, .. }
            | Self::MotorSpeed { joint, .. }
            | Self::MotorAngle { joint, .. } => Some(*joint),
            _ => None,
        }
    }

    /// Whether the load acts on this body.
    pub(crate) fn uses_body(&self, id: usize, joints: &[Joint]) -> bool {
        match self {
            Self::Slide { joint, .. }
            | Self::MotorSpeed { joint, .. }
            | Self::MotorAngle { joint, .. } => {
                joints.get(*joint).is_some_and(|j| j.bodies().contains(&id))
            }
            Self::MotorTorque { bodies, .. } => bodies.contains(&id),
            Self::MotorForce { guide, slider, .. } => [*guide, *slider].contains(&id),
            Self::Mesh { body, .. } => *body == id,
        }
    }

    /// Check body references, the guide joint and every stored number.
    pub fn valid(&self, joints: &[Joint], bodies: &[Body]) -> bool {
        match self {
            Self::Slide { joint, .. } => {
                joints
                    .get(*joint)
                    .and_then(slide)
                    .is_some_and(|(a, b, la, lb, axis)| {
                        pair(bodies, a, b).is_some()
                            && la.is_finite()
                            && lb.is_finite()
                            && axis.norm().is_normal()
                    })
            }
            Self::MotorForce {
                guide,
                slider,
                axis,
                point,
                modulation,
            } => {
                pair(bodies, *guide, *slider).is_some()
                    && point.is_finite()
                    && axis.is_finite()
                    && (axis.norm() - 1.).abs() <= 1e-10
                    && modulation.value(0.).is_some()
            }
            Self::MotorTorque {
                bodies: [first, second],
                axis,
                modulation,
            } => {
                pair(bodies, *first, *second).is_some()
                    && axis.is_finite()
                    && (axis.norm() - 1.).abs() <= 1e-10
                    && modulation.value(0.).is_some()
            }
            Self::MotorSpeed { joint, modulation } => {
                matches!(
                    joints.get(*joint),
                    Some(Joint::RotationSpeed(_) | Joint::MotionImposed(_))
                ) && modulation.value(0.).is_some()
            }
            Self::MotorAngle { joint, modulation } => {
                matches!(joints.get(*joint), Some(Joint::RotationSpeed(_)))
                    && angle(*modulation, 0.).is_some()
            }
            Self::Mesh {
                body,
                vertices,
                triangles,
                forces,
            } => {
                usable(bodies, *body)
                    && vertices.iter().all(|v| v.is_finite())
                    && triangles.iter().flatten().all(|&i| i < vertices.len())
                    && forces
                        .iter()
                        .all(|(i, f)| *i < vertices.len() && f.is_finite())
            }
        }
    }

    /// Add the load to the bodies for a step that starts at `time` seconds.
    pub(crate) fn apply(&self, joints: &[Joint], bodies: &mut [Body], time: f64) -> Option<()> {
        let (guide, slider, axis, point, total) = match self {
            Self::Slide {
                joint,
                force,
                limit,
            } => {
                let (a, b, local_a, local_b, axis_a) = slide(joints.get(*joint)?)?;
                pair(bodies, a, b)?;
                let axis = bodies[a].direction_to_world(axis_a.normalized());
                let p2 = bodies[a].point_to_world(local_a);
                let p1 = bodies[b].point_to_world(local_b);
                let d = p1 - p2;
                let spin = if bodies[a].fixed {
                    Vec3::ZERO
                } else {
                    bodies[a].angular_velocity
                };
                // Rate of the coordinate in the rotating guide marker frame.
                let rate = axis.dot(
                    point_velocity(&bodies[b], p1) - point_velocity(&bodies[a], p2) - spin.cross(d),
                );
                let x = axis.dot(d);
                let mut total = force.force_torque(x, rate, time)?;
                if limit.is_active() {
                    total += limit.force_torque(x, rate)?;
                }
                (a, b, axis, p1, total)
            }
            Self::MotorForce {
                guide,
                slider,
                axis,
                point,
                modulation,
            } => {
                pair(bodies, *guide, *slider)?;
                let axis = bodies[*guide].direction_to_world(*axis);
                let p1 = bodies[*slider].point_to_world(*point);
                (*guide, *slider, axis, p1, modulation.value(time)?)
            }
            Self::MotorTorque {
                bodies: [first, second],
                axis,
                modulation,
            } => {
                pair(bodies, *first, *second)?;
                let torque = bodies[*second].direction_to_world(*axis) * modulation.value(time)?;
                if !torque.is_finite() {
                    return None;
                }
                for (id, torque) in [(*first, torque), (*second, -torque)] {
                    if !bodies[id].fixed {
                        bodies[id].apply_torque(torque);
                    }
                }
                return Some(());
            }
            // [follow_laws] gave the joint its speed or angle at the end of the last step.
            Self::MotorSpeed { modulation, .. } => return modulation.value(time).map(|_| ()),
            Self::MotorAngle { modulation, .. } => return angle(*modulation, time).map(|_| ()),
            Self::Mesh {
                body,
                vertices,
                forces,
                ..
            } => {
                if !usable(bodies, *body) {
                    return None;
                }
                for &(i, force) in forces {
                    let at = bodies[*body].point_to_world(*vertices.get(i)?);
                    if !bodies[*body].fixed {
                        bodies[*body].apply_force_at(force, at);
                    }
                }
                return Some(());
            }
        };
        let load = axis * total;
        if !load.is_finite() {
            return None;
        }
        if !bodies[slider].fixed {
            bodies[slider].apply_force_at(load, point);
        }
        if !bodies[guide].fixed {
            bodies[guide].apply_force_at(-load, point);
        }
        Some(())
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        match self {
            Self::Slide {
                joint,
                force,
                limit,
            } => {
                w.u8(0)?;
                w.usize(*joint)?;
                force.write(w)?;
                limit.write(w)
            }
            Self::MotorForce {
                guide,
                slider,
                axis,
                point,
                modulation,
            } => {
                w.u8(1)?;
                w.usize(*guide)?;
                w.usize(*slider)?;
                w.vec3(*axis)?;
                w.vec3(*point)?;
                modulation.write(w)
            }
            Self::MotorTorque {
                bodies: [first, second],
                axis,
                modulation,
            } => {
                w.u8(3)?;
                w.usize(*first)?;
                w.usize(*second)?;
                w.vec3(*axis)?;
                modulation.write(w)
            }
            Self::MotorSpeed { joint, modulation } => {
                w.u8(4)?;
                w.usize(*joint)?;
                modulation.write(w)
            }
            Self::MotorAngle { joint, modulation } => {
                w.u8(5)?;
                w.usize(*joint)?;
                modulation.write(w)
            }
            Self::Mesh {
                body,
                vertices,
                triangles,
                forces,
            } => {
                w.u8(2)?;
                w.usize(*body)?;
                w.usize(vertices.len())?;
                for v in vertices {
                    w.vec3(*v)?;
                }
                w.usize(triangles.len())?;
                for t in triangles {
                    for &i in t {
                        w.usize(i)?;
                    }
                }
                w.usize(forces.len())?;
                for &(i, f) in forces {
                    w.usize(i)?;
                    w.vec3(f)?;
                }
                Some(())
            }
        }
    }

    pub(crate) fn read(r: &mut Reader<'_>, joints: &[Joint], bodies: &[Body]) -> Option<Self> {
        let load = match r.u8()? {
            0 => Self::Slide {
                joint: r.usize()?,
                force: LinkForce::read(r)?,
                limit: LinkLimit::read(r)?,
            },
            1 => Self::MotorForce {
                guide: r.usize()?,
                slider: r.usize()?,
                axis: r.vec3()?,
                point: r.vec3()?,
                modulation: Modulation::read(r)?,
            },
            2 => {
                let body = r.usize()?;
                let mut vertices = Vec::new();
                for _ in 0..r.count(24)? {
                    vertices.push(r.vec3()?);
                }
                let mut triangles = Vec::new();
                for _ in 0..r.count(12)? {
                    triangles.push([r.usize()?, r.usize()?, r.usize()?]);
                }
                let mut forces = Vec::new();
                for _ in 0..r.count(28)? {
                    forces.push((r.usize()?, r.vec3()?));
                }
                Self::Mesh {
                    body,
                    vertices,
                    triangles,
                    forces,
                }
            }
            3 => Self::MotorTorque {
                bodies: [r.usize()?, r.usize()?],
                axis: r.vec3()?,
                modulation: Modulation::read(r)?,
            },
            4 => Self::MotorSpeed {
                joint: r.usize()?,
                modulation: Modulation::read(r)?,
            },
            5 => Self::MotorAngle {
                joint: r.usize()?,
                modulation: Modulation::read(r)?,
            },
            _ => return None,
        };
        load.valid(joints, bodies).then_some(load)
    }

    // The smallest record is a constant speed: tag, joint, kind and value.
    pub(crate) const MIN_BYTES: usize = 1 + 4 + 1 + 8;
}

impl Modulation {
    /// The function of a position motor, which needs its derivative: a constant, a ramp or a sine.
    pub(crate) fn motor_function(self) -> Option<MotorFunction> {
        Some(match self {
            Self::Constant(value) => MotorFunction::Constant(value),
            Self::Ramp { intercept, slope } => MotorFunction::Ramp { intercept, slope },
            Self::Sine {
                amplitude,
                frequency_hz,
                phase,
                shift,
            } => MotorFunction::Sine {
                amplitude,
                frequency_hz,
                phase,
                shift,
            },
            Self::SineStep { .. } => return None,
        })
    }
}

/// Value and derivative of the function of an angle motor.
fn angle(law: Modulation, time: f64) -> Option<[f64; 2]> {
    let [value, rate] = law.motor_function()?.sample(time)?;
    (value.is_finite() && rate.is_finite()).then_some([value, rate])
}

/// Give the motors with a [LinkLoad::MotorSpeed] or a [LinkLoad::MotorAngle] their speed and angle for the step that
/// starts at `time` seconds. A motor whose law has no finite value then keeps them, and the step refuses the load.
pub(crate) fn follow_laws(loads: &[LinkLoad], joints: &mut [Joint], time: f64) {
    for load in loads {
        match load {
            LinkLoad::MotorSpeed { joint, modulation } => {
                if let (Some(joint), Some(speed)) = (joints.get_mut(*joint), modulation.value(time))
                {
                    let _ = joint.set_rotation_speed(speed) || joint.set_z_speed(speed, time);
                }
            }
            LinkLoad::MotorAngle { joint, modulation } => {
                if let (Some(joint), Some([value, rate])) =
                    (joints.get_mut(*joint), angle(*modulation, time))
                {
                    joint.set_rotation_angle(value, rate);
                }
            }
            _ => {}
        }
    }
}

/// [follow_laws] at the time `new` for a clock that jumps from `old`. The position that a speed motor along Z has reached
/// at `old` holds at `new`.
pub(crate) fn move_clock(loads: &[LinkLoad], joints: &mut [Joint], [old, new]: [f64; 2]) {
    for load in loads {
        if let LinkLoad::MotorSpeed { joint, .. } = load {
            if let Some(joint) = joints.get_mut(*joint) {
                joint.set_z_speed(0., old);
            }
        }
    }
    follow_laws(loads, joints, new);
}

impl System {
    /// ChLinkMotorRotationTorque: `modulation(t)` N m about the world direction `axis`, which follows the body
    /// `second` (C++ body 2). The torque acts on `first` and its opposite on `second`. Add the spindle as a joint.
    pub fn add_rotation_motor_torque(
        &mut self,
        first: usize,
        second: usize,
        axis: Vec3,
        modulation: Modulation,
    ) -> Option<usize> {
        if !axis.is_finite() || axis.norm() < f64::MIN_POSITIVE {
            return None;
        }
        let axis = self
            .bodies()
            .get(second)?
            .direction_to_local(axis.normalized());
        self.add_link_load(LinkLoad::MotorTorque {
            bodies: [first, second],
            axis,
            modulation,
        })
    }

    /// The speed function of the motor joint `joint`: a [Joint::rotation_speed], or a [Joint::motion_imposed] that
    /// moves along Z as ChLinkMotorLinearSpeed. The joint takes the value at the start of each step.
    pub fn add_motor_speed(&mut self, joint: usize, modulation: Modulation) -> Option<usize> {
        let id = self.add_link_load(LinkLoad::MotorSpeed { joint, modulation })?;
        let time = self.time();
        follow_laws(&self.link_loads[id..], &mut self.joints, time);
        Some(id)
    }

    /// The function of the ChLinkMotorRotationAngle `joint`, a [Joint::rotation_speed]: a constant, a ramp or a sine. The
    /// joint takes the angle and its rate at the start of each step.
    pub fn add_motor_angle(&mut self, joint: usize, modulation: Modulation) -> Option<usize> {
        let id = self.add_link_load(LinkLoad::MotorAngle { joint, modulation })?;
        let time = self.time();
        follow_laws(&self.link_loads[id..], &mut self.joints, time);
        Some(id)
    }

    /// Change the function of [Self::add_rotation_motor_torque], [Self::add_motor_speed] or [Self::add_motor_angle].
    /// False, changing nothing, for another load or a function without a value at time zero or now.
    pub fn set_motor_load(&mut self, id: usize, law: Modulation) -> bool {
        let time = self.time();
        let is_angle = matches!(self.link_loads.get(id), Some(LinkLoad::MotorAngle { .. }));
        let holds = |t| law.value(t).is_some() && (!is_angle || angle(law, t).is_some());
        if !holds(0.) || !holds(time) {
            return false;
        }
        match self.link_loads.get_mut(id) {
            Some(
                LinkLoad::MotorTorque { modulation, .. }
                | LinkLoad::MotorSpeed { modulation, .. }
                | LinkLoad::MotorAngle { modulation, .. },
            ) => *modulation = law,
            _ => return false,
        }
        follow_laws(&self.link_loads[id..=id], &mut self.joints, time);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Frame, Quat};

    fn world() -> System {
        let mut system = System::new(Vec3::ZERO);
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        system.add_body(ground);
        let mut rotor = Body::new(2., Vec3::X).unwrap();
        rotor.inertia = Vec3::new(0.3, 0.4, 0.5);
        system.add_body(rotor);
        system
    }

    fn sine() -> Modulation {
        Modulation::Sine {
            amplitude: 0.3,
            frequency_hz: 2.,
            phase: 0.1,
            shift: 0.2,
        }
    }

    /// A world with a motor of every kind on the rotor's axis, driven by `law`: angle, speed, torque, linear speed.
    fn motors(law: Modulation) -> Vec<System> {
        let frame = Frame::new(Vec3::X, Quat::IDENTITY);
        let rest = [MotorFunction::Constant(0.); 3];
        let order = crate::rotation::AngleSequence::CardanXyz;
        (0..4)
            .map(|kind| {
                let mut w = world();
                let bodies = w.bodies();
                let joint = match kind {
                    0 | 1 => Joint::rotation_speed(1, 0, frame, 0., 0., bodies),
                    2 => Joint::lock_revolute(1, 0, frame, bodies),
                    _ => Joint::motion_imposed(1, 0, frame, frame, rest, rest, order, bodies),
                };
                w.joints.push(joint.unwrap());
                let id = match kind {
                    0 => w.add_motor_angle(0, law),
                    2 => w.add_rotation_motor_torque(1, 0, Vec3::Z, law),
                    _ => w.add_motor_speed(0, law),
                };
                assert_eq!(id, Some(0));
                w
            })
            .collect()
    }

    fn turn(w: &System) -> f64 {
        let q = w.bodies()[1].frame().rotation;
        2. * q.z.atan2(q.w)
    }

    #[test]
    fn motors_follow_their_functions() {
        let mut worlds = motors(Modulation::Ramp {
            intercept: 0.1,
            slope: 2.,
        });
        let dt = 1e-3;
        for w in &mut worlds {
            (0..100).for_each(|_| w.step(dt).unwrap());
        }
        // The step ends at the angle of its end and holds the speed of its start, 0.1 + 2 t from t = 0 to 0.099 s.
        // Largest measured error 1.1e-16.
        assert!((turn(&worlds[0]) - 0.3).abs() < 1e-15);
        let travel = 0.1 * 0.1 + 2. * dt * dt * 4950.;
        assert!((turn(&worlds[1]) - travel).abs() < 1e-15);
        assert!((worlds[3].bodies()[1].position.z - travel).abs() < 1e-15);
        // Torque over the moment of inertia gives the speed.
        let speed = worlds[2].bodies()[1].angular_velocity.z;
        assert!((speed - travel / 0.5).abs() < 1e-15);
        // Body 2 takes the opposite torque.
        let mut free = motors(Modulation::Constant(0.4)).remove(2);
        free.body_mut(0).unwrap().fixed = false;
        free.step(dt).unwrap();
        let spin = |b: &Body| {
            let turn = b.inertia.z * b.angular_velocity.z;
            turn + b.mass() * b.position.cross(b.velocity).z
        };
        let [first, second] = [0, 1].map(|i| spin(&free.bodies()[i]));
        assert!(second > 1e-4 && (first + second).abs() < 1e-15);
    }

    #[test]
    fn motors_follow_a_clock_that_is_set() {
        // The speed motors keep their angle and position in a variable of their own, so a new clock changes only the
        // speed.
        let dt = 1e-3;
        for (kind, mut w) in motors(Modulation::Ramp {
            intercept: 0.,
            slope: 0.1,
        })
        .into_iter()
        .enumerate()
        .filter(|&(kind, _)| kind != 2)
        {
            let place = |w: &System| turn(w) + w.bodies()[1].position.z;
            (0..10).for_each(|_| w.step(dt).unwrap());
            let before = place(&w);
            assert!(!w.set_time(f64::NAN));
            assert!(w.set_time(0.05));
            // The angle motor comes to the angle of its function, the others go on with 0.1 * 0.05.
            let steps = [20, 1][kind.min(1)];
            (0..steps).for_each(|_| w.step(dt).unwrap());
            let expected = [0.1 * 0.07, before + 0.005 * dt][kind.min(1)];
            let error = (place(&w) - expected).abs();
            assert!(error < 1e-14, "{kind}: {error}");
        }
    }

    #[test]
    fn motors_go_on_from_a_checkpoint() {
        for mut w in motors(sine()) {
            (0..7).for_each(|_| w.step(1e-2).unwrap());
            let mut copy = System::from_checkpoint(&w.checkpoint().unwrap()).unwrap();
            for w in [&mut w, &mut copy] {
                (0..7).for_each(|_| w.step(1e-2).unwrap());
            }
            assert_eq!(w.bodies()[1].frame(), copy.bodies()[1].frame());
        }
    }

    #[test]
    fn refused_motor_functions_change_nothing() {
        let step = Modulation::SineStep {
            start: 0.,
            end: 1.,
            from: 0.,
            to: 1.,
        };
        for (kind, mut w) in motors(sine()).into_iter().enumerate() {
            let before = (w.joints.clone(), w.link_loads.clone());
            assert!(!w.set_motor_load(0, Modulation::Constant(f64::NAN)));
            assert!(!w.set_motor_load(1, Modulation::Constant(1.)));
            assert!(w.add_motor_speed(7, sine()).is_none());
            assert!(w.add_motor_angle(7, sine()).is_none());
            assert!(w.add_rotation_motor_torque(1, 9, Vec3::Z, sine()).is_none());
            assert!(w.add_rotation_motor_torque(1, 1, Vec3::Z, sine()).is_none());
            assert!(w
                .add_rotation_motor_torque(1, 0, Vec3::ZERO, sine())
                .is_none());
            if kind == 0 {
                assert!(!w.set_motor_load(0, step));
                assert!(w.add_motor_angle(0, step).is_none());
            }
            assert_eq!((w.joints.clone(), w.link_loads.clone()), before);
            // A joint with a motor function cannot be taken away under it.
            if kind != 2 {
                assert!(!w.remove_joint(0));
            }
        }
    }
}
