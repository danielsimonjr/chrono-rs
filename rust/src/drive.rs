//! Velocity constraints following ChLinkMotorRotationSpeed,
//! ChLinkMotorLinearSpeed, ChLinkLockBrake, ChLinkLockGear and ChLinkMateRackPinion.
//! A drive contributes one scalar equation. Add a revolute or prismatic
//! joint separately to constrain the remaining degrees of freedom.

use crate::{
    math::{Frame, Vec3},
    physics::Body,
    solver::Constraint,
};

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Rotation,
    Brake {
        max_torque: f64,
        modulation: f64,
        can_lock: bool,
    },
    Linear {
        local_b: Vec3,
    },
    Steering {
        neutral: Vec3,
        travel: f64,
        input: f64,
    },
    Gear {
        axis_b: Vec3,
        ratio: f64,
    },
    RackPinion {
        axis_b: Vec3,
        radius: f64,
        pressure: f64,
        helix: f64,
    },
}

/// Commanded state of a brake on a revolute joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BrakeState {
    pub modulation: f64,
    /// Commanded sliding torque magnitude in N·m.
    pub capacity: f64,
    /// A locked brake may exert more than the sliding torque.
    pub locked: bool,
}

/// Steering rack motion along the steering frame's positive Y axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteeringState {
    /// Driver command in [-1, 1].
    pub input: f64,
    /// Commanded displacement from neutral in metres.
    pub target: f64,
    /// Actual displacement from neutral in metres.
    pub displacement: f64,
    /// Rack speed relative to the chassis in m/s.
    pub velocity: f64,
}

/// Motor axes follow body A. Gear axes follow their respective bodies.
/// Speeds and impulse bounds are enforced at the velocity level only.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drive {
    a: usize,
    b: usize,
    axis_a: Vec3,
    speed: f64,
    limit: Option<f64>,
    kind: Kind,
}

fn frames(a: usize, b: usize, bodies: &[Body]) -> Option<(Frame, Frame)> {
    let (first, second) = (bodies.get(a)?, bodies.get(b)?);
    if a == b
        || (first.fixed && second.fixed)
        || [first, second].iter().any(|body| {
            !body.position.is_finite()
                || !body.orientation.is_finite()
                || body.orientation.norm() < f64::MIN_POSITIVE
        })
    {
        return None;
    }
    Some((first.frame(), second.frame()))
}

fn local_axis(frame: Frame, axis: Vec3) -> Option<Vec3> {
    (axis.is_finite() && axis.norm() >= f64::MIN_POSITIVE)
        .then(|| frame.rotation.conjugate().rotate(axis.normalized()))
}

fn components(base: usize, v: Vec3) -> [(usize, f64); 3] {
    [(base, v.x), (base + 1, v.y), (base + 2, v.z)]
}

impl Drive {
    /// Drive B relative to A in rad/s. The optional torque limit is in N·m.
    pub fn rotation(
        a: usize,
        b: usize,
        world_axis: Vec3,
        speed: f64,
        limit: Option<f64>,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, _) = frames(a, b, bodies)?;
        if !speed.is_finite() || limit.is_some_and(|v| !v.is_finite() || v < 0.0) {
            return None;
        }
        Some(Self {
            a,
            b,
            axis_a: local_axis(first, world_axis)?,
            speed,
            limit,
            kind: Kind::Rotation,
        })
    }

    /// Drive the separation of two initially coincident anchors along the
    /// axis on A, in m/s. The optional force limit is in N.
    pub fn linear(
        a: usize,
        b: usize,
        world_point: Vec3,
        world_axis: Vec3,
        speed: f64,
        limit: Option<f64>,
        bodies: &[Body],
    ) -> Option<Self> {
        let mut drive = Self::rotation(a, b, world_axis, speed, limit, bodies)?;
        let local_a = bodies[a].frame().inverse_transform_point(world_point);
        let local_b = bodies[b].frame().inverse_transform_point(world_point);
        if !local_a.is_finite() || !local_b.is_finite() {
            return None;
        }
        drive.kind = Kind::Linear { local_b };
        Some(drive)
    }

    /// Position the centre of rack B relative to chassis A. The initial
    /// position is neutral. The supplied world axis follows A, and travel
    /// is the signed displacement in metres at full positive steering.
    pub fn steering(a: usize, b: usize, axis: Vec3, travel: f64, bodies: &[Body]) -> Option<Self> {
        let mut drive = Self::rotation(a, b, axis, 0., None, bodies)?;
        let neutral = bodies[a].point_to_local(bodies[b].position);
        if !neutral.is_finite() || !travel.is_finite() || travel == 0. {
            return None;
        }
        drive.kind = Kind::Steering {
            neutral,
            travel,
            input: 0.,
        };
        Some(drive)
    }

    /// Change the target for the next step without teleporting the rack.
    pub fn set_steering(&mut self, input: f64) -> bool {
        let Kind::Steering { input: command, .. } = &mut self.kind else {
            return false;
        };
        if !(-1.0..=1.).contains(&input) {
            return false;
        }
        *command = input;
        true
    }

    pub fn steering_state(&self, bodies: &[Body]) -> Option<SteeringState> {
        let Kind::Steering {
            neutral,
            travel,
            input,
        } = self.kind
        else {
            return None;
        };
        let (first, second) = frames(self.a, self.b, bodies)?;
        let chassis = &bodies[self.a];
        let rack = &bodies[self.b];
        let displacement = self
            .axis_a
            .dot(first.inverse_transform_point(second.position) - neutral);
        // Subtract chassis velocity at the current rack centre so rotating
        // the entire assembly rigidly gives zero steering speed.
        let base_velocity = if chassis.fixed {
            Vec3::ZERO
        } else {
            chassis.velocity_at(second.position)
        };
        let rack_velocity = if rack.fixed {
            Vec3::ZERO
        } else {
            rack.velocity
        };
        let velocity = first
            .rotation
            .rotate(self.axis_a)
            .dot(rack_velocity - base_velocity);
        (displacement.is_finite() && velocity.is_finite()).then_some(SteeringState {
            input,
            target: travel * input,
            displacement,
            velocity,
        })
    }

    /// Signed speed relation ω_B = ratio × ω_A along the supplied axes.
    /// This couples two angular velocities without modeling tooth contact.
    pub fn gear(
        a: usize,
        b: usize,
        world_axis_a: Vec3,
        world_axis_b: Vec3,
        ratio: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = frames(a, b, bodies)?;
        if !ratio.is_finite() || ratio == 0.0 {
            return None;
        }
        Some(Self {
            a,
            b,
            axis_a: local_axis(first, world_axis_a)?,
            speed: 0.0,
            limit: None,
            kind: Kind::Gear {
                axis_b: local_axis(second, world_axis_b)?,
                ratio,
            },
        })
    }

    /// Apply a ChLinkLockBrake torque to B relative to A. The supplied
    /// world axis follows A. The brake starts released. With locking enabled
    /// a command above 0.99 enforces zero relative spin without a torque cap.
    pub fn brake(
        a: usize,
        b: usize,
        world_axis: Vec3,
        max_torque: f64,
        can_lock: bool,
        bodies: &[Body],
    ) -> Option<Self> {
        if !max_torque.is_finite() || max_torque <= 0. {
            return None;
        }
        let mut drive = Self::rotation(a, b, world_axis, 0., None, bodies)?;
        drive.kind = Kind::Brake {
            max_torque,
            modulation: 0.,
            can_lock,
        };
        Some(drive)
    }

    /// Set the brake command from zero to one. Other drives are unchanged.
    pub fn set_braking(&mut self, command: f64) -> bool {
        let Kind::Brake { modulation, .. } = &mut self.kind else {
            return false;
        };
        if !(0.0..=1.).contains(&command) {
            return false;
        }
        *modulation = command;
        true
    }

    /// Read the command. The signed effort is available after stepping
    /// with [crate::physics::System::drive_reaction].
    pub fn brake_state(&self) -> Option<BrakeState> {
        let Kind::Brake {
            max_torque,
            modulation,
            can_lock,
        } = self.kind
        else {
            return None;
        };
        Some(BrakeState {
            modulation,
            capacity: max_torque * modulation,
            locked: can_lock && modulation > 0.99,
        })
    }

    /// Returns false without changing the drive for non-motors or nonfinite speeds.
    pub fn set_speed(&mut self, speed: f64) -> bool {
        if !speed.is_finite() || !matches!(self.kind, Kind::Rotation | Kind::Linear { .. }) {
            return false;
        }
        self.speed = speed;
        true
    }

    pub(crate) fn append(
        &self,
        previous: &[Body],
        previous_force: f64,
        dt: f64,
        constraints: &mut Vec<Constraint>,
    ) -> Result<(), ()> {
        let (first, second) = frames(self.a, self.b, previous).ok_or(())?;
        let (a, b) = (6 * self.a, 6 * self.b);
        let n = first.rotation.rotate(self.axis_a);
        let mut jac = Vec::with_capacity(12);
        let mut speed = self.speed;
        // The joint solver stores angular velocity in principal coordinates.
        let (angular_a, angular_b) = match self.kind {
            Kind::Gear { axis_b, ratio } => (-self.axis_a * ratio, axis_b),
            Kind::RackPinion {
                axis_b,
                radius,
                pressure,
                helix,
            } => {
                let (direction, angular_a, angular_b) = rack::contact(
                    first,
                    second,
                    self.axis_a,
                    axis_b,
                    radius,
                    [pressure, helix],
                    previous_force,
                )
                .ok_or(())?;
                jac.extend(components(a, -direction));
                jac.extend(components(b, direction));
                (angular_a, angular_b)
            }
            Kind::Rotation | Kind::Brake { .. } => {
                (-self.axis_a, second.rotation.conjugate().rotate(n))
            }
            Kind::Linear { .. } | Kind::Steering { .. } => {
                let local_b = if let Kind::Linear { local_b } = self.kind {
                    local_b
                } else {
                    let state = self.steering_state(previous).ok_or(())?;
                    speed = (state.target - state.displacement) / dt;
                    if !speed.is_finite() {
                        return Err(());
                    }
                    Vec3::ZERO
                };
                jac.extend(components(a, -n));
                jac.extend(components(b, n));
                // Differentiate n_A · (p_B - p_A), including n_A's rotation.
                // The resulting reaction lever arm on A reaches anchor B.
                let arm_a = (second.position - first.position) + second.rotation.rotate(local_b);
                let axis_b = second.rotation.conjugate().rotate(n);
                (
                    first.rotation.conjugate().rotate(n.cross(arm_a)),
                    local_b.cross(axis_b),
                )
            }
        };
        jac.extend(components(a + 3, angular_a));
        jac.extend(components(b + 3, angular_b));
        let row = if let Some(BrakeState {
            capacity: torque,
            locked: false,
            ..
        }) = self.brake_state()
        {
            // ChLinkLockBrake samples the speed before the step, with the
            // positive direction at exactly zero. Equal bounds prescribe that
            // signed impulse even when it takes the wheel through zero speed.
            let spin = |i: usize| {
                if previous[i].fixed {
                    0.
                } else {
                    previous[i].angular_velocity.dot(n)
                }
            };
            let slip = spin(self.b) - spin(self.a);
            let impulse = if slip > 0. { -torque } else { torque } * dt;
            if !slip.is_finite() || !impulse.is_finite() {
                return Err(());
            }
            Constraint::bounded(jac, 0., impulse, impulse)
        } else if let Some(limit) = self.limit {
            let bound = limit * dt;
            if !bound.is_finite() {
                return Err(());
            }
            Constraint::bounded(jac, -speed, -bound, bound)
        } else {
            Constraint::bilateral(jac, -speed)
        };
        constraints.push(row);
        Ok(())
    }
}

mod checkpoint;
mod rack;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{joints::Joint, math::Quat, physics::System};

    fn setup() -> System {
        let mut system = System::new(Vec3::ZERO);
        let mut ground = Body::new(1.0, Vec3::ZERO).unwrap();
        ground.fixed = true;
        system.add_body(ground);
        system.add_body(Body::new(2.0, Vec3::ZERO).unwrap());
        system
    }

    #[test]
    fn hinge_motor_obeys_torque_limit_and_reverses() {
        let mut system = setup();
        let body = system.body_mut(1).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2);
        body.inertia = Vec3::new(2.0, 3.0, 4.0);
        let hinge = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, system.bodies()).unwrap();
        let drive = Drive::rotation(0, 1, Vec3::Z, 2.0, Some(4.0), system.bodies()).unwrap();
        system.joints.extend([hinge, Joint::Drive(drive)]);
        system.step(0.25).unwrap();
        // The world Z axis aligns with local -X, whose inertia is 2.
        assert!((system.bodies()[1].angular_velocity.z - 0.5).abs() < 1e-9);
        let Joint::Drive(motor) = &mut system.joints[1] else {
            unreachable!()
        };
        assert!(motor.set_speed(-0.25));
        assert!(!motor.set_speed(f64::NAN));
        system.step(0.5).unwrap();
        assert!((system.bodies()[1].angular_velocity.z + 0.25).abs() < 1e-9);
    }

    #[test]
    fn prismatic_motor_accelerates_then_regulates_speed() {
        let mut system = setup();
        let axis = Vec3::new(1.0, 2.0, 3.0).normalized();
        let guide = Joint::prismatic(0, 1, Vec3::ZERO, axis, system.bodies()).unwrap();
        let drive = Drive::linear(0, 1, Vec3::ZERO, axis, 1.0, Some(6.0), system.bodies()).unwrap();
        system.joints.extend([guide, Joint::Drive(drive)]);
        system.step(0.25).unwrap();
        assert!((system.bodies()[1].velocity - axis * 0.75).norm() < 1e-9);
        system.step(0.25).unwrap();
        let body = &system.bodies()[1];
        assert!((body.velocity - axis).norm() < 1e-9);
        assert!((body.position - axis * 0.4375).norm() < 1e-9);
    }

    #[test]
    fn eccentric_linear_motor_moves_and_rotates_the_body() {
        let mut system = setup();
        let drive = Drive::linear(0, 1, Vec3::Y, Vec3::X, 3.0, None, system.bodies()).unwrap();
        system.joints.push(Joint::Drive(drive));
        system.step(0.01).unwrap();
        let body = &system.bodies()[1];
        assert!((body.velocity.x - 1.0).abs() < 1e-9);
        assert!((body.angular_velocity.z + 2.0).abs() < 1e-9);
    }

    #[test]
    fn crossed_gear_axes_reflect_inertia_and_reverse_rotation() {
        let mut system = setup();
        system.add_body(Body::new(1.0, Vec3::Y).unwrap());
        system.body_mut(1).unwrap().apply_torque(Vec3::X * 10.0);
        let mut gear = Drive::gear(1, 2, Vec3::X, Vec3::Z, -2.0, system.bodies()).unwrap();
        assert!(!gear.set_speed(1.0));
        system.joints.push(Joint::Drive(gear));
        system.step(0.5).unwrap();
        assert!((system.bodies()[1].angular_velocity - Vec3::X).norm() < 1e-9);
        assert!((system.bodies()[2].angular_velocity + Vec3::Z * 2.0).norm() < 1e-9);
    }

    #[test]
    fn linear_axis_follows_rotated_base_and_preserves_momentum() {
        let mut system = setup();
        let drive = Drive::linear(0, 1, Vec3::ZERO, Vec3::X, 3.0, None, system.bodies()).unwrap();
        system.joints.push(Joint::Drive(drive));
        let first = system.body_mut(0).unwrap();
        first.fixed = false;
        first.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        system.step(0.1).unwrap();
        assert!((system.bodies()[0].velocity + Vec3::Y * 2.0).norm() < 1e-9);
        assert!((system.bodies()[1].velocity - Vec3::Y).norm() < 1e-9);
    }

    #[test]
    fn steering_tracks_signed_travel_and_holds_the_target() {
        let mut system = setup();
        let origin = Vec3::new(1., 0.25, 0.3);
        system.body_mut(1).unwrap().position = origin;
        let mut drive = Drive::steering(0, 1, 2. * Vec3::Y, -0.2, system.bodies()).unwrap();
        assert!(drive.set_steering(0.5));
        assert!(!drive.set_speed(1.));
        for invalid in [-1.1, 1.1, f64::NAN] {
            assert!(!drive.set_steering(invalid));
        }
        system.joints.push(Joint::Drive(drive));
        for velocity in [-2., 0.] {
            system.step(0.05).unwrap();
            let state = drive.steering_state(system.bodies()).unwrap();
            assert_eq!(state.input, 0.5);
            assert_eq!(state.target, -0.1);
            assert!((state.displacement + 0.1).abs() < 1e-10);
            assert!((state.velocity - velocity).abs() < 1e-10);
        }
    }

    #[test]
    fn rotating_chassis_carries_the_rack_without_steering() {
        let mut system = setup();
        system.body_mut(0).unwrap().fixed = false;
        system.body_mut(1).unwrap().position = 2. * Vec3::X;
        let drive = Drive::steering(0, 1, Vec3::Y, 0.1, system.bodies()).unwrap();
        let chassis = system.body_mut(0).unwrap();
        chassis.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        chassis.position = Vec3::X;
        chassis.velocity = Vec3::X;
        chassis.angular_velocity = 2. * Vec3::Z;
        let rack = system.body_mut(1).unwrap();
        rack.position = Vec3::X + 2. * Vec3::Y;
        rack.velocity = -3. * Vec3::X;
        let state = drive.steering_state(system.bodies()).unwrap();
        assert!(state.displacement.abs() < 1e-12);
        assert!(state.velocity.abs() < 1e-12);
        system.joints.push(Joint::Drive(drive));
        system.step(0.01).unwrap();
        assert!((system.bodies()[1].velocity + 3. * Vec3::X).norm() < 1e-10);
    }

    #[test]
    fn rejects_invalid_motors() {
        let system = setup();
        let bodies = system.bodies();
        for travel in [0., f64::INFINITY, f64::NAN] {
            assert!(Drive::steering(0, 1, Vec3::Y, travel, bodies).is_none());
        }
        assert!(Drive::rotation(0, 1, Vec3::ZERO, 1.0, None, bodies).is_none());
        assert!(Drive::rotation(0, 1, Vec3::X, 1.0, Some(-1.0), bodies).is_none());
        assert!(Drive::gear(0, 1, Vec3::X, Vec3::X, 0.0, bodies).is_none());
        assert!(Drive::linear(1, 1, Vec3::ZERO, Vec3::X, 1.0, None, bodies).is_none());
    }
}
