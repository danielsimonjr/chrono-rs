//! Body attachments following ChHydraulicActuatorBase::Initialize and Update.
use super::{Actuator, Response, State};
use crate::{math::Vec3, physics::Body};

/// A double-acting actuator between local points on two rigid bodies.
#[derive(Clone, Debug)]
pub struct Mount {
    pub(crate) a: usize,
    pub(crate) b: usize,
    pub(crate) anchor_a: Vec3,
    pub(crate) anchor_b: Vec3,
    pub(crate) initial_length: f64,
    pub(crate) actuator: Actuator,
    pub(crate) state: State,
    pub(crate) command: f64,
}

struct Line {
    arm_a: Vec3,
    arm_b: Vec3,
    direction: Vec3,
    length: f64,
    speed: f64,
}

fn anchor(body: &Body, local: Vec3) -> Option<(Vec3, Vec3)> {
    let norm = body.orientation.norm();
    if !norm.is_finite() || norm < f64::MIN_POSITIVE || !local.is_finite() {
        return None;
    }
    let arm = body.orientation.normalized().rotate(local);
    let velocity = if body.fixed {
        Vec3::ZERO
    } else {
        body.velocity + body.angular_velocity.cross(arm)
    };
    Some((arm, velocity))
}

impl Mount {
    /// Capture the initial distance as the zero-stroke reference, with the
    /// spool command set to zero. Both anchors are in local body coordinates.
    pub fn new(
        a: usize,
        b: usize,
        anchor_a: Vec3,
        anchor_b: Vec3,
        actuator: Actuator,
        state: State,
        bodies: &[Body],
    ) -> Option<Self> {
        let mut mount = Self {
            a,
            b,
            anchor_a,
            anchor_b,
            initial_length: 0.,
            actuator,
            state,
            command: 0.,
        };
        let line = mount.line(bodies)?;
        mount.initial_length = line.length;
        mount.response(&line)?;
        Some(mount)
    }

    fn line(&self, bodies: &[Body]) -> Option<Line> {
        if self.a == self.b {
            return None;
        }
        let a = bodies.get(self.a)?;
        let b = bodies.get(self.b)?;
        let (arm_a, va) = anchor(a, self.anchor_a)?;
        let (arm_b, vb) = anchor(b, self.anchor_b)?;
        // Subtract body origins before adding offsets to retain short moment
        // arms for mechanisms far from the world origin.
        let delta = (b.position - a.position) + (arm_b - arm_a);
        let length = delta.norm();
        if !length.is_finite() || length < f64::MIN_POSITIVE {
            return None;
        }
        let direction = delta / length;
        let speed = direction.dot(vb - va);
        speed.is_finite().then_some(Line {
            arm_a,
            arm_b,
            direction,
            length,
            speed,
        })
    }

    fn response(&self, line: &Line) -> Option<(f64, f64, Response)> {
        if !self.initial_length.is_finite() || self.initial_length < f64::MIN_POSITIVE {
            return None;
        }
        let stroke = line.length - self.initial_length;
        let response = self
            .actuator
            .evaluate(self.state, stroke, line.speed, self.command)
            .ok()?;
        Some((stroke, line.speed, response))
    }

    /// Current stroke (m), extension speed (m/s) and hydraulic response.
    pub fn sample(&self, bodies: &[Body]) -> Option<(f64, f64, Response)> {
        self.response(&self.line(bodies)?)
    }

    /// Apply the current pressure force and predict the hydraulic state at
    /// constant extension speed. The caller commits it after the body step.
    pub(crate) fn apply(&self, bodies: &mut [Body], dt: f64) -> Option<State> {
        let line = self.line(bodies)?;
        let (stroke, speed, response) = self.response(&line)?;
        let next = self
            .actuator
            .step(self.state, stroke, speed, self.command, dt)
            .ok()?;
        self.transfer(bodies, line, response.force)?;
        Some(next)
    }

    // ChHydraulicActuatorBase::Update refreshes the applied wrench after
    // the pressure states and both rigid poses have been scattered.
    pub(crate) fn apply_residual(&self, bodies: &mut [Body]) -> Option<(f64, f64)> {
        let line = self.line(bodies)?;
        let (s, v, response) = self.response(&line)?;
        self.transfer(bodies, line, response.force)?;
        Some((s, v))
    }

    fn transfer(&self, bodies: &mut [Body], line: Line, magnitude: f64) -> Option<()> {
        let force = line.direction * magnitude;
        let torque_a = line.arm_a.cross(-force);
        let torque_b = line.arm_b.cross(force);
        if !force.is_finite() || !torque_a.is_finite() || !torque_b.is_finite() {
            return None;
        }
        bodies[self.a].apply_force(-force);
        bodies[self.a].apply_torque(torque_a);
        bodies[self.b].apply_force(force);
        bodies[self.b].apply_torque(torque_b);
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, physics::System};

    fn pair() -> [Body; 2] {
        [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(2., Vec3::X).unwrap(),
        ]
    }

    fn mount(bodies: &[Body]) -> Mount {
        Mount::new(
            0,
            1,
            Vec3::Y,
            Vec3::Y,
            Actuator::default(),
            State {
                spool: 0.,
                pressure: [1e6, 0., 0.],
            },
            bodies,
        )
        .unwrap()
    }

    #[test]
    fn rotated_anchors_include_angular_speed_but_ignore_fixed_body_motion() {
        let mut bodies = pair();
        bodies[0].fixed = true;
        bodies[0].velocity = Vec3::X * 50.;
        bodies[0].angular_velocity = Vec3::Z * 30.;
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2);
        bodies[1].velocity = Vec3::X * 0.2;
        bodies[1].angular_velocity = Vec3::Z * 0.1;
        let mount = Mount::new(
            0,
            1,
            Vec3::Y,
            Vec3::X,
            Actuator::default(),
            State::default(),
            &bodies,
        )
        .unwrap();
        assert_eq!(mount.command, 0.);
        assert_eq!(mount.sample(&bodies).unwrap().0, 0.);
        bodies[1].position.x += 0.025;
        let (stroke, speed, _) = mount.sample(&bodies).unwrap();
        assert!((stroke - 0.025).abs() < 1e-12);
        assert!((speed - 0.1).abs() < 1e-12);
    }

    #[test]
    fn equal_opposite_loads_include_torques_and_trial_state() {
        let mut bodies = pair();
        for body in &mut bodies {
            body.position.y = 1e20;
        }
        let mut mount = mount(&bodies);
        mount.command = 0.5;
        let before = mount.state;
        let force = mount.sample(&bodies).unwrap().2.force;
        assert!(force > 0.);
        let dt = 1e-5;
        let next = mount.apply(&mut bodies, dt).unwrap();
        assert_eq!(mount.state, before);
        assert_eq!(next, mount.actuator.step(before, 0., 0., 0.5, dt).unwrap());
        assert!(next.spool > 0.);
        let mut system = System::new(Vec3::ZERO);
        for body in bodies {
            system.add_body(body);
        }
        system.step(dt).unwrap();
        let a = system.body(0).unwrap();
        let b = system.body(1).unwrap();
        let impulse = force * dt;
        assert!((a.velocity + Vec3::X * impulse).norm() < 1e-12);
        assert!((b.velocity - Vec3::X * (0.5 * impulse)).norm() < 1e-12);
        assert!((a.angular_velocity - Vec3::Z * impulse).norm() < 1e-12);
        assert!((b.angular_velocity + Vec3::Z * impulse).norm() < 1e-12);
    }

    #[test]
    fn invalid_mounts_and_failed_trials_leave_no_loads() {
        let mut bodies = pair();
        let new = |id, anchor| {
            Mount::new(
                0,
                id,
                Vec3::ZERO,
                anchor,
                Actuator::default(),
                State::default(),
                &bodies,
            )
        };
        assert!(new(0, Vec3::X).is_none());
        assert!(new(2, Vec3::ZERO).is_none());
        assert!(new(1, -Vec3::X).is_none());
        let mut mount = mount(&bodies);
        assert!(mount.apply(&mut bodies, 0.).is_none());
        for invalid in [0., -1., f64::NAN, f64::INFINITY] {
            mount.initial_length = invalid;
            assert!(mount.sample(&bodies).is_none());
        }
        let mut system = System::new(Vec3::ZERO);
        for body in bodies {
            system.add_body(body);
        }
        system.step(1e-5).unwrap();
        assert_eq!(system.body(0).unwrap().velocity, Vec3::ZERO);
        assert_eq!(system.body(1).unwrap().angular_velocity, Vec3::ZERO);
    }
}
