//! Semi-implicit time stepping for fixed and floating URDF trees.
use super::{schur, velocity, FloatingState, Ground, JointState, Result, Robot, SelfContact};
use crate::math::{Frame, Quat, Vec3};

struct Inputs<'a> {
    q: &'a [f64],
    qd: &'a [f64],
    effort: &'a [f64],
    dt: f64,
}

impl Robot {
    /// Advance by `dt` seconds. Supply one position, velocity and commanded
    /// effort per joint in declaration order, including zeros for fixed joints.
    ///
    /// Actuator effort limits apply before subtracting gravity and motion
    /// bias. Damping, dry friction, travel stops and speed limits act together
    /// on the new velocities. Do not add [Self::passive_effort] to the command.
    pub fn step(
        &self,
        root: Frame,
        q: &[f64],
        qd: &[f64],
        effort: &[f64],
        gravity: Vec3,
        dt: f64,
    ) -> Result<JointState> {
        self.advance_fixed(root, Inputs { q, qd, effort, dt }, gravity, None)
    }

    /// Step a stationary-base robot with internal compliant contact.
    pub fn step_self(
        &self,
        root: Frame,
        state: &JointState,
        effort: &[f64],
        gravity: Vec3,
        dt: f64,
        config: &SelfContact,
    ) -> Result<JointState> {
        self.advance_fixed(
            root,
            Inputs {
                q: &state.position,
                qd: &state.velocity,
                effort,
                dt,
            },
            gravity,
            Some(config),
        )
    }

    fn advance_fixed(
        &self,
        root: Frame,
        input: Inputs<'_>,
        gravity: Vec3,
        config: Option<&SelfContact>,
    ) -> Result<JointState> {
        let Inputs { q, qd, effort, dt } = input;
        self.check_command(effort, dt)?;
        let active = self.active_joints();
        let mut bias = self.inverse_dynamics(root, q, qd, &vec![0.; self.joints.len()], gravity)?;
        self.apply_internal(root, q, qd, config, &mut bias)?;
        let mut matrix = if active.is_empty() {
            if let Some(part) = self.links[self.root].inertial {
                part.validate()?;
            }
            Vec::new()
        } else {
            self.reduced_mass(root, q, &active)?
        };
        self.advance_joints(input, &active, &mut matrix, &bias)
    }

    /// Advance a freely moving tree under uniform gravity and internal actuators.
    /// Velocities are in world axes at the root origin. Joint limits and passive
    /// loads follow [Self::step]. No ground or inter-link contact is applied.
    pub fn step_floating(
        &self,
        state: &FloatingState,
        effort: &[f64],
        gravity: Vec3,
        dt: f64,
    ) -> Result<FloatingState> {
        self.advance_floating(state, effort, gravity, dt, None, None)
    }

    /// Step a floating robot against a horizontal compliant plane.
    /// Loads use the current pose and velocity. Resolve the contact time
    /// scale with small steps. Unresolved meshes and self-contact are omitted.
    pub fn step_ground(
        &self,
        state: &FloatingState,
        effort: &[f64],
        gravity: Vec3,
        dt: f64,
        ground: Ground,
    ) -> Result<FloatingState> {
        self.advance_floating(state, effort, gravity, dt, Some(ground), None)
    }

    /// Step a floating robot with internal contacts and an optional ground plane.
    pub fn step_contacts(
        &self,
        state: &FloatingState,
        effort: &[f64],
        gravity: Vec3,
        dt: f64,
        ground: Option<Ground>,
        config: &SelfContact,
    ) -> Result<FloatingState> {
        self.advance_floating(state, effort, gravity, dt, ground, Some(config))
    }

    // Contact loads are independent of actuator limits. Equal and opposite
    // forces at one point contribute no force or moment to the whole tree.
    fn apply_internal(
        &self,
        root: Frame,
        q: &[f64],
        qd: &[f64],
        config: Option<&SelfContact>,
        bias: &mut [f64],
    ) -> Result<()> {
        if let Some(config) = config {
            let loads = self.self_loads(root, q, qd, config)?;
            for (value, load) in bias.iter_mut().zip(loads.effort) {
                *value -= load;
            }
        }
        Ok(())
    }

    fn advance_floating(
        &self,
        state: &FloatingState,
        effort: &[f64],
        gravity: Vec3,
        dt: f64,
        ground: Option<Ground>,
        config: Option<&SelfContact>,
    ) -> Result<FloatingState> {
        self.check_command(effort, dt)?;
        if !state.linear.is_finite() || !state.angular.is_finite() {
            return Err("invalid floating base velocity".into());
        }
        let q = &state.joints.position;
        let qd = &state.joints.velocity;
        let active = self.active_joints();
        if active.len() > crate::dense::MAX_DOF {
            return Err("too many moving joints for floating dynamics".into());
        }
        let mut bias = self.floating_bias(state.root, q, qd, state.angular, gravity)?;
        self.apply_internal(state.root, q, qd, config, &mut bias[6..])?;
        if let Some(plane) = ground {
            // External forces act on both the base and the joints. Keep
            // them outside the actuator saturation in advance_joints.
            let loads = self.ground_loads(state, plane)?;
            for (value, load) in bias.iter_mut().zip(loads.effort) {
                *value -= load;
            }
        }
        let mass = self.floating_mass_matrix(state.root, q)?;
        // Eliminate the free base first. Recover its reaction to the actual
        // constrained joint velocities, including any travel stop impulses.
        let mut reduced = schur::reduce(&mass, &bias, &active)?;
        let joints = self.advance_joints(
            Inputs { q, qd, effort, dt },
            &active,
            &mut reduced.matrix,
            &reduced.bias,
        )?;
        let delta: Vec<_> = active
            .iter()
            .map(|&id| joints.velocity[id] - qd[id])
            .collect();
        let [x, y, z, wx, wy, wz] = reduced.base_delta(dt, &delta)?;
        let linear = state.linear + Vec3::new(x, y, z);
        let angular = state.angular + Vec3::new(wx, wy, wz);
        let position = state.root.position + linear * dt;
        let angle = angular.norm() * dt;
        if !position.is_finite() || !angle.is_finite() {
            return Err("floating base motion overflow".into());
        }
        let root = Frame::new(
            position,
            Quat::from_axis_angle(angular, angle) * state.root.rotation,
        );
        Ok(FloatingState {
            root,
            linear,
            angular,
            joints,
        })
    }

    fn check_command(&self, effort: &[f64], dt: f64) -> Result<()> {
        if !dt.is_finite() || dt <= 0. {
            return Err("expected a positive finite time step".into());
        }
        self.validate_rates(effort)?;

        for joint in &self.joints {
            if [
                joint.damping,
                joint.friction,
                joint.effort.unwrap_or_default(),
                joint.velocity.unwrap_or_default(),
            ]
            .iter()
            .any(|&v| !v.is_finite() || v < 0.)
            {
                return Err(format!(
                    "invalid dynamics or limits at joint {}",
                    joint.name
                ));
            }
        }

        Ok(())
    }

    fn advance_joints(
        &self,
        input: Inputs<'_>,
        active: &[usize],
        matrix: &mut [f64],
        bias: &[f64],
    ) -> Result<JointState> {
        let Inputs { q, qd, effort, dt } = input;
        let mut speed = vec![0.; self.joints.len()];
        let mut position = q.to_vec();
        if active.is_empty() {
            return Ok(JointState {
                position,
                velocity: speed,
            });
        }
        let factor = Self::joint_factor(matrix)?;
        let n = active.len();
        let initial: Vec<_> = active.iter().map(|&id| qd[id]).collect();
        let mut rhs = Vec::with_capacity(n);
        let mut friction = Vec::with_capacity(n);
        let mut bounds = Vec::with_capacity(n);

        for (i, &id) in active.iter().enumerate() {
            let joint = &self.joints[id];
            let cap = joint.effort.unwrap_or(f64::MAX);
            let applied = effort[id].clamp(-cap, cap);
            // (M + dt D) v' + friction and stop impulses = M v + dt (u - b).
            let row = &mut matrix[i * n..(i + 1) * n];
            let momentum: f64 = row.iter().zip(&initial).map(|(m, v)| m * v).sum();
            rhs.push(momentum + dt * (applied - bias[id]));
            row[i] += dt * joint.damping;
            friction.push(dt * joint.friction);

            let max_speed = joint.velocity.unwrap_or(f64::INFINITY);
            let mut range = (-max_speed, max_speed);
            if let Some((lo, hi)) = joint.limits {
                range.0 = range.0.max((lo - q[id]) / dt);
                range.1 = range.1.min((hi - q[id]) / dt);
            }
            bounds.push(range);
        }

        // For strongly coupled, frictionless axes the unconstrained solution
        // can take many relaxation sweeps. Reuse the mass factorization to
        // start at that solution, then enforce any active stops.
        let initial = if active.iter().all(|&id| {
            let joint = &self.joints[id];
            joint.damping == 0. && joint.friction == 0.
        }) {
            factor
                .solve(&rhs)
                .map_err(|_| "invalid free joint velocity")?
        } else {
            initial
        };
        let next = velocity::solve(matrix, &rhs, &friction, &bounds, &initial)?;
        for (&id, v) in active.iter().zip(next) {
            let value = dt.mul_add(v, q[id]);
            if !value.is_finite() {
                return Err(format!(
                    "position overflow at joint {}",
                    self.joints[id].name
                ));
            }
            speed[id] = v;
            // The speed bounds already enforce travel. Round back onto the
            // interval at a stop so the next forward traversal accepts it.
            position[id] = match self.joints[id].limits {
                Some((lo, hi)) => value.clamp(lo, hi),
                None => value,
            };
        }
        Ok(JointState {
            position,
            velocity: speed,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::urdf::Kind;

    fn slider() -> Robot {
        Robot::parse(
            r#"<robot name="slider">
          <link name="base"/><link name="guide"/>
          <link name="load"><inertial><mass value="2"/>
            <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
          </inertial></link>
          <joint name="slide" type="prismatic"><parent link="guide"/><child link="load"/>
            <limit lower="-1" upper="1" effort="10" velocity="3"/>
            <dynamics damping="4" friction="2"/>
          </joint>
          <joint name="mount" type="fixed"><parent link="base"/><child link="guide"/></joint>
        </robot>"#,
        )
        .unwrap()
    }

    fn advance(robot: &Robot, q: f64, speed: f64, command: f64, dt: f64) -> Result<JointState> {
        robot.step(
            Frame::IDENTITY,
            &[q, 0.],
            &[speed, 0.],
            &[command, 0.],
            Vec3::ZERO,
            dt,
        )
    }

    #[test]
    fn saturated_command_and_implicit_passive_loads() {
        let robot = slider();
        let result = advance(&robot, 0., 1., 100., 0.25).unwrap();
        // (2 + 4 dt) v' = 2 v + dt (10 - 2)
        assert!((result.velocity[0] - 4. / 3.).abs() < 1e-11);
        assert!((result.position[0] - 1. / 3.).abs() < 1e-11);
        assert_eq!((result.position[1], result.velocity[1]), (0., 0.));
        for (v, command) in [(0., -1.9), (0.1, 0.), (-0.1, 0.)] {
            let state = advance(&robot, 0., v, command, 0.25).unwrap();
            assert_eq!(state.velocity[0], 0.);
        }
    }

    #[test]
    fn gravity_is_independent_of_actuator_and_stops_release() {
        let mut robot = slider();
        let joint = &mut robot.joints[0];
        joint.friction = 0.;
        joint.damping = 0.;
        joint.effort = Some(0.);
        let falling = robot
            .step(
                Frame::IDENTITY,
                &[0.; 2],
                &[0.; 2],
                &[100., 0.],
                Vec3::X * -20.,
                0.25,
            )
            .unwrap();
        assert_eq!(falling.velocity[0], -3.);
        assert_eq!(falling.position[0], -0.75);
        let stop = advance(&robot, -0.75, -3., 0., 0.25).unwrap();
        assert_eq!((stop.position[0], stop.velocity[0]), (-1., -1.));
        assert_eq!(advance(&robot, -1., -1., 0., 0.25).unwrap().velocity[0], 0.);
        assert_eq!(
            advance(&robot, -1., 1., 0., 0.25).unwrap().position[0],
            -0.75
        );
    }

    #[test]
    fn coupled_stop_transmits_impulse_to_parent() {
        let mut robot = slider();
        robot.links[1].inertial = robot.links[2].inertial;
        robot.joints[1].kind = Kind::Prismatic;
        robot.joints[1].limits = Some((-10., 10.));
        robot.joints[0].friction = 0.;
        robot.joints[0].damping = 0.;
        let state = advance(&robot, 1., 2., 0., 0.1).unwrap();
        // Equal masses, one initially at rest. Their common speed at the
        // inelastic stop follows from conservation of linear momentum.
        assert!(state.velocity[0].abs() < 1e-10);
        assert!((state.velocity[1] - 1.).abs() < 1e-10);
    }

    #[test]
    fn light_guide_against_heavy_payload() {
        let mut robot = slider();
        robot.links[1].inertial = robot.links[2].inertial;
        robot.links[1].inertial.as_mut().unwrap().mass = 1e-6;
        robot.joints[1].kind = Kind::Prismatic;
        robot.joints[1].limits = Some((-10., 10.));
        robot.joints[0].friction = 0.;
        robot.joints[0].damping = 0.;
        // Opposite impulses on load and guide from an internal actuator.
        let state = advance(&robot, 0., 0., 1e-5, 0.1).unwrap();
        assert!((state.velocity[1] + 1.).abs() < 1e-8);
        assert!((state.velocity[0] + state.velocity[1] - 5e-7).abs() < 1e-12);
    }

    #[test]
    fn fixed_tree_returns_zero_rates_without_a_mass_solve() {
        let mut robot = slider();
        robot.joints[0].kind = Kind::Fixed;
        robot.joints[0].limits = None;
        let state = advance(&robot, 0., 0., 0., 0.1).unwrap();
        assert_eq!(state.position, [0., 0.]);
        assert_eq!(state.velocity, [0., 0.]);
        assert!(advance(&robot, 0., 0., 1., 0.1).is_err());
        assert!(advance(&robot, 0., 1., 0., 0.1).is_err());
    }

    #[test]
    fn invalid_step_data_and_edited_limits_are_rejected() {
        let mut robot = slider();
        for dt in [0., -1., f64::INFINITY, f64::NAN] {
            assert!(advance(&robot, 0., 0., 0., dt).is_err());
        }
        assert!(advance(&robot, 1.1, 0., 0., 0.1).is_err());
        assert!(advance(&robot, 0., 0., f64::INFINITY, 0.1).is_err());
        robot.joints[0].effort = Some(f64::NAN);
        assert!(advance(&robot, 0., 0., 0., 0.1).is_err());
        robot.joints[0].effort = None;
        robot.joints[1].velocity = Some(-1.);
        assert!(advance(&robot, 0., 0., 0., 0.1).is_err());
    }
}
