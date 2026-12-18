//! Fixed-base recursive Newton–Euler inverse dynamics in world axes.

use super::{Inertial, Kind, Result, Robot};
use crate::math::{Frame, Vec3};

#[derive(Clone, Copy, Default)]
struct Motion {
    omega: Vec3,
    alpha: Vec3,
    // Acceleration at the link origin with gravity subtracted.
    acceleration: Vec3,
}

impl Motion {
    fn at(self, offset: Vec3) -> Vec3 {
        self.acceleration + self.alpha.cross(offset) + self.omega.cross(self.omega.cross(offset))
    }
}

#[derive(Clone, Copy, Default)]
struct Wrench {
    force: Vec3,
    moment: Vec3,
}

impl Inertial {
    fn wrench(self, pose: Frame, motion: Motion) -> Result<Wrench> {
        self.validate()?;
        if self.mass == 0. {
            return Ok(Wrench::default());
        }
        let offset = pose.rotation.rotate(self.origin.position);
        let force = motion.at(offset) * self.mass;
        let rotation = pose.rotation * self.origin.rotation;
        // Apply the complete tensor in inertial coordinates and rotate back.
        let inertia = |world: Vec3| {
            let v = rotation.conjugate().rotate(world);
            let [x, y, z] = self.inertia.map(|[a, b, c]| Vec3::new(a, b, c).dot(v));
            rotation.rotate(Vec3::new(x, y, z))
        };
        let moment =
            inertia(motion.alpha) + motion.omega.cross(inertia(motion.omega)) + offset.cross(force);
        Ok(Wrench { force, moment })
    }
}

impl Robot {
    /// Required joint torques (N·m) or forces (N) in declaration order for a
    /// stationary root. Fixed joints have zero input rates and zero output.
    /// Gravity is in world axes. Friction, damping and external loads are omitted.
    pub fn inverse_dynamics(
        &self,
        root: Frame,
        q: &[f64],
        qd: &[f64],
        qdd: &[f64],
        gravity: Vec3,
    ) -> Result<Vec<f64>> {
        if !gravity.is_finite() || !root.position.is_finite() {
            return Err("invalid gravity or base position".into());
        }
        self.validate_rates(qd)?;
        self.validate_rates(qdd)?;
        // Translate the world origin to the fixed base to avoid cancellation
        // in short lever arms far from the world origin.
        let poses = self.forward(
            Frame {
                position: Vec3::ZERO,
                ..root
            },
            q,
        )?;
        let mut motions = vec![Motion::default(); self.links.len()];
        motions[self.root].acceleration = -gravity;
        let mut axes = vec![Vec3::ZERO; self.joints.len()];
        for &id in &self.order {
            let joint = &self.joints[id];
            let parent = motions[joint.parent];
            let offset = poses[joint.child].position - poses[joint.parent].position;
            // Rotation around a joint's own axis leaves its direction unchanged.
            let axis = poses[joint.child].rotation.rotate(joint.axis.normalized());
            axes[id] = axis;
            let mut child = Motion {
                acceleration: parent.at(offset),
                ..parent
            };
            match joint.kind {
                Kind::Fixed => {}
                Kind::Prismatic => {
                    child.acceleration += axis * qdd[id] + parent.omega.cross(axis * qd[id]) * 2.;
                }
                Kind::Revolute | Kind::Continuous => {
                    let relative = axis * qd[id];
                    child.omega += relative;
                    child.alpha += axis * qdd[id] + parent.omega.cross(relative);
                }
            }
            if !child.acceleration.is_finite()
                || !child.alpha.is_finite()
                || !child.omega.is_finite()
            {
                return Err(format!("motion overflow at joint {}", joint.name));
            }
            motions[joint.child] = child;
        }

        let mut effort = vec![0.; self.joints.len()];
        let mut loads = vec![Wrench::default(); self.links.len()];
        for &id in self.order.iter().rev() {
            let joint = &self.joints[id];
            let child = joint.child;
            let mut load = loads[child];
            if let Some(part) = self.links[child].inertial {
                let own = part.wrench(poses[child], motions[child])?;
                load.force += own.force;
                load.moment += own.moment;
            }
            effort[id] = match joint.kind {
                Kind::Fixed => 0.,
                Kind::Prismatic => axes[id].dot(load.force),
                Kind::Revolute | Kind::Continuous => axes[id].dot(load.moment),
            };
            if !effort[id].is_finite() || !load.force.is_finite() || !load.moment.is_finite() {
                return Err(format!("load overflow at joint {}", joint.name));
            }
            // The fixed base's reaction is not a generalized effort.
            if joint.parent != self.root {
                let offset = poses[child].position - poses[joint.parent].position;
                loads[joint.parent].force += load.force;
                loads[joint.parent].moment += load.moment + offset.cross(load.force);
            }
        }
        Ok(effort)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    const POLAR: &str = r#"<robot name="polar">
      <link name="base"/><link name="arm"/><link name="slider"/>
      <link name="payload"><inertial>
        <origin xyz="0.5 0 0" rpy="0 1.5707963267948966 0"/>
        <mass value="2"/><inertia ixx="3" iyy="4" izz="5" ixy="0" ixz="0" iyz="0"/>
      </inertial></link>
      <joint name="mount" type="fixed"><parent link="slider"/><child link="payload"/>
        <origin xyz="0.5 0 0"/></joint>
      <joint name="radius" type="prismatic"><parent link="arm"/><child link="slider"/>
        <limit lower="0" upper="10"/></joint>
      <joint name="angle" type="continuous"><parent link="base"/><child link="arm"/>
        <axis xyz="0 0 1"/><dynamics damping="90" friction="35"/></joint>
    </robot>"#;

    #[test]
    fn polar_acceleration_includes_coriolis_centripetal_and_rotated_inertia() {
        let robot = Robot::parse(POLAR).unwrap();
        let root = Frame::new(Vec3::X * 1e20, Quat::from_axis_angle(Vec3::Y, 0.7));
        let effort = robot
            .inverse_dynamics(
                root,
                &[0., 2., 0.4],
                &[0., 4., 2.],
                &[0., 5., 6.],
                Vec3::ZERO,
            )
            .unwrap();
        // r = 3, mass = 2, axial moment = 3. No passive losses.
        assert_eq!(effort[0], 0.);
        assert!((effort[1] - 2. * (5. - 3. * 4.)).abs() < 1e-10);
        assert!((effort[2] - ((3. + 2. * 9.) * 6. + 2. * 2. * 3. * 4. * 2.)).abs() < 1e-10);
    }

    #[test]
    fn static_gravity_matches_virtual_work() {
        let robot = Robot::parse(POLAR).unwrap();
        let q = [0., 1.2, -0.8];
        let root = Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::X, 0.6));
        let g = -Vec3::Z * 9.81;
        let poses = robot.forward(root, &q).unwrap();
        let jac = robot.jacobian(&poses, 3, Vec3::X * 0.5).unwrap();
        let effort = robot
            .inverse_dynamics(root, &q, &[0.; 3], &[0.; 3], g)
            .unwrap();
        for (value, col) in effort.iter().zip(jac) {
            assert!((value + 2. * g.dot(Vec3::new(col[0], col[1], col[2]))).abs() < 1e-11);
        }
    }

    #[test]
    fn intersecting_axes_include_gyroscopic_and_angular_transport_terms() {
        let model = Robot::parse(
            r#"<robot name="gimbal">
          <link name="base"/><link name="outer"/>
          <link name="inner"><inertial><mass value="1"/>
          <inertia ixx="4" iyy="5" izz="6" ixy=".1" ixz=".2" iyz=".3"/>
          </inertial></link>
          <joint name="yaw" type="continuous"><parent link="base"/><child link="outer"/>
          <axis xyz="0 0 1"/></joint>
          <joint name="roll" type="continuous"><parent link="outer"/><child link="inner"/></joint>
        </robot>"#,
        )
        .unwrap();
        let effort = model
            .inverse_dynamics(Frame::IDENTITY, &[0.; 2], &[2., 3.], &[0.; 2], Vec3::ZERO)
            .unwrap();
        // ω = (3,0,2), α = (0,6,0), Iω = (12.4,0.9,12.6).
        assert!((effort[0] - (1.8 + 2.7)).abs() < 1e-12);
        assert!((effort[1] - (0.6 - 1.8)).abs() < 1e-12);
    }

    #[test]
    fn invalid_rates_and_overflow_fail() {
        let robot = Robot::parse(POLAR).unwrap();
        for rate in [
            &[0., 0.][..],
            &[1., 0., 0.],
            &[0., f64::NAN, 0.],
            &[0., 0., f64::MAX],
        ] {
            assert!(robot
                .inverse_dynamics(Frame::IDENTITY, &[0.; 3], rate, &[0.; 3], Vec3::ZERO)
                .is_err());
        }
    }
}
