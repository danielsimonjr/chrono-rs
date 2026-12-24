//! Sampled penalty contacts with a stationary horizontal plane.
use super::{support, FloatingState, Ground, GroundLoads, Result, Robot, Shape};
use crate::math::Vec3;

use super::collision::MAX_MESH_SAMPLES;

impl Ground {
    fn force(self, depth: f64, velocity: Vec3) -> Result<Vec3> {
        let normal = self.stiffness * depth - self.damping * velocity.z;
        let speed = crate::math::hypot(velocity.x, velocity.y);
        if !velocity.is_finite() || !normal.is_finite() || !speed.is_finite() {
            return Err("ground contact velocity or force overflow".into());
        }
        if normal <= 0. {
            return Ok(Vec3::ZERO);
        }
        let scale = speed.max(self.slip_speed);
        let friction = -self.friction * normal;
        Ok(Vec3::new(
            friction * (velocity.x / scale),
            friction * (velocity.y / scale),
            normal,
        ))
    }
}

impl Robot {
    /// Evaluate spring-damper and regularized sliding forces at collider
    /// samples below the ground plane. Each sample uses the full stiffness
    /// and damping. Separating samples count toward penetration statistics
    /// even when the normal force is clamped to zero.
    ///
    /// Efforts are world force and moment at the root origin followed by
    /// joint efforts in declaration order. Work is capped at four million
    /// link visits across all penetrating sample Jacobians. A query can
    /// sample up to 250,000 mesh vertices, including those above ground.
    pub fn ground_loads(&self, state: &FloatingState, ground: Ground) -> Result<GroundLoads> {
        if !ground.height.is_finite()
            || !ground.stiffness.is_finite()
            || ground.stiffness <= 0.
            || !ground.damping.is_finite()
            || ground.damping < 0.
            || !ground.friction.is_finite()
            || ground.friction < 0.
            || !ground.slip_speed.is_finite()
            || ground.slip_speed <= 0.
        {
            return Err("invalid ground parameters".into());
        }
        if !state.linear.is_finite() || !state.angular.is_finite() {
            return Err("invalid floating base velocity".into());
        }
        self.validate_rates(&state.joints.velocity)?;
        // Keep moment arms accurate far from the world origin.
        if !state.root.position.is_finite() {
            return Err("invalid ground contact root position".into());
        }
        let mut root = state.root;
        let height = ground.height - root.position.z;
        root.position = Vec3::ZERO;
        let poses = self.forward(root, &state.joints.position)?;
        let mut loads = GroundLoads {
            effort: vec![0.; 6 + self.joints.len()],
            contacts: 0,
            max_depth: 0.,
        };
        let mut remaining_mesh_samples = MAX_MESH_SAMPLES;
        let max_contacts = 4_000_000 / self.links.len();
        let linear = |col: &[f64; 6]| Vec3::new(col[0], col[1], col[2]);
        for (id, link) in self.links.iter().enumerate() {
            for collider in &link.collisions {
                let origin = collider.origin;
                if !origin.position.is_finite()
                    || !origin.rotation.is_finite()
                    || (origin.rotation.norm() - 1.).abs() > 1e-10
                {
                    return Err("invalid collider origin".into());
                }
                if let Shape::Mesh { vertices, .. } = &collider.shape {
                    remaining_mesh_samples = remaining_mesh_samples
                        .checked_sub(vertices.len())
                        .ok_or("ground mesh sample limit exceeded")?;
                }
                for point in support::points(&collider.shape, poses[id] * origin)? {
                    let depth = height - point.z;
                    if !point.is_finite() || !depth.is_finite() {
                        return Err("ground contact geometry overflow".into());
                    }
                    if depth <= 0. {
                        continue;
                    }
                    if loads.contacts >= max_contacts {
                        return Err("ground contact work limit exceeded".into());
                    }
                    loads.contacts += 1;
                    loads.max_depth = loads.max_depth.max(depth);

                    let mut velocity = state.linear + state.angular.cross(point);
                    let columns =
                        self.jacobian(&poses, id, poses[id].inverse_transform_point(point))?;
                    for (col, rate) in columns.iter().zip(&state.joints.velocity) {
                        velocity += linear(col) * *rate;
                    }
                    let force = ground.force(depth, velocity)?;
                    let moment = point.cross(force);
                    loads.effort[0] += force.x;
                    loads.effort[1] += force.y;
                    loads.effort[2] += force.z;
                    loads.effort[3] += moment.x;
                    loads.effort[4] += moment.y;
                    loads.effort[5] += moment.z;
                    for (effort, col) in loads.effort[6..].iter_mut().zip(&columns) {
                        *effort += linear(col).dot(force);
                    }
                }
            }
        }
        if !loads.effort.iter().all(|x| x.is_finite()) {
            return Err("ground load overflow".into());
        }
        Ok(loads)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Frame, urdf::JointState};

    const GROUND: Ground = Ground {
        height: 0.,
        stiffness: 40.,
        damping: 2.,
        friction: 0.5,
        slip_speed: 1.,
    };

    fn fixture() -> (Robot, FloatingState) {
        let robot = Robot::parse(
            r#"<robot name="rotor">
            <link name="base"/><link name="arm">
              <collision><origin xyz="1 0 0.25"/>
                <geometry><sphere radius="0.5"/></geometry>
              </collision>
            </link>
            <joint name="spin" type="continuous">
              <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
            </joint></robot>"#,
        )
        .unwrap();
        let state = FloatingState {
            root: Frame::IDENTITY,
            linear: Vec3::ZERO,
            angular: Vec3::ZERO,
            joints: JointState {
                position: vec![0.],
                velocity: vec![0.],
            },
        };
        (robot, state)
    }

    #[test]
    fn base_and_joint_motion_determine_wrench_and_hinge_effort() {
        let (robot, mut state) = fixture();
        state.root.position.x = 1e20;
        state.linear.x = 0.25;
        state.angular.y = 1.;
        state.joints.velocity[0] = 2.;
        // At (1,0,-0.25) relative to the root, velocity is (0,2,-1).
        let loads = robot.ground_loads(&state, GROUND).unwrap();
        assert_eq!(loads.contacts, 1);
        assert_eq!(loads.max_depth, 0.25);
        assert_eq!(loads.effort, [0., -6., 12., -1.5, -12., -6., -6.]);
    }

    #[test]
    fn box_contacts_sum_at_an_offset() {
        let (mut robot, state) = fixture();
        robot.links[1].collisions[0].shape = crate::urdf::Shape::Box {
            size: Vec3::new(1., 2., 1.),
        };
        let loads = robot.ground_loads(&state, GROUND).unwrap();
        assert_eq!(loads.contacts, 4);
        assert_eq!(loads.effort, [0., 0., 40., 0., -40., 0., 0.]);
    }

    #[test]
    fn mesh_contacts_use_loaded_vertices_only() {
        let (mut robot, state) = fixture();
        let mesh = |vertices| Shape::Mesh {
            filename: "tool.obj".into(),
            scale: Vec3::new(-2., 1., 0.5),
            vertices,
        };
        robot.links[1].collisions[0].shape = mesh(vec![]);
        assert_eq!(robot.ground_loads(&state, GROUND).unwrap().contacts, 0);
        robot.links[1].collisions[0].shape = mesh(vec![Vec3::new(1., 0., -1.), Vec3::Z]);
        let loads = robot.ground_loads(&state, GROUND).unwrap();
        assert_eq!(loads.contacts, 1);
        assert_eq!(loads.effort, [0., 0., 10., 0., 10., 0., 0.]);
    }

    #[test]
    fn sample_budget_includes_nonpenetrating_vertices_across_links() {
        let (mut robot, state) = fixture();
        let mesh = |n| Shape::Mesh {
            filename: "fixture.stl".into(),
            scale: Vec3::new(1., 1., 1.),
            vertices: (0..n).map(|i| Vec3::new(i as f64, 0., 1.)).collect(),
        };
        robot.links[0].collisions.push(crate::urdf::Collider {
            origin: Frame::IDENTITY,
            shape: mesh(MAX_MESH_SAMPLES - 1),
        });
        robot.links[1].collisions[0].shape = mesh(1);
        assert_eq!(robot.ground_loads(&state, GROUND).unwrap().contacts, 0);
        robot.links[1].collisions[0].shape = mesh(2);
        assert!(robot.ground_loads(&state, GROUND).is_err());
    }

    #[test]
    fn low_slip_regularization_and_no_adhesion() {
        let (robot, mut state) = fixture();
        state.linear.x = -0.5;
        let loads = robot.ground_loads(&state, GROUND).unwrap();
        assert_eq!(loads.effort[0], 2.5);
        state.linear.z = 6.;
        let loads = robot.ground_loads(&state, GROUND).unwrap();
        assert_eq!(loads.effort, [0.; 7]);
        assert_eq!(loads.contacts, 1);
        state.root.position.z = 1.;
        let loads = robot.ground_loads(&state, GROUND).unwrap();
        assert_eq!(loads.contacts, 0);
        assert_eq!(loads.max_depth, 0.);
    }

    #[test]
    fn invalid_parameters_and_velocities_fail_even_without_contact() {
        let (robot, mut state) = fixture();
        state.root.position.z = 3.;
        for ground in [
            Ground {
                slip_speed: 0.,
                ..GROUND
            },
            Ground {
                damping: -1.,
                ..GROUND
            },
            Ground {
                friction: f64::INFINITY,
                ..GROUND
            },
            Ground {
                height: f64::NAN,
                ..GROUND
            },
            Ground {
                stiffness: -1.,
                ..GROUND
            },
        ] {
            assert!(robot.ground_loads(&state, ground).is_err());
        }
        state.joints.velocity.clear();
        assert!(robot.ground_loads(&state, GROUND).is_err());
    }
}
