//! Penalty contact between explicitly selected links in the same tree.
use super::{pair, Result, Robot, SelfContact, SelfLoads};
use crate::math::{Frame, Vec3};
use std::collections::BTreeSet;

const MAX_PAIRS: usize = 250_000;
const MAX_LINK_VISITS: usize = 4_000_000;

impl SelfContact {
    fn check(&self, robot: &Robot) -> Result<()> {
        if !self.stiffness.is_finite()
            || self.stiffness <= 0.
            || !self.damping.is_finite()
            || self.damping < 0.
            || !self.friction.is_finite()
            || self.friction < 0.
            || !self.slip_speed.is_finite()
            || self.slip_speed <= 0.
        {
            return Err("invalid self-contact parameters".into());
        }
        if self.pairs.len() > MAX_PAIRS {
            return Err("self-contact link pair limit exceeded".into());
        }
        let mut remaining = MAX_PAIRS;
        let mut seen = BTreeSet::new();
        for &(a, b) in &self.pairs {
            if a == b || a >= robot.links.len() || b >= robot.links.len() {
                return Err("expected distinct valid self-contact link indices".into());
            }
            if !seen.insert((a.min(b), a.max(b))) {
                return Err("duplicate self-contact link pair".into());
            }
            remaining = robot.links[a]
                .collisions
                .len()
                .checked_mul(robot.links[b].collisions.len())
                .and_then(|work| remaining.checked_sub(work))
                .ok_or("self-contact collider pair limit exceeded")?;
        }
        Ok(())
    }

    // Force on B for the velocity of B relative to A at a common point.
    fn force_on_b(&self, normal: Vec3, depth: f64, velocity: Vec3) -> Result<Vec3> {
        let normal_speed = velocity.dot(normal);
        let magnitude = self.stiffness * depth - self.damping * normal_speed;
        let tangent = velocity - normal * normal_speed;
        let slip = tangent.norm();
        if !magnitude.is_finite() || !slip.is_finite() {
            return Err("self-contact velocity or force overflow".into());
        }
        if magnitude <= 0. {
            return Ok(Vec3::ZERO);
        }
        let friction = (tangent / slip.max(self.slip_speed)) * self.friction;
        let force = (normal - friction) * magnitude;
        if !force.is_finite() {
            return Err("self-contact force overflow".into());
        }
        Ok(force)
    }
}

fn world_pose(link: Frame, origin: Frame) -> Result<Frame> {
    if !origin.position.is_finite()
        || !origin.rotation.is_finite()
        || (origin.rotation.norm() - 1.).abs() > 1e-10
    {
        return Err("invalid self-contact collider origin".into());
    }
    let pose = link * origin;
    if !pose.position.is_finite() {
        return Err("self-contact collider position overflow".into());
    }
    Ok(pose)
}

impl Robot {
    /// Joint loads from explicit link pairs. No base wrench is needed because
    /// both forces act at the same midpoint. Common base motion cancels.
    /// At most 250,000 link pairs, 250,000 collider pairs and four million
    /// link visits across contact Jacobians are supported per query.
    /// Meshes need attached triangle data. An explicit pair of meshes
    /// requires a positive sweep radius on at least one link. Two zero
    /// radii are an error here. The rigid-body system skips such pairs.
    /// Sphere, box and cylinder contacts include the mesh link's sweep
    /// on either side of the triangle surface.
    /// Each query allows 2^24 units of mesh work. Mesh-primitive pairs
    /// charge vertices and faces. Mesh pairs charge both vertex lists
    /// for bounds, then preparation and traversal for overlapping bounds.
    pub fn self_loads(
        &self,
        root: Frame,
        q: &[f64],
        qd: &[f64],
        config: &SelfContact,
    ) -> Result<SelfLoads> {
        config.check(self)?;
        self.validate_rates(qd)?;
        if !root.position.is_finite() {
            return Err("invalid self-contact base position".into());
        }
        let poses = self.forward(
            Frame {
                position: Vec3::ZERO,
                ..root
            },
            q,
        )?;
        let mut loads = SelfLoads {
            contacts: 0,
            max_depth: 0.,
            effort: vec![0.; self.joints.len()],
        };
        let mut query = pair::Query::new(self);
        let max_contacts = MAX_LINK_VISITS / self.links.len() / 2;
        for &(a, b) in &config.pairs {
            if self.links[b].collisions.is_empty() {
                continue;
            }
            for (i, ca) in self.links[a].collisions.iter().enumerate() {
                let fa = world_pose(poses[a], ca.origin)?;
                for (j, cb) in self.links[b].collisions.iter().enumerate() {
                    let fb = world_pose(poses[b], cb.origin)?;
                    for hit in query.contacts((a, i), fa, (b, j), fb)? {
                        if !hit.depth.is_finite() || !hit.normal.is_finite() {
                            return Err("invalid self-contact geometry".into());
                        }
                        if hit.depth >= 0. {
                            continue;
                        }
                        if loads.contacts >= max_contacts {
                            return Err("self-contact Jacobian work limit exceeded".into());
                        }
                        let midpoint = hit.point_a * 0.5 + hit.point_b * 0.5;
                        let jacobian = |i: usize| {
                            self.jacobian(&poses, i, poses[i].inverse_transform_point(midpoint))
                        };
                        let ja = jacobian(a)?;
                        let jb = jacobian(b)?;
                        let relative = ja.iter().zip(&jb).map(|(u, v)| {
                            // A common revolute ancestor moves both points
                            // identically. Avoid subtracting roundoff from two
                            // separate transformations of its lever arm.
                            if u[3..] == v[3..] && u[3..] != [0.; 3] {
                                Vec3::ZERO
                            } else {
                                Vec3::new(v[0] - u[0], v[1] - u[1], v[2] - u[2])
                            }
                        });
                        let velocity = relative
                            .clone()
                            .zip(qd)
                            .fold(Vec3::ZERO, |sum, (col, rate)| sum + col * *rate);
                        let force = config.force_on_b(hit.normal, -hit.depth, velocity)?;
                        for (effort, col) in loads.effort.iter_mut().zip(relative) {
                            *effort += col.dot(force);
                        }
                        loads.contacts += 1;
                        loads.max_depth = loads.max_depth.max(-hit.depth);
                    }
                }
            }
        }
        if !loads.effort.iter().all(|x| x.is_finite()) {
            return Err("self-contact effort overflow".into());
        }
        Ok(loads)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn fixture() -> (Robot, SelfContact) {
        let robot = Robot::parse(r#"<robot name="pair">
          <link name="base"/><link name="carrier"/>
          <link name="a"><collision><geometry><sphere radius="1"/></geometry></collision></link>
          <link name="slide"/>
          <link name="b"><collision><geometry><sphere radius="1"/></geometry></collision></link>
          <joint name="yaw" type="continuous"><parent link="base"/><child link="carrier"/><axis xyz="0 0 1"/></joint>
          <joint name="x" type="prismatic"><parent link="carrier"/><child link="a"/><limit lower="-2" upper="2"/></joint>
          <joint name="y" type="prismatic"><parent link="carrier"/><child link="slide"/>
            <origin xyz="1.5 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
          <joint name="spin" type="continuous"><parent link="slide"/><child link="b"/><axis xyz="0 0 1"/></joint>
        </robot>"#).unwrap();
        (
            robot,
            SelfContact {
                pairs: vec![(2, 4)],
                stiffness: 20.,
                damping: 2.,
                friction: 0.5,
                slip_speed: 1.,
            },
        )
    }

    #[test]
    fn midpoint_wrench_cancels_on_shared_ancestors_and_survives_pair_reversal() {
        let (robot, mut config) = fixture();
        let root = Frame::new(Vec3::X * 1e20, Quat::from_axis_angle(Vec3::Y, 0.6));
        for pair in [(2, 4), (4, 2)] {
            config.pairs[0] = pair;
            let loads = robot
                .self_loads(root, &[0.3, 0., 0., 0.], &[1e12, 1., 0.5, 0.], &config)
                .unwrap();
            assert_eq!(loads.contacts, 1);
            assert!((loads.max_depth - 0.5).abs() < 1e-12);
            // Normal 12, tangent -3 and a 0.75 moment arm about B.
            for (effort, target) in loads.effort.iter().zip([0., -12., -3., 2.25]) {
                assert!((effort - target).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn dry_friction_saturates_and_separating_contacts_do_not_pull() {
        let (robot, mut config) = fixture();
        let run = |q: [f64; 4], qd: [f64; 4], config: &SelfContact| {
            robot.self_loads(Frame::IDENTITY, &q, &qd, config).unwrap()
        };
        let sliding = run([0.; 4], [0., 0., 0., 4.], &config);
        assert_eq!(sliding.effort, [0., -10., 5., -3.75]);
        let separating = run([0.; 4], [0., -10., 0., 4.], &config);
        assert_eq!(separating.contacts, 1);
        assert_eq!(separating.effort, [0.; 4]);
        assert_eq!(run([0., -1., 0., 0.], [0.; 4], &config).contacts, 0);
        config.pairs.clear();
        assert_eq!(run([0.; 4], [0.; 4], &config).contacts, 0);
    }

    fn arm() -> (Robot, SelfContact) {
        let robot = Robot::parse(
            r#"<robot name="hinge">
            <link name="base"><collision><origin xyz="0 0 0.25"/>
                <geometry><mesh filename="plate.obj" scale="-4 4 1"/></geometry></collision></link>
            <link name="arm"><collision><origin xyz="2 0 0"/>
                <geometry><sphere radius="0.75"/></geometry></collision></link>
            <joint name="pivot" type="continuous"><parent link="base"/><child link="arm"/>
                <origin xyz="0 0 0.75"/><axis xyz="0 1 0"/></joint>
        </robot>"#,
        )
        .unwrap();
        (
            robot,
            SelfContact {
                pairs: vec![(0, 1)],
                stiffness: 20.,
                damping: 2.,
                friction: 0.5,
                slip_speed: 1.,
            },
        )
    }

    fn plate() -> crate::surface::TriangleMesh {
        crate::surface::TriangleMesh::from_obj("v -1 -1 0\nv 1 -1 0\nv 1 1 0\nv -1 1 0\nf 1 2 3 4")
            .unwrap()
    }

    #[test]
    fn scaled_plate_and_sphere_use_the_common_midpoint_for_joint_torque() {
        let (mut robot, mut config) = arm();
        robot.attach_mesh("plate.obj", &plate()).unwrap();
        let root = Frame::new(1e20 * Vec3::Z, Quat::from_axis_angle(Vec3::X, 0.6));
        for pair in [(0, 1), (1, 0)] {
            config.pairs[0] = pair;
            let loads = robot.self_loads(root, &[0.], &[0.2], &config).unwrap();
            assert_eq!(loads.contacts, 1);
            assert!((loads.max_depth - 0.25).abs() < 1e-12);
            // Relative velocity is (-0.125, 0, -0.4) in the root frame.
            // Normal force 5.8 N and friction +0.3625 N both oppose
            // rotation about Y at the midpoint arm (2, 0, -0.625).
            let moment = -2. * 5.8 - 0.625 * 0.3625;
            assert!((loads.effort[0] - moment).abs() < 1e-11);
        }
    }

    #[test]
    fn swept_mesh_loads_on_a_flat_cylinder_cap() {
        let (mut robot, mut config) = arm();
        robot.links[1].collisions[0].shape = crate::urdf::Shape::Cylinder {
            radius: 0.5,
            length: 0.75,
        };
        robot.attach_mesh("plate.obj", &plate()).unwrap();
        let loads = |robot: &Robot, config: &SelfContact| {
            robot
                .self_loads(Frame::IDENTITY, &[0.], &[0.], config)
                .unwrap()
        };
        assert_eq!(loads(&robot, &config).contacts, 0);
        robot.set_mesh_sweep_radius(0, 0.25).unwrap();
        for pair in [(0, 1), (1, 0)] {
            config.pairs[0] = pair;
            let result = loads(&robot, &config);
            assert_eq!(result.contacts, 4);
            assert!((result.max_depth - 0.125).abs() < 1e-12);
            // Four 2.5 N forces on the flat cap act 2 m from the hinge on average.
            assert!((result.effort[0] + 20.).abs() < 1e-10);
        }
    }

    #[test]
    fn selected_pairs_reject_missing_stale_and_unsupported_colliders_even_far_apart() {
        use crate::urdf::Shape;
        let (mut robot, config) = arm();
        robot.links[1].collisions[0].origin.position = 100. * Vec3::Z;
        let loads = |robot: &Robot| robot.self_loads(Frame::IDENTITY, &[0.], &[0.], &config);
        assert!(loads(&robot).is_err());
        robot.attach_mesh("plate.obj", &plate()).unwrap();
        assert_eq!(loads(&robot).unwrap().contacts, 0);
        let probe = robot.links[1].collisions[0].shape.clone();
        robot.links[1].collisions[0].shape = robot.links[0].collisions[0].shape.clone();
        assert!(loads(&robot).is_err());
        robot.links[1].collisions[0].shape = Shape::Unsupported;
        assert!(loads(&robot).is_err());
        robot.links[1].collisions[0].shape = probe;
        let Shape::Mesh { vertices, .. } = &mut robot.links[0].collisions[0].shape else {
            unreachable!()
        };
        vertices[0].x += 0.5;
        assert!(loads(&robot).is_err());

        // Ground sampling can retain all three distinct vertices even
        // when there are too many faces for the rigid narrow phase.
        let oversized = crate::surface::TriangleMesh::new(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            vec![[0, 1, 2]; crate::geometry::CollisionMesh::MAX_ELEMENTS + 1],
        )
        .unwrap();
        robot.attach_mesh("plate.obj", &oversized).unwrap();
        assert!(loads(&robot).is_err());
    }

    #[test]
    fn invalid_parameters_and_pair_indices_fail() {
        let (robot, mut config) = fixture();
        let invalid = |config: &SelfContact| {
            robot
                .self_loads(Frame::IDENTITY, &[0.; 4], &[0.; 4], config)
                .is_err()
        };
        for pairs in [
            vec![(2, 2)],
            vec![(2, 5)],
            vec![(2, 4), (4, 2)],
            vec![(2, 4), (2, 4)],
        ] {
            config.pairs = pairs;
            assert!(invalid(&config));
        }
        config.pairs.clear();
        config.slip_speed = 0.;
        assert!(invalid(&config));
        config.slip_speed = 1.;
        config.friction = f64::NAN;
        assert!(invalid(&config));
        config.friction = 0.;
        config.stiffness = f64::INFINITY;
        assert!(invalid(&config));
        config.stiffness = 1.;
        config.damping = -1.;
        assert!(invalid(&config));
    }

    #[test]
    fn excessive_collider_cross_product_rejected_before_detection() {
        let (mut robot, config) = fixture();
        for i in [2, 4] {
            let shape = robot.links[i].collisions[0].clone();
            robot.links[i].collisions.resize(501, shape);
        }
        assert!(robot
            .self_loads(Frame::IDENTITY, &[0.; 4], &[0.; 4], &config)
            .is_err());
    }
}
