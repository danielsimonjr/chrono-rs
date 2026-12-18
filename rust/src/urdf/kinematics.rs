//! URDF kinematics with the parent-to-joint origin and local joint axis
//! conventions used in src/chrono_parsers/urdf/ChParserURDF.cpp.
use super::{Kind, Result, Robot};
use crate::math::{Frame, Quat, Vec3};

fn valid_pose(frame: Frame) -> bool {
    frame.position.is_finite() && (frame.rotation.norm() - 1.0).abs() <= 1e-10
}

impl Robot {
    // Links and joints are publicly editable. Recheck topology before using
    // the cached traversal order, and build the reverse path for Jacobians.
    pub(super) fn incoming_joints(&self) -> Result<Vec<Option<usize>>> {
        if self.root >= self.links.len()
            || self.links.len() != self.joints.len() + 1
            || self.order.len() != self.joints.len()
        {
            return Err("invalid URDF tree dimensions or root".into());
        }
        let mut incoming = vec![None; self.links.len()];
        for &id in &self.order {
            let joint = self.joints.get(id).ok_or("invalid URDF joint order")?;
            if joint.parent >= incoming.len()
                || joint.child >= incoming.len()
                || (joint.parent != self.root && incoming[joint.parent].is_none())
                || joint.child == self.root
                || incoming[joint.child].is_some()
            {
                return Err(format!("invalid URDF tree at joint {}", joint.name));
            }
            if !valid_pose(joint.origin)
                || !joint.axis.is_finite()
                || (joint.kind != Kind::Fixed && joint.axis.norm() < f64::MIN_POSITIVE)
                || joint.limits.is_some() != matches!(joint.kind, Kind::Revolute | Kind::Prismatic)
                || joint
                    .limits
                    .is_some_and(|(lo, hi)| !lo.is_finite() || !hi.is_finite() || lo > hi)
            {
                return Err(format!(
                    "invalid geometry or limits at joint {}",
                    joint.name
                ));
            }
            incoming[joint.child] = Some(id);
        }
        Ok(incoming)
    }

    /// World pose per link. Supply one coordinate per joint in declaration
    /// order, including zero for fixed joints. Angles are radians and
    /// prismatic travel is in metres. Position bounds are inclusive.
    pub fn forward(&self, root: Frame, q: &[f64]) -> Result<Vec<Frame>> {
        if !valid_pose(root) || q.len() != self.joints.len() {
            return Err("invalid root frame or URDF coordinate count".into());
        }
        self.incoming_joints()?;
        let mut poses = vec![Frame::IDENTITY; self.links.len()];
        poses[self.root] = root;
        for &id in &self.order {
            let joint = &self.joints[id];
            let value = q[id];
            if !value.is_finite()
                || (joint.kind == Kind::Fixed && value != 0.0)
                || joint.limits.is_some() != matches!(joint.kind, Kind::Revolute | Kind::Prismatic)
                || joint
                    .limits
                    .is_some_and(|(lo, hi)| value < lo || value > hi)
            {
                return Err(format!("invalid coordinate for joint {}", joint.name));
            }
            let origin = poses[joint.parent] * joint.origin;
            let pose = match joint.kind {
                Kind::Fixed => origin,
                Kind::Continuous | Kind::Revolute => Frame::new(
                    origin.position,
                    origin.rotation * Quat::from_axis_angle(joint.axis, value),
                ),
                Kind::Prismatic => Frame {
                    position: origin.transform_point(joint.axis.normalized() * value),
                    rotation: origin.rotation,
                },
            };
            if !valid_pose(pose) {
                return Err(format!("world pose overflow at joint {}", joint.name));
            }
            poses[joint.child] = pose;
        }
        Ok(poses)
    }

    /// Geometric Jacobian of a point in the selected link's local frame,
    /// using link poses returned by [Self::forward]. Each joint contributes
    /// one world-space column [vx, vy, vz, ωx, ωy, ωz]. Fixed joints and
    /// joints outside the root-to-link path have zero columns.
    pub fn jacobian(&self, poses: &[Frame], link: usize, point: Vec3) -> Result<Vec<[f64; 6]>> {
        if poses.len() != self.links.len()
            || link >= poses.len()
            || !point.is_finite()
            || !poses.iter().copied().all(valid_pose)
        {
            return Err("invalid link, local point or URDF pose array".into());
        }
        let incoming = self.incoming_joints()?;
        let offset = poses[link].rotation.rotate(point);
        if !(poses[link].position + offset).is_finite() {
            return Err("world point overflow".into());
        }
        let mut columns = vec![[0.; 6]; self.joints.len()];
        let mut child = link;
        while let Some(id) = incoming[child] {
            let joint = &self.joints[id];
            child = joint.parent;
            let pivot = poses[child] * joint.origin;
            let axis = pivot.rotation.rotate(joint.axis.normalized());
            let (linear, angular) = match joint.kind {
                Kind::Fixed => continue,
                Kind::Prismatic => (axis, Vec3::ZERO),
                Kind::Continuous | Kind::Revolute => {
                    let arm = (poses[link].position - pivot.position) + offset;
                    (axis.cross(arm), axis)
                }
            };
            if !linear.is_finite() || !angular.is_finite() {
                return Err(format!("Jacobian overflow at joint {}", joint.name));
            }
            columns[id] = [
                linear.x, linear.y, linear.z, angular.x, angular.y, angular.z,
            ];
        }
        Ok(columns)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // The parent of the first joint is declared later in the joint list.
    const ARM: &str = r#"<robot name="arm">
        <link name="tool"/><link name="base"/><link name="arm"/>
        <link name="slide"/><link name="sibling"/><link name="wrist"/>
        <joint name="extension" type="prismatic">
            <parent link="arm"/><child link="slide"/>
            <origin xyz="1 0 0" rpy="0 0.5 0"/>
            <axis xyz="1 0 0"/><limit lower="0" upper="2" effort="10" velocity="2"/>
        </joint>
        <joint name="shoulder" type="revolute">
            <parent link="base"/><child link="arm"/>
            <origin xyz="0 1 0" rpy="0.3 0.1 -0.2"/>
            <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="2"/>
        </joint>
        <joint name="spin" type="continuous">
            <parent link="slide"/><child link="wrist"/>
            <axis xyz="0 1 0"/>
        </joint>
        <joint name="mount" type="fixed">
            <parent link="wrist"/><child link="tool"/>
            <origin xyz="0 0 0.5" rpy="0.2 0 0"/>
        </joint>
        <joint name="branch" type="continuous">
            <parent link="base"/><child link="sibling"/>
            <axis xyz="1 0 0"/>
        </joint>
    </robot>"#;

    #[test]
    fn jacobian_agrees_with_position_and_orientation_differences() {
        let robot = Robot::parse(ARM).unwrap();
        let root = Frame::new(Vec3::new(1., 2., -3.), Quat::from_axis_angle(Vec3::Y, 0.7));
        let q = [0.4, -0.6, 7.3, 0., 0.1];
        let poses = robot.forward(root, &q).unwrap();
        assert_eq!(poses[robot.root], root);
        let tool = robot.links.iter().position(|l| l.name == "tool").unwrap();
        let point = Vec3::new(0.3, 0.5, 0.4);
        let columns = robot.jacobian(&poses, tool, point).unwrap();
        assert_eq!(columns[3], [0.; 6]);
        assert_eq!(columns[4], [0.; 6]);
        assert_eq!(
            robot.jacobian(&poses, robot.root, point).unwrap(),
            vec![[0.; 6]; 5]
        );
        let h = 1e-6;
        for i in [0, 1, 2, 4] {
            let sample = |offset| {
                let mut coordinates = q;
                coordinates[i] += offset;
                robot.forward(root, &coordinates).unwrap()[tool]
            };
            let plus = sample(h);
            let minus = sample(-h);
            let v = (plus.transform_point(point) - minus.transform_point(point)) / (2.0 * h);
            // The world rotation over 2h has quaternion vector ωh + O(h³).
            let w = (plus.rotation * minus.rotation.conjugate()).vector() / h;
            for (analytic, numeric) in columns[i].iter().zip([v.x, v.y, v.z, w.x, w.y, w.z]) {
                assert!(
                    (analytic - numeric).abs() < 1e-8,
                    "joint {i}: {analytic} vs {numeric}"
                );
            }
        }
    }

    #[test]
    fn initial_origin_rotates_joint_axis_before_motion() {
        let robot = Robot::parse(
            r#"<robot name="slider">
            <link name="tip"/><link name="base"/>
            <joint name="slide" type="prismatic">
                <parent link="base"/><child link="tip"/>
                <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/>
                <axis xyz="1 0 0"/><limit lower="0" upper="2" effort="10" velocity="2"/>
            </joint>
        </robot>"#,
        )
        .unwrap();
        let poses = robot.forward(Frame::IDENTITY, &[2.]).unwrap();
        assert!((poses[robot.joints[0].child].position - Vec3::new(1., 2., 0.)).norm() < 1e-12);
    }

    #[test]
    fn invalid_limits_frames_and_edited_trees_are_rejected() {
        let mut robot = Robot::parse(ARM).unwrap();
        let root = Frame::IDENTITY;
        let q = [0.; 5];
        let poses = robot.forward(root, &q).unwrap();
        assert!(robot.forward(root, &q[..4]).is_err());
        for (i, value) in [(0, -0.01), (1, 1.01), (2, f64::NAN), (3, 0.01)] {
            let mut invalid = q;
            invalid[i] = value;
            assert!(robot.forward(root, &invalid).is_err());
        }
        let bad_root = Frame {
            rotation: Quat::new(0., 0., 0., 0.),
            ..root
        };
        assert!(robot.forward(bad_root, &q).is_err());
        assert!(robot.jacobian(&poses, poses.len(), Vec3::ZERO).is_err());
        assert!(robot.jacobian(&poses[..2], 0, Vec3::ZERO).is_err());
        assert!(robot.jacobian(&poses, 0, Vec3::X * f64::NAN).is_err());
        let limits = robot.joints[0].limits.take();
        assert!(robot.forward(root, &q).is_err());
        robot.joints[0].limits = limits;
        robot.joints[1].parent = robot.joints[0].child;
        assert!(robot.forward(root, &q).is_err());
        assert!(robot.jacobian(&poses, 0, Vec3::ZERO).is_err());
        robot.root = usize::MAX;
        assert!(robot.forward(root, &q).is_err());
    }
}
