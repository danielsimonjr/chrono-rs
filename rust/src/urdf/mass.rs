//! Fixed- and floating-base inertia from link center-of-mass Jacobians.

use super::{Result, Robot};
use crate::math::{Frame, Vec3};

impl Robot {
    /// Dense row-major joint-space mass matrix at the supplied coordinates.
    /// Rows and columns follow joint declaration order, including zeros for
    /// fixed joints. A fixed descendant still loads all its moving ancestors.
    /// Links without inertia contribute nothing. Limited to 512 joints.
    pub fn mass_matrix(&self, root: Frame, q: &[f64]) -> Result<Vec<f64>> {
        self.assemble_mass(root, q, false)
    }

    /// Dense row-major floating-base mass matrix of size (6 + joint count)
    /// squared. Generalized velocities are the root origin's linear XYZ and
    /// angular XYZ velocity in world axes, then joint rates in declaration
    /// order. Fixed joint rows and columns remain zero. Supply only the joint
    /// coordinates in q, as for [Self::mass_matrix]. Limited to 512 joints.
    pub fn floating_mass_matrix(&self, root: Frame, q: &[f64]) -> Result<Vec<f64>> {
        self.assemble_mass(root, q, true)
    }

    fn assemble_mass(&self, root: Frame, q: &[f64], floating: bool) -> Result<Vec<f64>> {
        if self.joints.len() > 512 {
            return Err("URDF mass matrix supports at most 512 joints".into());
        }
        if !root.position.is_finite() {
            return Err("invalid URDF root position".into());
        }
        // A common translation cancels out of each moment arm. Remove it
        // before the traversal to preserve small offsets far from the origin.
        let poses = self.forward(
            Frame {
                position: Vec3::ZERO,
                ..root
            },
            q,
        )?;
        let base = if floating { 6 } else { 0 };
        let n = self.joints.len() + base;
        let mut matrix = vec![0.; n * n];
        let mut active = Vec::new();
        for (link_id, link) in self.links.iter().enumerate() {
            let Some(part) = link.inertial else { continue };
            part.validate()?;
            if part.mass == 0. || (!floating && link_id == self.root) {
                continue;
            }

            // Jv is in world axes. Rotate Jw into the inertial frame so the
            // full URDF tensor, including products of inertia, applies directly.
            let to_local = (poses[link_id].rotation * part.origin.rotation).conjugate();
            let tensor = part.inertia.map(|[x, y, z]| Vec3::new(x, y, z));
            active.clear();
            if floating {
                // The recentered world COM is the lever arm from the root.
                // A unit root rotation contributes e × arm to COM velocity.
                let arm = poses[link_id].transform_point(part.origin.position);
                for (id, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                    active.push((id, axis, Vec3::ZERO));
                    active.push((3 + id, axis.cross(arm), to_local.rotate(axis)));
                }
            }
            for (id, [vx, vy, vz, wx, wy, wz]) in self
                .jacobian(&poses, link_id, part.origin.position)?
                .into_iter()
                .enumerate()
            {
                let v = Vec3::new(vx, vy, vz);
                let w = Vec3::new(wx, wy, wz);
                if v != Vec3::ZERO || w != Vec3::ZERO {
                    active.push((base + id, v, to_local.rotate(w)));
                }
            }

            // Sum m Jvᵀ Jv + Jwᵀ I Jw over links, mirroring one triangle.
            for (k, &(i, vi, wi)) in active.iter().enumerate() {
                let [x, y, z] = tensor.map(|row| row.dot(wi));
                let momentum = Vec3::new(x, y, z);
                for &(j, vj, wj) in &active[..=k] {
                    matrix[i * n + j] += part.mass * vi.dot(vj) + momentum.dot(wj);
                    matrix[j * n + i] = matrix[i * n + j];
                }
            }
        }
        if matrix.iter().any(|entry| !entry.is_finite()) {
            return Err("URDF mass matrix overflow".into());
        }
        Ok(matrix)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    const ARM: &str = r#"<robot name="arm">
        <link name="base"/><link name="arm"/><link name="slide"/>
        <link name="tool"><inertial>
            <mass value="2"/>
            <origin xyz="1 0 0" rpy="0 1.5707963267948966 0"/>
            <inertia ixx="1" iyy="2" izz="2" ixy="0" ixz="0" iyz="0"/>
        </inertial></link>
        <joint name="mount" type="fixed"><parent link="slide"/><child link="tool"/></joint>
        <joint name="travel" type="prismatic">
            <parent link="arm"/><child link="slide"/>
            <axis xyz="0 1 0"/><limit lower="0" upper="2"/>
        </joint>
        <joint name="shoulder" type="continuous">
            <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
        </joint>
    </robot>"#;

    #[test]
    fn offset_payload_loads_ancestors_independently_of_root_pose() {
        let robot = Robot::parse(ARM).unwrap();
        for root in [
            Frame::IDENTITY,
            Frame::new(Vec3::X * 1e20, Quat::from_axis_angle(Vec3::Y, 0.6)),
        ] {
            for travel in [0., 0.5, 2.] {
                // In the arm frame Jv_slide = Y and Jv_spin = (-travel,1,0).
                // The inertial origin rotates local X onto the spin axis.
                let m = robot.mass_matrix(root, &[0., travel, 0.3]).unwrap();
                let expected = [0., 0., 0., 0., 2., 2., 0., 2., 3. + 2. * travel * travel];
                for (entry, target) in m.iter().zip(expected) {
                    assert!((entry - target).abs() < 1e-12);
                }
                assert_eq!(m[5], m[7]);
            }
        }
    }

    #[test]
    fn full_inertia_couples_orthogonal_joint_axes() {
        let model = Robot::parse(
            r#"<robot name="gimbal">
            <link name="base"/><link name="ring"/>
            <link name="rotor"><inertial>
                <mass value="3"/><origin rpy="0 0 1.5707963267948966"/>
                <inertia ixx="3" iyy="4" izz="5" ixy="0.1" ixz="0.2" iyz="0.3"/>
            </inertial></link>
            <joint name="z" type="continuous">
                <parent link="base"/><child link="ring"/><axis xyz="0 0 1"/>
            </joint>
            <joint name="x" type="continuous">
                <parent link="ring"/><child link="rotor"/>
            </joint>
        </robot>"#,
        )
        .unwrap();
        // In the rotor's inertial frame the axes are Z and -Y.
        let m = model.mass_matrix(Frame::IDENTITY, &[0., 0.]).unwrap();
        for (entry, target) in m.iter().zip([5., -0.3, -0.3, 4.]) {
            assert!((entry - target).abs() < 1e-12);
        }
    }

    #[test]
    fn rejects_edited_inertia_invalid_coordinates_and_oversized_matrices() {
        let mut model = Robot::parse(ARM).unwrap();
        assert!(model.mass_matrix(Frame::IDENTITY, &[1., 0., 0.]).is_err());
        assert!(model.mass_matrix(Frame::IDENTITY, &[0., 3., 0.]).is_err());
        model.links[3].inertial.as_mut().unwrap().inertia[1][2] = 0.4;
        assert!(model.mass_matrix(Frame::IDENTITY, &[0.; 3]).is_err());
        model.joints.resize(513, model.joints[0].clone());
        assert!(model.mass_matrix(Frame::IDENTITY, &[0.; 513]).is_err());
    }

    #[test]
    fn bundled_robots_match_inverse_dynamics_without_velocity_or_gravity() {
        use crate::urdf::Kind;
        for text in [
            include_str!("../../../data/robot/robosimian/rs.urdf"),
            include_str!("../../../data/robot/r2d2/r2d2.urdf"),
        ] {
            let robot = Robot::parse(text).unwrap();
            let n = robot.joints.len();
            let root = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Y, 0.31));
            let mut q = vec![0.; n];
            let mut qdd = vec![0.; n];
            for (i, joint) in robot.joints.iter().enumerate() {
                if joint.kind == Kind::Fixed {
                    continue;
                }
                let coordinate = (i as f64).cos() * 0.2;
                q[i] = joint
                    .limits
                    .map_or(coordinate, |(a, b)| coordinate.clamp(a, b));
                qdd[i] = (i + 1) as f64 * 0.1;
            }
            let mass = robot.mass_matrix(root, &q).unwrap();
            let efforts = robot
                .inverse_dynamics(root, &q, &vec![0.; n], &qdd, Vec3::ZERO)
                .unwrap();
            for (row, expected) in mass.chunks_exact(n).zip(efforts) {
                let actual: f64 = row.iter().zip(&qdd).map(|(m, a)| m * a).sum();
                assert!((actual - expected).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn floating_single_link_includes_root_mass_and_parallel_axis_shift() {
        let model = Robot::parse(
            r#"<robot name="base"><link name="body"><inertial>
            <mass value="2"/><origin xyz="1 0 0"/>
            <inertia ixx="3" iyy="4" izz="5" ixy="0" ixz="0" iyz="0"/>
        </inertial></link></robot>"#,
        )
        .unwrap();
        let rotation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        let root = Frame::new(Vec3::Y * 1e20, rotation);
        let m = model.floating_mass_matrix(root, &[]).unwrap();
        assert_eq!(
            m,
            model
                .floating_mass_matrix(Frame::new(Vec3::ZERO, rotation), &[])
                .unwrap()
        );
        // The COM offset is world Y. Unit spin about X gives +Z velocity,
        // and unit spin about Z gives -X velocity.
        let expected = [
            [2., 0., 0., 0., 0., -2.],
            [0., 2., 0., 0., 0., 0.],
            [0., 0., 2., 2., 0., 0.],
            [0., 0., 2., 6., 0., 0.],
            [0., 0., 0., 0., 3., 0.],
            [-2., 0., 0., 0., 0., 7.],
        ];
        assert_eq!(m.len(), 36);
        for (&entry, target) in m.iter().zip(expected.into_iter().flatten()) {
            assert!((entry - target).abs() < 1e-12);
        }
    }

    #[test]
    fn floating_payload_couples_base_to_ancestor_joints() {
        let model = Robot::parse(ARM).unwrap();
        let q = [0., 0.5, 0.];
        let m = model.floating_mass_matrix(Frame::IDENTITY, &q).unwrap();
        let fixed = model.mass_matrix(Frame::IDENTITY, &q).unwrap();
        assert_eq!(m.len(), 81);
        for i in 0..9 {
            assert_eq!(m[i * 9 + 6], 0.);
            for j in 0..9 {
                assert_eq!(m[i * 9 + j], m[j * 9 + i]);
                if i >= 6 && j >= 6 {
                    assert_eq!(m[i * 9 + j], fixed[(i - 6) * 3 + j - 6]);
                }
            }
        }
        // Only the payload carries mass. Slide is +Y. Both the root Z spin
        // and shoulder spin have the same pivot and angular axis.
        assert_eq!(m[9 + 7], 2.);
        assert_eq!(m[8], -1.);
        assert_eq!(m[9 + 8], 2.);
        assert_eq!(&m[5 * 9..6 * 9], &m[8 * 9..9 * 9]);
    }
}
