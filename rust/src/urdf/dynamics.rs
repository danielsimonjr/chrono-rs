//! Fixed-base forward dynamics in independent URDF joint coordinates.

use super::{Kind, Result, Robot};
use crate::{
    dense::{Cholesky, MAX_DOF},
    math::{Frame, Vec3},
};

impl Robot {
    pub(super) fn active_joints(&self) -> Vec<usize> {
        self.joints
            .iter()
            .enumerate()
            .filter_map(|(id, joint)| (joint.kind != Kind::Fixed).then_some(id))
            .collect()
    }

    pub(super) fn reduced_mass(
        &self,
        root: Frame,
        q: &[f64],
        active: &[usize],
    ) -> Result<Vec<f64>> {
        let n = self.joints.len();
        let size = active.len();
        if size > MAX_DOF {
            return Err(format!(
                "forward dynamics supports at most {MAX_DOF} moving joints"
            ));
        }
        let mass = self.mass_matrix(root, q)?;
        // A fixed attachment contributes inertia to its moving ancestors,
        // but its own zero row and column must be excluded from the solve.
        let mut reduced = Vec::with_capacity(size * size);
        for &i in active {
            for &j in active {
                reduced.push(mass[i * n + j]);
            }
        }
        Ok(reduced)
    }

    pub(super) fn joint_factor(reduced: &[f64]) -> Result<Cholesky> {
        let size = reduced.len().isqrt();
        let factor =
            Cholesky::new(reduced).map_err(|_| "singular or invalid moving-joint mass matrix")?;
        // Roundoff can leave a tiny positive pivot for redundant joints.
        // Compare to each coordinate's own inertia, since units can differ.
        for i in 0..size {
            let diagonal = i * size + i;
            if factor.lower()[diagonal].powi(2) <= 64.0 * f64::EPSILON * reduced[diagonal] {
                return Err("numerically singular moving-joint mass matrix".into());
            }
        }
        Ok(factor)
    }

    /// Solve M(q) q̈ = effort − inverse_dynamics(q, q̇, 0, gravity).
    ///
    /// All arrays follow joint declaration order, with zero entries for fixed
    /// joints. The root pose is stationary. Supply net joint torques (N·m) or
    /// forces (N), including any desired friction, damping or actuator limits.
    /// A singular moving-joint mass matrix cannot determine accelerations.
    /// The dense solver supports up to 256 moving joints, subject to the
    /// total joint limit of [Self::mass_matrix].
    pub fn accelerations(
        &self,
        root: Frame,
        q: &[f64],
        qd: &[f64],
        effort: &[f64],
        gravity: Vec3,
    ) -> Result<Vec<f64>> {
        self.validate_rates(qd)?;
        self.validate_rates(effort)?;
        let n = self.joints.len();
        let active = self.active_joints();
        let mut result = vec![0.0; n];
        let bias = self.inverse_dynamics(root, q, qd, &result, gravity)?;
        if active.is_empty() {
            return Ok(result);
        }
        let factor = Self::joint_factor(&self.reduced_mass(root, q, &active)?)?;
        let rhs: Vec<_> = active.iter().map(|&i| effort[i] - bias[i]).collect();
        let solved = factor
            .solve(&rhs)
            .map_err(|_| "nonfinite joint acceleration or effort")?;
        for (id, value) in active.into_iter().zip(solved) {
            result[id] = value;
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    const ARM: &str = r#"<robot name="polar">
        <link name="base"/><link name="rotor"/><link name="slider"/>
        <link name="payload"><inertial>
            <mass value="2"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
        </inertial></link>
        <joint name="angle" type="continuous">
            <parent link="base"/><child link="rotor"/><axis xyz="0 0 1"/>
            <dynamics damping="5" friction="1"/>
        </joint>
        <joint name="mount" type="fixed">
            <parent link="slider"/><child link="payload"/>
        </joint>
        <joint name="radius" type="prismatic">
            <parent link="rotor"/><child link="slider"/><axis xyz="1 0 0"/>
            <limit lower="0" upper="3" effort="100" velocity="10"/>
        </joint>
    </robot>"#;

    #[test]
    fn polar_arm_includes_gravity_coriolis_and_centrifugal_terms() {
        let robot = Robot::parse(ARM).unwrap();
        // At angle 0, r=1, ω=2 and ṙ=3, the angular bias is
        // 2mrṙω + mgr = 44 N·m. The radial bias is -mrω² = -8 N.
        let a = robot
            .accelerations(
                Frame::IDENTITY,
                &[0., 0., 1.],
                &[2., 0., 3.],
                &[50., 0., 6.],
                -10. * Vec3::Y,
            )
            .unwrap();
        assert!((a[0] - 2.).abs() < 1e-12);
        assert_eq!(a[1], 0.);
        assert!((a[2] - 7.).abs() < 1e-12);
    }

    #[test]
    fn coupled_coordinates_recover_commanded_acceleration() {
        let offset = ARM.replace("<inertial>", r#"<inertial><origin xyz="0.2 0.7 0.1"/>"#);
        let robot = Robot::parse(&offset).unwrap();
        let root = Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::X, 0.4));
        let q = [0.3, 0., 0.7];
        let qd = [1.2, 0., -0.1];
        let desired = [2.3, 0., -3.5];
        let gravity = -9.81 * Vec3::Y;
        let effort = robot
            .inverse_dynamics(root, &q, &qd, &desired, gravity)
            .unwrap();
        let a = robot
            .accelerations(root, &q, &qd, &effort, gravity)
            .unwrap();
        for (actual, target) in a.iter().zip(desired) {
            assert!((actual - target).abs() < 1e-10);
        }
    }

    #[test]
    fn massless_free_joint_fails_but_fixed_tree_needs_no_solve() {
        let fixed = r#"<robot name="tree"><link name="base"/><link name="tip"/>
            <joint name="mount" type="fixed"><parent link="base"/><child link="tip"/></joint></robot>"#;
        let run = |xml: &str| {
            Robot::parse(xml).unwrap().accelerations(
                Frame::IDENTITY,
                &[0.],
                &[0.],
                &[0.],
                Vec3::ZERO,
            )
        };
        assert_eq!(run(fixed).unwrap(), [0.]);
        assert!(run(&fixed.replace("fixed", "continuous")).is_err());
    }

    #[test]
    fn coincident_sliders_with_a_massless_intermediate_are_singular() {
        let robot = Robot::parse(
            r#"<robot name="singular">
            <link name="base"/><link name="middle"/>
            <link name="end"><inertial>
                <mass value="2"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
            </inertial></link>
            <joint name="a" type="prismatic">
                <parent link="base"/><child link="middle"/>
                <limit lower="-1" upper="1" effort="10" velocity="10"/>
            </joint>
            <joint name="b" type="prismatic">
                <parent link="middle"/><child link="end"/>
                <limit lower="-1" upper="1" effort="10" velocity="10"/>
            </joint>
        </robot>"#,
        )
        .unwrap();
        let zero = [0.; 2];
        assert_eq!(robot.mass_matrix(Frame::IDENTITY, &zero).unwrap(), [2.; 4]);
        assert!(robot
            .accelerations(Frame::IDENTITY, &zero, &zero, &zero, Vec3::ZERO)
            .is_err());
    }

    #[test]
    fn invalid_rates_and_efforts_are_rejected() {
        let robot = Robot::parse(ARM).unwrap();
        let run = |velocity: &[f64], effort: &[f64]| {
            robot.accelerations(Frame::IDENTITY, &[0., 0., 1.], velocity, effort, Vec3::ZERO)
        };
        let zero = [0.; 3];
        for bad in [&[0., 1., 0.][..], &[0., 0.], &[f64::NAN, 0., 0.]] {
            assert!(run(bad, &zero).is_err());
            assert!(run(&zero, bad).is_err());
        }
    }
}
