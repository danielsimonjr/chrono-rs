//! Mechanical energy of a stationary-base URDF tree.

use super::{Result, Robot};
use crate::math::{Frame, Vec3};

impl Robot {
    /// Kinetic and gravitational potential energy in joules. Potential is
    /// zero at the world origin and includes the stationary root. Massless
    /// links contribute zero. Joint coordinates and rates use declaration
    /// order, with zero entries for fixed joints. The joint count limit of
    /// [Self::mass_matrix] applies.
    pub fn energy(&self, root: Frame, q: &[f64], qd: &[f64], gravity: Vec3) -> Result<(f64, f64)> {
        if !gravity.is_finite() {
            return Err("invalid gravity".into());
        }
        self.validate_rates(qd)?;
        let matrix = self.mass_matrix(root, q)?;
        let n = qd.len();
        let mut kinetic = 0.;
        for (i, &speed) in qd.iter().enumerate() {
            let row = &matrix[i * n..(i + 1) * n];
            let momentum: f64 = row.iter().zip(qd).map(|(m, v)| m * v).sum();
            kinetic += 0.5 * speed * momentum;
        }
        // The mass matrix validates the inertial data but removes the root
        // translation. Potential requires the actual world-space COMs.
        let poses = self.forward(root, q)?;
        let mut potential = 0.;
        for (link, pose) in self.links.iter().zip(poses) {
            if let Some(part) = link.inertial {
                if part.mass > 0. {
                    let com = pose.transform_point(part.origin.position);
                    potential -= part.mass * gravity.dot(com);
                }
            }
        }
        if !kinetic.is_finite() || !potential.is_finite() {
            return Err("URDF energy overflow".into());
        }
        Ok((kinetic, potential))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    const ARM: &str = r#"<robot name="arm">
        <link name="base"><inertial>
            <mass value="3"/><origin xyz="1 0 0"/>
            <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
        </inertial></link>
        <link name="arm"/><link name="carriage"/>
        <link name="tool"><inertial>
            <mass value="2"/><origin xyz="1 0 0"/>
            <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
        </inertial></link>
        <joint name="spin" type="continuous">
            <parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
        </joint>
        <joint name="travel" type="prismatic">
            <parent link="arm"/><child link="carriage"/>
            <axis xyz="0 1 0"/><limit lower="0" upper="2"/>
        </joint>
        <joint name="mount" type="fixed">
            <parent link="carriage"/><child link="tool"/>
        </joint>
    </robot>"#;

    #[test]
    fn coupled_motion_and_stationary_root_in_world_gravity() {
        let robot = Robot::parse(ARM).unwrap();
        let root = Frame::new(
            Vec3::Y * 2.,
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
        );
        let (k, u) = robot
            .energy(root, &[0., 0.5, 0.], &[2., 3., 0.], -Vec3::Y * 10.)
            .unwrap();
        // In base axes tool velocity is (-1,5,0), angular velocity (0,0,2).
        // Base and tool COMs both lie at world y = 3.
        assert!((k - 28.).abs() < 1e-12);
        assert!((u - 150.).abs() < 1e-12);
    }

    #[test]
    fn potential_gradient_matches_static_holding_effort() {
        let robot = Robot::parse(ARM).unwrap();
        let q = [0.4, 0.3, 0.];
        let gravity = Vec3::new(2., -9., 1.);
        let effort = robot
            .inverse_dynamics(Frame::IDENTITY, &q, &[0.; 3], &[0.; 3], gravity)
            .unwrap();
        for i in [0, 1] {
            let potential = |offset| {
                let mut sample = q;
                sample[i] += offset;
                robot
                    .energy(Frame::IDENTITY, &sample, &[0.; 3], gravity)
                    .unwrap()
                    .1
            };
            let h = 1e-5;
            assert!(((potential(h) - potential(-h)) / (2. * h) - effort[i]).abs() < 1e-8);
        }
    }

    #[test]
    fn zero_joint_tree_and_massless_link() {
        let mut model = Robot::parse("<robot name='tree'><link name='base'/></robot>").unwrap();
        let root = Frame::new(Vec3::Z * 2., Quat::IDENTITY);
        assert_eq!(model.energy(root, &[], &[], -Vec3::Z).unwrap(), (0., 0.));
        model.links[0].inertial = Robot::parse(ARM).unwrap().links[0].inertial;
        assert_eq!(model.energy(root, &[], &[], -Vec3::Z).unwrap(), (0., 6.));
        model.links[0].inertial.as_mut().unwrap().mass = 0.;
        assert!(model.energy(root, &[], &[], -Vec3::Z).is_err());
    }

    #[test]
    fn rejects_invalid_rates_gravity_and_overflow() {
        let robot = Robot::parse(ARM).unwrap();
        let check = |rates: &[f64], g| robot.energy(Frame::IDENTITY, &[0.; 3], rates, g);
        assert!(check(&[], Vec3::ZERO).is_err());
        assert!(check(&[0., 0., 1.], Vec3::ZERO).is_err());
        assert!(check(&[f64::NAN, 0., 0.], Vec3::ZERO).is_err());
        assert!(check(&[0.; 3], Vec3::X * f64::INFINITY).is_err());
        assert!(check(&[f64::MAX, 0., 0.], Vec3::ZERO).is_err());
        assert!(check(&[0.; 3], Vec3::X * f64::MAX).is_err());
    }
}
