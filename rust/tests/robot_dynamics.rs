//! Fixed-base robot dynamics in XML joint order, including zero entries for
//! fixed joints. Compare with analytical mechanics and virtual work.

use chrono_rs::{
    math::{Frame, Quat, Vec3},
    urdf::{Kind, Robot},
};

fn near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() < tolerance,
        "{actual} vs {expected}"
    );
}

#[test]
fn fixture_gripper_carries_fixed_tips_and_head_carries_offset_box() {
    let robot = Robot::parse(include_str!("../../data/robot/r2d2/r2d2.urdf")).unwrap();
    let mut q = [0.; 15];
    q[8] = -0.12;
    q[9] = 0.3;
    q[11] = 0.2;
    let root = Frame::IDENTITY;
    let m = robot.mass_matrix(root, &q).unwrap();
    assert_eq!(m.len(), 15 * 15);
    // Each wheel turns about its COM. The extension translates five 50 g
    // bodies. Each finger rotates with a rigidly attached tip. The last
    // moving axis carries the head and a 1 kg box at radius 0.1814 m.
    for i in 0..15 {
        let diagonal = match i {
            2 | 3 | 6 | 7 => 1.,
            8 => 0.25,
            9 | 11 => 2.,
            13 => 2. + 0.1814_f64.powi(2),
            _ => 0.,
        };
        for j in 0..15 {
            near(m[15 * i + j], if i == j { diagonal } else { 0. }, 1e-11);
        }
    }
    let gravity = Vec3::new(-2., -9.81, 0.);
    let efforts = robot
        .inverse_dynamics(root, &q, &[0.; 15], &[0.; 15], gravity)
        .unwrap();
    for (index, &effort) in efforts.iter().enumerate() {
        let expected = match index {
            8 => 0.5,
            13 => 9.81 * 0.1814,
            _ => 0.,
        };
        near(effort, expected, 1e-10);
    }
}

#[test]
fn two_link_arm_matches_lagrange_equations_in_motion() {
    // Unit-length links. Each center of mass lies half a metre from its
    // joint. The second angle is relative to the first link.
    let robot = Robot::parse(
        r#"
        <robot name="arm">
          <link name="base"/>
          <link name="upper">
            <inertial><origin xyz="0.5 0 0"/><mass value="2"/>
              <inertia ixx="0.1" iyy="0.2" izz="0.2" ixy="0" ixz="0" iyz="0"/>
            </inertial>
          </link>
          <link name="lower">
            <inertial><origin xyz="0.5 0 0"/><mass value="3"/>
              <inertia ixx="0.1" iyy="0.3" izz="0.3" ixy="0" ixz="0" iyz="0"/>
            </inertial>
          </link>
          <joint name="shoulder" type="continuous">
            <parent link="base"/><child link="upper"/><axis xyz="0 0 1"/>
          </joint>
          <joint name="elbow" type="continuous">
            <parent link="upper"/><child link="lower"/>
            <origin xyz="1 0 0"/><axis xyz="0 0 1"/>
          </joint>
        </robot>"#,
    )
    .unwrap();
    let root = Frame::new(Vec3::new(1., -2., 3.), Quat::from_axis_angle(Vec3::Z, 0.25));
    let q = [0.45_f64, -0.8_f64];
    let [u, v] = [1.2, -0.7];
    let [a, b] = [-0.3, 1.1];
    let g = 9.81;
    let angle = 0.25 + q[0];
    let (s, c) = q[1].sin_cos();
    let coupling = 1.05 + 1.5 * c;
    let distal_weight = g * 1.5 * (angle + q[1]).cos();
    let expected = [
        (4.75 + 3. * c) * a + coupling * b - 1.5 * s * (2. * u * v + v * v)
            + 4. * g * angle.cos()
            + distal_weight,
        coupling * a + 1.05 * b + 1.5 * s * u * u + distal_weight,
    ];
    let effort = robot
        .inverse_dynamics(root, &q, &[u, v], &[a, b], -g * Vec3::Y)
        .unwrap();
    let acceleration = robot
        .accelerations(root, &q, &[u, v], &expected, -g * Vec3::Y)
        .unwrap();
    for i in 0..2 {
        near(effort[i], expected[i], 1e-10);
        near(acceleration[i], [a, b][i], 1e-10);
    }
}

#[test]
fn robosimian_gravity_equals_potential_gradient() {
    let robot = Robot::parse(include_str!("../../data/robot/robosimian/rs.urdf")).unwrap();
    let root = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::X + Vec3::Z, 0.6));
    let gravity = -9.81 * Vec3::Z;
    let zero = vec![0.; robot.joints.len()];
    let mut q = zero.clone();
    for (i, j) in robot.joints.iter().enumerate() {
        if j.kind != Kind::Fixed {
            q[i] = 0.4 * (i as f64).sin();
        }
    }
    let effort = robot
        .inverse_dynamics(root, &q, &zero, &zero, gravity)
        .unwrap();
    let potential = |state: &[f64]| {
        let poses = robot.forward(root, state).unwrap();
        let total = robot.mass_properties(&poses).unwrap();
        -total.mass * gravity.dot(total.com)
    };
    let h = 1e-5;
    for (i, j) in robot.joints.iter().enumerate() {
        if j.kind == Kind::Fixed {
            assert_eq!(effort[i], 0.);
            continue;
        }
        let position = q[i];
        q[i] = position + h;
        let plus = potential(&q);
        q[i] = position - h;
        let minus = potential(&q);
        q[i] = position;
        near(effort[i], (plus - minus) / (2. * h), 1e-6);
    }
}

#[test]
fn robosimian_mass_matrix_maps_acceleration_to_incremental_effort() {
    let robot = Robot::parse(include_str!("../../data/robot/robosimian/rs.urdf")).unwrap();
    let root = Frame::IDENTITY;
    let gravity = -9.81 * Vec3::Y;
    let n = robot.joints.len();
    let mut q = vec![0.; n];
    let mut qd = q.clone();
    let mut qdd = q.clone();
    for (i, j) in robot.joints.iter().enumerate() {
        if j.kind != Kind::Fixed {
            let phase = i as f64;
            q[i] = 0.4 * phase.cos();
            qd[i] = 0.7 * phase.sin();
            qdd[i] = (phase + 0.5).cos();
        }
    }
    let mass = robot.mass_matrix(root, &q).unwrap();
    let bias = robot
        .inverse_dynamics(root, &q, &qd, &vec![0.; n], gravity)
        .unwrap();
    let effort = robot
        .inverse_dynamics(root, &q, &qd, &qdd, gravity)
        .unwrap();
    let recovered = robot
        .accelerations(root, &q, &qd, &effort, gravity)
        .unwrap();
    assert_eq!(mass.len(), n * n);
    assert_eq!(recovered.len(), n);
    for (i, row) in mass.chunks_exact(n).enumerate() {
        let inertial: f64 = row.iter().zip(&qdd).map(|(m, a)| m * a).sum();
        near(effort[i] - bias[i], inertial, 1e-9);
        near(recovered[i], qdd[i], 1e-8);
        if robot.joints[i].kind == Kind::Fixed {
            assert!(row.iter().all(|&v| v == 0.));
        } else {
            assert!(row[i] > 0.);
        }
        for (j, &m) in row.iter().enumerate() {
            near(m, mass[j * n + i], 1e-10);
        }
    }
}
