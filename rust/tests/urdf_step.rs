use chrono_rs::{
    math::{Frame, Vec3},
    urdf::Robot,
};

const SLIDERS: &str = r#"
<robot name="telescoping">
<link name="base"/>
<link name="carriage"><inertial><mass value="2"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>
<link name="payload"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>
<joint name="rail" type="prismatic"><parent link="base"/><child link="carriage"/><axis xyz="1 0 0"/><limit lower="-10" upper="10" velocity="5" effort="20"/></joint>
<joint name="extension" type="prismatic"><parent link="carriage"/><child link="payload"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1.5" effort="4"/></joint>
</robot>"#;
fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}
// Payload world speed is v[0]+v[1].
fn momentum(v: &[f64]) -> f64 {
    3. * v[0] + v[1]
}
#[test]
fn internal_travel_stops_transfer_momentum_to_the_carriage() {
    let robot = Robot::parse(SLIDERS).unwrap();
    for sign in [-1., 1.] {
        let initial = [-0.2 * sign, 1.2 * sign];
        let step = |q: &[f64], v: &[f64]| {
            robot
                .step(Frame::IDENTITY, q, v, &[0.; 2], Vec3::ZERO, 0.1)
                .unwrap()
        };
        // With 0.06 m left the speed is limited to 0.6 m/s.
        let hit = step(&[0., 0.94 * sign], &initial);
        near(hit.position[1], sign);
        near(hit.velocity[1], 0.6 * sign);
        near(hit.velocity[0], 0.);
        near(momentum(&hit.velocity), momentum(&initial));
        let coast = step(&hit.position, &hit.velocity);
        near(coast.position[1], sign);
        near(coast.velocity[1], 0.);
        near(coast.velocity[0], 0.2 * sign);
        near(momentum(&coast.velocity), momentum(&initial));
    }
}
#[test]
fn internal_actuator_overcomes_stiction_then_coasts_to_rest() {
    let mut robot = Robot::parse(SLIDERS).unwrap();
    robot.joints[1].damping = 2.;
    robot.joints[1].friction = 1.;
    let dt = 0.1;
    let step = |q: &[f64], v: &[f64], force| {
        robot
            .step(Frame::IDENTITY, q, v, &[0., force], Vec3::ZERO, dt)
            .unwrap()
    };
    for sign in [-1., 1.] {
        let stuck = step(&[0.; 2], &[0.; 2], 0.9 * sign);
        near(stuck.velocity[0], 0.);
        near(stuck.velocity[1], 0.);
        // Internal drive saturates at 4 N. Relative motion sees reduced mass 2/3 kg.
        let reduced_mass = 2. / 3.;
        let speed = dt * (4. - 1.) / (reduced_mass + dt * 2.);
        let mut state = step(&stuck.position, &stuck.velocity, 100. * sign);
        near(state.velocity[1], sign * speed);
        near(state.velocity[0], -sign * speed / 3.);
        near(state.position[1], dt * sign * speed);
        for _ in 0..6 {
            let previous = state.velocity[1].abs();
            state = step(&state.position, &state.velocity, 0.);
            near(momentum(&state.velocity), 0.);
            let expected = (reduced_mass * previous - dt).max(0.) / (reduced_mass + dt * 2.);
            near(state.velocity[1], sign * expected);
        }
        near(state.velocity[1], 0.);
        let held = step(&state.position, &state.velocity, -0.9 * sign);
        near(held.position[1], state.position[1]);
    }
}
#[test]
fn gripper_velocity_limit_yields_to_travel_limit_then_releases() {
    let robot = Robot::parse(include_str!("../../data/robot/r2d2/r2d2.urdf")).unwrap();
    let extension = 8;
    assert_eq!(robot.joints[extension].name, "gripper_extension");
    let mut q = vec![0.; robot.joints.len()];
    q[extension] = -0.075;
    let mut v = vec![0.; q.len()];
    let mut effort = v.clone();
    // 5 N on 0.25 kg generates 2 m/s per step without limits.
    for (command, position, velocity) in [
        (5., -0.025, 0.5),
        (5., 0., 0.25),
        (5., 0., 0.),
        (-5., -0.05, -0.5),
    ] {
        effort[extension] = command;
        let state = robot
            .step(Frame::IDENTITY, &q, &v, &effort, Vec3::ZERO, 0.1)
            .unwrap();
        q = state.position;
        v = state.velocity;
        for i in 0..q.len() {
            near(q[i], if i == extension { position } else { 0. });
            near(v[i], if i == extension { velocity } else { 0. });
        }
    }
}
#[test]
fn nonlinear_pendulum_energy_error_decreases_with_step_size() {
    let robot=Robot::parse(r#"
 <robot name="pendulum">
 <link name="wall"/>
 <link name="rod"><inertial><origin xyz="0.5 0 0"/><mass value="2"/><inertia ixx="0.1" iyy="0.25" izz="0.25" ixy="0" ixz="0" iyz="0"/></inertial></link>
 <joint name="hinge" type="continuous"><parent link="wall"/><child link="rod"/><axis xyz="0 0 1"/></joint>
 </robot>"#).unwrap();
    let simulate = |steps: usize| {
        let dt = 2. / steps as f64;
        let (mut angle, mut speed) = (0.3, -0.1);
        // Pivot moment I = 0.25 + 2*(0.5)^2.
        let energy = |q: f64, v: f64| 0.5 * 0.75 * v * v + 9.81 * q.sin();
        let initial = energy(angle, speed);
        let mut worst = 0_f64;
        let mut min_angle = angle;
        for _ in 0..steps {
            let state = robot
                .step(
                    Frame::IDENTITY,
                    &[angle],
                    &[speed],
                    &[0.],
                    -9.81 * Vec3::Y,
                    dt,
                )
                .unwrap();
            angle = state.position[0];
            speed = state.velocity[0];
            min_angle = min_angle.min(angle);
            worst = worst.max((energy(angle, speed) - initial).abs());
        }
        assert!(min_angle < -3.4, "expected a swing beyond the horizontal");
        worst
    };
    let coarse = simulate(200);
    let fine = simulate(400);
    assert!(
        fine < 0.55 * coarse && fine < 0.15,
        "energy errors {coarse}, {fine}"
    );
}
