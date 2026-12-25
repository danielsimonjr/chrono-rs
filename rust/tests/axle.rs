//! Rigid wheel spindle and pinned axle integration with shaft constraints.
use chrono_rs::{
    axle::RigidAxleSpec,
    coupled::{Coupling, Couplings},
    joints::{Joint, Rotation},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
};
use std::f64::consts::FRAC_PI_2;

const RIGID: &str = include_str!("../../data/vehicle/generic/suspension/RigidSuspension.json");
const PINNED: &str = include_str!("../../data/vehicle/generic/suspension/RigidPinnedAxle.json");
const ACV: &str = include_str!("../../data/vehicle/articulated_chassis/ACV_RigidSuspension.json");
const GATOR: &str = include_str!("../../data/vehicle/gator/json/Gator_RigidSuspensionRear.json");
const DT: f64 = 0.001;

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}
fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-7, "{a:?} vs {b:?}");
}
fn setup(fixed: bool) -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut body = Body::new(100., Vec3::ZERO).unwrap();
    body.fixed = fixed;
    world.add_body(body);
    (world, Train::default(), Couplings::default())
}

#[test]
fn all_four_suspensions_follow_rotating_chassis_and_mirror_only_spindle_y() {
    for (text, half, mass, inertia) in [
        (ACV, 1.1, 1.1, 0.0005),
        (GATOR, 0.62, 3., 0.000496),
        (RIGID, 1.1, 1.103, 0.000496),
        (PINNED, 1.1, 1.103, 0.000496),
    ] {
        let (mut world, mut train, mut links) = setup(false);
        let chassis = world.body_mut(0).unwrap();
        chassis.position = Vec3::new(3., 5., 7.);
        chassis.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        let velocity = Vec3::new(7., 0., -1.);
        let omega = Vec3::new(2., 1., 3.);
        chassis.velocity = velocity;
        chassis.angular_velocity = omega;
        let origin = chassis.position;
        let loc = Vec3::new(1., 0.5, -0.2);
        let spin = [4., -6.];
        let axle = RigidAxleSpec::from_json(text)
            .unwrap()
            .install(&mut world, &mut train, &mut links, 0, loc, spin)
            .unwrap();
        close(axle.track, 2. * half);
        assert_eq!(axle.tube.is_some(), text == PINNED);
        assert_eq!(axle.pin.is_some(), text == PINNED);
        if let Some(id) = axle.tube {
            let tube = world.body(id).unwrap();
            let r = Vec3::new(-0.5, 1., -0.2);
            near(tube.position, origin + r);
            near(tube.velocity, velocity + omega.cross(r));
            near(tube.angular_velocity, omega);
            close(tube.mass(), 10.);
            near(tube.inertia, Vec3::new(0.006, 0.003, 0.006));
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockRevolute { marker_a, .. },
            } = world.joints[axle.pin.unwrap()]
            else {
                panic!()
            };
            assert!((a, b) == (0, id) || (a, b) == (id, 0));
            let pin = origin + r + 0.15 * Vec3::Z;
            near(world.body(a).unwrap().point_to_world(local_a), pin);
            near(world.body(b).unwrap().point_to_world(local_b), pin);
            close(marker_a.rotate(Vec3::Z).x.abs(), 1.);
        }
        for (i, side) in [half, -half].into_iter().enumerate() {
            let id = axle.spindles[i];
            let spindle = world.body(id).unwrap();
            let r = Vec3::new(-0.5 - side, 1., -0.2);
            near(spindle.position, origin + r);
            near(spindle.velocity, velocity + omega.cross(r));
            near(spindle.orientation.rotate(Vec3::Y), -Vec3::X);
            near(spindle.angular_velocity, omega - spin[i] * Vec3::X);
            close(spindle.mass(), mass);
            close(spindle.inertia.y, inertia);
            let shaft = axle.shafts[i];
            close(train.shafts[shaft].speed, 2. - spin[i]);
            close(train.shafts[shaft].inertia, 0.4);
            assert_eq!(
                links.links[axle.couplings[i]],
                Coupling::Rotation {
                    shaft,
                    body: id,
                    axis: -Vec3::Y
                }
            );
            // ChRigidSuspension.cpp:84 and ChRigidPinnedAxle.cpp:118: a ChLinkLockRevolute(support, spindle) on
            // chassisRot * QuatFromAngleX(pi / 2), whose Z axis is the hinge.
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: Rotation::LockRevolute { marker_a, marker_b },
            } = world.joints[axle.hubs[i]]
            else {
                panic!()
            };
            assert_eq!((a, b), (axle.tube.unwrap_or(0), id));
            let support = world.body(a).unwrap();
            near(support.point_to_world(local_a), spindle.position);
            near(spindle.point_to_world(local_b), spindle.position);
            for marker in [
                support.orientation * marker_a,
                spindle.orientation * marker_b,
            ] {
                near(marker.rotate(Vec3::Z), Vec3::X);
            }
        }
    }
}

#[test]
fn rigid_hubs_support_vertical_load_and_reflect_spindle_inertia_to_shaft() {
    let (mut world, mut train, mut links) = setup(true);
    let axle = RigidAxleSpec::from_json(RIGID)
        .unwrap()
        .install(&mut world, &mut train, &mut links, 0, Vec3::ZERO, [3., -2.])
        .unwrap();
    let [left, right] = axle.spindles;
    train.shafts[axle.shafts[0]].torque = 8.;
    // Shaft angle is opposite to the wheel angle. Net applied torque
    // in shaft coordinates is 8 - 2 N m.
    let acceleration = 6. / (0.4 + 0.000496);
    for step in 1..=4 {
        let spindle = world.body_mut(left).unwrap();
        spindle.apply_force(100. * Vec3::Z);
        spindle.apply_torque(2. * Vec3::Y);
        links.step(&mut world, &mut train, DT).unwrap();
        let speed = -3. + step as f64 * DT * acceleration;
        close(train.shafts[axle.shafts[0]].speed, speed);
        close(links.reactions[axle.couplings[0]], 0.4 * acceleration - 8.);
        let spindle = world.body(left).unwrap();
        near(spindle.velocity, Vec3::ZERO);
        near(spindle.angular_velocity, -speed * Vec3::Y);
        near(world.body(right).unwrap().angular_velocity, -2. * Vec3::Y);
    }
}

#[test]
fn left_spindle_load_rolls_tube_about_offset_pin_and_replays() {
    let (mut world, mut train, mut links) = setup(true);
    let axle = RigidAxleSpec::from_json(PINNED)
        .unwrap()
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::new(1., 0., 0.2),
            [0.; 2],
        )
        .unwrap();
    let [left, right] = axle.spindles;
    world.body_mut(left).unwrap().apply_force(100. * Vec3::Z);
    let bytes = links.checkpoint(&world, &train).unwrap();
    let (mut replay, mut w, mut t) = Couplings::restore(&bytes).unwrap();
    links.step(&mut world, &mut train, DT).unwrap();
    replay.step(&mut w, &mut t, DT).unwrap();
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        replay.checkpoint(&w, &t).unwrap()
    );
    // Translate each body's roll inertia to the pin axis, 15 cm
    // above the tube. The two shafts have no spin in this motion.
    let inertia = 0.006 + 10. * 0.15 * 0.15 + 2. * (0.000478 + 1.103 * (1.1 * 1.1 + 0.15 * 0.15));
    let roll = DT * 100. * 1.1 / inertia;
    for (id, y) in [(left, 1.1), (right, -1.1), (axle.tube.unwrap(), 0.)] {
        let body = world.body(id).unwrap();
        near(body.angular_velocity, roll * Vec3::X);
        near(body.velocity, roll * Vec3::new(0., 0.15, y));
    }
    for shaft in axle.shafts {
        close(train.shafts[shaft].speed, 0.);
    }
}

#[test]
fn invalid_suspension_or_mount_never_partially_extends_existing_assembly() {
    for bad in [
        PINNED.replace("Pin Location", "Missing"),
        PINNED.replace("0.006", "-1"),
        RIGID.replace("0.4", "0"),
        RIGID.replace("1.103", "-1"),
        GATOR.replace("RigidSuspension", "Other"),
    ] {
        assert!(RigidAxleSpec::from_json(&bad).is_none(), "{bad}");
    }
    let (mut world, mut train, mut links) = setup(true);
    RigidAxleSpec::from_json(ACV)
        .unwrap()
        .install(&mut world, &mut train, &mut links, 0, Vec3::ZERO, [1., 2.])
        .unwrap();
    links.step(&mut world, &mut train, DT).unwrap();
    let before = links.checkpoint(&world, &train).unwrap();
    for (id, location, spin) in [
        (usize::MAX, Vec3::ZERO, [1., 2.]),
        (0, Vec3::new(f64::INFINITY, 0., 0.), [1., 2.]),
        (0, Vec3::ZERO, [1., f64::NAN]),
    ] {
        let spec = RigidAxleSpec::from_json(PINNED).unwrap();
        assert!(spec
            .install(&mut world, &mut train, &mut links, id, location, spin)
            .is_none());
        assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
    }
    // The left hub can be built, but mirroring its Y offset overflows
    // the right spindle position. The tube, pin and left hub must roll back.
    let mut spec = RigidAxleSpec::from_json(PINNED).unwrap();
    spec.spindle.com.y = f64::MAX * 0.25;
    assert!(spec.valid());
    assert!(spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            -f64::MAX * Vec3::Y,
            [0.; 2]
        )
        .is_none());
    assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
}

#[test]
fn pinned_wheels_brake_to_rest_without_reversing() {
    use chrono_rs::{
        brake::BrakeSpec,
        joints::Solver,
        wheel::{FialaTire, WheelSpec},
    };

    const STEP: f64 = 0.0005;
    let (mut world, mut train, mut links) = setup(true);
    world.gravity = -9.81 * Vec3::Z;
    world.body_mut(0).unwrap().position = 0.45 * Vec3::Z;
    world.joint_solver = Solver::BarzilaiBorwein;
    let axle = RigidAxleSpec::from_json(PINNED)
        .unwrap()
        .install(&mut world, &mut train, &mut links, 0, Vec3::ZERO, [6.; 2])
        .unwrap();
    let rim = WheelSpec::from_json(include_str!(
        "../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json"
    ))
    .unwrap();
    let tire = FialaTire::from_json(include_str!(
        "../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json"
    ))
    .unwrap();
    let brake = BrakeSpec::from_json(include_str!(
        "../../data/vehicle/generic/brake/BrakeShafts.json"
    ))
    .unwrap();
    let wheels = axle
        .spindles
        .map(|id| world.add_wheel(id, rim, 0., Some(tire.clone())).unwrap());
    let brakes = axle.shafts.map(|shaft| {
        let mounted = brake
            .install(&world, &mut train, &mut links, axle.tube.unwrap(), shaft)
            .unwrap();
        assert!(mounted.set(&mut train, 0.15));
        mounted
    });

    // The pin allows roll only. Symmetric vertical loads leave the centers
    // stationary, so the Fiala model exerts no longitudinal force. The brake
    // housing does not spin. Only the wheel, spindle and axle shaft decelerate.
    let inertia = 0.6243 + 6.69 + 0.000496 + 0.4;
    for step in 1..=180 {
        // PSOR previously chose a sticking clutch too early at step 154.
        // Use BB for the long sliding phase to keep debug runs short.
        if step == 152 {
            world.joint_solver = Solver::Psor;
        }
        links
            .step(&mut world, &mut train, STEP)
            .unwrap_or_else(|e| panic!("step {step}: {e:?}"));
        let expected = (6. - step as f64 * STEP * 600. / inertia).max(0.);
        // The last braking impulse removes only the remaining angular momentum.
        let expected_torque = (6. * inertia / STEP - (step - 1) as f64 * 600.).clamp(0., 600.);
        for i in 0..2 {
            let state = world.wheel_state(wheels[i]).unwrap();
            close(state.omega, expected);
            close(train.shafts[axle.shafts[i]].speed, -expected);
            close(state.depth, 0.02);
            close(brakes[i].axle_torque(&train).unwrap(), expected_torque);
        }
    }
}
