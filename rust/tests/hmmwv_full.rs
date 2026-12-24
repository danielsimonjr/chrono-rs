//! Assembly checks against data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_4WD.json.
use chrono_rs::{
    brake::{brake_state, set_braking},
    coupled::Couplings,
    hmmwv::HmmwvFull,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
};

const SPIN: [f64; 4] = [2., 6., 14., -2.];
const SPEED: f64 = 4.5;

fn pose() -> Frame {
    Frame::new(
        Vec3::new(7., -3., 2.),
        Quat::from_axis_angle(Vec3::Z, 1.1) * Quat::from_axis_angle(Vec3::X, -0.2),
    )
}

fn setup() -> (System, Train, Couplings, HmmwvFull) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    // Catch hard-coded chassis IDs and unintended changes to the existing scene.
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = HmmwvFull::install(&mut world, &mut train, &mut links, pose(), SPEED, SPIN).unwrap();
    (world, train, links, car)
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

#[test]
fn mounts_follow_reference_frame_and_tie_rods_use_the_correct_support() {
    let (world, _, _, car) = setup();
    let frame = pose();
    let position = |id| world.body(id).unwrap().position;
    assert_eq!(car.chassis, 1);
    // The chassis file places the COM forward of and above the reference origin.
    near(
        position(car.chassis),
        frame.transform_point(Vec3::new(0.056, 0., 0.213)),
    );
    let mount = frame
        * Frame::new(
            Vec3::new(1.24498, 0., 0.101322),
            Quat::new(0.98699637, 0., 0.16074256, 0.),
        );
    near(
        position(car.pitman.link),
        mount.transform_point(Vec3::new(0.129, 0., 0.)),
    );
    near(
        position(car.pitman.arm),
        mount.transform_point(Vec3::new(0.064, 0.249, 0.)),
    );
    near(
        world
            .body(car.pitman.arm)
            .unwrap()
            .direction_to_world(Vec3::Z),
        mount.rotation.rotate(Vec3::Z),
    );

    for (axle, x, offset, support) in [
        (car.front, 1.688965, -0.040, car.pitman.link),
        (car.rear, -1.688965, 0.036, car.chassis),
    ] {
        for (j, side) in [1., -1.].into_iter().enumerate() {
            let point = |y, z| frame.transform_point(Vec3::new(x + offset, side * y, z));
            near(position(axle.spindles[j]), point(0.910, -0.026));
            near(position(axle.uprights[j]), point(0.751, -0.026));
            near(
                position(axle.lower[j]),
                frame.transform_point(Vec3::new(x, side * 0.547, -0.059)),
            );
            let Joint::DistanceAt { a, b, .. } = world.joints[axle.tierods[j].unwrap()] else {
                panic!("expected a massless tie rod");
            };
            assert_eq!((a, b), (support, axle.uprights[j]));
        }
    }
}

#[test]
fn every_component_inherits_translation_and_only_spindles_spin() {
    let (world, train, _, car) = setup();
    let rotation = pose().rotation;
    let speed = rotation.rotate(SPEED * Vec3::X);
    let spindles = [car.front.spindles, car.rear.spindles].concat();
    assert_eq!(world.bodies().len(), 1 + 1 + 2 + 2 * 8);
    near(world.body(0).unwrap().velocity, Vec3::ZERO);
    for (id, body) in world.bodies().iter().enumerate().skip(1) {
        near(body.velocity, speed);
        let spin = spindles
            .iter()
            .position(|&i| i == id)
            .map_or(0., |i| SPIN[i]);
        near(body.angular_velocity, rotation.rotate(spin * Vec3::Y));
    }
    for (i, shaft) in car
        .front
        .shafts
        .into_iter()
        .chain(car.rear.shafts)
        .enumerate()
    {
        let wheel = world.wheel_state(car.wheels[i]).unwrap();
        near(wheel.position, world.body(spindles[i]).unwrap().position);
        near(wheel.velocity, speed);
        assert!((wheel.omega - SPIN[i]).abs() < 1e-10);
        assert!((train.shafts[shaft].speed + SPIN[i]).abs() < 1e-10);
    }
}

#[test]
fn failed_install_preserves_complete_vehicle_and_pending_controls() {
    let (mut world, mut train, mut links, car) = setup();
    assert!(set_steering(&mut world, car.pitman.actuator, -0.25));
    assert!(set_braking(&mut world, car.brakes[3], 0.35));
    assert!(car.power.set_controls(&mut train, 0.4, None, 0.));
    let saved = links.checkpoint(&world, &train).unwrap();
    // Use raw frames so invalid quaternions cannot be normalized to identity.
    let zero = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..pose()
    };
    let bad_position = Frame {
        position: Vec3::new(0., 0., f64::NAN),
        ..pose()
    };
    for (frame, speed, spin) in [
        (zero, SPEED, SPIN),
        (bad_position, SPEED, SPIN),
        (pose(), f64::INFINITY, SPIN),
        (pose(), SPEED, [1., 2., 3., f64::NAN]),
    ] {
        assert!(
            HmmwvFull::install(&mut world, &mut train, &mut links, frame, speed, spin).is_none()
        );
        assert_eq!(links.checkpoint(&world, &train).unwrap(), saved);
    }
    let (restored, scene, shafts) = Couplings::restore(&saved).unwrap();
    assert_eq!(restored.checkpoint(&scene, &shafts).unwrap(), saved);
    assert_eq!(
        steering_state(&scene, car.pitman.actuator).unwrap().input,
        -0.25
    );
    assert_eq!(brake_state(&scene, car.brakes[3]).unwrap().modulation, 0.35);
    assert_eq!(shafts.engines[car.power.engine].throttle, 0.4);
    for axle in [car.front, car.rear] {
        for id in axle.springs.into_iter().chain(axle.shocks) {
            assert_eq!(
                scene.spring_state(id).unwrap(),
                world.spring_state(id).unwrap()
            );
        }
    }
}
