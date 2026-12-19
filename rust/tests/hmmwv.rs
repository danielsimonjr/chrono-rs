//! HMMWV_VehicleReduced mounting dimensions and coupled vehicle controls.
use chrono_rs::{
    brake::{brake_state, set_braking},
    coupled::Couplings,
    hmmwv::HmmwvReduced,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
};
use std::f64::consts::FRAC_PI_2;

const INCH: f64 = 0.0254;
const AXLE_Z: f64 = 1.039 * INCH;

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-8, "{a} vs {b}");
}
fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-8, "{a:?} vs {b:?}");
}

fn setup(frame: Frame, spin: [f64; 4]) -> (System, Train, Couplings, HmmwvReduced) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    // Force nonzero body IDs to catch accidental use of the world origin.
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let car = HmmwvReduced::install(&mut world, &mut train, &mut links, frame, 4.5, spin).unwrap();
    (world, train, links, car)
}

#[test]
fn mount_offsets_and_wheel_spins_follow_the_yawed_reference_frame() {
    let origin = Vec3::new(7., -3., 1.2);
    let frame = Frame::new(origin, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
    let spin = [2., 6., 14., -2.];
    let (world, train, _, car) = setup(frame, spin);
    // A 90 degree yaw maps local (x,y,z) to (-y,x,z).
    let chassis = world.body(car.chassis).unwrap();
    near(chassis.position, origin + Vec3::new(0., 0.056, 0.213));
    near(chassis.velocity, 4.5 * Vec3::Y);
    near(chassis.direction_to_world(Vec3::X), Vec3::Y);
    close(chassis.mass(), 2086.52);
    near(chassis.inertia, Vec3::new(1078.52, 2955.66, 3570.20));

    let rack = world.body(car.rack.link).unwrap();
    near(rack.position, origin + INCH * Vec3::new(0., 56.735, 3.174));
    near(rack.velocity, chassis.velocity);
    close(rack.mass(), 9.072);

    for (i, (axle, x)) in [
        (&car.front, 66.59 * INCH - 0.040),
        (&car.rear, -66.4 * INCH + 0.036),
    ]
    .into_iter()
    .enumerate()
    {
        for (j, side) in [1., -1.].into_iter().enumerate() {
            let k = 2 * i + j;
            let spindle = world.body(axle.spindles[j]).unwrap();
            let wheel = world.wheel_state(car.wheels[k]).unwrap();
            near(
                spindle.position,
                origin + Vec3::new(-side * 0.910, x, AXLE_Z - 0.026),
            );
            near(wheel.position, spindle.position);
            near(wheel.velocity, chassis.velocity);
            near(wheel.angular_velocity, -spin[k] * Vec3::X);
            close(wheel.omega, spin[k]);
            close(train.shafts[axle.shafts[j]].speed, -spin[k]);
            close(spindle.mass(), 15.91 + 18.8 + 37.6);
            near(spindle.inertia, Vec3::new(6.3034, 11.3143, 6.3034));
        }
    }
    // Open front/rear differentials average the two signed axle speeds.
    close(train.shafts[car.line.carriers[0]].speed, -4.);
    close(train.shafts[car.line.carriers[1]].speed, -6.);
    close(train.shafts[car.line.drive].speed, -5. / -0.2);
    close(train.shafts[car.power.input].speed, 25. / 0.2);
}

#[test]
fn invalid_install_and_controls_preserve_pending_commands() {
    let (mut world, mut train, mut links, car) =
        setup(Frame::new(Vec3::Z, Quat::IDENTITY), [10.; 4]);
    assert!(car.power.set_controls(&mut train, 0.4, None, 0.));
    assert!(set_steering(&mut world, car.rack.actuator, -0.1));
    for brake in car.brakes {
        assert!(set_braking(&mut world, brake, 0.3));
    }
    let saved = links.checkpoint(&world, &train).unwrap();
    for (speed, spin) in [(f64::NAN, [0.; 4]), (1., [0., 0., 0., f64::INFINITY])] {
        assert!(HmmwvReduced::install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            speed,
            spin
        )
        .is_none());
        assert_eq!(links.checkpoint(&world, &train).unwrap(), saved);
    }
    assert!(!car.power.set_controls(&mut train, 1.1, None, 0.));
    assert!(!car.power.set_controls(&mut train, 0., Some(-2), 0.));
    assert!(!set_steering(&mut world, car.rack.actuator, f64::NAN));
    for brake in car.brakes {
        assert!(!set_braking(&mut world, brake, -0.1));
    }
    assert_eq!(links.checkpoint(&world, &train).unwrap(), saved);
}

#[test]
fn coupled_rack_brakes_and_powertrain_step_on_four_loaded_tires() {
    // At 20 mm compression, the Fiala curve gives 3477 N per tire.
    let frame = Frame::new((0.45 - AXLE_Z + 0.026) * Vec3::Z, Quat::IDENTITY);
    let (mut world, mut train, mut links, car) = setup(frame, [10.; 4]);
    for id in car.wheels {
        let wheel = world.wheel_state(id).unwrap();
        close(wheel.depth, 0.02);
        close(wheel.force.z, 3477.);
    }
    let initial = train.shafts[car.power.motor].speed;
    assert!(car.power.set_controls(&mut train, 0.8, None, 0.));
    for step in 1..=12 {
        if step == 7 {
            assert!(train.shafts[car.power.motor].speed > initial);
            assert!(car.power.set_controls(&mut train, 0., Some(0), 0.));
            for id in car.brakes {
                assert!(set_braking(&mut world, id, 0.2));
                close(brake_state(&world, id).unwrap().capacity, 800.);
            }
        }
        let input = f64::from(step) * 0.0005;
        assert!(set_steering(&mut world, car.rack.actuator, input));
        links.step(&mut world, &mut train, 0.00025).unwrap();
        let rack = steering_state(&world, car.rack.actuator).unwrap();
        assert!((rack.displacement + 0.1 * 50_f64.to_radians() * input).abs() < 1e-6);
    }
    assert_eq!(train.transmissions[car.power.transmission].gear, 0);
    for (id, shaft) in car
        .wheels
        .into_iter()
        .zip(car.front.shafts.into_iter().chain(car.rear.shafts))
    {
        let wheel = world.wheel_state(id).unwrap();
        assert!(wheel.force.z > 0.);
        assert!((wheel.omega + train.shafts[shaft].speed).abs() < 1e-4);
    }
    for brake in car.brakes {
        assert!((world.drive_reaction(brake).unwrap().abs() - 800.).abs() < 1e-4);
    }
}
