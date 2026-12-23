//! ChBrakeShafts and ChTrackBrakeShafts coupled to a rigid support.
use chrono_rs::{
    brake::{BrakeSpec, ShaftBrake},
    coupled::{Coupling, Couplings},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{
        checkpoint::{save_train, Train},
        Link, Shaft,
    },
};
use std::f64::consts::FRAC_PI_2;

const DT: f64 = 0.125;
const WHEEL: BrakeSpec = BrakeSpec {
    inertia: 1.,
    max_torque: 32.,
    tracked: false,
};

fn setup(fixed: bool, speed: f64) -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut housing = Body::new(10., Vec3::ZERO).unwrap();
    housing.fixed = fixed;
    housing.inertia = Vec3::new(2., 3., 4.);
    housing.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    world.add_body(housing);
    let train = Train {
        shafts: vec![Shaft {
            inertia: 2.,
            angle: 0.,
            speed,
            torque: 0.,
            fixed: false,
        }],
        ..Train::default()
    };
    (world, train, Couplings::default())
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn torque(brake: ShaftBrake, train: &Train) -> f64 {
    brake.axle_torque(train).unwrap()
}

#[test]
fn fixed_brake_slips_then_holds_against_load_and_releases_in_either_direction() {
    for sign in [-1., 1.] {
        let (mut world, mut train, mut links) = setup(true, 2.5 * sign);
        let brake = WHEEL.install(&world, &mut train, &mut links, 0, 0).unwrap();
        close(brake.limit(&train).unwrap(), 0.);
        assert_eq!(brake.axle_torque(&train), None);
        links.step(&mut world, &mut train, DT).unwrap();
        close(train.shafts[0].speed, 2.5 * sign);
        close(torque(brake, &train), 0.);

        assert!(brake.set(&mut train, 0.5));
        close(brake.limit(&train).unwrap(), 16.);
        links.step(&mut world, &mut train, DT).unwrap();
        close(torque(brake, &train), -16. * sign);
        close(train.shafts[0].speed, 1.5 * sign);
        // The remaining angular momentum needs only 24 Nm. Clamping
        // the brake to a constant 32 Nm would reverse the axle.
        assert!(brake.set(&mut train, 1.));
        links.step(&mut world, &mut train, DT).unwrap();
        close(torque(brake, &train), -24. * sign);
        close(train.shafts[0].speed, 0.);
        let stopped = train.shafts[0].angle;
        train.shafts[0].torque = 10. * sign;
        links.step(&mut world, &mut train, DT).unwrap();
        close(torque(brake, &train), -10. * sign);
        close(train.shafts[0].angle, stopped);
        assert!(brake.set(&mut train, 0.));
        links.step(&mut world, &mut train, DT).unwrap();
        close(torque(brake, &train), 0.);
        close(train.shafts[0].speed, 0.625 * sign);
    }
}

#[test]
fn projected_spin_and_locked_speed_include_rotating_housing_and_brake_inertia() {
    for tracked in [false, true] {
        let (mut world, mut train, mut links) = setup(false, 5.);
        world.body_mut(0).unwrap().angular_velocity = 2. * Vec3::X;
        let spec = BrakeSpec {
            tracked,
            max_torque: 100.,
            ..WHEEL
        };
        let brake = spec.install(&world, &mut train, &mut links, 0, 0).unwrap();
        let axis = if tracked { Vec3::Y } else { -Vec3::Y };
        assert_eq!(
            links.links[brake.coupling],
            Coupling::Rotation {
                shaft: brake.shaft,
                body: 0,
                axis
            }
        );
        let Link::Clutch { a, b, .. } = train.links[brake.clutch] else {
            panic!()
        };
        assert_eq!((a, b), (brake.shaft, 0));
        // A quarter turn about Z maps the wheel axis (-Y) to +X
        // and the track axis (+Y) to -X.
        let sign = if tracked { -1. } else { 1. };
        let initial = 2. * sign;
        close(train.shafts[brake.shaft].speed, initial);
        close(train.shafts[brake.shaft].inertia, 1.);
        assert!(brake.set(&mut train, 1.));
        links.step(&mut world, &mut train, DT).unwrap();
        // Project angular momentum from the axle (2), brake shaft (1)
        // and support (3) onto their common rotation axis.
        let locked = (2. * 5. + 4. * initial) / 6.;
        close(train.shafts[0].speed, locked);
        close(train.shafts[brake.shaft].speed, locked);
        close(world.body(0).unwrap().angular_velocity.x, sign * locked);
        close(torque(brake, &train), 2. * (locked - 5.) / DT);
        close(
            links.reactions[brake.coupling],
            -3. * (locked - initial) / DT,
        );
    }
}

#[test]
fn invalid_installations_and_control_changes_preserve_existing_links() {
    let (world, mut train, mut links) = setup(true, 1.);
    let brake = WHEEL.install(&world, &mut train, &mut links, 0, 0).unwrap();
    assert!(brake.set(&mut train, 0.25));
    let before = save_train(&train).unwrap();
    let coupled = links.clone();
    for command in [-0.1, 1.1, f64::INFINITY, f64::NAN] {
        assert!(!brake.set(&mut train, command));
        close(brake.limit(&train).unwrap(), 8.);
    }
    for (spec, body, axle) in [
        (WHEEL, 1, 0),
        (WHEEL, 0, usize::MAX),
        (
            BrakeSpec {
                inertia: 0.,
                ..WHEEL
            },
            0,
            0,
        ),
        (
            BrakeSpec {
                inertia: f64::NAN,
                ..WHEEL
            },
            0,
            0,
        ),
        (
            BrakeSpec {
                max_torque: -1.,
                ..WHEEL
            },
            0,
            0,
        ),
        (
            BrakeSpec {
                max_torque: f64::INFINITY,
                ..WHEEL
            },
            0,
            0,
        ),
    ] {
        assert!(spec
            .install(&world, &mut train, &mut links, body, axle)
            .is_none());
    }
    assert_eq!(save_train(&train).unwrap(), before);
    assert_eq!(links, coupled);
}

#[test]
fn four_brakes_can_hold_the_driveline_under_applied_torque() {
    use chrono_rs::driveline::Driveline4WD;
    let (mut world, mut train, mut links) = setup(true, 0.);
    train.shafts.resize(4, train.shafts[0]);
    let axles = [0, 1, 2, 3];
    let line = Driveline4WD::hmmwv(&world, &mut train, &mut links, 0, axles).unwrap();
    train.shafts[line.drive].torque = 200.;
    let spec = BrakeSpec::from_json(include_str!(
        "../../data/vehicle/generic/brake/BrakeShafts.json"
    ))
    .unwrap();
    let brakes = axles.map(|axle| {
        let brake = spec
            .install(&world, &mut train, &mut links, 0, axle)
            .unwrap();
        assert!(brake.set(&mut train, 0.2));
        brake
    });
    links.step(&mut world, &mut train, 0.005).unwrap();
    close(train.shafts[line.drive].speed, 0.);
    for brake in brakes {
        close(brake.limit(&train).unwrap(), 800.);
        // The 5:1 reduction produces 1000 N·m split across four wheels.
        assert!((torque(brake, &train) - 250.).abs() < 1e-5);
    }
}
