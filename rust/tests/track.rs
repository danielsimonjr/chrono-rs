//! Brake differential steering following ChTrackDrivelineBDS.
use chrono_rs::{
    brake::BrakeSpec,
    coupled::{Coupling, Couplings},
    driveline::track::{brake_inputs, sprocket_torques, TrackSpec},
    math::Vec3,
    physics::{Body, System},
    shaft::{
        checkpoint::{save_train, Train},
        Link, Shaft,
    },
};

const DT: f64 = 0.125;

fn setup(speeds: [f64; 2]) -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1000., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let train = Train {
        shafts: speeds
            .into_iter()
            .map(|speed| Shaft {
                speed,
                inertia: 1.,
                torque: 0.,
                angle: 0.,
                fixed: false,
            })
            .collect(),
        ..Train::default()
    };
    (world, train, Couplings::default())
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-7, "{actual} vs {expected}");
}

#[test]
fn m113_defaults_install_the_signed_bevel_and_open_differential() {
    let spec = TrackSpec::default();
    close(spec.drive_inertia, 0.5);
    close(spec.box_inertia, 0.6);
    close(spec.ratio, 0.5);
    close(spec.lock_limit, 100.);
    let (mut world, mut train, mut links) = setup([-2., -4.]);
    let d = spec
        .install(&world, &mut train, &mut links, 0, [0, 1])
        .unwrap();
    assert_eq!(d.branches, [d.drive]);
    assert_eq!(d.carriers.len(), 1);
    assert_eq!(d.locks.len(), 1);
    assert_eq!(d.differentials.len(), 1);
    assert_eq!(d.gears.len(), 1);
    assert!(d.groups.is_empty() && d.hang_on.is_none());
    close(train.shafts[d.drive].speed, 6.);
    close(train.shafts[d.carriers[0]].speed, -3.);
    let Coupling::Gearbox {
        a,
        b,
        axis,
        output_axis,
        ratio,
        ..
    } = links.links[d.gears[0]]
    else {
        panic!()
    };
    assert_eq!((a, b), (d.drive, d.carriers[0]));
    assert_eq!((axis, output_axis), (Vec3::X, Some(Vec3::Y)));
    close(ratio, -0.5);
    assert!(sprocket_torques(&train, d.differentials[0]).is_none());
    // I_eff = 0.5 + 0.25*(0.6+2) = 1.15. A drive torque of 11.5 Nm
    // produces 10 rad/s² on the drive and -5 rad/s² on each axle.
    train.shafts[d.drive].torque = 11.5;
    links.step(&mut world, &mut train, DT).unwrap();
    close(train.shafts[d.drive].speed, 6. + 10. * DT);
    close(train.shafts[0].speed, -2. - 5. * DT);
    close(train.shafts[1].speed, -4. - 5. * DT);
    for t in sprocket_torques(&train, d.differentials[0]).unwrap() {
        close(t, 5.);
    }
    assert!(sprocket_torques(&train, d.locks[0]).is_none());
}

#[test]
fn steering_brakes_the_inside_track_and_lock_torque_is_excluded_from_sprocket_output() {
    for sign in [-1., 1.] {
        for locked in [false, true] {
            let (mut world, mut train, mut links) = setup([-4., -4.]);
            let d = TrackSpec::default()
                .install(&world, &mut train, &mut links, 0, [0, 1])
                .unwrap();
            let Link::Clutch {
                capacity,
                modulation,
                ..
            } = &mut train.links[d.locks[0]]
            else {
                panic!()
            };
            close(*capacity, 100.);
            close(*modulation, 0.);
            if locked {
                *modulation = 1.;
            }
            let commands = brake_inputs(0.5 * sign, 0.25).unwrap();
            let spec = BrakeSpec {
                tracked: true,
                inertia: 1.,
                max_torque: 16.,
            };
            let brakes = [0, 1].map(|axle| {
                spec.install(&world, &mut train, &mut links, 0, axle)
                    .unwrap()
            });
            for (brake, value) in brakes.iter().zip(commands) {
                assert!(brake.set(&mut train, value));
            }
            // The 8 Nm input balances the sum of the two brake torques
            // reflected through the 1:2 bevel, leaving the carrier steady.
            train.shafts[d.drive].torque = 8.;
            links.step(&mut world, &mut train, DT).unwrap();
            close(train.shafts[d.drive].speed, 8.);
            close(brakes[0].axle_torque(&train).unwrap(), 8. + 4. * sign);
            close(brakes[1].axle_torque(&train).unwrap(), 8. - 4. * sign);
            let split = if locked { 0. } else { 4. * sign * DT };
            close(train.shafts[0].speed, -4. + split);
            close(train.shafts[1].speed, -4. - split);
            let reaction = if locked { -4. * sign } else { 0. };
            close(train.reactions[d.locks[0]], reaction);
            for t in sprocket_torques(&train, d.differentials[0]).unwrap() {
                close(t, 8.);
            }
            let spindle = d.spindle_torques(&train).unwrap();
            close(spindle[0], 8. - reaction);
            close(spindle[1], 8. + reaction);
        }
    }
}

#[test]
fn steering_adds_to_service_braking_and_saturates_only_the_inside_track() {
    assert_eq!(brake_inputs(0., 0.4), Some([0.4, 0.4]));
    assert_eq!(brake_inputs(0.75, 0.5), Some([1., 0.5]));
    assert_eq!(brake_inputs(-0.75, 0.5), Some([0.5, 1.]));
    for (steering, braking) in [
        (1.1, 0.),
        (-1.1, 0.),
        (0., -0.1),
        (0., 1.1),
        (f64::NAN, 0.),
        (0., f64::INFINITY),
    ] {
        assert!(brake_inputs(steering, braking).is_none());
    }
}

#[test]
fn invalid_assembly_leaves_the_existing_train_and_couplings_intact() {
    let (world, mut train, mut links) = setup([0., 0.]);
    let spec = TrackSpec::default();
    let before = save_train(&train).unwrap();
    let initial = links.clone();
    for bad in [
        TrackSpec {
            drive_inertia: 0.,
            ..spec
        },
        TrackSpec {
            box_inertia: f64::NAN,
            ..spec
        },
        TrackSpec {
            ratio: -0.5,
            ..spec
        },
        TrackSpec { ratio: 0., ..spec },
        TrackSpec {
            lock_limit: -1.,
            ..spec
        },
        TrackSpec {
            lock_limit: f64::INFINITY,
            ..spec
        },
    ] {
        assert!(bad
            .install(&world, &mut train, &mut links, 0, [0, 1])
            .is_none());
    }
    for (body, ids) in [(0, [0, 0]), (0, [1, 2]), (1, [0, 1])] {
        assert!(spec
            .install(&world, &mut train, &mut links, body, ids)
            .is_none());
    }
    assert_eq!(save_train(&train).unwrap(), before);
    assert_eq!(links, initial);
}
