//! Shaft-based HMMWV four-wheel drive with three open or locking differentials.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    driveline::Driveline4WD,
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{
        checkpoint::{save_train, Train},
        Link, Shaft,
    },
};
use std::f64::consts::FRAC_PI_2;

const DT: f64 = 0.125;
const AXLES: [usize; 4] = [0, 1, 2, 3];

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-7, "{actual} vs {expected}");
}

fn setup(speeds: [f64; 4], moving: bool) -> (System, Train, Couplings, Driveline4WD) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut chassis = Body::new(5., Vec3::ZERO).unwrap();
    if moving {
        chassis.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        chassis.angular_velocity = Vec3::new(-1., 2., 0.);
    } else {
        chassis.fixed = true;
    }
    world.add_body(chassis);
    let mut train = Train {
        shafts: speeds
            .into_iter()
            .map(|speed| Shaft {
                angle: 0.,
                speed,
                inertia: 1.,
                fixed: false,
                torque: 0.,
            })
            .collect(),
        ..Train::default()
    };
    let mut links = Couplings::default();
    let drive = Driveline4WD::hmmwv(&world, &mut train, &mut links, 0, AXLES).unwrap();
    (world, train, links, drive)
}

fn engage(train: &mut Train, id: usize) {
    let Link::Clutch {
        capacity,
        modulation,
        ..
    } = &mut train.links[id]
    else {
        panic!("expected clutch")
    };
    close(*capacity, 100.);
    close(*modulation, 0.);
    *modulation = 1.;
}

#[test]
fn initialization_matches_local_chassis_rotation_and_signed_bevel_ratios() {
    let (mut world, mut train, mut links, d) = setup([2., 4., -3., 1.], true);
    assert_eq!(train.shafts.len(), 9);
    assert_eq!(train.links.len(), 6);
    assert_eq!(links.links.len(), 2);
    // Local body angular velocity is (2,1,0). Each angled housing requires
    // -0.2*(branch+2) = carrier+1, with carriers averaging their wheels.
    for (id, expected) in d.carriers.into_iter().zip([3., -1.]) {
        close(train.shafts[id].speed, expected);
        close(train.shafts[id].inertia, 0.6);
    }
    for (id, expected) in d.branches.into_iter().zip([-22., -2.]) {
        close(train.shafts[id].speed, expected);
        close(train.shafts[id].inertia, 0.5);
    }
    close(train.shafts[d.drive].speed, -12.);
    close(train.shafts[d.drive].inertia, 0.5);
    let initial = train.shafts.clone();
    links.step(&mut world, &mut train, DT).unwrap();
    for (s, old) in train.shafts.iter().zip(initial) {
        close(s.speed, old.speed);
    }
    for id in d.differentials {
        close(train.reactions[id], 0.);
    }
    for id in d.gears {
        close(links.reactions[id], 0.);
    }
}

#[test]
fn equal_wheel_loads_include_the_inertia_of_attached_rigid_bodies() {
    for attached in [false, true] {
        let (mut world, mut train, mut links, d) = setup([0.; 4], false);
        let wheel_inertia = if attached { 3. } else { 1. };
        if attached {
            for shaft in AXLES {
                let mut wheel = Body::new(2., Vec3::X * shaft as f64).unwrap();
                wheel.inertia = Vec3::new(1., 2., 1.);
                let body = world.add_body(wheel);
                links
                    .add(
                        Coupling::Rotation {
                            shaft,
                            body,
                            axis: Vec3::Y,
                        },
                        &world,
                        &train,
                    )
                    .unwrap();
            }
        }
        // The drive and both branches spin together. Carrier and axle
        // inertias are reflected by the square of the bevel ratio.
        let inertia = 1.5 + 0.04 * (2. * 0.6 + 4. * wheel_inertia);
        train.shafts[d.drive].torque = 10. * inertia;
        links.step(&mut world, &mut train, DT).unwrap();
        close(train.shafts[d.drive].speed, 10. * DT);
        let torques = d.spindle_torques(&train).unwrap();
        for i in AXLES {
            close(train.shafts[i].speed, -2. * DT);
            // ChShaftsDriveline4WD reports the opposite of the torque
            // applied to the axle shaft at the differential.
            close(torques[i], 2. * wheel_inertia);
            if attached {
                close(world.body(1 + i).unwrap().angular_velocity.y, -2. * DT);
            }
        }
    }
}

#[test]
fn axle_locks_respect_their_limits_and_report_signed_spindle_torques() {
    let (mut world, mut train, mut links, d) = setup([20., -20., -3., 3.], false);
    engage(&mut train, d.locks[1]);
    engage(&mut train, d.locks[2]);
    links.step(&mut world, &mut train, DT).unwrap();
    // The front clutch slips at capacity. The rear clutch needs just
    // 24 Nm to synchronize the two unit-inertia shafts in one step.
    close(train.reactions[d.locks[1]], -100.);
    close(train.reactions[d.locks[2]], 24.);
    for (s, v) in train.shafts.iter().zip([7.5, -7.5, 0., 0.]) {
        close(s.speed, v);
    }
    for (torque, expected) in d
        .spindle_torques(&train)
        .unwrap()
        .into_iter()
        .zip([100., -100., -24., 24.])
    {
        close(torque, expected);
    }
}

#[test]
fn center_lock_synchronizes_branches_with_reflected_axle_inertia() {
    let (mut world, mut train, mut links, d) = setup([2., 2., -2., -2.], false);
    engage(&mut train, d.locks[0]);
    links.step(&mut world, &mut train, DT).unwrap();
    // Each branch starts at 10 rad/s in opposite directions.
    let branch_inertia = 0.5 + 0.04 * (0.6 + 2.);
    close(train.reactions[d.locks[0]].abs(), 10. * branch_inertia / DT);
    for s in &train.shafts {
        close(s.speed, 0.);
    }
}

#[test]
fn bad_axle_or_chassis_indices_cannot_partially_extend_an_existing_train() {
    let (world, mut train, mut links, _) = setup([0.; 4], false);
    let saved = save_train(&train).unwrap();
    let before = links.clone();
    for (chassis, axles) in [(0, [0, 1, 2, 0]), (0, [0, 1, 2, usize::MAX]), (1, AXLES)] {
        assert!(Driveline4WD::hmmwv(&world, &mut train, &mut links, chassis, axles).is_none());
        assert_eq!(save_train(&train).unwrap(), saved);
        assert_eq!(links, before);
    }
}
