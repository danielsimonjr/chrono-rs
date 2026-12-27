//! Vehicle-specific shaft topologies from ChShaftsDriveline{2,4,6,8}WD.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    driveline::ShaftDriveline,
    math::Vec3,
    physics::{Body, System},
    shaft::{
        checkpoint::{save_train, Train},
        Link, Shaft,
    },
};

const DT: f64 = 0.125;

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-7, "{actual} vs {expected}");
}

fn build(mrole: bool, speeds: &[f64]) -> (System, Train, Couplings, ShaftDriveline) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut chassis = Body::new(1000., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let mut train = Train {
        shafts: speeds
            .iter()
            .map(|&speed| Shaft {
                speed,
                inertia: 1.,
                torque: 0.,
                angle: 0.,
                fixed: false,
            })
            .collect(),
        ..Train::default()
    };
    let mut couplings = Couplings::default();
    let axles: Vec<_> = (0..speeds.len()).collect();
    let make = if mrole {
        ShaftDriveline::mrole
    } else {
        ShaftDriveline::hmmwv
    };
    let drive = make(&world, &mut train, &mut couplings, 0, &axles).unwrap();
    (world, train, couplings, drive)
}

fn clutch(train: &mut Train, id: usize, expected: f64, engage: bool) {
    let Link::Clutch {
        capacity,
        modulation,
        ..
    } = &mut train.links[id]
    else {
        panic!("expected a locking clutch")
    };
    close(*capacity, expected);
    close(*modulation, 0.);
    if engage {
        *modulation = 1.;
    }
}

#[test]
fn vehicle_ratios_inertias_and_lock_capacities_match_each_layout() {
    for (mrole, wheels, capacities) in [
        (false, 2, vec![100.]),
        (true, 2, vec![1000.]),
        (false, 4, vec![100.; 3]),
        (true, 4, vec![100.; 3]),
        (true, 6, vec![100.; 4]),
        (
            true,
            8,
            vec![5000., 5000., 5000., 3000., 3000., 3000., 3000.],
        ),
    ] {
        let (_, mut train, couplings, d) = build(mrole, &vec![0.; wheels]);
        let axles = wheels / 2;
        assert_eq!(d.branches.len(), axles);
        assert_eq!(d.carriers.len(), axles);
        assert_eq!(d.gears.len(), axles);
        assert_eq!(d.groups.len(), if wheels == 8 { 2 } else { 0 });
        assert_eq!(d.hang_on.is_some(), wheels == 6);
        assert_eq!(d.locks.len(), capacities.len());
        assert_eq!(d.differentials.len(), capacities.len());
        if wheels == 2 {
            assert_eq!(d.branches, [d.drive]);
        }
        close(train.shafts[d.drive].inertia, 0.5);
        for &id in d.groups.iter().chain(&d.branches) {
            close(train.shafts[id].inertia, 0.5);
        }
        for (i, &id) in d.gears.iter().enumerate() {
            close(train.shafts[d.carriers[i]].inertia, 0.6);
            let Coupling::Gearbox {
                a,
                b,
                body,
                ratio,
                axis,
                output_axis,
            } = couplings.links[id]
            else {
                panic!()
            };
            assert_eq!((a, b, body), (d.branches[i], d.carriers[i], 0));
            assert_eq!(axis, Vec3::X);
            assert_eq!(output_axis, Some(Vec3::Y));
            close(ratio, if wheels == 8 { -0.1 } else { -0.2 });
        }
        for (&id, limit) in d.locks.iter().zip(capacities) {
            clutch(&mut train, id, limit, false);
        }
    }
}

#[test]
fn symmetric_load_reflects_all_shaft_inertias_into_the_drive() {
    // The drive is itself the branch in 2WD. In 8WD the four branch
    // shafts and two group shafts all turn at drive speed under symmetry.
    for (wheels, parallel, ratio) in [(2, 1., 0.2), (4, 3., 0.2), (8, 7., 0.1)] {
        let (mut world, mut train, mut links, d) = build(true, &vec![0.; wheels]);
        let inertia = parallel * 0.5 + (wheels / 2) as f64 * ratio * ratio * (0.6 + 2.);
        train.shafts[d.drive].torque = 10. * inertia;
        links.step(&mut world, &mut train, DT).unwrap();
        close(train.shafts[d.drive].speed, 10. * DT);
        let torques = d.spindle_torques(&train).unwrap();
        assert_eq!(torques.len(), wheels);
        for (&torque, wheel) in torques.iter().zip(&train.shafts) {
            close(torque, 10. * ratio);
            close(wheel.speed, -10. * ratio * DT);
        }
    }
}

#[test]
fn six_wheel_front_axle_connects_only_through_the_hang_on_clutch() {
    for engaged in [false, true] {
        let (mut world, mut train, mut links, d) = build(true, &[0.; 6]);
        let id = d.hang_on.unwrap();
        clutch(&mut train, id, 100., engaged);
        let axle_inertia = 0.5 + 0.04 * (2. + 0.6);
        let driven = if engaged { 3. } else { 2. };
        train.shafts[d.drive].torque = 10. * (0.5 + driven * axle_inertia);
        links.step(&mut world, &mut train, DT).unwrap();
        close(train.shafts[d.drive].speed, 10. * DT);
        close(
            train.reactions[id],
            if engaged { -10. * axle_inertia } else { 0. },
        );
        for (i, t) in d.spindle_torques(&train).unwrap().into_iter().enumerate() {
            close(t, if i < 2 && !engaged { 0. } else { 2. });
        }
    }
    // A spinning, disconnected front branch does not bias the center.
    let (_, train, _, d) = build(true, &[4., 4., -2., -2., 0., 0.]);
    close(train.shafts[d.branches[0]].speed, -20.);
    close(train.shafts[d.drive].speed, 5.);
}

#[test]
fn eight_wheel_front_group_lock_leaves_the_rear_group_free() {
    let (mut world, mut train, mut links, d) = build(true, &[1., 1., -1., -1., 2., 2., -2., -2.]);
    clutch(&mut train, d.locks[1], 5000., true);
    links.step(&mut world, &mut train, DT).unwrap();
    // Only the first two branches synchronize. Their opposite starting
    // speeds keep both group averages and the drive stationary.
    for (&id, speed) in d.branches.iter().zip([0., 0., -20., 20.]) {
        close(train.shafts[id].speed, speed);
    }
    close(
        train.reactions[d.locks[1]].abs(),
        10. * (0.5 + 0.01 * 2.6) / DT,
    );
    for &id in &d.groups {
        close(train.shafts[id].speed, 0.);
    }
    close(train.shafts[d.drive].speed, 0.);
}

#[test]
fn unsupported_wheel_counts_and_repeated_ids_leave_existing_parts_intact() {
    let (world, mut train, mut links, _) = build(true, &[0.; 8]);
    let saved = save_train(&train).unwrap();
    let previous = links.clone();
    for ids in [
        &[][..],
        &[0, 1, 2],
        &[0, 1, 2, 3, 4, 5, 6, 0],
        &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
    ] {
        assert!(ShaftDriveline::mrole(&world, &mut train, &mut links, 0, ids).is_none());
    }
    assert!(
        ShaftDriveline::hmmwv(&world, &mut train, &mut links, 0, &[0, 1, 2, 3, 4, 5]).is_none()
    );
    assert_eq!(save_train(&train).unwrap(), saved);
    assert_eq!(links, previous);
}

/// Both differentials of the 4WD driveline may turn one axle, as in the vehicle classes that pass the driven axles
/// `[1, 1]` (G500_Vehicle.cpp, Duro_Vehicle.cpp); models_fleet_wrappers.rs compares the motion with those classes. A
/// shaft on both sides is refused.
#[test]
fn two_differentials_may_turn_one_axle() {
    let (world, train, links, _) = build(true, &[0.; 4]);
    for (ids, accepted) in [
        ([2, 3, 2, 3], true),
        ([2, 3, 3, 2], false),
        ([2, 2, 2, 2], false),
    ] {
        let (mut turned, mut coupled) = (train.clone(), links.clone());
        let line = ShaftDriveline::mrole(&world, &mut turned, &mut coupled, 0, &ids);
        assert_eq!(line.is_some(), accepted, "{ids:?}");
        assert_eq!(
            save_train(&turned).unwrap() == save_train(&train).unwrap(),
            !accepted
        );
        assert_eq!(coupled == links, !accepted);
    }
}
