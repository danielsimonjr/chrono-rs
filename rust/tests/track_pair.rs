//! ChSystemSMC with two chains sharing one moving, pitchable M113 chassis.
//! See src/tests/rust/track-drive.sh pair.csv.
use chrono_rs::{
    driveline::track::{M113TrackPair, ShoeLoad, TrackBelt},
    math::Vec3,
};

const DT: f64 = 0.000125;
const GRAVITY: Vec3 = Vec3::new(0., 0., -9.81);

fn momentum(pair: &M113TrackPair) -> Vec3 {
    let chassis = pair.chassis();
    let mut p = chassis.velocity * 7819.24;
    for (k, track) in pair.tracks().iter().enumerate() {
        p += chassis.gear_velocities[k] * 27.68;
        for shoe in &track.shoes {
            p += shoe.velocity * 18.02;
        }
    }
    p
}

#[test]
fn differential_shaft_loads_and_moving_belts() {
    let mut rows = include_str!("track-pair.csv").lines();
    let mut pair = M113TrackPair::new([0.055; 2], [8.; 2]).unwrap();
    let mut heights = [-0.5828, -0.6058];
    let mut peaks = [0_f64; 6];
    let mut supports = [0; 2];
    let mut contacts = [0; 2];
    for step in 1..=48 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 75);
        assert_eq!(row[0], f64::from(step));
        let shafts = if step <= 24 {
            [600., 120.]
        } else {
            [-200., 400.]
        };
        let v = if step <= 32 {
            Vec3::new(-1.2, 0., 0.4)
        } else {
            Vec3::new(0.85, 0., -0.55)
        };
        let mut external = GRAVITY * (7819.24 + 2. * 27.68 + 127. * 18.02);
        let mut sums = [Vec3::ZERO; 2];
        let loads = [0, 1].map(|k| {
            let j = 9 + k * 33;
            let belt = TrackBelt {
                span: [-3.055, -0.92],
                height: heights[k],
                velocity: v,
                friction: [0.4, 0.925][k],
            };
            assert_eq!(
                &row[j..j + 5],
                &[
                    shafts[k],
                    belt.height,
                    v.x,
                    v.z,
                    f64::from(belt.friction as f32)
                ]
            );
            let loads = pair.belt_loads(k, DT, belt).unwrap();
            let active = loads.iter().filter(|l| l.force.z > 0.).count();
            supports[k] += active;
            assert_eq!(active as f64, row[j + 5]);
            for l in &loads {
                sums[k] += l.force;
            }
            external += sums[k];
            heights[k] += v.z * DT;
            loads
        });
        let before = momentum(&pair);
        let chassis = *pair
            .step_loaded(DT, shafts, GRAVITY, [&loads[0], &loads[1]])
            .unwrap();
        // Tooth, shaft, pin and bearing impulses are internal. The planar
        // guide only blocks lateral translation and roll/yaw rotation.
        assert!((momentum(&pair) - before - external * DT).norm() < 1e-9);
        let [left, right] = pair.tracks();
        assert_eq!(left.time, right.time);
        assert_eq!((left.contacts + right.contacts) as f64, row[2]);
        let mut check = |i: usize, value: f64, group: usize| {
            let error = (value - row[i]).abs();
            peaks[group] = peaks[group].max(error);
            assert!(
                error < [1e-12, 5e-10, 1e-6, 1e-4, 1e-7, 1e-5][group],
                "step {step} field {i} {value} vs {} delta {error:e}",
                row[i]
            );
        };
        check(1, left.time, 0);
        check(3, chassis.position.x, 0);
        check(4, chassis.position.z, 0);
        check(5, chassis.pitch, 0);
        check(6, chassis.velocity.x, 1);
        check(7, chassis.velocity.z, 1);
        check(8, chassis.speed, 1);
        for (k, state) in [left, right].into_iter().enumerate() {
            contacts[k] += state.contacts;
            let j = 9 + k * 33;
            assert_eq!(state.contacts as f64, row[j + 8]);
            check(j + 6, sums[k].x, 4);
            check(j + 7, sums[k].z, 4);
            check(j + 9, chassis.gear_positions[k].x, 0);
            check(j + 10, chassis.gear_positions[k].z, 0);
            check(j + 11, chassis.gear_velocities[k].x, 1);
            check(j + 12, chassis.gear_velocities[k].z, 1);
            check(j + 13, state.angle, 0);
            check(j + 14, state.speed, 1);
            check(j + 15, state.shaft_speed, 1);
            check(j + 16, state.gear_force.x, 2);
            check(j + 17, state.gear_force.z, 2);
            check(j + 18, state.gear_torque, 2);
            // Relative bearing gap roundoff (~1e-15 m at 2 m offset)
            // contributes m * gap / DT² to the force, several micro-newtons.
            check(j + 19, state.chassis_force.x, 5);
            check(j + 20, state.chassis_force.z, 5);
            for (i, index) in [0, 49].into_iter().enumerate() {
                let l = j + 21 + i * 6;
                let shoe = state.shoes[index];
                check(l, shoe.frame.position.x, 0);
                check(l + 1, shoe.frame.position.z, 0);
                check(l + 2, shoe.velocity.x, 1);
                check(l + 3, shoe.velocity.z, 1);
                check(l + 4, shoe.speed, 1);
                check(l + 5, shoe.tension, 3);
            }
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(contacts, [166, 152]);
    assert_eq!(supports, [720, 285]);
    println!("Moving track pair peak position, speed, gear loads, tension, external force, bearing errors {peaks:?}");
}

#[test]
fn free_fall_and_failed_right_track_leave_both_states_consistent() {
    let mut rig = M113TrackPair::new([0.055; 2], [8., -4.]).unwrap();
    let mut reference = rig.clone();
    let left = [ShoeLoad::default(); 63];
    let mut right = [ShoeLoad::default(); 64];
    let shafts = [7., -3.];
    let c = rig.step(DT, shafts, GRAVITY).unwrap();
    assert!((c.velocity - GRAVITY * DT).norm() < 1e-14);
    assert!(c.speed.abs() < 1e-14);
    reference
        .step_loaded(DT, shafts, GRAVITY, [&left, &right])
        .unwrap();
    right[63].force = Vec3::Y;
    assert!(rig
        .step_loaded(DT, shafts, GRAVITY, [&left, &right])
        .is_none());
    assert!(rig
        .step_loaded(DT, shafts, GRAVITY, [&left, &right[..63]])
        .is_none());
    assert!(rig.step(DT, shafts, Vec3::Y).is_none());
    assert!(rig.step(DT, [1., f64::NAN], GRAVITY).is_none());
    assert_eq!(rig.chassis(), reference.chassis());
    assert_eq!(rig.tracks(), reference.tracks());
    assert!(M113TrackPair::new([0., f64::INFINITY], [0.; 2]).is_none());
}

#[test]
fn left_tooth_impulse_reaches_right_gear_through_chassis() {
    let mut rig = M113TrackPair::new([0.055; 2], [8., 0.]).unwrap();
    for _ in 0..3 {
        rig.step(DT, [0.; 2], Vec3::ZERO).unwrap();
    }
    let [left, right] = rig.tracks();
    let c = rig.chassis();
    assert_eq!((left.contacts, right.contacts), (2, 0));
    assert_eq!(right.gear_force, Vec3::ZERO);
    assert!(c.speed > 0. && c.gear_velocities[1].x < -1e-5);
    assert!((c.gear_velocities[0] - c.gear_velocities[1]).norm() < 1e-13);
    // Only the revolute bearing accelerates the unloaded gear on this step.
    assert!((c.gear_velocities[1] * 27.68 + right.chassis_force * DT).norm() < 1e-12);
    assert!(momentum(&rig).norm() < 1e-10);
}
