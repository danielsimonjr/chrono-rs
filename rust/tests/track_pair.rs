//! ChSystemSMC with two chains sharing one moving, pitchable M113 chassis.
//! See src/tests/rust/track-drive.sh pair.csv, wheels.csv, suspension.csv, brakes.csv, bds.csv and powertrain.csv.
use chrono_rs::{
    driveline::track::{
        M113BdsControls, M113Controls, M113Driver, M113TrackPair, M113WheelMounts, ShoeLoad,
        TrackBelt,
    },
    math::Vec3,
    powertrain::{ConfiguredPowertrain, DriveMode},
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
    if let Some(wheels) = pair.wheels() {
        for wheel in wheels.as_flattened() {
            p += wheel.velocity * wheel.mass;
        }
    }
    if let Some(carriers) = pair.carriers() {
        for c in carriers.as_flattened() {
            p += c.velocity * c.mass;
        }
    }
    p
}

#[test]
fn differential_shaft_loads_and_moving_belts() {
    replay(
        M113TrackPair::new([0.055; 2], [8.; 2]).unwrap(),
        include_str!("track-pair.csv"),
        false,
    );
}

#[test]
fn both_sides_with_five_road_wheels_and_idler() {
    let mounts = [
        M113WheelMounts {
            arm_angles: [-0.03, -0.03, -0.03, -0.03, 0.02],
            idler_position: -0.004,
        },
        M113WheelMounts {
            arm_angles: [-0.1, -0.1, -0.1, -0.1, 0.03],
            idler_position: -0.004,
        },
    ];
    let pair = M113TrackPair::with_wheels([0.055; 2], [8.; 2], mounts).unwrap();
    replay(pair, include_str!("track-wheels.csv"), false);
}

#[test]
fn dynamic_arm_and_idler_carriers() {
    let mut pair = M113TrackPair::suspended([0.055; 2], [8.; 2]).unwrap();
    let c = pair.carriers().unwrap();
    for side in c {
        assert_eq!(side[0].spring_torque, -10000.);
        assert_eq!(side[5].axial.unwrap().force, 270000.);
        assert!(side[2].axial.is_none());
    }
    let before = pair.clone();
    assert!(pair
        .step_loaded(DT, [0.; 2], GRAVITY, [&[ShoeLoad::default(); 63], &[]])
        .is_none());
    assert_eq!(pair.carriers(), before.carriers());
    assert_eq!(pair.wheels(), before.wheels());
    assert_eq!(pair.chassis(), before.chassis());
    replay(pair, include_str!("track-suspension.csv"), false);
}

#[test]
fn steering_reversal_and_brake_reaction_on_suspended_chassis() {
    replay(
        M113TrackPair::suspended([0.055; 2], [8.; 2]).unwrap(),
        include_str!("track-brakes.csv"),
        true,
    );
}

#[test]
fn bds_shaft_brakes_and_limited_clutch() {
    replay(
        M113TrackPair::suspended([0.055; 2], [8.; 2])
            .unwrap()
            .with_bds()
            .unwrap(),
        include_str!("track-bds.csv"),
        false,
    );
}

#[test]
fn powered_automatic_shifts_and_differential_disconnect() {
    replay(
        M113TrackPair::suspended([0.055; 2], [44.; 2])
            .unwrap()
            .with_powertrain()
            .unwrap(),
        include_str!("track-powertrain.csv"),
        false,
    );
}

fn replay(mut pair: M113TrackPair, csv: &str, driven: bool) {
    let bds = pair.bds().is_some();
    let powered = pair.powertrain().is_some();
    let mut slipping = [0; 3];
    let mut shaft_errors = [0_f64; 5];
    let mut opposing = 0;
    let mut rows = csv.lines();
    let supported = pair.wheels().is_some();
    let suspended = pair.carriers().is_some();
    let carrier_mass = if suspended {
        10. * 75.26 + 2. * 10.
    } else {
        0.
    };
    let wheel_mass = if supported {
        35.56 * 10. + 25.76 * 2.
    } else {
        0.
    };
    let mut wheel_counts = [0; 12];
    let mut heights = [-0.5828, -0.6058];
    let mut peaks = [0_f64; 10];
    let mut supports = [0; 2];
    let mut contacts = [0; 2];
    for step in 1..=if suspended { 64 } else { 48 } {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(
            row.len(),
            if powered {
                392
            } else if bds {
                383
            } else if driven {
                374
            } else if suspended {
                363
            } else if supported {
                219
            } else {
                75
            }
        );
        assert_eq!(row[0], f64::from(step));
        let shafts = if bds {
            [0.; 2]
        } else if driven {
            [row[9], row[42]]
        } else if step <= 24 {
            [600., 120.]
        } else {
            [-200., 400.]
        };
        let v = if step <= 32 {
            Vec3::new(-1.2, 0., 0.4)
        } else {
            Vec3::new(0.85, 0., -0.55)
        };
        let mut external =
            GRAVITY * (7819.24 + 2. * 27.68 + 127. * 18.02 + wheel_mass + carrier_mass);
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
        let terrain = [loads[0].as_slice(), loads[1].as_slice()];
        if bds {
            let controls = M113BdsControls {
                torque: row[363],
                steering: row[364],
                braking: row[365],
                lock: row[366] == 1.,
            };
            if powered {
                let driver = M113Driver {
                    throttle: row[383],
                    mode: match row[384] {
                        -1. => DriveMode::Reverse,
                        0. => DriveMode::Neutral,
                        1. => DriveMode::Forward,
                        _ => unreachable!(),
                    },
                    steering: controls.steering,
                    braking: controls.braking,
                    lock: controls.lock,
                };
                if step == 49 {
                    assert!(pair.disconnect_bds_compiled());
                }
                let old = *pair.powertrain().unwrap();
                let p = pair
                    .step_powered(DT, driver, GRAVITY, Some(terrain))
                    .unwrap();
                assert_eq!(p.applied_torque, old.shaft_torque);
                assert_eq!(p.engine_speed, old.motor_speed);
                assert_eq!(
                    p.gear,
                    match step {
                        3..=10 => 2,
                        25..=28 => 0,
                        29..=40 => -1,
                        _ => 1,
                    }
                );
                assert_eq!(p.ratio, row[386]);
                assert_eq!(p.applied_torque, row[363]);
                assert_eq!(p.engine_torque, row[388]);
                assert_eq!(p.shaft_torque, row[390]);
                assert_eq!(f64::from(p.gear), row[385]);
                assert!((p.engine_speed - row[387]).abs() < 1e-9);
                assert!((p.motor_speed - row[389]).abs() < 1e-9);
                assert_eq!(f64::from(pair.bds_disconnected()), row[391]);
            } else {
                pair.step_bds(DT, controls, GRAVITY, Some(terrain)).unwrap();
            }
            let d = *pair.bds().unwrap();
            let mut verify = |i: usize, x: f64, g: usize| {
                let delta = (x - row[i]).abs();
                shaft_errors[g] = shaft_errors[g].max(delta);
                assert!(
                    delta < [1e-12, 5e-10, 1e-6, 2e-3][g],
                    "step {step} col {i}: {x} vs {} delta {delta:e}",
                    row[i]
                );
            };
            verify(367, d.drive_angle, 0);
            verify(368, d.drive_speed, 1);
            verify(369, d.box_angle, 0);
            verify(370, d.box_speed, 1);
            verify(371, d.gearbox_torque, 2);
            verify(372, d.sprocket_torques[0], 2);
            verify(373, d.sprocket_torques[1], 2);
            // The three stuck clutch rows are dependent. Their CFM of
            // 5e-8 amplifies tiny differences in the saved lock angles.
            // Check the resulting moment on each body to 1e-6 N m even
            // when the three individual multipliers are less precise.
            let clutches = [d.lock, d.brakes[0], d.brakes[1]];
            let triple = clutches.iter().all(|c| !c.slipping);
            for (k, c) in clutches.iter().enumerate() {
                let j = 374 + 3 * k;
                assert_eq!(c.modulation, row[j]);
                assert_eq!(f64::from(c.slipping), row[j + 1], "step {step} clutch {k}");
                slipping[k] += usize::from(c.slipping);
                verify(j + 2, c.reaction, if triple { 3 } else { 2 });
            }
            let [lock, left, right] = [0, 1, 2].map(|k| clutches[k].reaction - row[376 + 3 * k]);
            for delta in [left - lock, right + lock, left + right] {
                shaft_errors[4] = shaft_errors[4].max(delta.abs());
                assert!(
                    delta.abs() < 1e-6,
                    "step {step} clutch moment delta {delta:e}"
                );
            }
            // The gearbox reacts against chassis pitch. Axle shafts
            // spin about -Y and the differential box follows their mean.
            let [left, right] = pair.tracks();
            assert!((0.5 * d.drive_speed + d.box_speed + pair.chassis().speed).abs() < 1e-10);
            let drift = (2. * d.box_speed + left.speed + right.speed).abs();
            if pair.bds_disconnected() {
                assert!(drift > 1e-3);
                assert_eq!(pair.transmitted_torques(), Some([0.; 2]));
                assert!(d.sprocket_torques[0] > 920.);
            } else {
                assert!(drift < 1e-10);
                assert_eq!(pair.transmitted_torques(), Some(d.sprocket_torques));
            }
            if !powered && (2..=3).contains(&step) {
                assert!(!d.lock.slipping && d.lock.reaction < -2400.);
            }
            if !powered && step == 4 {
                assert!(d.lock.slipping && d.lock.reaction == -100.);
            }
        } else if driven {
            let controls = M113Controls {
                torque: row[363],
                steering: row[364],
                braking: row[365],
                gyration: row[366] == 1.,
            };
            let incoming = pair.tracks().map(|s| s.speed);
            let drive = pair
                .step_driven(DT, controls, GRAVITY, Some(terrain))
                .unwrap();
            assert!((drive.speed - row[367]).abs() < 5e-10);
            for (k, speed) in incoming.iter().enumerate() {
                let i = 368 + 3 * k;
                assert!((speed - row[i]).abs() < 5e-10);
                assert_eq!(drive.sprocket_torques[k], row[i + 1]);
                assert_eq!(drive.sprocket_torques[k], -shafts[k]);
                assert!((drive.brake_torques[k] - row[i + 2]).abs() < 1e-10);
            }
            if drive.brake_torques[0] * drive.brake_torques[1] < 0. {
                opposing += 1;
            }
        } else {
            pair.step_loaded(DT, shafts, GRAVITY, terrain).unwrap();
        }
        let chassis = *pair.chassis();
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
                error < [1e-12, 5e-10, 1e-6, 1e-4, 1e-7, 1e-5, 1e-6, 1e-5, 1e-6, 4e-5][group],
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
        if let Some(wheels) = pair.wheels() {
            for (k, w) in wheels.as_flattened().iter().enumerate() {
                let j = 75 + k * 12;
                let idler = k % 6 == 5;
                assert_eq!(
                    [w.mass, w.inertia, w.radius],
                    if idler {
                        [25.76, 1.12, 0.255]
                    } else {
                        [35.56, 2.16, 0.305]
                    }
                );
                assert_eq!(w.contacts as f64, row[j]);
                wheel_counts[k] += w.contacts;
                check(j + 1, w.position.x, 0);
                check(j + 2, w.position.z, 0);
                check(j + 3, w.velocity.x, 1);
                check(j + 4, w.velocity.z, 1);
                check(j + 5, w.angle, 0);
                check(j + 6, w.speed, 1);
                check(j + 7, w.contact_force.x, 6);
                check(j + 8, w.contact_force.z, 6);
                check(j + 9, w.contact_torque, 6);
                let force = if let Some(c) = pair.carriers() {
                    assert_eq!(w.chassis_force, Vec3::ZERO);
                    c.as_flattened()[k].wheel_force
                } else {
                    w.chassis_force
                };
                check(j + 10, force.x, 7);
                check(j + 11, force.z, 7);
            }
        }
        if let Some(carriers) = pair.carriers() {
            for (k, c) in carriers.as_flattened().iter().enumerate() {
                let j = 219 + k * 12;
                let idler = k % 6 == 5;
                assert_eq!(
                    [c.mass, c.inertia],
                    if idler { [10., 0.04] } else { [75.26, 0.77] }
                );
                check(j, c.position.x, 0);
                check(j + 1, c.position.z, 0);
                check(j + 2, c.velocity.x, 1);
                check(j + 3, c.velocity.z, 1);
                check(j + 4, c.angle, 0);
                check(j + 5, c.speed, 1);
                check(j + 6, c.spring_torque, 8);
                if matches!(k % 6, 2 | 3) {
                    assert!(c.axial.is_none());
                    assert_eq!(&row[j + 7..j + 10], &[0.; 3]);
                } else {
                    let a = c.axial.unwrap();
                    check(j + 7, a.length, 0);
                    check(j + 8, a.velocity, 1);
                    check(j + 9, a.force, 8);
                }
                // At 75.26 kg these carrier reactions are particularly
                // sensitive to O(1e-15 m) pivot closure roundoff.
                check(j + 10, c.chassis_force.x, 9);
                check(j + 11, c.chassis_force.z, 9);
            }
        }
    }
    assert!(rows.next().is_none());
    if bds {
        assert_eq!(slipping, if powered { [56, 62, 62] } else { [50, 37, 35] });
        assert_eq!(contacts, if powered { [208, 208] } else { [238, 252] });
        println!("BDS peak angle, speed, torque, triple-lock multiplier and clutch moment errors {shaft_errors:?}");
    } else if driven {
        assert_eq!(contacts, [208, 252]);
        assert_eq!(opposing, 9);
    } else {
        assert_eq!(contacts, if suspended { [180, 158] } else { [166, 152] });
    }
    if powered {
        assert_eq!(supports, [874, 284]);
        assert_eq!(
            wheel_counts,
            [66, 78, 58, 82, 222, 628, 0, 0, 0, 0, 256, 628]
        );
    } else if suspended {
        assert_eq!(supports, [868, 284]);
        assert_eq!(
            wheel_counts,
            [
                62,
                76,
                56,
                80,
                if bds { 216 } else { 218 },
                628,
                0,
                0,
                0,
                0,
                256,
                628
            ]
        );
    } else if supported {
        assert_eq!(supports, [720, 368]);
        assert_eq!(
            wheel_counts,
            [128, 96, 96, 124, 96, 288, 96, 96, 192, 96, 96, 288]
        );
    } else {
        assert_eq!(supports, [720, 285]);
    }
    println!("Moving track pair peak position, speed, gear loads, tension, external force, bearing, wheel loads, wheel bearings, springs and carrier reaction errors {peaks:?}");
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

#[test]
fn mounting_limits_and_wheel_rollback() {
    for invalid in [
        M113WheelMounts {
            arm_angles: [f64::NAN; 5],
            ..Default::default()
        },
        M113WheelMounts {
            arm_angles: [std::f64::consts::PI; 5],
            ..Default::default()
        },
        M113WheelMounts {
            idler_position: -0.5,
            ..Default::default()
        },
    ] {
        assert!(M113TrackPair::with_wheels(
            [0.; 2],
            [0.; 2],
            [M113WheelMounts::default(), invalid]
        )
        .is_none());
    }
    let mut rig =
        M113TrackPair::with_wheels([0.055; 2], [8.; 2], [M113WheelMounts::default(); 2]).unwrap();
    rig.step(DT, [0.; 2], GRAVITY).unwrap();
    let old = rig.clone();
    assert!(rig
        .step_loaded(DT, [0.; 2], GRAVITY, [&[ShoeLoad::default(); 63], &[]])
        .is_none());
    assert_eq!(rig.wheels(), old.wheels());
    assert_eq!(rig.tracks(), old.tracks());
    assert_eq!(rig.chassis(), old.chassis());
}

#[test]
fn brake_couple_is_internal_and_bad_commands_do_not_advance() {
    let mut rig = M113TrackPair::new([0.055; 2], [0.; 2]).unwrap();
    let initial = rig.clone();
    for (torque, steering, braking) in [
        (f64::NAN, 0., 0.),
        (0., 1.1, 0.),
        (0., 0., -0.1),
        (0., 0., 1.1),
        (0., 0., f64::NAN),
    ] {
        let invalid = M113Controls {
            torque,
            steering,
            braking,
            gyration: false,
        };
        assert!(rig.step_driven(DT, invalid, Vec3::ZERO, None).is_none());
    }
    let controls = M113Controls {
        braking: 0.5,
        ..Default::default()
    };
    assert!(rig
        .step_driven(
            DT,
            controls,
            Vec3::ZERO,
            Some([&[ShoeLoad::default(); 63], &[]])
        )
        .is_none());
    assert_eq!(initial.chassis(), rig.chassis());
    assert_eq!(initial.tracks(), rig.tracks());
    let d = rig.step_driven(DT, controls, Vec3::ZERO, None).unwrap();
    // At exactly zero relative speed the C++ brake uses marker +Z, or
    // world -Y on the chassis. Include both axle inertias and orbital
    // momentum of the two gears about the incoming chassis center.
    assert_eq!(d.brake_torques, [-5000.; 2]);
    let c = rig.chassis();
    assert!(c.speed < 0.);
    let mut angular = 27287.61 * c.speed;
    for (k, gear) in rig.tracks().iter().enumerate() {
        assert_eq!(gear.contacts, 0);
        assert!((gear.speed * (0.883 + 0.4) - 5000. * DT).abs() < 1e-14);
        let arm = initial.chassis().gear_positions[k] - initial.chassis().position;
        angular += 1.283 * gear.speed + 27.68 * arm.cross(c.gear_velocities[k]).y;
    }
    assert!(angular.abs() < 1e-10);
}

#[test]
fn brakes_oppose_hub_motion_relative_to_the_moving_chassis() {
    let mut rig = M113TrackPair::new([0.055; 2], [1e-6; 2]).unwrap();
    // Cancel the brake on each gear with drive torque, but let the
    // returned brake moment accelerate the chassis past both gears.
    let controls = M113Controls {
        torque: 20000.,
        braking: 1.,
        ..Default::default()
    };
    let first = rig.step_driven(DT, controls, Vec3::ZERO, None).unwrap();
    assert_eq!(first.brake_torques, [10000.; 2]);
    for gear in rig.tracks() {
        assert!(0. < gear.speed && gear.speed < rig.chassis().speed);
    }
    let second = rig.step_driven(DT, controls, Vec3::ZERO, None).unwrap();
    assert_eq!(second.brake_torques, [-10000.; 2]);
}

#[test]
fn bds_refuses_bad_controls_and_rolls_back_overload_memory() {
    let pair = M113TrackPair::new([0.055; 2], [8.; 2]).unwrap();
    let mut rig = pair.clone().with_bds().unwrap();
    let controls = M113BdsControls {
        torque: 800.,
        lock: true,
        ..Default::default()
    };
    rig.step_bds(DT, controls, GRAVITY, None).unwrap();
    let turn = M113BdsControls {
        steering: 0.5,
        ..controls
    };
    let mut fork = rig.clone();
    let mut invalid = [ShoeLoad::default(); 64];
    invalid[63].force = Vec3::Y;
    assert!(rig
        .step_bds(
            DT,
            turn,
            GRAVITY,
            Some([&[ShoeLoad::default(); 63], &invalid])
        )
        .is_none());
    assert!(rig
        .step_bds(
            DT,
            M113BdsControls {
                torque: f64::NAN,
                ..turn
            },
            GRAVITY,
            None
        )
        .is_none());
    assert!(rig
        .step_bds(
            DT,
            M113BdsControls {
                steering: 2.,
                ..turn
            },
            GRAVITY,
            None
        )
        .is_none());
    assert!(rig
        .step_bds(
            DT,
            M113BdsControls {
                braking: -0.1,
                ..turn
            },
            GRAVITY,
            None
        )
        .is_none());
    assert!(rig.step(DT, [0.; 2], GRAVITY).is_none());
    assert!(rig
        .step_driven(DT, M113Controls::default(), GRAVITY, None)
        .is_none());
    for _ in 0..4 {
        assert_eq!(rig.bds(), fork.bds());
        assert_eq!(rig.chassis(), fork.chassis());
        assert_eq!(rig.tracks(), fork.tracks());
        rig.step_bds(DT, turn, GRAVITY, None).unwrap();
        fork.step_bds(DT, turn, GRAVITY, None).unwrap();
    }
    assert!(rig.with_bds().is_none());
    let mut direct = pair;
    assert!(direct.step_bds(DT, controls, GRAVITY, None).is_none());
    direct.step(DT, [0.; 2], GRAVITY).unwrap();
    assert!(direct.with_bds().is_none());
}

#[test]
fn bad_powered_step_preserves_both_synchronization_delays() {
    let mut base = M113TrackPair::new([0.055; 2], [44.; 2]).unwrap();
    assert!(!base.disconnect_bds());
    assert_eq!(base.transmitted_torques(), None);
    let mut rig = base.with_powertrain().unwrap();
    let driver = M113Driver {
        throttle: 1.,
        ..Default::default()
    };
    for _ in 0..2 {
        assert_eq!(
            rig.step_powered(DT, driver, GRAVITY, None)
                .unwrap()
                .applied_torque,
            0.
        );
    }
    let mut reference = rig.clone();
    for throttle in [-0.01, 1.1, f64::NAN] {
        assert!(rig
            .step_powered(DT, M113Driver { throttle, ..driver }, GRAVITY, None)
            .is_none());
    }
    assert!(rig
        .step_bds(DT, Default::default(), GRAVITY, None)
        .is_none());
    assert!(rig
        .step_powered(
            DT,
            M113Driver {
                mode: DriveMode::Reverse,
                ..driver
            },
            GRAVITY,
            Some([&[ShoeLoad::default(); 63], &[]])
        )
        .is_none());
    for _ in 0..3 {
        let p = rig.step_powered(DT, driver, GRAVITY, None).unwrap();
        assert!(p.applied_torque > 0.);
        assert_eq!(
            p,
            reference.step_powered(DT, driver, GRAVITY, None).unwrap()
        );
        assert_eq!(rig.bds(), reference.bds());
        assert_eq!(rig.tracks(), reference.tracks());
    }
    assert!(rig.disconnect_bds() && rig.disconnect_bds());
    assert!(rig.with_powertrain().is_none());
}

/// ChTrackDrivelineBDS::Disconnect: no driveshaft load and no locking clutch afterwards; the brakes stay.
#[test]
fn a_disconnected_bds_pair_takes_no_torque_and_does_not_lock() {
    let mut rig = M113TrackPair::suspended([0.055; 2], [8.; 2])
        .unwrap()
        .with_bds()
        .unwrap();
    let driven = M113BdsControls {
        torque: 500.,
        lock: true,
        steering: 0.4,
        ..Default::default()
    };
    for _ in 0..4 {
        rig.step_bds(DT, driven, GRAVITY, None).unwrap();
    }
    assert!(rig.bds().unwrap().sprocket_torques[0].abs() > 1.);
    assert!(rig.disconnect_bds());
    assert_eq!(rig.bds().unwrap().sprocket_torques, [0.; 2]);
    assert_eq!(rig.bds().unwrap().lock.reaction, 0.);
    let mut idle = rig.clone();
    let released = M113BdsControls {
        torque: 0.,
        lock: false,
        ..driven
    };
    for _ in 0..4 {
        rig.step_bds(DT, driven, GRAVITY, None).unwrap();
        idle.step_bds(DT, released, GRAVITY, None).unwrap();
        let (d, e) = (rig.bds().unwrap(), idle.bds().unwrap());
        assert_eq!(rig.tracks(), idle.tracks());
        assert_eq!(d.drive_speed, e.drive_speed);
        assert_eq!(d.sprocket_torques, [0.; 2]);
        assert_eq!(d.lock.reaction, 0.);
        assert_eq!(d.brakes, e.brakes);
        assert_eq!(d.brakes[0].modulation, 0.4);
    }
}

#[test]
fn m113_engine_power_limit_and_transmission_end_gears() {
    let mut power = ConfiguredPowertrain::m113().unwrap();
    for expected in [1, 2, 3, 4, 4] {
        let step = power.synchronize(500., 1., DriveMode::Forward).unwrap();
        assert_eq!(power.gear(), expected);
        if expected == 1 {
            assert_eq!(step.motor_torque, 445.);
            assert_eq!(step.shaft_torque, 0.);
        }
        if expected == 2 {
            assert!((step.motor_torque - 156000. * 0.24 / 500.).abs() < 1e-12);
        }
    }
    power.reset();
    power.synchronize(2500., 0.5, DriveMode::Forward).unwrap();
    assert_eq!(
        power
            .synchronize(0., 1., DriveMode::Forward)
            .unwrap()
            .motor_torque,
        0.
    );
}
