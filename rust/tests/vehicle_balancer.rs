//! Replay the placement of ChBalancer (`src/tests/rust/vehicle-balancer.sh`):
//! beams, masses and revolute joints of two Balancer files on an FMTV chassis
//! at three poses, at rest and moving at 3 m/s.
use chrono_rs::{
    chassis::ChassisSpec,
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::System,
    wheeled::BalancerSpec,
};

/// Placement is a chain of a few rigid transforms of metre-sized values.
const TOL: f64 = 1e-12;

const MTV: &str = include_str!("../../data/vehicle/mtv/chassis/MTV_Balancer.json");
const FMTV: &str = include_str!("../../data/vehicle/mtv/chassis/FMTV_Chassis.json");
/// Identical to skewed.json of the generator.
const SKEWED: &str = r#"{
    "Name": "Skewed Balancer",
    "Type": "Subchassis",
    "Template": "Balancer",
    "Beam": {
        "Mass": 50,
        "COM": [ 0.05, 0.529, 0.02 ],
        "Inertia": [ 0.052, 8.177, 8.208 ],
        "Size": [ 1.4, 0.1, 0.05 ],
        "Pin Location": [ 0.1, 0.55, -0.05 ],
        "Pin Direction": [ 1, 2, 0.5 ]
    },
    "Maximum Pitch": 0.25
}"#;
const LOCATION: Vec3 = Vec3::new(-4.1, 0., 0.26);

fn v(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}

/// Largest component error, with the quaternion sign aligned.
fn check(actual: &[f64], expected: &[f64], what: &str) -> f64 {
    let mut worst: f64 = 0.0;
    for (j, (a, e)) in actual.iter().zip(expected).enumerate() {
        let err = (a - e).abs();
        assert!(err <= TOL, "{what}, field {j}: {a} vs {e}");
        worst = worst.max(err);
    }
    worst
}

fn quat(q: Quat, reference: &[f64]) -> [f64; 4] {
    let s =
        if q.w * reference[0] + q.x * reference[1] + q.y * reference[2] + q.z * reference[3] < 0. {
            -1.
        } else {
            1.
        };
    [s * q.w, s * q.x, s * q.y, s * q.z]
}

fn replay(compiled_quirks: bool) -> (usize, f64) {
    let rows: Vec<Vec<f64>> = include_str!("vehicle-balancer.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 24);
    let (mut compared, mut worst) = (0, 0.0f64);
    for pair in rows.chunks(2) {
        let (spec, pose, speed) = (pair[0][0], pair[0][1], pair[0][2]);
        let frame = Frame::new(
            v(&pair[0][4..7]),
            Quat::new(pair[0][7], pair[0][8], pair[0][9], pair[0][10]),
        );
        let mut world = System::default();
        let chassis = ChassisSpec::from_json(FMTV)
            .unwrap()
            .install(&mut world, frame, speed, false)
            .unwrap();
        let spec_json = if spec == 0. { MTV } else { SKEWED };
        let balancer_spec = BalancerSpec::from_json(spec_json).unwrap();
        let balancer = balancer_spec
            .install_with(&mut world, chassis, LOCATION, compiled_quirks)
            .unwrap();
        for (side, row) in pair.iter().enumerate() {
            let what = format!(
                "quirks {compiled_quirks}, spec {spec}, pose {pose}, speed {speed}, side {side}"
            );
            let beam = world.body(balancer.beams[side]).unwrap();
            let base = world.body(chassis.body).unwrap();
            let Joint::Anchored {
                local_a,
                rotation: Rotation::LockRevolute { marker_a, .. },
                ..
            } = world.joints[balancer.hinges.unwrap()[side]]
            else {
                panic!("{what}: no hinge");
            };
            let q = beam.orientation;
            let mut actual = vec![];
            let mut expected = vec![];
            // Beam pose, mass and inertia, hinge point and the joint limits.
            actual.extend([beam.position.x, beam.position.y, beam.position.z]);
            actual.extend(quat(q, &row[14..18]));
            actual.extend([beam.mass(), beam.inertia.x, beam.inertia.y, beam.inertia.z]);
            let pivot = beam.point_to_world(local_a);
            actual.extend([pivot.x, pivot.y, pivot.z]);
            actual.extend([-balancer_spec.maximum_pitch, balancer_spec.maximum_pitch]);
            expected.extend(&row[11..18]);
            expected.extend(&row[24..31]);
            expected.extend(&row[35..37]);
            // The hinge axis is the Z axis of the C++ joint frame. Without
            // the quirks it agrees with C++ only on the unrotated pose.
            let hinge = Quat::new(row[31], row[32], row[33], row[34]).rotate(Vec3::Z);
            if compiled_quirks || pose == 0. {
                let axis = beam.direction_to_world(marker_a.rotate(Vec3::Z));
                actual.extend([axis.x, axis.y, axis.z]);
                expected.extend([hinge.x, hinge.y, hinge.z]);
            }
            // C++ creates the beams at rest; the documented behaviour gives
            // them the chassis velocity.
            if compiled_quirks || speed == 0. {
                actual.extend([beam.velocity.x, beam.velocity.y, beam.velocity.z]);
                actual.extend([
                    beam.angular_velocity.x,
                    beam.angular_velocity.y,
                    beam.angular_velocity.z,
                ]);
                expected.extend(&row[18..24]);
            } else {
                let center = beam.position;
                assert!(
                    (beam.velocity - base.velocity_at(center)).norm() < TOL,
                    "{what}"
                );
                assert!((base.velocity.norm() - speed).abs() < TOL, "{what}");
            }
            worst = worst.max(check(&actual, &expected, &what));
            compared += 1;
        }
    }
    (compared, worst)
}

/// Composite mass, COM and inertia of both beams in the subchassis frame
/// (`src/tests/rust/vehicle-balancer-inertia.sh`), on the placements of
/// vehicle-balancer.csv. The COM and the tensor are sums of products of
/// metre-sized offsets and masses of 50 kg, so a few ulp of 300 kg m^2.
const INERTIA_TOL: f64 = 1e-11;

#[test]
fn balancer_composite_inertia_matches_cpp() {
    let poses: Vec<Vec<f64>> = include_str!("vehicle-balancer.csv")
        .lines()
        .step_by(2)
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    let rows: Vec<Vec<f64>> = include_str!("vehicle-balancer-inertia.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!((rows.len(), poses.len()), (12, 12));
    let mut worst = 0.0f64;
    for (row, pose) in rows.iter().zip(&poses) {
        assert_eq!(row[..3], pose[..3]);
        let frame = Frame::new(
            v(&pose[4..7]),
            Quat::new(pose[7], pose[8], pose[9], pose[10]),
        );
        for compiled_quirks in [false, true] {
            let mut world = System::default();
            let chassis = ChassisSpec::from_json(FMTV)
                .unwrap()
                .install(&mut world, frame, row[2], false)
                .unwrap();
            let spec = BalancerSpec::from_json(if row[0] == 0. { MTV } else { SKEWED }).unwrap();
            let balancer = spec
                .install_with(&mut world, chassis, LOCATION, compiled_quirks)
                .unwrap();
            let total = balancer
                .inertia_properties(&world, chassis, LOCATION)
                .unwrap();
            let mut actual = vec![total.mass, total.com.x, total.com.y, total.com.z];
            actual.extend(total.inertia.iter().flatten());
            for (j, (a, e)) in actual.iter().zip(&row[3..]).enumerate() {
                let err = (a - e).abs();
                assert!(err <= INERTIA_TOL, "row {row:?} field {j}: {a} vs {e}");
                worst = worst.max(err);
            }
            assert_eq!(actual.len(), row.len() - 3);
        }
    }
    println!("balancer inertia: 12 placements, largest error {worst:.3e}");
}

#[test]
fn balancer_placement_matches_cpp_with_compiled_quirks() {
    let (rows, worst) = replay(true);
    assert_eq!(rows, 24);
    eprintln!("compiled quirks: {rows} beams, largest error {worst:e}");
}

#[test]
fn balancer_placement_matches_cpp_where_it_is_consistent() {
    let (rows, worst) = replay(false);
    assert_eq!(rows, 24);
    eprintln!("documented: {rows} beams, largest error {worst:e}");
}

#[test]
fn documented_hinge_follows_the_chassis_and_the_quirk_doubles_its_yaw() {
    let yaw = 0.6;
    let frame = Frame::new(Vec3::ZERO, Quat::from_axis_angle(Vec3::Z, yaw));
    for (quirks, angle) in [(false, yaw), (true, 2. * yaw)] {
        let mut world = System::default();
        let chassis = ChassisSpec::from_json(FMTV)
            .unwrap()
            .install(&mut world, frame, 0., false)
            .unwrap();
        let b = BalancerSpec::from_json(MTV)
            .unwrap()
            .install_with(&mut world, chassis, LOCATION, quirks)
            .unwrap();
        let beam = world.body(b.beams[0]).unwrap();
        let Joint::Anchored {
            rotation: Rotation::LockRevolute { marker_a, .. },
            ..
        } = world.joints[b.hinges.unwrap()[0]]
        else {
            panic!();
        };
        let axis = beam.direction_to_world(marker_a.rotate(Vec3::Z));
        let expected = Vec3::new(-angle.sin(), angle.cos(), 0.);
        assert!((axis - expected).norm() < 1e-14, "{quirks}: {axis:?}");
    }
}

/// Replay `src/tests/rust/vehicle-balancer-stop.sh`: the left beam swings
/// into the LimitRz of its Chrono revolute joint. The port holds the beam
/// with a maximum-distance stop on a chord of the beam; both restrict
/// sin(pitch / 2), so the beam stops at the same angle in the same step.
#[test]
fn balancer_stop_matches_the_chrono_rotation_limit() {
    use chrono_rs::{joints::Solver, physics::Nsc, solver::ChronoPsor};
    // Measured: 7.1e-16 for the rotation and position, 1.4e-13 rad/s for
    // the rate, which settles to 1e-14 rad/s instead of 1e-77 rad/s.
    const RATE_TOL: f64 = 1e-12;
    let rows: Vec<Vec<f64>> = include_str!("vehicle-balancer-stop.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 128);
    for quirks in [false, true] {
        for (scene, rate) in [(0., 2.), (1., -3.)] {
            let mut world = System::new(Vec3::new(0., 0., -9.81));
            assert!(world.set_nsc(Some(Nsc::default())));
            world.joint_solver = Solver::ChronoPsor;
            assert!(world.set_chrono_psor_settings(ChronoPsor {
                max_iterations: 100,
                ..Default::default()
            }));
            assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
            let chassis = ChassisSpec::from_json(FMTV)
                .unwrap()
                .install(&mut world, Frame::new(Vec3::ZERO, Quat::IDENTITY), 0., true)
                .unwrap();
            let b = BalancerSpec::from_json(MTV)
                .unwrap()
                .install_with(&mut world, chassis, LOCATION, quirks)
                .unwrap();
            world.body_mut(b.beams[0]).unwrap().angular_velocity = Vec3::new(0., rate, 0.);
            let mut worst = [0.0f64; 2];
            for row in rows.iter().filter(|r| r[0] == scene) {
                world.step(1. / 256.).unwrap();
                let beam = world.body(b.beams[0]).unwrap();
                let what = format!("quirks {quirks}, scene {scene}, step {}", row[1]);
                let pose = quat(beam.orientation, &row[2..6]).into_iter().chain([
                    beam.position.x,
                    beam.position.y,
                    beam.position.z,
                ]);
                let expected = row[2..6].iter().chain(&row[9..12]);
                for (a, e) in pose.zip(expected) {
                    assert!((a - e).abs() <= TOL, "{what}: {a} vs {e}");
                    worst[0] = worst[0].max((a - e).abs());
                }
                let w = beam.angular_velocity;
                for (a, e) in [w.x, w.y, w.z].into_iter().zip(&row[6..9]) {
                    assert!((a - e).abs() <= RATE_TOL, "{what}: rate {a} vs {e}");
                    worst[1] = worst[1].max((a - e).abs());
                }
            }
            // The beam ends on the stop: sin(pitch / 2) = sin(0.07).
            let q = world.body(b.beams[0]).unwrap().orientation;
            assert!((q.y.abs() - 0.07f64.sin()).abs() < 1e-12);
            eprintln!(
                "stop, quirks {quirks}, scene {scene}: pose {:e}, rate {:e}",
                worst[0], worst[1]
            );
        }
    }
}
