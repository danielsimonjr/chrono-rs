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
                rotation: Rotation::Hinge { axis_a, .. },
                ..
            } = world.joints[balancer.hinges[side]]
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
                let axis = beam.direction_to_world(axis_a);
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
            rotation: Rotation::Hinge { axis_a, .. },
            ..
        } = world.joints[b.hinges[0]]
        else {
            panic!();
        };
        let axis = beam.direction_to_world(axis_a);
        let expected = Vec3::new(-angle.sin(), angle.cos(), 0.);
        assert!((axis - expected).norm() < 1e-14, "{quirks}: {axis:?}");
    }
}
