//! The suspension test rig replayed from the real Chrono classes
//! (src/tests/rust/suspension-test-rig.sh): ChSuspensionTestRigPlatform and
//! ChSuspensionTestRigPushrod built from the rig files of data/vehicle and advanced with their
//! full dynamics. The C++ spindle positions at the design configuration, the tire radius, and
//! per step the driver inputs and the spindle and post heights are inputs of the replay; the
//! offsets, delay, posts, ride heights, the steering and post inputs that the rig keeps, the
//! actuator setpoints and rates, the wheel travel and the terrain heights are compared.
//! The rig arithmetic is a few sums and products of the same numbers in the same order, so
//! the tolerance is 1e-14 relative to max(1, |value|).
use chrono_rs::math::Vec3;
use chrono_rs::wheeled::{
    SuspensionRigAxle, SuspensionRigInputs, SuspensionRigKind, SuspensionRigSpec, SuspensionTestRig,
};

const TOLERANCE: f64 = 1e-14;
const STEP: f64 = 1e-3;
const RIGS: [&str; 5] = [
    "hmmwv/suspensionTest/HMMWV_ST_front.json",
    "hmmwv/suspensionTest/HMMWV_ST_front.json",
    "mtv/suspensionTest/MTV_ST_rear.json",
    "generic/suspensionTest/STR_example.json",
    "uaz/suspensionTest/UAZ_ST_front.json",
];

fn spec(case: usize) -> SuspensionRigSpec {
    let file = format!(
        "{}/../data/vehicle/{}",
        env!("CARGO_MANIFEST_DIR"),
        RIGS[case]
    );
    let text = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"));
    let mut spec = SuspensionRigSpec::from_json(&text).unwrap();
    if case == 4 {
        // The generator calls SetInitialRideHeight(-1) on the UAZ rig.
        spec.ride_height = -1.;
    }
    spec
}

struct Check {
    worst: f64,
}

impl Check {
    fn eq(&mut self, actual: f64, expected: f64, what: &str) {
        let error = (actual - expected).abs() / expected.abs().max(1.);
        self.worst = self.worst.max(error);
        assert!(error <= TOLERANCE, "{what}: {actual} vs {expected}");
    }
}

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

#[test]
fn rig_matches_the_real_classes() {
    let mut check = Check { worst: 0. };
    let mut rig: Option<(usize, SuspensionTestRig)> = None;
    let mut spindles: Vec<[Vec3; 2]> = Vec::new();
    let mut counts = [0usize; 2];
    for line in include_str!("suspension-test-rig.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let case = r[1] as usize;
        if r[0] == 0. {
            counts[0] += 1;
            let kind = if r[2] == 1. {
                SuspensionRigKind::Pushrod
            } else {
                SuspensionRigKind::Platform
            };
            let n = r[3] as usize;
            let spec = spec(case);
            assert_eq!(spec.axles.len(), n);
            check.eq(spec.displacement_limit, r[5], "limit");
            check.eq(spec.ride_height, r[6], "ride height");
            let axles: Vec<SuspensionRigAxle> = (0..n)
                .map(|i| {
                    let a = &r[7 + 15 * i..];
                    SuspensionRigAxle {
                        spindle: [v(&a[2..]), v(&a[5..])],
                        tire_radius: a[1],
                    }
                })
                .collect();
            let mut built =
                SuspensionTestRig::new(kind, &axles, spec.displacement_limit, spec.ride_height)
                    .unwrap();
            built.compiled_quirks = true;
            check.eq(built.delay(), r[4], "delay");
            for i in 0..n {
                let a = &r[7 + 15 * i..];
                check.eq(built.offsets()[i], a[0], "offset");
                let posts = built.posts(i).unwrap();
                for (k, p) in posts.iter().enumerate() {
                    for (c, x) in [p.x, p.y, p.z].into_iter().enumerate() {
                        check.eq(x, a[8 + 3 * k + c], "post");
                    }
                }
                let heights = match kind {
                    SuspensionRigKind::Platform => posts.map(|p| p.z),
                    SuspensionRigKind::Pushrod => axles[i].spindle.map(|p| p.z),
                };
                check.eq(
                    built.ride_height(i, heights, a[1]).unwrap(),
                    a[14],
                    "start ride height",
                );
            }
            spindles = axles.iter().map(|a| a.spindle).collect();
            rig = Some((case, built));
            continue;
        }
        counts[1] += 1;
        let (rig_case, rig) = rig.as_mut().unwrap();
        assert_eq!(*rig_case, case);
        let n = rig.axle_count();
        let time = r[3];
        let d = &r[5..];
        let driver = SuspensionRigInputs {
            steering: r[4],
            left: (0..n).map(|i| d[4 * i]).collect(),
            right: (0..n).map(|i| d[4 * i + 1]).collect(),
            left_speed: (0..n).map(|i| d[4 * i + 2]).collect(),
            right_speed: (0..n).map(|i| d[4 * i + 3]).collect(),
            time,
            ended: false,
        };
        let before = &d[4 * n..];
        let spindle_z: Vec<[f64; 2]> = (0..n).map(|i| [before[4 * i], before[4 * i + 1]]).collect();
        let posts_z: Vec<[f64; 2]> = (0..n)
            .map(|i| [before[4 * i + 2], before[4 * i + 3]])
            .collect();
        let after = &before[4 * n..];
        let step = rig.advance(time, &driver, &spindle_z).unwrap();
        let what = format!("case {case} step {}", r[2]);
        check.eq(step.steering, after[0], &what);
        for i in 0..n {
            check.eq(step.inputs[i][0], after[1 + 2 * i], &what);
            check.eq(step.inputs[i][1], after[2 + 2 * i], &what);
            let a = &after[1 + 2 * n + 14 * i..];
            check.eq(step.setpoint[i][0], a[0], &what);
            check.eq(step.setpoint[i][1], a[1], &what);
            check.eq(step.setpoint_speed[i][0], a[2], &what);
            check.eq(step.setpoint_speed[i][1], a[3], &what);
            let now = time + STEP;
            for side in 0..2 {
                let travel = rig.wheel_travel(i, side, now, a[4 + side]).unwrap();
                check.eq(travel, a[6 + side], &format!("{what} travel"));
                let s = spindles[i][side];
                // The terrain heights come from the posts before the vehicle step.
                let height = rig.terrain_height(s.x, s.y, &posts_z).unwrap();
                check.eq(height, a[12 + side], &format!("{what} terrain"));
            }
            let ride = rig.ride_height(i, [a[8], a[9]], a[11]).unwrap();
            check.eq(ride, a[10], &format!("{what} ride"));
        }
    }
    println!(
        "suspension test rig: {counts:?} rows, largest relative error {:.3e}",
        check.worst
    );
    assert_eq!(counts[0], 5);
    assert!(counts[1] > 300, "{counts:?}");
}

/// The documented wheel travel: the delay phase records the spindle heights, so the
/// travel after the delay is measured from the ride height. The C++ code measures it
/// from the design heights.
#[test]
fn wheel_travel_reference_follows_the_ride_height_phase() {
    let axle = SuspensionRigAxle {
        spindle: [Vec3::new(1., 0.9, 0.), Vec3::new(1., -0.9, 0.)],
        tire_radius: 0.45,
    };
    let mut rig = SuspensionTestRig::new(SuspensionRigKind::Pushrod, &[axle], 0.15, 0.5).unwrap();
    assert_eq!(rig.delay(), 0.5);
    assert!((rig.offsets()[0] - (0.45 - 0.5)).abs() < 1e-15);
    let driver = SuspensionRigInputs {
        steering: 0.,
        left: vec![0.],
        right: vec![0.],
        left_speed: vec![0.],
        right_speed: vec![0.],
        time: 0.,
        ended: false,
    };
    let mut quirk = rig.clone();
    quirk.compiled_quirks = true;
    for r in [&mut rig, &mut quirk] {
        r.advance(0.25, &driver, &[[0.02, 0.03]]).unwrap();
        r.advance(0.499, &driver, &[[0.04, 0.05]]).unwrap();
        // After the delay the references stay.
        r.advance(0.6, &driver, &[[0.3, 0.3]]).unwrap();
    }
    assert_eq!(rig.spindle_reference(), [[0.04, 0.05]]);
    assert_eq!(quirk.spindle_reference(), [[0., 0.]]);
    assert_eq!(rig.wheel_travel(0, 0, 0.7, 0.1), Some(0.1 - 0.04));
    assert_eq!(quirk.wheel_travel(0, 1, 0.7, 0.1), Some(0.1));
    assert_eq!(rig.wheel_travel(0, 1, 0.4, 0.1), Some(0.));
    assert_eq!(rig.wheel_travel(0, 2, 0.7, 0.1), None);
}

#[test]
fn rejected_inputs_keep_the_state() {
    let axle = SuspensionRigAxle {
        spindle: [Vec3::new(0., 0.8, 0.), Vec3::new(0., -0.8, 0.)],
        tire_radius: 0.4,
    };
    assert!(SuspensionTestRig::new(SuspensionRigKind::Platform, &[], 0.1, 0.5).is_none());
    let bad = SuspensionRigAxle {
        tire_radius: 0.,
        ..axle
    };
    assert!(SuspensionTestRig::new(SuspensionRigKind::Platform, &[bad], 0.1, 0.5).is_none());
    assert!(SuspensionTestRig::new(SuspensionRigKind::Platform, &[axle], f64::NAN, 0.5).is_none());
    let mut rig = SuspensionTestRig::new(SuspensionRigKind::Platform, &[axle], 0.1, -1.).unwrap();
    assert_eq!((rig.delay(), rig.offsets()), (0., &[0.][..]));
    let before = rig.clone();
    let two = SuspensionRigInputs {
        steering: 0.3,
        left: vec![0.5; 2],
        right: vec![0.5; 2],
        left_speed: vec![0.; 2],
        right_speed: vec![0.; 2],
        time: 0.,
        ended: false,
    };
    assert!(rig.advance(0.1, &two, &[[0., 0.]]).is_none());
    assert!(rig.advance(f64::NAN, &two, &[[0., 0.]]).is_none());
    // One axle with a short right input: rejected, not indexed.
    let short = SuspensionRigInputs {
        left: vec![0.5],
        right: vec![],
        left_speed: vec![0.],
        right_speed: vec![0.],
        ..two.clone()
    };
    assert!(rig.advance(0.1, &short, &[[0., 0.]]).is_none());
    assert_eq!(short.to_numbers(0.).len(), 4);
    assert_eq!(rig, before);
    assert!(rig.posts(0).is_some() && rig.posts(1).is_none());
    assert!(rig.terrain_height(f64::INFINITY, 0., &[[0., 0.]]).is_none());
    assert!(rig.ride_height(1, [0., 0.], 0.4).is_none());
    // The rig file reader: the type and the required keys.
    let file = r#"{"Type": "SuspensionTestRig", "Vehicle Input File": "a//b.json",
        "Test Axle Indices": [0, 2], "Displacement Limit": 0.1}"#;
    let spec = SuspensionRigSpec::from_json(file).unwrap();
    assert_eq!(spec.vehicle_file, "a//b.json");
    assert_eq!((spec.axles, spec.ride_height), (vec![0, 2], -1.));
    assert!(SuspensionRigSpec::from_json(&file.replace("SuspensionTestRig", "Rig")).is_none());
    assert!(SuspensionRigSpec::from_json(&file.replace("[0, 2]", "[0, -1]")).is_none());
    assert!(
        SuspensionRigSpec::from_json(&file.replace("\"Displacement Limit\": 0.1", "\"X\": 1"))
            .is_none()
    );
}

/// ChSuspensionTestRigPlatform::UpdateActuators and the pushrod version document that a
/// positive input moves the post or spindle up, but the motor moves its body by minus the
/// setpoint along +Z: the compiled HMMWV platform rig of suspension-test-rig.csv settles at
/// a ride height of 0.4918 m for 0.5 m. The default sign is the documented one.
#[test]
fn actuator_motion_follows_the_documented_sign() {
    let axle = SuspensionRigAxle {
        spindle: [Vec3::new(1., 0.9, -0.026), Vec3::new(1., -0.9, -0.026)],
        tire_radius: 0.47,
    };
    let mut rig = SuspensionTestRig::new(SuspensionRigKind::Platform, &[axle], 0.15, 0.5).unwrap();
    assert_eq!(rig.actuator_motion(0.01), 0.01);
    // The platform offset brings the posts to minus the ride height with the documented sign.
    let posts = rig
        .posts(0)
        .unwrap()
        .map(|p| p.z + rig.actuator_motion(rig.offsets()[0]));
    assert!((rig.ride_height(0, posts, 0.47).unwrap() - 0.5).abs() < 1e-15);
    rig.compiled_quirks = true;
    assert_eq!(rig.actuator_motion(0.01), -0.01);
    let posts = rig
        .posts(0)
        .unwrap()
        .map(|p| p.z + rig.actuator_motion(rig.offsets()[0]));
    let compiled = rig.ride_height(0, posts, 0.47).unwrap();
    assert!(
        (compiled - (0.5 - 2. * (0.5 - 0.496))).abs() < 1e-15,
        "{compiled}"
    );
}

/// ChSuspensionTestRigPushrod::CalcDisplacementOffset returns the tire radius less the ride
/// height, the spindle height that gives the ride height, as a displacement from the design
/// spindle height. The default offset is the displacement that reaches the ride height;
/// compiled_quirks gives the C++ offset.
#[test]
fn pushrod_offset_reaches_the_ride_height() {
    let axle = SuspensionRigAxle {
        spindle: [Vec3::new(1., 0.9, -0.026), Vec3::new(1., -0.9, -0.026)],
        tire_radius: 0.47,
    };
    let mut rig = SuspensionTestRig::new(SuspensionRigKind::Pushrod, &[axle], 0.15, 0.5).unwrap();
    let offset = rig.offsets()[0];
    assert!((offset - (0.47 - 0.5 + 0.026)).abs() < 1e-15, "{offset}");
    let spindles = axle.spindle.map(|p| p.z + rig.actuator_motion(offset));
    assert!((rig.ride_height(0, spindles, 0.47).unwrap() - 0.5).abs() < 1e-15);
    rig.compiled_quirks = true;
    assert!((rig.offsets()[0] - (0.47 - 0.5)).abs() < 1e-15);
}

/// `TestRigTerrain::GetHeight` returns the right post for `loc.y() < 0` and the left post
/// otherwise, so a point on the center plane (y = 0) sees the left post; the nearest axle
/// in X wins, and a point 1000 m or more from every axle uses axle 0.
#[test]
fn terrain_height_picks_the_side_and_the_nearest_axle() {
    let axle = |x: f64| SuspensionRigAxle {
        spindle: [Vec3::new(x, 0.9, 0.), Vec3::new(x, -0.9, 0.)],
        tire_radius: 0.45,
    };
    let rig = SuspensionTestRig::new(
        SuspensionRigKind::Platform,
        &[axle(1.), axle(-2.)],
        0.1,
        -1.,
    )
    .unwrap();
    let posts = [[-0.1, -0.2], [-0.3, -0.4]];
    assert_eq!(rig.terrain_height(1., 0., &posts), Some(-0.1));
    assert_eq!(rig.terrain_height(1., -1e-300, &posts), Some(-0.2));
    assert_eq!(rig.terrain_height(-1.6, 0.5, &posts), Some(-0.3));
    assert_eq!(rig.terrain_height(-3000., -0.5, &posts), Some(-0.2));
}
