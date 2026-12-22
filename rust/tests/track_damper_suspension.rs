//! Trailing-arm placement and torsional spring and shock laws of the track damper
//! suspensions, replayed from Chrono's functors and Construct. Tolerance: the laws
//! are one product or one table interpolation, and the placement is a few
//! rotations, so 1e-12 relative to max(1, |value|).
use chrono_rs::{
    driveline::track::{DamperSuspension, RateLaw, Shock},
    math::{Frame, Quat, Vec3},
};

const M113: &str =
    include_str!("../../data/vehicle/M113/suspension/M113_TranslationalDamperSuspension_Left.json");
const TOLERANCE: f64 = 1e-12;

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn rotational() -> String {
    M113.replace(
        "TranslationalDamperSuspension",
        "RotationalDamperSuspension",
    )
}

fn frame(r: &[f64]) -> Frame {
    Frame {
        position: Vec3::new(r[0], r[1], r[2]),
        rotation: Quat::new(r[3], r[4], r[5], r[6]),
    }
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-damper-suspension.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn near(actual: f64, expected: f64, context: &str, worst: &mut f64) {
    let error = (actual - expected).abs() / expected.abs().max(1.);
    *worst = worst.max(error);
    assert!(error < TOLERANCE, "{context}: {actual} vs {expected}");
}

#[test]
fn spring_and_shock_laws_match_the_chrono_functors() {
    let rows = rows();
    let curve = |kind: f64| {
        RateLaw::Curve(
            rows.iter()
                .filter(|r| r[0] == 0. && r[1] == kind)
                .map(|r| [r[3], r[4]])
                .collect(),
        )
    };
    let base = DamperSuspension::from_json(M113).unwrap();
    let (mut worst, mut count) = (0_f64, 0);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (kind, coefficient, preload, rest, x, v, value) =
            (r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
        let spring = |law: RateLaw| DamperSuspension {
            spring: law,
            preload,
            rest_angle: rest,
            ..base.clone()
        };
        let shock = |shock: Shock| DamperSuspension {
            shock,
            ..base.clone()
        };
        let actual = match kind as u32 {
            0 => spring(RateLaw::Linear(coefficient)).spring_torque(rest + x),
            1 => spring(curve(1.)).spring_torque(rest + x),
            2 => {
                shock(Shock::Rotational(RateLaw::Linear(coefficient)))
                    .loads(0., v, 0.)
                    .shock
            }
            3 => shock(Shock::Rotational(curve(3.))).loads(0., v, 0.).shock,
            4 | 5 => {
                let Shock::Translational { chassis, arm, .. } = base.shock.clone() else {
                    unreachable!()
                };
                let law = if kind == 4. {
                    RateLaw::Linear(coefficient)
                } else {
                    curve(5.)
                };
                shock(Shock::Translational { chassis, arm, law })
                    .loads(0., 0., v)
                    .shock
            }
            _ => panic!("kind {kind}"),
        };
        near(
            actual,
            value,
            &format!("kind {kind} x {x} v {v}"),
            &mut worst,
        );
        count += 1;
    }
    println!("damper laws: {count} samples, largest relative error {worst:.3e}");
    assert_eq!(count, 76);
}

#[test]
fn trailing_arm_placement_matches_construct() {
    let mut worst = 0_f64;
    let mut count = [0; 2];
    for r in rows().iter().filter(|r| r[0] == 2.) {
        let translational = r[1] == 1.;
        let text = if translational {
            M113.to_owned()
        } else {
            rotational()
        };
        let suspension = DamperSuspension::from_json(&text).unwrap();
        let pose = suspension
            .arm_pose(frame(&r[2..9]), Vec3::new(r[9], r[10], r[11]))
            .unwrap();
        let context = format!(
            "topology {} case {}",
            r[1],
            count[usize::from(translational)]
        );
        let arm = frame(&r[12..19]);
        let mut compare = |a: &[f64], b: &[f64], what: &str| {
            for (x, y) in a.iter().zip(b) {
                near(*x, *y, &format!("{context} {what}"), &mut worst);
            }
        };
        let flat = |f: Frame| {
            let (p, q) = (f.position, f.rotation);
            [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
        };
        compare(&flat(pose.arm), &flat(arm), "arm");
        compare(&arr(pose.chassis_pin), &r[19..22], "chassis pin");
        compare(&arr(pose.wheel_pin), &r[22..25], "wheel pin");
        let q = pose.joint.rotation;
        compare(&[q.w, q.x, q.y, q.z], &r[25..29], "joint");
        if translational {
            let [c, a] = pose.shock.unwrap();
            compare(&arr(c), &r[29..32], "shock chassis");
            compare(&arr(a), &r[32..35], "shock arm");
            near(pose.shock_length(), (a - c).norm(), &context, &mut worst);
        } else {
            assert!(pose.shock.is_none() && pose.shock_length() == 0.);
        }
        // The arm x axis runs from the chassis pin to the wheel pin, and its z
        // axis is perpendicular to the suspension Y axis.
        let along = pose.arm.rotation.rotate(Vec3::X);
        let pins = (pose.wheel_pin - pose.chassis_pin).norm();
        assert!((along * pins - (pose.wheel_pin - pose.chassis_pin)).norm() < 1e-12);
        count[usize::from(translational)] += 1;
    }
    println!("damper placement: {count:?} cases, largest relative error {worst:.3e}");
    assert_eq!(count, [20, 20]);
}

#[test]
fn reads_the_m113_descriptions_and_rejects_bad_ones() {
    let s = DamperSuspension::from_json(M113).unwrap();
    assert_eq!(s.arm_mass, 75.26);
    assert_eq!(s.arm_inertia, Vec3::new(0.37, 0.77, 0.77));
    assert_eq!(s.arm_com, Vec3::new(0.144, -0.12, 0.067));
    assert_eq!(
        (s.arm_chassis, s.arm_wheel),
        (Vec3::new(0.288, -0.12, 0.134), Vec3::new(0., -0.12, 0.))
    );
    assert_eq!(
        (s.rest_angle, s.preload, s.spring.clone()),
        (0., -1e4, RateLaw::Linear(2.5e4))
    );
    assert_eq!(s.spring_damper, Some(500.));
    let Shock::Translational { chassis, arm, law } = s.shock else {
        panic!("shock");
    };
    assert_eq!(
        (chassis, arm, law),
        (
            Vec3::new(-0.3, -0.12, 0.3),
            Vec3::new(0.184, -0.12, -0.106),
            RateLaw::Linear(100.)
        )
    );
    // The rotational reader ignores the shock points and the spring damping.
    let r = DamperSuspension::from_json(&rotational()).unwrap();
    assert_eq!(
        (r.spring_damper, r.shock),
        (None, Shock::Rotational(RateLaw::Linear(100.)))
    );
    // Both sides and the Marder files read.
    for text in [
        include_str!(
            "../../data/vehicle/M113/suspension/M113_TranslationalDamperSuspension_Right.json"
        ),
        include_str!(
            "../../data/vehicle/M113_RS/suspension/M113_TranslationalDamperSuspension_Left.json"
        ),
        include_str!("../../data/vehicle/Marder/suspension/translationalDamper0.json"),
        include_str!("../../data/vehicle/Marder/suspension/translationalDamper1.json"),
    ] {
        assert!(DamperSuspension::from_json(text).is_some());
    }
    let curve = M113.replace(
        r#""Damping Coefficient":        1e2"#,
        r#""Curve Data": [[-1,-5],[0,0],[1,5]]"#,
    );
    let Shock::Translational { law, .. } = DamperSuspension::from_json(&curve).unwrap().shock
    else {
        panic!("shock");
    };
    assert_eq!(law, RateLaw::Curve(vec![[-1., -5.], [0., 0.], [1., 5.]]));
    assert_eq!(law.at(0.5), 2.5);
    assert_eq!(law.at(7.), 5.);
    for bad in [
        M113.replace("TranslationalDamperSuspension", "LinearDamperSuspension"),
        M113.replace(r#""TrackSuspension""#, r#""Suspension""#),
        M113.replace("Suspension Arm", "Arm"),
        M113.replace("75.26", "0"),
        M113.replace("75.26", "-3"),
        M113.replace("Location Wheel", "Wheel"),
        M113.replace("2.5e4", r#""2.5e4""#),
        M113.replace("Spring Constant", "Constant"),
        M113.replace("Location Arm", "Arm Location"),
        M113.replace(
            r#""Damping Coefficient":        1e2"#,
            r#""Curve Data": [[1,5],[1,0]]"#,
        ),
        M113.replace(
            r#""Damping Coefficient":        1e2"#,
            r#""Curve Data": []"#,
        ),
        M113.replace(
            r#""Damping Coefficient":        1e2"#,
            r#""Damping Coefficient": "x""#,
        ),
        M113.replace("5e2", "null"),
        M113.replace("2.5e4", "1e999"),
    ] {
        assert!(DamperSuspension::from_json(&bad).is_none(), "{bad}");
    }
}

#[test]
fn degenerate_arms_and_poses_are_rejected() {
    let s = DamperSuspension::from_json(M113).unwrap();
    let ok = |s: &DamperSuspension| s.arm_pose(Frame::IDENTITY, Vec3::ZERO).is_some();
    assert!(ok(&s));
    // A zero-length arm and an arm along the suspension Y axis have no direction.
    assert!(!ok(&DamperSuspension {
        arm_wheel: s.arm_chassis,
        ..s.clone()
    }));
    assert!(!ok(&DamperSuspension {
        arm_wheel: s.arm_chassis + Vec3::Y * 0.3,
        ..s.clone()
    }));
    assert!(!ok(&DamperSuspension {
        arm_mass: f64::NAN,
        ..s.clone()
    }));
    assert!(!ok(&DamperSuspension {
        spring: RateLaw::Curve(vec![]),
        ..s.clone()
    }));
    assert!(!ok(&DamperSuspension {
        spring: RateLaw::Curve(vec![[1., 0.], [1., 1.]]),
        ..s.clone()
    }));
    let bad = [
        Frame {
            position: Vec3::X * f64::NAN,
            ..Frame::IDENTITY
        },
        Frame {
            rotation: Quat::new(2., 0., 0., 0.),
            ..Frame::IDENTITY
        },
    ];
    for chassis in bad {
        assert!(s.arm_pose(chassis, Vec3::ZERO).is_none());
    }
    assert!(s
        .arm_pose(Frame::IDENTITY, Vec3::X * f64::INFINITY)
        .is_none());
}
