//! Carrier placement, distance tensioner ramp and translational tensioner force
//! of the track idlers, replayed from Chrono's DistanceIdlerFunction, spring-damper
//! functors and Construct. Tolerance: the laws are a product or one table
//! interpolation, and the placement is a few rotations, so 1e-12 relative to
//! max(1, |value|).
use chrono_rs::{
    driveline::track::{Idler, RateLaw, Tensioner},
    math::{Frame, Quat, Vec3},
};

const TRANSLATIONAL: &str =
    include_str!("../../data/vehicle/M113_RS/idler/M113_DoubleIdler_Translational_Left.json");
const DISTANCE: &str =
    include_str!("../../data/vehicle/M113_RS/idler/M113_DoubleIdler_Distance_Left.json");
const TOLERANCE: f64 = 1e-12;

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn frame(r: &[f64]) -> Frame {
    Frame {
        position: Vec3::new(r[0], r[1], r[2]),
        rotation: Quat::new(r[3], r[4], r[5], r[6]),
    }
}

fn flat(f: Frame) -> [f64; 7] {
    let (p, q) = (f.position, f.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-idler.csv")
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
fn tensioner_force_matches_the_chrono_spring_dampers() {
    let rows = rows();
    let table = |kind: f64| {
        RateLaw::Curve(
            rows.iter()
                .filter(|r| r[0] == 0. && r[1] == kind)
                .map(|r| [r[3], r[4]])
                .collect(),
        )
    };
    let base = Idler::from_json(TRANSLATIONAL).unwrap();
    let (mut worst, mut count) = (0_f64, 0);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (kind, k, c, preload, free, length, rate, force) =
            (r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]);
        let Tensioner::Spring {
            chassis, carrier, ..
        } = base.tensioner.clone()
        else {
            unreachable!()
        };
        let (spring, damper) = if kind == 0. {
            (RateLaw::Linear(k), RateLaw::Linear(c))
        } else {
            (table(1.), table(3.))
        };
        let idler = Idler {
            tensioner: Tensioner::Spring {
                chassis,
                carrier,
                free_length: free,
                preload,
                spring,
                damper,
            },
            ..base.clone()
        };
        let actual = idler.tension(length, rate).unwrap();
        near(
            actual,
            force,
            &format!("kind {kind} length {length} rate {rate}"),
            &mut worst,
        );
        count += 1;
    }
    println!("idler tension: {count} samples, largest relative error {worst:.3e}");
    assert_eq!(count, 84);
}

#[test]
fn distance_ramp_matches_the_chrono_function() {
    let idler = Idler::from_json(DISTANCE).unwrap();
    let Tensioner::Distance { time, distance, .. } = idler.tensioner else {
        unreachable!()
    };
    let mut worst = 0_f64;
    let mut count = 0;
    for r in rows().iter().filter(|r| r[0] == 3.) {
        // The file holds time 0.3 and distance 0.35, the same as the fixture ramp.
        assert_eq!((r[1], r[3]), (time, distance));
        near(
            idler.actuator_distance(r[2], r[4]).unwrap(),
            r[5],
            "ramp",
            &mut worst,
        );
        count += 1;
    }
    println!("idler ramp: {count} samples, largest relative error {worst:.3e}");
    assert_eq!(count, 8);
    // A spring tensioner has no actuator, and a distance tensioner has no spring.
    assert!(idler.tension(0.5, 0.).is_none());
    assert!(Idler::from_json(TRANSLATIONAL)
        .unwrap()
        .actuator_distance(0., 0.)
        .is_none());
}

#[test]
fn carrier_placement_matches_construct() {
    let mut worst = 0_f64;
    let mut count = [0; 2];
    for r in rows().iter().filter(|r| r[0] == 2.) {
        let translational = r[1] == 1.;
        let pitch = r[2];
        let text = if translational {
            TRANSLATIONAL.to_owned()
        } else {
            DISTANCE.to_owned()
        };
        let mut idler = Idler::from_json(&text).unwrap();
        idler.pitch_angle = pitch;
        let pose = idler
            .carrier_pose(frame(&r[3..10]), Vec3::new(r[10], r[11], r[12]))
            .unwrap();
        let context = format!(
            "topology {} case {}",
            r[1],
            count[usize::from(translational)]
        );
        let mut compare = |a: &[f64], b: &[f64], what: &str| {
            for (x, y) in a.iter().zip(b) {
                near(*x, *y, &format!("{context} {what}"), &mut worst);
            }
        };
        compare(&flat(pose.carrier), &r[13..20], "carrier");
        compare(&arr(pose.joint.position), &r[20..23], "chassis point");
        compare(&arr(pose.wheel), &r[23..26], "wheel point");
        let q = pose.joint.rotation;
        compare(&[q.w, q.x, q.y, q.z], &r[26..30], "joint");
        compare(&arr(pose.tensioner[0]), &r[30..33], "tensioner first");
        compare(&arr(pose.tensioner[1]), &r[33..36], "tensioner second");
        near(pose.tensioner_length(), r[36], &context, &mut worst);
        if !translational {
            // The ramp starts from the assembled length of the actuator.
            near(
                idler
                    .actuator_distance(pose.tensioner_length(), 0.)
                    .unwrap(),
                r[37],
                &context,
                &mut worst,
            );
        }
        count[usize::from(translational)] += 1;
    }
    println!("idler placement: {count:?} cases, largest relative error {worst:.3e}");
    assert_eq!(count, [16, 48]);
}

#[test]
fn reads_the_idler_descriptions_and_rejects_bad_ones() {
    let t = Idler::from_json(TRANSLATIONAL).unwrap();
    assert_eq!(
        (t.carrier_mass, t.carrier_inertia),
        (10., Vec3::new(0.04, 0.04, 0.04))
    );
    assert_eq!(
        (t.carrier_com, t.carrier_wheel),
        (Vec3::new(0., -0.1, 0.), Vec3::ZERO)
    );
    assert_eq!(t.carrier_chassis, Vec3::new(0., -0.2, 0.));
    assert_eq!(
        t.tensioner,
        Tensioner::Spring {
            chassis: Vec3::new(-0.5, -0.2, 0.),
            carrier: Vec3::new(0., -0.2, 0.),
            free_length: 0.75,
            preload: 2e4,
            spring: RateLaw::Linear(1e6),
            damper: RateLaw::Linear(1.4e4),
        }
    );
    let d = Idler::from_json(DISTANCE).unwrap();
    assert_eq!(
        d.tensioner,
        Tensioner::Distance {
            carrier: Vec3::new(-0.09, -0.1, -0.09),
            arm: Vec3::new(-0.22, -0.1, 0.1),
            time: 0.3,
            distance: 0.35,
        }
    );
    // The preload is a force and the free length a distance, so a tension at the
    // free length with no rate is the preload.
    assert_eq!(t.tension(0.75, 0.), Some(2e4));
    assert!((t.tension(0.85, 0.5).unwrap() - (2e4 - 1e5 - 7e3)).abs() < 1e-8);
    for text in [
        include_str!("../../data/vehicle/M113/idler/M113_DoubleIdler_Left.json"),
        include_str!("../../data/vehicle/M113/idler/M113_DoubleIdler_Right.json"),
        include_str!("../../data/vehicle/M113_RS/idler/M113_DoubleIdler_Distance_Right.json"),
        include_str!("../../data/vehicle/M113_RS/idler/M113_DoubleIdler_Translational_Right.json"),
        include_str!("../../data/vehicle/Marder/idler/idler0.json"),
        include_str!("../../data/vehicle/Marder/idler/idler1.json"),
    ] {
        assert!(Idler::from_json(text).is_some());
    }
    // A table pair needs both tables, a linear pair needs both coefficients, and the
    // two forms do not mix.
    let curved = TRANSLATIONAL.replace(
        r#""Spring Coefficient": 1e6,"#,
        r#""Spring Curve Data": [[-1, -9], [0, 0], [1, 9]],"#,
    );
    assert!(Idler::from_json(&curved).is_none());
    let both = curved.replace(
        r#""Damping Coefficient": 1.4e4"#,
        r#""Damper Curve Data": [[-1, -3], [1, 3]]"#,
    );
    let Tensioner::Spring { spring, damper, .. } = Idler::from_json(&both).unwrap().tensioner
    else {
        panic!("tensioner");
    };
    assert_eq!(spring.at(0.5), 4.5);
    assert_eq!(damper.at(5.), 3.);
    for bad in [
        TRANSLATIONAL.replace("TranslationalIdler", "DistanceIdler"),
        DISTANCE.replace("DistanceIdler", "TranslationalIdler"),
        TRANSLATIONAL.replace("TranslationalIdler", "Other"),
        TRANSLATIONAL.replace(r#""Type": "Idler""#, r#""Type": "Wheel""#),
        TRANSLATIONAL.replace(r#""Mass": 10.0"#, r#""Mass": 0"#),
        TRANSLATIONAL.replace(r#""Mass": 10.0"#, r#""Mass": -1"#),
        TRANSLATIONAL.replace(r#""Carrier": {"#, r#""Arm": {"#),
        TRANSLATIONAL.replace("Pitch Angle", "Pitch"),
        TRANSLATIONAL.replace("Free Length", "Length"),
        TRANSLATIONAL.replace(r#""Free Length": 0.75"#, r#""Free Length": -0.75"#),
        TRANSLATIONAL.replace(r#""Preload": 2e4"#, r#""Preload": "none""#),
        TRANSLATIONAL.replace(
            r#""Damping Coefficient": 1.4e4"#,
            r#""Damping Coefficient": null"#,
        ),
        TRANSLATIONAL.replace("1e6", "1e999"),
        DISTANCE.replace(r#""Extension time": 0.3"#, r#""Extension time": 0"#),
        DISTANCE.replace(
            r#""Extension distance": 0.35"#,
            r#""Extension distance": -1"#,
        ),
        DISTANCE.replace("Location Arm", "Arm Location"),
    ] {
        assert!(Idler::from_json(&bad).is_none(), "{bad}");
    }
}

#[test]
fn invalid_poses_are_rejected() {
    let t = Idler::from_json(TRANSLATIONAL).unwrap();
    let ok = |chassis: Frame, location: Vec3| t.carrier_pose(chassis, location).is_some();
    assert!(ok(Frame::IDENTITY, Vec3::ZERO));
    assert!(!ok(Frame::IDENTITY, Vec3::X * f64::INFINITY));
    assert!(!ok(Frame::IDENTITY, Vec3::Y * f64::NAN));
    assert!(!ok(
        Frame {
            position: Vec3::X * f64::NAN,
            ..Frame::IDENTITY
        },
        Vec3::ZERO
    ));
    assert!(!ok(
        Frame {
            rotation: Quat::new(2., 0., 0., 0.),
            ..Frame::IDENTITY
        },
        Vec3::ZERO
    ));
    assert!(!ok(
        Frame {
            rotation: Quat::new(0., 0., 0., 0.),
            ..Frame::IDENTITY
        },
        Vec3::ZERO
    ));
    let broken = Idler {
        carrier_mass: f64::NAN,
        ..t.clone()
    };
    assert!(broken.carrier_pose(Frame::IDENTITY, Vec3::ZERO).is_none());
    let pitched = Idler {
        pitch_angle: f64::INFINITY,
        ..t
    };
    assert!(pitched.carrier_pose(Frame::IDENTITY, Vec3::ZERO).is_none());
    let d = Idler::from_json(DISTANCE).unwrap();
    // The ramp ends at the final distance and ignores any time past the end.
    assert_eq!(d.actuator_distance(0.23, 100.), Some(0.35));
    assert_eq!(d.actuator_distance(0.23, 0.3), Some(0.35));
}
