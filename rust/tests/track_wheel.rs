//! Placement and contact cylinders of the double and single track wheels, replayed
//! from ChTrackWheel::Initialize and the Construct methods of ChDoubleTrackWheel and
//! ChSingleTrackWheel on a real rigid body. Tolerance: a few rotations, so 1e-12
//! relative to max(1, |value|).
use chrono_rs::{
    driveline::track::TrackWheel,
    math::{Frame, Quat, Vec3},
    physics::Material,
};

const ROAD: &str =
    include_str!("../../data/vehicle/M113/road_wheel/M113_DoubleRoadWheel_Left.json");
const TOLERANCE: f64 = 1e-12;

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
    include_str!("track-wheel.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn near(actual: f64, expected: f64, context: &str, worst: &mut f64) {
    let error = (actual - expected).abs() / expected.abs().max(1.);
    *worst = worst.max(error);
    assert!(error < TOLERANCE, "{context}: {actual} vs {expected}");
}

fn wheel(double: bool, radius: f64, width: f64, gap: f64) -> TrackWheel {
    TrackWheel {
        double,
        radius,
        width,
        gap,
        mass: 10.,
        inertia: Vec3::new(1., 2., 1.),
        material: Material {
            friction: Some(0.4),
            restitution: Some(0.75),
            stiffness: Some(2e5),
            damping: Some(40.),
        },
    }
}

#[test]
fn placement_and_cylinders_match_chrono() {
    let rows = rows();
    let (mut worst, mut shapes) = (0_f64, 0);
    for (index, (n, r)) in rows
        .iter()
        .enumerate()
        .filter(|(_, r)| r[0] == 0.)
        .enumerate()
    {
        let w = wheel(r[1] == 1., r[2], r[3], r[4]);
        let pose = w
            .pose(frame(&r[5..12]), Vec3::new(r[12], r[13], r[14]))
            .unwrap();
        let context = format!("wheel {index}");
        for (a, b) in flat(pose.wheel).iter().zip(&r[15..22]) {
            near(*a, *b, &format!("{context} pose"), &mut worst);
        }
        let q = pose.joint.rotation;
        for (a, b) in [q.w, q.x, q.y, q.z].iter().zip(&r[22..26]) {
            near(*a, *b, &format!("{context} joint"), &mut worst);
        }
        assert_eq!(pose.joint.position, pose.wheel.position);
        let local = w.local_cylinders().unwrap();
        let count = r[26] as usize;
        assert_eq!((local.len(), pose.cylinders.len()), (count, count));
        for (i, s) in rows[n + 1..n + 1 + count].iter().enumerate() {
            assert_eq!((s[0], s[1], s[2], s[3]), (1., r[1], index as f64, i as f64));
            for (a, b) in flat(local[i].frame).iter().zip(&s[4..11]) {
                near(*a, *b, &format!("{context} shape {i} local"), &mut worst);
            }
            for (a, b) in flat(pose.cylinders[i].frame).iter().zip(&s[11..18]) {
                near(*a, *b, &format!("{context} shape {i} world"), &mut worst);
            }
            near(local[i].radius, s[18], &context, &mut worst);
            near(local[i].height, s[19], &context, &mut worst);
            assert_eq!(
                (pose.cylinders[i].radius, pose.cylinders[i].height),
                (local[i].radius, local[i].height)
            );
            shapes += 1;
        }
    }
    let wheels = rows.iter().filter(|r| r[0] == 0.).count();
    println!(
        "track wheels: {wheels} wheels, {shapes} cylinders, largest relative error {worst:.3e}"
    );
    assert_eq!((wheels, shapes), (72, 120));
}

#[test]
fn reads_the_wheel_descriptions_and_rejects_bad_ones() {
    let road = TrackWheel::from_json(ROAD).unwrap();
    assert!(road.double);
    assert_eq!(
        (road.radius, road.width, road.gap, road.mass),
        (0.305, 0.181, 0.051, 35.56)
    );
    assert_eq!(road.inertia, Vec3::new(1.14, 2.16, 1.14));
    assert_eq!(
        (road.material.friction, road.material.restitution),
        (Some(0.4), Some(0.75))
    );
    for text in [
        include_str!("../../data/vehicle/M113/road_wheel/M113_DoubleRoadWheel_Right.json"),
        include_str!("../../data/vehicle/M113/idler_wheel/M113_DoubleIdlerWheel_Left.json"),
        include_str!("../../data/vehicle/M113_RS/idler_wheel/M113_DoubleIdlerWheel_Left.json"),
    ] {
        assert!(TrackWheel::from_json(text).is_some());
    }
    // A single wheel has no gap, and one cylinder of the full width.
    let single = ROAD
        .replace("DoubleTrackWheel", "SingleTrackWheel")
        .replace("\"Gap\"", "\"Spare\"");
    let s = TrackWheel::from_json(&single).unwrap();
    assert!(!s.double && s.gap == 0.);
    let cylinders = s.local_cylinders().unwrap();
    assert_eq!((cylinders.len(), cylinders[0].height), (1, 0.181));
    let two = road.local_cylinders().unwrap();
    assert_eq!(two.len(), 2);
    assert!(
        (two[0].height - 0.065).abs() < 1e-15 && (two[0].frame.position.y - 0.058).abs() < 1e-15
    );
    assert_eq!(two[1].frame.position.y, -two[0].frame.position.y);
    // A single wheel file with a Gap entry still reads, and ignores the entry.
    assert_eq!(
        TrackWheel::from_json(&ROAD.replace("DoubleTrackWheel", "SingleTrackWheel"))
            .unwrap()
            .gap,
        0.
    );
    for bad in [
        ROAD.replace("DoubleTrackWheel", "Other"),
        swap(ROAD, "Type", r#""Wheel""#),
        swap(ROAD, "Radius", "0"),
        swap(ROAD, "Radius", "-0.3"),
        swap(ROAD, "Width", "0"),
        swap(ROAD, "Gap", "-0.01"),
        swap(ROAD, "Gap", "0.181"),
        swap(ROAD, "Gap", "0.2"),
        ROAD.replace("\"Gap\"", "\"Spare\""),
        swap(ROAD, "Mass", "0"),
        ROAD.replace("[1.14, 2.16, 1.14]", "[1.14, 0, 1.14]"),
        ROAD.replace("[1.14, 2.16, 1.14]", "[1.14, 2.16]"),
        ROAD.replace("Contact Material", "Material"),
        ROAD.replace("Coefficient of Friction", "Friction"),
        ROAD.replace(r#""Wheel":"#, r#""Rim":"#),
        ROAD.replace("0.305", "1e999"),
    ] {
        assert!(TrackWheel::from_json(&bad).is_none(), "{bad}");
    }
}

#[test]
fn invalid_wheels_and_poses_are_rejected() {
    let w = wheel(true, 0.3, 0.18, 0.05);
    let ok = |chassis: Frame, location: Vec3| w.pose(chassis, location).is_some();
    assert!(ok(Frame::IDENTITY, Vec3::ZERO));
    assert!(!ok(Frame::IDENTITY, Vec3::X * f64::INFINITY));
    assert!(!ok(
        Frame {
            position: Vec3::Y * f64::NAN,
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
    for bad in [
        wheel(true, 0.3, 0.18, 0.18),
        wheel(true, 0.3, 0.18, -0.01),
        wheel(false, 0.3, 0.18, 0.05),
        wheel(true, f64::NAN, 0.18, 0.05),
        wheel(true, 0.3, f64::INFINITY, 0.05),
        TrackWheel {
            mass: 0.,
            ..w.clone()
        },
        TrackWheel {
            inertia: Vec3::new(1., f64::NAN, 1.),
            ..w.clone()
        },
        TrackWheel {
            material: Material {
                friction: Some(-1.),
                ..w.material
            },
            ..w.clone()
        },
    ] {
        assert!(bad.local_cylinders().is_none() && bad.pose(Frame::IDENTITY, Vec3::ZERO).is_none());
    }
}

/// Replace the value of a top-level `"key":` entry of a Chrono description.
fn swap(text: &str, key: &str, value: &str) -> String {
    let at = text.find(&format!("\"{key}\":")).unwrap() + key.len() + 3;
    let rest = &text[at..];
    let start = at + rest.len() - rest.trim_start().len();
    let end = start + text[start..].find([',', '\n']).unwrap();
    format!("{}{value}{}", &text[..start], &text[end..])
}
