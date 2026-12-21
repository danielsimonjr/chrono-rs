//! Standalone by-value streams emitted and read back by ChArchiveJSON.
use chrono_rs::{
    chrono_archive::{MathArchive, MathValue},
    math::{Frame, Quat, Vec2, Vec3},
};

const EXAMPLES: [(&str, &str); 12] = [
    ("m_vect", include_str!("archive-math-0.json")),
    ("m_quat", include_str!("archive-math-1.json")),
    ("derivative", include_str!("archive-math-2.json")),
    ("tool frame", include_str!("archive-math-3.json")),
    ("motion", include_str!("archive-math-4.json")),
    ("motion", include_str!("archive-math-5.json")),
    ("motion", include_str!("archive-math-6.json")),
    ("motion", include_str!("archive-math-7.json")),
    ("motion", include_str!("archive-math-8.json")),
    ("planar", include_str!("archive-math-9.json")),
    ("coords", include_str!("archive-math-10.json")),
    ("coords", include_str!("archive-math-11.json")),
];

#[test]
fn by_value_roundtrip_preserves_pose_and_derivative_components() {
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    let wxyz = |q: Quat| [q.w, q.x, q.y, q.z];
    let mut rows = include_str!("archive-math.csv").lines();
    for (index, (name, document)) in EXAMPLES.iter().enumerate() {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 35);
        assert_eq!(row[0], index as f64);
        let archive = MathArchive::parse(document).unwrap();
        assert_eq!(archive.name(), *name);
        let text = archive.to_json().unwrap();
        let copy = MathArchive::parse(&text).unwrap();
        assert_eq!(copy, archive);
        assert_eq!(copy.to_json().unwrap(), text);
        assert_eq!(copy, MathArchive::new(name, archive.value()).unwrap());

        match copy.value() {
            MathValue::Vector2(v) => {
                assert_eq!(row[1], 4.);
                assert_eq!([v.x, v.y], row[2..4]);
            }
            MathValue::Vector(v) => {
                assert_eq!(row[1], 0.);
                assert_eq!(xyz(v), row[2..5]);
            }
            MathValue::Quaternion(q) => {
                assert_eq!(row[1], 1.);
                assert_eq!(wxyz(q), row[5..9]);
            }
            MathValue::Coordsys(c) => {
                assert_eq!(row[1], 5.);
                assert_eq!(xyz(c.position), row[2..5]);
                assert_eq!(wxyz(c.rotation), row[5..9]);
                let frame = Frame {
                    position: c.position,
                    rotation: c.rotation,
                };
                assert!(MathArchive::new(name, MathValue::Frame(frame)).is_none());
                let bad = document.replace("ChCoordsysIdEE", "ChCoordsysIfEE");
                assert!(MathArchive::parse(&bad).is_none());
            }
            MathValue::Frame(f) => {
                assert_eq!(row[1], 2.);
                assert_eq!(xyz(f.position), row[2..5]);
                assert_eq!(wxyz(f.rotation), row[5..9]);
            }
            MathValue::MovingFrame {
                position,
                velocity,
                acceleration,
                rotation,
            } => {
                assert_eq!(row[1], 3.);
                assert_eq!(xyz(position), row[2..5]);
                assert_eq!(wxyz(rotation.rotation()), row[5..9]);
                assert_eq!(xyz(velocity), row[9..12]);
                assert_eq!(wxyz(rotation.dt()), row[12..16]);
                assert_eq!(xyz(acceleration), row[16..19]);
                assert_eq!(wxyz(rotation.dt2()), row[19..23]);
                let m = copy.value().motion().unwrap();
                let (local_v, local_a) = rotation.local();
                for (k, v) in [m.angular_velocity, m.angular_acceleration, local_v, local_a]
                    .into_iter()
                    .enumerate()
                {
                    for (x, y) in xyz(v).iter().zip(&row[23 + 3 * k..]) {
                        assert!((x - y).abs() < 1e-13);
                    }
                }
                let rebuilt = MathValue::from_motion(m).unwrap().motion().unwrap();
                assert_eq!(rebuilt.frame, m.frame);
                assert!((rebuilt.angular_velocity - m.angular_velocity).norm() < 1e-13);
                assert!((rebuilt.angular_acceleration - m.angular_acceleration).norm() < 1e-13);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn versions_and_derivative_constraints_are_enforced() {
    let text = MathArchive::parse(EXAMPLES[7].1)
        .unwrap()
        .to_json()
        .unwrap();
    for tag in [
        "13ChFrameMoving",
        "7ChFrame",
        "10ChCoordsys",
        "9ChVector3",
        "12ChQuaternion",
    ] {
        let key = format!(r#""_version_N6chrono{tag}IdEE":0"#);
        assert_eq!(text.matches(&key).count(), 1);
        for suffix in ["1", "0.0"] {
            assert!(MathArchive::parse(
                &text.replace(&key, &format!("{}{suffix}", key.trim_end_matches('0')))
            )
            .is_none());
        }
        assert!(MathArchive::parse(&text.replace(&key, r#""_version_unknown":0"#)).is_none());
    }
    for bad in [
        text.replace(
            r#""m_csys_dt":{"#,
            r#""m_csys_dt":{"_version_N6chrono10ChCoordsysIdEE":0,"#,
        ),
        text.replace(r#""e2":-1.0"#, r#""e2":-2.0"#),
        text.replace(r#""e1":-6.0"#, r#""e1":-5.0"#),
        text.replace(r#""e2":36.0"#, r#""e2":0.0"#),
        text.replace(r#""motion":"#, r#""other":{},"motion":"#),
        text.replace(r#""motion":"#, r#""motion":{},"motion":"#),
    ] {
        assert_ne!(bad, text);
        assert!(MathArchive::parse(&bad).is_none());
    }
}

#[test]
fn constructing_named_values_checks_units_and_keeps_numeric_precision() {
    let name = "q \"測定\" \\ Δ";
    let zero = Quat::new(0., 0., 0., 0.);
    let raw = MathValue::Quaternion(Quat::new(-0., 1e-250, -1e250, 3.5));
    let doc = MathArchive::new(name, raw).unwrap();
    assert_eq!(MathArchive::parse(&doc.to_json().unwrap()).unwrap(), doc);
    for invalid in ["", "q\0dt", &"λ".repeat(513)] {
        assert!(MathArchive::new(invalid, raw).is_none());
    }
    for invalid in [
        MathValue::Vector2(Vec2::new(f64::NAN, 1.)),
        MathValue::Vector(Vec3::new(0., 1., f64::INFINITY)),
        MathValue::Quaternion(Quat::new(f64::NAN, 1., 2., 3.)),
        MathValue::Frame(Frame {
            position: Vec3::ZERO,
            rotation: zero,
        }),
    ] {
        assert!(MathArchive::new(name, invalid).is_none());
    }
}
