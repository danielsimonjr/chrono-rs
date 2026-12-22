//! The steering classes of the HMMWV, Sedan and CityBus models against their
//! descriptions in [chrono_rs::vehicle_models], read by the existing
//! PitmanSpec, RackSpec and RotarySpec readers. Generator:
//! src/tests/rust/models-steering.sh. Columns: variant, kind (0 PitmanArm,
//! 1 RackPinion, 2 RotaryArm, 3 PitmanArmShafts), then 60 values, zero padded
//! (see the generator).
//!
//! HMMWV_PitmanArmShafts has no JSON template: its arm is read from the
//! PitmanArm description, and its column (gear ratio, inertia and stiffness)
//! is checked against [chrono_rs::hmmwv::pitman_arm_shafts], the built-in
//! description of that class.
//!
//! Tolerance, declared before the comparison: exact, except for the maximum
//! angles. The descriptions hold them in degrees, as the templates read them,
//! and a round trip through degrees can change the last digit: 1e-15 relative
//! for those columns (the six classes round trip exactly).
use chrono_rs::{
    hmmwv,
    math::Vec3,
    steering::{PitmanSpec, RackSpec, RotarySpec},
    vehicle_models,
};

const CLASSES: [&str; 6] = [
    "HMMWV_PitmanArm",
    "HMMWV_RackPinion",
    "Sedan_RackPinion",
    "CityBus_RackPinion",
    "CityBus_RotaryArm",
    "HMMWV_PitmanArmShafts",
];
const KINDS: [usize; 6] = [0, 1, 1, 1, 2, 3];
const ANGLE_TOLERANCE: f64 = 1e-15;

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

/// Values in generator order and the index of the maximum angle.
fn pitman_values(s: &PitmanSpec) -> (Vec<f64>, usize) {
    let mut v = Vec::new();
    for part in [s.link, s.arm] {
        v.push(part.mass);
        xyz(&mut v, part.com);
        xyz(&mut v, part.inertia);
        // The reader rejects nonzero products of inertia.
        xyz(&mut v, Vec3::ZERO);
        v.push(part.radius);
    }
    v.push(s.max_angle);
    for p in [
        s.pivot,
        s.universal,
        s.idler_pivot,
        s.idler_link,
        s.tierods[0],
        s.tierods[1],
    ] {
        xyz(&mut v, p);
    }
    for a in [s.axis, s.arm_axis, s.link_axis, s.idler_axis] {
        xyz(&mut v, a);
    }
    (v, 22)
}

fn values(kind: usize, text: &str) -> (Vec<f64>, usize) {
    match kind {
        0 | 3 => pitman_values(&PitmanSpec::from_json(text).unwrap()),
        1 => {
            let s = RackSpec::from_json(text).unwrap();
            let mut v = vec![s.mass];
            xyz(&mut v, s.inertia);
            v.extend([s.com, s.radius, s.length, s.pinion_radius, s.max_angle]);
            (v, 8)
        }
        _ => {
            let s = RotarySpec::from_json(text).unwrap();
            let mut v = vec![s.mass];
            xyz(&mut v, s.inertia);
            xyz(&mut v, s.products);
            v.extend([s.radius, s.max_angle]);
            xyz(&mut v, s.pivot);
            xyz(&mut v, s.draglink);
            xyz(&mut v, s.axis);
            (v, 8)
        }
    }
}

#[test]
fn model_steering_matches_cpp() {
    let text = include_str!("models-steering.csv");
    let (mut count, mut worst) = (0, 0_f64);
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 62, "row {n}");
        let (variant, kind) = (row[0] as usize, row[1] as usize);
        assert_eq!(variant, n);
        assert_eq!(kind, KINDS[n]);
        let class = CLASSES[variant];
        let (mut actual, angle) = values(kind, &vehicle_models::json(class).unwrap());
        if kind == 3 {
            // The column of the built-in HMMWV_PitmanArmShafts description.
            // It takes the 30 degree limit of the data file, the class 780/26.
            let (arm, column) = hmmwv::pitman_arm_shafts(false).unwrap();
            let builtin = pitman_values(&arm).0;
            for (i, (b, a)) in builtin.iter().zip(&actual).enumerate() {
                if i == angle {
                    assert!(
                        (b - a).abs() < ANGLE_TOLERANCE * a,
                        "{class} angle: {b} against {a}"
                    );
                } else {
                    assert_eq!(b, a, "{class} value {i}");
                }
            }
            actual.extend([column.ratio, column.inertia, column.stiffness.unwrap()]);
            assert_eq!(hmmwv::pitman_arm_shafts(true).unwrap().1.stiffness, None);
        }
        assert!(row[2 + actual.len()..].iter().all(|&x| x == 0.), "{class}");
        for (i, a) in actual.iter().enumerate() {
            let e = row[2 + i];
            if i == angle {
                let err = (a - e).abs() / e.abs();
                worst = worst.max(err);
                assert!(err < ANGLE_TOLERANCE, "{class} angle: {a} against {e}");
            } else {
                assert_eq!(*a, e, "{class} value {i}");
            }
            count += 1;
        }
    }
    assert_eq!(text.lines().count(), CLASSES.len());
    eprintln!("{count} values, largest relative error {worst:e} (angles)");
}
