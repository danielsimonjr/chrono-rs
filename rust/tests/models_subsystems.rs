//! FMTV_AntirollBarRSD, MTV_Balancer, Generic_AntirollBarRSD and
//! FEDA_AntirollBarRSD against their descriptions in
//! [chrono_rs::vehicle_models], read by the existing AntirollBarSpec and
//! BalancerSpec readers. Generator: src/tests/rust/models-subsystems.sh.
//! Columns: variant, kind (0 AntirollBarRSD, 1 Balancer), then 17 values, zero
//! padded: arm mass, inertia, length, width and radius, droplink height,
//! spring and damping coefficients; beam mass, COM, inertia, size, pin
//! location and direction, maximum pitch.
//!
//! Tolerance, declared before the comparison: exact, the readers copy the
//! numbers of the descriptions.
use chrono_rs::{antiroll::AntirollBarSpec, math::Vec3, vehicle_models, wheeled::BalancerSpec};

const CLASSES: [(&str, usize); 4] = [
    ("FMTV_AntirollBarRSD", 0),
    ("MTV_Balancer", 1),
    ("Generic_AntirollBarRSD", 0),
    ("FEDA_AntirollBarRSD", 0),
];

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

fn values(kind: usize, text: &str) -> Vec<f64> {
    let mut v = Vec::new();
    if kind == 0 {
        let a = AntirollBarSpec::from_json(text).unwrap();
        v.push(a.mass);
        xyz(&mut v, a.inertia);
        v.extend([
            a.length,
            a.width,
            a.radius,
            a.height,
            a.stiffness,
            a.damping,
        ]);
    } else {
        let b = BalancerSpec::from_json(text).unwrap();
        v.push(b.mass);
        for x in [b.com, b.inertia, b.size, b.pin, b.direction] {
            xyz(&mut v, x);
        }
        v.push(b.maximum_pitch);
    }
    v
}

#[test]
fn model_subsystems_match_cpp() {
    let text = include_str!("models-subsystems.csv");
    assert_eq!(text.lines().count(), CLASSES.len());
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 19, "row {n}");
        let (class, kind) = CLASSES[n];
        assert_eq!((row[0], row[1]), (n as f64, kind as f64), "{class}");
        let actual = values(kind, &vehicle_models::json(class).unwrap());
        assert!(row[2 + actual.len()..].iter().all(|&x| x == 0.), "{class}");
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[2 + i], "{class} value {i}");
        }
    }
}

#[test]
fn the_readers_refuse_the_other_template() {
    let bar = vehicle_models::json("FMTV_AntirollBarRSD").unwrap();
    let beam = vehicle_models::json("MTV_Balancer").unwrap();
    assert!(BalancerSpec::from_json(&bar).is_none());
    assert!(AntirollBarSpec::from_json(&beam).is_none());
}
