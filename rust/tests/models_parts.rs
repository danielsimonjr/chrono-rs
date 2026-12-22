//! The chassis, wheel and simple brake classes of the HMMWV, Sedan and CityBus
//! models against their descriptions in [chrono_rs::vehicle_models], read by
//! the existing ChassisSpec, WheelSpec and SimpleBrakeSpec readers. Generator:
//! src/tests/rust/models-parts.sh. Columns: variant, kind (0 chassis, 1 wheel,
//! 2 brake), then 23 values, zero padded: chassis mass, COM, inertia about the
//! COM by rows, driver position and orientation wxyz, rear connector; wheel
//! mass, inertia, radius and width; brake maximum torque.
//!
//! Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
//! The chassis reader combines its components as CompositeInertia does, which
//! leaves rounding at the last digits of the inertia (3.6e-15 relative in the
//! C++ round trip of the generator).
use chrono_rs::{brake::SimpleBrakeSpec, chassis::ChassisSpec, vehicle_models, wheel::WheelSpec};

const TOLERANCE: f64 = 1e-12;
const CLASSES: [&str; 9] = [
    "HMMWV_Chassis",
    "Sedan_Chassis",
    "CityBus_Chassis",
    "HMMWV_Wheel",
    "Sedan_Wheel",
    "CityBus_Wheel",
    "HMMWV_BrakeSimple",
    "Sedan_BrakeSimple",
    "CityBus_BrakeSimple",
];

fn values(kind: usize, text: &str) -> Vec<f64> {
    match kind {
        0 => {
            let c = ChassisSpec::from_json(text).unwrap();
            let p = c.properties;
            let d = c.driver.unwrap();
            let mut v = vec![p.mass, p.com.x, p.com.y, p.com.z];
            v.extend(p.inertia.iter().flatten());
            let q = d.rotation;
            v.extend([d.position.x, d.position.y, d.position.z, q.w, q.x, q.y, q.z]);
            v.extend([c.rear.x, c.rear.y, c.rear.z]);
            v
        }
        1 => {
            let w = WheelSpec::from_json(text).unwrap();
            vec![
                w.mass,
                w.inertia.x,
                w.inertia.y,
                w.inertia.z,
                w.radius,
                w.width,
            ]
        }
        _ => vec![SimpleBrakeSpec::from_json(text).unwrap().max_torque],
    }
}

#[test]
fn model_parts_match_cpp() {
    let text = include_str!("models-parts.csv");
    let mut worst = 0_f64;
    let mut count = 0;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 25, "row {n}");
        let (variant, kind) = (row[0] as usize, row[1] as usize);
        assert_eq!(variant, n);
        assert_eq!(kind, n / 3);
        let class = CLASSES[variant];
        let actual = values(kind, &vehicle_models::json(class).unwrap());
        // The padding after the values of the kind is zero.
        assert!(row[2 + actual.len()..].iter().all(|&x| x == 0.), "{class}");
        for (i, a) in actual.iter().enumerate() {
            let e = row[2 + i];
            let err = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(err);
            assert!(err < TOLERANCE, "{class} value {i}: {a} against {e}");
            count += 1;
        }
    }
    assert_eq!(text.lines().count(), CLASSES.len());
    eprintln!("{count} values, largest relative error {worst:e}");
}
