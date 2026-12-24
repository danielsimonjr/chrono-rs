//! The reduced double wishbone classes of the HMMWV, mrole and Generic models against
//! their descriptions in [chrono_rs::vehicle_models], read by the existing
//! ReducedSpec reader. Generator: src/tests/rust/models-reduced.sh. Columns:
//! variant, kind (0 DoubleWishboneReduced), then 53 values (see the
//! generator): spindle, upright, arm, tierod and shock points, axle inertia,
//! alignment angles, and the free length, rate and damping of the shock.
//!
//! Tolerance, declared before the comparison: exact, except for the camber and
//! toe angles, which the descriptions hold in degrees, as the template reads
//! them: 1e-15 relative (all six classes have zero angles, which round trip
//! exactly).
use chrono_rs::{axle::ReducedSpec, math::Vec3, vehicle_models};

const COLUMNS: usize = 53;
/// Classes of the variants, in the order of the generator.
const CLASSES: [&str; 6] = [
    "HMMWV_DoubleWishboneReducedFront",
    "HMMWV_DoubleWishboneReducedRear",
    "mrole_DoubleWishboneReducedFront",
    "mrole_DoubleWishboneReducedRear",
    "Generic_DoubleWishboneReducedFront",
    "Generic_DoubleWishboneReducedRear",
];

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

fn values(s: &ReducedSpec) -> Vec<f64> {
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width, s.upright.mass]);
    xyz(&mut v, s.upright.com);
    xyz(&mut v, s.upright.inertia);
    v.push(s.upright.radius);
    for arm in [s.upper, s.lower] {
        for p in [arm.front, arm.back, arm.upright] {
            xyz(&mut v, p);
        }
    }
    for p in [s.tierod[0], s.tierod[1], s.shock.chassis, s.shock.upright] {
        xyz(&mut v, p);
    }
    v.extend([
        s.axle_inertia,
        s.camber,
        s.toe,
        s.shock.rest_length,
        s.shock.stiffness,
        s.shock.damping,
    ]);
    v
}

#[test]
fn model_reduced_wishbones_match_cpp() {
    let text = include_str!("models-reduced.csv");
    let mut count = 0;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 2 + COLUMNS, "row {n}");
        assert_eq!((row[0], row[1]), (n as f64, 0.));
        let class = CLASSES[n];
        let spec = ReducedSpec::from_json(&vehicle_models::json(class).unwrap()).unwrap();
        let actual = values(&spec);
        assert_eq!(actual.len(), COLUMNS);
        for (i, a) in actual.iter().enumerate() {
            let e = row[2 + i];
            // Columns 48 and 49 are the camber and toe angles.
            if i == 48 || i == 49 {
                assert!(
                    (a - e).abs() <= 1e-15 * e.abs(),
                    "{class} angle {i}: {a} against {e}"
                );
            } else {
                assert_eq!(*a, e, "{class} value {i}");
            }
            count += 1;
        }
    }
    assert_eq!(text.lines().count(), CLASSES.len());
    eprintln!("{count} values, all within the declared tolerance");
}

#[test]
fn reduced_descriptions_reject_other_shocks() {
    // The reader takes a linear spring and damper only: a preload or a damping
    // curve in the description is refused.
    let text = vehicle_models::json("mrole_DoubleWishboneReducedFront").unwrap();
    assert!(ReducedSpec::from_json(&text).is_some());
    let preload = text.replace("\"Free Length\"", "\"Preload\":1,\"Free Length\"");
    assert!(ReducedSpec::from_json(&preload).is_none());
    let curve = text.replace(
        "\"Damping Coefficient\"",
        "\"Damping Curve Data\":[[0,0]],\"x\"",
    );
    assert!(ReducedSpec::from_json(&curve).is_none());
    // The front and rear classes differ in their shock.
    let rear =
        ReducedSpec::from_json(&vehicle_models::json("mrole_DoubleWishboneReducedRear").unwrap())
            .unwrap();
    assert_ne!(ReducedSpec::from_json(&text).unwrap().shock, rear.shock);
}
