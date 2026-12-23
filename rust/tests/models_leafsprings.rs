//! CityBus_LeafspringAxle, and the block of UAZBUS_LeafspringAxle,
//! CityBus_ToeBarLeafspringAxle and UAZBUS_ToeBarLeafspringAxle, against their
//! descriptions in [chrono_rs::vehicle_models], read by the existing LeafSpec
//! reader. Generator: src/tests/rust/models-leafsprings.sh.
//! models-leafsprings.csv: variant, then 33 values (see the generator).
//! models-leafsprings-toebar.csv: variant, then the 33 values of the knuckle,
//! tierod and draglink of a toe-bar class. models-leafsprings-forces.csv:
//! variant, element (0 spring, 1 shock), length, velocity, force of the class
//! functor and force of the functor that the C++ JSON template builds from
//! the description.
//!
//! The port force law must give the class force at every sample. The stop
//! curve of CityBus_SpringForceRear (and of its copies in the other three
//! classes), which ends at 12500 N for 0.05 m, is in
//! the port keys "Bump Stop Curve Data" and "Rebound Stop Curve Data" of
//! [chrono_rs::tsda]; the C++ JSON template ignores them and applies its
//! default curve, which rises to 125000 N at 0.06 m. The template force,
//! column 6, is reported where it differs; it is not compared.
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces 1e-12 relative to max(1, |force|).
use chrono_rs::{axle::LeafSpec, math::Vec3, vehicle_models};

const TOLERANCE: f64 = 1e-12;
/// Classes of the variants, in the order of the generator.
const CLASSES: [&str; 4] = [
    "CityBus_LeafspringAxle",
    "UAZBUS_LeafspringAxle",
    "CityBus_ToeBarLeafspringAxle",
    "UAZBUS_ToeBarLeafspringAxle",
];

fn spec(variant: usize) -> LeafSpec {
    LeafSpec::from_json(&vehicle_models::json(CLASSES[variant]).unwrap()).unwrap()
}

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

fn values(s: &LeafSpec) -> Vec<f64> {
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width, s.tube.mass]);
    xyz(&mut v, s.tube.com);
    xyz(&mut v, s.tube.inertia);
    v.push(s.tube.radius);
    for p in [
        s.spring.chassis,
        s.spring.axle,
        s.shock.chassis,
        s.shock.axle,
    ] {
        xyz(&mut v, p);
    }
    v.extend([s.axle_inertia, s.camber, s.toe, s.spring.law.rest_length]);
    v
}

fn toebar_values(s: &LeafSpec) -> Vec<f64> {
    let t = s.steering.unwrap();
    let mut v = vec![t.knuckle.mass];
    xyz(&mut v, t.knuckle.com);
    xyz(&mut v, t.knuckle.inertia);
    v.push(t.knuckle.radius);
    for p in [
        t.lower,
        t.upper,
        t.drag_knuckle,
        t.drag_chassis,
        t.tierod_knuckle,
    ] {
        xyz(&mut v, p);
    }
    for part in [t.tierod, t.draglink] {
        v.extend([part.mass, part.radius]);
        xyz(&mut v, part.inertia);
    }
    v
}

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

#[test]
fn model_leafspring_matches_cpp() {
    let rows = rows(include_str!("models-leafsprings.csv"));
    assert_eq!(rows.len(), CLASSES.len());
    for (n, row) in rows.iter().enumerate() {
        assert_eq!(row.len(), 34);
        assert_eq!(row[0], n as f64);
        let s = spec(n);
        // Variants 2 and 3 are the toe-bar classes.
        assert_eq!(s.steering.is_some(), n >= 2, "{}", CLASSES[n]);
        let actual = values(&s);
        assert_eq!(actual.len(), 33);
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[1 + i], "{} value {i}", CLASSES[n]);
        }
    }
}

#[test]
fn model_toebar_parts_match_cpp() {
    let rows = rows(include_str!("models-leafsprings-toebar.csv"));
    assert_eq!(rows.len(), 2);
    for row in &rows {
        assert_eq!(row.len(), 34);
        let n = row[0] as usize;
        let actual = toebar_values(&spec(n));
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[1 + i], "{} value {i}", CLASSES[n]);
        }
    }
}

#[test]
fn model_leafspring_forces_match_cpp() {
    let specs: Vec<LeafSpec> = (0..CLASSES.len()).map(spec).collect();
    let text = include_str!("models-leafsprings-forces.csv");
    let (mut worst, mut gaps) = (0_f64, 0);
    for line in text.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 6);
        let [length, velocity, class, template] = [row[2], row[3], row[4], row[5]];
        let s = &specs[row[0] as usize];
        let law = if row[1] == 0. {
            &s.spring.law
        } else {
            &s.shock.law
        };
        let force = law.force(length, velocity);
        let err = (force - class).abs() / class.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < TOLERANCE,
            "element {} at {length} m, {velocity} m/s: {force} against {class}",
            row[1]
        );
        gaps += usize::from((class - template).abs() > TOLERANCE * class.abs().max(1.));
    }
    assert_eq!(text.lines().count(), 4 * 65);
    eprintln!(
        "{} forces, largest relative error {worst:e}; the C++ template differs at {gaps} samples",
        text.lines().count()
    );
}
