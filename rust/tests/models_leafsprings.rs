//! CityBus_LeafspringAxle against its description in
//! [chrono_rs::vehicle_models], read by the existing LeafSpec reader.
//! Generator: src/tests/rust/models-leafsprings.sh. models-leafsprings.csv:
//! variant, then 33 values (see the generator). models-leafsprings-forces.csv:
//! variant, element (0 spring, 1 shock), length, velocity, force of the class
//! functor and force of the functor that the C++ JSON template builds from
//! the description.
//!
//! The port force law must give the template force at every sample. The class
//! differs from the template only where its stop curve has ended: more than
//! 0.05 m past a stop length, where CityBus_SpringForceRear holds 12500 N and
//! the default curve of the template rises to 125000 N at 0.06 m.
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces 1e-12 relative to max(1, |force|).
use chrono_rs::{axle::LeafSpec, math::Vec3, vehicle_models};

const TOLERANCE: f64 = 1e-12;

fn spec() -> LeafSpec {
    LeafSpec::from_json(&vehicle_models::json("CityBus_LeafspringAxle").unwrap()).unwrap()
}

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

fn values(s: &LeafSpec) -> Vec<f64> {
    assert!(s.steering.is_none());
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

#[test]
fn model_leafspring_matches_cpp() {
    let text = include_str!("models-leafsprings.csv");
    assert_eq!(text.lines().count(), 1);
    let row: Vec<f64> = text.trim().split(',').map(|v| v.parse().unwrap()).collect();
    assert_eq!(row.len(), 34);
    assert_eq!(row[0], 0.);
    let actual = values(&spec());
    assert_eq!(actual.len(), 33);
    for (i, a) in actual.iter().enumerate() {
        assert_eq!(*a, row[1 + i], "value {i}");
    }
}

#[test]
fn model_leafspring_forces_match_the_template() {
    let s = spec();
    let [min, max] = s.spring.law.stops.unwrap();
    let text = include_str!("models-leafsprings-forces.csv");
    let (mut worst, mut gaps) = (0_f64, 0);
    for line in text.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 6);
        let [length, velocity, class, template] = [row[2], row[3], row[4], row[5]];
        let law = if row[1] == 0. {
            &s.spring.law
        } else {
            &s.shock.law
        };
        let force = law.force(length, velocity);
        let err = (force - template).abs() / template.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < TOLERANCE,
            "element {} at {length} m, {velocity} m/s: {force} against {template}",
            row[1]
        );
        let past_curve = row[1] == 0. && (min - length > 0.05 + 1e-9 || length - max > 0.05 + 1e-9);
        let gap = (class - template).abs() > TOLERANCE * class.abs().max(1.);
        assert_eq!(gap, past_curve, "at {length} m, {velocity} m/s");
        gaps += usize::from(gap);
    }
    assert_eq!(gaps, 10);
    eprintln!(
        "{} forces, largest relative error {worst:e}; {gaps} past the class stop curve",
        text.lines().count()
    );
}
