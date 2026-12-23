//! Generic_MultiLink and Sedan_MultiLink against their descriptions in
//! [chrono_rs::vehicle_models],
//! read by the existing MultiLinkSpec reader. Generator:
//! src/tests/rust/models-multilink.sh. models-multilink.csv: variant, then 96
//! values (see the generator). models-multilink-forces.csv: variant, element
//! (0 spring, 1 shock), length, velocity, force of the class functor and force
//! of the functor that the C++ JSON template builds from the description; the
//! two agree at every sample, so the port must give both.
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces 1e-12 relative to max(1, |force|).
use chrono_rs::{
    axle::{MultiLinkRod, MultiLinkSpec},
    math::Vec3,
    vehicle_models,
};

const TOLERANCE: f64 = 1e-12;
const CLASSES: [&str; 2] = ["Generic_MultiLink", "Sedan_MultiLink"];

fn spec(variant: usize) -> MultiLinkSpec {
    MultiLinkSpec::from_json(&vehicle_models::json(CLASSES[variant]).unwrap()).unwrap()
}

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

fn body(v: &mut Vec<f64>, mass: f64, com: Vec3, inertia: Vec3, radius: f64) {
    v.push(mass);
    xyz(v, com);
    xyz(v, inertia);
    v.push(radius);
}

fn rod(v: &mut Vec<f64>, r: &MultiLinkRod) {
    body(v, r.mass, r.com, r.inertia, r.radius);
    for p in [r.chassis, r.upright, r.axis_chassis, r.axis_link] {
        xyz(v, p);
    }
}

fn values(s: &MultiLinkSpec) -> Vec<f64> {
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width]);
    body(
        &mut v,
        s.upright.mass,
        s.upright.com,
        s.upright.inertia,
        s.upright.radius,
    );
    let a = &s.upper;
    assert_eq!(a.bushing, None);
    body(&mut v, a.mass, a.com, a.inertia, a.radius);
    for p in [a.points.front, a.points.back, a.points.upright] {
        xyz(&mut v, p);
    }
    rod(&mut v, &s.lateral);
    rod(&mut v, &s.trailing);
    for p in [
        s.tierod[0],
        s.tierod[1],
        s.spring.chassis,
        s.spring.arm,
        s.shock.chassis,
        s.shock.arm,
    ] {
        xyz(&mut v, p);
    }
    v.extend([s.axle_inertia, s.camber, s.toe, s.spring.law.rest_length]);
    v
}

#[test]
fn model_multilink_matches_cpp() {
    let text = include_str!("models-multilink.csv");
    assert_eq!(text.lines().count(), CLASSES.len());
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 97);
        assert_eq!(row[0] as usize, n);
        let actual = values(&spec(n));
        assert_eq!(actual.len(), 96);
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[1 + i], "{} value {i}", CLASSES[n]);
        }
    }
}

#[test]
fn model_multilink_forces_match_cpp() {
    let specs: Vec<MultiLinkSpec> = (0..CLASSES.len()).map(spec).collect();
    let mut worst = 0_f64;
    let text = include_str!("models-multilink-forces.csv");
    for line in text.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 6);
        let [length, velocity, class, template] = [row[2], row[3], row[4], row[5]];
        assert_eq!(class, template, "the template expresses the class");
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
    }
    eprintln!(
        "{} forces, largest relative error {worst:e}",
        text.lines().count()
    );
}
