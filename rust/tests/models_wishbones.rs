//! The double wishbone classes of the Sedan and HMMWV models against their
//! descriptions in [chrono_rs::vehicle_models], read by the existing
//! DoubleSpec reader. Generator: src/tests/rust/models-wishbones.sh.
//! models-wishbones.csv: variant, then 88 geometry and inertia values (see the
//! generator). models-wishbones-forces.csv: variant, element (0 spring, 1
//! shock), length, velocity, force of the class functor and force of the
//! functor that the C++ JSON template builds from the description.
//!
//! The port force law must give the template force at every sample. Where the
//! class and the template differ, the difference is a gap of the template, not
//! of the port, and the test checks that it occurs only where the generator
//! says it does: beyond the stops of Sedan_DoubleWishbone (linear stops of
//! twice the spring rate, against the default stop curve of the template) and
//! for the HMMWV shocks outside the bump window of HMMWV_ShockForce at nonzero
//! speed.
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces 1e-12 relative to max(1, |force|), for the interpolation
//! of the spring and stop curves.
use chrono_rs::{axle::DoubleSpec, math::Vec3, vehicle_models};

const CLASSES: [&str; 3] = [
    "Sedan_DoubleWishbone",
    "HMMWV_DoubleWishboneFront",
    "HMMWV_DoubleWishboneRear",
];
const TOLERANCE: f64 = 1e-12;
// The bump window of HMMWV_ShockForce, 12.76 to 16.48 in.
const WINDOW: [f64; 2] = [12.76 * 0.0254, 16.48 * 0.0254];

fn spec(variant: usize) -> DoubleSpec {
    DoubleSpec::from_json(&vehicle_models::json(CLASSES[variant]).unwrap()).unwrap()
}

fn xyz(v: &mut Vec<f64>, x: Vec3) {
    v.extend([x.x, x.y, x.z]);
}

fn values(s: &DoubleSpec) -> Vec<f64> {
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width, s.upright.mass]);
    xyz(&mut v, s.upright.com);
    xyz(&mut v, s.upright.inertia);
    // The reader rejects nonzero products of inertia.
    xyz(&mut v, Vec3::ZERO);
    v.push(s.upright.radius);
    for arm in [&s.upper, &s.lower] {
        assert_eq!(arm.bushing, None);
        v.push(arm.mass);
        xyz(&mut v, arm.com);
        xyz(&mut v, arm.inertia);
        xyz(&mut v, Vec3::ZERO);
        v.push(arm.radius);
        for p in [arm.points.front, arm.points.back, arm.points.upright] {
            xyz(&mut v, p);
        }
    }
    match s.tierod_body {
        Some(t) => {
            v.extend([1., t.mass, t.radius]);
            xyz(&mut v, t.inertia);
        }
        None => v.extend([0.; 6]),
    }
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
fn model_wishbones_match_cpp() {
    let text = include_str!("models-wishbones.csv");
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 89, "row {n}");
        assert_eq!(row[0] as usize, n);
        let actual = values(&spec(n));
        assert_eq!(actual.len(), 88);
        for (i, a) in actual.iter().enumerate() {
            assert_eq!(*a, row[1 + i], "{} value {i}", CLASSES[n]);
        }
    }
    assert_eq!(text.lines().count(), CLASSES.len());
}

#[test]
fn model_wishbone_forces_match_the_template() {
    let text = include_str!("models-wishbones-forces.csv");
    let specs: Vec<DoubleSpec> = (0..CLASSES.len()).map(spec).collect();
    let (mut worst, mut gaps, mut count) = (0_f64, 0, 0);
    for line in text.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 6);
        let (variant, element) = (row[0] as usize, row[1] as usize);
        let [length, velocity, class, template] = [row[2], row[3], row[4], row[5]];
        let s = &specs[variant];
        let law = if element == 0 {
            &s.spring.law
        } else {
            &s.shock.law
        };
        let force = law.force(length, velocity);
        let err = (force - template).abs() / template.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < TOLERANCE,
            "{} element {element} at {length} m, {velocity} m/s: {force} against {template}",
            CLASSES[variant]
        );
        count += 1;
        // Where the template cannot express the class.
        let expected_gap = match (variant, element) {
            (0, 0) => law
                .stops
                .is_some_and(|[min, max]| length < min || length > max),
            (1 | 2, 1) => velocity != 0. && !(WINDOW[0]..=WINDOW[1]).contains(&length),
            _ => false,
        };
        let gap = (class - template).abs() > TOLERANCE * class.abs().max(1.);
        assert_eq!(
            gap, expected_gap,
            "{} element {element} at {length} m, {velocity} m/s",
            CLASSES[variant]
        );
        gaps += usize::from(gap);
    }
    assert!(gaps > 0);
    eprintln!("{count} forces, largest relative error {worst:e}; {gaps} samples where the template differs from the class");
}
