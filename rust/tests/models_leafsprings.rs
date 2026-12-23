//! CityBus_LeafspringAxle, and the block of UAZBUS_LeafspringAxle,
//! CityBus_ToeBarLeafspringAxle, UAZBUS_ToeBarLeafspringAxle and
//! UAZBUS_SAELeafspringAxle, against their descriptions in
//! [chrono_rs::vehicle_models], read by the existing LeafSpec and SaeSpec
//! readers. Generator: src/tests/rust/models-leafsprings.sh.
//! models-leafsprings.csv: variant, then 33 values (see the generator).
//! models-leafsprings-toebar.csv: variant, then the 33 values of the knuckle,
//! tierod and draglink of a toe-bar class. models-leafsprings-forces.csv:
//! variant, element (0 spring, 1 shock), length, velocity, force of the class
//! functor and force of the functor that the C++ JSON template builds from
//! the description. models-leafsprings-sae.csv: variant, then the five leaf
//! points, and the mass and inertia of the front and rear leaves, the half
//! clamp and the shackle of an SAE class. models-leafsprings-sae-torques.csv:
//! variant, spring (0 lateral A, 1 lateral B, 2 vertical A, 3 vertical B),
//! angle [rad], rate [rad/s], torque of the class functor and of the functor
//! that the C++ template builds [N.m]; the port torque is read from the
//! rotational spring that SaeSpec installs on the left side.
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
//! copied); forces and torques 1e-12 relative to max(1, |value|).
use chrono_rs::{
    axle::{LeafSpec, SaeSpec},
    coupled::Couplings,
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    vehicle_models,
};

const TOLERANCE: f64 = 1e-12;
/// Classes of the variants, in the order of the generator.
const CLASSES: [&str; 5] = [
    "CityBus_LeafspringAxle",
    "UAZBUS_LeafspringAxle",
    "CityBus_ToeBarLeafspringAxle",
    "UAZBUS_ToeBarLeafspringAxle",
    "UAZBUS_SAELeafspringAxle",
];
/// The SAE variant, read by SaeSpec, whose base is a LeafSpec.
const SAE: usize = 4;

fn sae() -> SaeSpec {
    SaeSpec::from_json(&vehicle_models::json(CLASSES[SAE]).unwrap()).unwrap()
}

fn spec(variant: usize) -> LeafSpec {
    if variant == SAE {
        return sae().base;
    }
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
        assert_eq!(s.steering.is_some(), n == 2 || n == 3, "{}", CLASSES[n]);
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
    assert_eq!(text.lines().count(), CLASSES.len() * 65);
    eprintln!(
        "{} forces, largest relative error {worst:e}; the C++ template differs at {gaps} samples",
        text.lines().count()
    );
}

#[test]
fn model_sae_parts_and_torques_match_cpp() {
    let s = sae();
    let rows = rows(include_str!("models-leafsprings-sae.csv"));
    assert_eq!(rows.len(), 1);
    assert_eq!((rows[0].len(), rows[0][0]), (32, SAE as f64));
    let mut v = Vec::new();
    for p in [
        s.front_hanger,
        s.rear_hanger,
        s.clamps[0],
        s.clamps[1],
        s.shackle,
    ] {
        xyz(&mut v, p);
    }
    for part in [s.leaves[0], s.leaves[1], s.half_clamp, s.shackle_body] {
        v.push(part.mass);
        xyz(&mut v, part.inertia);
    }
    assert_eq!(v, rows[0][1..]);
    // The SAE reader rejects a description without its leaf.
    let text = vehicle_models::json(CLASSES[SAE]).unwrap();
    assert!(SaeSpec::from_json(&text.replace("\"Leafspring\"", "\"Leaf\"")).is_none());

    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1500., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let axle = s
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None,
        )
        .unwrap();
    let side = axle.sides[0];
    let springs = [
        (side.lateral[0], axle.base.tube, Vec3::Z),
        (side.lateral[1], axle.base.tube, Vec3::Z),
        (side.vertical[0], side.leaves[0], -Vec3::Y),
        (side.vertical[1], side.leaves[1], -Vec3::Y),
    ];
    let text = include_str!("models-leafsprings-sae-torques.csv");
    let mut worst = 0_f64;
    for row in self::rows(text) {
        assert_eq!((row.len(), row[0]), (6, SAE as f64));
        let [angle, rate, class] = [row[2], row[3], row[4]];
        assert_eq!(class, row[5], "the C++ template gives the class torque");
        let (id, other, axis) = springs[row[1] as usize];
        let body = world.body_mut(other).unwrap();
        body.orientation = Quat::from_axis_angle(axis, angle);
        body.angular_velocity = rate * axis;
        let spring = *world.torsion(id).unwrap();
        let torque = spring.loads(world.bodies()).unwrap()[1].2.dot(axis);
        let err = (torque - class).abs() / class.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < TOLERANCE,
            "spring {} at {angle} rad, {rate} rad/s: {torque} against {class}",
            row[1]
        );
        let body = world.body_mut(other).unwrap();
        body.orientation = Quat::IDENTITY;
        body.angular_velocity = Vec3::ZERO;
    }
    assert_eq!(text.lines().count(), 48);
    eprintln!("48 SAE torques, largest relative error {worst:e}");
}
