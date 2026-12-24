//! The double wishbone classes of the BMW E90, Generic, HMMWV, Sedan and ARTcar models against their
//! descriptions in [chrono_rs::vehicle_models], read by the existing
//! DoubleSpec reader. Generator: src/tests/rust/models-wishbones.sh.
//! models-wishbones.csv: variant, then 88 geometry and inertia values (see the
//! generator). models-wishbones-forces.csv: variant, element (0 spring, 1
//! shock), length, velocity, force of the class functor and force of the
//! functor that the C++ JSON template builds from the description.
//!
//! The port force law must give the class force at every sample. The table
//! holds the two class laws that the C++ JSON template cannot express in the
//! port keys of [chrono_rs::tsda]: the stop curves of Sedan_DoubleWishbone
//! and BMW_E90_DoubleWishbone (set_stops with twice the spring rate) and
//! HMMWV_ShockForce and Generic_ShockForce (other rates outside a length
//! window). The template force, column 6, is reported
//! where it differs from the class; it is not compared.
//!
//! models-wishbones-bodies.csv: each class initialized on a fixed chassis at
//! the world origin; per added body its mass, COM and inertia tensor in world
//! axes, which carries the products of inertia of the ARTcar arms and
//! uprights through the rotation of the body.
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces 1e-12 relative to max(1, |force|), for the interpolation
//! of the spring and stop curves; body masses and COM 1e-12 (relative to
//! max(1, |value|)), the inertia tensors 1e-12 relative to the largest
//! moment of the body, for the rotation of the arm frames and the principal
//! axes that the port body stores.
use chrono_rs::{
    axle::DoubleSpec,
    coupled::Couplings,
    math::Vec3,
    physics::{Body, System},
    shaft::checkpoint::Train,
    vehicle_models,
    wheeled::SuspensionSpec,
};

const CLASSES: [&str; 9] = [
    "BMW_E90_DoubleWishbone",
    "Generic_DoubleWishbone",
    "Generic_DoubleWishboneFront",
    "Generic_DoubleWishboneRear",
    "HMMWV_DoubleWishboneFront",
    "HMMWV_DoubleWishboneRear",
    "Sedan_DoubleWishbone",
    "ARTcar_DoubleWishboneFront",
    "ARTcar_DoubleWishboneRear",
];
const TOLERANCE: f64 = 1e-12;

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
    xyz(&mut v, s.upright_products);
    v.push(s.upright.radius);
    for arm in [&s.upper, &s.lower] {
        assert_eq!(arm.bushing, None);
        v.push(arm.mass);
        xyz(&mut v, arm.com);
        xyz(&mut v, arm.inertia);
        xyz(&mut v, arm.products);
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
fn model_wishbone_forces_match_cpp() {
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
        let err = (force - class).abs() / class.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < TOLERANCE,
            "{} element {element} at {length} m, {velocity} m/s: {force} against {class}",
            CLASSES[variant]
        );
        count += 1;
        gaps += usize::from((class - template).abs() > TOLERANCE * class.abs().max(1.));
    }
    assert_eq!(count, 698);
    eprintln!("{count} forces, largest relative error {worst:e}; the C++ template differs at {gaps} samples");
}

// Mass, COM and the world-axes inertia tensor (xx, yy, zz, xy, xz, yz) of a body.
fn body_values(b: &Body) -> [f64; 10] {
    let mut t = [[0.; 3]; 3];
    for (k, moment) in [b.inertia.x, b.inertia.y, b.inertia.z]
        .into_iter()
        .enumerate()
    {
        let mut e = [0.; 3];
        e[k] = 1.;
        let a = b.orientation.rotate(Vec3::new(e[0], e[1], e[2]));
        let a = [a.x, a.y, a.z];
        for i in 0..3 {
            for j in 0..3 {
                t[i][j] += moment * a[i] * a[j];
            }
        }
    }
    let p = b.position;
    [
        b.mass(),
        p.x,
        p.y,
        p.z,
        t[0][0],
        t[1][1],
        t[2][2],
        t[0][1],
        t[0][2],
        t[1][2],
    ]
}

fn installed_bodies(variant: usize) -> Vec<[f64; 10]> {
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    let id = world.add_body(chassis);
    let suspension = SuspensionSpec::Double(Box::new(spec(variant)));
    suspension
        .install(
            &mut world,
            &mut Train::default(),
            &mut Couplings::default(),
            id,
            Vec3::ZERO,
            [0.; 2],
            None,
        )
        .unwrap();
    world.bodies()[id + 1..].iter().map(body_values).collect()
}

#[test]
fn model_wishbone_bodies_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("models-wishbones-bodies.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut worst = 0_f64;
    for (variant, class) in CLASSES.iter().enumerate() {
        let cpp: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == variant as f64).collect();
        let mut rust = installed_bodies(variant);
        assert_eq!(rust.len(), cpp.len(), "{class}");
        for c in cpp {
            assert_eq!(c.len(), 11);
            // The port may add the bodies in another order: find the one of the same mass and COM.
            let at = rust
                .iter()
                .position(|r| {
                    (0..4).all(|k| (r[k] - c[1 + k]).abs() <= TOLERANCE * c[1 + k].abs().max(1.))
                })
                .unwrap_or_else(|| panic!("{class}: no body like {c:?}"));
            let r = rust.swap_remove(at);
            let scale = c[5..8].iter().fold(0_f64, |m, x| m.max(x.abs()));
            for k in 4..10 {
                let err = (r[k] - c[1 + k]).abs() / scale;
                worst = worst.max(err);
                assert!(
                    err < TOLERANCE,
                    "{class} inertia {k}: {} against {}",
                    r[k],
                    c[1 + k]
                );
            }
        }
    }
    assert_eq!(rows.len(), 74);
    eprintln!("74 bodies, largest relative inertia error {worst:e}");
}
