//! The axle classes of the MAN trucks (chrono_models/vehicle/man/suspension)
//! against their descriptions in [chrono_rs::vehicle_models], read by the
//! existing [TruckSpec] reader: MAN_5t_BellcrankSolid3LinkAxle,
//! MAN_5t_Solid3LinkAxle, MAN_7t_Solid3LinkAxle, MAN_10t_Front1Axle and
//! MAN_10t_Front2Axle.
//! Generator: src/tests/rust/models-man.sh. models-man-suspensions.csv:
//! variant, then 93 values of the axle, its links and its steering (see the
//! generator). models-man-suspensions-forces.csv: variant, element (0 spring,
//! 1 shock), length, velocity and force of the class functor.
//!
//! Tolerance, declared before the comparison: geometry exact (the numbers are
//! copied); forces 3e-15 relative to max(1, |value|), where the
//! largest measured difference is 3.1e-16.
use chrono_rs::{axle::TruckSpec, math::Vec3, tsda::Response, vehicle_models};

const TOLERANCE: f64 = 3e-15;
/// Classes in the order of the generator.
const CLASSES: [&str; 5] = [
    "MAN_5t_BellcrankSolid3LinkAxle",
    "MAN_5t_Solid3LinkAxle",
    "MAN_7t_Solid3LinkAxle",
    "MAN_10t_Front1Axle",
    "MAN_10t_Front2Axle",
];

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn read(class: &str) -> TruckSpec {
    TruckSpec::from_json(&vehicle_models::json(class).unwrap()).unwrap()
}

fn values(s: &TruckSpec) -> Vec<f64> {
    fn xyz(v: &mut Vec<f64>, x: Vec3) {
        v.extend([x.x, x.y, x.z]);
    }
    let mut v = vec![s.spindle.mass];
    xyz(&mut v, s.spindle.com);
    xyz(&mut v, s.spindle.inertia);
    v.extend([s.spindle.radius, s.spindle.width, s.tube.mass]);
    xyz(&mut v, s.tube.com);
    xyz(&mut v, s.tube.inertia);
    v.push(s.tube.radius);
    for e in [&s.spring, &s.shock] {
        xyz(&mut v, e.chassis);
        xyz(&mut v, e.axle);
    }
    v.extend([s.axle_inertia, s.camber, s.toe, s.spring.law.rest_length]);
    for link in [&s.triangle, &s.link] {
        v.push(link.body.mass);
        xyz(&mut v, link.body.inertia);
        xyz(&mut v, link.chassis);
        xyz(&mut v, link.axle);
    }
    if let Some(t) = &s.steering {
        for (body, points) in [
            (
                t.knuckle,
                &[t.knuckle_com, t.kingpin[0], t.kingpin[1], t.knuckle_tierod][..],
            ),
            (t.bell_crank, &[t.bell_axle, t.bell_tierod]),
            (t.draglink, &[t.draglink_steering, t.draglink_bell]),
            (t.tierod, &[]),
        ] {
            v.push(body.mass);
            xyz(&mut v, body.inertia);
            for p in points {
                xyz(&mut v, *p);
            }
        }
    }
    v.resize(93, 0.);
    v
}

#[test]
fn man_axles_match_cpp() {
    let table = rows(include_str!("models-man-suspensions.csv"));
    assert_eq!(table.len(), CLASSES.len());
    for (n, (class, row)) in CLASSES.iter().zip(&table).enumerate() {
        assert_eq!((row.len(), row[0]), (94, n as f64), "{class}");
        let s = read(class);
        assert_eq!(s.steering.is_some(), [0, 3, 4].contains(&n), "{class}");
        for (i, (a, b)) in values(&s).iter().zip(&row[1..]).enumerate() {
            assert_eq!(a, b, "{class} value {i}");
        }
    }
}

#[test]
fn man_axle_forces_match_cpp() {
    let specs = CLASSES.map(read);
    let table = rows(include_str!("models-man-suspensions-forces.csv"));
    assert_eq!(table.len(), 68 * CLASSES.len());
    let (mut worst, mut quadratic) = (0_f64, 0);
    for row in &table {
        assert_eq!(row.len(), 5);
        let s = &specs[row[0] as usize];
        let law = [&s.spring.law, &s.shock.law][row[1] as usize];
        let (length, velocity, class) = (row[2], row[3], row[4]);
        let force = law.force(length, velocity);
        let error = (force - class).abs() / class.abs().max(1.);
        worst = worst.max(error);
        assert!(
            error < TOLERANCE,
            "{} element {} at {length} m, {velocity} m/s: {force} against {class}",
            CLASSES[row[0] as usize],
            row[1]
        );
        // The quadratic term decides: without it these samples fail.
        if let Response::Quadratic { quadratic: k, .. } = law.spring {
            let d = law.rest_length - length;
            quadratic += usize::from((k * d * d.abs()).abs() > 1.);
        }
    }
    assert!(quadratic >= 48 * CLASSES.len(), "{quadratic} samples");
    eprintln!(
        "{} forces, largest relative error {worst:e}; the quadratic term exceeds 1 N at {quadratic}",
        table.len()
    );
}
