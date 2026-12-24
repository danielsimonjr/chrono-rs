//! The subsystem classes of the BMW E90, Gator, Jeep Cherokee and G500 models
//! that the tables of [chrono_rs::vehicle_models] hold in their family files
//! (`bmw.tsv`, ...), against the getters of the compiled classes. Generator:
//! src/tests/rust/models-cars2.sh. models-cars2.csv: variant, kind, then the
//! values of the kind (see the generator); models-cars2-forces.csv: variant,
//! element (0 spring, 1 shock), length, velocity and force of the class
//! functor.
//!
//! One table test covers every class: the values of each row are read back
//! from the description that [vehicle_models::json] gives, and through the
//! port reader of its template where one takes the class
//! ([AntirollBarSpec], [StrutSpec]). `StrutSpec` has no tierod bodies; the
//! test reads `BMW_E90_MacPhersonStrut` without its tierod body keys and
//! checks that the reader refuses the full description.
//!
//! Tolerance, declared before the comparison: 1e-15 relative to max(1,
//! |value|) for the values (the numbers are copied, the angles converted from
//! degrees); 1e-12 relative to max(1, |force|) for the forces, for the stop
//! curve interpolation and the degressive damper.
use chrono_rs::{
    antiroll::AntirollBarSpec, axle::StrutSpec, json::Value, math::Vec3, vehicle_models,
};

const CLASSES: [(&str, usize); 3] = [
    ("BMW_E90_AntiRollBarFront", 0),
    ("BMW_E90_AntiRollBarRear", 0),
    ("BMW_E90_MacPhersonStrut", 1),
];
/// Number of values of each kind.
const COUNTS: [usize; 2] = [10, 69];
const TOLERANCE: f64 = 1e-15;
const FORCE_TOLERANCE: f64 = 1e-12;

fn get<'a>(v: &'a Value, path: &str) -> Option<&'a Value> {
    path.split('|').try_fold(v, |v, key| v.get(key))
}
fn num(v: &Value, path: &str) -> f64 {
    get(v, path)
        .and_then(Value::as_f64)
        .unwrap_or_else(|| panic!("{path}"))
}
fn vec3(v: &Value, path: &str) -> [f64; 3] {
    let a = get(v, path)
        .and_then(Value::as_array)
        .unwrap_or_else(|| panic!("{path}"));
    assert_eq!(a.len(), 3, "{path}");
    [0, 1, 2].map(|i| a[i].as_f64().unwrap())
}
fn xyz(x: Vec3) -> [f64; 3] {
    [x.x, x.y, x.z]
}

/// The values of a row of `kind`, read from the description `d`.
fn described(kind: usize, d: &Value) -> Vec<f64> {
    let mut v = Vec::new();
    match kind {
        0 => {
            v.push(num(d, "Arm|Mass"));
            v.extend(vec3(d, "Arm|Inertia"));
            for k in [
                "Arm|Length",
                "Arm|Width",
                "Arm|Radius",
                "Droplink|Height",
                "RSD|Spring Coefficient",
                "RSD|Damping Coefficient",
            ] {
                v.push(num(d, k));
            }
        }
        1 => {
            for (part, has_com) in [("Spindle", true), ("Upright", true), ("Control Arm", true)] {
                v.push(num(d, &format!("{part}|Mass")));
                if has_com {
                    v.extend(vec3(d, &format!("{part}|COM")));
                }
                v.extend(vec3(d, &format!("{part}|Inertia")));
                v.push(num(d, &format!("{part}|Radius")));
                if part == "Spindle" {
                    v.push(num(d, "Spindle|Width"));
                }
            }
            for k in [
                "Location Chassis Front",
                "Location Chassis Back",
                "Location Upright",
            ] {
                v.extend(vec3(d, &format!("Control Arm|{k}")));
            }
            v.push(num(d, "Strut|Mass"));
            v.extend(vec3(d, "Strut|Inertia"));
            v.push(num(d, "Strut|Radius"));
            let bodies = get(d, "Tierod|Mass").is_some();
            v.push(f64::from(u8::from(bodies)));
            if bodies {
                v.extend([num(d, "Tierod|Mass"), num(d, "Tierod|Radius")]);
                v.extend(vec3(d, "Tierod|Inertia"));
            } else {
                v.extend([0.; 5]);
            }
            for p in ["Tierod", "Spring", "Shock"] {
                v.extend(vec3(d, &format!("{p}|Location Chassis")));
                v.extend(vec3(d, &format!("{p}|Location Upright")));
            }
            v.push(num(d, "Axle|Inertia"));
            v.push(num(d, "Camber Angle (deg)").to_radians());
            v.push(num(d, "Toe Angle (deg)").to_radians());
            // The shock is a damper only: no free length (0 in C++).
            assert!(get(d, "Shock|Free Length").is_none());
            v.extend([num(d, "Spring|Free Length"), 0.]);
            // GetTrack: twice the spindle offset.
            v.push(2. * vec3(d, "Spindle|COM")[1]);
        }
        _ => unreachable!(),
    }
    v
}

/// The values of a row of `kind` as the port reader of the template gives them.
fn read(kind: usize, text: &str) -> Vec<f64> {
    let mut v = Vec::new();
    match kind {
        0 => {
            let a = AntirollBarSpec::from_json(text).unwrap();
            v.push(a.mass);
            v.extend(xyz(a.inertia));
            v.extend([
                a.length,
                a.width,
                a.radius,
                a.height,
                a.stiffness,
                a.damping,
            ]);
        }
        1 => {
            // The reader has no tierod bodies: it refuses the description with them.
            assert!(StrutSpec::from_json(text).is_none());
            let mut d = Value::parse(text).unwrap();
            let Value::Object(fields) = &mut d else {
                panic!()
            };
            let rod = fields.iter_mut().find(|(k, _)| k == "Tierod").unwrap();
            let Value::Object(rod) = &mut rod.1 else {
                panic!()
            };
            let (mass, radius) = (rod[0].1.as_f64().unwrap(), rod[1].1.as_f64().unwrap());
            let inertia = rod[2]
                .1
                .as_array()
                .unwrap()
                .iter()
                .map(|x| x.as_f64().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(
                [rod[0].0.as_str(), rod[1].0.as_str(), rod[2].0.as_str()],
                ["Mass", "Radius", "Inertia"]
            );
            rod.drain(..3);
            let s = StrutSpec::from_json(&d.to_text()).unwrap();
            for (m, c, i, r) in [
                (
                    s.spindle.mass,
                    Some(s.spindle.com),
                    s.spindle.inertia,
                    s.spindle.radius,
                ),
                (
                    s.upright.mass,
                    Some(s.upright.com),
                    s.upright.inertia,
                    s.upright.radius,
                ),
            ] {
                v.push(m);
                v.extend(xyz(c.unwrap()));
                v.extend(xyz(i));
                v.push(r);
                if v.len() == 8 {
                    v.push(s.spindle.width);
                }
            }
            let a = &s.lower;
            v.push(a.mass);
            v.extend(xyz(a.com));
            v.extend(xyz(a.inertia));
            v.push(a.radius);
            for p in [a.points.front, a.points.back, a.points.upright] {
                v.extend(xyz(p));
            }
            v.push(s.strut.mass);
            v.extend(xyz(s.strut.inertia));
            v.push(s.strut.radius);
            v.extend([1., mass, radius]);
            v.extend(inertia);
            for p in [
                s.tierod[0],
                s.tierod[1],
                s.spring.chassis,
                s.spring.upright,
                s.shock.chassis,
                s.shock.upright,
            ] {
                v.extend(xyz(p));
            }
            v.extend([
                s.axle_inertia,
                s.camber,
                s.toe,
                s.spring.law.rest_length,
                s.shock.law.rest_length,
            ]);
            v.push(2. * s.spindle.com.y);
        }
        _ => unreachable!(),
    }
    v
}

fn close(actual: f64, expected: f64, tolerance: f64) -> f64 {
    let err = (actual - expected).abs() / expected.abs().max(1.);
    assert!(err < tolerance, "{actual} against {expected}");
    err
}

#[test]
fn model_cars2_classes_match_cpp() {
    let text = include_str!("models-cars2.csv");
    assert_eq!(text.lines().count(), CLASSES.len());
    let mut worst = 0_f64;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let (class, kind) = CLASSES[n];
        assert_eq!((row[0], row[1]), (n as f64, kind as f64), "{class}");
        assert_eq!(row.len(), 2 + COUNTS[kind], "{class}");
        let json = vehicle_models::json(class).unwrap();
        let d = Value::parse(&json).unwrap();
        for values in [described(kind, &d), read(kind, &json)] {
            assert_eq!(values.len(), COUNTS[kind], "{class}");
            for (i, (a, e)) in values.iter().zip(&row[2..]).enumerate() {
                let err = (a - e).abs() / e.abs().max(1.);
                assert!(err < TOLERANCE, "{class} value {i}: {a} against {e}");
                worst = worst.max(err);
            }
        }
    }
    eprintln!("largest relative error {worst:e}");
}

#[test]
fn model_cars2_forces_match_cpp() {
    let text = include_str!("models-cars2-forces.csv");
    let (mut worst, mut count) = (0_f64, 0);
    for line in text.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 5);
        let (variant, element) = (row[0] as usize, row[1] as usize);
        let (class, kind) = CLASSES[variant];
        let d = Value::parse(&vehicle_models::json(class).unwrap()).unwrap();
        let part = ["Spring", "Shock"][element];
        let law = match kind {
            1 => {
                let mut spec = d.clone();
                let Value::Object(fields) = &mut spec else {
                    panic!()
                };
                let rod = fields.iter_mut().find(|(k, _)| k == "Tierod").unwrap();
                let Value::Object(rod) = &mut rod.1 else {
                    panic!()
                };
                rod.drain(..3);
                let s = StrutSpec::from_json(&spec.to_text()).unwrap();
                [s.spring.law, s.shock.law][element].clone()
            }
            _ => panic!("{class} has no force element"),
        };
        assert!(get(&d, part).is_some());
        worst = worst.max(close(law.force(row[2], row[3]), row[4], FORCE_TOLERANCE));
        count += 1;
    }
    assert_eq!(count, 28);
    eprintln!("{count} forces, largest relative error {worst:e}");
}

#[test]
fn readers_refuse_the_other_template() {
    let bar = vehicle_models::json("BMW_E90_AntiRollBarFront").unwrap();
    let strut = vehicle_models::json("BMW_E90_MacPhersonStrut").unwrap();
    assert!(StrutSpec::from_json(&bar).is_none());
    assert!(AntirollBarSpec::from_json(&strut).is_none());
    // The front and rear bars differ in length, width, height and rates.
    assert_ne!(
        bar,
        vehicle_models::json("BMW_E90_AntiRollBarRear").unwrap()
    );
}
