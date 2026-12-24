//! The subsystem classes of the BMW E90, Gator, Jeep Cherokee and G500 models
//! that the tables of [chrono_rs::vehicle_models] hold in their family files
//! (`bmw.tsv`, `gator.tsv`, ...), against the getters of the compiled classes.
//! Generator: src/tests/rust/models-cars2.sh. models-cars2.csv: variant,
//! kind, then the values of the kind (see the generator);
//! models-cars2-forces.csv: variant, element (0 spring, 1 shock), length,
//! velocity and force of the class functor; models-cars2-driveline.csv:
//! Gator_SimpleDriveline::Synchronize on two axle shafts (case, speeds,
//! torque, driveshaft speed, spindle torques), replayed with [SimpleLine] on
//! the SimpleDrivelineXWD description of the class.
//!
//! One table test covers every class: the values of each row are read back
//! from the description that [vehicle_models::json] gives, and through the
//! port reader of its template ([AntirollBarSpec], [StrutSpec],
//! [SingleSpec], [RigidAxleSpec], [SimpleDriveline]). `StrutSpec` has no
//! tierod bodies; the test reads `BMW_E90_MacPhersonStrut` without its tierod
//! body keys and checks that the reader refuses the full description.
//!
//! Tolerance, declared before the comparison: 1e-15 relative to max(1,
//! |value|) for the values (the numbers are copied, the angles converted from
//! degrees); 1e-12 relative to max(1, |force|) for the forces and the
//! driveline torques, for the stop curve interpolation, the degressive damper
//! and the bias ramp.
use chrono_rs::{
    antiroll::AntirollBarSpec,
    axle::{RigidAxleSpec, SingleSpec, Spindle, StrutSpec},
    driveline::{SimpleDriveline, SimpleLine},
    json::Value,
    math::Vec3,
    shaft::{checkpoint::Train, Shaft},
    tsda::ForceLaw,
    vehicle_models,
};

const CLASSES: [(&str, usize); 6] = [
    ("BMW_E90_AntiRollBarFront", 0),
    ("BMW_E90_AntiRollBarRear", 0),
    ("BMW_E90_MacPhersonStrut", 1),
    ("Gator_SingleWishbone", 2),
    ("Gator_RigidSuspension", 3),
    ("Gator_SimpleDriveline", 4),
];
/// Number of values of each kind.
const COUNTS: [usize; 5] = [10, 69, 55, 10, 2];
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

fn spindle(d: &Value, v: &mut Vec<f64>) {
    v.push(num(d, "Spindle|Mass"));
    v.extend(vec3(d, "Spindle|COM"));
    v.extend(vec3(d, "Spindle|Inertia"));
    v.extend([num(d, "Spindle|Radius"), num(d, "Spindle|Width")]);
}

fn spindle_spec(s: &Spindle, v: &mut Vec<f64>) {
    v.push(s.mass);
    v.extend(xyz(s.com));
    v.extend(xyz(s.inertia));
    v.extend([s.radius, s.width]);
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
            spindle(d, &mut v);
            for part in ["Upright", "Control Arm"] {
                v.push(num(d, &format!("{part}|Mass")));
                v.extend(vec3(d, &format!("{part}|COM")));
                v.extend(vec3(d, &format!("{part}|Inertia")));
                v.push(num(d, &format!("{part}|Radius")));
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
        2 => {
            spindle(d, &mut v);
            for part in ["Upright", "Control Arm"] {
                v.push(num(d, &format!("{part}|Mass")));
                for k in ["COM", "Moments of Inertia", "Products of Inertia"] {
                    v.extend(vec3(d, &format!("{part}|{k}")));
                }
                v.push(num(d, &format!("{part}|Radius")));
            }
            for p in [
                "Control Arm|Location Chassis",
                "Control Arm|Location Upright",
                "Tierod|Location Chassis",
                "Tierod|Location Upright",
                "Shock|Location Chassis",
                "Shock|Location Arm",
            ] {
                v.extend(vec3(d, p));
            }
            v.push(num(d, "Axle|Inertia"));
            v.push(num(d, "Camber Angle (deg)").to_radians());
            v.push(num(d, "Toe Angle (deg)").to_radians());
            for k in ["Free Length", "Spring Coefficient", "Damping Coefficient"] {
                v.push(num(d, &format!("Shock|{k}")));
            }
        }
        3 => {
            spindle(d, &mut v);
            v.push(num(d, "Axle|Inertia"));
        }
        4 => {
            // One driven axle: SimpleDrivelineXWD with the bias of the class.
            assert_eq!(
                get(d, "Template").and_then(Value::as_str),
                Some("SimpleDrivelineXWD")
            );
            assert_eq!(
                get(d, "Template Name").and_then(Value::as_str),
                Some("GatorCustomDriveline")
            );
            v.extend([1., num(d, "Differential Max Bias")]);
        }
        _ => unreachable!(),
    }
    v
}

/// The description of the strut without the tierod body keys, which [StrutSpec] does not take.
fn strut_without_tierod_bodies(text: &str) -> (String, [f64; 5]) {
    let mut d = Value::parse(text).unwrap();
    let Value::Object(fields) = &mut d else {
        panic!()
    };
    let (_, Value::Object(rod)) = fields.iter_mut().find(|(k, _)| k == "Tierod").unwrap() else {
        panic!()
    };
    let keys: Vec<&str> = rod[..3].iter().map(|(k, _)| k.as_str()).collect();
    assert_eq!(keys, ["Mass", "Radius", "Inertia"]);
    let inertia = rod[2].1.as_array().unwrap();
    let values = [
        rod[0].1.as_f64().unwrap(),
        rod[1].1.as_f64().unwrap(),
        inertia[0].as_f64().unwrap(),
        inertia[1].as_f64().unwrap(),
        inertia[2].as_f64().unwrap(),
    ];
    rod.drain(..3);
    (d.to_text(), values)
}

/// The XWD law of the Gator driveline on two fresh shafts, the axle shafts of the driven axle.
fn gator_line() -> (SimpleLine, Train) {
    let text = vehicle_models::json("Gator_SimpleDriveline").unwrap();
    let model = SimpleDriveline::from_json(&text).unwrap();
    let shaft = Shaft {
        inertia: 1.,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    };
    let train = Train {
        shafts: vec![shaft; 2],
        ..Default::default()
    };
    (SimpleLine::new(model, &train, &[0, 1]).unwrap(), train)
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
            let (text, rod) = strut_without_tierod_bodies(text);
            let s = StrutSpec::from_json(&text).unwrap();
            spindle_spec(&s.spindle, &mut v);
            v.push(s.upright.mass);
            v.extend(xyz(s.upright.com));
            v.extend(xyz(s.upright.inertia));
            v.push(s.upright.radius);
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
            v.push(1.);
            v.extend(rod);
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
        2 => {
            let s = SingleSpec::from_json(text).unwrap();
            spindle_spec(&s.spindle, &mut v);
            // The reader takes diagonal inertias: the products are zero.
            v.push(s.upright.mass);
            v.extend(xyz(s.upright.com));
            v.extend(xyz(s.upright.inertia));
            v.extend([0.; 3]);
            v.push(s.upright.radius);
            v.push(s.arm.mass);
            v.extend(xyz(s.arm.com));
            v.extend(xyz(s.arm.inertia));
            v.extend([0.; 3]);
            v.push(s.arm.radius);
            for p in [
                s.arm.chassis,
                s.arm.upright,
                s.tierod[0],
                s.tierod[1],
                s.shock.chassis,
                s.shock.arm,
            ] {
                v.extend(xyz(p));
            }
            v.extend([s.axle_inertia, s.camber, s.toe, s.shock.law.rest_length]);
            // The linear rates of the law: the force change for one unit of extension and of speed.
            let law = &s.shock.law;
            let rest = law.rest_length;
            v.push(law.force(rest, 0.) - law.force(rest + 1., 0.));
            v.push(law.force(rest, 0.) - law.force(rest, 1.));
        }
        3 => {
            let s = RigidAxleSpec::from_json(text).unwrap();
            assert!(s.tube.is_none());
            spindle_spec(&s.spindle, &mut v);
            v.push(s.axle_inertia);
        }
        4 => {
            let (line, _) = gator_line();
            assert_eq!(line.template_name(), "SimpleDrivelineXWD");
            v.push(line.num_driven_axles() as f64);
            v.extend(line.max_bias());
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

fn law(kind: usize, text: &str, element: usize) -> ForceLaw {
    match kind {
        1 => {
            let s = StrutSpec::from_json(&strut_without_tierod_bodies(text).0).unwrap();
            [s.spring.law, s.shock.law][element].clone()
        }
        // One spring-damper: element 0 samples its spring, element 1 its damping.
        2 => SingleSpec::from_json(text).unwrap().shock.law,
        _ => panic!("kind {kind} has no force element"),
    }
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
        let law = law(kind, &vehicle_models::json(class).unwrap(), element);
        let err = (law.force(row[2], row[3]) - row[4]).abs() / row[4].abs().max(1.);
        assert!(
            err < FORCE_TOLERANCE,
            "{class} element {element} at {row:?}"
        );
        worst = worst.max(err);
        count += 1;
    }
    assert_eq!(count, 56);
    eprintln!("{count} forces, largest relative error {worst:e}");
}

#[test]
fn gator_simple_driveline_matches_cpp() {
    let (mut line, mut train) = gator_line();
    let mut worst = 0_f64;
    let rows: Vec<Vec<f64>> = include_str!("models-cars2-driveline.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 17);
    for (k, r) in rows.iter().enumerate() {
        assert_eq!((r.len(), r[0]), (8, k as f64));
        if k == 16 {
            // Disconnect: Synchronize does nothing and the spindle torques read zero.
            line.disconnect(&mut train, false).unwrap();
        }
        train.shafts[0].speed = r[1];
        train.shafts[1].speed = r[2];
        line.synchronize(&mut train, r[3]).unwrap();
        let torques = line.spindle_torques(&train).unwrap();
        let actual = [line.output_driveshaft_speed(), torques[0], torques[1]];
        for (a, e) in actual.into_iter().zip(&r[4..7]) {
            worst = worst.max(close(a, *e, FORCE_TOLERANCE));
        }
        // An undriven axle has no spindle torque.
        assert_eq!(r[7], 0.);
    }
    eprintln!("largest relative error {worst:e}");
}

#[test]
fn readers_refuse_the_other_template() {
    let bar = vehicle_models::json("BMW_E90_AntiRollBarFront").unwrap();
    let strut = vehicle_models::json("BMW_E90_MacPhersonStrut").unwrap();
    let single = vehicle_models::json("Gator_SingleWishbone").unwrap();
    let rigid = vehicle_models::json("Gator_RigidSuspension").unwrap();
    assert!(StrutSpec::from_json(&bar).is_none());
    assert!(AntirollBarSpec::from_json(&strut).is_none());
    assert!(SingleSpec::from_json(&rigid).is_none());
    assert!(RigidAxleSpec::from_json(&single).is_none());
    assert!(SimpleDriveline::from_json(&rigid).is_none());
    // The front and rear bars differ in length, width, height and rates.
    assert_ne!(
        bar,
        vehicle_models::json("BMW_E90_AntiRollBarRear").unwrap()
    );
}
