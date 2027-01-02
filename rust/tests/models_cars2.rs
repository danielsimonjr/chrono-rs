//! The subsystem classes of the BMW E90, Gator, Jeep Cherokee and G500 models
//! that the tables of [chrono_rs::vehicle_models] hold in their family files
//! (`bmw.tsv`, `gator.tsv`, ...), against the getters of the compiled classes.
//! Generator: src/tests/rust/models-cars2.sh. models-cars2.csv: variant,
//! kind, then the values of the kind (see the generator);
//! models-cars2-forces.csv: variant, element (0 spring, 1 shock), length,
//! velocity and force of the class functor; models-cars2-driveline.csv:
//! Gator_SimpleDriveline::Synchronize on two axle shafts (case, speeds,
//! torque, driveshaft speed, spindle torques), replayed with [SimpleLine] on
//! the SimpleDrivelineXWD description of the class; models-cars2-vehicle.csv:
//! Cherokee_Vehicle after Initialize (axle and steering locations, steering
//! orientation, wheelbase, turning radius, steering angle, number of axles,
//! driven axles)
//! against its description in `jeep.tsv` and [ShaftVehicleSpec].
//!
//! One table test covers every class: the values of each row are read back
//! from the description that [vehicle_models::json] gives, and through the
//! port reader of its template ([AntirollBarSpec], [StrutSpec],
//! [SingleSpec], [RigidAxleSpec], [SimpleDriveline], [ShaftPowertrainSpec],
//! [SolidSpec], [LeafSpec], [GuidedSpec]). `StrutSpec` reads the tierod
//! bodies of `BMW_E90_MacPhersonStrut` (UseTierodBodies, getTierodMass,
//! getTierodRadius and getTierodInertia).
//!
//! Tolerance, declared before the comparison: 1e-15 relative to max(1,
//! |value|) for the values (the numbers are copied, the angles converted from
//! degrees); 1e-12 relative to max(1, |force|) for the forces and the
//! driveline torques, for the stop curve interpolation, the degressive damper
//! and the bias ramp.
use chrono_rs::{
    antiroll::AntirollBarSpec,
    axle::{
        GuidanceSpec, GuidedSpec, LeafSpec, PanhardSpec, PanhardSupport, RigidAxleSpec, SingleSpec,
        SolidSpec, Spindle, StrutSpec,
    },
    coupled::Couplings,
    driveline::{SimpleDriveline, SimpleLine},
    json::Value,
    math::Vec3,
    physics::System,
    powertrain::ShaftPowertrainSpec,
    shaft::{checkpoint::Train, Shaft},
    tsda::ForceLaw,
    vehicle_core::DriverCommands,
    vehicle_models::{
        self,
        wrapper::{BrakeType, EngineKind, ModelError, TireKind, VehicleModel},
    },
    wheeled::{ShaftVehicleSpec, VehicleSpec},
};

const CLASSES: [(&str, usize); 14] = [
    ("BMW_E90_AntiRollBarFront", 0),
    ("BMW_E90_AntiRollBarRear", 0),
    ("BMW_E90_MacPhersonStrut", 1),
    ("Gator_SingleWishbone", 2),
    ("Gator_RigidSuspension", 3),
    ("Gator_SimpleDriveline", 4),
    ("Cherokee_EngineShafts", 5),
    ("Cherokee_AutomaticTransmissionShafts", 6),
    ("Cherokee_SolidAxleFront", 7),
    ("Cherokee_SolidAxleRear", 8),
    ("CityBus_SolidAxleFront", 11),
    ("CityBus_SolidAxleRear", 11),
    ("G500_FrontAxle", 10),
    ("G500_RearAxle", 9),
];
/// Number of values of each kind.
const COUNTS: [usize; 12] = [10, 69, 55, 10, 2, 40, 53, 117, 34, 58, 91, 106];
/// Speeds of the shaft engine maps in the descriptions are in RPM.
const RPM: f64 = std::f64::consts::TAU / 60.;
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

/// A map of the description as a point count and points, the speeds scaled by `scale`.
fn points(v: &mut Vec<f64>, d: &Value, key: &str, scale: f64) {
    let rows = get(d, key)
        .and_then(Value::as_array)
        .unwrap_or_else(|| panic!("{key}"));
    v.push(rows.len() as f64);
    for r in rows {
        let r = r.as_array().unwrap();
        v.extend([r[0].as_f64().unwrap() * scale, r[1].as_f64().unwrap()]);
    }
}

/// Mass, COM (with `com`), inertia and radius of a body of the description.
fn body(d: &Value, part: &str, com: bool, v: &mut Vec<f64>) {
    v.push(num(d, &format!("{part}|Mass")));
    if com {
        v.extend(vec3(d, &format!("{part}|COM")));
    }
    v.extend(vec3(d, &format!("{part}|Inertia")));
    v.push(num(d, &format!("{part}|Radius")));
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
        5 => {
            v.extend([num(d, "Motor Block Inertia"), num(d, "Motorshaft Inertia")]);
            for k in ["Torque Map", "Losses Map"] {
                points(&mut v, d, k, RPM);
            }
        }
        6 => {
            for k in [
                "Transmission Block Inertia",
                "Input Shaft Inertia",
                "Motorshaft Inertia",
                "Driveshaft Inertia",
                "Gear Box|Reverse Gear Ratio",
            ] {
                v.push(num(d, k));
            }
            let forward = get(d, "Gear Box|Forward Gear Ratios")
                .and_then(Value::as_array)
                .unwrap();
            v.push(forward.len() as f64);
            v.extend(forward.iter().map(|x| x.as_f64().unwrap()));
            for k in ["Upshift RPM", "Downshift RPM", "Shift Latency"] {
                v.push(num(d, &format!("Gear Box|{k}")));
            }
            for k in ["Capacity Factor Map", "Torque Ratio Map"] {
                points(&mut v, d, &format!("Torque Converter|{k}"), 1.);
            }
        }
        7..=11 => {
            spindle(d, &mut v);
            body(d, "Axle Tube", true, &mut v);
            if kind == 9 || kind == 10 {
                body(d, "Panhard Rod", false, &mut v);
                body(d, "Anti Roll Bar", false, &mut v);
                v.push(num(d, "Anti Roll Bar|Rotational Stiffness"));
                v.push(num(d, "Anti Roll Bar|Rotational Damping"));
                for p in ["Panhard Rod", "Anti Roll Bar"] {
                    v.extend(vec3(d, &format!("{p}|Location Axle")));
                    v.extend(vec3(d, &format!("{p}|Location Chassis")));
                }
            }
            if kind == 10 {
                body(d, "Knuckle", true, &mut v);
                for p in ["Lower", "Upper", "Draglink"] {
                    v.extend(vec3(d, &format!("Knuckle|Location {p}")));
                }
                body(d, "Tierod", false, &mut v);
                v.extend(vec3(d, "Tierod|Location Knuckle"));
                body(d, "Draglink", false, &mut v);
                v.extend(vec3(d, "Draglink|Location Chassis"));
            }
            if kind == 7 || kind == 11 {
                body(d, "Knuckle", true, &mut v);
                v.extend(vec3(d, "Knuckle|Location Lower"));
                v.extend(vec3(d, "Knuckle|Location Upper"));
                for link in ["Upper Link", "Lower Link"] {
                    body(d, link, true, &mut v);
                    v.extend(vec3(d, &format!("{link}|Location Chassis")));
                    v.extend(vec3(d, &format!("{link}|Location Axle")));
                }
                // The descriptions of the CityBus solid axles hold no trackbar.
                assert_eq!(get(d, "Trackbar").is_none(), kind == 11);
                let links = ["Trackbar", "Tierod", "Draglink", "Bell Crank"];
                for link in &links[usize::from(kind == 11)..] {
                    body(d, link, false, &mut v);
                }
                if kind == 7 {
                    v.extend(vec3(d, "Trackbar|Location Axle"));
                    v.extend(vec3(d, "Trackbar|Location Chassis"));
                }
                for p in [
                    "Tierod|Location Knuckle",
                    "Draglink|Location Chassis",
                    "Draglink|Location Bell Crank",
                    "Bell Crank|Location Tierod",
                    "Bell Crank|Location Axle",
                ] {
                    v.extend(vec3(d, p));
                }
            }
            for p in ["Spring", "Shock"] {
                v.extend(vec3(d, &format!("{p}|Location Chassis")));
                v.extend(vec3(d, &format!("{p}|Location Axle")));
            }
            v.push(num(d, "Axle|Inertia"));
            v.push(num(d, "Camber Angle (deg)").to_radians());
            v.push(num(d, "Toe Angle (deg)").to_radians());
            // The shock is a damper only: no free length (0 in C++).
            assert!(get(d, "Shock|Free Length").is_none());
            v.extend([num(d, "Spring|Free Length"), 0.]);
        }
        _ => unreachable!(),
    }
    v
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
            let s = StrutSpec::from_json(text).unwrap();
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
            let rod = s.tierod_body.unwrap();
            assert_eq!(s.tierod_bushing, None);
            v.push(1.);
            v.extend([rod.mass, rod.radius]);
            v.extend(xyz(rod.inertia));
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
        5 | 6 => {
            // The reader takes an engine and a transmission together (cherokee_shaft_powertrain_reads compares its
            // numbers); the values are those of the description.
            let json = |c: &str| vehicle_models::json(c).unwrap();
            let pair = (json(CLASSES[6].0), json(CLASSES[7].0));
            assert!(ShaftPowertrainSpec::from_json(&pair.0, &pair.1).is_some());
            v = described(kind, &Value::parse(text).unwrap());
        }
        7 => {
            let s = SolidSpec::from_json(text).unwrap();
            spindle_spec(&s.spindle, &mut v);
            for b in [s.tube, s.knuckle] {
                v.push(b.mass);
                v.extend(xyz(b.com));
                v.extend(xyz(b.inertia));
                v.push(b.radius);
            }
            v.extend(xyz(s.kingpin[0]));
            v.extend(xyz(s.kingpin[1]));
            for l in [s.upper, s.lower] {
                v.push(l.body.mass);
                v.extend(xyz(l.body.com));
                v.extend(xyz(l.body.inertia));
                v.push(l.body.radius);
                v.extend(xyz(l.chassis));
                v.extend(xyz(l.axle));
            }
            for t in [s.trackbar, s.tierod, s.draglink, s.bell_crank] {
                v.push(t.mass);
                v.extend(xyz(t.inertia));
                v.push(t.radius);
            }
            for p in [
                s.trackbar_axle,
                s.trackbar_chassis,
                s.tierod_knuckle,
                s.draglink_chassis,
                s.bell_draglink,
                s.bell_tierod,
                s.bell_axle,
            ] {
                v.extend(xyz(p));
            }
            for e in [&s.spring, &s.shock] {
                v.extend(xyz(e.chassis));
                v.extend(xyz(e.axle));
            }
            v.extend([
                s.axle_inertia,
                s.camber,
                s.toe,
                s.spring.law.rest_length,
                s.shock.law.rest_length,
            ]);
        }
        8 => {
            let s = LeafSpec::from_json(text).unwrap();
            assert!(s.steering.is_none());
            leaf_values(&s, &mut v);
        }
        11 => {
            // SolidSpec needs the trackbar that the classes do not declare;
            // the values are those of the description.
            assert!(SolidSpec::from_json(text).is_none());
            v = described(kind, &Value::parse(text).unwrap());
        }
        9 | 10 => {
            let g = GuidedSpec::from_json(text).unwrap();
            let GuidanceSpec::Panhard(PanhardSpec {
                rod,
                chassis,
                axle,
                support:
                    PanhardSupport::Planar {
                        arm,
                        chassis: bar_chassis,
                        axle: bar_axle,
                        stiffness,
                        damping,
                    },
            }) = g.guidance
            else {
                panic!("{kind}: not a rigid Panhard axle")
            };
            let s = &g.base;
            spindle_spec(&s.spindle, &mut v);
            v.push(s.tube.mass);
            v.extend(xyz(s.tube.com));
            v.extend(xyz(s.tube.inertia));
            v.push(s.tube.radius);
            for t in [rod, arm] {
                v.push(t.mass);
                v.extend(xyz(t.inertia));
                v.push(t.radius);
            }
            v.extend([stiffness, damping]);
            for p in [axle, chassis, bar_axle, bar_chassis] {
                v.extend(xyz(p));
            }
            assert_eq!(s.steering.is_some(), kind == 10);
            if let Some(t) = &s.steering {
                v.push(t.knuckle.mass);
                v.extend(xyz(t.knuckle.com));
                v.extend(xyz(t.knuckle.inertia));
                v.push(t.knuckle.radius);
                for p in [t.lower, t.upper, t.drag_knuckle] {
                    v.extend(xyz(p));
                }
                for (rod, p) in [(t.tierod, t.tierod_knuckle), (t.draglink, t.drag_chassis)] {
                    v.push(rod.mass);
                    v.extend(xyz(rod.inertia));
                    v.push(rod.radius);
                    v.extend(xyz(p));
                }
            }
            leaf_elements(s, &mut v);
        }
        _ => unreachable!(),
    }
    v
}

/// The spindle, tube and element values of a leaf spring axle.
fn leaf_values(s: &LeafSpec, v: &mut Vec<f64>) {
    spindle_spec(&s.spindle, v);
    v.push(s.tube.mass);
    v.extend(xyz(s.tube.com));
    v.extend(xyz(s.tube.inertia));
    v.push(s.tube.radius);
    leaf_elements(s, v);
}

/// The spring and shock points, axle inertia, camber, toe and rest lengths
/// of a leaf spring axle.
fn leaf_elements(s: &LeafSpec, v: &mut Vec<f64>) {
    for e in [&s.spring, &s.shock] {
        v.extend(xyz(e.chassis));
        v.extend(xyz(e.axle));
    }
    v.extend([
        s.axle_inertia,
        s.camber,
        s.toe,
        s.spring.law.rest_length,
        s.shock.law.rest_length,
    ]);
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
            let s = StrutSpec::from_json(text).unwrap();
            [s.spring.law, s.shock.law][element].clone()
        }
        // One spring-damper: element 0 samples its spring, element 1 its damping.
        2 => SingleSpec::from_json(text).unwrap().shock.law,
        7 => {
            let s = SolidSpec::from_json(text).unwrap();
            [s.spring.law, s.shock.law][element].clone()
        }
        8 => {
            let s = LeafSpec::from_json(text).unwrap();
            [s.spring.law, s.shock.law][element].clone()
        }
        9 | 10 => {
            let s = GuidedSpec::from_json(text).unwrap().base;
            [s.spring.law, s.shock.law][element].clone()
        }
        // The spring and the shock objects of the description on their own.
        11 => {
            let d = Value::parse(text).unwrap();
            let object = d.get(["Spring", "Shock"][element]).unwrap();
            ForceLaw::from_json(&object.to_text()).unwrap()
        }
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
    assert_eq!(count, 287);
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

/// The numbers of the ShaftPowertrainSpec read from the Cherokee engine and transmission descriptions. Its fields are
/// private; its Debug text lists them in declaration order: the engine and transmission motor inertias, the engine
/// and transmission block inertias, the input and drive shaft inertias, the torque and losses maps (rad/s), the
/// forward ratios, the reverse ratio, the converter maps, the downshift and upshift speeds (rad/s) and the latency.
#[test]
fn cherokee_shaft_powertrain_reads() {
    let rows: Vec<Vec<f64>> = include_str!("models-cars2.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let (e, t) = (&rows[6][2..], &rows[7][2..]);
    let json = |c: &str| vehicle_models::json(c).unwrap();
    let spec = ShaftPowertrainSpec::from_json(&json(CLASSES[6].0), &json(CLASSES[7].0)).unwrap();
    let map = |v: &[f64], at: &mut usize| {
        let n = v[*at] as usize;
        let p = v[*at + 1..*at + 1 + 2 * n].to_vec();
        *at += 1 + 2 * n;
        p
    };
    let mut at = 2;
    let torque = map(e, &mut at);
    let losses = map(e, &mut at);
    assert_eq!(at, e.len());
    let forward = &t[6..6 + t[5] as usize];
    let mut at = 6 + forward.len();
    let (up, down, latency) = (t[at], t[at + 1], t[at + 2]);
    at += 3;
    let capacity = map(t, &mut at);
    let ratio = map(t, &mut at);
    assert_eq!(at, t.len());
    let mut expected = vec![e[1], t[2], e[0], t[0], t[1], t[3]];
    expected.extend(torque);
    expected.extend(losses);
    expected.extend(forward);
    expected.push(t[4]);
    expected.extend(capacity);
    expected.extend(ratio);
    expected.extend([down * RPM, up * RPM, latency]);
    let text = format!("{spec:?}");
    assert!(text.contains("Automatic"), "{text}");
    // The axis of the motor block is no number of these classes: ChPowertrainAssembly takes it from the driveline.
    let (text, axis) = text.split_once(", block_axis: ").unwrap();
    assert_eq!(axis, "Vec3 { x: 1.0, y: 0.0, z: 0.0 } }");
    let actual: Vec<f64> = text
        .split(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | 'e')))
        .filter_map(|t| t.parse().ok())
        .collect();
    assert_eq!(actual.len(), expected.len(), "{text}");
    for (i, (a, x)) in actual.iter().zip(&expected).enumerate() {
        close(*a, *x, FORCE_TOLERANCE);
        assert!(a.is_finite(), "number {i}");
    }
}

/// `jeep::Cherokee` selects its classes as the compiled wrapper does: shaft
/// brakes for both brake types, the simple-map engine and transmission for
/// every type, TMeasy tires for every non-rigid type, and `Cherokee_Vehicle`
/// of `jeep.tsv`. Initialize builds the vehicle with its four shaft brakes and
/// the simple-map powertrain.
#[test]
fn cherokee_selects_the_compiled_classes() {
    let mut model = VehicleModel::new("Cherokee").unwrap();
    let parts = model.parts().unwrap();
    assert_eq!(parts.vehicle, "Cherokee_Vehicle");
    assert_eq!(parts.engine, Some("Cherokee_EngineSimpleMap"));
    assert_eq!(
        parts.transmission,
        Some("Cherokee_AutomaticTransmissionSimpleMap")
    );
    assert_eq!(parts.tire, "Cherokee_TMeasyTire");
    model.set_tire_type(TireKind::Pac02);
    model.set_brake_type(BrakeType::Simple);
    model.set_engine_type(EngineKind::Shafts);
    assert_eq!(model.parts().unwrap(), parts);
    model.set_tire_type(TireKind::Rigid);
    assert_eq!(model.parts().unwrap().tire, "Cherokee_RigidTire");
    model.set_tire_type(TireKind::TMeasy);
    let mut world = System::new(-9.81 * Vec3::Z);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = model
        .initialize_in(&mut world, &mut train, &mut links)
        .unwrap();
    assert!(car.power.is_none() && car.simple_powertrain().is_some());
    assert!(car.hub_brake_ids().all(|id| id.is_none()));
    // The vehicle class has shaft brakes on every wheel.
    let text = vehicle_models::json("Cherokee_Vehicle").unwrap();
    let files = vehicle_models::input_files("Cherokee_Vehicle").unwrap();
    let catalog = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    assert!(VehicleSpec::from_json(&text, &catalog).is_none());
    let spec = ShaftVehicleSpec::from_json(&text, &catalog).unwrap();
    assert_eq!(
        (spec.driven.as_slice(), spec.wheelbase),
        ([0, 1].as_slice(), 2.578)
    );
}

/// The wrapper builds a vehicle class with shaft brakes, as in C++: a brake shaft and its clutch for each wheel in place
/// of the four hub brake joints, and with the shaft powertrain of the HMMWV_Full.
#[test]
fn shaft_brakes_are_installed() {
    use chrono_rs::vehicle_models::wrapper::{DriveKind, SteeringKind};
    let mut model = VehicleModel::new("G500").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    model.set_engine_type(EngineKind::Shafts);
    let [simple, shafts] = [BrakeType::Simple, BrakeType::Shafts].map(|brake| {
        model.set_brake_type(brake);
        let m = model.initialize().unwrap();
        (m.world.joints.len(), m.train.shafts.len())
    });
    assert_eq!((simple.0 - 4, simple.1 + 4), shafts);
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_drive_type(DriveKind::Rwd);
    model.set_steering_type(SteeringKind::RackPinion);
    model.set_tire_type(TireKind::TMeasy);
    assert_eq!(model.initialize().err(), Some(ModelError::NoVehicleClass));
    model.set_brake_type(BrakeType::Shafts);
    assert!(model.initialize().unwrap().train.shafts.len() > 4 + 4);
}

/// A vehicle class with shaft brakes and the shaft powertrain: the braking
/// input reaches the four brake clutches.
#[test]
fn shaft_brakes_take_the_braking_input() {
    use chrono_rs::vehicle_models::wrapper::{DriveKind, SteeringKind};
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_drive_type(DriveKind::Rwd);
    model.set_brake_type(BrakeType::Shafts);
    model.set_steering_type(SteeringKind::RackPinion);
    model.set_tire_type(TireKind::TMeasy);
    let mut world = System::new(-9.81 * Vec3::Z);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let mut car = model
        .initialize_in(&mut world, &mut train, &mut links)
        .unwrap();
    assert!(car.power.is_some());
    let mut driver = DriverCommands::default();
    assert!(driver.set_braking(0.25));
    car.synchronize(&mut world, &mut train, &driver).unwrap();
    let quarter = car.brake_torques(&world, &train).unwrap();
    assert!(driver.set_braking(1.));
    car.synchronize(&mut world, &mut train, &driver).unwrap();
    let full = car.brake_torques(&world, &train).unwrap();
    assert_eq!(full.len(), 4);
    for (q, f) in quarter.into_iter().zip(full) {
        let (q, f) = (q.unwrap(), f.unwrap());
        assert!(f > 0. && (q - 0.25 * f).abs() <= 1e-12 * f, "{q} {f}");
    }
}

/// Cherokee_Vehicle of `jeep.tsv` against the compiled vehicle after
/// Initialize: the description and the [ShaftVehicleSpec] that reads it.
#[test]
fn cherokee_vehicle_matches_cpp() {
    let row: Vec<f64> = include_str!("models-cars2-vehicle.csv")
        .trim()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    let driven = row[17] as usize;
    assert_eq!(row.len(), 18 + driven);
    let text = vehicle_models::json("Cherokee_Vehicle").unwrap();
    let d = Value::parse(&text).unwrap();
    // Entry `i` of the array `list`, then the key `key` in it.
    let entry = |list: &str, i: usize, key: &str| -> Vec<f64> {
        let item = &d.get(list).and_then(Value::as_array).unwrap()[i];
        let v = item.get(key).and_then(Value::as_array).unwrap();
        v.iter().map(|x| x.as_f64().unwrap()).collect()
    };
    let mut described = entry("Axles", 0, "Suspension Location");
    described.extend(entry("Axles", 1, "Suspension Location"));
    described.extend(entry("Steering Subsystems", 0, "Location"));
    described.extend(entry("Steering Subsystems", 0, "Orientation"));
    described.push(num(&d, "Wheelbase"));
    described.push(num(&d, "Minimum Turning Radius"));
    described.push(num(&d, "Maximum Steering Angle (deg)").to_radians());
    described.push(d.get("Axles").and_then(Value::as_array).unwrap().len() as f64);
    let indexes = get(&d, "Driveline|Suspension Indexes")
        .and_then(Value::as_array)
        .unwrap();
    described.push(indexes.len() as f64);
    described.extend(indexes.iter().map(|x| x.as_f64().unwrap()));
    let files = vehicle_models::input_files("Cherokee_Vehicle").unwrap();
    let catalog = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    let s = ShaftVehicleSpec::from_json(&text, &catalog).unwrap();
    let mut read = Vec::new();
    for x in [s.axles[0].location, s.axles[1].location, s.mount.position] {
        read.extend(xyz(x));
    }
    let r = s.mount.rotation;
    read.extend([r.w, r.x, r.y, r.z, s.wheelbase, s.turning_radius]);
    read.push(s.steering_angle.unwrap());
    read.push(s.axles.len() as f64);
    read.push(s.driven.len() as f64);
    read.extend(s.driven.iter().map(|&i| i as f64));
    for values in [described, read] {
        assert_eq!(values.len(), row.len());
        for (i, (a, e)) in values.iter().zip(&row).enumerate() {
            close(*a, *e, TOLERANCE);
            assert!(a.is_finite(), "value {i}");
        }
    }
}
