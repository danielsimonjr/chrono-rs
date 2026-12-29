//! The chassis, wheel, simple brake and shaft brake classes of the ARTcar, BMW
//! E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan
//! models, those of the Duro, Kraz, MTV and Unimog U401 models with their
//! rear chassis and chassis connectors, then those of the MAN, mrole and
//! UAZBUS models with the CityBus and HMMWV shaft brakes, against their
//! descriptions in [chrono_rs::vehicle_models], read by the existing
//! ChassisSpec, WheelSpec, SimpleBrakeSpec, BrakeSpec and ConnectorSpec readers.
//! Generator: src/tests/rust/models-parts.sh. Columns: variant, kind (0
//! chassis, 1 wheel, 2 simple brake, 3 shaft brake, 4 rear chassis, 5 torsion
//! connector, 6 fifth wheel connector), then 23 values, zero padded: chassis
//! mass, COM, inertia about the COM by rows, driver position and orientation
//! wxyz, rear connector; wheel mass, inertia, radius and width; brake maximum
//! torque, and the shaft inertia of a shaft brake; rear chassis mass, COM,
//! inertia by rows, front and rear connectors; torsional stiffness.
//!
//! Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
//! The chassis reader combines its components as CompositeInertia does, which
//! leaves rounding at the last digits of the inertia (2.8e-14 relative for
//! FEDA_Chassis in the C++ round trip of the generator).
use chrono_rs::{
    brake::{BrakeSpec, SimpleBrakeSpec},
    chassis::{ChassisSpec, ConnectorSpec},
    vehicle_models,
    wheel::WheelSpec,
};

const TOLERANCE: f64 = 1e-12;
// Class and kind of each variant, in the order of the generator.
const CLASSES: [(&str, usize); 78] = [
    ("ARTcar_Chassis", 0),
    ("BMW_E90_Chassis", 0),
    ("CityBus_Chassis", 0),
    ("FEDA_Chassis", 0),
    ("Gator_Chassis", 0),
    ("G500_Chassis", 0),
    ("Generic_Chassis", 0),
    ("HMMWV_Chassis", 0),
    ("Cherokee_Chassis", 0),
    ("Sedan_Chassis", 0),
    ("ARTcar_Wheel", 1),
    ("BMW_E90_FrontWheel", 1),
    ("BMW_E90_RearWheel", 1),
    ("CityBus_Wheel", 1),
    ("FEDA_Wheel", 1),
    ("Gator_Wheel", 1),
    ("G500_Wheel", 1),
    ("Generic_Wheel", 1),
    ("HMMWV_Wheel", 1),
    ("Cherokee_Wheel", 1),
    ("Sedan_Wheel", 1),
    ("ARTcar_BrakeSimple", 2),
    ("CityBus_BrakeSimple", 2),
    ("FEDA_BrakeSimple", 2),
    ("Gator_BrakeSimple", 2),
    ("G500_BrakeSimpleFront", 2),
    ("G500_BrakeSimpleRear", 2),
    ("Generic_BrakeSimple", 2),
    ("HMMWV_BrakeSimple", 2),
    ("Sedan_BrakeSimple", 2),
    ("ARTcar_BrakeShafts", 3),
    ("BMW_E90_BrakeShafts", 3),
    ("FEDA_BrakeShafts", 3),
    ("Gator_BrakeShafts", 3),
    ("G500_BrakeShaftsFront", 3),
    ("G500_BrakeShaftsRear", 3),
    ("Generic_BrakeShafts", 3),
    ("Cherokee_BrakeShafts", 3),
    // Duro, Kraz, MTV and Unimog U401.
    ("Duro_Chassis", 0),
    ("Kraz_tractor_Chassis", 0),
    ("FMTV_ChassisFront", 0),
    ("U401_Chassis", 0),
    ("Kraz_trailer_Chassis", 4),
    ("LMTV_ChassisRear", 4),
    ("MTV_ChassisRear", 4),
    ("LMTV_ChassisConnector", 5),
    ("MTV_ChassisConnector", 5),
    ("Kraz_trailer_Connector", 6),
    ("Duro_Wheel", 1),
    ("Kraz_tractor_Wheel", 1),
    ("Kraz_trailer_Wheel", 1),
    ("FMTV_Wheel", 1),
    ("U401_Wheel", 1),
    ("Kraz_tractor_Brake", 2),
    ("Kraz_trailer_Brake", 2),
    ("FMTV_BrakeSimple", 2),
    ("U401_BrakeSimple", 2),
    ("Duro_BrakeShafts", 3),
    ("FMTV_BrakeShafts", 3),
    ("U401_BrakeShafts", 3),
    // Block of the MAN, mrole, UAZBUS, CityBus and HMMWV parts.
    ("MAN_5t_Chassis", 0),
    ("MAN_7t_Chassis", 0),
    ("MAN_10t_Chassis", 0),
    ("mrole_Chassis", 0),
    ("UAZBUS_Chassis", 0),
    ("MAN_5t_Wheel", 1),
    ("mrole_Wheel", 1),
    ("UAZBUS_Wheel", 1),
    ("MAN_5t_BrakeSimple", 2),
    ("mrole_BrakeSimple", 2),
    ("UAZBUS_BrakeSimpleFront", 2),
    ("UAZBUS_BrakeSimpleRear", 2),
    ("CityBus_BrakeShafts", 3),
    ("HMMWV_BrakeShafts", 3),
    ("MAN_5t_BrakeShafts", 3),
    ("mrole_BrakeShafts", 3),
    ("UAZBUS_BrakeShaftsFront", 3),
    ("UAZBUS_BrakeShaftsRear", 3),
];

fn values(kind: usize, text: &str) -> Vec<f64> {
    match kind {
        0 => {
            let c = ChassisSpec::from_json(text).unwrap();
            let p = c.properties;
            let d = c.driver.unwrap();
            let mut v = vec![p.mass, p.com.x, p.com.y, p.com.z];
            v.extend(p.inertia.iter().flatten());
            let q = d.rotation;
            v.extend([d.position.x, d.position.y, d.position.z, q.w, q.x, q.y, q.z]);
            v.extend([c.rear.x, c.rear.y, c.rear.z]);
            v
        }
        1 => {
            let w = WheelSpec::from_json(text).unwrap();
            vec![
                w.mass,
                w.inertia.x,
                w.inertia.y,
                w.inertia.z,
                w.radius,
                w.width,
            ]
        }
        2 => vec![SimpleBrakeSpec::from_json(text).unwrap().max_torque],
        3 => {
            let b = BrakeSpec::from_json(text).unwrap();
            vec![b.max_torque, b.inertia]
        }
        4 => {
            let c = ChassisSpec::from_json(text).unwrap();
            assert!(c.driver.is_none());
            let p = c.properties;
            let f = c.front.unwrap();
            let mut v = vec![p.mass, p.com.x, p.com.y, p.com.z];
            v.extend(p.inertia.iter().flatten());
            v.extend([f.x, f.y, f.z, c.rear.x, c.rear.y, c.rear.z]);
            v
        }
        5 => match ConnectorSpec::from_json(text).unwrap() {
            ConnectorSpec::Torsion { stiffness } => vec![stiffness],
            other => panic!("not a torsion connector: {other:?}"),
        },
        _ => {
            assert_eq!(
                ConnectorSpec::from_json(text).unwrap(),
                ConnectorSpec::FifthWheel
            );
            vec![]
        }
    }
}

#[test]
fn model_parts_match_cpp() {
    let text = include_str!("models-parts.csv");
    let mut worst = 0_f64;
    let mut count = 0;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 25, "row {n}");
        let (variant, kind) = (row[0] as usize, row[1] as usize);
        assert_eq!(variant, n);
        let (class, expected_kind) = CLASSES[variant];
        assert_eq!(kind, expected_kind, "{class}");
        let actual = values(kind, &vehicle_models::json(class).unwrap());
        // The padding after the values of the kind is zero.
        assert!(row[2 + actual.len()..].iter().all(|&x| x == 0.), "{class}");
        for (i, a) in actual.iter().enumerate() {
            let e = row[2 + i];
            let err = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(err);
            assert!(err < TOLERANCE, "{class} value {i}: {a} against {e}");
            count += 1;
        }
    }
    assert_eq!(text.lines().count(), CLASSES.len());
    eprintln!("{count} values, largest relative error {worst:e}");
}

#[test]
fn citybus_moments_admit_a_nonnegative_mass_distribution() {
    let catalog = vehicle_models::json("CityBus_Chassis").unwrap();
    let shipped = include_str!("../../data/vehicle/citybus/chassis/CityBus_Chassis.json");
    let model = ChassisSpec::from_json(&catalog).unwrap().properties;
    assert_eq!(model, ChassisSpec::from_json(shipped).unwrap().properties);
    assert_eq!(model.mass, 13_000.);
    let j = model.inertia;
    // The three differences are twice the nonnegative second moments of mass.
    for i in 0..3 {
        let (a, b) = ((i + 1) % 3, (i + 2) % 3);
        assert!(j[i][i].is_finite() && j[i][i] > 0.);
        assert_eq!((j[i][a], j[a][i]), (0., 0.));
        assert!(j[a][a] + j[b][b] >= j[i][i]);
    }
    let width = 2. * 1.259703;
    let estimate = j[0][0] + j[2][2] - model.mass * width * width / 6.;
    assert_eq!(j[1][1], (estimate / 100.).round() * 100.);
}
