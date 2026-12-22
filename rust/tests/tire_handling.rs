//! Replay of the C++ Pac89Tire, TMsimpleTire and Pac02Tire sweeps. Generator:
//! src/tests/rust/tire-handling.sh, columns in src/tests/rust/tire-handling-rig.h.
//! The CSV files tire-pac89.csv, tire-tmsimple.csv and tire-pac02.csv hold one
//! block of rows per variant. Each row sets the spindle pose and velocity, runs
//! the tire once and records the result after the C++ Advance.
//!
//! Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|)
//! for the closed-form tires. The TMsimple spring curve of variant 1 is fitted
//! by a Householder QR in C++ and the Pac02 tire of the van by a table fit. Two
//! QR factorizations of one matrix differ in the last digits, so those use 1e-9.
//! The C++ sweeps contain no row with a NaN or infinity; the replay asserts that.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    wheel::{HandlingModel, Pac02Tire, Pac89Tire, Side, TMsimpleTire, WheelSpec},
};

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const PAC89: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac89Tire.json");
const SUV89: &str = include_str!("../../data/vehicle/Nissan_Patrol/json/suv_Pac89Tire.json");
const TMS: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMsimpleTire.json");
const VAN_FULL: &str =
    include_str!("../../data/vehicle/VW_microbus/json/van_TMsimpleTireFull.json");
const VAN_LOAD: &str = include_str!("../../data/vehicle/VW_microbus/json/van_TMsimpleTire.json");
const PAC02: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.json");
const HMMWV_TIR: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.tir");
const VAN02: &str = include_str!("../../data/vehicle/VW_microbus/json/van_Pac02Tire.json");

// The two inline descriptions of tire-handling.sh.
const TRUCK_INDEX_400: &str = r#"{"Name":"t","Type":"Tire","Template":"TMsimpleTire",
    "Design":{"Unloaded Radius [m]":0.4699,"Mass [kg]":37.6,"Inertia [kg.m2]":[3.84,6.69,3.84],
              "Width [m]":0.3175,"Rim Radius [m]":0.2095},
    "Vehicle Type":"Truck","Load Index":400,
    "Inflation Pressure Design [Pa]":500000,"Inflation Pressure Use [Pa]":400000,
    "Rolling Resistance Coefficient":0.02,"Coefficient of Friction":0.7}"#;
const PASSENGER_CAPACITY: &str = r#"{"Name":"t","Type":"Tire","Template":"TMsimpleTire",
    "Design":{"Unloaded Radius [m]":0.376,"Mass [kg]":19.8,"Inertia [kg.m2]":[1.2369,2.22357,1.2369],
              "Width [m]":0.185,"Rim Radius [m]":0.1778},
    "Vehicle Type":"Passenger","Maximum Bearing Capacity [N]":8500.0}"#;

const COLUMNS: usize = 26;
const TIGHT: f64 = 1e-11;
const FITTED: f64 = 1e-9;

fn pac02(compiled: bool, mode: Option<i32>, ellipse: Option<bool>) -> Pac02Tire {
    let mut t = Pac02Tire::from_json_with(PAC02, compiled, |name| {
        (name == "hmmwv/tire/HMMWV_Pac02Tire.tir").then(|| HMMWV_TIR.to_owned())
    })
    .unwrap();
    t.use_mode = mode.unwrap_or(t.use_mode);
    t.friction_ellipse = ellipse.unwrap_or(t.friction_ellipse);
    t
}

// Variant numbers of tire-handling.sh. Returns the model, the side and the tolerance.
fn model(file: &str, variant: usize) -> (HandlingModel, Side, f64) {
    use Side::{Left, Right};
    match (file, variant) {
        ("pac89", 0) => (Pac89Tire::from_json(PAC89).unwrap().into(), Left, TIGHT),
        ("pac89", 1) => (Pac89Tire::from_json(SUV89).unwrap().into(), Left, TIGHT),
        ("tmsimple", 0) => (TMsimpleTire::from_json(TMS).unwrap().into(), Left, TIGHT),
        ("tmsimple", 1) => (
            TMsimpleTire::from_json(VAN_FULL).unwrap().into(),
            Left,
            FITTED,
        ),
        ("tmsimple", 2) => (
            TMsimpleTire::from_json(VAN_LOAD).unwrap().into(),
            Left,
            TIGHT,
        ),
        ("tmsimple", 3) => (
            TMsimpleTire::from_json(TRUCK_INDEX_400).unwrap().into(),
            Left,
            TIGHT,
        ),
        ("tmsimple", 4) => (
            TMsimpleTire::from_json(PASSENGER_CAPACITY).unwrap().into(),
            Left,
            TIGHT,
        ),
        ("pac02", 0) => (pac02(true, None, None).into(), Left, TIGHT),
        ("pac02", 1) => (pac02(true, None, None).into(), Right, TIGHT),
        ("pac02", 2) => {
            let t = Pac02Tire::from_json_with(VAN02, true, |_| None).unwrap();
            (t.into(), Left, FITTED)
        }
        ("pac02", 3..=5) => (
            pac02(true, Some(variant as i32 - 2), None).into(),
            Left,
            TIGHT,
        ),
        ("pac02", 6) => (pac02(true, Some(4), Some(false)).into(), Left, TIGHT),
        ("pac02", 7) => (pac02(true, Some(0), None).into(), Left, TIGHT),
        ("pac02", 10) => (pac02(false, None, None).into(), Left, TIGHT),
        ("pac02", 11) => (pac02(false, None, None).into(), Right, TIGHT),
        ("pac02", 12) => (pac02(false, Some(4), Some(false)).into(), Left, TIGHT),
        _ => panic!("unknown variant {file} {variant}"),
    }
}

fn replay(name: &str, text: &str, expected_variants: usize) {
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    let mut worst = 0_f64;
    let mut variant = usize::MAX;
    let mut variants = 0;
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut tolerance = 0.;
    let mut count = 0;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), COLUMNS, "{name} row {n}");
        assert_eq!(
            row[10], 1.,
            "{name} row {n}: the C++ gave a non-finite value"
        );
        if row[0] as usize != variant {
            variant = row[0] as usize;
            variants += 1;
            let (tire, side, tol) = model(name, variant);
            tolerance = tol;
            world = System::new(Vec3::new(0., 0., -9.81));
            let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
            world.add_handling_wheel(id, rim, 0., tire, side).unwrap();
        }
        let [dt, height, camber, vx, vy, vz, spin, mu] = [2, 3, 4, 5, 6, 7, 8, 9].map(|i| row[i]);
        let body = world.body_mut(0).unwrap();
        body.position = Vec3::Z * height;
        body.orientation = Quat::from_axis_angle(Vec3::X, camber);
        body.velocity = Vec3::new(vx, vy, vz);
        body.angular_velocity = body.orientation.rotate(spin * Vec3::Y);
        assert!(world.set_wheel_road(0, Vec3::ZERO, Vec3::Z, mu));
        let state = world
            .wheel_state(0)
            .unwrap_or_else(|| panic!("{name} row {n}: the state is rejected"));
        let k = world.handling_kinematics(0).unwrap();
        world.step(dt).unwrap();
        let bristles = world.handling_bristles(0).unwrap();
        let actual = [
            state.depth,
            state.force.x,
            state.force.y,
            state.force.z,
            state.moment.x,
            state.moment.y,
            state.moment.z,
            bristles[0],
            bristles[1],
            k.effective_radius,
        ];
        let mut compare = |first: usize, values: &[f64]| {
            for (i, a) in values.iter().enumerate() {
                let e = row[first + i];
                let err = (a - e).abs() / e.abs().max(1.);
                worst = worst.max(err);
                assert!(
                    err < tolerance,
                    "{name} variant {variant} row {n} column {}: {a} against {e}",
                    first + i
                );
            }
        };
        compare(11, &actual);
        // The C++ rig writes the slips of a loaded tire only.
        if state.force.z > 0. {
            compare(
                21,
                &[
                    k.longitudinal_slip,
                    k.slip_angle,
                    k.camber,
                    k.internal_slip,
                    k.internal_angle,
                ],
            );
        } else {
            assert_eq!(&row[21..], &[0.; 5], "{name} row {n}");
        }
        count += 1;
    }
    assert_eq!(variants, expected_variants, "{name}");
    eprintln!("{name}: {count} rows, largest relative error {worst:e}");
}

#[test]
fn pac89_matches_cpp() {
    replay("pac89", include_str!("tire-pac89.csv"), 2);
}

#[test]
fn tmsimple_matches_cpp() {
    replay("tmsimple", include_str!("tire-tmsimple.csv"), 5);
}

#[test]
fn pac02_matches_cpp() {
    replay("pac02", include_str!("tire-pac02.csv"), 11);
}
