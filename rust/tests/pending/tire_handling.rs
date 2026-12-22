//! Replay of the C++ Pac89Tire, TMsimpleTire and Pac02Tire sweeps. Generator:
//! src/tests/rust/tire-handling.sh, columns in src/tests/rust/tire-handling-rig.h.
//! Move this file next to tire-pac89.csv, tire-tmsimple.csv and tire-pac02.csv
//! in rust/tests once the three CSV files exist.
//!
//! Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|)
//! for the closed-form tires. The TMsimple spring curve (variant 1) is fitted by a
//! Householder QR in C++ and the Pac02 tire of the van by a table fit: they use
//! 1e-9, because two QR factorizations of the same matrix differ in the last digits.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    wheel::{HandlingModel, Pac02Tire, Pac89Tire, Side, TMsimpleTire, WheelSpec},
};

const DATA: &str = "../../data/vehicle/";

fn read(path: &str) -> String {
    std::fs::read_to_string(format!("{}/{DATA}{path}", env!("CARGO_MANIFEST_DIR")).replace("/rust/../..", "/.."))
        .or_else(|_| std::fs::read_to_string(format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"))))
        .unwrap()
}

fn rows(name: &str) -> Vec<Vec<f64>> {
    let text = std::fs::read_to_string(format!("{}/tests/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap();
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn pac02(file: &str, compiled: bool, mode: Option<i32>, ellipse: Option<bool>) -> Pac02Tire {
    let tir = read("hmmwv/tire/HMMWV_Pac02Tire.tir");
    let mut t = Pac02Tire::from_json_with(&read(file), compiled, |_| Some(tir.clone())).unwrap();
    t.use_mode = mode.unwrap_or(t.use_mode);
    t.friction_ellipse = ellipse.unwrap_or(t.friction_ellipse);
    t
}

// Variant numbers of tire-handling.sh. Returns the model, the side and the tolerance.
fn model(file: &str, variant: usize) -> (HandlingModel, Side, f64) {
    let json = |p: &str| read(p);
    match (file, variant) {
        ("pac89", 0) => (Pac89Tire::from_json(&json("hmmwv/tire/HMMWV_Pac89Tire.json")).unwrap().into(), Side::Left, 1e-11),
        ("pac89", 1) => (Pac89Tire::from_json(&json("Nissan_Patrol/json/suv_Pac89Tire.json")).unwrap().into(), Side::Left, 1e-11),
        ("tmsimple", 0) => (TMsimpleTire::from_json(&json("hmmwv/tire/HMMWV_TMsimpleTire.json")).unwrap().into(), Side::Left, 1e-11),
        ("tmsimple", 1) => (TMsimpleTire::from_json(&json("VW_microbus/json/van_TMsimpleTireFull.json")).unwrap().into(), Side::Left, 1e-9),
        ("tmsimple", 2) => (TMsimpleTire::from_json(&json("VW_microbus/json/van_TMsimpleTire.json")).unwrap().into(), Side::Left, 1e-11),
        ("tmsimple", 3) => (TMsimpleTire::from_json(TRUCK_INDEX_400).unwrap().into(), Side::Left, 1e-11),
        ("tmsimple", 4) => (TMsimpleTire::from_json(PASSENGER_CAPACITY).unwrap().into(), Side::Left, 1e-11),
        ("pac02", 0) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", true, None, None).into(), Side::Left, 1e-11),
        ("pac02", 1) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", true, None, None).into(), Side::Right, 1e-11),
        ("pac02", 2) => (Pac02Tire::from_json_with(&json("VW_microbus/json/van_Pac02Tire.json"), true, |_| None).unwrap().into(), Side::Left, 1e-9),
        ("pac02", v @ 3..=5) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", true, Some(v as i32 - 2), None).into(), Side::Left, 1e-11),
        ("pac02", 6) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", true, Some(4), Some(false)).into(), Side::Left, 1e-11),
        ("pac02", 7) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", true, Some(0), None).into(), Side::Left, 1e-11),
        ("pac02", 10) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", false, None, None).into(), Side::Left, 1e-11),
        ("pac02", 11) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", false, None, None).into(), Side::Right, 1e-11),
        ("pac02", 12) => (pac02("hmmwv/tire/HMMWV_Pac02Tire.json", false, Some(4), Some(false)).into(), Side::Left, 1e-11),
        _ => panic!("unknown variant {file} {variant}"),
    }
}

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

fn replay(name: &str) {
    let rim = WheelSpec::from_json(&read("hmmwv/wheel/HMMWV_Wheel.json")).unwrap();
    let data = rows(&format!("tire-{name}.csv"));
    assert!(!data.is_empty());
    let mut worst = 0_f64;
    let mut variant = usize::MAX;
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut tolerance = 0.;
    for (n, row) in data.iter().enumerate() {
        assert_eq!(row.len(), 26, "row {n}");
        if row[0] as usize != variant {
            variant = row[0] as usize;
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
        world.set_wheel_road(0, Vec3::ZERO, Vec3::Z, mu);
        let state = world.wheel_state(0);
        if row[10] == 0. {
            // The C++ produced a NaN or infinity. Rust rejects the state instead.
            assert!(state.is_none(), "{name} row {n}");
        } else {
            let state = state.unwrap_or_else(|| panic!("{name} row {n}: rejected"));
            let k = world.handling_kinematics(0).unwrap();
            let bristles = world.handling_bristles(0).unwrap();
            let actual = [
                state.depth, state.force.x, state.force.y, state.force.z, state.moment.x, state.moment.y,
                state.moment.z, bristles[0], bristles[1], k.effective_radius,
            ];
            for (i, a) in actual.iter().enumerate() {
                let e = row[11 + i];
                let err = (a - e).abs() / e.abs().max(1.);
                worst = worst.max(err);
                assert!(err < tolerance, "{name} variant {variant} row {n} column {}: {a} against {e}", 11 + i);
            }
            if state.force.z > 0. {
                let slip = [k.longitudinal_slip, k.slip_angle, k.camber, k.internal_slip, k.internal_angle];
                for (i, a) in slip.iter().enumerate() {
                    let e = row[21 + i];
                    let err = (a - e).abs() / e.abs().max(1.);
                    worst = worst.max(err);
                    assert!(err < tolerance, "{name} variant {variant} row {n} column {}: {a} against {e}", 21 + i);
                }
            }
        }
        world.step(dt).unwrap();
    }
    eprintln!("{name}: {} rows, largest relative error {worst:e}", data.len());
}

#[test]
fn pac89_matches_cpp() {
    replay("pac89");
}

#[test]
fn tmsimple_matches_cpp() {
    replay("tmsimple");
}

#[test]
fn pac02_matches_cpp() {
    replay("pac02");
}
