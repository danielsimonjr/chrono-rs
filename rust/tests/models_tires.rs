//! Replay of the tire classes of chrono_models/vehicle on the prescribed-state
//! rig. Generator: src/tests/rust/models-tires.sh, columns in
//! src/tests/rust/tire-handling-rig.h. Each tire is built from its description
//! in [chrono_rs::vehicle_models], which the generator read from the compiled class.
//!
//! Tolerance: 1e-12 relative to max(1, |value|), and for a force or a moment
//! also relative to the vertical load. The side force of a Pac02 tire can be a small
//! difference of terms as large as the load: the C++ classes with the math library
//! of Windows and with that of Linux give 0.29 N under 7 kN with a difference of
//! 6e-10 N, which is 8.4e-14 of the load. The Pac02 tires replay the library as
//! built (compiled quirks, see rust/src/wheel/pac02.rs). The C++ sweeps contain
//! no row with a NaN or infinity; the replay asserts that.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    vehicle_models,
    wheel::{FialaTire, Pac02Tire, Pac89Tire, Side, TMeasyModel, TMsimpleTire, WheelSpec},
};

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const COLUMNS: usize = 26;
const TOLERANCE: f64 = 1e-12;
/// Columns of the force and moment, and of the vertical force.
const WRENCH: std::ops::Range<usize> = 12..18;
const LOAD: usize = 14;

/// Variant numbers of models-tires.sh.
const VARIANTS: [&str; 10] = [
    "HMMWV_FialaTire",
    "HMMWV_TMeasyTire",
    "HMMWV_TMsimpleTire",
    "HMMWV_Pac89Tire",
    "HMMWV_Pac02Tire",
    "Sedan_TMeasyTire",
    "Sedan_TMsimpleTire",
    "Sedan_Pac02Tire",
    "CityBus_TMeasyTire",
    "CityBus_Pac02Tire",
];

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Fiala(f64),
    TMeasy,
    Handling,
}

// Mount the class on a fresh world; returns the world and the tire kind.
fn mount(class: &str) -> (System, Kind) {
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    let text = vehicle_models::json(class).unwrap();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
    let kind = if text.contains("\"Template\":\"FialaTire\"") {
        let tire = FialaTire::from_json(&text).unwrap();
        let radius = tire.radius;
        world.add_wheel(id, rim, 0., Some(tire)).unwrap();
        Kind::Fiala(radius)
    } else if text.contains("\"Template\":\"TMeasyTire\"") {
        world
            .add_tmeasy_wheel(id, rim, 0., TMeasyModel::from_json(&text).unwrap())
            .unwrap();
        Kind::TMeasy
    } else {
        let left = Side::Left;
        let wheel = if text.contains("\"Template\":\"TMsimpleTire\"") {
            world.add_handling_wheel(id, rim, 0., TMsimpleTire::from_json(&text).unwrap(), left)
        } else if text.contains("\"Template\":\"Pac89Tire\"") {
            world.add_handling_wheel(id, rim, 0., Pac89Tire::from_json(&text).unwrap(), left)
        } else {
            let tir = |file: &str| vehicle_models::tir(file).map(str::to_owned);
            let tire = Pac02Tire::from_json_with(&text, true, tir).unwrap();
            world.add_handling_wheel(id, rim, 0., tire, left)
        };
        wheel.unwrap();
        Kind::Handling
    };
    (world, kind)
}

#[test]
fn model_tires_match_cpp() {
    let text = include_str!("models-tires.csv");
    let mut worst = 0_f64;
    let mut variant = usize::MAX;
    let mut seen = Vec::new();
    let mut current: Option<(System, Kind)> = None;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), COLUMNS, "row {n}");
        assert_eq!(row[10], 1., "row {n}: the C++ gave a non-finite value");
        if row[0] as usize != variant {
            variant = row[0] as usize;
            seen.push(variant);
            current = Some(mount(VARIANTS[variant]));
        }
        let (world, kind) = current.as_mut().unwrap();
        let class = VARIANTS[variant];
        let [dt, height, camber, vx, vy, vz, spin, mu] = [2, 3, 4, 5, 6, 7, 8, 9].map(|i| row[i]);
        let body = world.body_mut(0).unwrap();
        body.position = Vec3::Z * height;
        body.orientation = Quat::from_axis_angle(Vec3::X, camber);
        body.velocity = Vec3::new(vx, vy, vz);
        body.angular_velocity = body.orientation.rotate(spin * Vec3::Y);
        assert!(world.set_wheel_road(0, Vec3::ZERO, Vec3::Z, mu));
        let state = world
            .wheel_state(0)
            .unwrap_or_else(|| panic!("{class} row {n}: the state is rejected"));
        // Slips, then the effective radius, before the step.
        let (slips, radius) = match *kind {
            Kind::Fiala(r) => {
                let k = world.fiala_kinematics(0).unwrap();
                let s = [
                    k.longitudinal_slip,
                    k.slip_angle,
                    k.camber,
                    k.internal_slip,
                    k.internal_angle,
                ];
                (s, r)
            }
            Kind::TMeasy => {
                let k = world.tmeasy_kinematics(0).unwrap();
                let s = [
                    k.longitudinal_slip,
                    k.slip_angle,
                    k.camber,
                    k.internal_slip,
                    k.internal_angle,
                ];
                (s, k.effective_radius)
            }
            Kind::Handling => {
                let k = world.handling_kinematics(0).unwrap();
                let s = [
                    k.longitudinal_slip,
                    k.slip_angle,
                    k.camber,
                    k.internal_slip,
                    k.internal_angle,
                ];
                (s, k.effective_radius)
            }
        };
        world.step(dt).unwrap();
        let bristles = match *kind {
            Kind::Fiala(_) => [0.; 2],
            Kind::TMeasy => world.tmeasy_bristles(0).unwrap(),
            Kind::Handling => world.handling_bristles(0).unwrap(),
        };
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
            radius,
        ];
        let mut compare = |first: usize, values: &[f64]| {
            for (i, a) in values.iter().enumerate() {
                let e = row[first + i];
                let load = if WRENCH.contains(&(first + i)) {
                    row[LOAD]
                } else {
                    0.
                };
                let err = (a - e).abs() / e.abs().max(load).max(1.);
                worst = worst.max(err);
                assert!(
                    err < TOLERANCE,
                    "{class} row {n} column {}: {a} against {e}",
                    first + i
                );
            }
        };
        compare(11, &actual);
        // The C++ rig writes the slips of a loaded tire only.
        if state.force.z > 0. {
            compare(21, &slips);
        } else {
            assert_eq!(&row[21..], &[0.; 5], "{class} row {n}");
        }
    }
    assert_eq!(seen, (0..VARIANTS.len()).collect::<Vec<_>>());
    eprintln!(
        "{} rows, largest relative error {worst:e}",
        text.lines().count()
    );
}

#[test]
fn every_description_is_read() {
    let tires = vehicle_models::classes()
        .into_iter()
        .filter(|(_, class)| class.ends_with("Tire"))
        .collect::<Vec<_>>();
    assert_eq!(tires.len(), 13);
    for (_, class) in tires {
        let text = vehicle_models::json(class).unwrap();
        let ok = if text.contains("\"Template\":\"RigidTire\"") {
            chrono_rs::wheel::RigidTire::from_json(&text, |_| None).is_some()
        } else if VARIANTS.contains(&class) {
            mount(class);
            true
        } else {
            false
        };
        assert!(ok, "{class}");
    }
}
