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
//!
//! models-tires-deep.csv holds rows at 0.5 to 0.7 of the radius in depth, past
//! the vertical curves and onto the bottoming springs. models-tires-right.csv
//! holds the sweep of the Pac02 classes on the right side, where the coefficients
//! of the left side are mirrored. models-tires-mount.csv holds the mass, inertia,
//! size and contact material of the 60 mounted tires.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    vehicle_models,
    wheel::{
        FialaTire, Pac02Tire, Pac89Tire, RigidTire, Side, TMeasyModel, TMsimpleTire, WheelSpec,
    },
};

const COLUMNS: usize = 26;
const TOLERANCE: f64 = 1e-12;
/// Columns of the force and moment, and of the vertical force.
const WRENCH: std::ops::Range<usize> = 12..18;
const LOAD: usize = 14;

/// Variant numbers of models-tires.sh.
const VARIANTS: [&str; 60] = [
    "ARTcar_TMeasyTire",
    "BMW_E90_TMeasyTireFront",
    "BMW_E90_TMeasyTireRear",
    "BMW_E90_TMsimpleTireFront",
    "BMW_E90_TMsimpleTireRear",
    "CityBus_TMeasyTire",
    "CityBus_Pac02Tire",
    "FEDA_TMeasyTire",
    "FEDA_TMsimpleTire",
    "Gator_TMeasyTire_Front",
    "Gator_TMeasyTire_Rear",
    "G500_TMeasyTireFront",
    "G500_TMeasyTireRear",
    "Generic_FialaTire",
    "Generic_TMeasyTire",
    "Generic_TMsimpleTire",
    "Generic_Pac89Tire",
    "Generic_Pac02Tire",
    "HMMWV_FialaTire",
    "HMMWV_TMeasyTire",
    "HMMWV_TMsimpleTire",
    "HMMWV_Pac89Tire",
    "HMMWV_Pac02Tire",
    "Cherokee_TMeasyTire",
    "Sedan_TMeasyTire",
    "Sedan_TMsimpleTire",
    "Sedan_Pac02Tire",
    "ARTcar_RigidTire",
    "CityBus_RigidTire",
    "FEDA_RigidTire",
    "Gator_RigidTire_Front",
    "Gator_RigidTire_Rear",
    "G500_RigidTire",
    "Generic_RigidTire",
    "Generic_RigidMeshTire",
    "HMMWV_RigidTire",
    "Cherokee_RigidTire",
    "Sedan_RigidTire",
    // Duro, Kraz, MTV and Unimog U401: handling tires, then rigid tires.
    "Duro_TMeasyTire",
    "Duro_TMsimpleTire",
    "Kraz_tractor_Tire",
    "Kraz_trailer_Tire",
    "FMTV_TMeasyTire",
    "U401_FialaTire",
    "U401_TMeasyTire",
    "U401_TMsimpleTire",
    "Duro_RigidTire",
    "FMTV_RigidTire",
    "U401_RigidTire",
    // Block of the MAN, mrole and UAZBUS tires: handling tires, then rigid tires.
    "MAN_TMeasyTire",
    "MAN_TMsimpleTire",
    "mrole_TMeasyTire",
    "mrole_TMeasyTireSoil",
    "mrole_TMeasyTireSand",
    "UAZBUS_TMeasyTireFront",
    "UAZBUS_TMeasyTireRear",
    "UAZBUS_Pac02Tire",
    "MAN_RigidTire",
    "mrole_RigidTire",
    "UAZBUS_RigidTire",
];
/// Variant numbers of models-tires.sh: the handling tires of each block come
/// before its rigid tires (variants 0 to 26, 38 to 45, then 49 to 56).
const SWEPT: [usize; 43] = {
    let mut v = [0; 43];
    let mut i = 0;
    while i < v.len() {
        v[i] = if i < 27 {
            i
        } else if i < 35 {
            i + 11
        } else {
            i + 14
        };
        i += 1;
    }
    v
};
const PAC02: [usize; 5] = [6, 17, 22, 26, 56];

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Fiala(f64),
    TMeasy,
    Handling,
    Rigid,
}

// Mount the class on a fresh world, on a spindle and rim with the mass and inertia
// of the C++ rig; returns the world and the tire kind.
fn mount(class: &str, side: Side) -> (System, Kind) {
    let rim = WheelSpec {
        mass: 1.,
        inertia: Vec3::new(1., 1., 1.),
        radius: 0.,
        width: 0.,
    };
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
    } else if text.contains("\"Template\":\"RigidTire\"") {
        let (tire, mesh) = RigidTire::from_json(&text, |_| None).unwrap();
        world.add_rigid_wheel(id, rim, 0., tire, mesh).unwrap();
        Kind::Rigid
    } else {
        let wheel = if text.contains("\"Template\":\"TMsimpleTire\"") {
            world.add_handling_wheel(id, rim, 0., TMsimpleTire::from_json(&text).unwrap(), side)
        } else if text.contains("\"Template\":\"Pac89Tire\"") {
            world.add_handling_wheel(id, rim, 0., Pac89Tire::from_json(&text).unwrap(), side)
        } else {
            let tir = |file: &str| vehicle_models::tir(file).map(str::to_owned);
            let tire = Pac02Tire::from_json_with(&text, true, tir).unwrap();
            world.add_handling_wheel(id, rim, 0., tire, side)
        };
        wheel.unwrap();
        Kind::Handling
    };
    (world, kind)
}

fn replay(text: &str, variants: &[usize], side: Side) {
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
            current = Some(mount(VARIANTS[variant], side));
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
            Kind::Rigid => panic!("{class} has no force law"),
        };
        world.step(dt).unwrap();
        let bristles = match *kind {
            Kind::Fiala(_) | Kind::Rigid => [0.; 2],
            Kind::TMeasy => world.tmeasy_bristles(0).unwrap(),
            Kind::Handling => world.handling_bristles(0).unwrap(),
        };
        // The C++ rig writes the deflection of a loaded tire only: a fast
        // separation can leave a tire in contact without load.
        let actual = [
            if state.force.z > 0. { state.depth } else { 0. },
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
    assert_eq!(seen, variants);
    eprintln!(
        "{} rows, largest relative error {worst:e}",
        text.lines().count()
    );
}

#[test]
fn model_tires_match_cpp() {
    replay(include_str!("models-tires.csv"), &SWEPT, Side::Left);
}

#[test]
fn deep_model_tires_match_cpp() {
    replay(include_str!("models-tires-deep.csv"), &SWEPT, Side::Left);
}

#[test]
fn right_pac02_model_tires_match_cpp() {
    replay(include_str!("models-tires-right.csv"), &PAC02, Side::Right);
}

// Columns after the variant: spindle mass and inertia, tire radius and width, then
// for a rigid tire its SMC material and the friction and restitution of its NSC material.
#[test]
fn mounted_tires_match_cpp() {
    let tires = vehicle_models::classes()
        .into_iter()
        .map(|(_, class)| class)
        .filter(|class| class.contains("Tire"));
    // FEDA_Pac02Tire (feda.tsv) follows; models_feda_tire.rs replays it.
    let mut expected = VARIANTS.to_vec();
    expected.push("FEDA_Pac02Tire");
    assert_eq!(tires.collect::<Vec<_>>(), expected);
    let text = include_str!("models-tires-mount.csv");
    assert_eq!(text.lines().count(), VARIANTS.len());
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!((row.len(), row[0] as usize), (17, n));
        let class = VARIANTS[n];
        let world = mount(class, Side::Left).0;
        let body = world.body(0).unwrap();
        let i = body.inertia;
        let mut actual = vec![(1, body.mass()), (2, i.x), (3, i.y), (4, i.z)];
        // The Fiala and TMeasy models keep no width; models_tires.mjs checks their descriptions.
        if let Some(t) = world.handling_model(0) {
            actual.extend([(5, t.radius()), (6, t.width())]);
        }
        if let Some(t) = world.rigid_tire(0) {
            let (friction, restitution) = (t.material.friction, t.material.restitution);
            let (friction, restitution) = (friction.unwrap(), restitution.unwrap());
            let values = [
                t.radius,
                t.width,
                friction,
                restitution,
                t.hertz.young,
                t.hertz.poisson,
                t.smc.kn,
                t.smc.kt,
                t.smc.gn,
                t.smc.gt,
                friction,
                restitution,
            ];
            actual.extend(values.into_iter().enumerate().map(|(i, v)| (5 + i, v)));
        }
        for (column, a) in actual {
            let e = row[column];
            assert!(
                (a - e).abs() <= 1e-15 * e.abs().max(1.),
                "{class} column {column}: {a} against {e}"
            );
        }
    }
}
