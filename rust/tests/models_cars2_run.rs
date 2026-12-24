//! The simple-map powertrain of the shared wrapper `VehicleModel`
//! (rust/src/vehicle_models/wrapper.rs, [chrono_rs::wheeled::MapPowertrain])
//! against the compiled wrapper with `EngineModelType::SIMPLE_MAP` and
//! `TransmissionModelType::AUTOMATIC_SIMPLE_MAP` (src/tests/rust/models-cars2-run.sh,
//! models-cars2-run.csv): `hmmwv::HMMWV_Full` and `hmmwv::HMMWV_Reduced` with
//! TMeasy tires at (0, 0, 0.5) settle, take throttle from 0.2 s and steer from
//! 0.4 s, 3 s in steps of 1 ms, through four gear shifts.
//!
//! The gear is compared exactly on every row and the vehicle mass to 1e-12
//! relative. Declared tolerances, per column, until 0.4 s and over the whole
//! run (measured in brackets):
//! - HMMWV_Reduced, until 0.4 s: position 1e-8 m (2.0e-9), rotation 1e-9
//!   (1.8e-10), speed 1e-5 m/s (1.1e-6), spindle omegas 1e-4 rad/s (4.3e-6),
//!   engine and transmission motorshaft speeds 1e-3 rad/s (9.2e-5, 1.5e-4),
//!   output torque 1e-2 N·m (1.2e-3), engine torque 1e-3 N·m (5.1e-5);
//! - HMMWV_Reduced, over 3 s: x and y 0.02 m (6.3e-3), z 1e-4 m (1.7e-5),
//!   rotation 1e-3 (3.1e-4), speed 5e-3 m/s (8.7e-4), spindle omegas 0.3 rad/s
//!   (0.10), motorshaft speeds 0.2 rad/s (0.052, 0.051), output torque 1 N·m
//!   (0.37), engine torque 0.7 N·m (0.23);
//! - HMMWV_Full (whose revolute-spherical joint departs from the compiled one,
//!   see tests/models_wrapper.rs), until 0.4 s: position 1e-4 m (6.6e-5),
//!   rotation 1e-3 (2.0e-4), speed 3e-3 m/s (1.0e-3), spindle omegas
//!   0.02 rad/s (6.6e-3), engine speed 1 rad/s (0.26), transmission speed
//!   0.5 rad/s (0.11), output torque 2 N·m (0.72), engine torque 0.5 N·m
//!   (0.19); over 3 s: x 0.05 m (0.011), y 0.4 m (0.15), z 1e-3 m (3.3e-4),
//!   rotation 0.02 (7.0e-3), speed 0.1 m/s (0.029), spindle omegas 12 rad/s
//!   (4.5), motorshaft speeds 5 rad/s (1.8, 1.9), output torque 40 N·m (13),
//!   engine torque 25 N·m (8.3).
//!
//! Applying the torque of the present Synchronize in place of the last one,
//! as a mutation of `WheeledVehicle::synchronize_powered`, raises the speed
//! error of HMMWV_Reduced at 0.4 s to 7e-3 m/s and shifts a gear one row
//! late.
use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    vehicle_models::wrapper::{
        BrakeType, EngineKind, ModelError, ModelVehicle, TireKind, TransmissionKind, VehicleModel,
    },
};

const TIME_STEP: f64 = 1e-3;
const STEPS: usize = 3000;

fn reference(variant: f64) -> Vec<Vec<f64>> {
    include_str!("models-cars2-run.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == variant)
        .map(|r| r[1..].to_vec())
        .collect()
}

fn inputs(t: f64) -> DriverCommands {
    let mut d = DriverCommands::default();
    let throttle = if t < 0.2 {
        0.
    } else {
        ((t - 0.2) / 0.3).min(1.)
    };
    let steering = if t > 0.4 {
        0.6 * (std::f64::consts::TAU * (t - 0.4)).sin()
    } else {
        0.
    };
    assert!(d.set_throttle(throttle));
    assert!(d.set_steering(steering));
    d
}

fn model(name: &str) -> ModelVehicle {
    let mut model = VehicleModel::new(name).unwrap();
    model.set_tire_type(TireKind::TMeasy);
    model.set_engine_type(EngineKind::SimpleMap);
    model.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    assert!(model.set_init_position(Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY)));
    let mut m = model.initialize().unwrap();
    *m.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    m
}

fn row(m: &ModelVehicle, step: usize, t: f64) -> Vec<f64> {
    let frame = m.vehicle.ref_frame(&m.world).unwrap().frame;
    let (x, q) = (frame.position, frame.rotation);
    let mut r = vec![step as f64, t, x.x, x.y, x.z, q.w, q.x, q.y, q.z];
    r.push(m.vehicle.speed(&m.world).unwrap());
    r.extend(m.vehicle.spindle_omegas(&m.train).unwrap());
    r.push(f64::from(m.vehicle.gear(&m.train).unwrap()));
    let p = m.vehicle.map.as_ref().unwrap();
    r.push(p.engine_speed);
    r.push(m.mass().unwrap());
    r.push(p.last.map_or(0., |o| o.motor_speed));
    r.push(p.output_torque());
    r.push(p.last.map_or(0., |o| o.motor_torque));
    r
}

fn run(name: &str, steps: usize) -> Vec<Vec<f64>> {
    let mut m = model(name);
    assert!(m.vehicle.power.is_none());
    let mut rows = Vec::new();
    let mut t = 0.;
    for i in 0..=steps {
        if i % 20 == 0 {
            rows.push(row(&m, i, t));
        }
        if i == steps {
            break;
        }
        m.synchronize(&inputs(t)).unwrap();
        m.advance(TIME_STEP).unwrap();
        t += TIME_STEP;
    }
    rows
}

/// Tolerance of each column after step and time (2..=13 frame, speed and
/// spindles; 15 engine speed; 17 transmission speed; 18 output torque; 19
/// engine torque), for the start or the whole run.
fn reduced(column: usize, start: bool) -> f64 {
    match (column, start) {
        (2..=4, true) => 1e-8,
        (5..=8, true) => 1e-9,
        (9, true) => 1e-5,
        (10..=13, true) => 1e-4,
        (15 | 17 | 19, true) => 1e-3,
        (18, true) => 1e-2,
        (2 | 3, false) => 0.02,
        (4, false) => 1e-4,
        (5..=8, false) => 1e-3,
        (9, false) => 5e-3,
        (10..=13, false) => 0.3,
        (15 | 17, false) => 0.2,
        (18, false) => 1.,
        (19, false) => 0.7,
        _ => unreachable!(),
    }
}

fn full(column: usize, start: bool) -> f64 {
    match (column, start) {
        (2..=4, true) => 1e-4,
        (5..=8, true) => 1e-3,
        (9, true) => 3e-3,
        (10..=13, true) => 0.02,
        (15, true) => 1.,
        (17 | 19, true) => 0.5,
        (18, true) => 2.,
        (2, false) => 0.05,
        (3, false) => 0.4,
        (4, false) => 1e-3,
        (5..=8, false) => 0.02,
        (9, false) => 0.1,
        (10..=13, false) => 12.,
        (15 | 17, false) => 5.,
        (18, false) => 40.,
        (19, false) => 25.,
        _ => unreachable!(),
    }
}

fn replay(name: &str, variant: f64, tolerance: fn(usize, bool) -> f64) -> [f64; 20] {
    let cpp = reference(variant);
    let rust = run(name, STEPS);
    assert_eq!(cpp.len(), STEPS / 20 + 1);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [0f64; 20];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[0], c[0]);
        assert!((r[1] - c[1]).abs() < 1e-12);
        assert_eq!(r[14], c[14], "{name} gear at step {}", c[0]);
        assert!(
            (r[16] - c[16]).abs() <= 1e-12 * c[16],
            "mass {} {}",
            r[16],
            c[16]
        );
        for column in (2..14).chain([15, 17, 18, 19]) {
            let error = (r[column] - c[column]).abs();
            worst[column] = worst[column].max(error);
            let mut limits = vec![tolerance(column, false)];
            if c[0] <= 400. {
                limits.push(tolerance(column, true));
            }
            for limit in limits {
                assert!(
                    error <= limit,
                    "{name} column {column} at step {}: {} vs {}",
                    c[0],
                    r[column],
                    c[column]
                );
            }
        }
    }
    // The run must move, steer and shift, so that the columns can fail.
    let last = cpp.last().unwrap();
    assert!(last[2] > 10. && last[3].abs() > 0.03 && last[14] >= 4.);
    worst
}

#[test]
fn hmmwv_reduced_simple_map_matches_the_compiled_wrapper() {
    let worst = replay("HMMWV_Reduced", 1., reduced);
    eprintln!("largest errors {:?}", &worst[2..]);
}

#[test]
fn hmmwv_full_simple_map_matches_the_compiled_wrapper() {
    let worst = replay("HMMWV_Full", 0., full);
    eprintln!("largest errors {:?}", &worst[2..]);
}

#[test]
fn a_shaft_engine_with_a_simple_transmission_is_refused() {
    let mut model = VehicleModel::new("HMMWV_Reduced").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    model.set_engine_type(EngineKind::Shafts);
    model.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    assert!(matches!(
        model.initialize(),
        Err(ModelError::Unsupported(_))
    ));
    model.set_engine_type(EngineKind::Simple);
    let mut m = model.initialize().unwrap();
    // The vehicle with a simple-map powertrain refuses the plain Synchronize
    // and a state checkpoint, which do not carry the powertrain state.
    let before = m.clone();
    let d = DriverCommands::default();
    assert!(m
        .vehicle
        .synchronize(&mut m.world, &mut m.train, &d)
        .is_none());
    assert!(m.vehicle.save_state().is_none());
    assert_eq!(m.vehicle, before.vehicle);
    assert_eq!(m.vehicle.gear(&m.train), Some(1));
    m.synchronize(&d).unwrap();
    assert_eq!(m.vehicle.map.as_ref().unwrap().output_torque(), 0.);
}

/// `jeep::Cherokee` selects its classes as the compiled wrapper does: shaft
/// brakes for both brake types, the simple-map engine and transmission for
/// every type, TMeasy tires for every non-rigid type. Its vehicle class has
/// shaft brakes, which the wheeled vehicle does not install yet: Initialize
/// says so and leaves the system unchanged.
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
    let before = format!("{world:?}{train:?}{links:?}");
    let error = model
        .initialize_in(&mut world, &mut train, &mut links)
        .err();
    assert_eq!(
        error,
        Some(ModelError::Unsupported(
            "shaft brakes on the wheels of a vehicle"
        ))
    );
    assert_eq!(format!("{world:?}{train:?}{links:?}"), before);
}
