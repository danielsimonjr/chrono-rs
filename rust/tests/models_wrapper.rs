//! The shared wrapper of the model classes, `VehicleModel` of
//! rust/src/vehicle_models/wrapper.rs, against the compiled wrapper classes
//! (src/tests/rust/models-wrapper.sh, models-wrapper.csv): `hmmwv::HMMWV_Full`
//! with TMeasy tires at (0, 0, 0.5) settles, takes throttle from 0.2 s and
//! steers from 0.4 s, 1.5 s in steps of 1 ms.
//!
//! The Full wrapper selects the C++ Pitman plane row and the compiled
//! powertrain timing. With both settings, the largest native position error
//! falls from 9.57 mm to 0.0383 mm. The rear-left spindle error rises from
//! 0.180 to 0.488 rad/s. The 150-sweep limits are smoke checks. See
//! wheeled-jacobian.md for per-column effects, controls and skipped terms.
//! Gear and tire mass stay exact. Vehicle mass uses 1e-12 relative.
//!
//! `hmmwv::HMMWV_Reduced` (variants 2 and 3: rack-pinion steering, reduced
//! double wishbones, no revolute-spherical joint) follows closer, with these
//! declared tolerances:
//! - until 0.4 s: position 5e-7 m, rotation 2e-6, speed 4e-6 m/s, spindle omegas
//!   1e-5 rad/s, engine speed 1.5e-3 rad/s (measured: 2.2e-7, 1.1e-6, 1.6e-6,
//!   4.0e-6, 6.9e-4; variant 3 differs by up to 2.7e-9, 2.7e-10, 1.1e-6,
//!   1.5e-6, 2.9e-9);
//! - over the whole run: x and y 1.5e-3 m, z 3e-5 m, rotation 3.5e-4, speed
//!   2.5e-3 m/s, spindle omegas 0.03 rad/s, engine speed 0.012 rad/s (measured:
//!   7.5e-4, 1.2e-5, 1.6e-4, 1.2e-3, 0.013, 5.7e-3).
#[path = "support/pitman.rs"]
mod pitman;

use chrono_rs::{
    brake::brake_state,
    coupled::Couplings,
    json::Value,
    math::{Frame, Quat, Vec3},
    physics::{contact_material::ContactMethod, Body, System},
    shaft::checkpoint::Train,
    terrain::{DiscMethod, Terrain},
    tire_fea::links::ContactSurfaceType as Surface,
    vehicle_core::DriverCommands,
    vehicle_models::{
        self,
        wrapper::{
            BrakeType, DriveKind, EngineKind, ModelError, ModelVehicle, SteeringKind, TireKind,
            TransmissionKind, VehicleModel,
        },
    },
    wheel::{HandlingModel, Side, WheelSpec},
};

const TIME_STEP: f64 = 1e-3;
const STEPS: usize = 1500;

fn reference(variant: f64) -> Vec<Vec<f64>> {
    include_str!("models-wrapper.csv")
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
        0.6 * chrono_rs::math::turn_sin_cos(std::f64::consts::TAU * (t - 0.4)).0
    } else {
        0.
    };
    assert!(d.set_throttle(throttle));
    assert!(d.set_steering(steering));
    d
}

fn configured(name: &str, timing: bool) -> ModelVehicle {
    let mut model = VehicleModel::new(name).unwrap();
    model.set_compiled_quirks(timing);
    model.set_tire_type(TireKind::TMeasy);
    assert!(model.set_init_position(Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY)));
    let mut m = model.initialize().unwrap();
    *m.world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    for &wheel in &m.vehicle.car.wheels {
        assert_eq!(m.world.tire_force_lag(wheel), Some(true));
    }
    m
}

fn row(m: &ModelVehicle, step: usize, t: f64) -> Vec<f64> {
    let frame = m.vehicle.ref_frame(&m.world).unwrap().frame;
    let (x, q) = (frame.position, frame.rotation);
    let mut r = vec![step as f64, t, x.x, x.y, x.z, q.w, q.x, q.y, q.z];
    r.push(m.vehicle.speed(&m.world).unwrap());
    r.extend(m.vehicle.spindle_omegas(&m.train).unwrap());
    r.push(f64::from(m.vehicle.gear(&m.train).unwrap()));
    let p = m.vehicle.power.unwrap();
    r.push(m.train.shafts[p.engine_motor].speed);
    r.push(m.mass().unwrap());
    r
}

fn run(name: &str, compiled: bool, timing: bool) -> Vec<Vec<f64>> {
    let mut m = configured(name, timing);
    m.world
        .set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
            revolute_spherical_jacobian: compiled,
            ..Default::default()
        });
    let mut rows = Vec::new();
    let mut t = 0.;
    for i in 0..=STEPS {
        if i % 20 == 0 {
            rows.push(row(&m, i, t));
        }
        if i == STEPS {
            break;
        }
        m.synchronize(&inputs(t)).unwrap();
        m.advance(TIME_STEP).unwrap();
        t += TIME_STEP;
    }
    rows
}

/// x, y, z, quaternion e0..e3, speed, four spindle speeds, gear, engine.
/// Both phases use the same limits as the Wasm replay. Gear is checked separately.
fn tolerance(column: usize, start: bool) -> f64 {
    const START: [f64; 14] = [
        6.9e-07, 1.94e-07, 3.51e-07, 3.12e-10, 2.26e-07, 4.29e-07, 2.63e-07, 0.0005, 0.0025,
        0.00126, 0.00118, 0.0025, 0., 1.44e-06,
    ];
    const WHOLE: [f64; 14] = [
        4.79e-05, 1.24e-05, 1.53e-05, 2.22e-07, 8.75e-06, 5.21e-06, 5.44e-06, 0.00357, 0.0457,
        0.0328, 0.55, 0.55, 0., 0.00519,
    ];
    if start {
        START[column - 2]
    } else {
        WHOLE[column - 2]
    }
}

/// Preserve the default HMMWV_Full smoke limits with both compatibility options off.
fn default_tolerance(column: usize, start: bool) -> f64 {
    match (column, start) {
        (2..=8, true) => 4e-5,
        (2 | 3, false) => 0.02,
        (4, false) => 8e-4,
        (5..=8, false) => 2.7e-3,
        (9, true) => 5e-4,
        (9, false) => 0.035,
        (10..=13, true) => 2.5e-3,
        (15, true) => 2e-3,
        (10..=13, false) => 0.55,
        (15, false) => 0.2,
        _ => unreachable!(),
    }
}

/// Tolerance of the reduced HMMWV for each column after step and time, for
/// the start or the whole run.
fn reduced_tolerance(column: usize, start: bool) -> f64 {
    match (column, start) {
        (2..=4, true) => 5e-7,
        (5..=8, true) => 2e-6,
        (2 | 3, false) => 1.5e-3,
        (4, false) => 3e-5,
        (5..=8, false) => 3.5e-4,
        (9, true) => 4e-6,
        (9, false) => 2.5e-3,
        (10..=13, true) => 1e-5,
        (10..=13, false) => 0.03,
        (15, true) => 1.5e-3,
        (15, false) => 0.012,
        _ => unreachable!(),
    }
}

/// Replay the wrapper `name` against `variant` of the table with the
/// tolerances `tolerance` and return the largest error of each column.
fn replay(
    name: &str,
    variant: f64,
    compiled: bool,
    tolerance: fn(usize, bool) -> f64,
) -> [f64; 16] {
    let cpp = reference(variant);
    let full = name == "HMMWV_Full";
    let rust = run(name, compiled, compiled);
    if full && pitman::enabled() {
        let report = |label: &str, compiled, actual: &[Vec<f64>]| {
            let startup = format!("{label}-start");
            pitman::report(
                &startup,
                compiled,
                &actual[..21],
                &cpp[..21],
                0,
                2,
                Some(14),
            );
            pitman::report(label, compiled, actual, &cpp, 0, 2, Some(14));
        };
        if compiled {
            report("wrapper-timing", true, &rust);
            report("wrapper-timing", false, &run(name, false, true));
            report("wrapper", true, &run(name, true, false));
        } else {
            report("wrapper", false, &rust);
        }
    }
    assert_eq!(cpp.len(), STEPS / 20 + 1);
    assert_eq!(rust.len(), cpp.len());
    let tire = vehicle_models::json("HMMWV_TMeasyTire").unwrap();
    let tire = Value::parse(&tire).unwrap();
    let tire_mass = tire.get("Design").unwrap().get("Mass [kg]").unwrap();
    let tire_mass = tire_mass.as_f64().unwrap();
    let mut worst = [0f64; 16];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[0], c[0]);
        assert!((r[1] - c[1]).abs() < 1e-12);
        assert_eq!(r[14], c[14], "gear at step {}", c[0]);
        assert!(
            (r[16] - c[16]).abs() <= 1e-12 * c[16],
            "mass {} {}",
            r[16],
            c[16]
        );
        assert_eq!(tire_mass, c[17]);
        for column in (2..14).chain([15]) {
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
    // The run must move, steer and spin the engine, so that the columns can fail.
    let last = cpp.last().unwrap();
    assert!(last[2] > 2. && last[3].abs() > 0.1 && last[15] > 200.);
    worst
}

#[test]
fn hmmwv_full_matches_the_compiled_wrapper() {
    let worst = replay("HMMWV_Full", 0., true, tolerance);
    eprintln!("largest errors {:?}", &worst[2..]);
}

#[test]
fn hmmwv_full_defaults_smoke_test() {
    let worst = replay("HMMWV_Full", 0., false, default_tolerance);
    eprintln!("default smoke largest errors {:?}", &worst[2..]);
}

#[test]
fn hmmwv_reduced_matches_the_compiled_wrapper() {
    let worst = replay("HMMWV_Reduced", 2., false, reduced_tolerance);
    eprintln!("largest errors {:?}", &worst[2..]);
}

/// The contact method, the tire step and the tire collision type reach the system and every tire. A given system keeps
/// its contact law, since HMMWV.cpp passes `m_contactMethod` only to the vehicle that makes its own system.
#[test]
fn the_contact_and_tire_options_reach_the_system() {
    for name in [
        "HMMWV_Full",
        "HMMWV_Reduced",
        "Cherokee",
        "U401",
        "MAN_7t",
        "MAN_10t",
    ] {
        contact_and_tire_options(name);
    }
}

fn contact_and_tire_options(name: &str) {
    let mut model = VehicleModel::new(name).unwrap();
    model.set_tire_type(TireKind::TMeasy);
    let plain = model.initialize().unwrap();
    let wheels = 2 * plain.vehicle.axle_count();
    model.set_contact_method(ContactMethod::Smc);
    assert!(model.set_tire_step_size(1e-4) && !model.set_tire_step_size(f64::NAN));
    for method in [
        DiscMethod::Single,
        DiscMethod::FourPoints,
        DiscMethod::Envelope,
    ] {
        model.set_tire_collision_type(method);
        let own = model.initialize().unwrap();
        assert_eq!(own.world.contact_method(), Some(ContactMethod::Smc));
        assert_eq!(own.vehicle.wheels().count(), wheels, "{name}");
        for wheel in own.vehicle.wheels() {
            assert_eq!(own.world.tire_step(wheel), Some(Some(1e-4)));
            assert_eq!(own.world.wheel_disc_method(wheel), Some(method));
        }
    }
    // Without a step the tires follow the system; ChTire keeps its 1 ms at any system step (ChTire.cpp:40).
    model.set_compiled_quirks(true);
    for (step, expected) in [(-1., 1e-3), (0., 1e-3), (5e-4, 5e-4)] {
        assert!(model.set_tire_step_size(step));
        let own = model.initialize().unwrap();
        for wheel in own.vehicle.wheels() {
            assert_eq!(own.world.tire_step(wheel), Some(Some(expected)));
        }
    }
    for wheel in plain.vehicle.wheels() {
        assert_eq!(plain.world.tire_step(wheel), Some(None));
        let method = plain.world.wheel_disc_method(wheel);
        assert_eq!(method, Some(DiscMethod::Single));
    }
    assert_eq!(plain.world.contact_method(), Some(ContactMethod::Nsc));
    let mut given = System::new(-9.81 * Vec3::Z);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    model
        .initialize_in(&mut given, &mut train, &mut links)
        .unwrap();
    assert_eq!(given.contact_method(), Some(ContactMethod::Nsc));
}

#[test]
fn refused_options_leave_the_system_unchanged() {
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    let (mut world, mut train, mut links) = (
        System::new(-9.81 * Vec3::Z),
        Train::default(),
        Couplings::default(),
    );
    let before = format!("{world:?}{train:?}{links:?}");
    // The contact mesh of a rigid tire comes from the caller; the tires with finite elements have no wheel here.
    model.set_tire_type(TireKind::RigidMesh);
    assert!(matches!(
        model.initialize_in(&mut world, &mut train, &mut links),
        Err(ModelError::MissingFile(_))
    ));
    model.set_tire_type(TireKind::Ancf);
    assert!(matches!(
        model.initialize_in(&mut world, &mut train, &mut links),
        Err(ModelError::NoTireClass)
    ));
    model.set_tire_type(TireKind::TMeasy);
    let refused = |m: &VehicleModel, w: &mut System, t: &mut Train, l: &mut Couplings| {
        m.initialize_in(w, t, l).err()
    };
    // A shaft and a simple part do not make a powertrain of the port.
    model.set_engine_type(EngineKind::SimpleMap);
    let error = refused(&model, &mut world, &mut train, &mut links);
    assert_eq!(
        error,
        Some(ModelError::Unsupported("a shaft and a simple part"))
    );
    model.set_engine_type(EngineKind::Shafts);
    model.set_transmission_type(TransmissionKind::ManualShafts);
    // HMMWV has no manual transmission: no powertrain, as in the C++ wrapper.
    assert_eq!(model.parts().unwrap().transmission, None);
    model.set_transmission_type(TransmissionKind::AutomaticShafts);
    model.set_drive_type(DriveKind::Fwd);
    let error = refused(&model, &mut world, &mut train, &mut links);
    assert_eq!(error, Some(ModelError::NoVehicleClass));
    model.set_drive_type(DriveKind::Awd);
    model.set_steering_type(SteeringKind::PitmanArm);
    model.set_brake_type(BrakeType::Simple);
    assert_eq!(format!("{world:?}{train:?}{links:?}"), before);
    let car = model
        .initialize_in(&mut world, &mut train, &mut links)
        .unwrap();
    assert_eq!(car.car.wheels.len(), 4);
    assert!(car.power.is_some());
}

/// The simple-map powertrain, the initial wheel speeds and the brake locking,
/// which tests/models_man_wrapper.rs replays against compiled wrappers, on the
/// HMMWV.
#[test]
fn powertrain_wheel_speed_and_locking_options_reach_the_vehicle() {
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    model.set_engine_type(EngineKind::SimpleMap);
    model.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    assert!(model.set_init_wheel_ang_vel([1., 2., 3., 4.]));
    let mut full = DriverCommands::default();
    assert!(full.set_braking(1.));
    let locked = |model: &VehicleModel| {
        let mut m = model.initialize().unwrap();
        assert!(m.vehicle.power.is_none() && m.vehicle.simple_powertrain().is_some());
        let omegas = m.vehicle.spindle_omegas(&m.train).unwrap();
        assert_eq!(omegas, [-1., -2., -3., -4.]);
        for _ in 0..2 {
            m.synchronize(&full).unwrap();
        }
        let ids: Vec<usize> = m.vehicle.hub_brake_ids().map(Option::unwrap).collect();
        ids.iter()
            .filter(|&&id| brake_state(&m.world, id).unwrap().locked)
            .count()
    };
    assert_eq!(locked(&model), 0);
    model.enable_brake_locking(true);
    assert_eq!(locked(&model), 4);
}

#[test]
fn options_reach_the_vehicle() {
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_tire_type(TireKind::Pac02);
    model.set_chassis_fixed(true);
    assert!(model.set_init_fwd_vel(3.));
    assert!(model.set_aerodynamic_drag(0.5, 5., 1.2));
    let mut m = model.initialize().unwrap();
    assert!(m.world.body(m.chassis_body()).unwrap().fixed);
    let frame = m.ref_frame().unwrap();
    assert_eq!(frame.frame.position, Vec3::new(0., 0., 1.));
    assert!((frame.velocity.x - 3.).abs() < 1e-12);
    assert!(m.lock_axle_differential(Some(1), true).is_some());
    assert!(m.lock_axle_differential(None, false).is_some());
    assert!(m.lock_central_differential(Some(0), true).is_some());
    // The fixed chassis keeps its place through a step.
    m.synchronize(&DriverCommands::default()).unwrap();
    m.advance(TIME_STEP).unwrap();
    assert_eq!(m.ref_frame().unwrap().frame.position, Vec3::new(0., 0., 1.));
}

/// The wrapper's own system is configured as ChVehicle configures it: a
/// contact recovery speed of 0.6 m/s (ChSystemNSC default) and the
/// Barzilai-Borwein solver with 150 iterations.
#[test]
fn own_system_is_configured_as_chvehicle() {
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    let m = model.initialize().unwrap();
    assert_eq!(m.world.max_penetration_recovery_speed(), Some(0.6));
    assert_eq!(m.world.bb_contact_settings().max_iterations, 150);
}

/// The tires of the left wheels (front left, rear left) are mounted as left
/// tires and those of the right wheels as right tires: the handling model
/// of each wheel equals the model of a single wheel fitted on that side.
#[test]
fn tires_are_mounted_on_their_side() {
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_tire_type(TireKind::Pac02);
    let m = model.initialize().unwrap();
    let text = vehicle_models::json("HMMWV_Pac02Tire").unwrap();
    let tir = |file: &str| vehicle_models::tir(file).map(str::to_owned);
    let single = |side| {
        let mut world = System::new(-9.81 * Vec3::Z);
        let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
        let tire = HandlingModel::from_json_with(&text, false, tir).unwrap();
        let rim = WheelSpec {
            mass: 1.,
            inertia: Vec3::new(1., 1., 1.),
            radius: 0.,
            width: 0.,
        };
        let wheel = world.add_handling_wheel(id, rim, 0., tire, side).unwrap();
        world.handling_model(wheel).unwrap().clone()
    };
    let (left, right) = (single(Side::Left), single(Side::Right));
    assert_ne!(
        left, right,
        "the Pac02 tire must differ by side for this test"
    );
    let wheels = &m.vehicle.car.wheels;
    for (i, &wheel) in wheels.iter().enumerate() {
        let expected = if i % 2 == 0 { &left } else { &right };
        assert_eq!(m.world.handling_model(wheel), Some(expected), "wheel {i}");
    }
}

/// `SetAerodynamicDrag` reaches the chassis: at 20 m/s the drag slows the
/// free vehicle in one step more than the same vehicle without drag.
#[test]
fn aerodynamic_drag_slows_the_vehicle() {
    let speed_after_step = |drag: bool| {
        let mut model = VehicleModel::new("HMMWV_Full").unwrap();
        model.set_tire_type(TireKind::TMeasy);
        assert!(model.set_init_fwd_vel(20.));
        if drag {
            assert!(model.set_aerodynamic_drag(0.5, 5., 1.2));
        }
        let mut m = model.initialize().unwrap();
        m.synchronize(&DriverCommands::default()).unwrap();
        m.advance(TIME_STEP).unwrap();
        m.ref_frame().unwrap().velocity.x
    };
    let (with, without) = (speed_after_step(true), speed_after_step(false));
    // ½ cd A rho v² = 600 N on 2.5 t for 1 ms: about 2.4e-4 m/s.
    assert!(without - with > 1e-4, "{with} {without}");
}

/// `LockAxleDifferential` and `LockCentralDifferential` engage (modulation
/// 1) and release (0) the locking clutches of the driveline.
#[test]
fn differential_locks_reach_the_clutches() {
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    let mut m = model.initialize().unwrap();
    let modulation = |m: &ModelVehicle, clutches: &[usize]| -> Vec<f64> {
        clutches
            .iter()
            .map(|&c| m.train.clutch_state(c).unwrap().modulation)
            .collect()
    };
    // The center locks precede the axle locks, one per carrier, front first.
    let line = &m.vehicle.car.line;
    let first = line.differentials.len() - line.carriers.len();
    let central = line.locks[..first].to_vec();
    let rear = vec![line.locks[first + 1]];
    assert!(!central.is_empty() && !rear.is_empty());
    m.lock_central_differential(Some(0), true).unwrap();
    assert!(modulation(&m, &central).iter().all(|&x| x == 1.));
    m.lock_central_differential(Some(0), false).unwrap();
    assert!(modulation(&m, &central).iter().all(|&x| x == 0.));
    m.lock_axle_differential(Some(1), true).unwrap();
    assert!(modulation(&m, &rear).iter().all(|&x| x == 1.));
    m.lock_axle_differential(None, false).unwrap();
    assert!(modulation(&m, &rear).iter().all(|&x| x == 0.));
}

/// UseTierodBodies changes the vehicle class of HMMWV_Full (models_cars3_vehicles.rs compares both with the compiled
/// ones): four tie rod bodies with a spherical and a universal joint each in place of four distance constraints.
#[test]
fn tierod_bodies_replace_the_distance_constraints() {
    let mut model = VehicleModel::new("HMMWV_Full").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    let plain = model.initialize().unwrap();
    assert!(model.use_tierod_bodies(true));
    assert_eq!(model.parts().unwrap().vehicle, "HMMWV_VehicleFull_Tierods");
    let rods = model.initialize().unwrap();
    assert_eq!(rods.world.bodies().len(), plain.world.bodies().len() + 4);
    // 6 kg each (HMMWV_DoubleWishbone.cpp:44,51).
    let mass =
        |m: &chrono_rs::vehicle_models::wrapper::ModelVehicle| m.vehicle.mass(&m.world).unwrap();
    assert!((mass(&rods) - mass(&plain) - 24.).abs() < 1e-9);
    model.set_drive_type(DriveKind::Rwd);
    model.set_brake_type(BrakeType::Shafts);
    model.set_steering_type(SteeringKind::RackPinion);
    let class = model.parts().unwrap().vehicle;
    assert_eq!(class, "HMMWV_VehicleFull_RWD_Shafts_RackPinion_Tierods");
    assert!(model.use_tierod_bodies(false));
    let class = model.parts().unwrap().vehicle;
    assert_eq!(class, "HMMWV_VehicleFull_RWD_Shafts_RackPinion");
    for name in ["HMMWV_Reduced", "Sedan"] {
        let mut other = VehicleModel::new(name).unwrap();
        let before = other;
        assert!(!other.use_tierod_bodies(true) && other == before, "{name}");
    }
}

/// The compiled HMMWV_Full with PITMAN_ARM_SHAFTS, sprung by default and
/// then rigid. A fixed chassis isolates the column from road contacts.
#[test]
fn steering_column() {
    use chrono_rs::wheeled::Steering;
    let mut other = VehicleModel::new("HMMWV_Reduced").unwrap();
    assert!(!other.set_rigid_steering_column(true));
    let mut plain = VehicleModel::new("HMMWV_Full").unwrap();
    plain.set_tire_type(TireKind::TMeasy);
    assert!(plain.set_rigid_steering_column(true));
    assert!(matches!(
        plain.initialize().unwrap().vehicle.car.steering,
        Steering::Pitman(_)
    ));
    for (legacy, table) in [
        (false, include_str!("models-wrapper-column.csv")),
        (true, include_str!("models-wrapper-column-legacy.csv")),
    ] {
        for rigid in [false, true] {
            let mut model = VehicleModel::new("HMMWV_Full").unwrap();
            model.set_compiled_quirks(legacy);
            model.set_tire_type(TireKind::TMeasy);
            model.set_chassis_fixed(true);
            model.set_steering_type(SteeringKind::PitmanArmShafts);
            if rigid {
                assert!(model.set_rigid_steering_column(true));
            }
            assert!(model.set_init_position(Frame::new(Vec3::new(0., 0., 1.), Quat::IDENTITY)));
            let mut m = model.initialize().unwrap();
            let mut settings = m.world.bb_contact_settings();
            m.world
                .set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
                    revolute_spherical_jacobian: true,
                    ..Default::default()
                });
            settings.max_iterations = 2000;
            assert!(m.world.set_bb_contact_settings(settings));
            let Steering::Column(p) = m.vehicle.car.steering else {
                panic!()
            };
            assert_eq!(
                m.vehicle
                    .car
                    .steering
                    .constraint_violations(&m.world)
                    .unwrap()
                    .len(),
                3
            );
            let rows = table.lines().skip(if rigid { 6 } else { 0 }).take(6);
            let mut count = 0;
            for line in rows {
                let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
                count += 1;
                assert_eq!(r[0], f64::from(u8::from(rigid)));
                assert_eq!(r[1], f64::from(count));
                let mut d = DriverCommands::default();
                assert!(d.set_steering(r[1] * 1e-4));
                m.synchronize(&d).unwrap();
                m.advance(1e-3).unwrap();
                let command = m.train.driven_motor_state(p.motor).unwrap().command[0];
                assert!((command - r[2]).abs() < 1e-14);
                for (i, id) in p.shafts.iter().enumerate() {
                    let s = &m.train.shafts[*id];
                    assert!(
                        (s.angle - r[3 + i]).abs() < 5e-8,
                        "angle {rigid} {count} {i}"
                    );
                    assert!(
                        (s.speed - r[7 + i]).abs() < 5e-5,
                        "speed {rigid} {count} {i}"
                    );
                }
            }
            assert_eq!(count, 6);
        }
    }
}

/// HMMWV::SetTireContactSurfaceType and the four initialized FEA tires, before Advance.
#[test]
fn hmmwv_deformable_surfaces() {
    use chrono_rs::tire_fea::links::{ContactSettings, ContactSurface, ContactSurfaceType};
    let rows: Vec<Vec<f64>> = include_str!("models-hmmwv-surfaces.csv")
        .lines()
        .map(|line| line.split(',').map(|n| n.parse().unwrap()).collect())
        .collect();
    // For each tire and surface the generator runs Full then Reduced.
    assert_eq!(rows.len(), 3 * 3 * 2 * 4);
    for (case, group) in rows.as_chunks::<4>().0.iter().enumerate() {
        let key = [
            (case % 2) as f64,
            (case / 6) as f64,
            (case / 2 % 3) as f64 - 1.,
        ];
        for row in group {
            assert_eq!(row.len(), 14);
            assert_eq!(row[..3], key);
        }
        let first = &group[0];
        let name = if first[0] == 0. {
            "HMMWV_Full"
        } else {
            "HMMWV_Reduced"
        };
        let mut model = VehicleModel::new(name).unwrap();
        model.set_tire_type(
            [TireKind::Ancf, TireKind::Ancf4Lumped, TireKind::Reissner][first[1] as usize],
        );
        model.set_contact_method(ContactMethod::Smc);
        if first[2] >= 0. {
            let surface = if first[2] == 0. {
                ContactSurfaceType::NodeCloud
            } else {
                ContactSurfaceType::TriangleMesh
            };
            assert!(model.set_tire_contact_surface_type(ContactSettings {
                surface,
                size: 0.006,
                family: 7
            }));
        }
        for (size, family) in [(-0.01, 5), (f64::NAN, 13), (0.01, 15), (0.01, 16)] {
            assert!(!model.set_tire_contact_surface_type(ContactSettings {
                size,
                family,
                ..Default::default()
            }));
        }
        let tires = model.initialize_deformable_tires(&|_| None).unwrap();
        for (i, (tire, row)) in tires.iter().zip(group).enumerate() {
            let a = &tire.assembly;
            let mesh = &a.mesh;
            let (kind, size, count) = match a.contact.as_ref().unwrap() {
                ContactSurface::Nodes(r) => (0., *r, mesh.nodes.len()),
                ContactSurface::Faces(f, r) => (1., *r, f.len()),
            };
            assert_eq!(
                &row[3..11],
                &[
                    i as f64,
                    kind,
                    size,
                    tire.contact.family as f64,
                    mesh.nodes.len() as f64,
                    mesh.elements.len() as f64,
                    a.rim.len() as f64,
                    count as f64
                ]
            );
            let p = mesh.nodes[0].position;
            for (x, expected) in [p.x, p.y, p.z].into_iter().zip(&row[11..]) {
                assert!(
                    (x - expected).abs() < 1e-12,
                    "{name} wheel {i}: {x} != {expected}"
                );
            }
        }
    }
    let mut model = VehicleModel::new("HMMWV_Reduced").unwrap();
    model.set_tire_type(TireKind::Ancf4Lumped);
    model.set_contact_method(ContactMethod::Smc);
    for family in [0, 14] {
        assert!(model.set_tire_contact_surface_type(ContactSettings {
            family,
            ..Default::default()
        }));
        let tires = model.initialize_deformable_tires(&|_| None).unwrap();
        assert!(tires.iter().all(|tire| tire.contact.family == family));
    }
    let mut other = VehicleModel::new("FEDA").unwrap();
    assert!(!other.set_tire_contact_surface_type(Default::default()));
    assert!(other.initialize_deformable_tires(&|_| None).is_err());
    let mut non_smc = VehicleModel::new("HMMWV_Full").unwrap();
    non_smc.set_tire_type(TireKind::Ancf);
    assert!(non_smc.initialize_deformable_tires(&|_| None).is_err());
}

#[test]
fn hmmwv_lumped_tires_validate_configuration() {
    use chrono_rs::tire_fea::links::{ContactSettings, ContactSurfaceType};
    let mut model = VehicleModel::new("HMMWV_Reduced").unwrap();
    model.set_tire_type(TireKind::Ancf4Lumped);
    model.set_compiled_quirks(true);
    let ground = |height| (Vec3::new(-1., 0., height), Vec3::new(10., 10., 0.2));
    let resolution = [5, 1, 1, 2];
    assert!(model
        .initialize_lumped_tires(&|_| None, resolution, ground(0.))
        .is_err());
    model.set_contact_method(ContactMethod::Smc);
    for invalid in [
        ground(f64::NAN),
        (Vec3::ZERO, Vec3::new(1., 1., 0.)),
        (Vec3::ZERO, Vec3::new(-1., 1., 1.)),
    ] {
        assert!(model
            .initialize_lumped_tires(&|_| None, resolution, invalid)
            .is_err());
    }
    // Excluding the default family must not bypass validation of a box
    // whose thickness underflows in the collision representation.
    let original = model;
    assert!(model.set_tire_ground_exclusion(Some(13)));
    assert!(model
        .initialize_lumped_tires(
            &|_| None,
            resolution,
            (Vec3::ZERO, Vec3::new(1., 1., f64::MIN_POSITIVE))
        )
        .is_err());
    assert!(model.set_tire_ground_exclusion(None));
    assert_eq!(model, original);
    for divisions in [[40, 1, 2, 2], [usize::MAX, 1, 1, 2], [5, 0, 1, 2]] {
        assert!(model
            .initialize_lumped_tires(&|_| None, divisions, ground(0.))
            .is_err());
    }
    assert!(model.set_tire_contact_surface_type(ContactSettings {
        surface: ContactSurfaceType::TriangleMesh,
        size: 0.,
        ..Default::default()
    }));
    assert!(model
        .initialize_lumped_tires(&|_| None, resolution, ground(0.))
        .is_err());
    let mut full = VehicleModel::new("HMMWV_Full").unwrap();
    full.set_tire_type(TireKind::Ancf4Lumped);
    full.set_contact_method(ContactMethod::Smc);
    let (m, _) = full
        .initialize_lumped_tires(&|_| None, resolution, ground(-0.1))
        .unwrap();
    assert!(!m.world.compiled_quirks().revolute_spherical_jacobian);
    full.set_tire_type(TireKind::Ancf);
    assert!(!full.set_tire_contact_surface_type(ContactSettings {
        family: 15,
        ..Default::default()
    }));
    assert!(full
        .initialize_lumped_tires(&|_| None, resolution, ground(0.))
        .is_err());
    assert!(full
        .initialize_ancf4_tires(&|_| None, [90, 2, 4, 6], ground(0.))
        .is_err());
    assert!(full
        .initialize_reissner_tires(&|_| None, resolution, ground(0.))
        .is_err());
    full.set_tire_type(TireKind::Reissner);
    assert!(full
        .initialize_reissner_tires(&|_| None, [90, 2, 4, 6], ground(0.))
        .is_err());
    assert!(full
        .initialize_ancf4_tires(&|_| None, resolution, ground(0.))
        .is_err());
}

#[test]
fn hmmwv_ancf4_tires_match_cpp() {
    coupled_shell_replay(false);
}

#[test]
fn hmmwv_reissner_tires_match_cpp() {
    coupled_shell_replay(true);
}

fn coupled_shell_replay(reissner: bool) {
    use chrono_rs::tire_fea::links::ContactSurfaceType::{NodeCloud, TriangleMesh};
    let cases = [
        (TireKind::Ancf4Lumped, [5, 1, 1, 2]),
        (TireKind::Ancf4Lumped, [10, 1, 2, 2]),
        (TireKind::Ancf, [5, 1, 1, 1]),
        (TireKind::Reissner, [5, 1, 1, 1]),
    ];
    let rows: Vec<Vec<f64>> = include_str!("models-hmmwv-coupled.csv")
        .lines()
        .map(|r| r.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 64 * cases.len());
    for ((tire, resolution), grid) in cases.into_iter().zip(rows.as_chunks::<64>().0) {
        if (tire == TireKind::Reissner) != reissner {
            continue;
        }
        for (surface, pair) in [NodeCloud, TriangleMesh]
            .into_iter()
            .zip(grid.as_chunks::<32>().0)
        {
            for (name, block) in ["HMMWV_Reduced", "HMMWV_Full"]
                .into_iter()
                .zip(pair.as_chunks::<16>().0)
            {
                check_shell_model(name, tire, resolution, surface, block, false);
                // Replay one small grid for each API with a raised, filtered box.
                if resolution[0] == 5
                    && ((surface == NodeCloud
                        && tire == TireKind::Ancf4Lumped
                        && name == "HMMWV_Reduced")
                        || (surface == TriangleMesh
                            && tire != TireKind::Ancf4Lumped
                            && name == "HMMWV_Full"))
                {
                    check_shell_model(name, tire, resolution, surface, block, true);
                }
            }
        }
    }
}

fn check_shell_model(
    name: &str,
    tire: TireKind,
    resolution: [usize; 4],
    surface: chrono_rs::tire_fea::links::ContactSurfaceType,
    rows: &[Vec<f64>],
    filtered: bool,
) {
    use chrono_rs::tire_fea::links::ContactSettings;
    let [circ, bead, side, tread] = resolution;
    let elements = 2 * circ * (bead + side + tread);
    let nodes = elements + circ;
    let mut model = VehicleModel::new(name).unwrap();
    model.set_tire_type(tire);
    model.set_compiled_quirks(true);
    model.set_contact_method(ContactMethod::Smc);
    let ground = |height| (Vec3::new(-1., 0., height), Vec3::new(10., 10., 0.2));
    assert!(model.set_tire_contact_surface_type(ContactSettings {
        family: 7,
        surface,
        ..Default::default()
    }));
    let mut free = [[0.; 2]; 8];
    for (hit, mut z) in [-0.1, 0.45].into_iter().enumerate() {
        if filtered {
            z = 0.45;
            assert!(model.set_tire_ground_exclusion(Some(if hit == 0 { 7 } else { 0 })));
            assert!(!model.set_tire_ground_exclusion(Some(15)));
        }
        let (mut m, tires) = match tire {
            TireKind::Ancf4Lumped => {
                model.initialize_lumped_tires(&|_| None, resolution, ground(z))
            }
            TireKind::Ancf => model.initialize_ancf4_tires(&|_| None, resolution, ground(z)),
            TireKind::Reissner => model.initialize_reissner_tires(&|_| None, resolution, ground(z)),
            _ => unreachable!(),
        }
        .unwrap();
        // Each tire has two rings of rim nodes. Reissner fixes each frame
        // with a single mate, while ANCF uses separate point and slope links.
        let links = if tire == TireKind::Reissner { 1 } else { 2 };
        assert_eq!(m.world.mesh_link_count(), 4 * 2 * circ * links);
        assert_eq!(
            m.world.compiled_quirks().revolute_spherical_jacobian,
            name == "HMMWV_Full"
        );
        for step in 0..2 {
            m.synchronize(&DriverCommands::default()).unwrap();
            m.advance(1e-5).unwrap();
            let count: usize = tires
                .iter()
                .map(|t| m.world.mesh(t.mesh).unwrap().contacts().len())
                .sum();
            let fz: f64 = tires
                .iter()
                .map(|t| {
                    m.world
                        .mesh(t.mesh)
                        .unwrap()
                        .contact_force(t.ground_node)
                        .unwrap()
                        .0[2]
                })
                .sum();
            for (i, t) in tires.iter().enumerate() {
                let index = 4 * step + i;
                let row = &rows[hit * 8 + index];
                assert_eq!(row.len(), 21);
                let mesh = m.world.mesh(t.mesh).unwrap();
                assert_eq!((t.ground_node, mesh.element_count()), (nodes, elements));
                assert_eq!(mesh.contact_surface_count(), 1);
                if surface == chrono_rs::tire_fea::links::ContactSurfaceType::TriangleMesh {
                    let faces = mesh.contact_triangles(0).unwrap();
                    assert_eq!(faces.len(), 2 * elements);
                    assert!(mesh
                        .contacts()
                        .iter()
                        .all(|c| c.cloud == 0 && c.node < faces.len()));
                } else {
                    assert_eq!(mesh.contact_surface(0).unwrap().0.len(), nodes);
                }
                let (lowest, actual) = shell_state(&m, t, i, fz);
                assert_eq!(
                    &row[..5],
                    &[
                        hit as f64,
                        (step + 1) as f64,
                        i as f64,
                        lowest as f64,
                        count as f64
                    ]
                );
                for (j, x) in actual.into_iter().enumerate() {
                    let bound = match j {
                        0 => 1e-3,
                        1..=3 | 10..=12 => 1e-10,
                        _ => 1e-7,
                    };
                    assert!(
                        (x - row[5 + j]).abs() < bound,
                        "{name} {tire:?} {surface:?} {resolution:?} hit={hit} step={step} wheel={i} field={j}: {x} vs {}",
                        row[5 + j]
                    );
                }
                // A detached mesh cannot change the spindle when the ground is raised.
                for (j, col) in [11, 14].into_iter().enumerate() {
                    let error = actual[col - 5] - row[col];
                    if hit == 0 {
                        free[index][j] = error;
                    } else {
                        assert!((error - free[index][j]).abs() < 1e-8);
                    }
                }
            }
        }
    }
}

#[test]
fn hmmwv_stock_contacts() {
    use chrono_rs::tire_fea::links::{ContactSettings, ContactSurfaceType};
    let rows = include_str!("models-hmmwv-stock.csv");
    assert_eq!(rows.lines().count(), 24);
    for (index, line) in rows.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let [class, full, triangles, raised] = [index / 8, index / 4 % 2, index / 2 % 2, index % 2];
        assert_eq!(row.len(), 8);
        assert_eq!(row[..4], [class, full, triangles, raised].map(|i| i as f64));
        let mut model = VehicleModel::new(["HMMWV_Reduced", "HMMWV_Full"][full]).unwrap();
        model.set_tire_type([TireKind::Ancf4Lumped, TireKind::Ancf, TireKind::Reissner][class]);
        model.set_contact_method(ContactMethod::Smc);
        model.set_compiled_quirks(true);
        assert!(model.set_tire_contact_surface_type(ContactSettings {
            family: 7,
            surface: [
                ContactSurfaceType::NodeCloud,
                ContactSurfaceType::TriangleMesh
            ][triangles],
            ..Default::default()
        }));
        let ground = (
            Vec3::new(-1., 0., [-0.1, 0.45][raised]),
            Vec3::new(10., 10., 0.2),
        );
        let result = model.initial_tire_contacts(&|_| None, ground).unwrap();
        assert!(result.iter().all(|t| (t.contacts > 0) == (raised == 1)));
        assert_eq!(
            result.iter().map(|t| t.contacts).sum::<usize>() as f64,
            row[4]
        );
        for axis in 0..3 {
            let total = result.iter().map(|t| t.ground_force[axis]).sum::<f64>();
            assert!(
                (total - row[5 + axis]).abs() < 1e-3,
                "case {index} axis {axis}: {total} vs {}",
                row[5 + axis]
            );
        }
        if index == 1 {
            assert!(model.set_tire_ground_exclusion(Some(7)));
            let filtered = model.initial_tire_contacts(&|_| None, ground).unwrap();
            assert!(filtered
                .iter()
                .all(|t| t.contacts == 0 && t.ground_force == [0.; 3]));
            assert!(model
                .initial_tire_contacts(&|_| None, (ground.0, Vec3::ZERO))
                .is_err());
        }
    }
}

fn shell_state(
    m: &ModelVehicle,
    t: &chrono_rs::vehicle_models::wrapper::CoupledTire,
    i: usize,
    fz: f64,
) -> (usize, [f64; 16]) {
    let mesh = m.world.mesh(t.mesh).unwrap();
    let nodes = t.ground_node;
    let lowest = (0..nodes)
        .min_by(|&a, &b| mesh.node(a).unwrap().0[2].total_cmp(&mesh.node(b).unwrap().0[2]))
        .unwrap();
    let hub = m
        .vehicle
        .spindle(
            &m.world,
            i / 2,
            if i.is_multiple_of(2) {
                Side::Left
            } else {
                Side::Right
            },
        )
        .unwrap();
    let p = hub.frame.position;
    let v = hub.velocity;
    let rim = mesh.node(0).unwrap().1;
    let (point, speed) = mesh.node(lowest).unwrap();
    let actual = [
        fz, p.x, p.y, p.z, v.x, v.y, v.z, rim[0], rim[1], rim[2], point[0], point[1], point[2],
        speed[0], speed[1], speed[2],
    ];

    (lowest, actual)
}

#[test]
fn hmmwv_stock_front_axle() {
    use chrono_rs::tire_fea::links::ContactSettings;
    let mut model = VehicleModel::new("HMMWV_Reduced").unwrap();
    model.set_contact_method(ContactMethod::Smc);
    model.set_tire_type(TireKind::Ancf4Lumped);
    model.set_compiled_quirks(true);
    assert!(model.set_tire_contact_surface_type(ContactSettings {
        family: 7,
        ..Default::default()
    }));
    let stock = [40, 1, 2, 2];
    let coarse = [5, 1, 1, 2];
    let build = |pair| {
        model.initialize_lumped_tires_by_axle(
            &|_| None,
            pair,
            (Vec3::new(-1., 0., 0.45), Vec3::new(10., 10., 0.2)),
        )
    };
    assert!(build([stock, stock]).is_err());
    assert!(build([coarse, [usize::MAX, 1, 1, 2]]).is_err());
    let (m, tires) = build([stock, coarse]).unwrap();
    assert_eq!(m.world.mesh_link_count(), 360);
    compare_lumped_steps(
        m,
        tires,
        (45, 40),
        1,
        include_str!("models-hmmwv-axles.csv"),
    );
}

#[test]
fn hmmwv_stock_lumped_step() {
    stock_lumped_step(
        "HMMWV_Reduced",
        Surface::NodeCloud,
        include_str!("models-hmmwv-stock-step.csv"),
    );
}

#[test]
fn hmmwv_full_stock_lumped_step() {
    stock_lumped_step(
        "HMMWV_Full",
        Surface::NodeCloud,
        include_str!("models-hmmwv-full-stock-step.csv"),
    );
}

#[test]
fn hmmwv_stock_triangles() {
    stock_lumped_step(
        "HMMWV_Reduced",
        Surface::TriangleMesh,
        include_str!("models-hmmwv-stock-triangles.csv"),
    );
}

#[test]
fn hmmwv_full_stock_triangles() {
    stock_lumped_step(
        "HMMWV_Full",
        Surface::TriangleMesh,
        include_str!("models-hmmwv-full-stock-triangles.csv"),
    );
}

fn stock_lumped_step(name: &str, surface: Surface, rows: &str) {
    use chrono_rs::{fea::step::Mesh, tire_fea::links::ContactSettings};
    let mut model = VehicleModel::new(name).unwrap();
    model.set_contact_method(ContactMethod::Smc);
    model.set_tire_type(TireKind::Ancf4Lumped);
    model.set_compiled_quirks(true);
    let install = |model: &VehicleModel| {
        model.initialize_stock_lumped_tires(
            &|_| None,
            (Vec3::new(-1., 0., 0.45), Vec3::new(10., 10., 0.2)),
        )
    };
    assert!(model.set_tire_contact_surface_type(ContactSettings {
        surface,
        family: 7,
        size: 0.
    }));
    assert!(install(&model).is_err());
    assert!(model.set_tire_contact_surface_type(ContactSettings {
        surface,
        family: 7,
        ..Default::default()
    }));
    let (mut m, tires) = install(&model).unwrap();
    assert!(m
        .world
        .add_mesh(Mesh::new_mixed([0.; 3]).unwrap())
        .is_none());
    assert!(m.world.mesh_mut(0).is_none());
    assert!(m.world.add_mesh_node_link((0, 0), (1, 0)).is_none());
    assert!(m.world.checkpoint().is_none());
    assert!(m.world.save_checkpoint().is_err());
    assert_eq!((m.world.mesh_count(), m.world.mesh_link_count()), (4, 640));
    compare_lumped_steps(m, tires, (440, 400), 2, rows);
}

fn compare_lumped_steps(
    mut m: ModelVehicle,
    tires: [chrono_rs::vehicle_models::wrapper::CoupledTire; 4],
    rear: (usize, usize),
    steps: usize,
    rows: &str,
) {
    let rows: Vec<_> = rows.lines().collect();
    assert_eq!(rows.len(), 4 * steps);
    for (step, lines) in rows.as_chunks::<4>().0.iter().enumerate() {
        m.synchronize(&DriverCommands::default()).unwrap();
        m.advance(1e-5).unwrap();
        let count: usize = tires
            .iter()
            .map(|t| m.world.mesh(t.mesh).unwrap().contacts().len())
            .sum();
        let fz: f64 = tires
            .iter()
            .map(|t| {
                m.world
                    .mesh(t.mesh)
                    .unwrap()
                    .contact_force(t.ground_node)
                    .unwrap()
                    .0[2]
            })
            .sum();
        for (i, (t, line)) in tires.iter().zip(lines).enumerate() {
            let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
            assert_eq!(row.len(), 21);
            assert_eq!(
                (t.ground_node, m.world.mesh(t.mesh).unwrap().element_count()),
                [(440, 400), rear][i / 2]
            );
            let (lowest, actual) = shell_state(&m, t, i, fz);
            assert_eq!(
                row[..5],
                [1., (step + 1) as f64, i as f64, lowest as f64, count as f64]
            );
            for (j, x) in actual.into_iter().enumerate() {
                let bound = match j {
                    0 => 1e-3,
                    1..=3 | 10..=12 => 1e-10,
                    _ => 1e-7,
                };
                assert!(
                    (x - row[5 + j]).abs() < bound,
                    "stock step={step} wheel={i} field={j}: {x} vs {}",
                    row[5 + j]
                );
            }
        }
    }
}
