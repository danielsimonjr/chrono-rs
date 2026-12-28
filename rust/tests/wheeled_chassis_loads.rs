//! `WheeledVehicle::set_aerodynamic_drag`, `add_external_load` and
//! `set_external_load` (ChChassis::SetAerodynamicDrag and
//! AddExternalForceTorque) on the JSON HMMWV of wheeled_sync.rs, against the
//! compiled vehicle (src/tests/rust/wheeled-chassis-loads.sh,
//! wheeled-chassis-loads.csv): 1.7 s in steps of 1 ms with throttle 0.5, in first gear.
//! Variant 0 adds an exaggerated drag (Cd 60, area 5 m², air density 1.2
//! kg/m³); variant 1 adds that drag twice and a load that the caller updates
//! before each synchronization with the values of the compiled
//! ExternalForceTorque: in the chassis COM frame, the force (0, 6000 sin 2πt,
//! -500 t) N at (1, 0, 0.3) m and the torque (0, 0, 400 cos πt) N·m; variant 2
//! has no load.
//!
//! Only the CSV comparison loads the compiled revolute-spherical plane
//! row and the brake, powertrain and chassis load lags. Tire forces are
//! lagged throughout. With these lags the plane row lowers the largest
//! native position error from 4.74 mm to 0.035 mm. The gear stays first.
//! TOLERANCE covers x, y, z, speed, yaw rate and spindle speeds FL FR RL RR.
//! See wheeled-jacobian.md for the paired Rust and Wasm measurements.
#[path = "support/pitman.rs"]
mod pitman;

use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, CompiledQuirks, System},
    powertrain::ShaftPowertrainSpec,
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::TMeasyTire,
    wheeled::{ChassisLoad, VehicleSpec, WheeledVehicle, MAX_CHASSIS_LOADS},
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn data(path: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/hmmwv/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

const PARTS: [&str; 8] = [
    "chassis/HMMWV_Chassis",
    "steering/HMMWV_PitmanArm",
    "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline4WD",
];

/// Tolerance of each CSV column after variant, step and time.
const TOLERANCE: [f64; 9] = [
    3.25e-05, 8.04e-05, 6.43e-06, 0.00254, 0.0016, 0.0387, 0.0431, 0.0264, 0.0224,
];

fn scene() -> (System, Train, Couplings, WheeledVehicle) {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let spec = VehicleSpec::from_json(&data("vehicle/HMMWV_Vehicle_4WD"), &parts).unwrap();
    let power = ShaftPowertrainSpec::from_json(
        &data("powertrain/HMMWV_EngineShafts"),
        &data("powertrain/HMMWV_AutomaticTransmissionShafts"),
    )
    .unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 150,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = WheeledVehicle::install(
        &spec,
        Some(&power),
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        0.,
    )
    .unwrap();
    let tire = TMeasyTire::from_json(&data("tire/HMMWV_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
    (world, train, links, car)
}

/// The load of the compiled ExternalForceTorque at time `t`.
fn given(t: f64) -> ChassisLoad {
    ChassisLoad {
        force: Vec3::new(
            0.,
            6000. * chrono_rs::math::turn_sin_cos(2. * PI * t).0,
            -500. * t,
        ),
        point: Vec3::new(1., 0., 0.3),
        torque: Vec3::new(0., 0., 400. * chrono_rs::math::turn_sin_cos(PI * t).1),
    }
}

fn run(variant: usize, compiled: bool) -> Vec<Vec<f64>> {
    let (mut world, mut train, mut links, mut car) = scene();
    world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: compiled,
        ..Default::default()
    });
    car.set_powertrain_lag(true);
    car.set_brake_lag(&mut world, true).unwrap();
    car.set_load_lag(true);
    let mut external = None;
    if variant < 2 {
        car.set_aerodynamic_drag(&mut world, 60., 5., 1.2).unwrap();
    }
    if variant == 1 {
        car.set_aerodynamic_drag(&mut world, 60., 5., 1.2).unwrap();
        external = Some(
            car.add_external_load(&mut world, ChassisLoad::default())
                .unwrap(),
        );
    }
    let mut rows = Vec::new();
    let mut t = 0.;
    for i in 0..=1700 {
        if i % 20 == 0 {
            let x = car.ref_frame(&world).unwrap().frame.position;
            let rates = car.car.chassis.kinematics(&world).unwrap().rates();
            let mut r = vec![
                variant as f64,
                i as f64,
                x.x,
                x.y,
                x.z,
                car.speed(&world).unwrap(),
                rates.z,
            ];
            r.extend(car.spindle_omegas(&train).unwrap());
            r.push(f64::from(car.gear(&train).unwrap()));
            rows.push(r);
        }
        if i == 1700 {
            break;
        }
        if let Some(id) = external {
            car.set_external_load(id, given(t)).unwrap();
        }
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(0.5));
        car.synchronize(&mut world, &mut train, &d).unwrap();
        t += 1e-3;
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    rows
}

#[test]
fn chassis_loads_match_the_compiled_vehicle() {
    let cpp: Vec<Vec<f64>> = include_str!("wheeled-chassis-loads.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .map(|r: Vec<f64>| [&r[..2], &r[3..]].concat())
        .collect();
    let rust: Vec<Vec<f64>> = [run(0, true), run(1, true), run(2, true)].concat();
    if pitman::enabled() {
        for (i, label) in ["drag", "drag-load", "free"].into_iter().enumerate() {
            let expected = &cpp[i * 86..(i + 1) * 86];
            pitman::report(
                label,
                true,
                &rust[i * 86..(i + 1) * 86],
                expected,
                1,
                2,
                Some(11),
            );
            pitman::report(label, false, &run(i, false), expected, 1, 2, Some(11));
        }
    }
    assert_eq!(cpp.len(), 258);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [[0f64; 11]; 3];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[..2], c[..2]);
        assert_eq!((r[11], c[11]), (1., 1.), "first gear at {} {}", c[0], c[1]);
        for k in 2..11 {
            let w = &mut worst[c[0] as usize][k];
            *w = w.max((r[k] - c[k]).abs());
        }
    }
    eprintln!("largest errors by variant and column: {worst:?}");
    for (r, c) in rust.iter().zip(&cpp) {
        for k in 2..11 {
            let error = (r[k] - c[k]).abs();
            assert!(
                error <= TOLERANCE[k - 2],
                "column {k} at {} {}: {} vs {}",
                c[0],
                c[1],
                r[k],
                c[k]
            );
        }
    }
    // The loads move the compiled vehicle by more than the tolerances: the
    // largest departure from the run without loads, in tolerances.
    let free = &cpp[172..];
    for variant in [0, 1] {
        let excess = cpp[variant * 86..(variant + 1) * 86]
            .iter()
            .zip(free)
            .flat_map(|(a, b)| (2..11).map(move |k| (a[k] - b[k]).abs() / TOLERANCE[k - 2]))
            .fold(0., f64::max);
        eprintln!("variant {variant}: {excess:.1} tolerances from the run without loads");
        assert!(excess > 10.);
    }
}

#[test]
fn chassis_loads_refuse_bad_values_and_replace_on_each_synchronize() {
    let (mut world, mut train, _, mut car) = scene();
    let (before, state) = (format!("{world:?}"), car.clone());
    let bad = Vec3::new(f64::NAN, 0., 0.);
    assert!(car
        .set_aerodynamic_drag(&mut world, f64::INFINITY, 5., 1.2)
        .is_none());
    assert!(car
        .add_external_load(
            &mut world,
            ChassisLoad {
                point: bad,
                ..ChassisLoad::default()
            }
        )
        .is_none());
    let mut empty = System::new(-9.81 * Vec3::Z);
    assert!(car.set_aerodynamic_drag(&mut empty, 1., 1., 1.).is_none());
    assert_eq!((format!("{world:?}"), car == state), (before, true));

    let drag = car.set_aerodynamic_drag(&mut world, 60., 5., 1.2).unwrap();
    let load = car.add_external_load(&mut world, given(0.25)).unwrap();
    assert_eq!((drag, load), (0, 1));
    // Only a given load takes new values, and only finite ones.
    assert!(car.set_external_load(drag, given(0.)).is_none());
    assert!(car.set_external_load(2, given(0.)).is_none());
    assert!(car
        .set_external_load(
            load,
            ChassisLoad {
                torque: bad,
                ..given(0.)
            }
        )
        .is_none());
    car.set_external_load(load, given(0.25)).unwrap();

    // A second synchronization replaces the loads instead of adding to them,
    // as ChLoadBodyForce::SetForce does.
    let d = DriverCommands::default();
    car.synchronize(&mut world, &mut train, &d).unwrap();
    let once = format!("{world:?}");
    car.synchronize(&mut world, &mut train, &d).unwrap();
    assert_eq!(format!("{world:?}"), once);
}

/// Each drag or external load adds two system loads, as C++ adds a
/// ChLoadBodyForce and a ChLoadBodyTorque without a limit; the port stops at
/// MAX_CHASSIS_LOADS so that repeated calls stay bounded, with the world and
/// the vehicle unchanged.
#[test]
fn chassis_loads_stop_at_the_limit() {
    let (mut world, _, _, mut car) = scene();
    for i in 0..MAX_CHASSIS_LOADS {
        assert_eq!(car.set_aerodynamic_drag(&mut world, 0.5, 1., 1.2), Some(i));
    }
    let before = (world.checkpoint().unwrap(), format!("{car:?}"));
    assert!(car.set_aerodynamic_drag(&mut world, 0.5, 1., 1.2).is_none());
    assert!(car
        .add_external_load(&mut world, ChassisLoad::default())
        .is_none());
    assert!((world.checkpoint().unwrap(), format!("{car:?}")) == before);
}

/// A drag whose coefficient `½ cd area air_density` overflows gives a NaN
/// force even at rest (∞ · 0) and no call removes it, so every later step
/// would fail: it is refused with the world and the vehicle unchanged.
#[test]
fn a_drag_coefficient_that_overflows_is_refused() {
    let (mut world, _, _, mut car) = scene();
    let before = (world.checkpoint().unwrap(), format!("{car:?}"));
    assert!(car
        .set_aerodynamic_drag(&mut world, 1e308, 1e308, 1e308)
        .is_none());
    assert!(car
        .set_aerodynamic_drag(&mut world, 1e200, 1e200, 1.)
        .is_none());
    assert!((world.checkpoint().unwrap(), format!("{car:?}")) == before);
    assert_eq!(car.set_aerodynamic_drag(&mut world, -0.5, 5., 1.2), Some(0));
}

/// The external load is given in the chassis COM frame, so it turns with
/// the vehicle: the same run with the vehicle turned by 2 rad about the
/// vertical (Relocate at rest, flat terrain) gives nearly the same motion in
/// the reference frame. Neither build is exactly invariant under the turn.
/// After 0.3 s the two runs differ, without a load and with it, by 3.0e-5 and
/// 4.8e-5 m in position, 1.1e-4 and 1.5e-4 m/s in velocity and 2.1e-5 and
/// 1.6e-4 rad/s in angular velocity (150 sweeps). The compiled vehicle, turned
/// with ChVehicle::Relocate under the same load, differs by 3.0e-5 and 4.8e-5 m,
/// 1.9e-4 and 1.3e-4 m/s and 5.8e-5 and 8.3e-5 rad/s with its default solver.
/// With 1000 sweeps the loaded spreads are 4.8e-5 m, 6.0e-5 m/s and 1.14e-4 rad/s
/// compiled and 4.8e-5 m, 6.1e-5 m/s and 1.12e-4 rad/s in Rust: the load
/// raises the angular spread above twice the free one in both builds. Each
/// bound is 1.25 times the measured loaded spread; a load point taken in world
/// axes instead of COM axes departs by 2.2e-3 m, 8.1e-3 m/s and 0.086 rad/s.
#[test]
fn external_loads_turn_with_the_chassis() {
    let motion = |yaw: f64, loaded: bool| {
        let (mut world, mut train, mut links, mut car) = scene();
        car.relocate(&mut world, [0., 0.], yaw).unwrap();
        let load = ChassisLoad {
            force: Vec3::new(0., 4000., 0.),
            point: Vec3::new(1.5, 0., 0.3),
            torque: Vec3::new(0., 0., 300.),
        };
        if loaded {
            car.add_external_load(&mut world, load).unwrap();
        }
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(0.4));
        for _ in 0..300 {
            car.synchronize(&mut world, &mut train, &d).unwrap();
            car.advance(&mut world, &mut train, &mut links, 1e-3)
                .unwrap();
        }
        let m = car.ref_frame(&world).unwrap();
        let back = m.frame.rotation.conjugate();
        let start = Quat::from_axis_angle(Vec3::Z, yaw).conjugate();
        [
            start.rotate(m.frame.position),
            back.rotate(m.velocity),
            back.rotate(m.angular_velocity),
        ]
    };
    let spread = |loaded| {
        let (a, b) = (motion(0., loaded), motion(2., loaded));
        [0, 1, 2].map(|k| (a[k] - b[k]).norm())
    };
    let (free, loaded) = (spread(false), spread(true));
    eprintln!("spread without a load {free:?}, with the load {loaded:?}");
    let bounds = [6.0e-5, 1.83e-4, 2.05e-4];
    for k in 0..3 {
        assert!(loaded[k] <= bounds[k], "{loaded:?} vs {free:?}");
    }
}
