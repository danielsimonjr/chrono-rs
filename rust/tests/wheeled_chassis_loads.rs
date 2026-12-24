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
//! Tolerances, declared before the comparison, by column after variant, step
//! and time: x, y, z (m), speed (m/s), yaw rate (rad/s), spindle omegas FL FR
//! RL RR (rad/s): 5e-3, 0.01, 5e-4, 0.012, 6e-3, 0.15 each (measured, native
//! or Wasm, with the plane-row Jacobian of the compiled ChLinkRevoluteSpherical
//! on the Pitman idler: 4.5e-4, 3.0e-4, 5.0e-5, 1.8e-3, 1.0e-3, 0.052; 2.3e-3,
//! 4.5e-3, 1.8e-4, 5.5e-3, 2.9e-3, 0.074 with the exact Jacobian). The gear
//! stays first in both builds.
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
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
const TOLERANCE: [f64; 9] = [5e-3, 0.01, 5e-4, 0.012, 6e-3, 0.15, 0.15, 0.15, 0.15];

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
    // The Pitman idler takes the plane-row Jacobian of the compiled ChLinkRevoluteSpherical (see wheeled_sync.rs).
    let idlers = world
        .joints
        .iter_mut()
        .map(|j| j.set_compiled_jacobian(true))
        .filter(|&on| on)
        .count();
    assert_eq!(idlers, 1);
    (world, train, links, car)
}

/// The load of the compiled ExternalForceTorque at time `t`.
fn given(t: f64) -> ChassisLoad {
    ChassisLoad {
        force: Vec3::new(0., 6000. * (2. * PI * t).sin(), -500. * t),
        point: Vec3::new(1., 0., 0.3),
        torque: Vec3::new(0., 0., 400. * (PI * t).cos()),
    }
}

fn run(variant: usize) -> Vec<Vec<f64>> {
    let (mut world, mut train, mut links, mut car) = scene();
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
    let rust: Vec<Vec<f64>> = [run(0), run(1), run(2)].concat();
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
/// the reference frame. The iterative solver is not exactly invariant under
/// the turn: without a load the two runs already differ (measured 3.0e-5 m
/// in position, 2.9e-4 m/s in velocity, 1.6e-4 rad/s in angular velocity after 0.3
/// s). The bound is twice the spread without a load in each quantity; a
/// load point taken in world axes instead of COM axes departs by 2.2e-3 m,
/// 8.1e-3 m/s and 0.086 rad/s.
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
    for k in 0..3 {
        assert!(
            loaded[k] <= 2. * free[k].max(1e-9),
            "{loaded:?} vs {free:?}"
        );
    }
}
