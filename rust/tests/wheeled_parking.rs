//! `WheeledVehicle::apply_parking_brake` (ChWheeledVehicle::ApplyParkingBrake)
//! against the compiled vehicle (src/tests/rust/wheeled-parking.sh,
//! wheeled-parking.csv): the JSON HMMWV of wheeled_sync.rs with the
//! HMMWV_ThreeLinkIRS rear suspension, which is not steerable, so the brake
//! locks the two rear spindles; the steerable front wishbones stay free.
//! Variant 0 drives for 1 s with throttle 0.5, brakes the rolling vehicle until
//! 1.8 s and coasts to 2.4 s; variant 1 starts parked under a tilted gravity, as
//! on a 10 % slope, and rolls back from 1.2 s. Steps of 1 ms, solver of
//! wheeled_sync.rs.
//!
//! The brake state is compared exactly. While locked, a rear spindle keeps its
//! angle on the arm: the compiled lock holds the orientation at the moment of
//! locking, not the one of the installation.
//! With lagged tire forces, selecting the compiled plane row reduces
//! peak native position error from 8.34 mm to 0.212 mm. See wheeled-jacobian.md.
//! TOLERANCE covers x, y, z (m), speed (m/s), spindle omegas FL FR RL RR
//! (rad/s), rear spindle angles L R (rad modulo 2 pi) and exact brake state.
//! In both runs the locked rear spindles hold their angle on the arm
//! within 1e-4 rad. The compiled rows move by at most 1.9e-5 rad on locking.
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
    wheeled::{Axle, VehicleSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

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
    "suspension/HMMWV_ThreeLinkIRS",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline4WD",
];

/// Tolerance of each CSV column after variant, step and time.
const TOLERANCE: [f64; 11] = [
    0.000266, 2.52e-05, 1.93e-05, 0.0022, 0.0626, 0.0174, 0.039, 0.034, 0.000417, 0.000448, 0.,
];

fn scene(gravity: Vec3) -> (System, Train, Couplings, WheeledVehicle) {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let file = data("vehicle/HMMWV_Vehicle_4WD").replace(
        "hmmwv/suspension/HMMWV_DoubleWishboneRear.json",
        "hmmwv/suspension/HMMWV_ThreeLinkIRS.json",
    );
    let spec = VehicleSpec::from_json(&file, &parts).unwrap();
    let power = ShaftPowertrainSpec::from_json(
        &data("powertrain/HMMWV_EngineShafts"),
        &data("powertrain/HMMWV_AutomaticTransmissionShafts"),
    )
    .unwrap();
    let mut world = System::new(gravity);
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

/// Rotation of each rear spindle on its arm since `start`, about the lateral
/// axis of the vehicle at installation, wrapped to (-pi, pi].
struct Spin {
    pairs: [(usize, usize); 2],
    start: [Quat; 2],
    axis: [Vec3; 2],
}

impl Spin {
    fn new(world: &System, car: &WheeledVehicle) -> Self {
        let Axle::Three(rear) = &car.car.rear else {
            panic!("three-link rear axle")
        };
        let spindles = car.car.rear.spindles();
        let pairs = [(spindles[0], rear.arms[0]), (spindles[1], rear.arms[1])];
        let body = |id: usize| world.bodies()[id].orientation;
        Self {
            pairs,
            start: pairs.map(|(s, a)| body(a).conjugate() * body(s)),
            axis: pairs.map(|(s, _)| body(s).conjugate().rotate(Vec3::Y)),
        }
    }

    fn angles(&self, world: &System) -> [f64; 2] {
        let body = |id: usize| world.bodies()[id].orientation;
        std::array::from_fn(|k| {
            let (s, a) = self.pairs[k];
            let d = self.start[k].conjugate() * (body(a).conjugate() * body(s));
            let v = Vec3::new(d.x, d.y, d.z);
            let angle = 2. * v.dot(self.axis[k]).atan2(d.w);
            (angle + std::f64::consts::PI).rem_euclid(2. * std::f64::consts::PI)
                - std::f64::consts::PI
        })
    }
}

fn run(variant: usize) -> Vec<Vec<f64>> {
    let gravity = if variant == 0 {
        -9.81 * Vec3::Z
    } else {
        Vec3::new(-0.98, 0., -9.76)
    };
    let (mut world, mut train, mut links, mut car) = scene(gravity);
    world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: true,
        ..Default::default()
    });
    let spin = Spin::new(&world, &car);
    let (steps, release) = if variant == 0 {
        (2400, 1.8)
    } else {
        (2000, 1.2)
    };
    let mut phase = 0;
    if variant == 1 {
        car.apply_parking_brake(&mut world, true).unwrap();
        phase = 1;
    }
    let mut rows = Vec::new();
    let mut t = 0.;
    for i in 0..=steps {
        if i % 20 == 0 {
            let x = car.ref_frame(&world).unwrap().frame.position;
            let mut r = vec![
                variant as f64,
                i as f64,
                x.x,
                x.y,
                x.z,
                car.speed(&world).unwrap(),
            ];
            r.extend(car.spindle_omegas(&train).unwrap());
            r.extend(spin.angles(&world));
            r.push(f64::from(u8::from(car.parking_brake())));
            if chrono_rs::math::ROLLING_PROBE.get().is_some() {
                use std::fmt::Write;
                chrono_rs::math::ROLLING_LOG
                    .with_borrow_mut(|log| writeln!(log, "state {r:?}").unwrap());
            }
            rows.push(r);
        }
        if i == steps {
            break;
        }
        if phase == 0 && t >= 1. {
            car.apply_parking_brake(&mut world, true).unwrap();
            phase = 1;
        } else if phase == 1 && t >= release {
            car.apply_parking_brake(&mut world, false).unwrap();
            phase = 2;
        }
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(if variant == 0 && phase == 0 { 0.5 } else { 0. }));
        car.synchronize(&mut world, &mut train, &d).unwrap();
        t += 1e-3;
        car.advance(&mut world, &mut train, &mut links, 1e-3)
            .unwrap();
    }
    rows
}

#[test]
fn parking_brake_matches_the_compiled_vehicle() {
    // Difference of two columns; the spindle angles wrap at pi.
    let gap = |k: usize, a: f64, b: f64| {
        let d = a - b;
        if k == 10 || k == 11 {
            (d + std::f64::consts::PI).rem_euclid(2. * std::f64::consts::PI) - std::f64::consts::PI
        } else {
            d
        }
        .abs()
    };
    let cpp: Vec<Vec<f64>> = include_str!("wheeled-parking.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .map(|r: Vec<f64>| [&r[..2], &r[3..]].concat())
        .collect();
    let rust: Vec<Vec<f64>> = [run(0), run(1)].concat();
    assert_eq!(cpp.len(), 222);
    assert_eq!(rust.len(), cpp.len());
    let mut worst = [0f64; 13];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[..2], c[..2]);
        assert_eq!(r[12], c[12], "brake state at {} {}", c[0], c[1]);
        for k in 2..13 {
            let error = gap(k, r[k], c[k]);
            worst[k] = worst[k].max(error);
        }
    }
    eprintln!("largest errors by column: {worst:?}");
    // The lock holds the orientation of the moment of locking, in both builds.
    for rows in [&rust, &cpp] {
        for variant in [0., 1.] {
            let parked: Vec<&Vec<f64>> = rows
                .iter()
                .filter(|r| r[0] == variant && r[12] == 1.)
                .collect();
            assert!(parked.len() >= 40);
            for r in &parked {
                for k in [10, 11] {
                    assert!(
                        gap(k, r[k], parked[0][k]) <= 1e-4,
                        "hold at {variant} {}: {} vs {}",
                        r[1],
                        r[k],
                        parked[0][k]
                    );
                }
            }
        }
    }
    // The brake stops the rolling vehicle and holds it on the slope.
    assert!(
        cpp[50][5] > 2. && cpp[85][8].abs() < 0.3 && cpp[171][2].abs() < 0.02 && cpp[221][5] < -0.4
    );
    for (r, c) in rust.iter().zip(&cpp) {
        for k in 2..13 {
            let error = gap(k, r[k], c[k]);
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
}

#[test]
fn parking_brake_locks_only_the_rear_spindles_and_refuses_a_changed_world() {
    let (mut world, _, _, mut car) = scene(-9.81 * Vec3::Z);
    let joints = world.joints.clone();
    let rear = car.car.rear.hubs();
    // The same state again changes nothing.
    car.apply_parking_brake(&mut world, false).unwrap();
    assert_eq!(world.joints, joints);
    car.apply_parking_brake(&mut world, true).unwrap();
    assert!(car.parking_brake());
    for (id, (now, before)) in world.joints.iter().zip(&joints).enumerate() {
        assert_eq!(now != before, rear.contains(&id), "joint {id}");
    }
    let locked = world.joints.clone();
    car.apply_parking_brake(&mut world, true).unwrap();
    assert_eq!(world.joints, locked);
    car.apply_parking_brake(&mut world, false).unwrap();
    assert_eq!((world.joints == joints, car.parking_brake()), (true, false));

    // A hub joint that no longer matches the world is refused, with the
    // world and the vehicle unchanged.
    let mut other = world.clone();
    other.joints[rear[1]] = other.joints[rear[1] - 1];
    let (snapshot, state) = (other.joints.clone(), car.clone());
    assert!(car.apply_parking_brake(&mut other, true).is_none());
    assert_eq!((other.joints == snapshot, car == state), (true, true));
    let mut empty = System::new(-9.81 * Vec3::Z);
    assert!(car.apply_parking_brake(&mut empty, true).is_none());
    assert!(!car.parking_brake());
}

#[test]
fn steerable_suspensions_report_the_brake_without_a_lock() {
    // The shipped HMMWV has double wishbones front and rear: both are
    // steerable, so ApplyParkingBrake sets the flag and locks nothing.
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| p.replace("HMMWV_ThreeLinkIRS", "HMMWV_DoubleWishboneRear"))
        .map(|p| (format!("hmmwv/{p}.json"), data(&p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let spec = VehicleSpec::from_json(&data("vehicle/HMMWV_Vehicle_4WD"), &parts).unwrap();
    assert!(spec.axles.iter().all(|a| a.suspension.steerable()));
    let mut world = System::new(-9.81 * Vec3::Z);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let mut car = WheeledVehicle::install(
        &spec,
        None,
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        0.,
    )
    .unwrap();
    let joints = world.joints.clone();
    car.apply_parking_brake(&mut world, true).unwrap();
    assert!(car.parking_brake());
    assert_eq!(world.joints, joints);
}

// Diagnostic only. Keep the ordinary test and all its assertions enabled.
#[test]
fn rolling_controls() {
    use chrono_rs::math::{ROLLING_LOG, ROLLING_PROBE};
    if std::env::var_os("CHRONO_ROLLING_PROBE").is_none() {
        return;
    }
    let dir = std::path::PathBuf::from(std::env::var_os("CHRONO_PORTABILITY_DIR").unwrap());
    for mode in [7, 0, 5, 1, 2, 3, 4, 6] {
        ROLLING_PROBE.set(Some(mode));
        let result = std::panic::catch_unwind(parking_brake_matches_the_compiled_vehicle);
        ROLLING_PROBE.set(None);
        let status = match &result {
            Ok(_) => "pass",
            Err(e) => e
                .downcast_ref::<String>()
                .map(String::as_str)
                .unwrap_or("failed"),
        };
        let mut log = ROLLING_LOG.take();
        log.push_str(&format!("parking {mode} {status}"));
        std::fs::write(dir.join(format!("parking-{mode}.txt")), log).unwrap();
    }
}
