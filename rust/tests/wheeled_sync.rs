//! For relocate-150.csv, relocate-4096.csv and steering-4096.csv, see wheeled-windows.md.
//! The JSON HMMWV stepped by WheeledVehicle::Synchronize and Advance against the
//! compiled vehicle (src/tests/rust/wheeled-sync.sh, wheeled-sync.csv and
//! wheeled-sync-state.csv, variant 0: the ChVehicle solver, Barzilai-Borwein with
//! 150 iterations), 2.6 s in steps of 1 ms.
//!
//! The driver inputs read the time as ChSystem::GetChTime gives it, a sum of
//! steps: i * 1e-3 crosses 2.2 s one step before that sum and cut the
//! throttle one step early.
//!
//! The steering link of the Pitman arm hangs on a ChLinkRevoluteSpherical,
//! whose compiled plane row is not the derivative of its constraint
//! (ChLinkRevoluteSpherical.cpp:225); the scene loads the compiled row
//! ([CompiledQuirks::revolute_spherical_jacobian]). Without contacts the
//! compiled ChLinkLockBrake applies the torque of the Update that ended the
//! previous step (ChLinkLockBrake.cpp:59, ChSystem.cpp:1660-1670); the scene
//! gives the brakes that lag ([WheeledVehicle::set_brake_lag]).
//!
//! Without contacts the compiled ChSystem does not update before a step
//! (ChSystem.cpp:1661-1671), so the engine and the torque converter also
//! apply the torques of the last Update: the engine speed before Synchronize
//! copies the transmission motorshaft speed into it, and the throttle of the
//! synchronization before ([WheeledVehicle::set_powertrain_lag]).
//!
//! Comparisons and the rule for their bounds:
//! - a free run over the settling and the throttle onset, until steering starts
//!   at 0.4 s: position and rotation 1e-4, speed 1e-3 m/s, spindle omegas 1e-2
//!   rad/s, shaft speeds 2e-2 rad/s, output torque 3 N·m, the gear on every row
//!   and the vehicle mass to 1e-12 relative;
//! - the converged restarted replay, the proof of the port: from the compiled
//!   state of every row (every body, shaft, tire history, the brake commands,
//!   the transmission, the throttle of the last Synchronize and the steering
//!   setpoint, [WheeledVehicle::restart_from]) over the next 20 steps, with
//!   4096 Barzilai-Borwein sweeps on both sides (variant 2), against the next
//!   row, every column within [CONVERGED]: 4.1e-9 m, 2.7e-5 rad/s at the wheels and
//!   1.6e-7 rad/s at the motorshafts. The window across the steering step at
//!   1.65 s has its own, wider bounds ([STEERING_STEP]), the error of both
//!   solvers in that step;
//! - the same replay with the 150 sweeps of the ChVehicle default (variant 0),
//!   a smoke test of the default solver settings: each bound of [RESTARTED] is
//!   1.25 times the largest error measured, and the converged error of the
//!   column stands beside it. The 150 sweeps stop far from convergence
//!   (relative residual 3e-3); the compiled vehicle itself moves by 1.18 m/s in
//!   the speed between 150 and 2000 sweeps;
//! - converged windows that fail without the brake lag (braking from 2.301 s)
//!   and without the powertrain lag (full throttle at 0.76 s).
//!
//! The vehicle file gives the steering frame as the quaternion (0.98699637, 0,
//! 0.16074256, 0), of norm 1 + 4e-9, which the compiled ChFrame uses as it is
//! and the port normalizes, so the compiled steering link and Pitman arm lie
//! 1.3e-9 m and 2.5e-9 m from the joints of the port, which pull them back at
//! 1e-6 m/s: the floor of the one-step restarts (5e-6 m/s).
use chrono_rs::{
    brake::{brake_lagged_command, brake_state},
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, CompiledQuirks, System},
    powertrain::ShaftPowertrainSpec,
    shaft::{checkpoint::Train, SetpointState},
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::TMeasyTire,
    wheeled::{BodyMotion, TireHistory, VehicleSpec, VehicleState, WheeledVehicle},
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
    "suspension/HMMWV_DoubleWishboneRear",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline4WD",
];

struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
}

fn scene(iterations: usize) -> Scene {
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
    // ChVehicle: ChSolverBB with 150 iterations; ChSystemNSC: a recovery clamp of 0.6 m/s.
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: iterations,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    world.set_compiled_quirks(CompiledQuirks {
        revolute_spherical_jacobian: true,
        ..Default::default()
    });
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let mut train = Train::default();
    let mut links = Couplings::default();
    let mut car = WheeledVehicle::install(
        &spec,
        Some(&power),
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        0.,
    )
    .unwrap();
    // No contacts: the brakes apply the torque of the last Update, the command
    // of the previous step.
    car.set_brake_lag(&mut world, true).unwrap();
    // No contacts: the engine and the converter apply the torques of the last
    // Update, at the engine speed before Synchronize and the throttle before.
    car.set_powertrain_lag(true);
    let tire = TMeasyTire::from_json(&data("tire/HMMWV_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
    }
    Scene {
        world,
        train,
        links,
        car,
    }
}

fn inputs(t: f64) -> DriverCommands {
    let mut d = DriverCommands::default();
    let throttle = if t < 0.2 {
        0.
    } else if t < 2.2 {
        ((t - 0.2) / 0.3).min(1.)
    } else {
        0.
    };
    let steering = if t > 0.4 && t < 1.65 {
        0.6 * (std::f64::consts::TAU * (t - 0.4)).sin()
    } else {
        0.
    };
    assert!(d.set_throttle(throttle));
    assert!(d.set_steering(steering));
    assert!(d.set_braking(if t < 2.3 { 0. } else { 0.8 }));
    d
}

/// Train has no PartialEq; its Debug text lists every field.
fn same(a: &Train, b: &Train) -> bool {
    format!("{a:?}") == format!("{b:?}")
}

const TIME_STEP: f64 = 1e-3;
const STEPS: usize = 2600;
/// Rows until this step use the tight tolerances.
const START: usize = 400;

/// One row in the CSV order after the variant column: step, time, reference
/// position and rotation, speed, spindle omegas, gear, engine motorshaft,
/// transmission motorshaft and driveshaft speeds, output torque, mass and
/// the step of the last gear change.
fn row(s: &Scene, step: usize, shift: Option<usize>) -> Vec<f64> {
    let frame = s.car.ref_frame(&s.world).unwrap().frame;
    let p = s.car.power.unwrap();
    let (x, q) = (frame.position, frame.rotation);
    let mut r = vec![
        step as f64,
        step as f64 * TIME_STEP,
        x.x,
        x.y,
        x.z,
        q.w,
        q.x,
        q.y,
        q.z,
    ];
    r.push(s.car.speed(&s.world).unwrap());
    r.extend(s.car.spindle_omegas(&s.train).unwrap());
    r.push(f64::from(s.car.gear(&s.train).unwrap()));
    for id in [p.engine_motor, p.motor, s.car.car.line.drive] {
        r.push(s.train.shafts[id].speed);
    }
    r.push(p.output_torque(&s.train).unwrap());
    r.push(s.car.mass(&s.world).unwrap());
    r.push(shift.map_or(-1., |i| i as f64));
    r
}

/// Rows every 20 steps up to `steps`, with or without the tire force lag.
/// `shift` selects second gear at that step, after Synchronize, as the
/// compiled transmission does in its Synchronize at that step.
fn run(lag: bool, steps: usize, shift_at: Option<usize>) -> Vec<Vec<f64>> {
    let mut s = scene(150);
    for &wheel in &s.car.car.wheels {
        assert!(s.world.set_tire_force_lag(wheel, lag));
    }
    let mut rows = Vec::new();
    let mut shift = None;
    // The driver reads ChSystem::GetChTime, a sum of steps: at step 2200 it
    // is still below 2.2 s, where i * TIME_STEP is not.
    let mut t = 0.;
    for i in 0..=steps {
        if i % 20 == 0 {
            rows.push(row(&s, i, shift));
        }
        if i == steps {
            break;
        }
        s.car
            .synchronize(&mut s.world, &mut s.train, &inputs(t))
            .unwrap();
        t += TIME_STEP;
        if shift_at == Some(i) {
            let id = s.car.power.unwrap().transmission;
            assert!(s.train.transmissions[id].select(2, true));
            shift = Some(i);
        }
        let gear = s.car.gear(&s.train);
        s.car
            .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
            .unwrap();
        if s.car.gear(&s.train) != gear {
            shift = Some(i);
        }
    }
    rows
}

fn reference() -> Vec<Vec<f64>> {
    reference_of(0.)
}

/// The rows of one variant of wheeled-sync.csv after the variant column.
fn reference_of(variant: f64) -> Vec<Vec<f64>> {
    include_str!("wheeled-sync.csv")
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

/// Tolerance of each column after step and time in the free run until
/// [START]; None for the columns compared exactly.
fn tolerance(column: usize) -> Option<f64> {
    Some(match column {
        2..=8 => 1e-4,
        9 => 1e-3,
        10..=13 => 1e-2,
        15..=17 => 2e-2,
        18 => 3.,
        _ => return None,
    })
}

#[test]
fn replay_matches_the_compiled_vehicle_until_steering() {
    let cpp = reference();
    assert_eq!(cpp.len(), STEPS / 20 + 1);
    let rust = run(true, START, None);
    assert_eq!(rust.len(), START / 20 + 1);
    let mut worst = [0f64; 20];
    for (r, c) in rust.iter().zip(&cpp) {
        assert_eq!(r[0], c[0]);
        assert!((r[1] - c[1]).abs() < 1e-9);
        assert_eq!(r[14], c[14], "gear at step {}", c[0]);
        assert!(
            (r[19] - c[19]).abs() <= 1e-12 * c[19],
            "mass {} {}",
            r[19],
            c[19]
        );
        assert_eq!((r[20], c[20]), (-1., -1.));
        for column in 2..19 {
            let error = (r[column] - c[column]).abs();
            worst[column] = worst[column].max(error);
            if let Some(limit) = tolerance(column) {
                assert!(
                    error <= limit,
                    "column {column} at step {}: {} vs {}",
                    c[0],
                    r[column],
                    c[column]
                );
            }
        }
    }
    eprintln!("free run until 0.4 s: largest errors by column {worst:?}");
}

#[test]
fn without_the_tire_force_lag_the_settling_departs_from_chrono() {
    // ChWheel::Synchronize applies the force of the previous Advance. Without
    // the lag the chassis height after 80 ms is off by about 5e-4 m.
    let cpp = reference();
    let rust = run(false, 100, None);
    let z = rust
        .iter()
        .zip(&cpp)
        .map(|(r, c)| (r[4] - c[4]).abs())
        .fold(0., f64::max);
    assert!(z > 1e-4, "{z}");
}

#[test]
fn rejected_calls_leave_the_systems_unchanged() {
    let mut s = scene(150);
    let (world, train) = (s.world.clone(), s.train.clone());
    // A vehicle whose IDs do not match a smaller system.
    let mut empty = System::new(-9.81 * Vec3::Z);
    let mut shafts = Train::default();
    assert!(s
        .car
        .synchronize(&mut empty, &mut shafts, &inputs(0.5))
        .is_none());
    assert!(same(&shafts, &Train::default()) && empty.bodies().is_empty());
    let mut other = s.car.clone();
    assert!(other.disconnect_driveline(&mut shafts).is_none());
    assert!(!other.is_driveline_disconnected() && same(&shafts, &Train::default()));
    // An invalid reference frame installs nothing.
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let spec = VehicleSpec::from_json(&data("vehicle/HMMWV_Vehicle_4WD"), &parts).unwrap();
    let bad = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    let links = s.links.clone();
    let tracks = (&mut s.world, &mut s.train, &mut s.links);
    assert!(WheeledVehicle::install(&spec, None, tracks, bad, 0.).is_none());
    assert!(
        s.world.bodies().len() == world.bodies().len()
            && same(&s.train, &train)
            && s.links == links
    );
    // A wheel without a TMeasy or handling tire has no force lag.
    assert!(!s.world.set_tire_force_lag(usize::MAX, true));
    assert_eq!(s.world.tire_force_lag(usize::MAX), None);
}

#[test]
fn disconnecting_frees_the_wheels_once() {
    let mut s = scene(150);
    let line = s.car.car.line.clone();
    s.car.disconnect_driveline(&mut s.train).unwrap();
    assert!(s.car.is_driveline_disconnected());
    // The two axle differentials are disabled and their clutches open; the
    // central differential stays.
    for &id in &line.differentials[1..] {
        assert!(s.train.phased_planetary_state(id).unwrap().disabled);
    }
    let central = s.train.phased_planetary_state(line.differentials[0]);
    assert!(!central.unwrap().disabled);
    let train = s.train.clone();
    s.car.disconnect_driveline(&mut s.train).unwrap();
    assert!(same(&s.train, &train));
    // With the axles free, the driveshaft torque no longer turns the wheels:
    // compare with the same torque on a connected vehicle.
    let mut connected = scene(150);
    let spin = |s: &mut Scene| {
        s.train.shafts[line.drive].torque = 3000.;
        for _ in 0..100 {
            s.car
                .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
                .unwrap();
        }
        let omegas = s.car.spindle_omegas(&s.train).unwrap();
        (
            omegas.iter().map(|w| w.abs()).fold(0., f64::max),
            s.train.shafts[line.drive].speed.abs(),
        )
    };
    let (free, drive) = spin(&mut s);
    let (driven, _) = spin(&mut connected);
    assert!(free < 0.2 && driven > 1., "{free} {driven}");
    assert!(drive > 10., "{drive}");
}

#[test]
fn the_shift_transient_matches_on_the_compiled_shift_step() {
    // The compiled transmission shifts at the step whose start finds the
    // ingear shaft above 2500 rpm; that shaft gains only 0.033 rad/s per step
    // there, so the Rust shift comes a few steps later. Shift on the compiled
    // step and compare the rows of the transient, torque included.
    let cpp = reference();
    let step = cpp.last().unwrap()[20];
    let rust = run(true, STEPS, Some(step as usize));
    let mut worst = [0f64; 19];
    for (r, c) in rust
        .iter()
        .zip(&cpp)
        .filter(|(_, c)| c[0] > step && c[0] <= step + 200.)
    {
        assert_eq!((r[14], r[20]), (c[14], c[20]));
        for column in 10..19 {
            worst[column] = worst[column].max((r[column] - c[column]).abs());
        }
    }
    eprintln!("largest errors after the shift: {worst:?}");
}

#[test]
fn tire_sources_use_the_portable_hypot() {
    // f64::hypot rounds differently on native and Wasm targets; the tire
    // models use chrono_rs::math's hypot so that both runs see one value.
    for file in [
        "wheel.rs",
        "wheel/tmeasy.rs",
        "wheel/tmeasy/full.rs",
        "wheel/tmsimple.rs",
        "wheel/pac02.rs",
        "wheel/pac89.rs",
        "wheel/fiala.rs",
    ] {
        let path = format!("{}/src/{file}", env!("CARGO_MANIFEST_DIR"));
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(!text.contains(".hypot("), "{path} calls f64::hypot");
    }
}

/// One row of wheeled-sync-state.csv: the state of the compiled vehicle before
/// the Synchronize of `step`.
struct State {
    step: usize,
    time: f64,
    /// Time of the last Synchronize (`last_x` of the steering setpoint).
    last_sync: f64,
    /// `Y` and `Y_dx` of the steering ChFunctionSetpoint (rad, rad/s).
    setpoint: [f64; 2],
    gear: i32,
    shift_time: f64,
    torque: f64,
    /// Throttle of the last Synchronize.
    throttle: f64,
    /// COM position, rotation, COM velocity and angular velocity in world axes.
    bodies: Vec<[f64; 13]>,
    /// Angle and speed.
    shafts: Vec<[f64; 2]>,
    /// Bristles brx, bry, then force and moment of the last Advance in contact axes.
    tires: Vec<[f64; 8]>,
    /// Brake torque of the last Synchronize (N m), FL FR RL RR.
    brakes: Vec<f64>,
}

/// The masses of the moving bodies, the shaft inertias and the state rows.
fn states() -> (Vec<f64>, Vec<f64>, Vec<State>) {
    states_of(include_str!("wheeled-sync-state.csv"), 0.)
}

/// The masses, the shaft inertias and the state rows of a state table whose
/// first column is `variant`.
fn states_of(text: &str, variant: f64) -> (Vec<f64>, Vec<f64>, Vec<State>) {
    let mut rows = text.lines().map(|l| {
        l.split(',')
            .map(|v| v.parse::<f64>().unwrap())
            .collect::<Vec<_>>()
    });
    let head = rows.next().unwrap();
    assert_eq!(head[..2], [variant, -1.]);
    let (nb, ns, nt) = (head[2] as usize, head[3] as usize, head[4] as usize);
    let masses = head[5..5 + nb].to_vec();
    let inertias = head[5 + nb..5 + nb + ns].to_vec();
    let states = rows
        .map(|r| {
            assert_eq!(r.len(), 11 + 13 * nb + 2 * ns + 9 * nt);
            let mut at = 11;
            let mut take = |n: usize| {
                let v = r[at..at + n].to_vec();
                at += n;
                v
            };
            let bodies = (0..nb).map(|_| take(13).try_into().unwrap()).collect();
            let shafts = (0..ns).map(|_| take(2).try_into().unwrap()).collect();
            let tires = (0..nt).map(|_| take(8).try_into().unwrap()).collect();
            let brakes = take(nt);
            State {
                step: r[1] as usize,
                time: r[2],
                last_sync: r[3],
                setpoint: [r[4], r[5]],
                gear: r[6] as i32,
                shift_time: r[7],
                torque: r[8],
                throttle: r[9],
                bodies,
                shafts,
                tires,
                brakes,
            }
        })
        .collect();
    (masses, inertias, states)
}

/// The Rust body of each compiled body: the same mass and the same position
/// after Initialize.
fn body_map(s: &Scene, masses: &[f64], first: &State) -> Vec<usize> {
    let bodies = s.world.bodies();
    masses
        .iter()
        .zip(&first.bodies)
        .map(|(&mass, b)| {
            let p = Vec3::new(b[0], b[1], b[2]);
            let found: Vec<usize> = (0..bodies.len())
                .filter(|&j| {
                    (bodies[j].mass() - mass).abs() <= 1e-12 * mass
                        && (bodies[j].position - p).norm() < 1e-6
                })
                .collect();
            assert_eq!(found.len(), 1, "body of mass {mass} at {p:?}");
            found[0]
        })
        .collect()
}

/// The Rust shaft of each compiled shaft (sys->GetShafts() order): the
/// compiled ChShaftsDriveline4WD adds the rear differential box before the
/// front one.
const SHAFTS: [usize; 15] = [0, 1, 2, 3, 4, 5, 6, 8, 7, 9, 10, 11, 12, 13, 14];

/// A compiled state in the IDs and conventions of the port.
fn vehicle_state(map: &[usize], state: &State) -> VehicleState {
    let v = |b: &[f64], i: usize| Vec3::new(b[i], b[i + 1], b[i + 2]);
    // The port's steering drive prescribes the chassis angle relative to the
    // arm (travel -max angle, rust/src/steering/rotary.rs): its setpoint is the
    // negative of the compiled one. ChFunctionSetpoint::SetSetpoint was last
    // called at the last Synchronize, and the Update at the end of the last
    // step evaluated its value.
    let value = -state.setpoint[0];
    VehicleState {
        bodies: map
            .iter()
            .zip(&state.bodies)
            .map(|(&id, b)| {
                (
                    id,
                    BodyMotion {
                        position: v(b, 0),
                        rotation: Quat::new(b[3], b[4], b[5], b[6]),
                        velocity: v(b, 7),
                        angular_velocity: v(b, 10),
                    },
                )
            })
            .collect(),
        shafts: SHAFTS
            .iter()
            .copied()
            .zip(state.shafts.iter().copied())
            .collect(),
        tires: state
            .tires
            .iter()
            .map(|t| TireHistory {
                bristles: [t[0], t[1]],
                lagged: Some([v(t, 2), v(t, 5)]),
            })
            .collect(),
        // ChBrakeSimple::GetBrakeTorque over the "Maximum Torque" of both
        // brake files.
        brakes: state.brakes.iter().map(|t| t / MAX_BRAKE_TORQUE).collect(),
        gear: state.gear,
        shift_elapsed: state.time - state.shift_time,
        output_torque: state.torque,
        throttle: state.throttle,
        steering: Some(SetpointState {
            value,
            rate: -state.setpoint[1],
            clock: state.time,
            last_x: state.last_sync,
            updated: (state.step > 0).then_some(value),
        }),
    }
}

/// "Maximum Torque" of HMMWV_BrakeSimple_Front.json and HMMWV_BrakeSimple_Rear.json (N m).
const MAX_BRAKE_TORQUE: f64 = 4000.;

/// The state of the scene in the layout of a [State]: bodies, shafts and tires.
type Captured = (Vec<[f64; 13]>, Vec<[f64; 2]>, Vec<[f64; 8]>);

fn capture(s: &Scene, map: &[usize]) -> Captured {
    let bodies = map
        .iter()
        .map(|&id| {
            let b = &s.world.bodies()[id];
            let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
            [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
            ]
        })
        .collect();
    let shafts = SHAFTS
        .iter()
        .map(|&id| [s.train.shafts[id].angle, s.train.shafts[id].speed])
        .collect();
    let tires = s
        .car
        .car
        .wheels
        .iter()
        .map(|&w| {
            let [x, y] = s.world.tmeasy_bristles(w).unwrap();
            let [f, m] = s.world.tmeasy_lagged_loads(w).unwrap();
            [x, y, f.x, f.y, f.z, m.x, m.y, m.z]
        })
        .collect();
    (bodies, shafts, tires)
}

/// The installed scene with the tire force lag, as the compiled ChWheel
/// applies the force of the last Advance.
fn lagged_scene() -> Scene {
    lagged_scene_with(150)
}

fn lagged_scene_with(iterations: usize) -> Scene {
    let mut s = scene(iterations);
    for &wheel in &s.car.car.wheels {
        assert!(s.world.set_tire_force_lag(wheel, true));
    }
    s
}

fn copy(s: &Scene) -> Scene {
    Scene {
        world: s.world.clone(),
        train: s.train.clone(),
        links: s.links.clone(),
        car: s.car.clone(),
    }
}

/// Bounds of the 150-sweep restarted replay, a smoke test of the default
/// solver settings: for each column 1.25 times the largest error measured
/// natively or in Wasm, beside it the largest error of the converged replay
/// of the same column over every window ([CONVERGED], [STEERING_STEP]). The
/// largest 150-sweep error of each column is 20 to 21000 times the largest
/// converged error with the window of the steering step and 1e4 to 3e5 times
/// without it: the solver, not the port. A compiled vehicle whose steering
/// link starts one of these windows 1e-12 to 1e-8 m off leaves its own table
/// in y by 2.5e-5 m in the median of 28 runs and by 7e-5 m at most. None for the columns
/// compared exactly.
const RESTARTED: [Option<f64>; 19] = [
    None,
    None,
    Some(2.6e-5),   // x (m); converged 7.1e-8
    Some(4.3e-5),   // y; converged 1e-6
    Some(0.000103), // z; converged 7e-7
    Some(2.3e-6),   // e0; converged 1.4e-8
    Some(4.3e-5),   // e1; converged 2.8e-7
    Some(2.8e-5),   // e2; converged 3.7e-7
    Some(9.7e-5),   // e3; converged 5e-7
    Some(0.012),    // speed (m/s); converged 2.6e-5
    Some(1.45),     // omega FL (rad/s); converged 0.0004
    Some(1.13),     // omega FR; converged 0.00045
    Some(0.38),     // omega RL; converged 8.7e-5
    Some(0.77),     // omega RR; converged 7.9e-5
    None,
    Some(0.033), // engine motorshaft (rad/s); converged 7e-5
    Some(0.045), // transmission motorshaft; converged 7.3e-5
    Some(1.22),  // driveshaft; converged 4.6e-5
    Some(417.),  // output torque (N·m); converged 0.04
];

#[test]
fn smoke_test_restarts_from_each_compiled_state_at_150_sweeps() {
    let cpp = reference();
    let (masses, inertias, states) = states();
    assert_eq!(states.len(), cpp.len());
    let base = lagged_scene();
    assert_eq!(inertias.len(), base.train.shafts.len());
    for (&id, &j) in SHAFTS.iter().zip(&inertias) {
        assert_eq!(base.train.shafts[id].inertia, j);
    }
    let map = body_map(&base, &masses, &states[0]);
    // Worst error per column of wheeled-sync.csv and the step of its row, then
    // of the state groups: position, rotation, velocity, angular velocity,
    // shaft angle, shaft speed, bristles, lagged force, lagged moment.
    let mut worst = [0f64; 19];
    let mut at = [0usize; 19];
    let mut groups = [0f64; 9];
    let mut all: Vec<Vec<f64>> = vec![Vec::new(); 19];
    for (k, state) in states.iter().enumerate().take(states.len() - 1) {
        let mut s = copy(&base);
        s.car
            .restart_from(&mut s.world, &mut s.train, &vehicle_state(&map, state))
            .unwrap();
        let mut t = state.time;
        let mut shift = (cpp[k][20] >= 0.).then_some(cpp[k][20] as usize);
        assert_eq!(state.step, ROW_STEPS * k);
        for i in state.step..state.step + ROW_STEPS {
            s.car
                .synchronize(&mut s.world, &mut s.train, &inputs(t))
                .unwrap();
            t += TIME_STEP;
            let gear = s.car.gear(&s.train);
            s.car
                .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
                .unwrap();
            if s.car.gear(&s.train) != gear {
                shift = Some(i);
            }
        }
        let next = &states[k + 1];
        let (r, c) = (row(&s, next.step, shift), &cpp[k + 1]);
        assert_eq!(r[0], c[0]);
        assert_eq!(r[14], c[14], "gear at step {}", c[0]);
        assert_eq!(r[20], c[20], "shift step at step {}", c[0]);
        assert!((r[19] - c[19]).abs() <= 1e-12 * c[19]);
        for column in 2..19 {
            let error = (r[column] - c[column]).abs();
            all[column].push(error);
            if error > worst[column] {
                (worst[column], at[column]) = (error, next.step);
            }
            if let Some(limit) = RESTARTED[column] {
                assert!(
                    error <= limit,
                    "column {column} at step {}: {} vs {}",
                    c[0],
                    r[column],
                    c[column]
                );
            }
        }
        let (bodies, shafts, tires) = capture(&s, &map);
        for (b, n) in bodies.iter().zip(&next.bodies) {
            for (j, (x, y)) in b.iter().zip(n).enumerate() {
                let g = [0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3][j];
                groups[g] = groups[g].max((x - y).abs());
            }
        }
        for (h, n) in shafts.iter().zip(&next.shafts) {
            groups[4] = groups[4].max((h[0] - n[0]).abs());
            groups[5] = groups[5].max((h[1] - n[1]).abs());
        }
        for (w, n) in tires.iter().zip(&next.tires) {
            for (j, (x, y)) in w.iter().zip(n).enumerate() {
                let g = [6, 6, 7, 7, 7, 8, 8, 8][j];
                groups[g] = groups[g].max((x - y).abs());
            }
        }
    }
    // The run must reach second gear in a restarted window, so that the gear
    // and shift columns can fail.
    assert_eq!(cpp.last().unwrap()[14], 2.);
    assert!(cpp.last().unwrap()[20] > 1000.);
    eprintln!("restarted smoke test, 150 sweeps: largest errors by column {worst:?}");
    let medians: Vec<f64> = all
        .iter_mut()
        .map(|e| {
            e.sort_by(f64::total_cmp);
            e.get(e.len() / 2).copied().unwrap_or(0.)
        })
        .collect();
    eprintln!("restarted smoke test, 150 sweeps: median errors by column {medians:?}");
    eprintln!("restarted smoke test, 150 sweeps: at steps {at:?}");
    eprintln!("restarted smoke test, 150 sweeps: largest errors of the state groups {groups:?}");
}

/// Steps between the rows of the tables.
const ROW_STEPS: usize = 20;

#[test]
fn restoring_a_state_writes_it_and_a_rejected_state_changes_nothing() {
    let (masses, _, states) = states();
    let mut s = lagged_scene();
    let map = body_map(&s, &masses, &states[0]);
    // A braking row: the brake commands of the compiled vehicle are 0.8.
    let state = vehicle_state(&map, &states[120]);
    assert_eq!(state.brakes, [0.8; 4]);
    let (world, train) = (s.world.clone(), s.train.clone());
    let mut bad = Vec::new();
    let mut edit = |f: &dyn Fn(&mut VehicleState)| {
        let mut b = state.clone();
        f(&mut b);
        bad.push(b);
    };
    edit(&|b| b.bodies[0].0 = 999);
    edit(&|b| b.bodies[1].1.velocity.x = f64::NAN);
    edit(&|b| b.bodies[2].1.rotation = Quat::new(2., 0., 0., 0.));
    edit(&|b| b.shafts[3].0 = 15);
    edit(&|b| b.shafts[4].1[1] = f64::INFINITY);
    edit(&|b| {
        b.tires.pop();
    });
    edit(&|b| b.tires[1].lagged = None);
    edit(&|b| b.tires[2].bristles[0] = f64::NAN);
    edit(&|b| b.gear = 99);
    edit(&|b| b.gear = -2);
    edit(&|b| b.shift_elapsed = -1e-3);
    edit(&|b| b.output_torque = f64::NAN);
    edit(&|b| b.throttle = 1.5);
    edit(&|b| b.steering.as_mut().unwrap().value = 2.);
    edit(&|b| b.steering.as_mut().unwrap().last_x = 9.);
    edit(&|b| {
        b.brakes.pop();
    });
    edit(&|b| b.brakes[2] = 1.5);
    edit(&|b| b.brakes[3] = f64::NAN);
    for b in &bad {
        assert!(s.car.restart_from(&mut s.world, &mut s.train, b).is_none());
        assert!(same(&s.train, &train) && format!("{:?}", s.world) == format!("{world:?}"));
    }
    s.car
        .restart_from(&mut s.world, &mut s.train, &state)
        .unwrap();
    let (bodies, shafts, tires) = capture(&s, &map);
    let compiled = &states[120];
    assert_eq!(bodies, compiled.bodies);
    assert_eq!(shafts, compiled.shafts);
    assert_eq!(tires, compiled.tires);
    let p = s.car.power.unwrap();
    let gearbox = &s.train.transmissions[p.transmission];
    assert_eq!(
        (gearbox.gear, gearbox.elapsed, gearbox.output_torque),
        (state.gear, state.shift_elapsed, state.output_torque)
    );
    assert_eq!(s.train.engines[p.engine].throttle, state.throttle);
    let Joint::Drive(drive) = &s.world.joints[s.car.car.steering.actuator()] else {
        panic!("the steering actuator is a drive");
    };
    assert_eq!(drive.setpoint(), state.steering);
    for &id in &s.car.car.brakes {
        assert_eq!(brake_state(&s.world, id).unwrap().modulation, 0.8);
        assert_eq!(brake_lagged_command(&s.world, id), Some(0.8));
    }
    // The flat values of the Wasm boundary give the same state; a short,
    // long or malformed list is refused.
    let mut values = vec![state.bodies.len() as f64];
    for (id, m) in &state.bodies {
        let (p, q, v, w) = (m.position, m.rotation, m.velocity, m.angular_velocity);
        values.extend([
            *id as f64, p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    values.push(state.shafts.len() as f64);
    for (id, [a, w]) in &state.shafts {
        values.extend([*id as f64, *a, *w]);
    }
    values.push(state.tires.len() as f64);
    for t in &state.tires {
        let [f, m] = t.lagged.unwrap();
        values.extend([
            t.bristles[0],
            t.bristles[1],
            1.,
            f.x,
            f.y,
            f.z,
            m.x,
            m.y,
            m.z,
        ]);
    }
    values.push(state.brakes.len() as f64);
    values.extend(&state.brakes);
    let sp = state.steering.unwrap();
    values.extend([
        f64::from(state.gear),
        state.shift_elapsed,
        state.output_torque,
        state.throttle,
        1.,
        sp.value,
        sp.rate,
        sp.clock,
        sp.last_x,
        1.,
        sp.updated.unwrap(),
    ]);
    assert_eq!(VehicleState::from_values(&values), Some(state.clone()));
    assert!(VehicleState::from_values(&values[..values.len() - 1]).is_none());
    let mut long = values.clone();
    long.push(0.);
    assert!(VehicleState::from_values(&long).is_none());
    let mut fraction = values.clone();
    fraction[0] = 18.5;
    assert!(VehicleState::from_values(&fraction).is_none());
    let mut many = values.clone();
    many[0] = (chrono_rs::wheeled::MAX_RESTART_ITEMS + 1) as f64;
    assert!(VehicleState::from_values(&many).is_none());
    // The item limit with whole records: the largest count parses, one more is
    // refused, for the bodies, the shafts, the tires and the brakes.
    let limit = chrono_rs::wheeled::MAX_RESTART_ITEMS;
    let flat = |list: usize, n: usize| {
        let mut v = Vec::new();
        for (k, width) in [14, 3, 9, 1].into_iter().enumerate() {
            let count = if k == list { n } else { 0 };
            v.push(count as f64);
            for _ in 0..count {
                let mut record = vec![0.; width];
                if k == 0 {
                    record[4] = 1.;
                }
                v.extend(record);
            }
        }
        v.extend([1., 0., 0., 0.5, 0., 0., 0., 0., 0., 0., 0.]);
        v
    };
    for list in 0..4 {
        let state = VehicleState::from_values(&flat(list, limit)).unwrap();
        let counts = [
            state.bodies.len(),
            state.shafts.len(),
            state.tires.len(),
            state.brakes.len(),
        ];
        assert_eq!(counts[list], limit);
        assert!(VehicleState::from_values(&flat(list, limit + 1)).is_none());
    }
}

/// Bounds of the converged replay (4096 sweeps on both sides, variant 2 of
/// wheeled-sync.csv and wheeled-sync-converged.csv) for every window but the
/// steering step: 1.25 times the largest error measured, natively or in Wasm.
/// The errors are those of the stop at 4096 sweeps: with 16384 on both sides
/// the row at step 2500 agrees to 9.3e-11 m in z instead of 1.4e-9 m.
/// The compiled vehicle whose steering link starts a window 1e-12 to 1e-8 m off
/// leaves its own table by up to 2.8e-9 m, 2.7e-6 rad/s at the rear wheels and
/// 6e-7 rad/s at the motorshafts (28 runs). The largest error of the port is
/// 4.1e-9 m, the height of the chassis reference frame at step 2520 under
/// braking, in Wasm: rounding that the stop at 4096 sweeps amplifies. The
/// native run agrees there to 6e-11 m, and a start of that window moved by one
/// or two units in the last place gives up to 3.1e-9 m natively (300 runs).
/// Before the braking the rest is the steering rotation of the vehicle file,
/// of length 1 + 2.5e-9, which the port normalizes: against a compiled run with
/// the normalized rotation the first 26 windows agree to 8e-13 m.
const CONVERGED: [Option<f64>; 19] = [
    None,
    None,
    Some(3.6e-9),
    Some(1.8e-9),
    Some(5.1e-9),
    Some(1.1e-10),
    Some(3.8e-9),
    Some(3.7e-9),
    Some(1.6e-9),
    Some(3.5e-6),
    Some(1.22e-5),
    Some(3.3e-5),
    Some(4.1e-6),
    Some(4.1e-6),
    None,
    Some(1.16e-7),
    Some(2e-7),
    Some(2.2e-5),
    Some(3.7e-3),
];

/// The window across the steering step, from 1.64 s to 1.66 s.
const STEERING_WINDOW: usize = 82;

/// Bounds of the converged replay over [STEERING_WINDOW], 1.25 times the
/// error measured natively or in Wasm: up to 1000 times those of the other
/// windows. This is the error of the solvers: the steering falls from 0.6 to
/// 0 in one step, the arm turns at 300 rad/s and 4096 sweeps stop before the
/// front uprights settle. With 16384 sweeps on both sides the window agrees
/// to 4.6e-10 m, 6.5e-7 rad/s at the wheels and 6.5e-5 N·m.
/// The compiled vehicle with its steering link up to 1e-8 m off leaves its
/// own table there by up to 1.2e-7 m in x and 1.7e-6 m in y.
const STEERING_STEP: [Option<f64>; 19] = [
    None,
    None,
    Some(1.2e-7),
    Some(1.3e-6),
    Some(8.8e-7),
    Some(1.8e-8),
    Some(3.5e-7),
    Some(4.7e-7),
    Some(6.3e-7),
    Some(3.3e-5),
    Some(0.0005),
    Some(0.00057),
    Some(0.00011),
    Some(0.0001),
    None,
    Some(8.8e-5),
    Some(9.2e-5),
    Some(5.8e-5),
    Some(0.05),
];

/// The converged restarted replay over the windows `range` (indices of the
/// start rows), against the next rows of variant 2: the gear and the shift
/// step exact, every other column within [CONVERGED], or [STEERING_STEP] for
/// [STEERING_WINDOW]. Returns the largest errors by column.
fn converged_replay(range: std::ops::Range<usize>) -> [f64; 19] {
    let cpp = reference_of(2.);
    let (masses, _, states) = states_of(include_str!("wheeled-sync-converged.csv"), 2.);
    assert_eq!(states.len(), cpp.len());
    let base = lagged_scene_with(4096);
    let map = body_map(&base, &masses, &states[0]);
    let mut worst = [0f64; 19];
    let mut at = [0; 19];
    for k in range {
        let state = &states[k];
        let mut s = copy(&base);
        s.car
            .restart_from(&mut s.world, &mut s.train, &vehicle_state(&map, state))
            .unwrap();
        let mut t = state.time;
        let mut shift = (cpp[k][20] >= 0.).then_some(cpp[k][20] as usize);
        for i in state.step..state.step + ROW_STEPS {
            s.car
                .synchronize(&mut s.world, &mut s.train, &inputs(t))
                .unwrap();
            t += TIME_STEP;
            let gear = s.car.gear(&s.train);
            s.car
                .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
                .unwrap();
            if s.car.gear(&s.train) != gear {
                shift = Some(i);
            }
        }
        let (r, c) = (row(&s, states[k + 1].step, shift), &cpp[k + 1]);
        assert_eq!(r[14], c[14], "gear at step {}", c[0]);
        assert_eq!(r[20], c[20], "shift step at step {}", c[0]);
        let bounds = if k == STEERING_WINDOW {
            STEERING_STEP
        } else {
            CONVERGED
        };
        for column in 2..19 {
            let error = (r[column] - c[column]).abs();
            if error > worst[column] {
                worst[column] = error;
                at[column] = states[k + 1].step;
            }
            if let Some(limit) = bounds[column] {
                assert!(
                    error <= limit,
                    "converged: column {column} at step {}: {} vs {}",
                    c[0],
                    r[column],
                    c[column]
                );
            }
        }
    }
    eprintln!("4096-sweep maxima at steps {at:?}");
    worst
}

#[test]
fn converged_restarts_match_the_rows_to_0_52_s() {
    eprintln!("converged 0..26: {:?}", converged_replay(0..26));
}

#[test]
fn converged_restarts_match_the_rows_to_1_04_s() {
    eprintln!("converged 26..52: {:?}", converged_replay(26..52));
}

#[test]
fn converged_restarts_match_the_rows_to_1_56_s() {
    eprintln!("converged 52..78: {:?}", converged_replay(52..78));
}

#[test]
fn converged_restarts_match_the_rows_to_2_08_s() {
    // The steering step and the windows around it.
    eprintln!("converged 78..104: {:?}", converged_replay(78..104));
}

#[test]
fn converged_restarts_match_the_rows_to_2_6_s() {
    // Throttle cut at 2.2 s, braking from 2.301 s, the second gear.
    let worst = converged_replay(104..130);
    eprintln!("converged 104..130: {worst:?}");
    assert_eq!(reference_of(2.).len(), 131);
}

/// Restart the converged replay at the row of window `k` with the brake and
/// powertrain lags as given, and return the row 20 steps later with the
/// compiled one.
fn converged_window(k: usize, brake_lag: bool, powertrain_lag: bool) -> (Vec<f64>, Vec<f64>) {
    let cpp = reference_of(2.);
    let (masses, _, states) = states_of(include_str!("wheeled-sync-converged.csv"), 2.);
    let mut s = lagged_scene_with(4096);
    let map = body_map(&s, &masses, &states[0]);
    s.car.set_brake_lag(&mut s.world, brake_lag).unwrap();
    s.car.set_powertrain_lag(powertrain_lag);
    s.car
        .restart_from(&mut s.world, &mut s.train, &vehicle_state(&map, &states[k]))
        .unwrap();
    let mut t = states[k].time;
    for _ in 0..ROW_STEPS {
        s.car
            .synchronize(&mut s.world, &mut s.train, &inputs(t))
            .unwrap();
        t += TIME_STEP;
        s.car
            .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
            .unwrap();
    }
    let shift = (cpp[k + 1][20] >= 0.).then_some(cpp[k + 1][20] as usize);
    (row(&s, states[k + 1].step, shift), cpp[k + 1].clone())
}

/// The converged window from 2.3 s, where braking starts at 2.301 s: with the
/// lag of the compiled ChLinkLockBrake the speed and the driveshaft match the
/// next row as closely as the windows without braking; with the command
/// acting at once they keep the impulse of one braking step. With 150 sweeps
/// the same window gives 7e-4 m/s, as large as the spread of the port itself
/// between 150 and 4096 sweeps from the same state (1e-3 m/s): solver noise.
#[test]
fn the_braking_window_needs_the_brake_lag() {
    assert_eq!(
        states_of(include_str!("wheeled-sync-converged.csv"), 2.).2[115].step,
        2300
    );
    let errors: Vec<[f64; 2]> = [true, false]
        .into_iter()
        .map(|lag| {
            let (r, c) = converged_window(115, lag, true);
            [(r[9] - c[9]).abs(), (r[17] - c[17]).abs()]
        })
        .collect();
    eprintln!("braking window: speed and driveshaft with and without the lag {errors:?}");
    for (e, bound) in errors[0].iter().zip(BRAKING_WINDOW) {
        assert!(*e <= bound, "with the lag: {e:e} above {bound:e}");
    }
    for (e, floor) in errors[1].iter().zip(BRAKING_WINDOW) {
        assert!(
            *e > 1e3 * floor,
            "without the lag: {e:e} not above {floor:e}"
        );
    }
}

/// Speed (m/s) and driveshaft speed (rad/s) at 2.32 s after the converged
/// restart at 2.3 s with the brake lag: 1.25 times the error measured
/// (3.7e-8 and 1.06e-6). Without the lag they are 5.0e-3 and 0.33.
const BRAKING_WINDOW: [f64; 2] = [4.7e-8, 1.33e-6];

/// The converged window from 0.76 s at full throttle, where the engine runs
/// on the steep end of its torque map (-46 N·m per rad/s above 2500 rpm) and
/// its motorshaft turns 0.28 rad/s faster than the transmission motorshaft
/// that Synchronize copies into it: the compiled engine applies the torque of
/// its own speed before Synchronize (ChSystem.cpp:1661-1671, no contacts),
/// 13 N·m below the torque at the copied speed, 1.2e-2 rad/s in one step.
/// Without [WheeledVehicle::set_powertrain_lag] the engine and transmission
/// motorshafts depart by that much.
#[test]
fn the_full_throttle_window_needs_the_powertrain_lag() {
    let errors: Vec<[f64; 2]> = [true, false]
        .into_iter()
        .map(|lag| {
            let (r, c) = converged_window(38, true, lag);
            [(r[15] - c[15]).abs(), (r[16] - c[16]).abs()]
        })
        .collect();
    eprintln!("full throttle window: motorshafts with and without the lag {errors:?}");
    for (e, bound) in errors[0].iter().zip(POWERTRAIN_WINDOW) {
        assert!(*e <= bound, "with the lag: {e:e} above {bound:e}");
    }
    for (e, floor) in errors[1].iter().zip(POWERTRAIN_WINDOW) {
        assert!(
            *e > 1e3 * floor,
            "without the lag: {e:e} not above {floor:e}"
        );
    }
}

/// Engine and transmission motorshaft speeds (rad/s) at 0.78 s after the
/// converged restart at 0.76 s with the powertrain lag: 1.25 times the error
/// measured (1.02e-9 and 9.8e-10). Without the lag they are 2.1e-3 and
/// 1.0e-2.
const POWERTRAIN_WINDOW: [f64; 2] = [1.3e-9, 1.3e-9];

#[path = "support/wheeled_windows.rs"]
mod windows;
