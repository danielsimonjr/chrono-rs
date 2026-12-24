//! The JSON HMMWV stepped by WheeledVehicle::Synchronize and Advance against the
//! compiled vehicle (src/tests/rust/wheeled-sync.sh, wheeled-sync.csv), 2.6 s in
//! steps of 1 ms: variant 0 with the ChVehicle solver (Barzilai-Borwein, 150
//! iterations), variant 1 with 2000 iterations.
//!
//! The driver inputs read the time as ChSystem::GetChTime gives it, a sum of
//! steps: i * 1e-3 crosses 2.2 s one step before that sum and cut the
//! throttle one step early.
//!
//! The Pitman idler takes the plane-row Jacobian of the compiled
//! ChLinkRevoluteSpherical (Joint::set_compiled_jacobian); with the exact
//! Jacobian the steering link stays rigid with the chassis where the compiled
//! one drifts out of its plane, and the chassis position after 0.4 s differs
//! by 2.4e-5 m instead of 9e-7 m.
//!
//! A free run is sensitive to the last bit once the vehicle steers, so it is
//! compared only until 0.4 s (`replay_matches_the_compiled_vehicle`; measured
//! position 9.1e-7, rotation 2.8e-6, speed 2.1e-4 m/s, spindle omegas 1.7e-3
//! rad/s, shaft speeds 3.9e-3 rad/s, output torque 0.84 N·m). The whole run is
//! compared by restarting from the full state of each row of the table and
//! stepping the next 20 steps with the tabulated driver inputs
//! (`restarted_replay_matches_the_compiled_vehicle_over_20_steps`): bodies,
//! shafts, tire bristles and the force lag, gear, shift time, transmission
//! torque, engine throttle and the ChFunctionSetpoint of the Pitman arm, whose
//! value, rate and last call time must then equal the compiled ones exactly.
//! The windows are declared in two classes: event windows end in the transient
//! of an input discontinuity (the steering drops from 0.6 to 0 at 1.65 s, a
//! 0.31 rad step of the setpoint inside one step; the brakes apply at 2.3 s),
//! quiet windows are the others. With 2000 iterations the quiet windows match
//! to 1e-6 m and 3e-4 rad/s; with 150 iterations the solver is not converged
//! and they match to 7e-6 m and 0.04 rad/s. Two causes remain above rounding:
//! the compiled step skips the opening Update without contacts, so the engine
//! torque on the crank uses the throttle and crank speed of the previous step
//! (the reported crank speed differs by up to 5e-3 rad/s per step), and the
//! event windows.
//!
//! The gear on every row, the vehicle mass to 1e-12 relative, and the 200
//! steps after the compiled shift in a run that shifts on the compiled step
//! (`the_shift_transient_matches_on_the_compiled_shift_step`) are compared too.
use chrono_rs::{
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
    powertrain::ShaftPowertrainSpec,
    shaft::{checkpoint::Train, SetpointState},
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::{TMeasyTire, TireLagState},
    wheeled::{VehicleSpec, WheeledVehicle},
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
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let mut train = Train::default();
    let mut links = Couplings::default();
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
    }
    // The Pitman idler is the only revolute-spherical joint: give it the plane-row Jacobian of the compiled
    // ChLinkRevoluteSpherical, whose lever on the chassis differs from the derivative of the row.
    let idlers = world
        .joints
        .iter_mut()
        .filter_map(|j| j.set_compiled_jacobian(true).then_some(()))
        .count();
    assert_eq!(idlers, 1);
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
/// The free run is compared until this step (0.4 s), where the steering starts.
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
    include_str!("wheeled-sync.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == 0.)
        .map(|r| r[1..].to_vec())
        .collect()
}

/// Tolerance of each column after step and time in the free run (until 0.4 s).
fn tolerance(column: usize) -> Option<f64> {
    Some(match column {
        2..=8 => 1e-5,
        9 => 1e-3,
        10..=13 => 1e-2,
        15..=17 => 2e-2,
        18 => 3.,
        _ => return None,
    })
}

#[test]
fn replay_matches_the_compiled_vehicle() {
    // A free run differs from the compiled one by more than rounding from the settling on and the steering makes
    // the difference grow: it is compared until the steering starts, and the restarted replay covers the whole run.
    let cpp = reference();
    let rust = run(true, START, None);
    assert_eq!(cpp.len(), STEPS / 20 + 1);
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
    eprintln!("largest errors by column until 0.4 s: {worst:?}");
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
    assert!(s
        .train
        .phased_planetary_state(line.differentials[0])
        .is_none());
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

/// The columns of a row after the variant: 21 outputs, then the restart state (see wheeled-sync.sh).
const OUTPUTS: usize = 21;
const BODY: usize = 14;
/// The restarted replay runs this many steps from each row: the rows are this far apart.
const RESTART: usize = 20;

/// The restart state of one row of the table.
struct State<'a> {
    row: &'a [f64],
    bodies: &'a [f64],
    shafts: &'a [f64],
    /// Per tire: bristles brx and bry, force and moment of the last Advance in contact axes, contact flag.
    tires: &'a [f64],
    /// Transmission shift time, Pitman setpoint Y, Y_dx, last_x, last_Y, engine throttle and output torque.
    tail: &'a [f64],
    /// Throttle, steering and braking of the next RESTART Synchronize calls.
    inputs: &'a [f64],
}

fn state(row: &[f64]) -> State<'_> {
    let bodies = row[OUTPUTS] as usize;
    let start = OUTPUTS + 1;
    let count = row[start + BODY * bodies] as usize;
    let shafts = start + BODY * bodies + 1;
    let tires = shafts + 3 * count;
    let brakes = tires + 4 * 9;
    let tail = brakes + 4 * 5;
    let inputs = tail + 7;
    assert_eq!(row.len(), inputs + 3 * RESTART);
    State {
        row,
        bodies: &row[start..start + BODY * bodies],
        shafts: &row[shafts..tires],
        tires: &row[tires..brakes],
        tail: &row[tail..inputs],
        inputs: &row[inputs..],
    }
}

fn v3(x: &[f64]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}

/// The Rust body of each compiled body, matched by mass and position at the first row, and the constant rotation
/// from the compiled centre-of-mass frame to the principal axes of the Rust body.
fn body_map(s: &Scene, first: &State) -> Vec<(usize, Quat)> {
    first
        .bodies
        .chunks(BODY)
        .map(|b| {
            let ids: Vec<usize> = (0..s.world.bodies().len())
                .filter(|&i| {
                    let r = &s.world.bodies()[i];
                    (r.mass() - b[0]).abs() <= 1e-12 * b[0]
                        && (r.position - v3(&b[1..4])).norm() <= 1e-6
                })
                .collect();
            assert_eq!(
                ids.len(),
                1,
                "compiled body of mass {} at {:?}",
                b[0],
                &b[1..4]
            );
            let q = Quat::new(b[4], b[5], b[6], b[7]);
            (ids[0], q.conjugate() * s.world.bodies()[ids[0]].orientation)
        })
        .collect()
}

/// The Rust shaft of each compiled shaft: the same order, except that the C++ 4WD driveline adds the rear
/// differential box before the front one (ChShaftsDriveline4WD.cpp:108 and 144) and the port the front one first.
fn shaft_map(s: &Scene) -> Vec<usize> {
    let carriers = s.car.car.line.carriers.clone();
    let mut map: Vec<usize> = (0..s.train.shafts.len()).collect();
    map.swap(carriers[0], carriers[1]);
    map
}

/// Load the state of a row into the scene.
fn load(s: &mut Scene, st: &State, bodies: &[(usize, Quat)], shafts: &[usize]) {
    for (b, &(id, offset)) in st.bodies.chunks(BODY).zip(bodies) {
        let body = s.world.body_mut(id).unwrap();
        body.position = v3(&b[1..4]);
        body.orientation = Quat::new(b[4], b[5], b[6], b[7]) * offset;
        body.velocity = v3(&b[8..11]);
        body.angular_velocity = v3(&b[11..14]);
    }
    for (c, &id) in st.shafts.chunks(3).zip(shafts) {
        let shaft = &mut s.train.shafts[id];
        assert_eq!(shaft.inertia, c[0]);
        (shaft.angle, shaft.speed) = (c[1], c[2]);
    }
    for (t, &wheel) in st.tires.chunks(9).zip(&s.car.car.wheels) {
        let lagged = Some([v3(&t[2..5]), v3(&t[5..8])]);
        let tire = TireLagState {
            bristles: [t[0], t[1]],
            lagged,
        };
        s.world.set_tire_lag_state(wheel, tire).unwrap();
    }
    let p = s.car.power.unwrap();
    let time = st.row[1];
    let [shift, y, rate, last_x, _, throttle, _] = st.tail.try_into().unwrap();
    let gearbox = &mut s.train.transmissions[p.transmission];
    gearbox.gear = st.row[14] as i32;
    gearbox.elapsed = time - shift;
    gearbox.output_torque = st.row[18];
    // The thermal engine starts with throttle 1, which no step has used: the reactions of the first Synchronize are
    // zero. The port evaluates the engine torque from the throttle held since the last Synchronize, so the first row
    // keeps the throttle of the installed engine.
    if st.row[0] > 0. {
        s.train.engines[p.engine].throttle = throttle;
    }
    let sign = pitman_sign(s);
    let setpoint = SetpointState {
        value: sign * y,
        rate: sign * rate,
        clock: time,
        last_x,
        updated: Some(sign * y),
    };
    assert!(pitman(s).set_setpoint(setpoint));
}

fn pitman(s: &mut Scene) -> &mut chrono_rs::drive::Drive {
    let Some(Joint::Drive(arm)) = s.world.joints.get_mut(s.car.car.steering.actuator()) else {
        panic!("the Pitman arm is a drive")
    };
    arm
}

/// The sign of the setpoint of the Rust Pitman drive relative to the ChFunctionSetpoint: the drive turns the arm
/// relative to the chassis and holds travel times the input, where ChPitmanArm commands the (positive) maximum angle
/// times the input.
fn pitman_sign(s: &mut Scene) -> f64 {
    let mut probe = *pitman(s);
    assert!(probe.set_steering(1.));
    probe.setpoint().unwrap().value.signum()
}

/// Run RESTART steps from the loaded state with the tabulated driver inputs.
fn advance(s: &mut Scene, st: &State) {
    for k in 0..RESTART {
        let i = &st.inputs[3 * k..3 * k + 3];
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(i[0]) && d.set_steering(i[1]) && d.set_braking(i[2]));
        s.car.synchronize(&mut s.world, &mut s.train, &d).unwrap();
        s.car
            .advance(&mut s.world, &mut s.train, &mut s.links, TIME_STEP)
            .unwrap();
    }
}

/// Windows that end in the transient of an input discontinuity: the steering command drops from 0.6 to 0 at 1.65 s
/// (a 0.31 rad step of the Pitman setpoint inside one step) and the brakes apply at 2.3 s.
fn event_window(end: f64) -> bool {
    (1660. ..=1720.).contains(&end) || end > 2300.
}

/// The largest error of a restarted window per row column: event windows, quiet windows with the 150 iterations of
/// ChVehicle, and quiet windows with 2000 iterations (`converged`).
fn restart_tolerance(column: usize, event: bool, converged: bool) -> Option<f64> {
    Some(match (column, event, converged) {
        (2..=4, true, _) => 3e-4,
        (5..=8, true, _) => 1e-4,
        (9, true, _) => 0.02,
        (10..=13, true, _) => 1.2,
        (15..=17, true, _) => 0.6,
        (18, true, _) => 400.,
        (2..=4, false, false) => 2e-5,
        (5..=8, false, false) => 1e-5,
        (9, false, false) => 5e-3,
        (10..=13, false, false) => 0.08,
        (15 | 16, false, _) => 0.03,
        (17, false, false) => 0.2,
        (18, false, false) => 60.,
        (2..=4, false, true) => 2e-6,
        (5..=8, false, true) => 6e-6,
        (9, false, true) => 2e-4,
        (10..=13, false, true) => 1e-3,
        (17, false, true) => 1e-3,
        (18, false, true) => 0.6,
        _ => return None,
    })
}

/// The largest error of a restarted window over the bodies: position, rotation (quaternion component), velocity and
/// angular velocity, in the classes of [restart_tolerance].
fn restart_body_tolerance(event: bool, converged: bool) -> [f64; 4] {
    match (event, converged) {
        (true, _) => [4e-3, 0.013, 1.0, 6.6],
        (false, false) => [3e-4, 1e-3, 0.12, 0.8],
        (false, true) => [1e-5, 2e-5, 6e-3, 0.03],
    }
}

#[test]
fn restarted_replay_matches_the_compiled_vehicle_over_20_steps() {
    // Variant 0 holds the solver of ChVehicle (150 Barzilai-Borwein iterations), variant 1 2000 iterations. Every
    // window of variant 0 is stepped; for the cost of the 2000 iterations, variant 1 steps the event windows and every
    // fifth quiet window.
    for (variant, iterations) in [(0., 150), (1., 2000)] {
        restarted_replay(variant, iterations, variant == 1.);
    }
}

fn restarted_replay(variant: f64, iterations: usize, converged: bool) {
    let rows: Vec<Vec<f64>> = include_str!("wheeled-sync.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == variant)
        .map(|r| r[1..].to_vec())
        .collect();
    assert_eq!(rows.len(), STEPS / RESTART + 1);
    let first = state(&rows[0]);
    let mut s = scene(iterations);
    for &wheel in &s.car.car.wheels {
        assert!(s.world.set_tire_force_lag(wheel, true));
    }
    let bodies = body_map(&s, &first);
    let shafts = shaft_map(&s);
    let mut worst = [[0f64; OUTPUTS]; 2];
    let mut worst_body = [[0f64; 4]; 2];
    for pair in rows.windows(2) {
        let (from, to) = (state(&pair[0]), state(&pair[1]));
        assert_eq!(to.row[0], from.row[0] + RESTART as f64);
        let event = event_window(to.row[0]);
        if converged && !event && !(from.row[0] as usize).is_multiple_of(5 * RESTART) {
            continue;
        }
        let mut run = Scene {
            world: s.world.clone(),
            train: s.train.clone(),
            links: s.links.clone(),
            car: s.car.clone(),
        };
        load(&mut run, &from, &bodies, &shafts);
        advance(&mut run, &from);
        let actual = row(&run, to.row[0] as usize, None);
        // The function of the Pitman arm after 20 commands at the summed system times: value, rate and the time of
        // the last call equal the compiled ones exactly (ChFunctionSetpoint::SetSetpoint).
        let sign = pitman_sign(&mut run);
        let held = pitman(&mut run).setpoint().unwrap();
        assert_eq!(
            [held.value, held.rate, held.last_x],
            [sign * to.tail[1], sign * to.tail[2], to.tail[3]],
            "setpoint at step {}",
            to.row[0]
        );
        assert_eq!(actual[14], to.row[14], "gear at step {}", to.row[0]);
        for column in 2..19 {
            let error = (actual[column] - to.row[column]).abs();
            worst[usize::from(event)][column] = worst[usize::from(event)][column].max(error);
            if let Some(limit) = restart_tolerance(column, event, converged) {
                assert!(
                    error <= limit,
                    "column {column} after the window to step {}: {} vs {}",
                    to.row[0],
                    actual[column],
                    to.row[column]
                );
            }
        }
        let limits = restart_body_tolerance(event, converged);
        for (b, &(id, offset)) in to.bodies.chunks(BODY).zip(&bodies) {
            let r = &run.world.bodies()[id];
            let q = r.orientation * offset.conjugate();
            let sign = if q.w * b[4] < 0. { -1. } else { 1. };
            let errors = [
                (r.position - v3(&b[1..4])).norm(),
                [
                    q.w - sign * b[4],
                    q.x - sign * b[5],
                    q.y - sign * b[6],
                    q.z - sign * b[7],
                ]
                .iter()
                .fold(0f64, |m, e| m.max(e.abs())),
                (r.velocity - v3(&b[8..11])).norm(),
                (r.angular_velocity - v3(&b[11..14])).norm(),
            ];
            for ((w, e), limit) in worst_body[usize::from(event)]
                .iter_mut()
                .zip(errors)
                .zip(limits)
            {
                assert!(
                    e <= limit,
                    "body {id} after the window to step {}: {errors:?}",
                    to.row[0]
                );
                *w = w.max(e);
            }
        }
    }
    for (class, k) in [("quiet", 0), ("event", 1)] {
        eprintln!(
            "variant {variant}, restarted {class} windows, largest errors by column: {:?}",
            worst[k]
        );
        eprintln!(
            "variant {variant}, restarted {class} windows, body errors (position, rotation, velocity, angular velocity): {:?}",
            worst_body[k]
        );
    }
}
