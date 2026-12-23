//! Replays vehicle-cosim-wheeled.csv (src/tests/rust/vehicle-cosim-wheeled.sh): the compiled
//! ChVehicleCosimWheeledVehicleNode (JSON HMMWV with a shaft powertrain) as rank 0 of a six-rank co-simulation with
//! the rigid terrain node and four bypass tire nodes, in five cases: no driver, a ChDataDriver (SetDriver), and the
//! drawbar-pull rigs ImposedSlip (SET_ANG_VEL and SET_LIN_VEL) and ImposedAngVel. Rank 0 runs open loop: a
//! [WheeledMbsNode] over [WheeledVehicleNode] receives the recorded census, terrain data, tire information and tire
//! forces, and its sends (spindle locations, loads and states, chassis positions) are compared with the recorded
//! ones, with the vehicle state every tenth step and the rig output.
use chrono_rs::{
    driver::{DataDriver, DriverInputs},
    math::{Quat, Vec3},
    powertrain::ShaftPowertrainSpec,
    vehicle_cosim::{
        replay::{DbpSample, OpenLoopReplay, Trace},
        DataDriverInputs, DbpRig, DbpRigKind, ImposedSlipActuation, TerrainForce, VehicleDriver,
        WheeledMbs, WheeledMbsNode, WheeledVehicleNode,
    },
    wheeled::VehicleSpec,
};
use std::collections::BTreeMap;

const TABLE: &str = include_str!("vehicle-cosim-wheeled.csv");
const DT: f64 = 1e-3;
const PARTS: [&str; 8] = [
    "chassis/HMMWV_Chassis",
    "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear",
    "steering/HMMWV_PitmanArm",
    "driveline/HMMWV_Driveline4WD",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
];

/// Tolerances, declared before the comparison. Masses, inertias and loads come from the same sums (1e-12 relative).
/// The motion departs from the compiled run as the solver noise of the 100-sweep Barzilai-Borwein solver grows: rank 0
/// runs open loop on the recorded tire forces, so no contact stiffness pulls the port back to the compiled state.
/// Each bound is 1.25 times the largest departure measured in its case (native or Wasm) and records it. Case 1 brakes
/// from 0.12 s: the port's ChLinkLockBrake then departs by up to 2.2 rad/s in the spindle speeds and 100 N m in the
/// gearbox torque, where the same run without braking stays within 0.2 rad/s. The raw drawbar pull is the reaction of
/// the carrier motor in one step and jumps by up to 1e5 N between samples in the compiled run itself; its filtered
/// value is the rig's output.
struct Bounds {
    position: f64,
    rotation: f64,
    speed: f64,
    omega: f64,
    engine: f64,
    torque: f64,
}
const MASS: f64 = 1e-12;
const BOUNDS: [Bounds; 5] = [
    Bounds {
        position: 0.00072,
        rotation: 0.00061,
        speed: 0.002,
        omega: 0.039,
        engine: 0.049,
        torque: 3.1,
    },
    Bounds {
        position: 0.0034,
        rotation: 0.0047,
        speed: 0.013,
        omega: 3.5,
        engine: 0.051,
        torque: 320.0,
    },
    Bounds {
        position: 5.9e-05,
        rotation: 8.3e-05,
        speed: 0.018,
        omega: 0.085,
        engine: 0.0081,
        torque: 2.2,
    },
    Bounds {
        position: 0.00012,
        rotation: 0.00025,
        speed: 0.047,
        omega: 0.12,
        engine: 0.0077,
        torque: 3.7,
    },
    Bounds {
        position: 3.9e-05,
        rotation: 6.7e-05,
        speed: 0.0035,
        omega: 0.096,
        engine: 0.0074,
        torque: 2.9,
    },
];
/// Spindle poses and velocities and the other values (chassis positions) sent by rank 0; it sends no forces.
const TRAFFIC: [[f64; 4]; 5] = [
    [0.00087, 0.37, 0., 2e-05],
    [0.034, 6.2, 0., 0.00016],
    [0.0005, 0.36, 0., 2.9e-05],
    [0.00033, 0.74, 0., 2.2e-05],
    [0.00032, 0.39, 0., 4.7e-06],
];
/// Carrier position and speed (m, m/s), slip, raw and filtered drawbar pull (N).
const DBP: [[f64; 4]; 5] = [
    [0., 0., 0., 0.],
    [0., 0., 0., 0.],
    [0.009, 0.0032, 1.1e5, 3.2e3],
    [0.023, 0.013, 1.9e5, 6.3e3],
    [0.0034, 0.0018, 0., 0.],
];

fn data(path: &str) -> String {
    let file = format!(
        "{}/../data/vehicle/hmmwv/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn vehicle() -> WheeledVehicleNode {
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
    let mut node = WheeledVehicleNode::new(spec, Some(power));
    node.init_loc = Vec3::new(3., 0., 0.45);
    node.init_yaw = 0.3;
    node.compiled_quirks = true;
    node
}

/// The ChDataDriver entries of case 1: time, steering, throttle, braking, clutch.
const ENTRIES: [[f64; 5]; 5] = [
    [0.0, 0.0, 0.0, 0.0, 0.0],
    [0.05, 0.4, 0.9, 0.0, 0.0],
    [0.12, -0.6, 0.3, 0.0, 0.5],
    [0.2, -0.2, 0.0, 0.7, 0.0],
    [0.26, 0.3, 0.6, 0.1, 0.0],
];

fn data_driver() -> DataDriverInputs {
    let samples = ENTRIES
        .iter()
        .map(|e| {
            let inputs = DriverInputs {
                steering: e[1],
                throttle: e[2],
                brake: e[3],
                clutch: e[4],
            };
            (e[0], inputs)
        })
        .collect();
    DataDriverInputs::new(DataDriver::new(samples).unwrap())
}

fn rig(case: usize) -> Option<DbpRig> {
    let kind = match case {
        2 => DbpRigKind::ImposedSlip {
            actuation: ImposedSlipActuation::SetAngVel,
            base_vel: 6.,
            slip: 0.2,
        },
        3 => DbpRigKind::ImposedSlip {
            actuation: ImposedSlipActuation::SetLinVel,
            base_vel: 2.,
            slip: -0.1,
        },
        4 => DbpRigKind::ImposedAngVel {
            ang_vel: 4.,
            force_rate: 4000.,
        },
        _ => return None,
    };
    let mut rig = DbpRig::new(kind).unwrap();
    rig.dbp_filter_window = 0.02;
    rig.slip_filter_window = 0.05;
    assert!(rig.set_ramping_intervals(0.05, 0.1));
    // The force ramp of the compiled rig starts at 0.7 s.
    rig.compiled_quirks = true;
    Some(rig)
}

/// One case of the table: the trace of rank 0, the header and the state rows.
struct Case {
    trace: Trace,
    header: Vec<f64>,
    states: Vec<Vec<f64>>,
}

fn cases() -> Vec<Case> {
    let mut out: Vec<(String, Vec<f64>, Vec<Vec<f64>>)> = Vec::new();
    for line in TABLE.lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        let numbers = || {
            rest.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        };
        match kind {
            "C" => out.push((String::new(), Vec::new(), Vec::new())),
            "M" | "D" => {
                let c = out.last_mut().unwrap();
                c.0.push_str(line);
                c.0.push('\n');
            }
            "H" => out.last_mut().unwrap().1 = numbers(),
            "S" => out.last_mut().unwrap().2.push(numbers()),
            _ => panic!("row kind {kind}"),
        }
    }
    out.into_iter()
        .map(|(text, header, states)| Case {
            trace: Trace::parse(&text).unwrap(),
            header,
            states,
        })
        .collect()
}

fn replay(
    case: usize,
    trace: &Trace,
    node: WheeledVehicleNode,
) -> OpenLoopReplay<WheeledMbsNode<WheeledVehicleNode>> {
    let mut node = node;
    if case == 1 {
        node.set_driver(Box::new(data_driver()));
    }
    let mut mbs = WheeledMbsNode::new(node, DT).unwrap();
    mbs.dbp = rig(case);
    let mut run = OpenLoopReplay::new(mbs, trace.ranks[0].clone(), 10).unwrap();
    run.initialize().unwrap();
    run
}

fn rotation_error(a: Quat, b: Quat) -> f64 {
    let d = a.conjugate() * b;
    2. * Vec3::new(d.x, d.y, d.z).norm()
}

/// Largest errors of one case: position, rotation, speed, omega, engine, torque; the traffic kinds; the rig values.
fn run_case(case: usize, c: &Case, node: WheeledVehicleNode) -> ([f64; 6], [f64; 4], [f64; 4]) {
    let mut run = replay(case, &c.trace, node);
    let mbs = &run.node.node;
    let h = &c.header;
    for i in 0..4 {
        assert!((4. * mbs.physics.spindle_load(i) - h[0]).abs() <= MASS * h[0]);
    }
    let (world, _, car) = mbs.physics.vehicle().unwrap();
    let spindles = [car.car.front.spindles(), car.car.rear.spindles()].concat();
    for (i, &id) in spindles.iter().enumerate() {
        let b = world.body(id).unwrap();
        assert!(
            (b.mass() - h[1 + 2 * i]).abs() <= MASS * h[1 + 2 * i],
            "spindle {i} mass"
        );
        assert!(
            (b.inertia.y - h[2 + 2 * i]).abs() <= MASS * h[2 + 2 * i],
            "spindle {i} Iyy"
        );
    }
    let mut worst = [0f64; 6];
    let mut dbp = [0f64; 4];
    let samples: BTreeMap<i32, DbpSample> = c.trace.dbp.iter().map(|s| (s.step, *s)).collect();
    assert_eq!(samples.is_empty(), rig(case).is_none());
    for row in &c.states {
        let k = row[0] as i32;
        run.advance(k - run.steps, DT).unwrap();
        let mbs = &run.node.node;
        let (world, train, car) = mbs.physics.vehicle().unwrap();
        assert!((world.time() - row[1]).abs() < 1e-12);
        // GetChassisBody()->GetPos(), the position sent to the terrain node.
        assert_eq!(
            mbs.physics.chassis_position(),
            world.body(car.car.chassis.body).unwrap().position
        );
        let frame = car.ref_frame(world).unwrap().frame;
        let position = (frame.position - Vec3::new(row[2], row[3], row[4])).norm();
        let rotation = rotation_error(frame.rotation, Quat::new(row[5], row[6], row[7], row[8]));
        let speed = (car.speed(world).unwrap() - row[9]).abs();
        let omegas = car.spindle_omegas(train).unwrap();
        let (mut spindle, mut omega) = (0f64, 0f64);
        for (i, &id) in spindles.iter().enumerate() {
            let b = world.body(id).unwrap();
            // GetSpindleState, the state sent to the tire node.
            let state = mbs.physics.spindle_state(i);
            assert_eq!((state.pos, state.lin_vel), (b.position, b.velocity));
            spindle = spindle.max((b.position.z - row[10 + 3 * i]).abs());
            omega = omega.max((b.velocity.x - row[11 + 3 * i]).abs());
            omega = omega.max((omegas[i] - row[12 + 3 * i]).abs());
        }
        assert_eq!(
            car.gear(train).unwrap() as f64,
            row[22],
            "case {case} step {k}: gear"
        );
        let power = car.power.as_ref().unwrap();
        let engine = (power.engine_speed(train).unwrap() - row[23]).abs();
        let torque = (power.output_torque(train).unwrap() - row[24]).abs();
        for (w, e) in worst.iter_mut().zip([
            position.max(spindle),
            rotation,
            speed,
            omega,
            engine,
            torque,
        ]) {
            *w = w.max(e);
        }
        if let Some(s) = samples.get(&(k - 1)) {
            let rig = mbs.dbp.as_ref().unwrap();
            let (v, d) = rig.last_inputs();
            let m = mbs.physics.dbp_mechanism().unwrap();
            let x = world.body(m.carrier()).unwrap().position.x;
            assert_eq!(rig.ang_vel(), s.ang_vel);
            dbp[0] = dbp[0]
                .max((x - s.location).abs())
                .max((v - s.lin_vel).abs());
            dbp[1] = dbp[1]
                .max((rig.slip(v) - s.slip).abs())
                .max((rig.filtered_slip() - s.filtered_slip).abs());
            dbp[2] = dbp[2].max((d - s.dbp).abs());
            dbp[3] = dbp[3].max((rig.filtered_dbp() - s.filtered_dbp).abs());
        }
    }
    let traffic = run
        .error()
        .unwrap_or_else(|k| panic!("case {case}: call {k} differs"));
    (worst, traffic, dbp)
}

#[test]
fn the_node_runs_as_the_compiled_node_through_its_messages() {
    let cases = cases();
    assert_eq!(cases.len(), 5);
    for (case, c) in cases.iter().enumerate() {
        let (motion, traffic, dbp) = run_case(case, c, vehicle());
        println!("case {case}: motion {motion:?} traffic {traffic:?} rig {dbp:?}");
        let b = &BOUNDS[case];
        let names = ["position", "rotation", "speed", "omega", "engine", "torque"];
        let bounds = [b.position, b.rotation, b.speed, b.omega, b.engine, b.torque];
        for ((name, e), bound) in names.iter().zip(motion).zip(bounds) {
            assert!(
                e <= bound,
                "case {case}: {name} error {e:e} above {bound:e}"
            );
        }
        for (i, (e, bound)) in traffic.iter().zip(TRAFFIC[case]).enumerate() {
            assert!(
                *e <= bound,
                "case {case}: traffic kind {i} error {e:e} above {bound:e}"
            );
        }
        for (i, (e, bound)) in dbp.iter().zip(DBP[case]).enumerate() {
            assert!(
                *e <= bound,
                "case {case}: rig value {i} error {e:e} above {bound:e}"
            );
        }
    }
}

#[test]
fn invalid_calls_leave_the_node_unchanged() {
    let mut node = vehicle();
    // Nothing to step before InitializeMBS.
    assert!(node.advance(DT).is_err());
    assert_eq!(node.spindle_load(0), 0.);
    assert!(node.initialize_mbs([10., 4.], f64::NAN, &[]).is_err());
    assert!(node.vehicle().is_none());
    let rig = rig(4).unwrap();
    assert!(node.initialize_dbp_rig(&rig).is_err());
    assert_eq!(node.initialize_mbs([10., 4.], 0., &[]), Ok(4));
    let before = format!("{:?}", node.vehicle().unwrap().0.bodies());
    // A missing tire or a mass that is not positive applies nothing and fails the next step.
    for info in [
        vec![[40., 0.47, 0.25]; 3],
        vec![
            [40., 0.47, 0.25],
            [0., 0.47, 0.25],
            [40., 0.47, 0.25],
            [40., 0.47, 0.25],
        ],
    ] {
        let mut bad = node.clone();
        bad.apply_tire_info(&info);
        assert_eq!(format!("{:?}", bad.vehicle().unwrap().0.bodies()), before);
        assert!(bad.advance(DT).is_err());
        assert_eq!(format!("{:?}", bad.vehicle().unwrap().0.bodies()), before);
        // Valid information afterwards applies and clears the failure.
        bad.apply_tire_info(&[[40., 0.47, 0.25]; 4]);
        assert_ne!(format!("{:?}", bad.vehicle().unwrap().0.bodies()), before);
        assert!(bad.advance(DT).is_ok());
    }
    node.apply_tire_info(&[[40., 0.47, 0.25]; 4]);
    for h in [0., -1e-3, f64::NAN] {
        let bodies = format!("{:?}", node.vehicle().unwrap().0.bodies());
        assert!(node.advance(h).is_err());
        assert_eq!(format!("{:?}", node.vehicle().unwrap().0.bodies()), bodies);
    }
    // A non-finite spindle force fails the step and keeps the state.
    let mut bad = node.clone();
    let bodies = format!("{:?}", bad.vehicle().unwrap().0.bodies());
    bad.apply_spindle_force(
        0,
        &TerrainForce {
            force: Vec3::new(f64::NAN, 0., 0.),
            ..Default::default()
        },
    );
    assert!(bad.advance(DT).is_err());
    assert_eq!(format!("{:?}", bad.vehicle().unwrap().0.bodies()), bodies);
    // An out-of-range spindle is ignored.
    node.apply_spindle_force(9, &TerrainForce::default());
    // Driver inputs out of range are clamped, as ChDriver::SetThrottle does.
    let mut bad = node.clone();
    bad.set_driver(Box::new(DataDriverInputs::new(
        DataDriver::new(vec![(
            0.,
            DriverInputs {
                throttle: 2.,
                ..DriverInputs::default()
            },
        )])
        .unwrap(),
    )));
    assert!(bad.advance(DT).is_ok(), "a throttle above 1 is clamped");
    // A rig attaches once; the second leaves the node as it was.
    let mut rigged = node.clone();
    rigged.initialize_dbp_rig(&rig).unwrap();
    let state = format!("{:?}", rigged.vehicle().unwrap().0.bodies());
    assert!(rigged.initialize_dbp_rig(&rig).is_err());
    assert_eq!(format!("{:?}", rigged.vehicle().unwrap().0.bodies()), state);
    assert_eq!(
        rigged.vehicle().unwrap().0.bodies().len(),
        node.vehicle().unwrap().0.bodies().len() + 2
    );
}

#[test]
fn driver_inputs_lag_one_step_and_the_rig_drives_the_axles() {
    let ready = || {
        let mut node = vehicle();
        node.compiled_quirks = false;
        assert_eq!(node.initialize_mbs([20., 6.], 0., &[]), Ok(4));
        node.apply_tire_info(&[[37.6, 0.4699, 0.254]; 4]);
        node
    };
    // Without a driver: throttle 0.5.
    let mut node = ready();
    node.advance(DT).unwrap();
    assert_eq!(
        node.last_inputs(),
        DriverInputs {
            throttle: 0.5,
            ..DriverInputs::default()
        }
    );
    // With a driver, each step takes the inputs of the previous synchronization: zero at first.
    node.set_driver(Box::new(data_driver()));
    node.advance(DT).unwrap();
    assert_eq!(node.last_inputs(), DriverInputs::default());
    let mut want = data_driver();
    want.synchronize(DT);
    node.advance(DT).unwrap();
    assert_eq!(node.last_inputs(), want.inputs());
    assert!(node.last_inputs().throttle > 0.);
    assert_eq!(node.driver().unwrap().inputs(), {
        want.synchronize(2. * DT);
        want.inputs()
    });
    // A rig replaces the driver: zero inputs, the driveline disconnected and the axles at minus the motor speed.
    let rig = {
        let mut r = rig(2).unwrap();
        r.initialize(0.4699, DT).unwrap();
        r
    };
    for quirks in [false, true] {
        let mut node = ready();
        node.compiled_quirks = quirks;
        node.set_driver(Box::new(data_driver()));
        node.initialize_dbp_rig(&rig).unwrap();
        assert!(node.driver().is_none());
        assert!(node.vehicle().unwrap().2.is_driveline_disconnected());
        let motor = node.dbp_motor().unwrap();
        assert_eq!(motor, rig.motor_function());
        for _ in 0..100 {
            node.advance(DT).unwrap();
            assert_eq!(node.last_inputs(), DriverInputs::default());
        }
        let (world, train, car) = node.vehicle().unwrap();
        // The last step set the axle shafts at the motor speed of t = 0.099 s, minus it by default.
        let omegas = car.spindle_omegas(train).unwrap();
        let spindle = world.body(car.car.front.spindles()[0]).unwrap();
        let left = spindle.orientation.rotate(Vec3::Y);
        let spin = spindle.angular_velocity.dot(left);
        assert!(motor.value(0.099) > 2.5, "{}", motor.value(0.099));
        if quirks {
            assert!(omegas.iter().all(|&w| w > 1.), "{omegas:?}");
            assert!(
                spin < -1.,
                "the compiled sign spins the wheels backward: {spin}"
            );
        } else {
            assert!(omegas.iter().all(|&w| w < -1.), "{omegas:?}");
            assert!(spin > 1., "the wheels roll forward: {spin}");
        }
        // SetDriver after the rig replaces the rig's driver, as in the C++.
        node.set_driver(Box::new(data_driver()));
        assert!(node.dbp_motor().is_none());
    }
}

#[test]
fn the_documented_axle_direction_departs_from_the_compiled_trace() {
    let cases = cases();
    let mut node = vehicle();
    node.compiled_quirks = false;
    let (motion, traffic, _) = run_case(2, &cases[2], node);
    let b = &BOUNDS[2];
    assert!(
        motion[3] > 10. * b.omega && traffic[1] > 10. * TRAFFIC[2][1],
        "{motion:?} {traffic:?}"
    );
}
