//! Replays vehicle-cosim-wheeled.csv (src/tests/rust/vehicle-cosim-wheeled.sh): the compiled
//! ChVehicleCosimWheeledVehicleNode (JSON HMMWV with a shaft powertrain) as rank 0 of a six-rank co-simulation with
//! the rigid terrain node and four bypass tire nodes, in five cases: no driver, a ChDataDriver (SetDriver), and the
//! drawbar-pull rigs ImposedSlip (SET_ANG_VEL and SET_LIN_VEL) and ImposedAngVel. Rank 0 runs open loop: a
//! [WheeledMbsNode] over [WheeledVehicleNode] receives the recorded census, terrain data, tire information and tire
//! forces, and its sends (spindle locations, loads and states, chassis positions) are compared with the recorded
//! ones, with the vehicle state every tenth step and the rig output.
use chrono_rs::{
    driver::{DataDriver, DriverInputs},
    math::{Frame, Quat, Vec3},
    powertrain::ShaftPowertrainSpec,
    vehicle_cosim::{
        dbp_output_line, frame_file, frame_filename,
        replay::{DbpSample, OpenLoopReplay, Trace},
        results_frame, BodyRecord, DataDriverInputs, DbpRig, DbpRigKind, ImposedSlipActuation,
        OutputRecords, TerrainForce, VehicleDriver, WheeledMbs, WheeledMbsNode, WheeledVehicleNode,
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
/// Each bound is 1.25 times the largest departure measured in its case (native or Wasm) and records it. The compiled
/// node departs from itself by more when only the sweeps of rank 0 change from 100 to 4096 (the closed loop, every
/// case): 0.006 to 0.018 m, 1 to 2.9 rad/s at the spindles, 0.008 to 0.023 m/s, 2 to 68 N·m and 0.13 to 1.5 rad/s in
/// the output rates; only the engine speed moves less there (1e-4 to 2e-3 rad/s) than the port departs. Case 1 is
/// compared until it brakes at 0.12 s (see [BRAKE_FREE_STEPS]). The raw drawbar pull is the reaction of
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
        speed: 0.0031,
        omega: 0.053,
        engine: 0.049,
        torque: 5.1,
    },
    Bounds {
        position: 0.00064,
        rotation: 0.00012,
        speed: 0.0058,
        omega: 0.76,
        engine: 0.051,
        torque: 6.0,
    },
    Bounds {
        position: 5.3e-05,
        rotation: 8.3e-05,
        speed: 0.025,
        omega: 0.22,
        engine: 0.0063,
        torque: 4.1,
    },
    Bounds {
        position: 8.8e-05,
        rotation: 0.00022,
        speed: 0.048,
        omega: 0.15,
        engine: 0.0079,
        torque: 3.8,
    },
    Bounds {
        position: 4.2e-05,
        rotation: 0.00012,
        speed: 0.0052,
        omega: 0.074,
        engine: 0.0052,
        torque: 3.6,
    },
];
/// Case 1 up to step 120 (0.12 s), before the brake input turns on: the same
/// motion values within 1.25 times the largest departure measured there
/// (native or Wasm). The free run of case 1 ends there; the bounds of case 1
/// above hold up to that step. Under braking the spindle speeds cross zero,
/// where the sign of the ChLinkLockBrake torque follows the speed before the
/// step, so the open loop follows the solver noise: with the brake lag of the
/// compiled node (the torque of the last Update) the traffic of the whole
/// case departs by 3.7 and the output velocities by 0.18 m/s, without it by
/// 7.2 and 0.11 m/s. The brake lag is checked from restarted compiled states
/// in wheeled_sync.rs (the_braking_window_needs_the_brake_lag).
const BRAKE_FREE_STEPS: i32 = 120;
const BEFORE_BRAKING: Bounds = Bounds {
    position: 0.00064,
    rotation: 0.00012,
    speed: 0.0058,
    omega: 0.76,
    engine: 0.051,
    torque: 6.0,
};
/// Spindle poses and velocities and the other values (chassis positions) sent by rank 0; it sends no forces.
const TRAFFIC: [[f64; 4]; 5] = [
    [0.0018, 0.34, 0., 2e-05],
    [0.018, 3.4, 0., 9.9e-05],
    [0.00037, 1.1, 0., 2.2e-05],
    [0.00034, 0.66, 0., 3.9e-05],
    [0.0003, 0.39, 0., 5.6e-06],
];
/// Carrier position and speed (m, m/s), slip, raw and filtered drawbar pull (N).
const DBP: [[f64; 4]; 5] = [
    [0., 0., 0., 0.],
    [0., 0., 0., 0.],
    [0.013, 0.0046, 140000.0, 4200.0],
    [0.025, 0.014, 180000.0, 9500.0],
    [0.0056, 0.003, 0., 0.],
];
/// The records of OutputData at steps 150 and 300 against the B rows: position (m), rotation (rad) and velocity
/// (m/s) of the chassis and the spindles, and twice the quaternion derivative (rad/s). The spindle angles drift
/// with the spindle speeds of the open loop.
const OUTPUT: [[f64; 4]; 5] = [
    [0.00099, 0.0039, 0.019, 0.094],
    [0.0082, 0.067, 0.15, 1.8],
    [0.00027, 0.0017, 0.049, 0.38],
    [5.5e-05, 0.00021, 0.053, 0.3],
    [5.4e-05, 0.00036, 0.032, 0.24],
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
    /// B rows: the states of OutputData.
    outputs: Vec<Vec<f64>>,
    /// R rows: the lines of results.dat without the timer lines.
    results: Vec<String>,
    /// F rows: frame number and line of a frame file.
    frames: Vec<(usize, String)>,
    /// P rows: DBP.dat.
    dbp_lines: Vec<String>,
}

#[derive(Default)]
struct Rows {
    text: String,
    header: Vec<f64>,
    states: Vec<Vec<f64>>,
    outputs: Vec<Vec<f64>>,
    results: Vec<String>,
    frames: Vec<(usize, String)>,
    dbp_lines: Vec<String>,
}

fn cases() -> Vec<Case> {
    let mut out: Vec<Rows> = Vec::new();
    for line in TABLE.lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        let numbers = || {
            rest.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        };
        if kind == "C" {
            out.push(Rows::default());
            continue;
        }
        let c = out.last_mut().unwrap();
        match kind {
            "M" | "D" => {
                c.text.push_str(line);
                c.text.push('\n');
            }
            "H" => c.header = numbers(),
            "S" => c.states.push(numbers()),
            "B" => c.outputs.push(numbers()),
            // The tokens of the files with their C++ delimiters: two spaces in results.dat and
            // DBP.dat, a space in the frame files, a trailing delimiter in the last two.
            "R" => c.results.push(rest.replace(',', "  ")),
            "F" => {
                let (frame, text) = rest.split_once(',').unwrap();
                c.frames
                    .push((frame.parse().unwrap(), text.replace(',', " ") + " "));
            }
            "P" => c.dbp_lines.push(rest.replace(',', "  ") + "  "),
            _ => panic!("row kind {kind}"),
        }
    }
    out.into_iter()
        .map(|r| Case {
            trace: Trace::parse(&r.text).unwrap(),
            header: r.header,
            states: r.states,
            outputs: r.outputs,
            results: r.results,
            frames: r.frames,
            dbp_lines: r.dbp_lines,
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

/// The records of a B row: frame, time, reference position and rotation,
/// then position, rotation, velocity and quaternion derivative of the
/// chassis and the four spindles.
fn records(row: &[f64]) -> OutputRecords {
    let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
    let q = |i: usize| Quat::new(row[i], row[i + 1], row[i + 2], row[i + 3]);
    let body = |k: usize| {
        let i = 9 + 14 * k;
        BodyRecord {
            pos: v(i),
            rot: q(i + 3),
            pos_dt: v(i + 7),
            rot_dt: q(i + 10),
        }
    };
    OutputRecords {
        time: row[1],
        reference: Frame {
            position: v(2),
            rotation: q(5),
        },
        bodies: [body(0), body(1), body(2), body(3), body(4)],
    }
}

fn rotation_error(a: Quat, b: Quat) -> f64 {
    let d = a.conjugate() * b;
    2. * Vec3::new(d.x, d.y, d.z).norm()
}

/// Largest errors of one case: position, rotation, speed, omega, engine, torque; the traffic kinds; the rig values;
/// the output records.
fn run_case(
    case: usize,
    c: &Case,
    node: WheeledVehicleNode,
) -> ([f64; 6], [f64; 4], [f64; 4], [f64; 4]) {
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
    let mut output = [0f64; 4];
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
        if case == 1 && k == BRAKE_FREE_STEPS {
            println!("case 1 before braking: {worst:?}");
            let b = &BEFORE_BRAKING;
            let bounds = [b.position, b.rotation, b.speed, b.omega, b.engine, b.torque];
            for (e, bound) in worst.iter().zip(bounds) {
                assert!(
                    *e <= bound,
                    "case 1 before braking: error {e:e} above {bound:e}"
                );
            }
            // The free run of case 1 ends where braking starts: see BRAKE_FREE_STEPS.
            break;
        }
        // OutputData every 150 steps: the records of the frame files.
        if k % 150 == 0 {
            let ours = mbs.physics.output_records().unwrap();
            let theirs = records(&c.outputs[(k / 150 - 1) as usize]);
            assert_eq!(ours.time, world.time());
            assert_eq!(ours.reference, frame);
            for (a, b) in ours.bodies.iter().zip(&theirs.bodies) {
                output[0] = output[0].max((a.pos - b.pos).norm());
                output[1] = output[1].max(rotation_error(a.rot, b.rot));
                let (p, q) = (a.rot_dt, b.rot_dt);
                let d = [p.w - q.w, p.x - q.x, p.y - q.y, p.z - q.z];
                let rate = 2. * d.iter().map(|x| x * x).sum::<f64>().sqrt();
                output[2] = output[2].max((a.pos_dt - b.pos_dt).norm());
                output[3] = output[3].max(rate);
            }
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
    (worst, traffic, dbp, output)
}

#[test]
fn the_node_runs_as_the_compiled_node_through_its_messages() {
    let cases = cases();
    assert_eq!(cases.len(), 5);
    for (case, c) in cases.iter().enumerate() {
        let (motion, traffic, dbp, output) = run_case(case, c, vehicle());
        println!(
            "case {case}: motion {motion:?} traffic {traffic:?} rig {dbp:?} output {output:?}"
        );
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
        for (i, (e, bound)) in output.iter().zip(OUTPUT[case]).enumerate() {
            assert!(
                *e <= bound,
                "case {case}: output record value {i} error {e:e} above {bound:e}"
            );
        }
    }
}

/// The text of the output files is exact for the states of the compiled
/// node (B rows): results.dat without its wall-clock timer lines, the frame
/// files and DBP.dat.
#[test]
fn output_files_print_as_the_compiled_node() {
    let mut lines = 0;
    for (case, c) in cases().iter().enumerate() {
        assert_eq!(c.outputs.len(), 2, "case {case}");
        for (f, row) in c.outputs.iter().enumerate() {
            assert_eq!(row[0] as usize, f);
            let rec = records(row);
            let text = results_frame(&rec, [0.; 4]).unwrap();
            let ours: Vec<&str> = text.lines().collect();
            assert_eq!(ours.len(), 7);
            assert_eq!(
                ours[..6],
                c.results[6 * f..6 * f + 6],
                "case {case} frame {f}"
            );
            assert_eq!(ours[6], ["0.0000000e+00"; 4].join("  "));
            let theirs: Vec<&str> = c
                .frames
                .iter()
                .filter(|(n, _)| *n == f + 1)
                .map(|(_, l)| l.as_str())
                .collect();
            let file = frame_file(&rec).unwrap();
            assert_eq!(file, theirs.join("\n") + "\n", "case {case} frame {f}");
            lines += 13;
        }
        assert_eq!(c.dbp_lines.len(), if rig(case).is_some() { 2 } else { 0 });
        for line in &c.dbp_lines {
            let time: f64 = line.split_whitespace().next().unwrap().parse().unwrap();
            let step = (time / DT).round() as i32 - 1;
            let s = c.trace.dbp.iter().find(|s| s.step == step).unwrap();
            let values = [
                time,
                s.lin_vel,
                s.ang_vel,
                s.slip,
                s.filtered_slip,
                s.dbp,
                s.filtered_dbp,
            ];
            assert_eq!(dbp_output_line(values), format!("{line}\n"), "case {case}");
            lines += 1;
        }
    }
    assert_eq!(frame_filename(0), "data_00001.dat");
    assert_eq!(frame_filename(u32::MAX), "data_4294967296.dat");
    let mut rec = records(&cases()[0].outputs[0]);
    let timers = results_frame(&rec, [1.5e-3, 0., 2e-4, 1.]).unwrap();
    assert!(timers.ends_with("1.5000000e-03  0.0000000e+00  2.0000000e-04  1.0000000e+00\n"));
    assert!(results_frame(&rec, [f64::NAN, 0., 0., 0.]).is_none());
    rec.bodies[2].pos.y = f64::INFINITY;
    assert!(frame_file(&rec).is_none() && results_frame(&rec, [0.; 4]).is_none());
    println!("{lines} output lines equal to the compiled node");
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
    let (motion, traffic, _, _) = run_case(2, &cases[2], node);
    let b = &BOUNDS[2];
    assert!(
        motion[3] > 10. * b.omega && traffic[1] > 10. * TRAFFIC[2][1],
        "{motion:?} {traffic:?}"
    );
}

/// The synchronization times and the advanced time of a driver, shared with
/// the test after the node takes the driver.
#[derive(Clone, Debug)]
struct Recording(std::sync::Arc<std::sync::Mutex<(Vec<f64>, f64)>>);

impl VehicleDriver for Recording {
    fn inputs(&self) -> DriverInputs {
        DriverInputs {
            steering: 0.1,
            throttle: 0.2,
            brake: 0.,
            clutch: 0.5,
        }
    }
    fn synchronize(&mut self, time: f64) {
        self.0.lock().unwrap().0.push(time);
    }
    fn advance(&mut self, step: f64) {
        self.0.lock().unwrap().1 += step;
    }
    fn clone_box(&self) -> Box<dyn VehicleDriver> {
        Box::new(self.clone())
    }
}

#[test]
fn the_node_synchronizes_and_advances_its_driver_each_step() {
    // ChDataDriver passes the clutch column: 0.5 at its entry time.
    let mut data = data_driver();
    data.synchronize(0.12);
    assert_eq!(data.inputs().clutch, 0.5);
    let mut node = vehicle();
    assert_eq!(node.initialize_mbs([20., 6.], 0., &[]), Ok(4));
    node.apply_tire_info(&[[37.6, 0.4699, 0.254]; 4]);
    let shared = Recording(Default::default());
    node.set_driver(Box::new(shared.clone()));
    node.advance(DT).unwrap();
    node.advance(DT / 2.).unwrap();
    // PreAdvance synchronizes at the time before the step; PostAdvance
    // advances by the step.
    assert_eq!(shared.0.lock().unwrap().0, [0., DT]);
    assert_eq!(shared.0.lock().unwrap().1, DT + DT / 2.);
    assert_eq!(node.last_inputs(), shared.inputs());
    // A refused step leaves the driver as it was.
    assert!(node.advance(f64::NAN).is_err());
    assert_eq!(shared.0.lock().unwrap().0.len(), 2);
}
