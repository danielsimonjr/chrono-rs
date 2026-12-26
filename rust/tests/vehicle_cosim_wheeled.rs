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
    physics::BbContactSettings,
    powertrain::ShaftPowertrainSpec,
    shaft::SetpointState,
    vehicle_cosim::{
        dbp_output_line, frame_file, frame_filename,
        replay::{DbpSample, OpenLoopReplay, Trace},
        results_frame, BodyRecord, DataDriverInputs, DbpRig, DbpRigKind, ImposedSlipActuation,
        OutputRecords, TerrainForce, VehicleDriver, WheeledMbs, WheeledMbsNode, WheeledVehicleNode,
    },
    wheeled::{BodyMotion, VehicleSpec, VehicleState},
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
/// The free runs of 300 steps depart from the compiled ones by the noise of the 100-sweep Barzilai-Borwein solver,
/// which stops unconverged: each bound is two to three times the largest departure measured (native or Wasm). The compiled
/// node moves by more when its steering link starts 1e-13 to 1e-8 m off (32 runs of each case, the median and the
/// largest departure of the five cases): 1e-2 and 2.2e-2 m, 2.6e-3 and 5e-3 rad, 1.7e-2 and 3.7e-2 m/s, 2.5 and 6.7 rad/s at
/// the spindles, 9e-4 and 1.3e-2 rad/s at the engine motorshaft (`ChEngineShafts::GetMotorSpeed`, the motorshaft
/// speed itself, not relative to the engine block as the thermal engine sees it), 73 and 500 N·m. With 4096 sweeps the
/// two runs agree (see [CONVERGED_NODE] and [FREE_NODE]). The raw drawbar pull is the reaction of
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
        position: 4e-5,
        rotation: 6e-6,
        speed: 0.004,
        omega: 0.05,
        engine: 3e-6,
        torque: 8.5,
    },
    Bounds {
        position: 0.0002,
        rotation: 2e-5,
        speed: 0.05,
        omega: 0.9,
        engine: 2e-5,
        torque: 19.,
    },
    Bounds {
        position: 7e-5,
        rotation: 0.00013,
        speed: 0.038,
        omega: 0.2,
        engine: 0.00021,
        torque: 3.7,
    },
    Bounds {
        position: 9e-5,
        rotation: 0.00024,
        speed: 0.064,
        omega: 0.2,
        engine: 0.00019,
        torque: 4.,
    },
    Bounds {
        position: 5e-5,
        rotation: 6e-5,
        speed: 0.0055,
        omega: 0.13,
        engine: 0.00018,
        torque: 3.6,
    },
];
/// Case 1 is compared up to step 120 (0.12 s), before the brake input turns on. Under braking the spindle speeds
/// cross zero, where the sign of the ChLinkLockBrake torque follows the speed before the step, so a run of 100 sweeps
/// follows the solver noise there. The restarted and the converged runs below go through braking.
const BRAKE_FREE_STEPS: i32 = 120;
/// Spindle poses and velocities and the other values (chassis positions) sent by rank 0; it sends no forces.
const TRAFFIC: [[f64; 4]; 5] = [
    [0.0008, 0.28, 0., 2.7e-6],
    [0.001, 5.8, 0., 1.1e-5],
    [0.0004, 0.95, 0., 2.8e-5],
    [0.0004, 0.76, 0., 2.7e-5],
    [0.0004, 0.7, 0., 7.6e-6],
];
/// Carrier position and speed (m, m/s), slip, raw and filtered drawbar pull (N).
const DBP: [[f64; 4]; 5] = [
    [0., 0., 0., 0.],
    [0., 0., 0., 0.],
    [0.015, 0.0055, 150000., 4300.],
    [0.025, 0.014, 240000., 8000.],
    [0.0046, 0.0025, 0., 0.],
];
/// The records of OutputData at steps 150 and 300 against the B rows: position (m), rotation (rad) and velocity
/// (m/s) of the chassis and the spindles, and twice the quaternion derivative (rad/s). Case 1 ends before the first.
const OUTPUT: [[f64; 4]; 5] = [
    [1.5e-5, 0.0016, 0.018, 0.1],
    [0., 0., 0., 0.],
    [0.00035, 0.0022, 0.08, 0.53],
    [8e-5, 0.0006, 0.094, 0.57],
    [4e-5, 0.00028, 0.054, 0.31],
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
        let engine = (train.shafts[power.engine_motor].speed - row[23]).abs();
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

const RESTART_TABLE: &str = include_str!("vehicle-cosim-wheeled-restart.csv");

/// The compiled restart states of case 1 (100 sweeps) and of its converged run (4096 sweeps on rank 0) in
/// vehicle-cosim-wheeled-restart.csv: the trace, header and S rows of the run, and its X rows.
struct RestartCase {
    trace: Trace,
    header: Vec<f64>,
    states: Vec<Vec<f64>>,
    restarts: Vec<Vec<f64>>,
}

/// A case of the restart table as read: its M rows (the main filter), H row, S rows and X rows.
type RestartRows = (String, Vec<f64>, Vec<Vec<f64>>, Vec<Vec<f64>>);

fn restart_cases() -> Vec<RestartCase> {
    let main = cases().swap_remove(1);
    let mut out: Vec<RestartRows> = Vec::new();
    for line in RESTART_TABLE.lines() {
        let (kind, rest) = line.split_once(',').unwrap();
        let numbers = || {
            rest.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        };
        if kind == "C" {
            out.push(Default::default());
            continue;
        }
        let c = out.last_mut().unwrap();
        match kind {
            "M" => {
                c.0.push_str(line);
                c.0.push('\n');
            }
            "H" => c.1 = numbers(),
            "S" => c.2.push(numbers()),
            "X" => c.3.push(numbers()),
            _ => panic!("row kind {kind}"),
        }
    }
    assert_eq!(out.len(), 2);
    let mut cases = out.into_iter();
    let (_, _, _, restarts) = cases.next().unwrap();
    let first = RestartCase {
        trace: main.trace,
        header: main.header,
        states: main.states,
        restarts,
    };
    let (text, header, states, restarts) = cases.next().unwrap();
    let converged = RestartCase {
        trace: Trace::parse(&text).unwrap(),
        header,
        states,
        restarts,
    };
    vec![first, converged]
}

/// Each compiled body (the moving bodies of `GetBodies()`) in the node vehicle, found by its mass and its position
/// after `Initialize` (the X row of step 0).
fn node_bodies(node: &WheeledVehicleNode, x: &[f64]) -> Vec<usize> {
    let (world, _, car) = node.vehicle().unwrap();
    let count = x[11] as usize;
    (0..count)
        .map(|j| {
            let b = &x[13 + 14 * j..];
            let p = Vec3::new(b[1], b[2], b[3]);
            let found: Vec<usize> = car
                .body_range()
                .filter(|&id| {
                    let body = world.body(id).unwrap();
                    (body.mass() - b[0]).abs() <= 1e-9 * b[0] && (body.position - p).norm() < 1e-6
                })
                .collect();
            assert_eq!(found.len(), 1, "body of mass {} at {p:?}", b[0]);
            found[0]
        })
        .collect()
}

/// The Rust shaft of each compiled shaft (`sys->GetShafts()` order), as in wheeled_sync.rs: the compiled
/// ChShaftsDriveline4WD adds the rear differential box before the front one.
const NODE_SHAFTS: [usize; 15] = [0, 1, 2, 3, 4, 5, 6, 8, 7, 9, 10, 11, 12, 13, 14];
/// "Maximum Torque" of both HMMWV brake files (N·m): GetBrakeTorque over it is the braking input.
const NODE_MAX_BRAKE_TORQUE: f64 = 4000.;

/// The X row of a compiled step in the IDs and conventions of the port. The tires are on the tire nodes; the
/// throttle of the last Synchronize is the node's own (its driver depends on time only, so the replay holds the
/// compiled one).
fn node_state(node: &WheeledVehicleNode, bodies: &[usize], x: &[f64]) -> VehicleState {
    let (time, count, shafts) = (x[1], x[11] as usize, x[12] as usize);
    let v = |b: &[f64], i: usize| Vec3::new(b[i], b[i + 1], b[i + 2]);
    let at = 13 + 14 * count;
    // The port's steering drive prescribes the chassis angle relative to the arm: its setpoint is the negative
    // of the compiled one, which the vehicle Synchronize of the last step (at time - DT) set.
    let value = -x[2];
    VehicleState {
        bodies: bodies
            .iter()
            .enumerate()
            .map(|(j, &id)| {
                let b = &x[13 + 14 * j..];
                let motion = BodyMotion {
                    position: v(b, 1),
                    rotation: Quat::new(b[4], b[5], b[6], b[7]),
                    velocity: v(b, 8),
                    angular_velocity: v(b, 11),
                };
                (id, motion)
            })
            .collect(),
        shafts: (0..shafts)
            .map(|k| (NODE_SHAFTS[k], [x[at + 2 * k], x[at + 2 * k + 1]]))
            .collect(),
        tires: Vec::new(),
        brakes: x[at + 2 * shafts..]
            .iter()
            .map(|t| t / NODE_MAX_BRAKE_TORQUE)
            .collect(),
        gear: x[4] as i32,
        shift_elapsed: time - x[5],
        output_torque: x[6],
        throttle: node.last_inputs().throttle,
        steering: Some(SetpointState {
            value,
            rate: -x[3],
            clock: time,
            last_x: time - DT,
            updated: Some(value),
        }),
    }
}

/// Position (chassis reference frame and spindle heights), rotation, speed, spindle speeds (x velocity and omega),
/// engine speed and output torque of the node against an S row.
fn node_motion(node: &WheeledVehicleNode, row: &[f64]) -> [f64; 6] {
    let (world, train, car) = node.vehicle().unwrap();
    let frame = car.ref_frame(world).unwrap().frame;
    let spindles = [car.car.front.spindles(), car.car.rear.spindles()].concat();
    let omegas = car.spindle_omegas(train).unwrap();
    let mut position = (frame.position - Vec3::new(row[2], row[3], row[4])).norm();
    let mut omega = 0f64;
    for (i, &id) in spindles.iter().enumerate() {
        let b = world.body(id).unwrap();
        position = position.max((b.position.z - row[10 + 3 * i]).abs());
        omega = omega
            .max((b.velocity.x - row[11 + 3 * i]).abs())
            .max((omegas[i] - row[12 + 3 * i]).abs());
    }
    assert_eq!(
        car.gear(train).unwrap() as f64,
        row[22],
        "step {}: gear",
        row[0]
    );
    let power = car.power.as_ref().unwrap();
    [
        position,
        rotation_error(frame.rotation, Quat::new(row[5], row[6], row[7], row[8])),
        (car.speed(world).unwrap() - row[9]).abs(),
        omega,
        (train.shafts[power.engine_motor].speed - row[23]).abs(),
        (power.output_torque(train).unwrap() - row[24]).abs(),
    ]
}

/// The brake input turns on at 0.2 s: the windows that end after this step brake.
const BRAKING_FROM: i32 = 210;

/// The node through its recorded messages, restarted from the compiled state of rank 0 every tenth step (from the
/// tenth): the departure of each window of 10 steps from the next compiled state, and the traffic error. The sends
/// of rank 0 happen every tenth step, right after a restart, so they match to round-off.
/// With `restart` false the node keeps its own state after the first restart, at step 10.
fn restarted_node(case: &RestartCase, sweeps: usize, restart: bool) -> ([f64; 6], [f64; 4]) {
    let mut run = replay(1, &case.trace, vehicle());
    let node = &mut run.node.node.physics;
    let settings = BbContactSettings {
        max_iterations: sweeps,
        ..Default::default()
    };
    assert!(node.set_bb_contact_settings(settings));
    // GetMass after the tires, a quarter of it on each spindle, as in the run of the case.
    for i in 0..4 {
        assert!((4. * node.spindle_load(i) - case.header[0]).abs() <= MASS * case.header[0]);
    }
    let bodies = node_bodies(node, &case.restarts[0]);
    let rows: BTreeMap<i32, &Vec<f64>> = case.states.iter().map(|r| (r[0] as i32, r)).collect();
    let mut worst = [0f64; 6];
    let mut braked = false;
    for x in &case.restarts[1..] {
        let k = x[0] as i32;
        run.advance(k - run.steps, DT).unwrap();
        let node = &mut run.node.node.physics;
        assert!((node.vehicle().unwrap().0.time() - x[1]).abs() < 1e-12);
        if k > 10 {
            for (w, e) in worst.iter_mut().zip(node_motion(node, rows[&k])) {
                *w = w.max(e);
            }
            braked |= k > BRAKING_FROM && x[13 + 14 * x[11] as usize + 2 * x[12] as usize] > 0.;
        }
        if restart || k == 10 {
            let state = node_state(node, &bodies, x);
            node.restart_from(&state).unwrap();
        }
    }
    assert!(braked);
    let traffic = run.error().unwrap_or_else(|k| panic!("call {k} differs"));
    (worst, traffic)
}

/// Bounds of the restarted replays (motion values as [BOUNDS]) with the largest departure measured natively or in Wasm
/// beside each. With 100 sweeps on both sides (case 1) the solver stops unconverged: a compiled run whose steering
/// link starts one of these windows 1e-12 to 1e-8 m off leaves its own table by up to 3.2e-3 m, 1e-4 rad, 6.8e-3 m/s,
/// 2.2 rad/s, 5.1e-4 rad/s and 160 N·m.
const RESTARTED_NODE: Bounds = Bounds {
    position: 5.8e-4,
    rotation: 2.4e-4,
    speed: 6.3e-3,
    omega: 2.,
    engine: 8.3e-5,
    torque: 340.,
};
/// With 4096 sweeps on both sides (the converged run of case 1), over every window, through the changes of slope of
/// the driver inputs and through braking. What remains is the steering quaternion of HMMWV_Vehicle_4WD.json, whose
/// length is 1 + 2.5e-9: the port normalizes it.
const CONVERGED_NODE: Bounds = Bounds {
    position: 1.6e-9, // 3.2e-10
    rotation: 7e-10,  // 1.4e-10
    speed: 5e-9,      // 9.1e-10
    omega: 4e-6,      // 7.0e-7
    engine: 1.4e-9,   // 2.8e-10
    torque: 1e-4,     // 1.8e-5
};
/// The same run from step 10 to step 300 without a restart.
const FREE_NODE: Bounds = Bounds {
    position: 3.5e-9, // 7.5e-10
    rotation: 1.2e-9, // 2.5e-10
    speed: 5e-9,      // 9.9e-10
    omega: 2.5e-5,    // 5.0e-6
    engine: 1.5e-9,   // 3.1e-10
    torque: 9e-5,     // 1.8e-5
};

fn check(label: &str, e: [f64; 6], b: &Bounds) {
    let names = ["position", "rotation", "speed", "omega", "engine", "torque"];
    let bounds = [b.position, b.rotation, b.speed, b.omega, b.engine, b.torque];
    for ((name, e), bound) in names.iter().zip(e).zip(bounds) {
        assert!(e <= bound, "{label}: {name} error {e:e} above {bound:e}");
    }
}

#[test]
fn restarts_of_the_node_through_braking_match_the_compiled_node() {
    let cases = restart_cases();
    for (case, sweeps, bounds) in [
        (&cases[0], 100, &RESTARTED_NODE),
        (&cases[1], 4096, &CONVERGED_NODE),
    ] {
        let (motion, traffic) = restarted_node(case, sweeps, true);
        println!("restarted, {sweeps} sweeps: {motion:?} traffic {traffic:?}");
        check(&format!("restarted, {sweeps} sweeps"), motion, bounds);
        // The sends of rank 0 come right after a restart: the compiled state, to round-off.
        for e in traffic {
            assert!(e <= 1e-12, "restarted traffic {e:e}");
        }
    }
}

#[test]
fn the_converged_node_runs_through_braking_without_restarts() {
    let (motion, traffic) = restarted_node(&restart_cases()[1], 4096, false);
    println!("free, 4096 sweeps: {motion:?} traffic {traffic:?}");
    check("free, 4096 sweeps", motion, &FREE_NODE);
}
