//! ChVehicleCosimViperNode and ChVehicleCosimCuriosityNode against
//! src/tests/rust/vehicle-cosim-rover.sh: the real rover nodes (rank 0) with
//! ChVehicleCosimTerrainNodeRigid (rank 1) and one ChVehicleCosimTireNodeBypass
//! per wheel, recorded through one exchange. Here all ranks compute: RoverNode
//! behind WheeledMbsNode, RigidTerrain and BypassTire, run by vehicle_cosim::Serial
//! through the initialization and the synchronization of step 0 (the rover
//! does not step, and the C++ advance sends nothing). Every message of every
//! rank is compared with the trace.
//!
//! Tolerances, declared before the comparison: spindle poses are frame
//! compositions of the rover pose (1e-14 m and quaternion units; Chrono leaves
//! 5e-17 in quaternion components that are zero here); velocities are zero and
//! forces of step 0 are zero (exact); the spindle loads, the chassis position
//! (its center of mass) and the other values come from mesh mass properties,
//! which robot_viper.rs and robot_curiosity.rs match to 1e-11.
use chrono_rs::cxx_text::{scientific_point, stream};
use chrono_rs::math::Vec3;
use chrono_rs::robot::curiosity::Chassis;
use chrono_rs::robot::rover::DriveMode;
use chrono_rs::vehicle_cosim::replay::{
    traffic_error, OpenLoopReplay, Recorder, Trace, TraceTolerance, Traffic,
};
use chrono_rs::vehicle_cosim::*;

const TOL: TraceTolerance = TraceTolerance {
    pose: 1e-14,
    velocity: 0.,
    force: 0.,
    other: 1e-11,
};

fn viper_meshes() -> Vec<String> {
    [
        include_str!("../../data/robot/viper/col/viper_chassis.obj"),
        include_str!("../../data/robot/viper/col/viper_wheel.obj"),
        include_str!("../../data/robot/viper/col/viper_L_up_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_R_up_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_L_bt_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_R_bt_sus.obj"),
        include_str!("../../data/robot/viper/col/viper_L_steer.obj"),
        include_str!("../../data/robot/viper/col/viper_R_steer.obj"),
    ]
    .map(String::from)
    .to_vec()
}

fn curiosity_meshes() -> Vec<String> {
    [
        include_str!("../../data/robot/curiosity/col/curiosity_F_L_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_F_R_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_B_L_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_B_R_arm.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_balancer.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_bar_L.obj"),
        include_str!("../../data/robot/curiosity/col/curiosity_bar_R.obj"),
    ]
    .map(String::from)
    .to_vec()
}

fn rover(kind: RoverKind) -> RoverNode {
    let meshes = match kind {
        RoverKind::Viper => viper_meshes(),
        RoverKind::Curiosity(_) => curiosity_meshes(),
    };
    let mut r = RoverNode::new(kind, meshes).unwrap();
    r.init_loc = Vec3::new(1., 0.5, 0.6);
    r.init_yaw = 0.3;
    r
}

fn terrain() -> TerrainNode<RigidTerrain> {
    let spec = include_str!("../../data/vehicle/cosim/terrain/rigid.json");
    let mut t = RigidTerrain::from_json(spec, true).unwrap();
    (t.length, t.width, t.step_size) = (6., 2., 1e-3);
    let mut node = TerrainNode::new(t, 6., 2.).unwrap();
    node.path = straight_path(4.);
    node
}

// One exchange of all ranks; returns the traffic of each rank and the rover.
fn run(kind: RoverKind) -> (Vec<Vec<Traffic>>, RoverNode) {
    let mut mbs = Recorder::new(WheeledMbsNode::new(rover(kind), 1e-3).unwrap());
    let mut terrain = Recorder::new(terrain());
    let mut tires: Vec<_> = (0..kind.wheels() as u32)
        .map(|i| Recorder::new(TireNode::new(BypassTire::new(10., 0.25, 0.2).unwrap(), i).unwrap()))
        .collect();
    {
        let mut nodes: Vec<&mut dyn Participant> = vec![&mut mbs, &mut terrain];
        nodes.extend(tires.iter_mut().map(|t| t as &mut dyn Participant));
        let mut s = Serial::new(&nodes).unwrap();
        s.initialize(&mut nodes).unwrap();
        s.synchronize(&mut nodes, 0, 0.).unwrap();
        // One step of the rover without a terrain force; robot_rover.rs compares the motion with the C++.
        s.advance(&mut nodes, 1e-3).unwrap();
    }
    let mut traffic = vec![mbs.traffic, terrain.traffic];
    traffic.extend(tires.into_iter().map(|t| t.traffic));
    (traffic, mbs.node.physics)
}

#[test]
fn rover_nodes_reproduce_the_compiled_exchange() {
    for (kind, csv, messages) in [
        (
            RoverKind::Viper,
            include_str!("vehicle-cosim-viper.csv"),
            108,
        ),
        (
            RoverKind::Curiosity(Chassis::FullRover),
            include_str!("vehicle-cosim-curiosity.csv"),
            154,
        ),
    ] {
        let trace = Trace::parse(csv).unwrap();
        let (got, rover) = run(kind);
        assert_eq!(trace.ranks.len(), 2 + kind.wheels());
        assert_eq!(trace.ranks.iter().map(Vec::len).sum::<usize>(), messages);
        let mut worst = [0f64; 4];
        for (r, (g, w)) in got.iter().zip(&trace.ranks).enumerate() {
            let e = traffic_error(g, w)
                .unwrap_or_else(|k| panic!("{kind:?} rank {r}: call {k} differs"));
            assert!(TOL.admits(&e), "{kind:?} rank {r}: {e:?}");
            worst = std::array::from_fn(|i| worst[i].max(e[i]));
        }
        eprintln!("{kind:?}: largest errors {worst:?}");
        // Step 0 sends no terrain force; the point is the wheel center of mass.
        let f = rover.spindle_forces();
        assert_eq!(f.len(), kind.wheels());
        assert!(f.iter().all(|f| f.force == Vec3::ZERO));
        let parts = rover.parts();
        assert_eq!(
            f[0].point,
            parts[if kind == RoverKind::Viper { 1 } else { 12 }].com
        );
    }
}

#[test]
fn rover_rejections_leave_the_node_unchanged() {
    assert!(RoverNode::new(RoverKind::Viper, curiosity_meshes()).is_none());
    let mut bad = viper_meshes();
    bad[1] = "not a mesh".into();
    let mut node = RoverNode::new(RoverKind::Viper, bad).unwrap();
    assert!(node.initialize_mbs([6., 2.], 0., &[]).is_err());
    assert!(node.parts().is_empty() && node.spindle_load(0) == 0.);
    let mut node = rover(RoverKind::Viper);
    node.init_yaw = f64::NAN;
    assert!(node.initialize_mbs([6., 2.], 0., &[]).is_err() && node.parts().is_empty());
    node.init_yaw = 0.;
    assert_eq!(node.initialize_mbs([6., 2.], 0., &[]), Ok(4));
    let parts = node.parts().len();
    assert!(matches!(
        node.initialize_mbs([6., 2.], 1., &[]),
        Err(CosimError::Phase(_))
    ));
    assert_eq!(node.parts().len(), parts);
    assert_eq!(node.spindle_state(9), BodyState::default());
    let mut big = curiosity_meshes();
    big[0] = " ".repeat(rover::MAX_ROVER_MESH_BYTES + 1);
    assert!(RoverNode::new(RoverKind::Curiosity(Chassis::Scarecrow), big).is_none());
}

// The dynamic run of src/tests/rust/vehicle-cosim-rig-node.sh with scripted
// terrain and tire ranks (cases 4 to 8, vehicle-cosim-rover-node.csv).
const NODES: &str = include_str!("vehicle-cosim-rover-node.csv");
const STEP: f64 = 1e-3;

// The compiled solve runs 4096 sweeps to 1e-14: 40000 sweeps move the bodies of the
// Viper by 7e-11 (m, m/s, rad/s) and those of the Curiosity by 8e-9. The Rust solve
// stops at 1e-10 per joint row; the redundant differential loops of the Curiosity
// stall it above that (robot_curiosity_step.rs). Measured: Viper 1e-14 m, 6.6e-11 m/s
// and rad/s; Curiosity 8.6e-11 m, 1.4e-6 rad/s.
const VIPER_STEPS: TraceTolerance = TraceTolerance {
    pose: 1e-13,
    velocity: 5e-10,
    force: 0.,
    other: 1e-13,
};
const CURIOSITY_STEPS: TraceTolerance = TraceTolerance {
    pose: 8e-10,
    velocity: 1e-5,
    force: 0.,
    other: 8e-10,
};
// The drawbar pull in N: the 5e-10 m/s of the motor row on the 441 kg of the rover
// and its carrier over the substep of 0.3 ms.
const RIG_FORCE: f64 = 8e-4;

/// The rows of a scene, by their letter, without it.
fn rows(scene: usize, letter: &str) -> Vec<Vec<&'static str>> {
    let mut at = None;
    let mut out = Vec::new();
    for line in NODES.lines() {
        let mut fields = line.split(',');
        let head = fields.next().unwrap();
        if head == "C" {
            at = fields.next().unwrap().parse().ok();
        } else if at == Some(scene) && head == letter {
            out.push(fields.collect());
        }
    }
    out
}

fn numbers(row: &[&str]) -> Vec<f64> {
    row.iter().map(|v| v.parse().unwrap()).collect()
}

fn drawbar(kind: DbpRigKind) -> DbpRig {
    let mut rig = DbpRig::new(kind).unwrap();
    // The force ramp starts after the fixed 0.7 s in the compiled C++.
    rig.compiled_quirks = true;
    rig.dbp_filter_window = 0.02;
    rig.slip_filter_window = 0.05;
    assert!(rig.set_ramping_intervals(0.01, 0.02));
    rig
}

const SLIP: DbpRigKind = DbpRigKind::ImposedSlip {
    actuation: ImposedSlipActuation::SetAngVel,
    base_vel: 2.,
    slip: 0.25,
};
const SPEED: DbpRigKind = DbpRigKind::ImposedAngVel {
    ang_vel: 3.,
    force_rate: 400.,
};

fn dc_motors(wheels: usize) -> DriveMode {
    DriveMode::DcMotor {
        stall_torque: vec![300.; wheels],
        no_load_speed: vec![std::f64::consts::PI; wheels],
    }
}

fn driven(scene: usize) -> WheeledMbsNode<RoverNode> {
    let curiosity = scene == 6 || scene == 7;
    let mut model = rover(if curiosity {
        RoverKind::Curiosity(Chassis::FullRover)
    } else {
        RoverKind::Viper
    });
    model.drive = match scene {
        6 => dc_motors(6),
        8 => dc_motors(4),
        _ => DriveMode::Speed {
            ramp: 0.02,
            speed: 1.5,
        },
    };
    model.steering = [0.1; 4];
    model.lifting = if curiosity { 0. } else { 0.05 };
    model.compiled_quirks = true;
    let mut node = WheeledMbsNode::new(model, 0.7e-3).unwrap();
    node.dbp = match scene {
        5 => Some(drawbar(SLIP)),
        7 => Some(drawbar(SPEED)),
        _ => None,
    };
    node.chassis_fixed = scene == 8;
    node
}

fn open(scene: usize) -> OpenLoopReplay<WheeledMbsNode<RoverNode>> {
    let text: Vec<String> = rows(scene, "M")
        .iter()
        .map(|r| format!("M,{}\n", r.join(",")))
        .collect();
    let want = Trace::parse(&text.concat()).unwrap().ranks.swap_remove(0);
    let mut replay = OpenLoopReplay::new(driven(scene), want, 1).unwrap();
    replay.initialize().unwrap();
    replay
}

// A printed line: the same count and format of the values, each within `tol`
// plus half a unit of its last digit (`digit` of the value).
fn check_line(got: &str, want: &[&str], tol: f64, digit: f64, format: fn(f64) -> String) {
    let got: Vec<&str> = got.split_whitespace().collect();
    assert_eq!(got.len(), want.len(), "{got:?} against {want:?}");
    for (g, w) in got.iter().zip(want) {
        let (x, y): (f64, f64) = (g.parse().unwrap(), w.parse().unwrap());
        assert_eq!(*g, format(x));
        let bound = tol + digit * x.abs().max(y.abs());
        assert!((x - y).abs() <= bound, "{g} against {w}");
    }
}

#[test]
fn rover_nodes_against_the_compiled_steps() {
    for scene in 4..9 {
        let mut replay = open(scene);
        let bound = if scene == 6 || scene == 7 {
            CURIOSITY_STEPS
        } else {
            VIPER_STEPS
        };
        let (results, frames, dbp) = (rows(scene, "R"), rows(scene, "F"), rows(scene, "D"));
        let bodies = if scene == 6 || scene == 7 { 7 } else { 17 };
        let (mut frame, mut drawbar) = (0, 0);
        let mut worst = [0f64; 2];
        for s in rows(scene, "S") {
            replay.advance(1, STEP).unwrap();
            let want = numbers(&s);
            let node = &replay.node.node;
            let wheels = node.physics.kind().wheels();
            for i in 0..wheels {
                let w = &want[2 + 13 * i..15 + 13 * i];
                let d = node.physics.spindle_position(i) - Vec3::new(w[0], w[1], w[2]);
                let spin = node.physics.spindle_state(i).ang_vel;
                worst[0] = worst[0].max(d.norm());
                worst[1] = worst[1].max((spin - Vec3::new(w[10], w[11], w[12])).norm());
            }
            let w = &want[2 + 13 * wheels..];
            let d = node.physics.chassis_position() - Vec3::new(w[0], w[1], w[2]);
            worst[0] = worst[0].max(d.norm());
            let step = replay.steps;
            if step != 1 && step % 20 != 0 {
                continue;
            }
            let row = &results[frame];
            let timers = numbers(&row[4..]).try_into().unwrap();
            let line = node.physics.results_line(timers).unwrap();
            assert!(line.ends_with("  \n"));
            check_line(&line, row, bound.pose, 1e-7, |x| scientific_point(x, 7));
            let rows = &frames[(bodies + 2) * frame..][..bodies + 2];
            assert!(rows.iter().all(|r| r[0] == (frame + 1).to_string()));
            let text = node.physics.frame_file().unwrap();
            let lines: Vec<&str> = text.lines().filter(|l| !l.is_empty()).collect();
            assert_eq!(lines.len(), bodies + 2);
            for (line, row) in lines.iter().zip(rows) {
                check_line(line, &row[1..], bound.pose, 1e-5, stream);
            }
            frame += 1;
            if let Some(rig) = &node.dbp {
                if let Some(line) = rig.output_line(want[1]) {
                    check_line(&line, &dbp[drawbar], RIG_FORCE, 1e-7, |x| {
                        scientific_point(x, 7)
                    });
                    drawbar += 1;
                }
            }
        }
        let e = replay.error().unwrap();
        println!("scene {scene}: bodies {worst:?}, messages {e:?}");
        assert_eq!((frame, drawbar), (results.len(), dbp.len()));
        assert_eq!(replay.steps, 40);
        assert!(bound.admits(&e), "scene {scene}: {e:?}");
        assert!(
            worst[0] <= bound.pose && worst[1] <= bound.velocity,
            "{worst:?}"
        );
    }
}

#[test]
fn drivers_and_rigs_that_a_rover_refuses() {
    let mut rig = drawbar(SLIP);
    rig.initialize(0.45, STEP).unwrap();
    let mut node = rover(RoverKind::Viper);
    assert!(node.results_line([0.; 4]).is_none() && node.frame_file().is_none());
    assert!(node.initialize_dbp_rig(&rig).is_err() && node.fix_chassis().is_err());
    node.drive = dc_motors(4);
    node.initialize_mbs([6., 2.], 0., &[]).unwrap();
    // The rig drives speed motors, which DC motor control does not have.
    assert!(node.initialize_dbp_rig(&rig).is_err() && node.dbp_mechanism().is_none());
    assert!(node.results_line([f64::NAN, 0., 0., 0.]).is_none());
    let mut node = rover(RoverKind::Viper);
    node.initialize_mbs([6., 2.], 0., &[]).unwrap();
    node.initialize_dbp_rig(&rig).unwrap();
    assert!(node.dbp_mechanism().is_some());
    assert!(node.initialize_dbp_rig(&rig).is_err());
    // A driver value that is not finite refuses the step and keeps the rover.
    let mut node = rover(RoverKind::Viper);
    node.initialize_mbs([6., 2.], 0., &[]).unwrap();
    let before = node.frame_file();
    node.steering[2] = f64::NAN;
    assert!(node.advance(STEP).is_err() && node.frame_file() == before);
    // The wheel speeds of a direct driver.
    node.steering[2] = 0.;
    node.speeds = [1., 2., 3., 4., 0., 0.];
    node.advance(STEP).unwrap();
    let spin: Vec<f64> = (0..4)
        .map(|i| node.spindle_state(i).ang_vel.norm())
        .collect();
    assert!(spin.windows(2).all(|w| w[0] < w[1]), "{spin:?}");
}

// The compiled angle motors take their angle from the update before (ChSystem.cpp:1660-1672): a new
// steering angle turns the wheels in the next step only. By default it acts at once.
#[test]
fn compiled_rover_steers_one_step_late() {
    let turned = |quirks: bool, steering: f64| {
        let mut node = rover(RoverKind::Viper);
        node.compiled_quirks = quirks;
        node.initialize_mbs([6., 2.], 0., &[]).unwrap();
        node.advance(STEP).unwrap();
        node.steering = [steering; 4];
        node.advance(STEP).unwrap();
        node.spindle_state(0).ang_vel
    };
    assert_eq!(turned(true, 1e-3), turned(true, 0.));
    let gain = turned(false, 1e-3) - turned(false, 0.);
    assert!(gain.norm() > 0.1, "{gain:?}");
}
