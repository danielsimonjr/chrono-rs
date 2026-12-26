//! The wheeled MBS nodes with scripted terrain and tire ranks, against the C++
//! run of src/tests/rust/vehicle-cosim-rig-node.sh (vehicle-cosim-rig-node.csv):
//! ChVehicleCosimRigNode with a toe angle, a raised total mass and a fixed
//! chassis, and ChVehicleCosimWheeledVehicleNode with a fixed chassis. The node
//! gets the recorded messages; its messages, bodies and files are compared.
use chrono_rs::curve::BezierCurve;
use chrono_rs::cxx_text::{scientific_point, stream};
use chrono_rs::math::Vec3;
use chrono_rs::physics::BbContactSettings;
use chrono_rs::vehicle_cosim::replay::{OpenLoopReplay, Trace, TraceTolerance};
use chrono_rs::vehicle_cosim::*;
use chrono_rs::{powertrain::ShaftPowertrainSpec, wheeled::VehicleSpec};
use std::collections::BTreeMap;

const TABLE: &str = include_str!("vehicle-cosim-rig-node.csv");
const STEPS: i32 = 60;
const STEP: f64 = 1e-3;

// The solver of the rig stops at 1e-10, which leaves up to 2e-9 m/s in its
// velocities (see vehicle_cosim_rig.rs); the compiled solver runs to 1e-14 here.
// Measured: 1.4e-13 (m and quaternions) and 5.7e-10 (m/s and rad/s).
const RIG: TraceTolerance = TraceTolerance {
    pose: 1e-12,
    velocity: 2e-9,
    force: 0.,
    other: 1e-12,
};
// The reaction divides a velocity difference by the substep of 0.3 ms: 2e-9 m/s
// on 87.6 kg are 6e-4 N. Measured: 5.6e-5 N.
const REACTION: f64 = 5e-4;

/// The rows of a scene, by their letter, without it.
fn rows(scene: usize, letter: &str) -> Vec<Vec<&'static str>> {
    let mut at = None;
    let mut out = Vec::new();
    for line in TABLE.lines() {
        let mut fields = line.split(',');
        let head = fields.next().unwrap();
        if head == "C" {
            at = fields.next().unwrap().parse().ok();
        } else if at == Some(scene) && head == letter {
            out.push(fields.collect());
        }
    }
    assert!(!out.is_empty(), "scene {scene} has no row {letter}");
    out
}

fn numbers(row: &[&str]) -> Vec<f64> {
    row.iter().map(|v| v.parse().unwrap()).collect()
}

fn trace(scene: usize) -> Trace {
    let text: Vec<String> = rows(scene, "M")
        .iter()
        .map(|r| format!("M,{}\n", r.join(",")))
        .collect();
    Trace::parse(&text.concat()).unwrap()
}

fn drawbar(scene: usize) -> DbpRig {
    let kind = if scene == 0 {
        DbpRigKind::ImposedSlip {
            actuation: ImposedSlipActuation::SetAngVel,
            base_vel: 2.,
            slip: 0.25,
        }
    } else {
        DbpRigKind::ImposedAngVel {
            ang_vel: 3.,
            force_rate: 400.,
        }
    };
    let mut rig = DbpRig::new(kind).unwrap();
    // The force ramp starts after the fixed 0.7 s in the compiled C++.
    rig.compiled_quirks = true;
    rig.dbp_filter_window = 0.02;
    rig.slip_filter_window = 0.05;
    assert!(rig.set_ramping_intervals(0.01, 0.02));
    rig
}

fn rig_node(scene: usize) -> WheeledMbsNode<TestRig> {
    let mass = [100., 0.5, 100.][scene];
    let mut rig = TestRig::new(Vec3::new(1., 0.1, 0.425), mass).unwrap();
    rig.toe_angle = [0.2, -0.35, 0.][scene];
    let mut node = WheeledMbsNode::new(rig, 0.7e-3).unwrap();
    node.dbp = Some(drawbar(scene));
    node.chassis_fixed = scene == 2;
    node
}

fn open(scene: usize) -> OpenLoopReplay<WheeledMbsNode<TestRig>> {
    let want = trace(scene).ranks.swap_remove(0);
    let mut replay = OpenLoopReplay::new(rig_node(scene), want, 1).unwrap();
    replay.initialize().unwrap();
    replay
}

// Largest difference of the pose and of the velocities of a recorded state.
fn state_error(got: &BodyState, want: &[f64]) -> [f64; 2] {
    let got = got.to_array();
    let worst = |r: std::ops::Range<usize>| r.map(|i| (got[i] - want[i]).abs()).fold(0., f64::max);
    [worst(0..7), worst(7..13)]
}

// A printed value and the tokens of its line: the same count and format, and
// each value within `tol` plus half a unit of the last printed digit.
fn check_line(got: &str, want: &[&str], tol: impl Fn(usize) -> f64, format: fn(f64) -> String) {
    let got: Vec<&str> = got.split_whitespace().collect();
    assert_eq!(got.len(), want.len(), "{got:?} against {want:?}");
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        let (x, y): (f64, f64) = (g.parse().unwrap(), w.parse().unwrap());
        assert_eq!(*g, format(x), "column {i}");
        let digit = 0.5e-5 * y.abs().max(x.abs());
        let digit = if format(1.5).len() > 5 {
            digit * 1e-2
        } else {
            digit
        };
        assert!(
            (x - y).abs() <= tol(i) + digit,
            "column {i}: {g} against {w}"
        );
    }
}

#[test]
fn rig_nodes_against_the_compiled_node() {
    let mut worst = [0.; 7];
    let mut keep = |k: usize, e: f64| worst[k] = f64::max(worst[k], e);
    for scene in 0..3 {
        let mut replay = open(scene);
        // GetSpindleLoad, the masses and the fixed flags after Initialize.
        let q = numbers(&rows(scene, "Q")[0]);
        let node = &replay.node.node;
        let sys = node.physics.system().unwrap();
        let body = |b: RigBody| &sys.bodies()[b as usize];
        assert_eq!(q[0], 1.);
        assert_eq!(node.physics.spindle_load(0), q[1]);
        assert_eq!(node.physics.total_mass, q[1]);
        assert_eq!(body(RigBody::Spindle).mass(), q[2]);
        assert_eq!(f64::from(u8::from(body(RigBody::Spindle).fixed)), q[3]);
        assert_eq!(f64::from(u8::from(body(RigBody::Chassis).fixed)), q[4]);
        // The file settings.info; the script leaves out its blank lines.
        let text = node.physics.settings_info(node.step_size).unwrap();
        let lines: Vec<Vec<&str>> = text
            .lines()
            .filter(|l| !l.is_empty())
            .map(|l| l.split_whitespace().collect())
            .collect();
        assert_eq!(lines, rows(scene, "W"));

        let (results, frames, dbp) = (rows(scene, "R"), rows(scene, "F"), rows(scene, "D"));
        let (mut frame, mut drawbar) = (0, 0);
        for s in rows(scene, "S") {
            replay.advance(1, STEP).unwrap();
            let node = &replay.node.node;
            let want = numbers(&s);
            let time = node.physics.system().unwrap().time();
            assert!((time - want[1]).abs() < 1e-15);
            for (which, w) in [
                (RigBody::Spindle, &want[2..15]),
                (RigBody::Chassis, &want[15..28]),
            ] {
                let e = state_error(&node.physics.body_state(which), w);
                keep(0, e[0]);
                keep(1, e[1]);
            }
            let step = replay.steps;
            if step != 1 && step % 20 != 0 {
                continue;
            }
            // results.dat: the reactions are columns 13 to 18, the wall-clock
            // timers the last four.
            let row = &results[frame];
            let timers = numbers(&row[19..]);
            let line = node
                .physics
                .results_line(timers.try_into().unwrap())
                .unwrap();
            let got: Vec<f64> = line
                .split_whitespace()
                .map(|v| v.parse().unwrap())
                .collect();
            for i in 13..19 {
                let w: f64 = row[i].parse().unwrap();
                keep(2, (got[i] - w).abs() - 1e-7 * w.abs());
            }
            assert!(line.ends_with("  \n"));
            let tol = |i| match i {
                1..=3 | 10..=12 => RIG.pose,
                4..=9 => RIG.velocity,
                13..=18 => REACTION,
                _ => 0.,
            };
            check_line(&line, row, tol, |x| scientific_point(x, 7));
            // The frame file: the time, then the chassis and the spindle.
            let rows = &frames[3 * frame..3 * frame + 3];
            assert!(rows.iter().all(|r| r[0] == (frame + 1).to_string()));
            let ids = [rows[1][1], rows[2][1]].map(|v| v.parse().unwrap());
            let text = node.physics.frame_file(ids).unwrap();
            let lines: Vec<&str> = text.lines().filter(|l| !l.is_empty()).collect();
            assert_eq!(lines.len(), 3);
            for (line, row) in lines.iter().zip(rows) {
                check_line(line, &row[1..], |_| RIG.velocity, stream);
            }
            frame += 1;
            // DBP.dat, after the delay of the rig.
            if let Some(line) = node.dbp.as_ref().unwrap().output_line(time) {
                check_line(
                    &line,
                    &dbp[drawbar],
                    |_| REACTION,
                    |x| scientific_point(x, 7),
                );
                drawbar += 1;
            }
        }
        assert_eq!((frame, drawbar), (results.len(), dbp.len()));
        let e = replay.error().unwrap();
        assert_eq!(replay.steps, STEPS);
        assert!(RIG.admits(&e), "scene {scene}: {e:?}");
        for (k, e) in e.iter().enumerate() {
            keep(3 + k, *e);
        }
    }
    println!("pose, velocity, reaction, messages: {worst:?}");
    assert!(worst[0] <= RIG.pose && worst[1] <= RIG.velocity && worst[2] <= REACTION);
}

// GetPath: the Bezier curve through the points that the terrain node sent.
#[test]
fn path_from_the_terrain_node() {
    for scene in [0, 2] {
        let replay = open(scene);
        let curve = BezierCurve::new(replay.node.node.path().to_vec(), false).unwrap();
        for row in rows(scene, "P") {
            let v = numbers(&row);
            let p = curve.sample(v[0]).unwrap().position;
            let d = p - Vec3::new(v[1], v[2], v[3]);
            assert!(d.norm() < 1e-15, "t = {}: {d:?}", v[0]);
        }
    }
    assert!(open(1).node.node.path().is_empty());
}

// The rig driven through the methods of WheeledMbs, as the node calls them.
#[test]
fn rig_through_the_methods_of_the_model() {
    let mut rig = TestRig::new(Vec3::new(1., 0.1, 0.425), 0.5).unwrap();
    rig.toe_angle = -0.35;
    assert_eq!(rig.initialize_mbs([6., 2.], 0.05, &[]).unwrap(), 1);
    // The mass of 0.5 kg is raised to 2 kg.
    assert_eq!((rig.total_mass, rig.spindle_load(0)), (2., 2.));
    rig.apply_tire_info(&[[5., 0.45, 0.25]]);
    let mut dbp = drawbar(1);
    dbp.initialize(0.45, 0.7e-3).unwrap();
    rig.initialize_dbp_rig(&dbp).unwrap();
    for (k, row) in rows(1, "S").iter().enumerate() {
        let k = k as f64;
        let force = TerrainForce {
            point: rig.spindle_position(0),
            force: Vec3::new(
                200. * (0.05 * k).sin(),
                60. * (0.03 * k).cos(),
                9.81 * 2. + 40. * (0.2 * k).sin(),
            ),
            moment: Vec3::new(5., -20. * (0.05 * k).sin(), 3.),
        };
        rig.apply_spindle_force(0, &force);
        rig.advance(0.7e-3).unwrap();
        rig.advance(0.3e-3).unwrap();
        let want = numbers(row);
        let [pose, velocity] = state_error(&rig.spindle_state(0), &want[2..15]);
        assert!(pose <= RIG.pose && velocity <= RIG.velocity, "step {k}");
        let chassis = rig.chassis_position() - Vec3::new(want[15], want[16], want[17]);
        assert!(chassis.norm() <= RIG.pose, "step {k}");
    }
}

fn data(path: &str) -> String {
    let file = format!(
        "{}/../data/vehicle/hmmwv/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn hmmwv() -> WheeledVehicleNode {
    let texts: Vec<(String, String)> = [
        "chassis/HMMWV_Chassis",
        "suspension/HMMWV_DoubleWishboneFront",
        "suspension/HMMWV_DoubleWishboneRear",
        "steering/HMMWV_PitmanArm",
        "driveline/HMMWV_Driveline4WD",
        "wheel/HMMWV_Wheel",
        "brake/HMMWV_BrakeSimple_Front",
        "brake/HMMWV_BrakeSimple_Rear",
    ]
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
    node.compiled_quirks = true;
    node
}

// Both solvers run 4096 sweeps. Measured: 1.9e-8 (m and quaternions) and 4.0e-8
// (m/s and rad/s) at the front spindles, behind the steering, and 5.1e-10 at
// the rear ones.
const CAR: [f64; 2] = [1e-7, 3e-7];

#[test]
fn vehicle_with_a_fixed_chassis_against_the_compiled_node() {
    let mut node = WheeledMbsNode::new(hmmwv(), 0.7e-3).unwrap();
    node.chassis_fixed = true;
    let want = trace(3).ranks.swap_remove(0);
    let mut replay = OpenLoopReplay::new(node, want, 1).unwrap();
    replay.initialize().unwrap();
    let settings = BbContactSettings {
        max_iterations: 4096,
        ..Default::default()
    };
    let model = &mut replay.node.node.physics;
    assert!(model.set_bb_contact_settings(settings));
    let q = numbers(&rows(3, "Q")[0]);
    let mut worst = [0f64; 2];
    let mut chassis = None;
    for row in rows(3, "S").iter().take(20) {
        replay.advance(1, STEP).unwrap();
        let want = numbers(row);
        let car = &replay.node.node.physics;
        for i in 0..4 {
            assert!((car.spindle_load(i) - q[1 + 3 * i]).abs() < 1e-11);
            let e = state_error(&car.spindle_state(i), &want[2 + 13 * i..15 + 13 * i]);
            worst = [worst[0].max(e[0]), worst[1].max(e[1])];
        }
        // The chassis stays where the initialization put it.
        let at = car.chassis_position();
        assert_eq!(*chassis.get_or_insert(at), at);
        let d = at - Vec3::new(want[54], want[55], want[56]);
        assert!(d.norm() < 1e-12, "{d:?}");
    }
    assert!(worst[0] <= CAR[0] && worst[1] <= CAR[1], "{worst:?}");
}

#[test]
fn refused_settings_of_the_nodes() {
    // SetChassisFixed needs an initialized model.
    let mut rig = TestRig::new(Vec3::ZERO, 100.).unwrap();
    assert!(rig.fix_chassis().is_err());
    assert!(hmmwv().fix_chassis().is_err());
    // Nothing to write before the initialization.
    assert_eq!(rig.results_line([0.; 4]), None);
    assert_eq!(rig.frame_file([1, 2]), None);
    assert_eq!(rig.settings_info(1e-3), None);
    rig.initialize_mbs([6., 2.], 0., &[]).unwrap();
    assert_eq!(rig.motor_reaction(), MotorReaction::default());
    assert!(rig.results_line([0.; 4]).is_some());
    assert_eq!(rig.results_line([f64::NAN; 4]), None);
    assert!(TestRig::new(Vec3::ZERO, f64::NAN).is_none());
    assert!(TestRig::new(Vec3::new(f64::INFINITY, 0., 0.), 1.).is_none());
    // An angle that is not finite is refused at the initialization.
    rig.toe_angle = f64::NAN;
    assert!(rig.initialize_mbs([6., 2.], 0., &[]).is_err());
}
