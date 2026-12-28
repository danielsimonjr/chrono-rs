//! ChVehicleCosimTerrainNodeGranularOMP in the single-wheel rig against the
//! C++ run of src/tests/rust/vehicle-cosim-granular-omp.sh
//! (vehicle-cosim-granular-rig.csv): the rig node, the rigid tire and a bed
//! of 2 m x 0.6 m with particles of 4 cm (case 4), settled for 0.02 s, then 150
//! steps of 1 ms with a terrain step of 0.1 ms. The tire meets the bed at
//! step 42 and presses it with up to 0.8 kN; its 612 faces touch more
//! particles than the 20 history slots of the proxy body hold, so the C++ run
//! reports history overflows. Open loop the terrain computes against the
//! recorded spindle states; closed loop the rig, tire and terrain all compute.
use chrono_rs::math::Vec3;
use chrono_rs::physics::contact_material::ContactMethod;
use chrono_rs::vehicle_cosim::replay::{
    rig_replay, traffic_error, Recorder, ReplayTire, RigReplayNode, Trace, TraceTolerance, Traffic,
};
use chrono_rs::vehicle_cosim::*;

const TABLE: &str = include_str!("vehicle-cosim-granular-rig.csv");
/// 70 steps with NSC contact in the terrain node and its step of 1 ms.
const NSC: &str = include_str!("vehicle-cosim-granular-nsc-rig.csv");

/// The terrain follows the compiled arithmetic: every message of the open
/// loop is exact, forces included.
const OPEN: TraceTolerance = TraceTolerance {
    pose: 0.,
    velocity: 0.,
    force: 0.,
    other: 0.,
};
/// Closed loop the rig and tire nodes add the differences that
/// vehicle_cosim_rig.rs measures for them (the C++ Barzilai-Borwein solve of
/// the rig leaves 3.6e-10 m/s in the recorded speeds); the granular contact
/// carries them into the forces (measured: 2.1e-13 m, 3.0e-10 m/s, 3.7e-7 N).
const CLOSED: TraceTolerance = TraceTolerance {
    pose: 2e-12,
    velocity: 2e-9,
    force: 1e-6,
    other: 2e-12,
};

fn spec() -> String {
    let hex = TABLE.lines().next().unwrap().rsplit(',').next().unwrap();
    let bytes: Vec<u8> = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect();
    String::from_utf8(bytes).unwrap()
}

fn trace(table: &str) -> Trace {
    let body: String = table.lines().skip(1).map(|l| format!("{l}\n")).collect();
    Trace::parse(&body).unwrap()
}

fn rig() -> DbpRig {
    let mut rig = DbpRig::new(DbpRigKind::ImposedSlip {
        actuation: ImposedSlipActuation::SetAngVel,
        base_vel: 2.0,
        slip: 0.25,
    })
    .unwrap();
    rig.dbp_filter_window = 0.02;
    rig.slip_filter_window = 0.05;
    assert!(rig.set_ramping_intervals(0.05, 0.1));
    rig
}

fn rigid_tire() -> ReplayTire {
    let json = include_str!("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json");
    let obj = include_str!("../../data/vehicle/cosim/tire/tire_coarse.obj");
    let mut tire = RigidMeshTire::from_json(json, obj).unwrap();
    tire.compiled_quirks = true;
    ReplayTire::Rigid(Box::new(tire))
}

fn terrain(method: ContactMethod) -> TerrainNode<GranularOmpTerrain> {
    let mut t = GranularOmpTerrain::from_json_with(&spec(), method, true).unwrap();
    let nsc = method == ContactMethod::Nsc;
    t.step_size = if nsc { 1e-3 } else { 1e-4 };
    t.settling_time = 0.02;
    let stats = t.settle().unwrap();
    // 200 additions of 1e-4 stay below 0.02, as in the C++ loop: 201 steps.
    assert_eq!(stats.steps, if nsc { 20 } else { 201 });
    let (l, w) = (t.length, t.width);
    let mut node = TerrainNode::new(t, l, w).unwrap();
    node.path = straight_path(l);
    node
}

fn forces(traffic: &[Traffic]) -> Vec<Vec<f64>> {
    traffic
        .iter()
        .filter_map(|t| match t {
            Traffic::Sent(m) if m.count() == 6 && m.tag >= 0 => m.as_doubles(),
            _ => None,
        })
        .collect()
}

// Record each open-loop step when comparing two host runs. The motion and ordered
// contacts are separate to distinguish state drift from a changed set of contacts.
fn open_loop(
    mbs: &mut dyn Participant,
    terrain: &mut Recorder<TerrainNode<GranularOmpTerrain>>,
    tire: &mut dyn Participant,
    steps: i32,
    method: &str,
) {
    use std::io::Write;
    let Some(dir) = std::env::var_os("CHRONO_PORTABILITY_DIR") else {
        serial(&mut [mbs, terrain, tire], steps, 1e-3).unwrap();
        return;
    };
    let writer = |kind| {
        let file = std::path::Path::new(&dir).join(format!("{method}-{kind}.txt"));
        std::io::BufWriter::new(std::fs::File::create(file).unwrap())
    };
    let mut state = writer("state");
    let mut pairs = writer("pairs");
    let mut run = Serial::new(&[mbs, terrain, tire]).unwrap();
    run.initialize(&mut [mbs, terrain, tire]).unwrap();
    for step in 0..=steps {
        let system = terrain.node.physics.system().unwrap();
        for (i, body) in system.bodies().iter().enumerate() {
            let (p, q) = (body.position(), body.rotation());
            let (v, d) = (body.velocity(), body.rotation_dt());
            let row = [
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, d.w, d.x, d.y, d.z,
            ];
            writeln!(state, "{step} {i} {row:?}").unwrap();
        }
        for (i, c) in system.contacts().iter().enumerate() {
            writeln!(pairs, "{step} {i} {:?} {:?}", c.bodies, c.shapes).unwrap();
        }
        if step < steps {
            run.synchronize(&mut [mbs, terrain, tire], step, f64::from(step) * 1e-3)
                .unwrap();
            run.advance(&mut [mbs, terrain, tire], 1e-3).unwrap();
        }
    }
    state.flush().unwrap();
    pairs.flush().unwrap();
}

#[test]
fn granular_terrain_against_recorded_spindle_states() {
    let trace = trace(TABLE);
    let r = rig_replay(
        &trace,
        Some(rig()),
        rigid_tire(),
        0.,
        [2., 0.6],
        straight_path(2.),
        1e-3,
    )
    .unwrap();
    let mut terrain = Recorder::new(terrain(ContactMethod::Smc));
    let (mut mbs, mut tire) = (r.mbs, r.tire);
    open_loop(&mut mbs, &mut terrain, &mut tire, r.steps, "smc");
    assert_eq!(r.steps, 150);
    let e = traffic_error(&terrain.traffic, &trace.ranks[1]).unwrap();
    assert!(OPEN.admits(&e), "{e:?}");
    // Contact starts at step 42 (from 0) and reaches 0.8 kN.
    let f = forces(&terrain.traffic);
    assert_eq!(f.iter().position(|v| v[2] != 0.), Some(42));
    assert!(f.iter().map(|v| v[2]).fold(0., f64::max) > 800.);
    let sys = terrain.node.physics.system().unwrap();
    assert!(sys.as_smc().unwrap().total_overflows() > 0);
}

#[test]
fn rig_tire_and_granular_terrain_without_a_recording() {
    let trace = trace(TABLE);
    let r = rig_replay(
        &trace,
        Some(rig()),
        rigid_tire(),
        0.,
        [2., 0.6],
        straight_path(2.),
        1e-3,
    )
    .unwrap();
    let rig = TestRig::new(Vec3::new(1., 0., 0.425), 100.).unwrap();
    let mut nodes = r.into_nodes_with_rig(rig).unwrap();
    nodes[1] =
        RigReplayNode::GranularOmpTerrain(Box::new(Recorder::new(terrain(ContactMethod::Smc))));
    {
        let [a, b, c] = &mut nodes[..] else {
            unreachable!()
        };
        serial(&mut [a, b, c], 150, 1e-3).unwrap();
    }
    for (k, node) in nodes.iter().enumerate() {
        let e = traffic_error(node.traffic(), &trace.ranks[k]).unwrap();
        assert!(CLOSED.admits(&e), "rank {k}: {e:?}");
    }
}

/// The NSC terrain against the recorded spindle states: the messages within
/// the bounds of its solver (see NSC_FORCE of vehicle_cosim_granular_omp.rs),
/// forces in N.
const NSC_OPEN: TraceTolerance = TraceTolerance {
    pose: 0.,
    velocity: 0.,
    force: 1e-6,
    other: 1e-12,
};

#[test]
fn nsc_granular_terrain_against_recorded_spindle_states() {
    let trace = trace(NSC);
    let r = rig_replay(
        &trace,
        Some(rig()),
        rigid_tire(),
        0.,
        [2., 0.6],
        straight_path(2.),
        1e-3,
    )
    .unwrap();
    let mut terrain = Recorder::new(terrain(ContactMethod::Nsc));
    let (mut mbs, mut tire) = (r.mbs, r.tire);
    open_loop(&mut mbs, &mut terrain, &mut tire, r.steps, "nsc");
    let f = forces(&terrain.traffic);
    let peak = f.iter().map(|v| v[2]).fold(0., f64::max);
    let first = f.iter().position(|v| v[2] != 0.);
    let e = traffic_error(&terrain.traffic, &trace.ranks[1]).unwrap();
    println!("measured NSC: {e:?}, first contact {first:?}, peak {peak} N");
    assert!(NSC_OPEN.admits(&e), "{e:?}");
    assert!(first.is_some() && peak > 100.);
}
