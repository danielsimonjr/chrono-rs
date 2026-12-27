//! Replays the MPI traffic of the real co-simulation nodes, recorded by
//! src/tests/rust/vehicle-cosim.sh: ChVehicleCosimRigNode with an imposed-slip
//! drawbar-pull rig (rank 0), the rigid and SCM terrain nodes (rank 1) and the
//! rigid tire node (rank 2), 300 steps of 1 ms each; vehicle-cosim-bypass.csv
//! replaces the rigid tire with the bypass tire node on rigid terrain. The Rust nodes take the
//! rig motion and the terrain forces from the trace and compute the rest; the
//! messages of every rank must equal the C++ messages byte for byte, in order,
//! in one loop and over threads. vehicle-cosim-dbp.csv checks the rig logic.
use chrono_rs::math::Vec3;
use chrono_rs::vehicle_cosim::replay::{
    self, rig_replay, traffic_error, Recorder, ReplayTire, Trace, TraceTolerance, Traffic,
};
use chrono_rs::vehicle_cosim::*;
use std::time::Duration;

// Messages are copied or recomputed with the same operations: no tolerance.
// The drawbar-pull values are closed-form sums of at most 50 terms.
const DBP_TOL: f64 = 1e-11;

fn close(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a == b || (a - b).abs() <= DBP_TOL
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

// The rigid tire node of the run, reporting 0 kg as the compiled C++ does.
fn rigid_tire() -> RigidMeshTire {
    let json = include_str!("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json");
    let obj = include_str!("../../data/vehicle/cosim/tire/tire_coarse.obj");
    let mut tire = RigidMeshTire::from_json(json, obj).unwrap();
    tire.compiled_quirks = true;
    tire
}

fn bypass_tire() -> ReplayTire {
    ReplayTire::Bypass(BypassTire::new(37.6, 0.4699, 0.254).unwrap())
}

fn compare(name: &str, rank: usize, got: &[Traffic], want: &[Traffic]) {
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        assert_eq!(g, w, "{name} rank {rank} call {k}");
    }
    assert_eq!(got.len(), want.len(), "{name} rank {rank}: number of calls");
}

fn check_dbp(
    name: &str,
    node: &WheeledMbsNode<replay::TraceMbs>,
    trace: &Trace,
    rig_steps: &[(f64, f64, f64)],
) {
    assert_eq!(rig_steps.len(), trace.dbp.len(), "{name}");
    for ((slip, fs, fd), d) in rig_steps.iter().zip(&trace.dbp) {
        assert!(
            close(*slip, d.slip),
            "{name} step {}: slip {slip} vs {}",
            d.step,
            d.slip
        );
        assert!(
            close(*fs, d.filtered_slip),
            "{name} step {}: {fs} vs {}",
            d.step,
            d.filtered_slip
        );
        assert!(
            close(*fd, d.filtered_dbp),
            "{name} step {}: {fd} vs {}",
            d.step,
            d.filtered_dbp
        );
        assert_eq!(d.ang_vel, node.dbp.as_ref().unwrap().ang_vel());
    }
}

// The rigid tire with the MESH interface: Tire::load_mesh_state sends the 306 moving vertices of the
// contact mesh, Tire::apply_mesh_forces and Tire::load_spindle_force reduce the forces of the
// rigid terrain on 12 to 14 vertices to the spindle. The mesh turns by the quaternion where Chrono turns it by the
// matrix of the frame: the vertices differ in the last bits; every other number is copied.
#[test]
fn mesh_interface_trace() {
    let trace = Trace::parse(include_str!("vehicle-cosim-mesh.csv")).unwrap();
    let nodes = || {
        let mut tire = rigid_tire();
        tire.interface = InterfaceType::Mesh;
        let tire = ReplayTire::Rigid(Box::new(tire));
        let path = straight_path(4.);
        rig_replay(&trace, Some(rig()), tire, 0., [6., 2.], path, 1e-3).unwrap()
    };
    // Vertices (m, m/s): the largest error is 2.8e-17; every other number is equal.
    let tolerance = TraceTolerance {
        pose: 0.,
        velocity: 0.,
        force: 0.,
        other: 2e-16,
    };
    let check = |rank: usize, got: &[Traffic]| {
        let e = traffic_error(got, &trace.ranks[rank]).unwrap();
        println!("mesh rank {rank}: {e:?}");
        assert!(tolerance.admits(&e), "rank {rank}: {e:?}");
    };
    let r = nodes();
    assert_eq!(r.steps, 10);
    let mut mbs = Recorder::new(r.mbs);
    let mut terrain = Recorder::new(r.terrain);
    let mut tire = Recorder::new(r.tire);
    serial(&mut [&mut mbs, &mut terrain, &mut tire], 10, 1e-3).unwrap();
    for (rank, got) in [&mbs.traffic, &terrain.traffic, &tire.traffic]
        .into_iter()
        .enumerate()
    {
        check(rank, got);
    }
    let t = &terrain.node.physics;
    let setup = t.setup.as_ref().unwrap();
    assert_eq!(setup.interface, Some(InterfaceType::Mesh));
    assert!(t.meshes.len() == 10 && t.meshes.iter().all(|m| m.valid(306)));
    assert!(t.states.is_empty());
    let forces = &mbs.node.physics.forces;
    assert_eq!(forces.iter().filter(|f| f.moment.norm() > 100.).count(), 9);
    let done = run::threads(nodes().into_nodes(), 10, 1e-3, Duration::from_secs(60)).unwrap();
    for (rank, node) in done.iter().enumerate() {
        check(rank, node.traffic());
    }
}

// Indices outside of the mesh carry no force.
#[test]
fn mesh_forces_on_unknown_vertices_are_left_out() {
    let mut tire = rigid_tire();
    let up = Vec3::new(0., 0., 1.);
    tire.apply_mesh_forces(&MeshContact {
        vidx: vec![-1, 0, 306, 305],
        vforce: vec![up; 4],
    })
    .unwrap();
    assert_eq!(tire.load_spindle_force().force, up * 2.);
}

/// The files of OutputData(0) after the last step of the rigid run, character
/// for character (vehicle-cosim-tire-output.csv).
fn check_tire_files(files: &TireFiles) {
    let table = include_str!("vehicle-cosim-tire-output.csv");
    // The tokens of each line joined again: by two spaces in results.dat, with
    // a space after each in the files of ChWriterCSV.
    let lines = |kind: &str| {
        let rows: Vec<Vec<&str>> = table
            .lines()
            .filter_map(|l| l.strip_prefix(kind))
            .map(|l| l.split(',').collect())
            .collect();
        assert!(!rows.is_empty());
        rows
    };
    let csv = |kind: &str| -> String {
        let rows = lines(kind);
        rows.iter().map(|r| r.join(" ") + " \n").collect()
    };
    let results: String = lines("E,").iter().map(|r| r.join("  ") + "\n").collect();
    assert_eq!(files.results, results);
    assert_eq!(files.mesh_info, csv("I,"));
    assert_eq!(files.mesh_state, csv("V,"));
    assert_eq!(files.terrain_force, csv("L,"));
}

fn replay(name: &str, text: &str, make_tire: fn() -> ReplayTire) {
    let trace = Trace::parse(text).unwrap();
    assert_eq!(trace.ranks.len(), 3);
    assert_eq!(trace.dbp.len(), 300);
    let r = rig_replay(
        &trace,
        Some(rig()),
        make_tire(),
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    assert_eq!(r.steps, 300);
    let steps = r.steps;

    // One loop, stepping the DBP rig output after every exchange.
    let mut mbs = Recorder::new(r.mbs);
    let mut terrain = Recorder::new(r.terrain);
    let mut tire = Recorder::new(r.tire);
    serial(&mut [&mut mbs, &mut terrain, &mut tire], steps, 1e-3).unwrap();
    for (rank, got) in [&mbs.traffic, &terrain.traffic, &tire.traffic]
        .into_iter()
        .enumerate()
    {
        compare(name, rank, got, &trace.ranks[rank]);
    }
    let (m, t, w) = (&mbs.node, &terrain.node, &tire.node);
    assert_eq!(m.census().unwrap().tire, 1);
    assert_eq!(m.terrain_dims(), [0.05, 6., 2.]);
    let setup = t.physics.setup.as_ref().unwrap();
    assert!(setup.wheeled && setup.interface == Some(InterfaceType::Body));
    assert_eq!(setup.load_mass, vec![w.spindle_load() + w.physics.mass()]);
    match &w.physics {
        ReplayTire::Rigid(rigid) => {
            if name == "rigid" {
                check_tire_files(&rigid.output().unwrap());
            }
            // The C++ rigid tire node reports the mass of its ChPart, which the
            // co-simulation never initializes: 0 instead of 37.6 kg.
            assert_eq!(m.tire_info(), &[[0., 0.4699, 0.254]]);
            assert_eq!(setup.geometry[0].meshes.len(), 1);
            assert_eq!(rigid.spindle, *t.physics.states.last().unwrap());
            assert_eq!(rigid.time, (0..300).fold(0., |t, _| t + 1e-3));
            assert_eq!(rigid.force.force, m.physics.forces.last().unwrap().force);
        }
        ReplayTire::Bypass(_) => {
            assert_eq!(m.tire_info(), &[[37.6, 0.4699, 0.254]]);
            let g = &setup.geometry[0];
            assert!(g.meshes.is_empty() && g.cylinders.len() == 1);
        }
        ReplayTire::Flexible(_) => panic!("no recorded run has a flexible tire"),
    }
    assert_eq!(t.physics.chassis.len(), 300);
    assert_eq!(m.physics.forces.len(), 300);
    assert_eq!(m.physics.forces[0].force, chrono_rs::math::Vec3::ZERO);
    // Each force acts at the spindle position of its step.
    let states: Vec<_> = trace.ranks[0]
        .iter()
        .filter_map(|t| match t {
            Traffic::Sent(m) if m.dest == 2 && m.count() == 13 => m.as_doubles(),
            _ => None,
        })
        .collect();
    assert_eq!(states.len(), 300);
    for (f, s) in m.physics.forces.iter().zip(&states) {
        assert_eq!(f.point, chrono_rs::math::Vec3::new(s[0], s[1], s[2]));
    }

    // The rig filters, fed with the carrier speed and the motor force.
    let mut alone = rig();
    alone.initialize(0.4699, 1e-3).unwrap();
    let steps_out: Vec<_> = trace
        .dbp
        .iter()
        .map(|d| {
            assert!(alone.advance(d.lin_vel, d.dbp));
            (
                alone.slip(d.lin_vel),
                alone.filtered_slip(),
                alone.filtered_dbp(),
            )
        })
        .collect();
    check_dbp(name, m, &trace, &steps_out);
    let largest = steps_out
        .iter()
        .zip(&trace.dbp)
        .map(|((a, b, c), d)| {
            [a - d.slip, b - d.filtered_slip, c - d.filtered_dbp]
                .map(f64::abs)
                .into_iter()
                .filter(|e| !e.is_nan())
                .fold(0., f64::max)
        })
        .fold(0., f64::max);
    let calls: usize = trace.ranks.iter().map(Vec::len).sum();
    println!(
        "{name}: {calls} MPI calls byte-exact, {} DBP samples, largest error {largest:e}",
        trace.dbp.len()
    );
    let node_rig = m.dbp.as_ref().unwrap();
    assert_eq!(node_rig.filtered_dbp(), alone.filtered_dbp());
    assert_eq!(node_rig.filtered_slip(), alone.filtered_slip());
    // Spindle speed command at the end of the run.
    assert_eq!(node_rig.motor_function().value(0.3), 2.0);

    // Threads over the group transport.
    let r = rig_replay(
        &trace,
        Some(rig()),
        make_tire(),
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    let done = run::threads(r.into_nodes(), steps, 1e-3, Duration::from_secs(60)).unwrap();
    assert_eq!(done.len(), 3);
    for (rank, node) in done.iter().enumerate() {
        compare(name, rank, node.traffic(), &trace.ranks[rank]);
    }
}

#[test]
fn rigid_terrain_trace() {
    replay("rigid", include_str!("vehicle-cosim-rigid.csv"), || {
        ReplayTire::Rigid(Box::new(rigid_tire()))
    });
}

#[test]
fn scm_terrain_trace() {
    replay("scm", include_str!("vehicle-cosim-scm.csv"), || {
        ReplayTire::Rigid(Box::new(rigid_tire()))
    });
}

// ChVehicleCosimTireNodeBypass: the BODY conduit between the rig and the terrain.
#[test]
fn bypass_tire_trace() {
    replay(
        "bypass",
        include_str!("vehicle-cosim-bypass.csv"),
        bypass_tire,
    );
}

// ChVehicleCosimTireNodeRigid builds its geometry from RigidTire_mesh_coarse.json
// and tire_coarse.obj: the Rust messages must equal the C++ messages byte for byte.
#[test]
fn rigid_tire_geometry_from_its_files() {
    let json = include_str!("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json");
    let obj = include_str!("../../data/vehicle/cosim/tire/tire_coarse.obj");
    assert_eq!(TireType::from_spec(json), TireType::Rigid);
    let mut tire = RigidMeshTire::from_json(json, obj).unwrap();
    let trace = Trace::parse(include_str!("vehicle-cosim-rigid.csv")).unwrap();
    let want: Vec<_> = trace.ranks[2]
        .iter()
        .filter_map(|t| match t {
            Traffic::Sent(m) if m.dest == 1 && m.tag == 0 && m.datatype != Datatype::Char => {
                Some(m.clone())
            }
            _ => None,
        })
        .collect();
    let got = tire.geometry().encode(2, 1).unwrap();
    // Sizes, material, mesh sizes, vertices and normals, faces; then the load
    // mass and the state of step 0, which also has tag 0.
    assert_eq!(got.len(), 5);
    assert_eq!(want.len(), 7);
    for (k, (g, w)) in got.iter().zip(&want).enumerate() {
        assert_eq!(g, w, "geometry message {k}");
    }
    assert_eq!(
        (tire.radius(), tire.width(), tire.mass()),
        (0.4699, 0.254, 37.6)
    );
    tire.compiled_quirks = true;
    assert_eq!(tire.mass(), 0.);
    // InitializeTire places the spindle at the initial location: the vertices
    // of the first frame are those of the mesh moved there.
    tire.initialize_tire(Vec3::new(1., -2., 0.5)).unwrap();
    assert!(tire.initialize_tire(Vec3::new(f64::NAN, 0., 0.)).is_err());
    let state = tire.output().unwrap().mesh_state;
    let row: Vec<f64> = state
        .lines()
        .nth(2)
        .unwrap()
        .split_whitespace()
        .map(|v| v.parse().unwrap())
        .collect();
    let first = tire.mesh().vertices[0] + Vec3::new(1., -2., 0.5);
    for (a, b) in row.iter().zip([first.x, first.y, first.z]) {
        assert!((a - b).abs() < 1e-5, "{a} for {b}, printed with six digits");
    }
    // Mean triangle area per vertex: summed over vertices with their triangle
    // counts it gives three times the surface area.
    let mesh = tire.mesh();
    let mut count = vec![0.; mesh.vertices.len()];
    let mut total = 0.;
    for f in &mesh.face_vertices {
        let [a, b, c] = f.map(|i| mesh.vertices[i as usize]);
        total += 0.5 * (b - a).cross(c - a).norm();
        for &i in f {
            count[i as usize] += 1.;
        }
    }
    let weighted: f64 = tire
        .vertex_areas()
        .iter()
        .zip(&count)
        .map(|(a, n)| a * n)
        .sum();
    assert!((weighted - 3. * total).abs() < 1e-12 * total);
    assert_eq!(TireType::from_name("RIGID", false).as_str(false), "RIGID");
    assert_eq!(TireType::Bypass.as_str(true), "UNKNOWN");
    assert_eq!(TireType::from_spec("{}"), TireType::Unknown);
    assert!(RigidMeshTire::from_json(json, "v 0 0 0\nf 1 2 3\n").is_none());
    assert!(RigidMeshTire::from_json("{}", obj).is_none());
    assert!(RigidMeshTire::from_json(json, "").is_none());
    assert!(RigidMeshTire::from_json(json, "v 0 0 0\nf 1 2 9\n").is_none());
    let ancf = r#"{"Type": "Tire", "Template": "ANCFTire"}"#;
    assert_eq!(TireType::from_spec(ancf), TireType::Flexible);
    assert!(RigidMeshTire::from_json(ancf, obj).is_none());
    // Normal indices of the file are kept; a face without them takes its
    // vertex indices.
    let tri =
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nf 1//3 2//1 3//2\nf 1 2 3\n";
    let small = RigidMeshTire::from_json(json, tri).unwrap();
    assert_eq!(small.mesh().face_normals, vec![[2, 0, 1], [0, 1, 2]]);
}

// A rank number sizes the list of ranks: one beyond 2^16 ranks is refused
// before anything is allocated, and the largest usize does not overflow.
#[test]
fn trace_ranks_are_bounded() {
    let line = |rank: &str| format!("M,{rank},0,2,-1,-1,0,1,2,2\n");
    assert_eq!(Trace::parse(&line("65535")).unwrap().ranks.len(), 65536);
    assert!(Trace::parse(&line("65536")).is_none());
    assert!(Trace::parse(&line("4000000000")).is_none());
    assert!(Trace::parse(&line(&usize::MAX.to_string())).is_none());
}

// An MBS node advances in substeps of at most its integration step. More than
// 2^20 substeps in one call is refused before the model moves: the C++ loop
// never ends once t + h rounds to t, and here the list of substeps would grow
// without bound.
#[test]
fn substeps_are_bounded() {
    let h = substeps(2.5e-3, 1e-3).unwrap();
    assert_eq!(h.len(), 3);
    assert_eq!(h.iter().sum::<f64>(), 2.5e-3);
    assert_eq!(substeps(1., 1. / 1048576.).unwrap().len(), 1 << 20);
    assert!(substeps(1., 1e-9).is_err());
    assert!(substeps(1., 1e-17).is_err());
    assert!(substeps(1., 0.).is_err());
    // A step of a tire mesh or of an SPH soil takes milliseconds: 2^12 of them.
    assert_eq!(heavy_substeps(1., 1. / 4096.).unwrap().len(), 1 << 12);
    assert!(heavy_substeps(1., 1. / 4097.).is_err());
    assert_eq!(heavy_substeps(2.5e-3, 1e-3), substeps(2.5e-3, 1e-3));
    for bad in [0., -1., f64::NAN] {
        assert!(heavy_substeps(1., bad).is_err() && heavy_substeps(bad, 1.).is_err());
    }
    let trace = Trace::parse(include_str!("vehicle-cosim-bypass.csv")).unwrap();
    let r = rig_replay(
        &trace,
        Some(rig()),
        bypass_tire(),
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    let mut mbs = r.mbs;
    mbs.step_size = 1e-17;
    assert!(mbs.advance(1.).is_err());
    mbs.step_size = 0.;
    assert!(mbs.advance(1e-3).is_err());
}

// The terrain refuses the MESH interface, as ChVehicleCosimTerrainNode aborts
// on it. The node must then refuse every later call, so that no step
// exchange runs on a half-initialized node.
#[test]
fn a_node_that_refused_an_input_stays_aborted() {
    let mut terrain = TerrainNode::new(replay::TraceTerrain::default(), 4., 1.).unwrap();
    terrain.initialize().unwrap();
    assert_eq!(terrain.poll(), Some(Op::AllGather(2)));
    terrain.deliver(Input::Gathered(vec![0, 2, 3])).unwrap();
    while let Some(Op::Send(_)) = terrain.poll() {}
    terrain
        .deliver(Input::Message(Message::ints(0, 1, 0, &[1])))
        .unwrap();
    assert!(terrain.poll().is_some());
    terrain
        .deliver(Input::Message(Message::doubles(0, 1, 0, &[0., 0., 0.5])))
        .unwrap();
    assert!(terrain.poll().is_some());
    let mesh = Message::chars(2, 1, 0, &[1]);
    assert!(matches!(
        terrain.deliver(Input::Message(mesh)),
        Err(CosimError::Invalid(_))
    ));
    assert_eq!(terrain.poll(), None);
    assert!(terrain.synchronize(1, 1e-3).is_err());
    let state = Message::doubles(2, 1, 1, &[0.; 13]);
    assert!(matches!(
        terrain.deliver(Input::Message(state)),
        Err(CosimError::Phase(_))
    ));
    assert!(terrain.advance(1e-3).is_err() && terrain.initialize().is_err());
    // A refused census aborts the other node as well.
    let mut other = OtherNode::new(2).unwrap();
    other.initialize().unwrap();
    assert!(other.poll().is_some());
    assert!(other.deliver(Input::Gathered(vec![2, 2, 2])).is_err());
    assert!(other.initialize().is_err() && other.poll().is_none());
    assert!(other.synchronize(0, 0.).is_err() && other.advance(1e-3).is_err());
}

// A path count above 2^31 / 13 is refused, and only tire 0 tells the
// terrain the interface type.
#[test]
fn counts_and_the_interface_char() {
    let mut mbs = WheeledMbsNode::new(replay::TraceMbs::default(), 1e-3).unwrap();
    mbs.initialize().unwrap();
    assert!(mbs.poll().is_some());
    mbs.deliver(Input::Gathered(vec![0, 2, 3])).unwrap();
    assert!(mbs.poll().is_some());
    mbs.deliver(Input::Message(Message::doubles(1, 0, 0, &[0., 6., 2.])))
        .unwrap();
    assert!(mbs.poll().is_some());
    let huge = Message::ints(1, 0, 0, &[i32::MAX / 13 + 1]);
    assert!(matches!(
        mbs.deliver(Input::Message(huge)),
        Err(CosimError::Invalid(_))
    ));
    let mut tire = TireNode::new(BypassTire::new(1., 0.3, 0.2).unwrap(), 1).unwrap();
    tire.initialize().unwrap();
    assert!(tire.poll().is_some());
    tire.deliver(Input::Gathered(vec![0, 2, 3, 3])).unwrap();
    assert!(tire.poll().is_some());
    tire.deliver(Input::Message(Message::doubles(0, 3, 0, &[0., 0., 0.5])))
        .unwrap();
    assert!(matches!(tire.poll(), Some(Op::Send(_))));
    assert!(tire.poll().is_some());
    tire.deliver(Input::Message(Message::doubles(0, 3, 0, &[50.])))
        .unwrap();
    let mut sent = Vec::new();
    while let Some(Op::Send(m)) = tire.poll() {
        sent.push(m);
    }
    assert!(sent
        .iter()
        .all(|m| m.datatype != Datatype::Char && m.dest == 1));
    assert_eq!(sent.last().unwrap().as_doubles(), Some(vec![51.]));
}

// ChVehicleCosimOtherNode as rank 3 of the rigid run: it takes part in the
// census only. The other ranks count two TERRAIN nodes and exchange the same
// messages as in the three-rank run.
#[test]
fn other_node_trace() {
    let trace = Trace::parse(include_str!("vehicle-cosim-other.csv")).unwrap();
    assert_eq!(trace.ranks.len(), 4);
    let tire = ReplayTire::Rigid(Box::new(rigid_tire()));
    let r = rig_replay(
        &trace,
        Some(rig()),
        tire,
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    let steps = r.steps;
    let mut mbs = Recorder::new(r.mbs);
    let mut terrain = Recorder::new(r.terrain);
    let mut tire = Recorder::new(r.tire);
    let mut other = Recorder::new(OtherNode::new(3).unwrap());
    serial(
        &mut [&mut mbs, &mut terrain, &mut tire, &mut other],
        steps,
        1e-3,
    )
    .unwrap();
    let got = [
        &mbs.traffic,
        &terrain.traffic,
        &tire.traffic,
        &other.traffic,
    ];
    for (rank, got) in got.into_iter().enumerate() {
        compare("other", rank, got, &trace.ranks[rank]);
    }
    assert_eq!(other.traffic.len(), 1);
    let c = other.node.census().unwrap();
    assert_eq!((c.wheeled_mbs, c.terrain, c.tire), (1, 2, 1));
    assert!(!c.is_cosim_node(3, NodeType::Terrain) && c.is_cosim_node(1, NodeType::Terrain));
    let one = Census::new(&[0, 2, 3]).unwrap();
    assert!(one.is_cosim_node(3, NodeType::Terrain));
}
