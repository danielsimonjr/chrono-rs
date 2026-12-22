//! ChVehicleCosimTerrainNodeSCM (`ScmTerrain`) against the C++ run of
//! src/tests/rust/vehicle-cosim.sh on SCM terrain (vehicle-cosim-scm.csv):
//! the rig, the rigid tire and scm_soft.json, 300 steps of 1 ms. Open loop the
//! terrain computes against the recorded spindle states; closed loop the rig,
//! tire and terrain all compute.
use chrono_rs::math::Vec3;
use chrono_rs::vehicle_cosim::replay::{
    rig_replay, traffic_error, Recorder, ReplayTire, RigReplayNode, Trace, TraceTolerance, Traffic,
};
use chrono_rs::vehicle_cosim::*;
use std::time::Duration;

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

fn terrain() -> TerrainNode<ScmTerrain> {
    let spec = include_str!("../../data/vehicle/cosim/terrain/scm_soft.json");
    let mut t = ScmTerrain::from_json(spec).unwrap();
    t.length = 6.;
    t.width = 2.;
    t.step_size = 1e-3;
    let mut node = TerrainNode::new(t, 6., 2.).unwrap();
    node.path = straight_path(4.);
    node
}

fn trace() -> Trace {
    Trace::parse(include_str!("vehicle-cosim-scm.csv")).unwrap()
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

// Relative force error of each exchange: |F - F_c++| / max(|F_c++|, 1 N).
fn relative(got: &[Vec<f64>], want: &[Vec<f64>]) -> Vec<f64> {
    assert_eq!(got.len(), want.len());
    got.iter()
        .zip(want)
        .map(|(g, w)| {
            let d = (0..3).map(|i| (g[i] - w[i]).powi(2)).sum::<f64>().sqrt();
            let n = (0..3).map(|i| w[i].powi(2)).sum::<f64>().sqrt();
            d / n.max(1.)
        })
        .collect()
}

// The C++ soil rays meet the tire mesh through cbtChTriangleShape::rayTest: each
// face moved by the 2 mm proxy radius, a 2 mm cylinder around each edge and a
// sphere at each vertex (ChSystemSMC sets no collision envelope). ScmTerrain
// moves the faces only. Of the 5512 ray hits of the run 97 are on an edge
// cylinder; there the ray of ScmTerrain meets the face itself, 2.1 to 2.5 mm
// higher. Most of these nodes are in soil already pressed deeper; three
// exchanges (223, 224 and 287) are not: force errors of 20 %, 19 % and 2.8 %.
// Bullet returns hit points in single precision: before the first such
// exchange the forces agree within 1e-4 (6.1e-5 measured), after it the
// plastic sinkage of the edge nodes leaves 3e-4 (2.6e-4 measured).
const BEFORE_TOL: f64 = 1e-4;
const FACE_TOL: f64 = 3e-4;
const EDGE_TOL: f64 = 0.21;

#[test]
fn scm_terrain_against_recorded_spindle_states() {
    let trace = trace();
    let r = rig_replay(
        &trace,
        Some(rig()),
        rigid_tire(),
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    let mut terrain = Recorder::new(terrain());
    let (mut mbs, mut tire) = (r.mbs, r.tire);
    serial(&mut [&mut mbs, &mut terrain, &mut tire], r.steps, 1e-3).unwrap();
    // Every other message is exact: the states are recorded ones.
    let e = traffic_error(&terrain.traffic, &trace.ranks[1]).unwrap();
    assert_eq!([e[0], e[1], e[3]], [0.; 3]);
    let rel = relative(&forces(&terrain.traffic), &forces(&trace.ranks[1]));
    let edges: Vec<usize> = (0..rel.len()).filter(|&k| rel[k] > FACE_TOL).collect();
    assert_eq!(
        edges,
        [223, 224, 287],
        "{:?}",
        edges.iter().map(|&k| rel[k]).collect::<Vec<_>>()
    );
    assert!(edges.iter().all(|&k| rel[k] <= EDGE_TOL));
    assert!(rel[..223].iter().all(|&r| r <= BEFORE_TOL));
    // Contact starts at the same exchange.
    let first = |f: &[Vec<f64>]| f.iter().position(|v| v[2] > 0.);
    assert_eq!(
        first(&forces(&terrain.traffic)),
        first(&forces(&trace.ranks[1]))
    );
    let grid = terrain.node.physics.grid().unwrap();
    assert_eq!(grid.dimensions(), [61, 21]);
}

fn closed_nodes() -> Vec<RigReplayNode> {
    let trace = trace();
    let r = rig_replay(
        &trace,
        Some(rig()),
        rigid_tire(),
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    let rig = TestRig::new(Vec3::new(1., 0., 0.425), 100.).unwrap();
    let mut nodes = r.into_nodes_with_rig(rig).unwrap();
    nodes[1] = RigReplayNode::ScmTerrain(Box::new(Recorder::new(terrain())));
    nodes
}

// Closed loop the edge exchanges change the sinkage history: the spindle stays
// within 6e-5 m and 5e-3 m/s of the C++ run, the forces within 140 N.
const CLOSED: TraceTolerance = TraceTolerance {
    pose: 6e-5,
    velocity: 5e-3,
    force: 140.,
    other: 6e-5,
};

#[test]
fn rig_tire_and_scm_terrain_without_a_recording() {
    let trace = trace();
    let mut nodes = closed_nodes();
    {
        let [a, b, c] = &mut nodes[..] else {
            unreachable!()
        };
        serial(&mut [a, b, c], 300, 1e-3).unwrap();
    }
    for (k, node) in nodes.iter().enumerate() {
        let e = traffic_error(node.traffic(), &trace.ranks[k]).unwrap();
        assert!(CLOSED.admits(&e), "rank {k}: {e:?}");
    }
    // Up to the first edge crossing the closed loop agrees as the open loop does.
    let got = forces(nodes[1].traffic());
    let rel = relative(&got[..223], &forces(&trace.ranks[1])[..223]);
    assert!(
        rel.iter().all(|&r| r <= 1e-4),
        "{:?}",
        rel.iter().cloned().fold(0., f64::max)
    );
    let done = run::threads(closed_nodes(), 300, 1e-3, Duration::from_secs(120)).unwrap();
    for (k, node) in done.iter().enumerate() {
        assert_eq!(node.traffic(), nodes[k].traffic(), "rank {k}");
    }
}

#[test]
fn invalid_scm_specifications_are_refused() {
    let spec = include_str!("../../data/vehicle/cosim/terrain/scm_soft.json");
    let t = ScmTerrain::from_json(spec).unwrap();
    assert_eq!(
        (t.length, t.width, t.spacing, t.proxy_radius),
        (4., 1., 0.1, 0.002)
    );
    assert_eq!(
        (t.soil.k_phi, t.soil.n, t.soil.friction_deg),
        (2e6, 1.1, 30.)
    );
    assert_eq!(t.grid().unwrap().dimensions(), [41, 11]);
    let swap = |from: &str, to: &str| spec.replace(from, to);
    for bad in [
        swap("\"SCM\"", "\"RIGID\""),
        swap("\"Grid spacing\": 0.1", "\"Grid spacing\": 0"),
        swap("\"Grid spacing\": 0.1", "\"Grid spacing\": 1e-4"),
        swap("\"Width\": 1", "\"Width\": -1"),
        swap("\"Bekker n exponent\": 1.1", "\"Bekker n exponent\": -1"),
        swap("\"Fix proxies\": true", "\"Fix proxies\": 0"),
        format!("{spec}{}", " ".repeat(1 << 16)),
    ] {
        assert!(
            ScmTerrain::from_json(&bad).and_then(|t| t.grid()).is_err(),
            "{bad}"
        );
    }
    let mut t = ScmTerrain::new(6., 2.).unwrap();
    assert!(t.advance(1e-3).is_err());
    assert!(t.system().is_none());
}

// The C++ SCM node does not apply the soil force to its free proxies in
// co-simulation mode: between exchanges a proxy falls under gravity alone,
// whatever the soil pushes, and the force is reported at its fallen position.
#[test]
fn scm_proxies_fall_freely_between_exchanges() {
    let spec = include_str!("../../data/vehicle/cosim/terrain/scm_soft.json");
    let fall = |step_size: f64, z: f64| {
        let mut t = ScmTerrain::from_json(spec).unwrap();
        t.step_size = step_size;
        let setup = TerrainSetup {
            wheeled: true,
            interface: Some(InterfaceType::Body),
            locations: vec![Vec3::new(2., 0., z)],
            geometry: vec![rigid_tire_geometry()],
            object_map: vec![0],
            load_mass: vec![50.],
        };
        t.on_initialize(&setup).unwrap();
        let state = BodyState {
            pos: Vec3::new(2., 0., z),
            ..BodyState::default()
        };
        t.update_rigid_proxy(0, &state);
        t.advance(1e-3).unwrap();
        t.rigid_force(0)
    };
    for z in [0.6, 0.46] {
        for n in [1, 4] {
            let f = fall(1e-3 / f64::from(n), z);
            // Semi-implicit Euler from rest: n substeps of h fall g h^2 n (n + 1) / 2.
            let h = 1e-3 / f64::from(n);
            let drop = 9.81 * h * h * f64::from(n * (n + 1)) / 2.;
            assert!(
                (f.point.z - (z - drop)).abs() < 1e-12,
                "z {z}, {n}: {:?}",
                f.point
            );
        }
    }
    // At 0.46 m the tire is 1 cm in the soil: the force is upward.
    assert!(fall(1e-3, 0.46).force.z > 0.);
}

fn rigid_tire_geometry() -> CosimGeometry {
    let json = include_str!("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json");
    let obj = include_str!("../../data/vehicle/cosim/tire/tire_coarse.obj");
    RigidMeshTire::from_json(json, obj).unwrap().geometry()
}
