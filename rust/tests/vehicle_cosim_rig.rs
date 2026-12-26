//! Physics behind the co-simulation nodes against the C++ run of
//! src/tests/rust/vehicle-cosim.sh (vehicle-cosim-rigid.csv): ChVehicleCosimRigNode
//! with an imposed-slip drawbar-pull rig (rank 0), ChVehicleCosimTerrainNodeRigid
//! from rigid.json (rank 1) and ChVehicleCosimTireNodeRigid (rank 2), 300 steps of
//! 1 ms. Open loop, one rank computes its physics and the others replay their
//! recorded traffic; closed loop, all three compute, in one loop and on threads.
use chrono_rs::math::Vec3;
use chrono_rs::physics::SmcModel;
use chrono_rs::vehicle_cosim::replay::{
    rig_replay, traffic_error, Recorder, ReplayTire, RigReplayNode, Trace, TraceTolerance, Traffic,
};
use chrono_rs::vehicle_cosim::*;
use std::time::Duration;

// The C++ rig solves its joints with ChSolverBB to a tolerance of 1e-10: the
// recorded spindle speed departs from the 2 rad/s command by up to 3.6e-10 and
// the carrier speed from 0.70485 m/s by 3.5e-10. Velocities therefore agree to
// 2e-9; positions integrate them over 1 ms steps and agree to 1e-12. The
// terrain forces of given proxy states are sums of the same contact terms
// (1e-10 N on forces of 1 kN). Closed loop, a velocity difference of 1e-9 m/s
// changes the contact damping (about 3e3 N s/m over the contacts) by 3e-6 N.
const RIG: TraceTolerance = TraceTolerance {
    pose: 1e-12,
    velocity: 2e-9,
    force: 0.,
    other: 1e-12,
};
const TERRAIN: TraceTolerance = TraceTolerance {
    pose: 0.,
    velocity: 0.,
    force: 1e-10,
    other: 0.,
};
const CLOSED: TraceTolerance = TraceTolerance {
    pose: 2e-12,
    velocity: 2e-9,
    force: 1e-5,
    other: 2e-12,
};
// Drawbar pull is the carrier motor force: 3.5e-10 m/s over 1 ms on 110 kg is 4e-5 N.
const DBP_TOL: f64 = 1e-4;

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

fn test_rig() -> TestRig {
    TestRig::new(Vec3::new(1., 0., 0.425), 100.).unwrap()
}

fn terrain() -> TerrainNode<RigidTerrain> {
    let spec = include_str!("../../data/vehicle/cosim/terrain/rigid.json");
    let mut t = RigidTerrain::from_json(spec, true).unwrap();
    // SetDimensions(6, 2) and SetStepSize(1e-3) of the run.
    t.length = 6.;
    t.width = 2.;
    t.step_size = 1e-3;
    let mut node = TerrainNode::new(t, 6., 2.).unwrap();
    node.path = straight_path(4.);
    node
}

fn trace() -> Trace {
    Trace::parse(include_str!("vehicle-cosim-rigid.csv")).unwrap()
}

fn check(name: &str, got: &[Traffic], want: &[Traffic], tol: &TraceTolerance) -> [f64; 4] {
    let e = traffic_error(got, want).unwrap_or_else(|k| panic!("{name}: call {k} differs"));
    assert!(tol.admits(&e), "{name}: {e:?} above {tol:?}");
    e
}

// TestRig recording the carrier position, speed and raw drawbar pull after each step.
struct Logged {
    rig: TestRig,
    dbp: Vec<(f64, f64, f64)>,
}

impl WheeledMbs for Logged {
    fn initialize_mbs(&mut self, s: [f64; 2], h: f64, p: &[Vec3]) -> Result<usize, CosimError> {
        self.rig.initialize_mbs(s, h, p)
    }
    fn spindle_state(&self, i: usize) -> BodyState {
        self.rig.spindle_state(i)
    }
    fn spindle_load(&self, i: usize) -> f64 {
        self.rig.spindle_load(i)
    }
    fn apply_tire_info(&mut self, info: &[[f64; 3]]) {
        self.rig.apply_tire_info(info)
    }
    fn spindle_position(&self, i: usize) -> Vec3 {
        self.rig.spindle_position(i)
    }
    fn apply_spindle_force(&mut self, i: usize, f: &TerrainForce) {
        self.rig.apply_spindle_force(i, f)
    }
    fn chassis_position(&self) -> Vec3 {
        self.rig.chassis_position()
    }
    fn advance(&mut self, h: f64) -> Result<(), CosimError> {
        self.rig.advance(h)?;
        let (v, d) = self.rig.dbp_inputs();
        let x = self.rig.body_state(RigBody::Carrier).pos.x;
        self.dbp.push((x, v, d));
        Ok(())
    }
    fn dbp_inputs(&self) -> (f64, f64) {
        self.rig.dbp_inputs()
    }
    fn initialize_dbp_rig(&mut self, rig: &DbpRig) -> Result<(), CosimError> {
        self.rig.initialize_dbp_rig(rig)
    }
}

#[test]
fn rig_node_against_recorded_terrain_forces() {
    let trace = trace();
    let r = rig_replay(
        &trace,
        None,
        rigid_tire(),
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    let physics = Logged {
        rig: test_rig(),
        dbp: vec![],
    };
    let mut node = WheeledMbsNode::new(physics, 1e-3).unwrap();
    node.dbp = Some(rig());
    let mut mbs = Recorder::new(node);
    let (mut terrain, mut tire) = (r.terrain, r.tire);
    serial(&mut [&mut mbs, &mut terrain, &mut tire], r.steps, 1e-3).unwrap();
    let e = check("rig", &mbs.traffic, &trace.ranks[0], &RIG);
    assert!(e[0] > 0. && e[1] > 0.);
    let log = &mbs.node.physics.dbp;
    assert_eq!(log.len(), trace.dbp.len());
    for ((x, v, dbp), d) in log.iter().zip(&trace.dbp) {
        assert!((x - d.location).abs() <= RIG.pose, "step {}", d.step);
        assert!((v - d.lin_vel).abs() <= RIG.velocity, "step {}", d.step);
        assert!(
            (dbp - d.dbp).abs() <= DBP_TOL,
            "step {}: {dbp} vs {}",
            d.step,
            d.dbp
        );
    }
    // The carrier starts at 0.70485 m/s and the motor stops it in the first step.
    assert!((log[0].2 - 7048.5).abs() < 1e-3);
    let rig = mbs.node.dbp.as_ref().unwrap();
    let last = trace.dbp.last().unwrap();
    assert!((rig.filtered_dbp() - last.filtered_dbp).abs() <= DBP_TOL);
    assert!((rig.filtered_slip() - last.filtered_slip).abs() <= 1e-8);

    // DBP.dat: the line Chrono writes after the last step, read back.
    let line = rig.output_line(last.time).unwrap();
    assert!(line.ends_with("  \n"));
    let got: Vec<f64> = line
        .split_whitespace()
        .map(|v| v.parse().unwrap())
        .collect();
    let want = [
        last.time,
        last.lin_vel,
        last.ang_vel,
        last.slip,
        last.filtered_slip,
        last.dbp,
        last.filtered_dbp,
    ];
    assert_eq!(got.len(), 7);
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        // Seven decimals round by half a unit of the eighth digit.
        let tol = 5e-8 * w.abs() + if k >= 5 { DBP_TOL } else { RIG.velocity };
        assert!((g - w).abs() <= tol, "column {k}: {g} vs {w}");
    }
    assert_eq!(rig.output_line(rig.time_delay() - 1e-9), None);
    assert_eq!(rig.output_line(f64::NAN), None);
}

#[test]
fn dbp_output_uses_the_format_of_printf() {
    // Expected text from C `%.7e`, as `std::scientific` with precision 7.
    for (x, text) in [
        (1e-3, "1.0000000e-03"),
        (-7048.5, "-7.0485000e+03"),
        (0., "0.0000000e+00"),
        (123456789., "1.2345679e+08"),
        (5e-324, "4.9406565e-324"),
        (1e200, "1.0000000e+200"),
        (f64::INFINITY, "inf"),
        (f64::NEG_INFINITY, "-inf"),
        (f64::NAN, "nan"),
    ] {
        assert_eq!(chrono_rs::cxx_text::scientific_point(x, 7), text);
    }
    assert_eq!(rig().output_line(1.), None, "uninitialized rig");
}

#[test]
fn rigid_terrain_against_recorded_spindle_states() {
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
    let e = check("terrain", &terrain.traffic, &trace.ranks[1], &TERRAIN);
    assert!(e[2] > 0.);
    // One proxy, then the container and the ground.
    let t = &terrain.node.physics;
    assert_eq!(t.system().unwrap().bodies().len(), 3);
    assert_eq!(t.proxy(0), Some(0));
}

// The cylinder of the bypass tire node on rigid terrain. Bullet holds the
// cylinder and the terrain box in compounds: the points of earlier steps move
// with the bodies, and the pose of a child has its own rounding.
#[test]
fn bypass_cylinder_on_rigid_terrain() {
    let trace = Trace::parse(include_str!("vehicle-cosim-bypass.csv")).unwrap();
    let r = rig_replay(
        &trace,
        Some(rig()),
        ReplayTire::Bypass(BypassTire::new(37.6, 0.4699, 0.254).unwrap()),
        0.,
        [6., 2.],
        straight_path(4.),
        1e-3,
    )
    .unwrap();
    let mut terrain = Recorder::new(terrain());
    let (mut mbs, mut tire) = (r.mbs, r.tire);
    serial(&mut [&mut mbs, &mut terrain, &mut tire], r.steps, 1e-3).unwrap();
    let forces = |traffic: &[Traffic]| -> Vec<Vec<f64>> {
        let sent = traffic.iter().filter_map(|t| match t {
            Traffic::Sent(m) if m.count() == 6 && m.tag >= 0 => m.as_doubles(),
            _ => None,
        });
        sent.collect()
    };
    let (got, want) = (forces(&terrain.traffic), forces(&trace.ranks[1]));
    assert_eq!((got.len(), want.len()), (300, 300));
    // No force before the first contact in both.
    assert!((0..33).all(|k| got[k] == want[k] && want[k][2] == 0.));
    let error = |k: usize| {
        let d = (0..3).map(|i| (got[k][i] - want[k][i]).powi(2));
        d.sum::<f64>().sqrt() / want[k][2]
    };
    let worst = (33..300).map(error).fold(0., f64::max);
    println!("bypass cylinder: largest error {worst:e}");
    // Measured: 1.3e-14, and 1.9e-15 in the first group.
    for k in 33..300 {
        let first = (112..134).contains(&k) || k >= 298;
        let bound = if first { 1e-14 } else { 2e-14 };
        assert!(error(k) < bound, "exchange {k}: {:e}", error(k));
    }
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
    let mut nodes = r.into_nodes_with_rig(test_rig()).unwrap();
    nodes[1] = RigReplayNode::RigidTerrain(Recorder::new(terrain()));
    nodes
}

#[test]
fn rig_tire_and_rigid_terrain_without_a_recording() {
    let trace = trace();
    let mut nodes = closed_nodes();
    {
        let [a, b, c] = &mut nodes[..] else {
            unreachable!()
        };
        serial(&mut [a, b, c], 300, 1e-3).unwrap();
    }
    for (k, node) in nodes.iter().enumerate() {
        check(
            &format!("rank {k}"),
            node.traffic(),
            &trace.ranks[k],
            &CLOSED,
        );
    }
    // The same run on one thread per rank.
    let done = run::threads(closed_nodes(), 300, 1e-3, Duration::from_secs(120)).unwrap();
    for (k, node) in done.iter().enumerate() {
        assert_eq!(node.traffic(), nodes[k].traffic(), "rank {k}");
    }
}

#[test]
fn rig_with_imposed_angular_speed_follows_the_force_ramp() {
    // No terrain force: the carrier, chassis and spindle with its 10 kg tire (120 kg) take the
    // resistive force rate * (t - 0.7) from t = 0.7 s, evaluated at the start
    // of each step. The Barzilai-Borwein solve stops at a residual of 1e-10,
    // which bounds the speeds to 1e-9 over the run.
    let mut dbp = DbpRig::new(DbpRigKind::ImposedAngVel {
        ang_vel: 3.,
        force_rate: 40.,
    })
    .unwrap();
    dbp.initialize(0.5, 1e-3).unwrap();
    let mut r = test_rig();
    assert_eq!(r.initialize_mbs([6., 2.], 0., &[]).unwrap(), 1);
    r.apply_tire_info(&[[10., 0.5, 0.2]]);
    r.initialize_dbp_rig(&dbp).unwrap();
    assert_eq!(r.spindle_load(0), 100.);
    let h = 1e-3;
    let mut v = 0.;
    for k in 0..1000 {
        let t = f64::from(k) * h;
        r.advance(h).unwrap();
        let f = if t > 0.7 { 40. * (t - 0.7) } else { 0. };
        v -= f * h / 120.;
        let (lin, raw) = r.dbp_inputs();
        assert!((lin - v).abs() < 1e-9, "step {k}: {lin} vs {v}");
        let t1 = t + h;
        let f1 = if t1 > 0.7 { 40. * (t1 - 0.7) } else { 0. };
        assert!((raw - f1).abs() < 1e-9, "step {k}");
        // The spindle turns at the ramped command about +Y.
        let w = r.spindle_state(0).ang_vel;
        let cmd = 3. * ((t - 0.2) / 0.5).clamp(0., 1.);
        assert!((w.y - cmd).abs() < 1e-9 && w.x.abs() < 1e-9, "step {k}");
    }
    // The chassis falls freely with the spindle.
    let z = r.chassis_position().z;
    let fall: f64 = (1..=1000).map(|k| f64::from(k) * 9.81 * h * h).sum();
    assert!((z - (0.425 - fall)).abs() < 1e-9, "{z}");
    assert!((r.body_state(RigBody::Spindle).pos.z - z).abs() < 1e-9);
}

#[test]
fn invalid_rigs_and_specifications_are_refused() {
    assert!(TestRig::new(Vec3::new(f64::NAN, 0., 0.), 100.).is_none());
    assert!(TestRig::new(Vec3::ZERO, f64::INFINITY).is_none());
    let mut r = test_rig();
    assert!(r.advance(1e-3).is_err());
    assert!(r.initialize_dbp_rig(&rig()).is_err());
    assert!(r.initialize_mbs([6., 2.], f64::NAN, &[]).is_err());
    assert!(r.system().is_none());
    // The drawbar-pull mechanism is built once: a second call is refused and
    // leaves the bodies and joints as they were.
    let mut twice = test_rig();
    twice.initialize_mbs([6., 2.], 0., &[]).unwrap();
    twice.initialize_dbp_rig(&rig()).unwrap();
    let count = |r: &TestRig| {
        let s = r.system().unwrap();
        (s.bodies().len(), s.joints.len())
    };
    let before = count(&twice);
    assert_eq!(before.0, 4);
    assert!(twice.initialize_dbp_rig(&rig()).is_err());
    assert_eq!(count(&twice), before);
    // A total mass below 2 kg is raised to 2 kg, as in the C++.
    let mut light = TestRig::new(Vec3::ZERO, 0.5).unwrap();
    light.initialize_mbs([6., 2.], 0., &[]).unwrap();
    assert_eq!(light.spindle_load(0), 2.);

    let spec = include_str!("../../data/vehicle/cosim/terrain/rigid.json");
    let t = RigidTerrain::from_json(spec, false).unwrap();
    assert_eq!((t.length, t.width), (4., 1.));
    assert!(t.fixed_proxies && t.use_material_properties);
    assert_eq!(t.tangential, TangentialModel::OneStep);
    assert_eq!(t.material.kn, 1e6);
    let swap = |from: &str, to: &str| spec.replace(from, to);
    // "PlainCoulomb" selects the plain Coulomb model; the compiled reader
    // tests "Hertz" twice and keeps Hertz.
    let plain = swap("\"Hertz\"", "\"PlainCoulomb\"");
    assert_eq!(
        RigidTerrain::from_json(&plain, false).unwrap().model,
        SmcModel::PlainCoulomb
    );
    assert_eq!(
        RigidTerrain::from_json(&plain, true).unwrap().model,
        SmcModel::Hertz
    );
    let hooke = swap("\"Hertz\"", "\"Hooke\"");
    assert_eq!(
        RigidTerrain::from_json(&hooke, true).unwrap().model,
        SmcModel::Hooke
    );
    // ChSystemSMC computes MultiStep as OneStep.
    let step = |spec: &str| {
        let mut t = RigidTerrain::from_json(spec, false).unwrap();
        t.fixed_proxies = false;
        let g = BypassTire::new(10., 0.5, 0.2).unwrap().geometry();
        let setup = TerrainSetup {
            wheeled: true,
            interface: Some(InterfaceType::Body),
            locations: vec![Vec3::ZERO],
            geometry: vec![g],
            object_map: vec![0],
            load_mass: vec![100.],
        };
        t.on_initialize(&setup).unwrap();
        for k in 0..20 {
            let state = BodyState {
                pos: Vec3::new(1. + 1e-7 * f64::from(k), 0., 0.499),
                lin_vel: Vec3::X * 1e-3,
                ..BodyState::default()
            };
            t.update_rigid_proxy(0, &state);
            t.advance(1e-4).unwrap();
        }
        t.rigid_force(0).force
    };
    let multi = step(&swap("\"OneStep\"", "\"MultiStep\""));
    assert_eq!(multi, step(spec));
    assert_ne!(multi, step(&swap("\"OneStep\"", "\"None\"")));
    for bad in [
        swap("\"RIGID\"", "\"SCM\""),
        swap("\"Length\": 4", "\"Length\": -4"),
        swap("\"Poisson ratio\": 0.3", "\"Poisson ratio\": 0.5"),
        swap(
            "\"Coefficient of restitution\": 0",
            "\"Coefficient of restitution\": 2",
        ),
        swap("\"Fix proxies\": true", "\"Fix proxies\": 1"),
        swap("\"Kn\": 1e6", "\"Kn\": -1"),
        format!("{spec}{}", " ".repeat(1 << 16)),
        String::new(),
    ] {
        assert!(RigidTerrain::from_json(&bad, false).is_err(), "{bad}");
    }
    assert!(RigidTerrain::new(0., 1.).is_none());
    // A geometry of two shapes has no proxy here; the terrain stays uninitialized.
    let mut t = RigidTerrain::new(6., 2.).unwrap();
    let mut g = BypassTire::new(10., 0.5, 0.2).unwrap().geometry();
    g.cylinders.push(g.cylinders[0].clone());
    let setup = TerrainSetup {
        wheeled: true,
        interface: Some(InterfaceType::Body),
        locations: vec![Vec3::ZERO],
        geometry: vec![g],
        object_map: vec![0],
        load_mass: vec![50.],
    };
    assert!(t.on_initialize(&setup).is_err());
    assert!(t.system().is_none());
    assert!(t.advance(1e-3).is_err());
}

// A fixed proxy pressed 2 mm into the container at rest: Chrono never moves a
// fixed body, so every substep sees the received pose and the force does not
// depend on the number of substeps in one exchange.
fn pressed_proxy(fixed: bool, step_size: f64) -> TerrainForce {
    let mut t = RigidTerrain::new(6., 2.).unwrap();
    t.fixed_proxies = fixed;
    t.step_size = step_size;
    let setup = TerrainSetup {
        wheeled: true,
        interface: Some(InterfaceType::Body),
        locations: vec![Vec3::new(1., 0., 0.5)],
        geometry: vec![BypassTire::new(10., 0.5, 0.2).unwrap().geometry()],
        object_map: vec![0],
        load_mass: vec![50.],
    };
    t.on_initialize(&setup).unwrap();
    let state = BodyState {
        pos: Vec3::new(1., 0., 0.498),
        ..BodyState::default()
    };
    t.update_rigid_proxy(0, &state);
    t.advance(1e-3).unwrap();
    t.rigid_force(0)
}

#[test]
fn fixed_proxies_keep_the_received_state_in_every_substep() {
    let one = pressed_proxy(true, 1e-3);
    assert!(one.force.z > 5., "{:?}", one.force);
    let ten = pressed_proxy(true, 1e-4);
    assert!(
        (ten.force - one.force).norm() <= 1e-9 * one.force.norm(),
        "{:?} vs {:?}",
        ten.force,
        one.force
    );
    // A free proxy is pushed out during the substeps and the force changes.
    let free = pressed_proxy(false, 1e-4);
    assert!((free.force - one.force).norm() > 1e-3 * one.force.norm());
}

// SetToeAngle turns the spindle axis about the vertical: ChLinkMotorRotationSpeed
// in the frame QuatFromAngleZ(toe) * QuatFromAngleX(pi / 2).
#[test]
fn toe_angle_turns_the_spindle_axis() {
    let toe = 0.3;
    let mut dbp = DbpRig::new(DbpRigKind::ImposedAngVel {
        ang_vel: 3.,
        force_rate: 0.,
    })
    .unwrap();
    dbp.initialize(0.5, 1e-3).unwrap();
    let mut r = test_rig();
    r.toe_angle = toe;
    r.initialize_mbs([6., 2.], 0., &[]).unwrap();
    r.initialize_dbp_rig(&dbp).unwrap();
    for _ in 0..800 {
        r.advance(1e-3).unwrap();
    }
    let w = r.spindle_state(0).ang_vel;
    let want = Vec3::new(-toe.sin(), toe.cos(), 0.) * 3.;
    assert!((w - want).norm() < 1e-8, "{w:?} vs {want:?}");
}

// Before the drawbar-pull rig is attached there is no carrier: its state and
// the rig inputs are zero.
#[test]
fn carrier_state_before_the_drawbar_pull_rig() {
    let mut r = test_rig();
    r.initialize_mbs([6., 2.], 0., &[]).unwrap();
    assert_eq!(r.body_state(RigBody::Carrier), BodyState::default());
    assert_eq!(r.dbp_inputs(), (0., 0.));
}

// A second InitializeMBS rebuilds the rig without the drawbar-pull mechanism.
#[test]
fn initializing_the_rig_again_drops_the_drawbar_pull_mechanism() {
    for kind in [
        DbpRigKind::ImposedSlip {
            actuation: ImposedSlipActuation::SetAngVel,
            base_vel: 2.0,
            slip: 0.25,
        },
        DbpRigKind::ImposedAngVel {
            ang_vel: 3.,
            force_rate: 40.,
        },
    ] {
        let mut dbp = DbpRig::new(kind).unwrap();
        dbp.initialize(0.5, 1e-3).unwrap();
        let mut r = test_rig();
        r.initialize_mbs([6., 2.], 0., &[]).unwrap();
        r.initialize_dbp_rig(&dbp).unwrap();
        r.initialize_mbs([6., 2.], 0., &[]).unwrap();
        r.advance(1e-3).unwrap();
        assert_eq!(r.system().unwrap().bodies().len(), 2);
        assert_eq!(r.spindle_state(0).ang_vel, Vec3::ZERO);
        assert!(r.initialize_dbp_rig(&dbp).is_ok());
    }
}

// A tracked MBS node sends one shoe geometry and one shoe mass for all shoes
// (m_obj_map[i] = 0, one m_load_mass): every shoe gets a proxy of that mass.
#[test]
fn track_shoes_share_one_geometry_and_mass() {
    let json = include_str!("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json");
    let obj = include_str!("../../data/vehicle/cosim/tire/tire_coarse.obj");
    let setup = TerrainSetup {
        wheeled: false,
        interface: Some(InterfaceType::Body),
        locations: vec![Vec3::new(1., 0., 1.), Vec3::new(2., 0., 1.)],
        geometry: vec![RigidMeshTire::from_json(json, obj).unwrap().geometry()],
        object_map: vec![0, 0],
        load_mass: vec![5.],
    };
    let mut rigid = RigidTerrain::new(6., 2.).unwrap();
    rigid.on_initialize(&setup).unwrap();
    let s = rigid.system().unwrap();
    for i in 0..2 {
        assert_eq!(s.bodies()[rigid.proxy(i).unwrap()].mass(), 5.);
    }
    let mut scm = ScmTerrain::new(6., 2.).unwrap();
    scm.on_initialize(&setup).unwrap();
    assert_eq!(scm.system().unwrap().bodies().len(), 2);
}
