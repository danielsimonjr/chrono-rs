//! ChPreciceAdapterSph against the compiled adapter on the scripted fluid of
//! precice-sph-mock.hpp (src/tests/rust/precice-sph.sh, which lists the
//! cases and events), and on the SPH driver of this crate.
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::precice::{
    Adapter, BodyMarkers, BodyMotion, CableMesh, Error, Script, ScriptedFluid, ScriptedPartner,
    Solver, Sph, SphFluid, SphProblem, Trace, YamlFiles,
};
use std::cell::RefCell;
use std::rc::Rc;

/// |a - b| <= TOL (1 + |b|).
const TOL: f64 = 1e-14;

fn text(name: &str) -> String {
    let root = env!("CARGO_MANIFEST_DIR");
    std::fs::read_to_string(format!("{root}/tests/precice/{name}")).unwrap()
}

const NODES: &str = "      mesh_type: FEA_MESH_NODES\n      read_data:\n        - name: ";
const LAST: &str = "type: LINEAR_ACCELERATIONS\n      write_data:\n        - name: ";

/// Text, replacement and error of the rejected inputs, from case 4 on.
fn bad() -> Vec<(String, String, Error)> {
    let s = |a: &str, b: &str, e| (a.to_owned(), b.to_owned(), e);
    vec![
        s("        - [4, 2]", "        - [5, 2]", Error::InvalidInput),
        s("        - [3, 2]\n", "", Error::InvalidInput),
        s(
            "node_directions: average",
            "node_directions: exact",
            Error::Yaml,
        ),
        s("bce_pattern_1D: STAR", "bce_pattern_1D: CROSS", Error::Yaml),
        s("      points: yaml-ball.txt\n", "", Error::Yaml),
        (
            format!("{NODES}Position\n          type: POSITIONS"),
            format!("{NODES}Rotation\n          type: ROTATIONS"),
            Error::Interface,
        ),
        (
            format!("{LAST}Force\n          type: FORCES"),
            format!("{LAST}Torque\n          type: TORQUES"),
            Error::Interface,
        ),
        s("type: POSITIONS", "type: DISPLACEMENTS", Error::Interface),
        s(
            "mesh_type: RIGID_BODY_REFS",
            "mesh_type: RIGID_BODY_POINTS",
            Error::Interface,
        ),
        s("  meshes:", "  unused:", Error::Interface),
    ]
}

/// A run on the scripted fluid: the rows and the error.
fn run(yaml: &str, script: Script, accelerate: bool) -> (Vec<Vec<f64>>, Option<Error>) {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    let (ball, net) = (text("yaml-ball.txt"), text("yaml-net.txt"));
    let files: YamlFiles = [
        ("yaml-ball.txt", ball.as_bytes()),
        ("yaml-net.txt", net.as_bytes()),
    ]
    .into();
    let result = (|| {
        let mut adapter = Adapter::new(&text("sph.xml"), "")?;
        adapter.read_configuration_yaml(yaml)?;
        if accelerate {
            adapter
                .set_frame_acceleration(Vec3::new(1., 0., 1.), Box::new(|t: f64| 0.5 + 4. * t))?;
        }
        let mut sph = Sph::new(ScriptedFluid::new(trace.clone()), 0.04)?;
        sph.add_yaml_solids(&adapter, yaml, &files, true)?;
        adapter.initialize(partner, &mut sph)?;
        adapter.run(&mut sph, 100)?;
        adapter.finalize(&mut sph)
    })();
    let rows = trace.borrow().clone();
    (rows, result.err())
}

#[test]
fn replay_matches_the_compiled_adapter() {
    let csv = include_str!("precice-sph.csv");
    let mut cases = vec![Vec::new(); 14];
    for line in csv.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        cases[v[0] as usize].push(v[1..].to_vec());
    }
    let s = |end, iterations, initial| Script::reference(0.1, end, iterations, initial);
    let full = text("yaml-sph.yaml");
    let mut inputs = vec![
        (full.clone(), s(0.2, 1, true), None),
        (full.clone(), s(0.1, 1, false), None),
        (text("yaml-sph-part.yaml"), s(0.1, 1, false), None),
        (full.clone(), s(0.1, 2, false), Some(Error::Solver)),
    ];
    for (from, to, error) in bad() {
        assert!(full.contains(&from), "{from}");
        inputs.push((full.replacen(&from, &to, 1), s(0.1, 1, false), Some(error)));
    }
    let mut worst = 0f64;
    for (id, (yaml, script, error)) in inputs.into_iter().enumerate() {
        let (rows, got) = run(&yaml, script, id == 1);
        assert_eq!(got, error, "case {id}");
        let mut expected = cases[id].clone();
        if error.is_some() {
            assert_eq!(expected.pop(), Some(vec![99.]), "case {id}");
        }
        if error == Some(Error::Interface) {
            // The C++ registers the meshes before the bad one; the port none.
            expected.retain(|r| r[0] != 15.);
        }
        if (4..=5).contains(&id) {
            // The C++ checks the nodes after it added the bad mesh.
            assert!(rows.len() <= expected.len());
            expected.truncate(rows.len());
        }
        assert_eq!(rows.len(), expected.len(), "case {id}");
        for (a, b) in rows.iter().zip(&expected) {
            assert_eq!(a.len(), b.len(), "case {id}: {a:?} vs {b:?}");
            for (x, y) in a.iter().zip(b) {
                let e = (x - y).abs() / (1. + y.abs());
                assert!(e <= TOL, "case {id}: {a:?} vs {b:?}");
                worst = worst.max(e);
            }
        }
    }
    eprintln!("largest relative error {worst:e}");
}

#[test]
fn invalid_solids_leave_the_participant_unchanged() {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    for step in [0., -1., f64::NAN] {
        assert!(Sph::new(ScriptedFluid::new(trace.clone()), step).is_err());
    }
    let mut sph = Sph::new(ScriptedFluid::new(trace.clone()), 0.1).unwrap();
    let points = |p: Vec<Vec3>| BodyMarkers::Points(p);
    let skewed = Frame {
        position: Vec3::X * f64::NAN,
        rotation: Quat::IDENTITY,
    };
    for (frame, markers) in [
        (Frame::IDENTITY, points(vec![])),
        (Frame::IDENTITY, points(vec![Vec3::new(f64::NAN, 0., 0.)])),
        (Frame::IDENTITY, BodyMarkers::Shapes(vec![])),
        (skewed, points(vec![Vec3::X])),
    ] {
        assert_eq!(
            sph.add_coupling_body(frame, &markers),
            Err(Error::InvalidInput)
        );
    }
    let mesh = |segments: Vec<[usize; 2]>| CableMesh {
        name: "cable".into(),
        nodes: vec![Vec3::ZERO, Vec3::X, Vec3::X],
        segments,
        pattern: chrono_rs::bce::CablePattern::Full,
        remove_center: false,
        check_embedded: true,
    };
    // No segment, a node twice, an unknown node, a free node, no length.
    for segments in [
        vec![],
        vec![[0, 0], [1, 2]],
        vec![[0, 3]],
        vec![[0, 1]],
        vec![[0, 1], [1, 2]],
    ] {
        assert!(sph.add_coupling_mesh(mesh(segments)).is_err());
    }
    assert!(trace.borrow().is_empty());
    assert_eq!((sph.num_bodies(), sph.coupling_meshes().len()), (0, 0));
    sph.add_coupling_mesh(mesh(vec![[0, 1], [0, 2]])).unwrap();
    assert_eq!(sph.coupling_meshes().len(), 1);
    assert_eq!(Solver::<ScriptedPartner>::time_step(&sph, 0.04), 0.04);
    assert_eq!((sph.time_step(), sph.fluid().time()), (0.1, 0.));
    // Another start time than that of the fluid.
    assert_eq!(
        Solver::<ScriptedPartner>::advance(&mut sph, 0.5, 0.1),
        Err(Error::Solver)
    );
}

/// The participant on the SPH driver: the forces that it writes are those of
/// the driver stepped directly with the same body states, and the world
/// angular velocity reaches the driver in body axes.
#[test]
fn the_sph_driver_runs_behind_the_adapter() {
    let (model, solver) = (text("yaml-sph-model.yaml"), text("yaml-sph-solver.yaml"));
    let files: YamlFiles = [
        ("yaml-sph-model.yaml", model.as_bytes()),
        ("yaml-sph-solver.yaml", solver.as_bytes()),
    ]
    .into();
    let yaml = text("yaml-sph-tank.yaml");
    let (mut adapter, mut sph, visual) =
        Sph::from_yaml::<ScriptedPartner>(&text("sph.xml"), &yaml, &files, false).unwrap();
    assert_eq!(adapter.model_name(), "tank");
    assert_eq!(visual.color_map, "FAST");
    let mut direct: SphProblem = sph.fluid().clone();
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let script = Script::reference(0.002, 0.004, 1, false);
    adapter
        .initialize(ScriptedPartner::new(script, trace).unwrap(), &mut sph)
        .unwrap();
    assert!(direct.system().unwrap().num_fluid() > 100);
    let frame = Frame::new(
        Vec3::new(0., 0., -0.3),
        Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
    );
    assert_eq!(sph.states().0, [BodyMotion::at_rest(frame)]);
    // Two steps of 0.001 s with the initial states, kept as no data arrive
    // (the YAML reads none).
    assert_eq!(adapter.run(&mut sph, 2), Ok(2));
    for _ in 0..2 {
        direct
            .load_states(&[BodyMotion::at_rest(frame)], &[])
            .unwrap();
        direct.step(0.001).unwrap();
    }
    let (force, torque) = sph.fluid().body_load(0).unwrap();
    assert_eq!(direct.body_load(0), Some((force, torque)));
    let written = adapter.data_block("BodyRefs", "Force").unwrap();
    assert_eq!(written, [force.x, force.y, force.z]);
    // Buoyancy on the held sphere points up.
    assert!(force.z > 0., "{force:?}");
    assert_eq!(sph.fluid().time(), 0.002);

    // The driver keeps its gravity: another one fails the next step.
    let mut heavy = sph.clone();
    Solver::<ScriptedPartner>::set_gravity(&mut heavy, Vec3::X);
    assert_eq!(
        Solver::<ScriptedPartner>::advance(&mut heavy, 0.002, 0.001),
        Err(Error::Solver)
    );
    assert_eq!(heavy.fluid().time(), 0.002);

    // A spin about world Z is one about body Y after a quarter turn about X.
    let mut spin = BodyMotion::at_rest(frame);
    spin.angular_velocity = Vec3::Z;
    let mut fluid = direct.clone();
    fluid.load_states(&[spin], &[]).unwrap();
    let s = fluid.system().unwrap();
    let first = s.num_fluid() + s.num_wall();
    for k in first..s.state().position.len() {
        let r = s.state().position[k] - frame.position;
        let v = s.state().velocity[k];
        assert!((v - Vec3::Z.cross(r)).norm() < 1e-12, "{v:?}");
    }
    // Refused: a cable, a nonfinite state (unchanged), a frame acceleration.
    spin.position.x = f64::NAN;
    assert_eq!(fluid.load_states(&[spin], &[]), Err(Error::InvalidInput));
    let cable = yaml.replacen(
        "  interfaces:",
        "  meshes:\n    - name: c\n      nodes: [[0, 0, 0], [0, 0, 1]]\n  interfaces:",
        1,
    );
    let refused =
        |y: &str| Sph::from_yaml::<ScriptedPartner>(&text("sph.xml"), y, &files, false).err();
    assert_eq!(refused(&cable), Some(Error::Interface));
    let moving = yaml.replacen("  gravity:", "  frame_acceleration:\n    direction: [1, 0, 0]\n    function:\n      type: CONSTANT\n      value: 1\n  gravity:", 1);
    assert_eq!(refused(&moving), Some(Error::Gravity));
    let mut adapter = Adapter::<ScriptedPartner>::new(&text("sph.xml"), "").unwrap();
    adapter.read_configuration_yaml(&yaml).unwrap();
    adapter
        .set_frame_acceleration(Vec3::X, Box::new(|_: f64| 1.))
        .unwrap();
    let script = Script::reference(0.002, 0.004, 1, false);
    let partner = ScriptedPartner::new(script, Rc::new(RefCell::new(vec![]))).unwrap();
    let mut sph = Sph::from_yaml::<ScriptedPartner>(&text("sph.xml"), &yaml, &files, false)
        .unwrap()
        .1;
    assert_eq!(adapter.initialize(partner, &mut sph), Err(Error::Gravity));
}

/// The solver calls one by one: on_read_data puts each block in its place
/// and keeps the rest, on_write_data gives the loads of the fluid, and the
/// checkpoints, the output and the gravity behave as in the C++.
#[test]
fn the_solver_calls_exchange_states_and_loads() {
    use chrono_rs::chrono_io::{output::OutputMode, output_ascii::OutputAscii};
    use chrono_rs::precice::{NodeMotion, OutputDb};
    type P = ScriptedPartner;
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let (ball, net, yaml) = (
        text("yaml-ball.txt"),
        text("yaml-net.txt"),
        text("yaml-sph.yaml"),
    );
    let files: YamlFiles = [
        ("yaml-ball.txt", ball.as_bytes()),
        ("yaml-net.txt", net.as_bytes()),
    ]
    .into();
    let mut adapter = Adapter::<P>::new(&text("sph.xml"), "").unwrap();
    adapter.read_configuration_yaml(&yaml).unwrap();
    let mut sph = Sph::new(ScriptedFluid::new(trace.clone()), 0.04).unwrap();
    sph.add_yaml_solids(&adapter, &yaml, &files, false).unwrap();
    let partner = P::new(Script::reference(0.1, 0.2, 1, false), trace).unwrap();
    adapter.initialize(partner, &mut sph).unwrap();
    let start = sph.states().1.to_vec();
    assert_eq!(start[1].positions.len(), 4);

    // Two bodies and 3 + 4 cable nodes.
    let ramp = |n: usize| (0..3 * n).map(|k| k as f64).collect::<Vec<_>>();
    adapter
        .set_data_block("BodyRefs", "AngularVelocity", &ramp(2))
        .unwrap();
    adapter
        .set_data_block("FluidMesh", "Velocity", &ramp(7))
        .unwrap();
    let rest = vec![0.; 21];
    adapter
        .set_data_block("FluidMesh", "Acceleration", &rest)
        .unwrap();
    Solver::<P>::on_read_data(&mut sph, &adapter);
    let (bodies, nodes) = sph.states();
    assert_eq!(bodies[1].angular_velocity, Vec3::new(3., 4., 5.));
    let v = |k: f64| Vec3::new(k, k + 1., k + 2.);
    let expected = NodeMotion {
        velocities: vec![v(9.), v(12.), v(15.), v(18.)],
        ..nodes[1].clone()
    };
    assert_eq!(nodes[1], expected);
    assert_eq!(nodes[1].accelerations, vec![Vec3::ZERO; 4]);

    assert_eq!(
        (sph.fluid().body_load(0), sph.fluid().node_forces(1)),
        (None, None)
    );
    Solver::<P>::advance(&mut sph, 0., 0.04).unwrap();
    Solver::<P>::on_write_data(&mut sph, &mut adapter).unwrap();
    let torque = sph.fluid().body_load(1).unwrap().1;
    let written = adapter.data_block("BodyRefs", "Torque").unwrap();
    assert_eq!(written[3..], [torque.x, torque.y, torque.z]);
    let forces = sph.fluid().node_forces(1).unwrap();
    let written = adapter.data_block("FluidMesh", "Force").unwrap();
    assert_eq!(written[18..], [forces[3].x, forces[3].y, forces[3].z]);

    assert_eq!(
        Solver::<P>::on_write_checkpoint(&mut sph, 0.04),
        Err(Error::Solver)
    );
    assert_eq!(
        Solver::<P>::on_read_checkpoint(&mut sph, 0.04),
        Err(Error::Solver)
    );
    let mut db = OutputDb::Ascii(Box::new(OutputAscii::new(OutputMode::Frames)));
    Solver::<P>::on_write_output(&mut sph, 0, 0.04, &mut db).unwrap();
    assert!(db.finish().unwrap().is_empty());
    Solver::<P>::set_gravity(&mut sph, Vec3::X);
    assert_eq!(Solver::<P>::gravity(&mut sph), Vec3::X);
}
