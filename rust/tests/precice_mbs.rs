//! ChPreciceAdapterMbs against the compiled adapter (src/tests/rust/precice-mbs.sh):
//! two ChBodyAuxRef bodies in a ChSystemNSC coupled through rigid-body
//! reference and point meshes by the scripted partner of precice-mock.hpp.
//! Rows are case, event, numbers: 2 before a step (time, then per body the
//! accumulated force in world axes and torque in body axes), 5 after a step
//! (time, step, per body reference position, rotation, COM velocity and
//! angular velocity), 11-16 the partner calls (15 mesh vertices, 13 read
//! values, 14 written values), 99 an exception.
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::physics::{Body, System};
use chrono_rs::precice::{Adapter, Error, Mbs, Script, ScriptedPartner, Solver, Trace};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/precice/");

/// Tolerance on every number, relative to its size: |a - b| <= TOL (1 + |b|).
/// The integrator rounds differently from the compiled Euler step only in
/// the last bits; values grow to a few thousand newtons.
const TOL: f64 = 1e-12;

fn read(name: &str) -> String {
    std::fs::read_to_string(format!("{DIR}{name}")).unwrap()
}

fn reference() -> BTreeMap<usize, Vec<Vec<f64>>> {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/precice-mbs.csv"
    ))
    .unwrap();
    let mut cases = BTreeMap::<usize, Vec<Vec<f64>>>::new();
    for line in text.lines().filter(|l| !l.is_empty()) {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        cases
            .entry(v[0] as usize)
            .or_default()
            .push(v[1..].to_vec());
    }
    cases
}

struct Case {
    yaml: &'static str,
    step: f64,
    points: bool,
    frame: bool,
    script: Script,
    quirks: bool,
}

fn case(id: usize) -> Case {
    let base = |yaml, step, window, end, iterations, initial| Case {
        yaml,
        step,
        points: true,
        frame: false,
        script: Script::reference(window, end, iterations, initial),
        quirks: true,
    };
    match id {
        0 => base("mbs-3d.yaml", 0.05, 0.05, 0.2, 1, true),
        1 => base("mbs-3d.yaml", 0.05, 0.05, 0.15, 3, false),
        2 => Case {
            frame: true,
            ..base("mbs-2d.yaml", 0.025, 0.05, 0.15, 1, false)
        },
        3 => base("mbs-3d.yaml", 0.08, 0.05, 0.1, 1, false),
        4 => base("mbs-3d.yaml", 0.025, 0.05, 0.1, 2, false),
        5..=11 => {
            let yaml = [
                "mbs-bad-read.yaml",
                "mbs-bad-write.yaml",
                "mbs-fea-torque.yaml",
                "mbs-fea-nodes.yaml",
                "mbs-fea-points.yaml",
                "mbs-points-rotation.yaml",
                "mbs-dims.yaml",
            ][id - 5];
            base(yaml, 0.05, 0.05, 0.1, 1, false)
        }
        12 => Case {
            points: false,
            ..base("mbs-3d.yaml", 0.05, 0.05, 0.1, 1, false)
        },
        _ => unreachable!(),
    }
}

fn push(v: &mut Vec<f64>, a: Vec3) {
    v.extend([a.x, a.y, a.z]);
}

/// The bodies of make_bodies in the generator.
fn system() -> System {
    let mut s = System::new(Vec3::new(0., -9.81, 0.));
    let specs = [
        (
            400.,
            Vec3::new(200., 250., 300.),
            Frame::new(
                Vec3::new(0.1, -0.2, 0.3),
                Quat::from_axis_angle(Vec3::Z, 0.4),
            ),
            Frame::new(
                Vec3::new(0.5, 1., -0.25),
                Quat::from_axis_angle(Vec3::X, 0.3),
            ),
            Vec3::new(0.2, -0.1, 0.05),
            Vec3::new(0.1, 0.3, -0.2),
        ),
        (
            250.,
            Vec3::new(150., 180., 120.),
            Frame::new(Vec3::new(-0.2, 0.1, 0.), Quat::IDENTITY),
            Frame::new(
                Vec3::new(1.5, 0.5, -0.3),
                Quat::from_axis_angle(Vec3::new(1., 1., 0.).normalized(), 0.6),
            ),
            Vec3::new(-0.3, 0., 0.1),
            Vec3::new(0., -0.2, 0.4),
        ),
    ];
    for (mass, inertia, com, reference, velocity, angular) in specs {
        let mut b = Body::new(mass, Vec3::ZERO).unwrap();
        b.inertia = inertia;
        b.set_com_to_reference(com).unwrap();
        b.set_reference_to_world(reference).unwrap();
        b.velocity = velocity;
        b.angular_velocity = angular;
        s.add_body(b);
    }
    s
}

fn record(trace: &Trace, row: Vec<f64>) {
    trace.borrow_mut().push(row);
}

/// Run one case; the rows of the trace and the error of a rejected run.
fn run(c: &Case) -> (Vec<Vec<f64>>, Option<Error>) {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(c.script.clone(), trace.clone()).unwrap();
    let mut mbs = Mbs::new(system(), c.step).unwrap();
    mbs.set_compiled_quirks(c.quirks);
    let result = (|| {
        let mut adapter = Adapter::new(&read("mbs.xml"), "model_MBS")?;
        adapter.read_configuration_yaml(&read(c.yaml))?;
        adapter.set_compiled_quirks(c.quirks);
        mbs.add_coupling_body(
            0,
            &[
                Vec3::new(0.5, 0., 0.),
                Vec3::new(0., 0.4, 0.1),
                Vec3::new(-0.3, -0.2, 0.6),
            ],
        )?;
        let points = if c.points {
            vec![Vec3::new(0.2, 0.2, 0.), Vec3::new(0., -0.5, 0.25)]
        } else {
            vec![]
        };
        mbs.add_coupling_body(1, &points)?;
        if c.frame {
            adapter
                .set_frame_acceleration(Vec3::new(1., 0., 1.), Box::new(|t: f64| 0.5 + 4. * t))?;
        }
        let t = trace.clone();
        mbs.set_before_step(Some(Box::new(move |s: &mut System, time, _| {
            let mut v = vec![2., time];
            for b in s.bodies() {
                let a = b.accumulator(0).unwrap();
                push(&mut v, a.force);
                push(&mut v, a.torque);
            }
            record(&t, v);
        })));
        let t = trace.clone();
        mbs.set_after_step(Some(Box::new(move |s: &mut System, time, step| {
            let mut v = vec![5., time, step];
            for b in s.bodies() {
                let r = b.reference_moving_frame().frame;
                push(&mut v, r.position);
                v.extend([r.rotation.w, r.rotation.x, r.rotation.y, r.rotation.z]);
                push(&mut v, b.velocity);
                push(&mut v, b.angular_velocity);
            }
            record(&t, v);
        })));
        adapter.initialize(partner, &mut mbs)?;
        adapter.run(&mut mbs, 1000)?;
        adapter.finalize(&mut mbs)
    })();
    let rows = trace.borrow().clone();
    (rows, result.err())
}

#[test]
fn replay_matches_the_compiled_adapter() {
    let cases = reference();
    assert_eq!(cases.len(), 13);
    let mut worst = (0., 0, 0);
    for (&id, expected) in &cases {
        let (mut rows, error) = run(&case(id));
        if expected.last() == Some(&vec![99.])
            && expected.iter().all(|r| r[0] == 15. || r[0] == 99.)
        {
            // The C++ checks and registers one mesh after the other and
            // throws at the first bad one; the port checks every mesh first
            // and registers none (the adapter is left unchanged).
            assert!(rows.is_empty(), "case {id}: {rows:?}");
            assert!(
                matches!(error, Some(Error::Interface)),
                "case {id}: {error:?}"
            );
            continue;
        }
        if error.is_some() {
            rows.push(vec![99.]);
        }
        assert_eq!(rows.len(), expected.len(), "case {id}: {rows:?}");
        for (k, (a, b)) in rows.iter().zip(expected).enumerate() {
            assert_eq!(a.len(), b.len(), "case {id} row {k}: {a:?} vs {b:?}");
            for (x, y) in a.iter().zip(b) {
                let e = (x - y).abs() / (1. + y.abs());
                assert!(e <= TOL, "case {id} row {k}: {a:?} vs {b:?}");
                if e > worst.0 {
                    worst = (e, id, k);
                }
            }
        }
    }
    eprintln!("largest relative error {worst:?}");
}

/// Two steps per implicit window: by default every pass restarts from the
/// state of the window start; the compiled assertion fails at the first
/// rollback (case 4 of the table), and the adapter takes no further pass.
#[test]
fn implicit_windows_with_two_steps_restart_from_the_checkpoint() {
    let c = Case {
        quirks: false,
        ..case(4)
    };
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(c.script.clone(), trace.clone()).unwrap();
    let mut mbs = Mbs::new(system(), c.step).unwrap();
    let states = Rc::new(RefCell::new(Vec::new()));
    let s2 = states.clone();
    mbs.set_before_step(Some(Box::new(move |s: &mut System, time, _| {
        let g = s.state_gather().unwrap();
        s2.borrow_mut().push((time, g.x, g.v));
    })));
    let mut adapter = Adapter::new(&read("mbs.xml"), "").unwrap();
    adapter.read_configuration_yaml(&read(c.yaml)).unwrap();
    mbs.add_coupling_body(0, &[Vec3::X]).unwrap();
    mbs.add_coupling_body(1, &[Vec3::Y]).unwrap();
    adapter.initialize(partner, &mut mbs).unwrap();
    assert_eq!(adapter.run(&mut mbs, 100), Ok(8));
    let s = states.borrow();
    // Passes: (0, 0.025) twice, then (0.05, 0.075) twice.
    let times: Vec<f64> = s.iter().map(|r| r.0).collect();
    assert_eq!(
        times,
        [0., 0.025, 0., 0.025, 0.05, 0.05 + 0.025, 0.05, 0.05 + 0.025]
    );
    // Equal to the rounding of the local angular velocity in StateGather.
    let same = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 1e-14);
    assert!(same(&s[0].1, &s[2].1) && same(&s[0].2, &s[2].2));
    assert!(same(&s[4].1, &s[6].1) && same(&s[4].2, &s[6].2));
    assert_ne!(s[1].1, s[0].1);
    // Second passes read other forces (100 per pass), so they end elsewhere.
    assert_ne!(s[4].1, s[3].1);

    // Compiled: the checkpoint is read at the start of the last step.
    let (rows, error) = run(&case(4));
    assert_eq!(error, Some(Error::Solver));
    assert_eq!(rows.iter().filter(|r| r[0] == 5.).count(), 2);
}

/// A failed pass ends the run: later passes are refused.
#[test]
fn a_failed_pass_refuses_further_passes() {
    let c = case(4);
    let partner =
        ScriptedPartner::new(c.script.clone(), Rc::new(RefCell::new(Vec::new()))).unwrap();
    let mut mbs = Mbs::new(system(), c.step).unwrap();
    let mut adapter = Adapter::new(&read("mbs.xml"), "").unwrap();
    adapter.read_configuration_yaml(&read(c.yaml)).unwrap();
    adapter.set_compiled_quirks(true);
    mbs.add_coupling_body(0, &[Vec3::X]).unwrap();
    mbs.add_coupling_body(1, &[Vec3::Y]).unwrap();
    adapter.initialize(partner, &mut mbs).unwrap();
    assert_eq!(adapter.step(&mut mbs), Ok(true));
    assert_eq!(adapter.step(&mut mbs), Err(Error::Solver));
    let time = mbs.system().time();
    assert_eq!(adapter.step(&mut mbs), Err(Error::State));
    assert_eq!(mbs.system().time(), time);
}

const GENERIC: &str = "precice_adapter_config:
  participant_name: Fluid
  interfaces:
    - mesh_name: FluidMesh
      mesh_type: GENERIC
";

/// The gravity of a frame acceleration a(t) = 0.5 + 4 t along x on one free
/// body: v_x = -h sum a(t_k) over the steps by default; the compiled system
/// uses the gravity of the previous step from the second step on.
#[test]
fn frame_acceleration_acts_in_its_step_unless_compiled() {
    for (quirks, sum) in [
        (false, 0.5 + 0.6 + 0.7 + 0.8),
        (true, 0.5 + 0.5 + 0.6 + 0.7),
    ] {
        let mut s = System::new(Vec3::new(0., -9.81, 0.));
        s.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let mut mbs = Mbs::new(s, 0.025).unwrap();
        mbs.set_compiled_quirks(quirks);
        let script = Script::reference(0.05, 0.1, 1, false);
        let partner = ScriptedPartner::new(script, Rc::new(RefCell::new(Vec::new()))).unwrap();
        let mut adapter = Adapter::new(&read("mbs.xml"), "").unwrap();
        adapter.read_configuration_yaml(GENERIC).unwrap();
        adapter
            .set_frame_acceleration(Vec3::X * 3., Box::new(|t: f64| 0.5 + 4. * t))
            .unwrap();
        adapter.initialize(partner, &mut mbs).unwrap();
        assert_eq!(adapter.run(&mut mbs, 10), Ok(4));
        let b = &mbs.system().bodies()[0];
        assert!(
            (b.velocity.x + 0.025 * sum).abs() < 1e-15,
            "{quirks} {:?}",
            b.velocity
        );
        assert!((b.velocity.y + 0.981).abs() < 1e-14, "{:?}", b.velocity);
        // The requested gravity stays the solver gravity in both modes.
        assert!((mbs.system().gravity.x + 0.5 + 4. * 0.075).abs() < 1e-15);
    }
}

#[test]
fn invalid_input_leaves_the_participant_unchanged() {
    for step in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(Mbs::new(system(), step).is_err());
    }
    let mut mbs = Mbs::new(system(), 0.01).unwrap();
    assert_eq!(mbs.add_coupling_body(2, &[]), Err(Error::InvalidInput));
    assert_eq!(
        mbs.add_coupling_body(0, &[Vec3::new(f64::NAN, 0., 0.)]),
        Err(Error::InvalidInput)
    );
    assert_eq!(mbs.num_bodies(), 0);
    assert_eq!(mbs.system().bodies()[0].accumulator_count(), 0);

    // GENERIC data on a body mesh: the C++ throws at the first exchange,
    // the port rejects the configuration before registering a mesh.
    let yaml = read("mbs-3d.yaml").replacen("type: FORCES", "type: GENERIC", 1);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let script = Script::reference(0.05, 0.1, 1, false);
    let partner = ScriptedPartner::new(script.clone(), trace.clone()).unwrap();
    let mut adapter = Adapter::new(&read("mbs.xml"), "").unwrap();
    adapter.read_configuration_yaml(&yaml).unwrap();
    mbs.add_coupling_body(0, &[Vec3::X]).unwrap();
    mbs.add_coupling_body(1, &[Vec3::Y]).unwrap();
    assert_eq!(adapter.initialize(partner, &mut mbs), Err(Error::Interface));
    assert!(trace.borrow().is_empty());
    assert_eq!(mbs.num_bodies(), 2);

    // One added-mass block for two bodies: the C++ throws.
    mbs.set_added_mass_blocks(&[vec![1.; 72]]).unwrap();
    let mut adapter = Adapter::new(&read("added-mass.xml"), "").unwrap();
    adapter.set_participant_name("Solid").unwrap();
    for (mesh, kind) in [
        ("SolidMesh", chrono_rs::precice::MeshType::RigidBodyPoints),
        ("SolidPlane", chrono_rs::precice::MeshType::Generic),
    ] {
        adapter
            .add_coupling_mesh_interface(mesh, kind, &[], &[])
            .unwrap();
    }
    let partner = ScriptedPartner::new(script.clone(), trace.clone()).unwrap();
    assert_eq!(adapter.initialize(partner, &mut mbs), Err(Error::AddedMass));

    // Once initialized, bodies cannot be added.
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    let mut adapter = Adapter::new(&read("mbs.xml"), "").unwrap();
    adapter
        .read_configuration_yaml(&read("mbs-3d.yaml"))
        .unwrap();
    adapter.initialize(partner, &mut mbs).unwrap();
    assert_eq!(mbs.add_coupling_body(0, &[]), Err(Error::InvalidInput));
    assert_eq!(mbs.num_bodies(), 2);
    assert_eq!(mbs.system().bodies()[0].accumulator_count(), 1);
}

type Partner = ScriptedPartner;

fn coupled(quirks: bool) -> Mbs {
    let mut mbs = Mbs::new(system(), 0.05).unwrap();
    mbs.set_compiled_quirks(quirks);
    for body in 0..2 {
        mbs.add_coupling_body(body, &[]).unwrap();
    }
    mbs
}

/// The solver calls of the C++ outside RunSimulation: GetSolverTimeStep is
/// the smaller of the step and the bound, AdvanceParticipant from another
/// time throws, and OnWriteCheckpoint stores the time it is given.
#[test]
fn solver_calls_follow_the_compiled_adapter() {
    let mut mbs = coupled(false);
    assert_eq!((mbs.time_step(), mbs.num_bodies()), (0.05, 2));
    assert_eq!(<Mbs as Solver<Partner>>::time_step(&mbs, 0.01), 0.01);
    assert_eq!(<Mbs as Solver<Partner>>::time_step(&mbs, 1.), 0.05);
    let pose = |mbs: &Mbs| {
        let b = mbs.system().body(0).unwrap();
        (
            b.reference_moving_frame().frame,
            b.velocity,
            b.angular_velocity,
        )
    };
    let before = pose(&mbs);
    assert_eq!(
        <Mbs as Solver<Partner>>::advance(&mut mbs, 0.5, 0.05),
        Err(Error::Solver)
    );
    assert_eq!(pose(&mbs), before);
    assert_eq!(mbs.system().time(), 0.);
    <Mbs as Solver<Partner>>::on_write_checkpoint(&mut mbs, 0.7).unwrap();
    assert_eq!(
        <Mbs as Solver<Partner>>::on_read_checkpoint(&mut mbs, 0.),
        Err(Error::Solver)
    );
    <Mbs as Solver<Partner>>::on_read_checkpoint(&mut mbs, 0.7).unwrap();
    assert_eq!(mbs.system().time(), 0.7);
}

/// Under the compiled timing, the step after a checkpoint is read uses the
/// gravity of that read (ChSystem::Update at StateScatter caches the
/// weight), not the one of the last step nor the one set since.
#[test]
fn a_read_checkpoint_caches_the_compiled_gravity() {
    let g1 = Vec3::new(1., -5., 0.);
    let dt = 0.05;
    let mut mbs = coupled(true);
    <Mbs as Solver<Partner>>::advance(&mut mbs, 0., dt).unwrap();
    <Mbs as Solver<Partner>>::on_write_checkpoint(&mut mbs, dt).unwrap();
    <Mbs as Solver<Partner>>::set_gravity(&mut mbs, g1);
    <Mbs as Solver<Partner>>::on_read_checkpoint(&mut mbs, dt).unwrap();
    <Mbs as Solver<Partner>>::set_gravity(&mut mbs, Vec3::new(0., 0., 3.));
    let v0: Vec<Vec3> = (0..2)
        .map(|i| mbs.system().body(i).unwrap().velocity)
        .collect();
    <Mbs as Solver<Partner>>::advance(&mut mbs, dt, dt).unwrap();
    for (i, v0) in v0.into_iter().enumerate() {
        let dv = mbs.system().body(i).unwrap().velocity - v0;
        assert!((dv - g1 * dt).norm() < 1e-12, "{dv:?}");
    }
}

const SPRING_XML: &str = r#"<?xml version="1.0" encoding="UTF-8" ?>
<precice-configuration>
  <mesh name="BodyRefs" dimensions="3" />
  <mesh name="SpringMesh" dimensions="3" />
  <participant name="Spring">
    <provide-mesh name="SpringMesh" />
  </participant>
  <participant name="Solid3">
    <provide-mesh name="BodyRefs" />
    <read-data name="Force" mesh="BodyRefs" />
    <write-data name="Position" mesh="BodyRefs" />
  </participant>
  <coupling-scheme:serial-implicit>
    <participants first="Spring" second="Solid3" />
    <time-window-size value="0.02" />
  </coupling-scheme:serial-implicit>
</precice-configuration>"#;

const SPRING: &str = "precice_adapter_config:
  participant_name: Solid3
  interfaces:
    - mesh_name: BodyRefs
      mesh_type: RIGID_BODY_REFS
      read_data:
        - name: Force
          type: FORCES
      write_data:
        - name: Position
          type: POSITIONS
";

/// The second body of a spring across the coupling interface, as a partner
/// solver behind the preCICE calls: an implicit scheme with `passes`
/// fixed-point passes per window of `steps` steps of `h` s. The partner
/// reads the positions that the adapter writes after each step, returns the
/// spring force on the first body at the start of each step from the
/// positions of the previous pass, and integrates its own body over the
/// window with the positions of the current pass (semi-implicit Euler, the
/// step of physics::System for a free body).
#[derive(Clone)]
struct SpringPartner {
    h: f64,
    steps: usize,
    passes: usize,
    windows: usize,
    stiffness: f64,
    rest: f64,
    mass: f64,
    /// Position and velocity of the partner body at the window start.
    start: (f64, f64),
    /// Partner positions at the step starts of the last integration.
    partner: Vec<f64>,
    /// First-body positions at the step starts: previous and current pass.
    previous: Vec<f64>,
    current: Vec<f64>,
    step: usize,
    pass: usize,
    window: usize,
    write: bool,
    read: bool,
}

impl SpringPartner {
    fn integrate(&self, first: &[f64]) -> (Vec<f64>, (f64, f64)) {
        let (mut x, mut v) = self.start;
        let mut path = vec![x];
        for &a in &first[..self.steps] {
            let f = -self.stiffness * (x - a - self.rest);
            v += self.h * f / self.mass;
            x += self.h * v;
            path.push(x);
        }
        (path, (x, v))
    }
}

impl chrono_rs::precice::Participant for SpringPartner {
    fn mesh_dimensions(&self, _: &str) -> usize {
        3
    }
    fn data_dimensions(&self, _: &str, _: &str) -> usize {
        3
    }
    fn set_mesh_vertices(&mut self, _: &str, positions: &[f64], ids: &mut [i32]) {
        assert_eq!((positions.len(), ids.len()), (3, 1));
        self.current[0] = positions[0];
        self.previous = vec![positions[0]; self.steps + 1];
        self.partner = self.integrate(&self.previous).0;
        ids[0] = 0;
    }
    fn requires_initial_data(&mut self) -> bool {
        false
    }
    fn initialize(&mut self) {}
    fn max_time_step_size(&self) -> f64 {
        (self.steps - self.step) as f64 * self.h
    }
    fn is_coupling_ongoing(&self) -> bool {
        self.window < self.windows
    }
    fn is_time_window_complete(&self) -> bool {
        self.step == 0 && self.pass == 0
    }
    fn requires_writing_checkpoint(&mut self) -> bool {
        std::mem::take(&mut self.write)
    }
    fn requires_reading_checkpoint(&mut self) -> bool {
        std::mem::take(&mut self.read)
    }
    fn advance(&mut self, dt: f64) {
        assert!((dt - self.h).abs() < 1e-15);
        self.step += 1;
        if self.step < self.steps {
            return;
        }
        self.step = 0;
        let (path, end) = self.integrate(&self.current);
        self.partner = path;
        self.previous = self.current.clone();
        if self.pass + 1 < self.passes {
            self.pass += 1;
            self.read = true;
        } else {
            self.pass = 0;
            self.window += 1;
            self.write = true;
            self.start = end;
            let a = self.current[self.steps];
            self.current = vec![a; self.steps + 1];
            self.previous = self.current.clone();
            self.partner = self.integrate(&self.previous).0;
        }
    }
    fn write_data(&mut self, mesh: &str, data: &str, _: &[i32], values: &[f64]) {
        assert_eq!((mesh, data), ("BodyRefs", "Position"));
        self.current[self.step + 1] = values[0];
    }
    fn read_data(&mut self, _: &str, data: &str, _: &[i32], rel: f64, values: &mut [f64]) {
        assert_eq!((data, rel), ("Force", 0.));
        let k = self.step;
        let f = self.stiffness * (self.partner[k] - self.previous[k] - self.rest);
        values.copy_from_slice(&[f, 0., 0.]);
    }
    fn finalize(&mut self) {}
}

/// Two bodies joined by a spring across the interface, three passes per
/// implicit window of two steps: by default each pass restarts both sides
/// from the window start, so the converged passes reproduce the monolithic
/// semi-implicit Euler solution of the two bodies to rounding. Without the
/// rollback the second pass would start from the end of the first and
/// leave the partner behind; the compiled assertion rejects that pass.
#[test]
fn a_spring_across_an_implicit_interface_matches_the_monolithic_solution() {
    let (h, steps, passes, windows) = (0.01, 2, 3, 40);
    let (ma, mb, k, rest) = (2., 3., 400., 0.5);
    let (xa, va, xb, vb) = (0.1, 0.3, 0.75, -0.2);
    let mut s = System::new(Vec3::ZERO);
    let mut body = Body::new(ma, Vec3::ZERO).unwrap();
    body.set_reference_to_world(Frame::new(Vec3::X * xa, Quat::IDENTITY))
        .unwrap();
    body.velocity = Vec3::X * va;
    s.add_body(body);
    let partner = SpringPartner {
        h,
        steps,
        passes,
        windows,
        stiffness: k,
        rest,
        mass: mb,
        start: (xb, vb),
        partner: vec![],
        previous: vec![],
        current: vec![0.; steps + 1],
        step: 0,
        pass: 0,
        window: 0,
        write: true,
        read: false,
    };
    for quirks in [false, true] {
        let mut mbs = Mbs::new(s.clone(), h).unwrap();
        mbs.add_coupling_body(0, &[]).unwrap();
        let mut adapter = Adapter::new(SPRING_XML, "").unwrap();
        adapter.read_configuration_yaml(SPRING).unwrap();
        adapter.set_compiled_quirks(quirks);
        adapter
            .initialize(
                SpringPartner {
                    current: vec![0.; steps + 1],
                    ..partner.clone()
                },
                &mut mbs,
            )
            .unwrap();
        let result = adapter.run(&mut mbs, 10_000);
        if quirks {
            assert_eq!(result, Err(Error::Solver));
            continue;
        }
        assert_eq!(result, Ok(windows * steps * passes));
        // Monolithic: both forces from the positions at the step start.
        let (mut xa, mut va, mut xb, mut vb) = (xa, va, xb, vb);
        for _ in 0..windows * steps {
            let f = k * (xb - xa - rest);
            va += h * f / ma;
            vb -= h * f / mb;
            xa += h * va;
            xb += h * vb;
        }
        let b = mbs.system().body(0).unwrap();
        assert!((mbs.system().time() - h * (windows * steps) as f64).abs() < 1e-12);
        assert!((b.reference_moving_frame().frame.position.x - xa).abs() < 1e-12);
        assert!(
            (b.velocity.x - va).abs() < 1e-12,
            "{} vs {va}",
            b.velocity.x
        );
        // The spring has moved the bodies far from their free paths.
        assert!((xa - (0.1 + 0.3 * 0.8)).abs() > 1e-2);
    }
}
