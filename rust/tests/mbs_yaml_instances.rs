//! Several instances of a ChParserMbsYAML model in one system against the compiled parser: Populate, Depopulate, the
//! Find functions, external controllers, output and cable meshes (src/tests/rust/mbs-yaml-instances.sh).
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    mbs_yaml::{
        description::{MbsDescription, MotorActuation},
        instances::{MAX_INSTANCES, MAX_PARTS, MAX_PREFIX},
        BuildError, LoadController, LoadControllerLoads, Model, MotorController,
        MotorControllerActuations,
    },
    physics::Body,
};
use std::{cell::RefCell, rc::Rc};

const MACHINE: &str = include_str!("mbs-yaml-instances-model.yaml");
const CABLES: &str = include_str!("mbs-yaml-instances-cables.yaml");
const REFERENCE: &str = include_str!("mbs-yaml-instances.csv");
const SETTINGS: &str = "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const SOLVER: &str =
    "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  \
    time_step: 1e-3\nsolver:\n  type: SPARSE_LU\n";
const BODIES: [&str; 8] = ["ground", "b1", "b2", "b3", "b4", "b5", "b6", "b7"];
const NAMES: [&str; 17] = [
    "ground", "b1", "b2", "b3", "b4", "b5", "b6", "b7", "pin", "mount", "rod", "spring", "twist",
    "slide", "spin", "cable", "weight",
];
const PREFIXES: [&str; 3] = ["a_", "b_", "c_"];
/// The exceptions of the compiled parser, in the order of their codes from 1.
const MESSAGES: [&str; 7] = [
    "No YAML model loaded",
    "No MBS model loaded",
    "Incorrect model instance number",
    "Invalid body name",
    "Invalid motor name",
    "Invalid controller name",
    "Invalid motor",
];

fn frame(i: usize) -> Frame {
    [
        Frame::new(Vec3::new(1., 0., 0.5), Quat::from_axis_angle(Vec3::Z, 0.4)),
        Frame::new(
            Vec3::new(-1., 0.5, 0.),
            Quat::from_axis_angle(Vec3::X, -0.7),
        ),
        Frame::new(Vec3::new(0., 0., 2.), Quat::from_axis_angle(Vec3::Y, 0.2)),
    ][i]
}

/// The machine without its loads and motors.
fn bare() -> &'static str {
    MACHINE.split("# with drives\n").next().unwrap()
}

/// [`bare`] without the bushing, the only load left.
fn plain() -> String {
    let (head, tail) = bare().split_once("    - name: mount").unwrap();
    let tail = tail.split_once("  constraints:").unwrap().1;
    format!("{head}  constraints:{tail}")
}

fn load(model: &str, instances: usize, quirks: bool) -> Model {
    let mut d = MbsDescription::default();
    d.read_settings("scene", SETTINGS).unwrap();
    d.read_solver("solver", SOLVER).unwrap();
    d.read_model("model", model, "", &|_| true).unwrap();
    let mut model = Model::new(d, quirks).unwrap();
    for (i, prefix) in PREFIXES.iter().enumerate().take(instances) {
        assert_eq!(model.populate(frame(i), prefix).unwrap(), i);
    }
    model
}

struct Push {
    body: usize,
    speed: f64,
    x: f64,
    /// The speed of the body, which the owner of the model copies here before each step.
    seen: Rc<RefCell<Vec<Vec3>>>,
}
impl LoadController for Push {
    fn initialize(&mut self, model: &Model, instance: usize) {
        self.body = model.find_body("b4", Some(instance)).unwrap();
    }
    fn synchronize(&mut self, time: f64) {
        self.speed = self.seen.borrow()[self.body].z + time;
    }
    fn advance(&mut self, step: f64) {
        self.x += step * (1. + self.speed);
    }
    fn load(&self) -> Vec3 {
        Vec3::new(1. + self.x, -2. + self.speed, 3. * self.x)
    }
}

#[derive(Default)]
struct Spin {
    gain: f64,
    t: f64,
    x: f64,
}
impl MotorController for Spin {
    fn initialize(&mut self, _: &Model, instance: usize) {
        self.gain = 1. + instance as f64;
    }
    fn synchronize(&mut self, time: f64) {
        self.t = time;
    }
    fn advance(&mut self, step: f64) {
        self.x += step * (5. * self.t).cos();
    }
    fn actuation(&self) -> f64 {
        self.gain * (0.4 + self.x + 2. * self.t)
    }
}

/// A model with the speeds that its controllers read.
struct Scene {
    model: Model,
    seen: Rc<RefCell<Vec<Vec3>>>,
}
impl Scene {
    fn new(text: &str, instances: usize, quirks: bool) -> Self {
        let model = load(text, instances, quirks);
        Self {
            model,
            seen: Rc::default(),
        }
    }
    fn push(&mut self, instance: usize) -> Result<(), BuildError> {
        let controller = Push {
            body: 0,
            speed: 0.,
            x: 0.,
            seen: Rc::clone(&self.seen),
        };
        self.model
            .attach_load_controller(Rc::new(RefCell::new(controller)), "push", instance)
    }
    fn spin(&mut self, instance: usize) -> Result<(), BuildError> {
        self.model
            .attach_motor_controller(Rc::new(RefCell::new(Spin::default())), "spin", instance)
    }
    fn step(&mut self) {
        let bodies = self.model.system().bodies();
        *self.seen.borrow_mut() = bodies.iter().map(|b| b.velocity).collect();
        self.model.step().unwrap();
    }
}

fn state(b: &Body) -> [f64; 13] {
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

fn rows(case: usize, kind: usize) -> Vec<Vec<f64>> {
    REFERENCE
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == case as f64 && r[1] == kind as f64)
        .map(|r| r[2..].to_vec())
        .collect()
}

/// The largest errors of the positions and of the velocities of the rows of kind 0 of one step.
fn compare(model: &Model, rows: &[Vec<f64>], names: &[&str], step: usize, worst: &mut [f64; 2]) {
    let mut count = 0;
    for r in rows.iter().filter(|r| r[0] == step as f64) {
        let list = model.find_bodies(names[r[2] as usize]);
        assert_eq!(list.len() * names.len() - list.len(), {
            let step = |q: &&Vec<f64>| q[0] == step as f64;
            rows.iter().filter(step).count()
        });
        let body = model.system().body(list[r[1] as usize]).unwrap();
        assert!((model.system().time() - r[3]).abs() < 1e-14);
        for (k, (got, want)) in state(body).iter().zip(&r[4..17]).enumerate() {
            let kind = usize::from(k > 6);
            worst[kind] = worst[kind].max((got - want).abs());
        }
        count += 1;
    }
    assert!(count > 0, "step {step}");
}

/// Compare the cable nodes with the rows of kind 3.
fn compare_nodes(model: &Model, rows: &[Vec<f64>], step: usize, worst: &mut [f64; 2]) {
    let meshes = model.find_meshes("cable");
    let rows: Vec<_> = rows.iter().filter(|r| r[0] == step as f64).collect();
    assert_eq!(rows.len(), 5 * meshes.len());
    for r in rows {
        let mesh = model.system().mesh(meshes[r[1] as usize]).unwrap();
        let (x, v) = mesh.node(r[2] as usize).unwrap();
        for k in 0..6 {
            worst[0] = worst[0].max((x[k] - r[3 + k]).abs());
        }
        for k in 0..3 {
            worst[1] = worst[1].max((v[k] - r[9 + k]).abs());
        }
    }
}

/// Bounds of positions (m) and velocities (m/s, rad/s), three times the largest measured or more. The model with the
/// bushing `mount`, whose matrices are forward differences, has 1.7e-11 and 4.1e-9; without it 6.3e-14 and 4.1e-11 remain,
/// from the residual of the rows.
const BOUNDS: [f64; 2] = [6e-11, 1.5e-8];
const PLAIN_BOUNDS: [f64; 2] = [3e-13, 1.5e-10];

fn check(case: usize, worst: [f64; 2], bounds: [f64; 2]) {
    println!("case {case}: {:.1e} {:.1e}", worst[0], worst[1]);
    assert!(
        worst[0] <= bounds[0] && worst[1] <= bounds[1],
        "case {case}: {worst:?} above {bounds:?}"
    );
}

/// `Populate`, `AttachLoadController`, `AttachMotorController`, `ApplyLoadControllerLoads` and
/// `ApplyMotorControllerActuations`: [`Model::populate`], [`Model::attach_load_controller`],
/// [`Model::attach_motor_controller`], [`Model::apply_loads`], [`Model::apply_actuations`].
#[test]
fn instances_with_controllers_step_as_compiled() {
    for case in [0, 1, 2, 4] {
        let rows = rows(case, 0);
        let mut s = Scene::new(MACHINE, 2, true);
        match case {
            0 => {
                s.push(0).unwrap();
                s.spin(1).unwrap();
            }
            1 => {
                s.push(0).unwrap();
                s.push(1).unwrap();
            }
            2 => s.spin(0).unwrap(),
            _ => {}
        }
        let mut worst = [0.; 2];
        if case == 0 {
            compare(&s.model, &rows, &BODIES, 0, &mut worst);
        }
        for step in 1..=20 {
            if case == 4 {
                let t = s.model.system().time();
                let loads =
                    LoadControllerLoads::from([("push".into(), Vec3::new(1. + t, 2., -3.))]);
                s.model.apply_loads(&loads).unwrap();
                let set = MotorControllerActuations::from([("spin".into(), 0.3 + 4. * t)]);
                s.model.apply_actuations(&set).unwrap();
            }
            s.step();
            compare(&s.model, &rows, &BODIES, step, &mut worst);
        }
        check(case, worst, BOUNDS);
    }
}

/// `Depopulate`, `GetNumInstances` and `FindBodiesByName`: [`Model::depopulate`], [`Model::num_instances`],
/// [`Model::find_bodies`]. Case 13 removes an instance with motors: the compiled LU fails and the bodies drift.
#[test]
fn the_instances_left_step_as_compiled() {
    for (case, gone) in [(3, 0), (5, 1)] {
        let states = rows(case, 0);
        let mut model = load(&plain(), 3, true);
        let mut worst = [0.; 2];
        for step in 1..=20 {
            if step == 6 {
                model.depopulate(gone).unwrap();
                if case == 3 {
                    let want: Vec<_> = rows(case, 4).iter().map(|r| r[1]).collect();
                    let found = model.find_bodies("b1").len();
                    assert_eq!(want, [model.num_instances() as f64, found as f64]);
                }
            }
            model.step().unwrap();
            compare(&model, &states, &BODIES, step, &mut worst);
        }
        check(case, worst, PLAIN_BOUNDS);
    }
    let mut model = load(MACHINE, 2, true);
    model.depopulate(0).unwrap();
    model.step().unwrap();
    let mut worst = [0.; 2];
    compare(&model, &rows(13, 0), &BODIES, 1, &mut worst);
    check(13, worst, [1e-15, 2e-15]);
}

/// The error code of a call, as the reference numbers the exceptions.
fn code<T>(result: Result<T, BuildError>) -> f64 {
    result.map_or_else(
        |e| 1. + MESSAGES.iter().position(|m| *m == e.reason).unwrap() as f64,
        |_| 0.,
    )
}

/// `HasModelData`, `HasSolverData`, `CreateSystem` without files and the exceptions of the Find, Attach and Apply
/// functions: [`Model::has_model_data`], [`Model::has_solver_data`], [`Model::find_body`], [`Model::find_motor`],
/// [`Model::find_mesh`], [`Model::find_node_xyz`], [`Model::find_node_xyzrot`], [`Model::find_motors`],
/// [`Model::find_meshes`].
#[test]
fn errors_are_those_of_the_compiled_parser() {
    let want = rows(9, 1);
    let mut got: Vec<Vec<f64>> = Vec::new();
    let has = |m: &Model| {
        vec![
            f64::from(u8::from(m.has_model_data())),
            f64::from(u8::from(m.has_solver_data())),
            m.num_instances() as f64,
        ]
    };
    let mut empty = Scene {
        model: Model::new(MbsDescription::default(), true).unwrap(),
        seen: Rc::default(),
    };
    got.push(has(&empty.model));
    got.push(vec![code(empty.model.populate(Frame::IDENTITY, ""))]);
    got.push(vec![empty.model.num_instances() as f64]);
    got.push(vec![code(empty.push(0))]);
    got.push(vec![code(empty.spin(0))]);
    let system = empty.model.system();
    let nsc = f64::from(u8::from(system.smc().is_none()));
    got.push(vec![
        nsc,
        system.gravity.x,
        system.gravity.y,
        system.gravity.z,
    ]);
    let mut s = Scene::new(MACHINE, 0, true);
    got.push(has(&s.model));
    got.push(vec![code(s.push(0))]);
    s.model.populate(frame(0), "a_").unwrap();
    let push = || {
        Rc::new(RefCell::new(Push {
            body: 0,
            speed: 0.,
            x: 0.,
            seen: Rc::default(),
        }))
    };
    let spin = || Rc::new(RefCell::new(Spin::default()));
    let m = &mut s.model;
    got.push(vec![code(m.attach_load_controller(push(), "none", 0))]);
    got.push(vec![code(m.attach_load_controller(push(), "push", 1))]);
    got.push(vec![code(m.attach_motor_controller(spin(), "none", 0))]);
    got.push(vec![code(m.attach_motor_controller(spin(), "slide", 0))]);
    got.push(vec![code(m.attach_motor_controller(spin(), "spin", 1))]);
    got.push(vec![code(m.find_body("none", None))]);
    got.push(vec![code(m.find_body("b1", Some(1)))]);
    got.push(vec![code(m.find_motor("none", None))]);
    got.push(vec![code(m.find_motor("spin", Some(1)))]);
    got.push(vec![code(m.find_mesh("none", None))]);
    got.push(vec![code(m.find_node_xyz("none", 0, None))]);
    got.push(vec![code(m.find_node_xyzrot("none", 0, None))]);
    let none = [("none".to_owned(), Vec3::ZERO)];
    got.push(vec![code(m.apply_loads(&none.into()))]);
    got.push(vec![code(
        m.apply_actuations(&[("none".into(), 0.)].into()),
    )]);
    got.push(vec![code(
        m.apply_actuations(&[("slide".into(), 0.)].into()),
    )]);
    let found = m.find_bodies("none").len() + m.find_motors("none").len();
    got.push(vec![(found + m.find_meshes("none").len()) as f64]);
    assert_eq!(got.len(), want.len());
    for (i, (got, want)) in got.iter().zip(&want).enumerate() {
        assert_eq!(want[0], i as f64);
        assert_eq!(got[..], want[1..1 + got.len()], "call {i}");
    }
}

/// The numbers of the output rows of one frame: list, 26 * instance + name, numbers.
fn output(model: &Model) -> Vec<Vec<f64>> {
    let c = model.output_components().unwrap();
    let mut out = Vec::new();
    let mut add = |list: usize, full: &str, values: &[&[f64]]| {
        let instance = PREFIXES.iter().position(|p| *p == &full[..2]).unwrap();
        let name = NAMES.iter().position(|n| *n == &full[2..]).unwrap();
        let mut row = vec![list as f64, (26 * instance + name) as f64];
        row.extend(values.iter().copied().flatten());
        out.push(row);
    };
    let v = |v: Vec3| [v.x, v.y, v.z];
    for b in &c.bodies {
        let f = |f: &chrono_rs::chrono_io::output::FrameState| {
            let q = f.rot;
            let mut out = v(f.pos).to_vec();
            out.extend([q.w, q.x, q.y, q.z]);
            for part in [f.lin_vel, f.ang_vel, f.lin_acc, f.ang_acc] {
                out.extend(v(part));
            }
            out
        };
        add(0, &b.name, &[&f(&b.com), &f(&b.reference)]);
    }
    for j in &c.joints {
        add(
            1,
            &j.name,
            &[
                &v(j.force1),
                &v(j.force2),
                &v(j.torque1),
                &v(j.torque2),
                &j.violations,
            ],
        );
    }
    for b in &c.bushings {
        add(2, &b.name, &[&v(b.force), &v(b.torque)]);
    }
    for t in &c.tsdas {
        add(
            3,
            &t.name,
            &[&v(t.point1), &v(t.point2), &[t.length, t.velocity, t.force]],
        );
    }
    for r in &c.rsdas {
        add(4, &r.name, &[&[r.angle, r.velocity, r.torque]]);
    }
    for (list, motors) in [(5, &c.lin_motors), (6, &c.rot_motors)] {
        for m in motors {
            add(list, &m.name, &[&[m.pos, m.vel, m.load]]);
        }
    }
    for m in &c.mesh_nodes {
        for n in &m.nodes {
            add(
                7,
                &m.mesh,
                &[
                    &[f64::from(n.id)],
                    &v(n.pos),
                    &v(n.lin_vel),
                    &v(n.slope.unwrap()),
                ],
            );
        }
    }
    out
}

/// Bounds of the output lists, relative above 1, three times the largest measured or more: bodies 3.5e-7 and joints 1.2e-7
/// (accelerations and multipliers are speed errors over the step of 1e-3 s), bushings 1.1e-7 (stiffness 7e3 N/m), springs
/// 5.4e-14, torsion 1.8e-9, linear motors 7.0e-16, rotation motors 3.8e-13.
const OUTPUT_BOUNDS: [f64; 8] = [1.5e-6, 4e-7, 4e-7, 2e-13, 6e-9, 3e-15, 1.5e-12, 0.];

/// `GetOutputComponents`: [`Model::output_components`].
#[test]
fn output_holds_the_numbers_of_the_compiled_parser() {
    let want = rows(6, 2);
    let mut s = Scene::new(MACHINE, 2, true);
    s.push(0).unwrap();
    s.spin(1).unwrap();
    let mut seen = 0;
    for frame in 0..3 {
        for _ in 0..if frame > 0 { 10 } else { 0 } {
            s.step();
        }
        let got = output(&s.model);
        let want: Vec<_> = want.iter().filter(|r| r[0] == frame as f64).collect();
        assert_eq!(got.len(), want.len());
        let mut worst = [0f64; 8];
        for got in &got {
            let want = want.iter().find(|w| w[1..3] == got[..2]).unwrap();
            assert_eq!(got.len() - 2, want[3] as usize, "{want:?}");
            let list = got[0] as usize;
            for (g, w) in got[2..].iter().zip(&want[4..]) {
                worst[list] = worst[list].max((g - w).abs() / w.abs().max(1.));
            }
            seen += got.len() - 2;
        }
        println!("frame {frame}: {worst:?}");
        for (error, bound) in worst.iter().zip(OUTPUT_BOUNDS) {
            assert!(*error <= bound, "frame {frame}: {worst:?}");
        }
    }
    assert_eq!(seen, 2070);
}

/// The machine with cables: `FindMeshByName`, `FindNodeXYZ`, the shapes of `CreateFEAVisualizationAssets`
/// ([`Model::mesh_shapes`]) and the nodes in the output. The LU of case 8 fails as the bodies of both instances hold the
/// nodes of the first one, so nothing moves.
#[test]
fn cable_meshes_step_as_compiled() {
    for case in [7, 8] {
        let (bodies, nodes, values) = (rows(case, 0), rows(case, 3), rows(case, 4));
        let mut model = load(CABLES, 0, true);
        model.populate(Frame::IDENTITY, "a_").unwrap();
        if case == 8 {
            model.populate(frame(1), "b_").unwrap();
        }
        let mut worst = [0.; 2];
        for step in 0..=20 {
            if step > 0 {
                model.step().unwrap();
            }
            compare(&model, &bodies, &["ground", "weight"], step, &mut worst);
            compare_nodes(&model, &nodes, step, &mut worst);
        }
        // Measured: 2.5e-11 m and 6.6e-10 m/s; the elastic forces of a cable are forward differences.
        check(case, worst, [1e-10, 3e-9]);
        if case == 7 {
            let got = output(&model);
            let want = rows(7, 2);
            assert_eq!(got.len(), want.len());
            for got in got {
                let want = want
                    .iter()
                    .find(|w| w[1..3] == got[..2] && (got[0] < 7. || w[4] == got[2]));
                let want = &want.unwrap()[4..got.len() + 2];
                for (g, w) in got[2..].iter().zip(want) {
                    // Measured: 3.5e-7 for the accelerations of the weight.
                    assert!((g - w).abs() <= 1.5e-6 * w.abs().max(1.), "{g} {w}");
                }
            }
            let shapes = model.mesh_shapes("cable", None).unwrap();
            assert_eq!(values[0][1] as usize, shapes.len());
            for (s, want) in shapes.iter().zip(&values[1..]) {
                let got = [
                    f64::from(s.data as u8),
                    f64::from(s.glyph as u8),
                    f64::from(s.colormap as u8),
                    s.symbols_thickness,
                ];
                assert_eq!(got, want[1..5]);
            }
            let color = shapes[1].symbols_color;
            assert_eq!([color.r, color.g, color.b], [1., 0., 0.]);
            assert_eq!((shapes[0].range, shapes[0].smooth_faces), ([0., 1.5], true));
        } else {
            // Node 7 of the list that the instances share is node 2 of the second.
            let (mesh, node) = model.find_node_xyz("cable", 7, Some(0)).unwrap();
            assert_eq!(
                (mesh, node),
                (model.find_mesh("cable", Some(1)).unwrap(), 2)
            );
            let x = model.system().mesh(mesh).unwrap().node(node).unwrap().0;
            assert_eq!(x[..3], values[0][1..4]);
            for i in 0..2 {
                let shapes = model.mesh_shapes("cable", Some(i)).unwrap();
                assert_eq!(values[1 + i][1] as usize, shapes.len());
            }
        }
    }
}

/// The largest difference of the states of two lists of bodies.
fn gap(a: &Model, first: usize, b: &Model, other: usize, count: usize) -> f64 {
    let mut worst = 0f64;
    for i in 0..count {
        let x = state(a.system().body(first + i).unwrap());
        let y = state(b.system().body(other + i).unwrap());
        for (x, y) in x.iter().zip(y) {
            worst = worst.max((x - y).abs());
        }
    }
    worst
}

/// By default an instance leaves the system with all its elements, and the others move as if it had never been there. The
/// compiled class leaves its bushings, loads and motors behind.
#[test]
fn removal_leaves_the_other_instances_alone() {
    let mut alone = load(MACHINE, 0, false);
    alone.populate(frame(1), "b_").unwrap();
    let mut model = load(MACHINE, 3, false);
    for step in 0..20 {
        if step == 5 {
            model.depopulate(2).unwrap();
            model.depopulate(0).unwrap();
            assert_eq!(model.num_instances(), 1);
            assert_eq!(model.first_body(0), Some(8));
        }
        for m in [&mut alone, &mut model] {
            let t = m.system().time();
            m.set_load("b_push", Vec3::new(1., t, 2.)).unwrap();
            m.set_actuation("b_spin", 1. + t).unwrap();
            m.step().unwrap();
        }
    }
    // The rows are swept one component at a time, so the difference is zero.
    let worst = gap(&alone, 0, &model, 8, 8);
    println!("alone: {worst:.1e}");
    assert!(worst == 0., "{worst:e}");
    let shift = |m: &Model| m.output_components().unwrap();
    let (a, b) = (shift(&alone), shift(&model));
    assert_eq!(a.joints.len(), b.joints.len());
    assert_eq!(
        [b.bodies.len(), b.lin_motors.len(), b.rot_motors.len()],
        [8, 1, 1]
    );
    // A place is free again: the new instance steps as one of its own. The force on b7 is a function of the time.
    let mut second = load(MACHINE, 0, false);
    second.populate(frame(2), "d_").unwrap();
    assert_eq!(model.populate(frame(2), "d_").unwrap(), 1);
    let first = model.first_body(1).unwrap();
    for m in [&mut second, &mut model] {
        m.set_actuation("d_spin", 0.7).unwrap();
        m.step().unwrap();
    }
    let worst = gap(&second, 0, &model, first, 7);
    println!("new: {worst:.1e}");
    assert!(worst == 0., "{worst:e}");
    // The compiled parser leaves the bushing of the removed instance on the bodies that take the places of its own.
    let mut model = load(bare(), 2, false);
    model.depopulate(0).unwrap();
    for _ in 0..20 {
        model.step().unwrap();
    }
    let mut worst = [0.; 2];
    compare(&model, &rows(14, 0), &BODIES, 20, &mut worst);
    println!("leftover bushing: {worst:?}");
    assert!(worst[1] > 1e-3, "{worst:?}");
}

/// The Find functions with several instances, motors and meshes: each name gives its own element of its own instance.
#[test]
fn names_find_their_own_motor_and_mesh() {
    let m = load(MACHINE, 3, false);
    for (item, name) in ["spin", "slide"].into_iter().enumerate() {
        let all = [0, 1, 2].map(|i| m.find_motor(name, Some(i)).unwrap());
        assert_eq!(m.find_motors(name), all);
        assert_eq!(m.find_motor(name, None).unwrap(), all[2]);
        for (i, place) in all.into_iter().enumerate() {
            assert_eq!(place, 2 * i + item);
            assert_eq!(m.motors[place].name, format!("{}{name}", PREFIXES[i]));
        }
    }
    let (head, beam) = CABLES.split_once("    - name: cable\n").unwrap();
    let beam = beam.split_once("    constraints:").unwrap().0;
    let two = CABLES.replace(
        "    constraints:",
        &format!("    - name: other\n{beam}    constraints:"),
    );
    assert!(two.starts_with(head));
    let m = load(&two, 2, false);
    let out = m.output_components().unwrap();
    for (item, name) in ["cable", "other"].into_iter().enumerate() {
        let all = [0, 1].map(|i| m.find_mesh(name, Some(i)).unwrap());
        assert_eq!(m.find_meshes(name), all);
        for (i, id) in all.into_iter().enumerate() {
            assert_eq!(id, 2 * i + item);
            assert_eq!(out.mesh_nodes[id].mesh, format!("{}{name}", PREFIXES[i]));
            assert_eq!(m.find_node_xyz(name, 4, Some(i)).unwrap(), (id, 4));
        }
    }
}

/// A load with a function that only its table gives keeps that function when an earlier instance leaves.
#[test]
fn tables_of_loads_stay_with_their_instance() {
    let (head, tail) = MACHINE.split_once("      load: [1, 2, 3]\n").unwrap();
    let table = "      modulation_function:\n        type: DATA\n        \
                 data: [[0, 0], [0.01, 30], [1, 40]]\n";
    let model = format!("{head}      load: [1, 2, 3]\n{table}{tail}");
    let mut alone = load(&model, 0, false);
    alone.populate(frame(1), "b_").unwrap();
    let mut other = load(&model, 2, false);
    other.depopulate(0).unwrap();
    let mut still = load(MACHINE, 0, false);
    still.populate(frame(1), "b_").unwrap();
    for _ in 0..20 {
        for m in [&mut alone, &mut other, &mut still] {
            m.step().unwrap();
        }
    }
    assert_eq!(gap(&alone, 0, &other, 8, 8), 0.);
    let change = gap(&alone, 0, &still, 0, 8);
    assert!(change > 1e-2, "the table acts: {change:e}");
}

/// `compiled_quirks` reaches the bushings, whose results differ by less than the tolerances of the replays.
#[test]
fn quirks_reach_the_bushings() {
    for quirks in [true, false] {
        let m = load(MACHINE, 1, quirks);
        assert_eq!(m.system().bushing(0).unwrap().compiled_quirks, quirks);
    }
}

/// By default each controller drives the motor or load of its own instance, and an applied actuation is the setpoint.
#[test]
fn controllers_drive_their_instance_by_default() {
    let mut s = Scene::new(MACHINE, 2, false);
    s.push(0).unwrap();
    s.push(1).unwrap();
    s.spin(0).unwrap();
    assert_eq!(s.push(1).unwrap_err().reason, "a controller is attached");
    assert_eq!(s.spin(0).unwrap_err().reason, "a controller is attached");
    s.step();
    let speeds = |m: &Model| {
        m.find_motors("spin")
            .iter()
            .map(|&i| m.motor_speed(&m.motors[i]))
            .collect::<Vec<_>>()
    };
    let [a, b] = speeds(&s.model)[..] else {
        panic!()
    };
    assert!((a - 0.401).abs() < 1e-10 && b.abs() < 1e-10, "{a} {b}");
    let mut one = Scene::new(MACHINE, 2, false);
    one.push(0).unwrap();
    one.step();
    let speed = |m: &Model, i| m.system().body(m.find_bodies("b4")[i]).unwrap().velocity;
    assert!((speed(&s.model, 0) - speed(&one.model, 0)).norm() < 1e-10);
    assert!((speed(&s.model, 1) - speed(&one.model, 1)).norm() > 1e-4);
    // The controller of the instance left follows it.
    s.model.depopulate(1).unwrap();
    s.step();
    assert!((speeds(&s.model)[0] - (0.402)).abs() < 3e-3);
    let mut model = load(MACHINE, 2, false);
    model
        .apply_actuations(&[("spin".into(), 0.3)].into())
        .unwrap();
    model.step().unwrap();
    for speed in speeds(&model) {
        assert!((speed - 0.3).abs() < 1e-10, "{speed}");
    }
}

/// Same unit cable and poses as utest_PARSERS_mbs_instances.cpp. Check positions and slopes before stepping.
#[test]
fn cable_instances_use_local_nodes() {
    let cable = CABLES
        .replace("end_point: [0.5,", "end_point: [1,")
        .replace("location: [0.6,", "location: [1,");
    let mut model = load(&cable, 0, false);
    let origin = Vec3::new(2., 3., 4.);
    let turned = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2)
        * Quat::from_axis_angle(Vec3::X, 0.7);
    let poses = [
        Frame::IDENTITY,
        Frame::IDENTITY,
        Frame::new(origin, Frame::IDENTITY.rotation),
        Frame::new(origin, turned),
    ];
    for (i, pose) in poses.into_iter().enumerate() {
        assert_eq!(model.populate(pose, &format!("{i}_")).unwrap(), i);
        let mesh = model.find_mesh("cable", None).unwrap();
        assert_eq!(mesh, i);
        for n in 0..=4 {
            assert_eq!(model.find_node_xyz("cable", n, Some(i)).unwrap(), (mesh, n));
            let x = model.system().mesh(mesh).unwrap().node(n).unwrap().0;
            let slope = if i == 3 { Vec3::Y } else { Vec3::X };
            let expected = pose.position + slope * (n as f64 * 0.25);
            assert!((Vec3::new(x[0], x[1], x[2]) - expected).norm() < 1e-12);
            assert!((Vec3::new(x[3], x[4], x[5]) - slope).norm() < 1e-12);
        }
        assert!(model.find_node_xyzrot("cable", 0, None).is_err());
    }
    model.depopulate(0).unwrap();
    assert_eq!(model.num_instances(), 3);
    assert_eq!(model.populate(Frame::IDENTITY, "new_").unwrap(), 3);
}

/// By default the beams of an instance stand in its model frame, with the bodies on their own nodes: a turned instance is
/// the turned motion of one at the origin.
#[test]
fn cables_stand_in_the_model_frame_by_default() {
    let mut turned = load(CABLES, 0, false);
    turned.populate(Frame::IDENTITY, "a_").unwrap();
    // A turn about gravity keeps the problem the same.
    let gravity = Vec3::new(0.5, -1., -9.81);
    let axis = gravity / gravity.norm();
    let place = Frame::new(Vec3::new(3., 1., 2.), Quat::from_axis_angle(axis, 0.9));
    assert_eq!(turned.populate(place, "b_").unwrap(), 1);
    for _ in 0..20 {
        turned.step().unwrap();
    }
    let node = |i: usize| {
        let (mesh, node) = turned.find_node_xyz("cable", 3, Some(i)).unwrap();
        let x = turned.system().mesh(mesh).unwrap().node(node).unwrap().0;
        Vec3::new(x[0], x[1], x[2])
    };
    let moved = place.position + place.rotation.rotate(node(0));
    let worst = (moved - node(1)).norm();
    println!("turned: {worst:.1e}");
    assert!(worst < 1e-9, "{worst:e}");
    assert!((node(0) - Vec3::new(0.375, 0., 0.)).norm() > 1e-4);
    let shapes = |i| turned.mesh_shapes("cable", Some(i)).unwrap().len();
    assert_eq!([shapes(0), shapes(1)], [2, 2]);
    assert!(turned.find_node_xyz("cable", 5, Some(0)).is_err());
    // Removal takes the mesh and its links along.
    assert!(turned.depopulate(0).is_ok());
    assert_eq!(turned.system().mesh_ids().len(), 1);
    turned.step().unwrap();
}

/// `WriteOutput`: [`Model::write_output`]. The compiled class uses a null pointer without an output format.
#[test]
fn write_output_gives_the_file_of_the_base_class() {
    let mut model = load(MACHINE, 1, false);
    assert!(!model.write_output(0, 0.).unwrap());
    assert!(model.parser().output_file().unwrap().is_none());
    let mut d = MbsDescription::default();
    let settings = format!("{SETTINGS}output:\n  format: ASCII\n  mode: FRAMES\n  fps: 100\n");
    d.read_settings("scene", &settings).unwrap();
    d.read_solver("solver", SOLVER).unwrap();
    d.read_model("model", MACHINE, "", &|_| true).unwrap();
    let mut model = Model::new(d, false).unwrap();
    model.populate(frame(0), "a_").unwrap();
    assert!(model.write_output(0, 0.).unwrap());
    model.step().unwrap();
    assert!(model.write_output(1, 1e-3).unwrap());
    let (name, bytes) = model.parser().output_file().unwrap().unwrap();
    assert!(name.contains("machine"), "{name}");
    let text = String::from_utf8(bytes).unwrap();
    for part in [
        "'a_b1'",
        "'a_pin'",
        "'a_mount'",
        "'a_spring'",
        "'a_twist'",
        "'a_slide'",
        "'a_spin'",
    ] {
        assert_eq!(text.matches(part).count(), 2, "{part}");
    }
}

/// `GetMotorActuationTypeString`: [`MotorActuation::name`]. The names are those of ChParserMbsYAML.cpp:1989.
#[test]
fn actuation_types_have_their_compiled_names() {
    use MotorActuation::{Force, None, Position, Speed};
    let names = [Position, Speed, Force, None].map(MotorActuation::name);
    assert_eq!(names, ["position", "speed", "force", "none"]);
}

/// A refused call names the reason and leaves the model as it was.
#[test]
fn refused_calls_change_nothing() {
    let mut model = load(MACHINE, 2, false);
    let before = format!("{model:?}");
    let frames = [
        Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY),
        Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        },
        Frame::new(Vec3::new(1e300, 0., 0.), Quat::IDENTITY),
    ];
    for frame in frames {
        assert!(model.populate(frame, "c_").is_err(), "{frame:?}");
    }
    for prefix in ["x".repeat(MAX_PREFIX + 1), "a\n".into(), "a\0".into()] {
        assert!(model.populate(frame(0), &prefix).is_err());
    }
    assert!(model.depopulate(2).is_err());
    assert!(model.depopulate(usize::MAX).is_err());
    let loads = |x: f64, name: &str| {
        LoadControllerLoads::from([("push".into(), Vec3::Z), (name.into(), Vec3::X * x)])
    };
    assert!(model.apply_loads(&loads(1., "zzz")).is_err());
    assert!(model
        .apply_loads(&[("push".into(), Vec3::X * f64::NAN)].into())
        .is_err());
    for (name, value) in [("zzz", 1.), ("slide", 1.), ("spin", f64::INFINITY)] {
        let set = MotorControllerActuations::from([(name.into(), value)]);
        assert!(model.apply_actuations(&set).is_err());
    }
    let both = [("spin".into(), 1.), ("zzz".into(), 1.)];
    assert!(model.apply_actuations(&both.into()).is_err());
    assert_eq!(format!("{model:?}"), before);
    // An actuation that no step can follow, and a value that is not finite, stop the step alone.
    struct Broken;
    impl LoadController for Broken {
        fn load(&self) -> Vec3 {
            Vec3::X * f64::NAN
        }
    }
    let broken = Rc::new(RefCell::new(Broken));
    model.attach_load_controller(broken, "push", 0).unwrap();
    let system = format!("{:?}", model.system());
    assert!(model.step().is_none());
    assert_eq!(format!("{:?}", model.system()), system);
    // The compiled class leaves elements behind that write to the bodies of other instances, or outside of the matrix.
    let mut compiled = load(bare(), 2, true);
    assert!(compiled.depopulate(0).is_err());
    let mut compiled = load(MACHINE, 2, true);
    assert!(compiled.depopulate(1).is_err());
    compiled.depopulate(0).unwrap();
    assert!(compiled.populate(frame(0), "c_").is_err());
    assert!(compiled.find_body("b1", None).is_err());
}

/// The largest numbers of instances and of elements, and one more.
#[test]
fn the_number_of_instances_is_limited() {
    let small = "chrono-version: 11.0\nmodel:\n  bodies:\n    - name: a\n      mass: 1\n      \
        location: [0, 0, 0]\n      inertia:\n        moments: [1, 1, 1]\n";
    let mut model = load(small, 0, false);
    for i in 0..MAX_INSTANCES {
        assert_eq!(model.populate(frame(0), "").unwrap(), i);
    }
    assert_eq!(
        model.populate(frame(0), "").unwrap_err().reason,
        "too many instances"
    );
    model.step().unwrap();
    // 17 elements for each machine, those of the removed ones included.
    let mut model = load(MACHINE, 1, false);
    let mut count = 1;
    while model.populate(frame(0), "").is_ok() {
        count += 1;
        model.depopulate(0).unwrap();
    }
    assert_eq!(count, MAX_PARTS / 17);
    assert_eq!(
        model.populate(frame(0), "").unwrap_err().reason,
        "too many instances"
    );
}
