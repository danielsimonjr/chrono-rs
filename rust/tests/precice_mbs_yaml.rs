//! The YAML constructor of ChPreciceAdapterMbs against the compiled adapter
//! and parser (src/tests/rust/precice-mbs-yaml.sh, which lists the cases):
//! Mbs::from_yaml with the coupling bodies, their points and the added mass,
//! the soft real time and the output frames of the coupling bodies.
use chrono_rs::math::Vec3;
use chrono_rs::physics::{Body, System};
use chrono_rs::precice::{
    reset_compiled_frame_counters, Adapter, Error, Mbs, OutputDb, Script, ScriptedPartner, Solver,
    Trace, YamlFiles,
};
use std::cell::{Cell, RefCell};
use std::rc::Rc;

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

/// |a - b| <= TOL (1 + |b|), as in precice_mbs.rs.
const TOL: f64 = 1e-12;
/// Bound of the rotor states: the joint solver stops at a velocity residual
/// of 1e-10 per step, and the motor rows amplify it (2e-9 measured).
const ROTOR_TOL: f64 = 5e-9;
/// Bound of the accelerations of case 2, whose added mass is some 500 times
/// the mass of the body: the C++ itself moves by 2.0e-12 there between its
/// Barzilai-Borwein and SparseLU solvers.
const HEAVY_TOL: f64 = 5e-12;
/// Step size of case 0, in s.
const STEP: f64 = 0.025;

/// The bound of value `k` of a row of case 0: the rotor comes before the free
/// ball in every row, and its accelerations are velocity changes over a step.
fn bound(row: &[f64], k: usize) -> f64 {
    let rotor = match row[0] {
        // Time, then force and torque per body: the torque of the point
        // forces follows the pose of the rotor.
        2. => (5..8).contains(&k),
        // Time, step, then 13 numbers per body.
        5. => (3..16).contains(&k),
        // Mesh, data and vertex count, then 3 numbers per vertex: one per
        // body on the reference mesh, 4 of the 7 points on the point mesh.
        14. => (4..4 + 3 * if row[3] == 2. { 1 } else { 4 }).contains(&k),
        _ => false,
    };
    if !rotor {
        return TOL;
    }
    match (row[0], row[2]) {
        // Acceleration and AngularAcceleration of precice-mock.hpp.
        (14., 12. | 13.) => 2. * ROTOR_TOL / STEP,
        _ => ROTOR_TOL,
    }
}

/// File, text and replacement of the rejected inputs, from case 3 on.
const BAD: [[&str; 3]; 7] = [
    [
        "yaml-am.yaml",
        "    - name: second\n  added_mass",
        "    - name: third\n  added_mass",
    ],
    ["yaml-am.yaml", "  added_mass:", "  other_mass:"],
    [
        "yaml-h5.yaml",
        "    h5_filename: sphere.h5",
        "    h5_filename: sphere.h5\n    frame: INERTIAL",
    ],
    [
        "yaml-am.yaml",
        "      - name: first\n        data",
        "      - name: second\n        data",
    ],
    ["yaml-am.yaml", "    blocks:", "    parts:"],
    ["yaml-am.yaml", "    frame: body", "    frame: world"],
    [
        "yaml-am.yaml",
        "      - name: first\n        location",
        "      - name: second\n        location",
    ],
];

fn bytes(name: &str) -> Vec<u8> {
    let path = match name {
        "sphere.h5" => format!("{ROOT}/../data/fsi-tdpf/sphere_5.0/sphere.h5"),
        _ => format!("{ROOT}/tests/precice/{name}"),
    };
    std::fs::read(path).unwrap()
}

fn text(name: &str) -> String {
    String::from_utf8(bytes(name)).unwrap()
}

/// Mbs::from_yaml with every file that the inputs name.
fn load(xml: &str, yaml: &str, quirks: bool) -> Result<(Adapter<ScriptedPartner>, Mbs), Error> {
    let names = [
        "yaml-solver.yaml",
        "yaml-model.yaml",
        "yaml-free.yaml",
        "yaml-ball.txt",
        "yaml-rotor.obj",
        "sphere.h5",
    ];
    let data: Vec<Vec<u8>> = names.iter().map(|n| bytes(n)).collect();
    let files: YamlFiles = names
        .iter()
        .zip(&data)
        .map(|(n, d)| (*n, d.as_slice()))
        .collect();
    Mbs::from_yaml(&text(xml), yaml, &files, quirks)
}

fn push(v: &mut Vec<f64>, a: Vec3) {
    v.extend([a.x, a.y, a.z]);
}

fn named<'a>(s: &'a System, names: &[&str]) -> Vec<&'a Body> {
    names
        .iter()
        .map(|n| s.bodies().iter().find(|b| b.name() == *n).unwrap())
        .collect()
}

/// The rows of a run and the text of its output file.
fn run(
    xml: &str,
    yaml: &str,
    names: &'static [&'static str],
    output: bool,
) -> (Vec<Vec<f64>>, Option<String>) {
    let (mut adapter, mut mbs) = load(xml, yaml, true).unwrap();
    // No waiting in the test; the timer test below covers the wait.
    mbs.enforce_realtime(false);
    adapter.enable_output(output);
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner =
        ScriptedPartner::new(Script::reference(0.05, 0.2, 1, false), trace.clone()).unwrap();
    let t = trace.clone();
    mbs.set_before_step(Some(Box::new(move |s: &mut System, time, _| {
        let mut v = vec![2., time];
        for b in named(s, names) {
            let a = b.accumulator(0).unwrap();
            push(&mut v, a.force);
            push(&mut v, a.torque);
        }
        t.borrow_mut().push(v);
    })));
    let t = trace.clone();
    mbs.set_after_step(Some(Box::new(move |s: &mut System, time, step| {
        let mut v = vec![5., time, step];
        for b in named(s, names) {
            let r = b.reference_moving_frame().frame;
            push(&mut v, r.position);
            v.extend([r.rotation.w, r.rotation.x, r.rotation.y, r.rotation.z]);
            push(&mut v, b.velocity);
            push(&mut v, b.angular_velocity);
        }
        t.borrow_mut().push(v);
    })));
    adapter.initialize(partner, &mut mbs).unwrap();
    adapter.run(&mut mbs, 1000).unwrap();
    adapter.finalize(&mut mbs).unwrap();
    let file = adapter.output_file().map(|f| {
        let (name, bytes) = f.unwrap();
        assert!(name.ends_with("mbs_results.FRAMES.txt"), "{name}");
        String::from_utf8(bytes).unwrap()
    });
    let rows = trace.borrow().clone();
    (rows, file)
}

/// `Body <identifier> '<name>'`: the identifiers count the objects of each
/// process, so the lines are compared without them.
fn without_identifier(line: &str) -> String {
    match line.strip_prefix("Body ").and_then(|l| l.split_once(' ')) {
        Some((_, name)) => format!("Body {name}"),
        None => line.to_owned(),
    }
}

/// The numbers of a line and the text between them.
fn split(line: &str) -> (Vec<f64>, String) {
    let mut numbers = Vec::new();
    let words: Vec<&str> = line
        .split(' ')
        .map(|w| match w.parse::<f64>() {
            Ok(v) => {
                numbers.push(v);
                "#"
            }
            Err(_) => w,
        })
        .collect();
    (numbers, words.join(" "))
}

#[test]
fn replay_matches_the_compiled_yaml_constructor() {
    let csv = std::fs::read_to_string(format!("{ROOT}/tests/precice-mbs-yaml.csv")).unwrap();
    let rows_of = |id: usize| -> Vec<Vec<f64>> {
        csv.lines()
            .map(|l| l.split(',').collect::<Vec<_>>())
            .filter(|f| f[0].parse() == Ok(id) && f[1] != "51")
            .map(|f| f[1..].iter().map(|x| x.parse().unwrap()).collect())
            .collect()
    };
    let am = "mbs-am-static.xml";
    let cases: [(&str, &str, &[&str]); 3] = [
        ("mbs.xml", "yaml-mbs.yaml", &["rotor", "ball"]),
        (am, "yaml-am.yaml", &["first", "second"]),
        (am, "yaml-h5.yaml", &["second"]),
    ];
    reset_compiled_frame_counters();
    for (id, (xml, yaml, names)) in cases.into_iter().enumerate() {
        let (rows, file) = run(xml, &text(yaml), names, id == 0);
        let expected = rows_of(id);
        assert_eq!(rows.len(), expected.len(), "case {id}");
        let mut worst = 0f64;
        for (a, b) in rows.iter().zip(&expected) {
            assert_eq!(a.len(), b.len(), "case {id}: {a:?} vs {b:?}");
            for (k, (x, y)) in a.iter().zip(b).enumerate() {
                let error = (x - y).abs() / (1. + y.abs());
                let acceleration = b[0] == 14. && (b[2] == 12. || b[2] == 13.);
                let tol = match id {
                    0 => bound(b, k),
                    2 if acceleration => HEAVY_TOL,
                    _ => TOL,
                };
                assert!(error <= tol, "case {id} value {k}: {a:?} vs {b:?}");
                worst = worst.max(error);
            }
        }
        eprintln!(
            "case {id}: {} rows, largest relative error {worst:e}",
            rows.len()
        );
        if id > 0 {
            assert!(file.is_none());
            continue;
        }
        let expected: Vec<String> = csv
            .lines()
            .filter_map(|l| l.strip_prefix("0,51,"))
            .map(|h| {
                let b = (0..h.len()).step_by(2);
                String::from_utf8(
                    b.map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap())
                        .collect(),
                )
                .unwrap()
            })
            .collect();
        let file = file.unwrap();
        let lines: Vec<&str> = file.lines().collect();
        assert_eq!(lines.len(), expected.len());
        assert!(lines.len() > 50);
        // Six digits are printed: half a unit of the last one, and a value
        // at a rounding edge may print the next. The absolute part is the
        // bound of the row values.
        let mut rotor = false;
        for (a, b) in lines.iter().zip(&expected) {
            if a.starts_with("Body ") {
                rotor = a.ends_with("'rotor'");
            }
            let absolute = match (rotor, a.contains(" acc:")) {
                (false, _) => TOL,
                (true, false) => ROTOR_TOL,
                (true, true) => 2. * ROTOR_TOL / STEP,
            };
            let (a, b) = (split(&without_identifier(a)), split(&without_identifier(b)));
            assert_eq!((&a.1, a.0.len()), (&b.1, b.0.len()));
            for (x, y) in a.0.iter().zip(&b.0) {
                assert!((x - y).abs() <= 1e-5 * y.abs() + absolute, "{a:?} vs {b:?}");
            }
        }
    }
    for (k, [file, from, to]) in BAD.iter().enumerate() {
        assert_eq!(rows_of(3 + k), [[99.]]);
        let yaml = text(file);
        assert!(yaml.contains(from));
        let error = load(am, &yaml.replacen(from, to, 1), true).err();
        // Case 3 names a body that the model lacks.
        let expected = if k == 0 { Error::Model } else { Error::Yaml };
        assert_eq!(error, Some(expected), "case {}", 3 + k);
    }
}

#[test]
fn missing_files_and_unsupported_parts_are_refused() {
    let xml = text("mbs-am-static.xml");
    let yaml = text("yaml-am.yaml");
    let solver = bytes("yaml-solver.yaml");
    let model = bytes("yaml-free.yaml");
    let all: YamlFiles = [
        ("yaml-solver.yaml", solver.as_slice()),
        ("yaml-free.yaml", model.as_slice()),
    ]
    .into();
    let error = |yaml: &str, files: &YamlFiles| {
        Mbs::from_yaml::<ScriptedPartner>(&xml, yaml, files, false).err()
    };
    assert_eq!(error(&yaml, &all), None);
    for name in ["yaml-solver.yaml", "yaml-free.yaml"] {
        let mut files = all.clone();
        files.remove(name);
        assert_eq!(error(&yaml, &files), Some(Error::Model), "{name}");
    }
    // FEA meshes, STL points and an absent point file.
    let with = |to: &str| yaml.replacen("    - name: second\n  added_mass", to, 1);
    for to in [
        "    - name: second\n  meshes:\n    - name: cable\n  added_mass",
        "    - name: second\n      points: body.stl\n  added_mass",
        "    - name: second\n      points: absent.txt\n  added_mass",
    ] {
        assert_eq!(error(&with(to), &all), Some(Error::Model), "{to}");
    }
    let h5 = text("yaml-h5.yaml");
    assert_eq!(error(&h5, &all), Some(Error::Model));
}

/// EnforceRealtime: after each step the solver waits until the step size has
/// passed on the clock, counted from the last wait.
#[test]
fn soft_real_time_waits_for_the_step_on_the_clock() {
    let (_, mbs) = load("mbs-am-static.xml", &text("yaml-am.yaml"), false).unwrap();
    assert!(mbs.realtime(), "enforce_realtime of the YAML file");
    let (_, mbs) = load("mbs-am-static.xml", &text("yaml-h5.yaml"), false).unwrap();
    assert!(!mbs.realtime());

    let mut s = System::new(Vec3::ZERO);
    s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mut mbs = Mbs::new(s, 0.01).unwrap();
    let now = Rc::new(Cell::new(5_000u64));
    let clock = now.clone();
    // Each reading takes 1 ms.
    mbs.set_clock(Box::new(move || {
        clock.set(clock.get() + 1_000_000);
        clock.get()
    }));
    let mut time = 0.;
    let mut step = |mbs: &mut Mbs| {
        Solver::<ScriptedPartner>::advance(mbs, time, 0.01).unwrap();
        time = mbs.system().time();
        now.get()
    };
    let start = step(&mut mbs);
    assert_eq!(start, 1_005_000, "no wait by default");
    mbs.enforce_realtime(true);
    // Until 10 ms after the start of the interval at 1.005 ms, then one
    // reading starts the next interval.
    let first = step(&mut mbs);
    assert_eq!(first, 12_005_000);
    assert_eq!(step(&mut mbs), first + 11_000_000);
    mbs.enforce_realtime(false);
    assert_eq!(step(&mut mbs), first + 11_000_000);

    // The platform clock.
    let mut s = System::new(Vec3::ZERO);
    s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let begin = std::time::Instant::now();
    let mut mbs = Mbs::new(s, 0.02).unwrap();
    mbs.enforce_realtime(true);
    Solver::<ScriptedPartner>::advance(&mut mbs, 0., 0.02).unwrap();
    Solver::<ScriptedPartner>::advance(&mut mbs, 0.02, 0.02).unwrap();
    assert!(begin.elapsed().as_secs_f64() >= 0.04);
}

/// OnWriteOutput writes the coupling bodies in the order they were added
/// (Mbs::output_components), not the other bodies of the system.
#[test]
fn output_holds_the_coupling_bodies() {
    let (_, mut mbs) = load("mbs.xml", &text("yaml-mbs.yaml"), false).unwrap();
    let components = mbs.output_components();
    let names: Vec<&str> = components.bodies.iter().map(|b| b.name.as_str()).collect();
    assert_eq!(names, ["rotor", "ball"]);
    let ball = &components.bodies[1];
    assert!((ball.reference.pos - Vec3::new(0.5, 1., -0.25)).norm() < 1e-15);
    assert!((ball.com.pos - ball.reference.pos).norm() > 0.3);
    use chrono_rs::chrono_io::{output::OutputMode, output_ascii::OutputAscii};
    let mut db = OutputDb::Ascii(Box::new(OutputAscii::new(OutputMode::Frames)));
    Solver::<ScriptedPartner>::on_write_output(&mut mbs, 0, 0.5, &mut db).unwrap();
    let text = String::from_utf8(db.finish().unwrap()).unwrap();
    assert!(text.contains("Time: 0.5\n") && text.matches("Body ").count() == 2);
}

/// The C++ rounds the vertices of an OBJ file to single precision; by
/// default the port keeps the numbers of the file.
#[test]
fn obj_points_are_single_precision_only_when_compiled() {
    for (quirks, x) in [(false, 0.2), (true, f64::from(0.2f32))] {
        let (mut adapter, mut mbs) = load("mbs.xml", &text("yaml-mbs.yaml"), quirks).unwrap();
        let trace: Trace = Rc::new(RefCell::new(Vec::new()));
        let script = Script::reference(0.05, 0.1, 1, false);
        let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
        adapter.initialize(partner, &mut mbs).unwrap();
        let rows = trace.borrow();
        let points = rows.iter().find(|r| r[..2] == [15., 8.]).unwrap();
        // First OBJ vertex (0.2, 0.2, 0) on the rotor, turned 30 degrees about Y.
        let (s, c) = 30f64.to_radians().sin_cos();
        assert!((points[3] - (1.5 + c * x)).abs() < 1e-15, "{}", points[3]);
        assert!((points[5] - (-0.3 - s * x)).abs() < 1e-15, "{}", points[5]);
    }
}

/// By default the output gives the accelerations of the reference frames at
/// the time of the frame, those of a rigid body; the compiled output has
/// them from the accelerations of the previous step.
#[test]
fn the_reference_accelerations_lag_only_when_compiled() {
    for quirks in [false, true] {
        let mut s = System::new(Vec3::new(0., -10., 0.));
        let mut b = Body::new(2., Vec3::ZERO).unwrap();
        b.set_com_to_reference(chrono_rs::math::Frame::new(
            Vec3::X,
            chrono_rs::math::Quat::IDENTITY,
        ))
        .unwrap();
        b.set_reference_to_world(chrono_rs::math::Frame::IDENTITY)
            .unwrap();
        s.add_body(b);
        let mut mbs = Mbs::new(s, 0.1).unwrap();
        mbs.set_compiled_quirks(quirks);
        mbs.add_coupling_body(0, &[]).unwrap();
        let first = |mbs: &Mbs| mbs.output_components().bodies.remove(0);
        Solver::<ScriptedPartner>::advance(&mut mbs, 0., 0.1).unwrap();
        let state = first(&mbs);
        assert!((state.com.lin_acc.y + 10.).abs() < 1e-12);
        let expected = if quirks { 0. } else { -10. };
        assert!((state.reference.lin_acc.y - expected).abs() < 1e-12);
        // A failed step keeps the output state.
        assert!(Solver::<ScriptedPartner>::advance(&mut mbs, 5., 0.1).is_err());
        assert_eq!(first(&mbs), state);
        Solver::<ScriptedPartner>::advance(&mut mbs, 0.1, 0.1).unwrap();
        assert!((first(&mbs).reference.lin_acc.y + 10.).abs() < 1e-12);
    }
}

#[test]
fn implicit_speed_motor_requires_state_outside_the_coupling_checkpoint() {
    assert_speed_motor_requires_checkpoint_state("HHT", "SPARSE_LU");
}

#[test]
fn linearized_euler_minres_speed_motor_requires_checkpoint_state() {
    assert_speed_motor_requires_checkpoint_state("Euler_implicit_linearized", "MINRES");
}

#[test]
fn linearized_euler_gmres_speed_motor_requires_checkpoint_state() {
    assert_speed_motor_requires_checkpoint_state("Euler_implicit_linearized", "GMRES");
}

#[test]
fn linearized_euler_bicgstab_speed_motor_requires_checkpoint_state() {
    assert_speed_motor_requires_checkpoint_state("Euler_implicit_linearized", "BICGSTAB");
}

fn assert_speed_motor_requires_checkpoint_state(integrator: &str, solver_type: &str) {
    // A coupling checkpoint saves the system without the motor's speed integral.
    let solver = text("yaml-solver.yaml")
        .replace("Euler_implicit_linearized", integrator)
        .replace("Barzilai_Borwein", solver_type);
    let input = text("yaml-mbs.yaml");
    let model = text("yaml-model.yaml");
    let points = bytes("yaml-rotor.obj");
    let ball = bytes("yaml-ball.txt");
    let files: YamlFiles = [
        ("yaml-solver.yaml", solver.as_bytes()),
        ("yaml-model.yaml", model.as_bytes()),
        ("yaml-rotor.obj", points.as_slice()),
        ("yaml-ball.txt", ball.as_slice()),
    ]
    .into();
    let parse =
        |f: &YamlFiles| Mbs::from_yaml::<ScriptedPartner>(&text("mbs.xml"), &input, f, false).err();
    assert_eq!(parse(&files), Some(Error::Model));
    // The same method and coupled bodies with a torque drive need no such state.
    let torque = model.replace("actuation_type: SPEED", "actuation_type: FORCE");
    let mut control = files;
    control.insert("yaml-model.yaml", torque.as_bytes());
    assert_eq!(parse(&control), None);
}
