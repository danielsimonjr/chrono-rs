//! The FEA meshes of ChPreciceAdapterMbs against the compiled adapter with
//! ChMesh cables (src/tests/rust/precice-cable.sh, which lists the cases):
//! LoadMeshesYAML, AddCouplingFEAMesh, the registered edges, the nodal forces
//! read and the node states written.
use chrono_rs::math::Vec3;
use chrono_rs::mbs_yaml::cable::Motion;
use chrono_rs::physics::{Body, System};
use chrono_rs::precice::{
    reset_compiled_frame_counters, Adapter, Error, Mbs, Script, ScriptedPartner, Solver, Trace,
    YamlFiles,
};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

/// |a - b| <= tolerance (1 + |b|). Rounding of 1e-12 m/s in the first step
/// grows by about half per step in the stiff cables.
const TOL: f64 = 1e-11;
const VELOCITY_TOL: f64 = 1e-9;
/// A velocity change over a step of 0.001 s.
const ACCELERATION_TOL: f64 = 2. * VELOCITY_TOL / 0.001;

fn text(name: &str) -> String {
    let root = env!("CARGO_MANIFEST_DIR");
    std::fs::read_to_string(format!("{root}/tests/precice/{name}")).unwrap()
}

fn script(end: f64, connectivity: bool) -> Script {
    Script {
        connectivity,
        scale: 1e-5,
        ..Script::reference(0.002, end, 1, true)
    }
}

fn load(yaml: &str) -> Result<(Adapter<ScriptedPartner>, Mbs), Error> {
    let (model, solver) = (
        text("yaml-cable-model.yaml"),
        text("yaml-cable-solver.yaml"),
    );
    let files: YamlFiles = [
        ("yaml-cable-model.yaml", model.as_bytes()),
        ("yaml-cable-solver.yaml", solver.as_bytes()),
    ]
    .into();
    Mbs::from_yaml(&text("cable.xml"), yaml, &files, true)
}

fn run(yaml: &str, script: Script) -> (Vec<Vec<f64>>, Option<String>, Option<Error>) {
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    let mut file = None;
    let result = load(yaml).and_then(|(mut adapter, mut mbs)| {
        adapter.enable_output(true);
        adapter.initialize(partner, &mut mbs)?;
        adapter.run(&mut mbs, 100)?;
        adapter.finalize(&mut mbs)?;
        // None when no frame was due.
        if let Some(output) = adapter.output_file() {
            file = Some(String::from_utf8(output?.1).unwrap());
        }
        Ok(())
    });
    let rows = trace.borrow().clone();
    (rows, file, result.err())
}

#[test]
fn replay_matches_the_compiled_cables() {
    let csv = include_str!("precice-cable.csv");
    let rows_of = |id: &str| -> Vec<Vec<f64>> {
        csv.lines()
            .map(|l| l.split(',').collect::<Vec<_>>())
            .filter(|f| f[0] == id && f[1] != "51")
            .map(|f| f[1..].iter().map(|x| x.parse().unwrap()).collect())
            .collect()
    };
    let yaml = text("yaml-cable.yaml");
    reset_compiled_frame_counters();
    // Largest error per written data block: position, displacement,
    // velocity, acceleration.
    let mut worst = BTreeMap::<i64, f64>::new();
    let mut output = None;
    for (id, s) in [("0", script(0.01, true)), ("1", script(0.004, false))] {
        let (rows, file, error) = run(&yaml, s);
        assert_eq!(error, None);
        if id == "0" {
            output = file;
        }
        let expected = rows_of(id);
        assert_eq!(rows.len(), expected.len(), "case {id}");
        for (a, b) in rows.iter().zip(&expected) {
            assert_eq!(a.len(), b.len(), "case {id}: {a:?} vs {b:?}");
            let key = if a[0] == 14. { a[2] as i64 } else { 0 };
            for (x, y) in a.iter().zip(b) {
                let e = (x - y).abs() / (1. + y.abs());
                let w = worst.entry(key).or_default();
                *w = w.max(e);
            }
        }
    }
    eprintln!("largest relative errors by data code {worst:?}");
    for (code, e) in &worst {
        // Velocity and Acceleration of precice-mock.hpp.
        let bound = match code {
            10 => VELOCITY_TOL,
            12 => ACCELERATION_TOL,
            _ => TOL,
        };
        assert!(*e <= bound, "{worst:?}");
    }

    // The output nodes: the compiled parser holds the beams in a hash map, so
    // the order of the two meshes in a frame is compared per mesh.
    let blocks = |t: &str| -> Vec<Vec<String>> {
        let mut out: Vec<Vec<String>> = Vec::new();
        for line in t.lines() {
            if line.starts_with("====") || line.starts_with("FEA node") {
                out.push(Vec::new());
            }
            out.last_mut().unwrap().push(line.to_owned());
        }
        // Frame by frame, sorted within a frame.
        let mut frames: Vec<Vec<Vec<String>>> = Vec::new();
        for b in out {
            if b[0].starts_with("====") {
                frames.push(Vec::new());
            }
            frames.last_mut().unwrap().push(b);
        }
        for f in &mut frames {
            f.sort_by(|a, b| a[0].cmp(&b[0]));
        }
        frames.concat()
    };
    let compiled: String = csv
        .lines()
        .filter_map(|l| l.strip_prefix("0,51,"))
        .map(|h| {
            let bytes = (0..h.len()).step_by(2);
            let bytes = bytes.map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap());
            String::from_utf8(bytes.collect()).unwrap() + "\n"
        })
        .collect();
    let (a, b) = (blocks(&output.unwrap()), blocks(&compiled));
    assert_eq!(a.len(), b.len());
    assert!(a.len() > 20);
    for (a, b) in a.iter().flatten().zip(b.iter().flatten()) {
        let numbers = |l: &str| -> (Vec<f64>, Vec<String>) {
            let (n, w): (Vec<_>, Vec<_>) = l.split(' ').partition(|w| w.parse::<f64>().is_ok());
            let n = n.iter().map(|w| w.parse().unwrap()).collect();
            (n, w.into_iter().map(str::to_owned).collect())
        };
        let (a, b) = (numbers(a), numbers(b));
        assert_eq!(a.1, b.1);
        assert_eq!(a.0.len(), b.0.len());
        for (x, y) in a.0.iter().zip(&b.0) {
            assert!(
                (x - y).abs() <= 1e-5 * y.abs() + VELOCITY_TOL,
                "{a:?} vs {b:?}"
            );
        }
    }

    // A mesh that the model lacks, and no coupled mesh.
    let list = "    - name: beam2\n    - name: beam1\n";
    assert_eq!(rows_of("2"), [[99.]]);
    assert_eq!(rows_of("3"), [[99.]]);
    let unknown = run(
        &yaml.replacen(list, "    - name: beam3\n", 1),
        script(0.004, false),
    );
    assert_eq!((unknown.0.len(), unknown.2), (0, Some(Error::Model)));
    let none = yaml.replacen(&format!("  meshes:\n{list}"), "", 1);
    let none = run(&none, script(0.004, false));
    assert_eq!((none.0.len(), none.2), (0, Some(Error::Interface)));
}

#[test]
fn cables_are_refused_where_they_cannot_run() {
    let yaml = text("yaml-cable.yaml");
    // An implicit window: the cables have no checkpoint.
    let implicit = Script {
        scale: 1e-5,
        ..Script::reference(0.002, 0.004, 2, false)
    };
    let (rows, _, error) = run(&yaml, implicit);
    assert_eq!(error, Some(Error::Solver));
    assert!(rows.iter().all(|r| r[0] != 12.), "no step is taken");
    // Windows that are no multiple of the step of the cables; the rigid
    // system stays with them.
    let (mut adapter, mut mbs) = load(&yaml).unwrap();
    let odd = Script::reference(0.0015, 0.003, 1, false);
    let partner = ScriptedPartner::new(odd, Rc::new(RefCell::new(vec![]))).unwrap();
    adapter.initialize(partner, &mut mbs).unwrap();
    assert_eq!(adapter.step(&mut mbs), Ok(true));
    let before = mbs.cables().unwrap().nodes()[9].position;
    assert_eq!(adapter.step(&mut mbs), Err(Error::Solver));
    assert_eq!(mbs.cables().unwrap().nodes()[9].position, before);
    assert_eq!(mbs.system().time(), 0.001);
    assert_eq!(mbs.cables().unwrap().time(), 0.001);
    // Bodies of the cable model and a frame acceleration.
    let bodies = yaml.replacen("  meshes:", "  bodies:\n    - name: mid_body\n  meshes:", 1);
    assert_eq!(load(&bodies).err(), Some(Error::Model));
    let (mut adapter, mut mbs) = load(&yaml).unwrap();
    adapter
        .set_frame_acceleration(Vec3::X, Box::new(|_: f64| 1.))
        .unwrap();
    let partner = ScriptedPartner::new(script(0.004, false), Rc::new(RefCell::new(vec![])));
    assert_eq!(
        adapter.initialize(partner.unwrap(), &mut mbs),
        Err(Error::Gravity)
    );
}

/// The cable model of the files alone.
fn cables() -> Motion {
    let (scene, model, solver) = (
        text("yaml-cable.yaml"),
        text("yaml-cable-model.yaml"),
        text("yaml-cable-solver.yaml"),
    );
    let catalog = BTreeMap::from([
        ("yaml-cable-model.yaml", model.as_str()),
        ("yaml-cable-solver.yaml", solver.as_str()),
    ]);
    Motion::parse_spatial(&scene, &catalog).unwrap()
}

/// Cables beside a rigid system built by hand: the step sizes must agree and
/// the names exist; the free body of the rigid system falls as alone.
#[test]
fn cables_run_beside_a_rigid_system() {
    let motion = cables;
    let system = || {
        let mut s = System::new(Vec3::new(0., 0., -10.));
        s.add_body(Body::new(1., Vec3::ZERO).unwrap());
        s
    };
    let mut mbs = Mbs::new(system(), 0.002).unwrap();
    assert_eq!(mbs.set_cables(motion()), Err(Error::InvalidInput));
    assert_eq!(mbs.add_coupling_mesh("beam1"), Err(Error::InvalidInput));
    let mut mbs = Mbs::new(system(), 0.001).unwrap();
    mbs.set_cables(motion()).unwrap();
    assert_eq!(mbs.set_cables(motion()), Err(Error::InvalidInput));
    assert_eq!(mbs.add_coupling_mesh("beam3"), Err(Error::InvalidInput));
    mbs.add_coupling_mesh("beam1").unwrap();
    Solver::<ScriptedPartner>::advance(&mut mbs, 0., 0.001).unwrap();
    assert!((mbs.system().bodies()[0].velocity.z + 0.01).abs() < 1e-15);
    let mut alone = motion();
    alone.step(&[]).unwrap();
    let (a, b) = (mbs.cables().unwrap().nodes(), alone.nodes());
    assert!(a.iter().zip(b).all(|(a, b)| a.position == b.position));
}

/// The solver calls against the cable model alone: on_read_data puts the
/// forces of the coupled nodes, mesh after mesh, on the cables and drops
/// those of the read before; on_write_data gives the displacements from the
/// initial positions and the accelerations as velocity changes per step.
#[test]
fn nodal_forces_and_states_follow_the_cable_model() {
    type P = ScriptedPartner;
    let (mut adapter, mut mbs) = load(&text("yaml-cable.yaml")).unwrap();
    let partner = P::new(script(0.004, false), Rc::new(RefCell::new(vec![]))).unwrap();
    adapter.initialize(partner, &mut mbs).unwrap();
    let mut motion = cables();
    let start: Vec<Vec3> = mbs
        .cables()
        .unwrap()
        .nodes()
        .iter()
        .map(|n| n.position)
        .collect();
    // beam2 (nodes 6 to 9) is coupled before beam1 (nodes 0 to 5).
    let order: Vec<usize> = (6..10).chain(0..6).collect();
    let mut forces = vec![Vec3::ZERO; 10];
    for pass in 0..2 {
        let block: Vec<f64> = (0..30).map(|k| 1e-3 * f64::from(k * (pass + 1))).collect();
        for (k, &node) in order.iter().enumerate() {
            forces[node] = Vec3::new(block[3 * k], block[3 * k + 1], block[3 * k + 2]);
        }
        adapter
            .set_data_block("SolidMesh", "Force", &block)
            .unwrap();
        // A repeated read replaces the forces.
        Solver::<P>::on_read_data(&mut mbs, &adapter);
        Solver::<P>::on_read_data(&mut mbs, &adapter);
    }
    let time = mbs.system().time();
    Solver::<P>::advance(&mut mbs, time, 0.001).unwrap();
    motion.step(&forces).unwrap();
    Solver::<P>::on_write_data(&mut mbs, &mut adapter).unwrap();
    let displacements = adapter.data_block("SolidMesh", "Displacement").unwrap();
    let accelerations = adapter.data_block("SolidMesh", "Acceleration").unwrap();
    for (k, &node) in order.iter().enumerate() {
        let n = &motion.nodes()[node];
        assert_eq!(mbs.cables().unwrap().nodes()[node].position, n.position);
        let (d, a) = (n.position - start[node], n.velocity / 0.001);
        assert_eq!(displacements[3 * k..3 * k + 3], [d.x, d.y, d.z]);
        assert_eq!(accelerations[3 * k..3 * k + 3], [a.x, a.y, a.z]);
    }
    assert!(accelerations[2].abs() > 1.);
}
