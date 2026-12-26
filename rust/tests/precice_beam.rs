//! The meshes of the system of ChPreciceAdapterMbs against the compiled adapter (src/tests/rust/precice-beam.sh, which
//! lists the cases and the rows): an Euler beam on ChNodeFEAxyzrot nodes that carries a body and a chain of bars on
//! ChNodeFEAxyz nodes, with the registered edges, the nodal forces, the node states and the checkpoint.
use chrono_rs::{
    beam::{
        euler::{EulerBeam, MemberSection, Section, Shape},
        Section as Placement,
    },
    fea::step::{AxialBar, Element, Mesh},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    precice::{Adapter, Error, Mbs, Script, ScriptedPartner, Trace},
};
use std::{cell::RefCell, rc::Rc};

#[path = "common/csv.rs"]
mod csv;

/// |a - b| <= tolerance (1 + |b|). Measured: 1.1e-16 for the positions and the quaternions, 1.0e-13 for the velocities
/// and 4.9e-11 for the accelerations, which divide the velocities by the step of 0.001 s.
const POSITION: f64 = 1e-15;
const VELOCITY: f64 = 1e-12;
const ACCELERATION: f64 = 4e-10;

fn text(name: &str) -> String {
    let root = env!("CARGO_MANIFEST_DIR");
    std::fs::read_to_string(format!("{root}/tests/precice/{name}")).unwrap()
}

fn beam() -> Mesh {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    mesh.set_compiled_quirks(true);
    let at = |i: usize| Vec3::new(0.9 * (i as f64 / 3.), 0., 1.);
    for i in 0..4 {
        let p = at(i);
        mesh.add_rotation_node([p.x, p.y, p.z], [1., 0., 0., 0.], [0.; 3], [0.; 3], i == 0)
            .unwrap();
    }
    let section = Section {
        shape: Shape::Rectangular {
            width_y: 0.02,
            width_z: 0.03,
        },
        density: 1000.,
        young: 1e8,
        shear: 4e7,
        alpha: 0.05,
        beta: 0.002,
    };
    for i in 0..3 {
        let ends = [i, i + 1].map(|k| Frame::new(at(k), Quat::IDENTITY));
        let section = MemberSection::Homogeneous(section, Placement::default());
        let element = EulerBeam::new(ends, Vec3::Y, section).unwrap();
        mesh.add_element(&[i, i + 1], Element::Euler(Box::new(element)))
            .unwrap();
    }
    mesh
}

fn chain() -> Mesh {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    mesh.set_compiled_quirks(true);
    let at = |i: usize| Vec3::new(0.2 * i as f64, 0.5, 1.);
    for i in 0..3 {
        let p = at(i);
        mesh.add_node(&[p.x, p.y, p.z], &[0.; 3], i == 0).unwrap();
    }
    for i in 0..2 {
        let bar = AxialBar::new([at(i), at(i + 1)], 1e-4, 1000., 1e7, 0.001).unwrap();
        mesh.add_element(&[i, i + 1], Element::Bar(Box::new(bar)))
            .unwrap();
    }
    mesh
}

/// The participant with the beam (mesh 0), the chain (mesh 1) and with `body` a body at the end of the beam.
fn participant(step: f64, body: bool) -> Mbs {
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    assert_eq!(system.add_mesh(beam()), Some(0));
    assert_eq!(system.add_mesh(chain()), Some(1));
    if body {
        let mut b = Body::new(0.5, Vec3::new(0.9, 0., 1.)).unwrap();
        b.inertia = Vec3::new(0.002, 0.003, 0.004);
        b.velocity = Vec3::new(0., 0.2, 0.1);
        let id = system.add_body(b);
        let link = system.mate_fix_link(0, 3, id).unwrap();
        system.add_mesh_link(0, link).unwrap();
    }
    Mbs::new(system, step).unwrap()
}

fn adapter() -> Adapter<ScriptedPartner> {
    let mut adapter = Adapter::new(&text("cable.xml"), "model_MBS").unwrap();
    adapter
        .read_configuration_yaml(&text("yaml-cable.yaml"))
        .unwrap();
    adapter
}

fn run(id: usize, quirks: bool) -> (Vec<Vec<f64>>, Option<Error>) {
    let (step, passes) = if id == 1 { (0.002, 2) } else { (0.001, 1) };
    let script = Script {
        connectivity: id < 2,
        scale: 1e-3,
        ..Script::reference(0.002, 0.01, passes, id < 2)
    };
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let partner = ScriptedPartner::new(script, trace.clone()).unwrap();
    let (mut mbs, mut adapter) = (participant(step, id != 2), adapter());
    mbs.set_compiled_quirks(quirks);
    let order: &[usize] = [&[0, 1][..], &[1, 0], &[0, 1], &[], &[0, 1]][id];
    for &mesh in order {
        mbs.add_coupling_system_mesh(mesh).unwrap();
    }
    assert_eq!(mbs.num_points(), if id == 3 { 0 } else { 7 });
    if id == 2 || id == 4 {
        let ramp = Box::new(|t: f64| 0.5 + 40. * t);
        adapter
            .set_frame_acceleration(Vec3::new(1., 0., 1.), ramp)
            .unwrap();
    }
    let rows = trace.clone();
    mbs.set_after_step(Some(Box::new(move |s: &mut System, time, _| {
        let mesh = s.mesh(0).unwrap();
        let mut row = vec![18., time];
        for i in 0..4 {
            let (x, v) = mesh.node(i).unwrap();
            row.extend(&x[3..]);
            row.extend(&v[3..]);
        }
        rows.borrow_mut().push(row);
    })));
    let result = (|| {
        adapter.initialize(partner, &mut mbs)?;
        adapter.run(&mut mbs, 100)?;
        adapter.finalize(&mut mbs)
    })();
    let rows = trace.borrow().clone();
    (rows, result.err())
}

#[test]
fn replay_matches_the_compiled_meshes() {
    let all = csv::rows(include_str!("precice-beam.csv"));
    assert_eq!(all.len(), 303);
    let mut worst = [0f64; 3];
    // The frame acceleration acts one step late on a body, as compiled, but not on the meshes.
    for (id, quirks) in [(0, false), (1, false), (2, false), (2, true), (4, true)] {
        let expected: Vec<&[f64]> = all
            .iter()
            .filter(|r| r[0] == id as f64)
            .map(|r| &r[1..])
            .collect();
        let (rows, error) = run(id, quirks);
        assert_eq!(error, None);
        assert_eq!(rows.len(), expected.len(), "case {id}");
        for (k, (a, b)) in rows.iter().zip(&expected).enumerate() {
            assert_eq!(a.len(), b.len(), "case {id} row {k}");
            assert_eq!(a[0], b[0], "case {id} row {k}");
            for (j, (x, y)) in a.iter().zip(*b).enumerate() {
                // Velocity and Acceleration of precice-mock.hpp, and the angular velocities.
                let level = match (a[0] as i64, a.get(2).map_or(0, |c| *c as i64)) {
                    (14, 10) => 1,
                    (14, 12) => 2,
                    (18, _) if j >= 2 && (j - 2) % 7 >= 4 => 1,
                    _ => 0,
                };
                worst[level] = worst[level].max((x - y).abs() / (1. + y.abs()));
            }
        }
    }
    println!(
        "position {:.1e}, velocity {:.1e}, acceleration {:.1e}",
        worst[0], worst[1], worst[2]
    );
    assert!(
        worst[0] <= POSITION && worst[1] <= VELOCITY && worst[2] <= ACCELERATION,
        "{worst:?}"
    );
    // No coupling mesh: the C++ throws.
    let refused: Vec<_> = all.iter().filter(|r| r[0] == 3.).collect();
    assert_eq!(refused, [&vec![3., 99.]]);
    // By default the body has the gravity of its step.
    assert_ne!(run(4, false).0, run(4, true).0);
    assert_eq!(run(3, false), (vec![], Some(Error::Interface)));
}

#[test]
fn refused_meshes_change_nothing() {
    let mut mbs = participant(0.001, true);
    // The index that a further accumulator of the nodes would get.
    let count = |mbs: &Mbs| {
        mbs.system()
            .mesh(0)
            .unwrap()
            .clone()
            .add_accumulators()
            .unwrap()[3]
    };
    assert_eq!(mbs.add_coupling_system_mesh(2), Err(Error::InvalidInput));
    let empty = mbs.system_mut().add_mesh(Mesh::new_mixed([0.; 3]).unwrap());
    assert_eq!(
        mbs.add_coupling_system_mesh(empty.unwrap()),
        Err(Error::InvalidInput)
    );
    assert_eq!((mbs.num_points(), count(&mbs)), (0, Some(0)));
    mbs.add_coupling_system_mesh(0).unwrap();
    assert_eq!((mbs.num_points(), count(&mbs)), (4, Some(1)));
    let trace: Trace = Rc::new(RefCell::new(Vec::new()));
    let script = Script::reference(0.002, 0.01, 1, false);
    let mut adapter = adapter();
    let partner = ScriptedPartner::new(script, trace).unwrap();
    adapter.initialize(partner, &mut mbs).unwrap();
    assert_eq!(mbs.add_coupling_system_mesh(1), Err(Error::InvalidInput));
    // A mesh that is gone fails the step.
    assert_eq!(mbs.system_mut().remove_all_meshes(), 3);
    assert_eq!(adapter.run(&mut mbs, 100), Err(Error::Solver));
}
