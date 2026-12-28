//! `ChParserMbsYAML` and `ChLinkNodeNode` with two cable meshes per instance.
//! The C++ generator pins the scene, solver, units and tolerances.
use chrono_rs::{
    fea::step::Mesh,
    math::{Frame, Quat, Vec3},
    mbs_yaml::{cable::Motion, description::MbsDescription, Model},
    physics::{Item, System},
};
use std::collections::BTreeMap;

const CABLES: &str = include_str!("mbs-yaml-node-pair.yaml");
const SETTINGS: &str = "simulation:\n  end_time: 1\n  gravity: [0, 0, -9.81]\n";
const SOLVER: &str =
    "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  \
    time_step: 1e-3\nsolver:\n  type: SPARSE_LU\n";

fn model(text: &str, quirks: bool) -> Model {
    let mut d = MbsDescription::default();
    d.read_settings("scene", SETTINGS).unwrap();
    d.read_solver("solver", SOLVER).unwrap();
    d.read_model("model", text, "", &|_| true).unwrap();
    Model::new(d, quirks).unwrap()
}
fn samples() -> Vec<[f64; 23]> {
    let rows: Vec<_> = include_str!("mbs-yaml-node-pair.csv")
        .lines()
        .map(|s| {
            let row: [f64; 23] = s
                .split(',')
                .map(|n| n.parse().unwrap())
                .collect::<Vec<_>>()
                .try_into()
                .unwrap();
            row
        })
        .collect();
    assert_eq!(rows.len(), 34);
    rows
}

fn compare(row: &[f64; 23], values: [Vec3; 7], peak: &mut [f64; 3]) {
    for (i, v) in values.into_iter().enumerate() {
        let group = match i {
            0 | 1 | 4 => 0,
            2 | 3 => 1,
            _ => 2,
        };
        for j in 0..3 {
            let expected = row[2 + 3 * i + j];
            let error = (v[j] - expected).abs();
            assert!(
                error <= [1e-10, 1e-8, 1e-6][group],
                "step {} instance {} vector {i}[{j}] got {} expected {expected}",
                row[0],
                row[1],
                v[j]
            );
            peak[group] = peak[group].max(error);
        }
    }
}

#[test]
fn two_independent_mesh_pairs_follow_cpp() {
    let mut m = model(CABLES, false);
    let tilted = Frame::new(Vec3::new(2., 3., 4.), Quat::new(0.8, 0., 0.36, 0.48));
    assert_eq!(m.populate(Frame::IDENTITY, "a_").unwrap(), 0);
    assert_eq!(m.populate(tilted, "b_").unwrap(), 1);
    assert!(m.node_pair("anchor", None).is_err());
    assert!(m.node_pair("join", Some(2)).is_err());
    let mut peak = [0.; 3];
    for (step, rows) in samples().chunks(2).enumerate() {
        if step > 0 {
            m.step().unwrap();
        }
        for (i, row) in rows.iter().enumerate() {
            assert_eq!(&row[..2], &[step as f64, i as f64]);
            let link = m.node_pair("join", Some(i)).unwrap();
            assert_eq!(
                link.nodes,
                [
                    m.find_node_xyz("cable", 4, Some(i)).unwrap(),
                    m.find_node_xyz("tail", 0, Some(i)).unwrap()
                ]
            );
            let [[a, va], [b, vb]] = link.nodes.map(|(mesh, node)| {
                let (x, v) = m.system().mesh(mesh).unwrap().node(node).unwrap();
                [x, v].map(|p| Vec3::new(p[0], p[1], p[2]))
            });
            assert_eq!(link.forces[0], -link.forces[1]);
            compare(
                row,
                [a, b, va, vb, link.violation, link.forces[0], link.forces[1]],
                &mut peak,
            );
        }
    }
    println!("two instances: peak errors (m, m/s, N) {peak:?}");
    // Perturb one endpoint in a clone. Only this instance should respond.
    let keep = m.node_pair("join", None).unwrap();
    let gone = m.node_pair("join", Some(0)).unwrap();
    let mut world = m.system().clone();
    let (a, n) = gone.nodes[1];
    let mesh = world.mesh_mut(a).unwrap();
    let (x, v) = mesh.node(n).unwrap();
    let (x, mut v) = (x.to_vec(), v.to_vec());
    v[2] += 0.25;
    mesh.set_node_state(n, &x, &v, &[0.; 6]).unwrap();
    let mut control = m.system().clone();
    world.step(0.001).unwrap();
    control.step(0.001).unwrap();
    for (mesh, node) in keep.nodes {
        assert_eq!(
            world.mesh(mesh).unwrap().node(node),
            control.mesh(mesh).unwrap().node(node)
        );
    }
    let (mesh, node) = gone.nodes[0];
    assert_ne!(
        world.mesh(mesh).unwrap().node(node),
        control.mesh(mesh).unwrap().node(node)
    );
    m.depopulate(0).unwrap();
    assert_eq!(m.system().mesh_count(), 2);
    assert_eq!(m.system().mesh_link_count(), 4);
    assert_eq!(m.node_pair("join", Some(0)).unwrap(), keep);
    for (id, _) in gone.nodes {
        assert!(m.system().mesh(id).is_none());
    }
    assert_eq!(m.populate(Frame::IDENTITY, "c_").unwrap(), 1);
    let rebuilt = m.node_pair("join", None).unwrap();
    for id in rebuilt.nodes {
        assert!(!keep.nodes.contains(&id) && !gone.nodes.contains(&id));
    }
    assert_eq!(rebuilt.forces, [Vec3::ZERO; 2]);
    m.step().unwrap();
    m.depopulate(1).unwrap();
    m.depopulate(0).unwrap();
    assert_eq!(m.system().mesh_count(), 0);
    assert_eq!(m.system().mesh_link_count(), 0);
    assert!(m.node_pair("join", None).is_err());
}

#[test]
fn invalid_references_are_atomic() {
    for bad in [
        CABLES.replacen("mesh: cable", "mesh: missing", 1),
        CABLES.replacen("mesh: tail", "mesh: missing", 1),
        CABLES.replacen("index: 5", "index: -2147483648", 1),
        CABLES.replacen("index: 1", "index: 0", 1),
        CABLES.replacen("index: 1", "index: 6", 1),
        CABLES.replacen(
            "mesh: tail\n        index: 1",
            "mesh: cable\n        index: 5",
            1,
        ),
    ] {
        let mut m = model(&bad, false);
        let before = format!("{m:?}");
        assert!(m.populate(Frame::IDENTITY, "").is_err());
        assert_eq!(format!("{m:?}"), before);
    }
    assert!(model(CABLES, true).populate(Frame::IDENTITY, "").is_err());
}

#[test]
fn both_link_ends_protect_the_mesh() {
    let mut world = System::new(Vec3::ZERO);
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    mesh.add_node(&[0.; 3], &[0.; 3], false).unwrap();
    mesh.add_rotation_node([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 3], false)
        .unwrap();
    let a = world.add_mesh(mesh.clone()).unwrap();
    let b = world.add_mesh(mesh).unwrap();
    for end in [(a, 0), (a, 1), (b, 1), (b, 2), (99, 0)] {
        assert_eq!(world.add_mesh_node_link((a, 0), end), None);
        assert_eq!(world.add_mesh_node_link(end, (a, 0)), None);
    }
    assert!(world.links().is_empty());
    let id = world.add_mesh_node_link((a, 0), (b, 0)).unwrap();
    assert_eq!(world.add_mesh_node_link((b, 0), (a, 0)), None);
    assert_eq!(world.links(), vec![Item::MeshLink(id)]);
    assert!(!world.remove_mesh(a));
    assert!(!world.remove_mesh(b));
    assert!(world.remove_mesh_link(id));
    assert!(world.links().is_empty());
    assert!(world.remove_mesh(a));
    assert!(world.remove_mesh(b));
}

#[test]
fn constrained_cable_profiles_match_the_first_assembly() {
    // The cable profile defaults to -9.8 m/s². Use the oracle's explicit -9.81.
    let scene = format!("chrono-version: 11.0\ntype: MBS\nmodel: model_cables.yaml\nsolver: solver.yaml\n{SETTINGS}");
    let solver = include_str!("../../data/yaml/fea/solver.yaml");
    let catalog = BTreeMap::from([("model_cables.yaml", CABLES), ("solver.yaml", solver)]);
    let planar = Motion::parse(&scene, &catalog).unwrap();
    let spatial = Motion::parse_spatial(&scene, &catalog).unwrap();
    let rows = samples();
    for (kind, mut sim) in [planar, spatial].into_iter().enumerate() {
        let mut peak = [0.; 3];
        for row in rows.iter().step_by(2).skip(1) {
            sim.step(&[]).unwrap();
            let (a, b) = (&sim.nodes()[4], &sim.nodes()[5]);
            compare(
                row,
                [
                    a.position,
                    b.position,
                    a.velocity,
                    b.velocity,
                    a.position - b.position,
                    a.reaction,
                    b.reaction,
                ],
                &mut peak,
            );
            if row[0] == 1. && kind == 0 {
                for i in [4, 5] {
                    assert!((sim.model().nodes[i].velocity_z - a.velocity.z).abs() < 1e-8);
                }
            }
        }
        assert_ne!(sim.nodes()[4].slope, sim.nodes()[5].slope);
        println!("profile {kind}: peak errors (m, m/s, N) {peak:?}");
    }
}

#[test]
fn a_separated_join_reports_the_signed_xyz_error_before_projection() {
    // The reference trajectory starts coincident. Offset node 2 by less than
    // the recovery limit (0.6 m/s over 1 ms) to exercise all three row signs.
    let offset = CABLES.replace(
        "start_point: [0.5, 0, 0]",
        "start_point: [0.500125, -0.00025, 0.000375]",
    );
    let mut m = model(&offset, false);
    m.populate(Frame::IDENTITY, "").unwrap();
    let expected = Vec3::new(-0.000125, 0.00025, -0.000375);
    assert!((m.node_pair("join", None).unwrap().violation - expected).norm_inf() < 1e-15);
    m.step().unwrap();
    assert!(m.node_pair("join", None).unwrap().violation.norm_inf() < 1e-12);
}
