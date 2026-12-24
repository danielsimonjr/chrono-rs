//! Replay ChLoadContactSurfaceMesh against src/tests/rust/fea-contact-mesh-load.sh: OutputSimpleMesh,
//! InputSimpleForces with unknown and repeated vertices, GetForces, the residual of the node forces and
//! SetContactMesh.
use chrono_rs::fea::contact::{
    load::ContactMeshLoad,
    surface::{ContactSurface, SurfaceError, SurfaceKind},
    ContactNode, NodeKind,
};
use chrono_rs::math::Vec3;

// Copies and one product by c: the values agree exactly.
const TOL: f64 = 0.;

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-contact-mesh-load.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn surface(rows: &[Vec<f64>]) -> ContactSurface {
    let mut s = ContactSurface::new(SurfaceKind::Mesh, None, Some(0));
    for r in rows.iter().filter(|r| r[0] == 0.) {
        let kind = if r[2] == 0. {
            NodeKind::Xyz
        } else {
            NodeKind::XyzRot
        };
        let mut n = ContactNode::new(kind, Vec3::new(r[3], r[4], r[5]));
        n.pos_dt = Vec3::new(r[6], r[7], r[8]);
        n.offset_w = r[9] as usize;
        n.fixed = r[10] == 1.;
        s.add_node(n).unwrap();
    }
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let nodes = [r[3] as usize, r[4] as usize, r[5] as usize];
        s.add_face(nodes, [None; 3], [true; 3], [true; 3], 0.)
            .unwrap();
    }
    s
}

fn near(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}: length");
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert!((a - e).abs() <= TOL, "{what}[{i}]: {a} vs {e}");
    }
}

fn forces_row(load: &ContactMeshLoad) -> Vec<f64> {
    let mut out = vec![load.forces().len() as f64];
    for &(n, f) in load.forces() {
        out.extend([n as f64, f.x, f.y, f.z]);
    }
    let mut r = vec![0.; 36];
    load.load_residual_f(&mut r, 1.5).unwrap();
    out.extend(r);
    out
}

#[test]
fn load_matches_the_compiled_class() {
    let rows = rows();
    let row = |tag: f64| rows.iter().find(|r| r[0] == tag).unwrap()[1..].to_vec();
    let mut load = ContactMeshLoad::new(surface(&rows)).unwrap();
    assert!(load.supports_checkpoint());
    let m = load.output_simple_mesh();
    let mut out = vec![m.vert_pos.len() as f64, m.triangles.len() as f64];
    out.extend(
        m.vert_pos
            .iter()
            .chain(&m.vert_vel)
            .flat_map(|p| [p.x, p.y, p.z]),
    );
    out.extend(m.triangles.iter().flat_map(|t| t.map(|k| k as f64)));
    near(&out, &row(2.), "OutputSimpleMesh");

    let nv = m.vert_pos.len() as i64;
    let mut forces = Vec::new();
    let mut indices = Vec::new();
    for i in 0..nv + 2 {
        let x = i as f64;
        forces.push(Vec3::new(1. + x, -0.5 * x, 0.25 * x * x));
        indices.push(if i < nv {
            nv - 1 - i
        } else if i == nv {
            -1
        } else {
            nv + 3
        });
    }
    forces.push(Vec3::new(7., 8., 9.));
    indices.push(0);
    load.input_simple_forces(&forces, &indices).unwrap();
    near(&forces_row(&load), &row(3.), "InputSimpleForces");
    // The xyzrot vertices carry ChLoadNodeXYZRotForceAbs forces.
    assert_eq!(load.forces_rot().len(), 4);
    assert!(load
        .forces_rot()
        .iter()
        .all(|&(n, _)| load.contact_mesh().nodes()[n].kind == NodeKind::XyzRot));

    let mesh = load.contact_mesh().clone();
    load.set_contact_mesh(mesh).unwrap();
    near(&forces_row(&load), &row(4.), "SetContactMesh");
    assert!(load.forces_rot().is_empty());
}

#[test]
fn rejected_calls_keep_the_forces() {
    let rows = rows();
    let mut load = ContactMeshLoad::new(surface(&rows)).unwrap();
    load.input_simple_forces(&[Vec3::X], &[0]).unwrap();
    let before = load.forces().to_vec();
    assert_eq!(
        load.input_simple_forces(&[Vec3::X, Vec3::Y], &[0]),
        Err(SurfaceError::Value)
    );
    assert_eq!(
        load.input_simple_forces(&[Vec3::new(f64::NAN, 0., 0.)], &[1]),
        Err(SurfaceError::Value)
    );
    assert_eq!(load.forces(), &before[..]);
    let mut short = vec![0.; 2];
    assert_eq!(
        load.load_residual_f(&mut short, 1.),
        Err(SurfaceError::Value)
    );
    assert_eq!(short, vec![0.; 2]);
    let mut r = vec![0.; 36];
    assert_eq!(
        load.load_residual_f(&mut r, f64::NAN),
        Err(SurfaceError::Value)
    );
    let cloud = ContactSurface::new(SurfaceKind::NodeCloud, None, None);
    assert_eq!(
        ContactMeshLoad::new(cloud.clone()).err(),
        Some(SurfaceError::Kind)
    );
    assert_eq!(load.set_contact_mesh(cloud), Err(SurfaceError::Kind));
    assert_eq!(load.forces(), &before[..]);
}
