//! ChLinkNodeFace with an offset point and two moving corners on a tetrahedral face.
use chrono_rs::{fea::Mesh, math::Vec3, truss::FaceLink};

#[test]
fn implicit_offset_face_motion_and_point_impulses_match_chrono() {
    const DT: f64 = 1. / 128.;
    const OFFSET: f64 = 0.125;
    let mut mesh = Mesh::new(Vec3::ZERO);
    mesh.set_corotated(true);
    for (id, p) in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
        .into_iter()
        .enumerate()
    {
        mesh.add_node(p, matches!(id, 0 | 2)).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 16., 400., 0.25).unwrap();
    let node = mesh
        .add_node_with_mass(Vec3::new(0.25, -OFFSET, 0.5), false, 2.)
        .unwrap();
    let load = Vec3::new(1., 2., -0.5);
    mesh.set_load(node, load).unwrap();
    let links = [FaceLink {
        node,
        face: [0, 1, 3],
        area: [0.25, 0.5],
        offset: OFFSET,
    }];

    let mut rows = include_str!("fea-dynamic-face.csv").lines();
    for step in 1..=32 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 26);
        assert_eq!(row[0], step as f64);
        let check = |column: usize, value: Vec3, tolerance: f64| {
            let expected = Vec3::new(row[column], row[column + 1], row[column + 2]);
            assert!(
                (value - expected).norm() < tolerance,
                "step {step}, column {column}: {value:?} vs {expected:?}"
            );
        };
        let edge = mesh.node(1).unwrap().position;
        let tip = mesh.node(3).unwrap().position;
        let previous = mesh.node(node).unwrap().velocity;
        let reactions = mesh.step_chrono_faces(DT, &links).unwrap();
        assert_eq!(reactions.len(), 1);
        assert_eq!(mesh.time(), row[1]);
        for (i, id) in [1, 3, node].into_iter().enumerate() {
            let n = mesh.node(id).unwrap();
            check(2 + 6 * i, n.position, 1e-11);
            check(5 + 6 * i, n.velocity, 1e-10);
        }
        // GetReactionOnNode negates the physical force applied to the point.
        check(20, -reactions[0], 1e-9);
        check(23, reactions[0], 1e-9);
        let point = mesh.node(node).unwrap();
        assert!(((point.velocity - previous) * 2. - (load + reactions[0]) * DT).norm() < 1e-12);

        // Linearize the offset normal at the incoming face. The fixed corner
        // is the origin, so only edges to nodes 1 and 3 contribute.
        let cross = edge.cross(tip);
        let normal = cross.normalized();
        let v1 = mesh.node(1).unwrap().velocity;
        let v3 = mesh.node(3).unwrap().velocity;
        let rate = v1.cross(tip) + edge.cross(v3);
        let normal_rate = (rate - normal * normal.dot(rate)) / cross.norm();
        let predicted =
            (edge + v1 * DT) * 0.25 + (tip + v3 * DT) * 0.5 + (normal + normal_rate * DT) * OFFSET;
        assert!((point.position - predicted).norm() < 1e-12, "step {step}");
    }
    assert!(rows.next().is_none());
}
