//! Static ChLinkNodeFace with a loaded point on or offset from a moving tetrahedral face.
use chrono_rs::{fea::Mesh, math::Vec3, truss::FaceLink};

const TOL: f64 = 1e-11;

fn check_equilibrium(mesh: &Mesh, offset: f64, tip_internal: Vec3, reaction: Vec3) {
    let a = mesh.node(0).unwrap().position;
    let edge = mesh.node(1).unwrap().position - a;
    let tip = mesh.node(3).unwrap();
    let point = mesh.node(4).unwrap();
    let cross = edge.cross(tip.position - a);
    let normal = cross.normalized();
    let attachment = a + edge * 0.25 + (tip.position - a) * 0.5 + normal * offset;
    assert!((point.position - attachment).norm() < 2. * TOL);
    assert!((reaction + point.load).norm() < 2. * TOL);

    // The tip gets half the force plus the virtual work of rotating the offset normal.
    let tangent = point.load - normal * normal.dot(point.load);
    let transmitted = point.load * 0.5 + tangent.cross(edge) * (offset / cross.norm());
    assert!((tip_internal + tip.load + transmitted).norm() < 3. * TOL);
}

#[test]
fn static_face_link_tracks_chrono_through_relaxation() {
    let mut rows = include_str!("fea-static-face.csv").lines();
    for offset in [0., 0.125] {
        let mut mesh = Mesh::new(Vec3::ZERO);
        for (i, p) in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
            .into_iter()
            .enumerate()
        {
            mesh.add_node(p, i != 3).unwrap();
        }
        let element = mesh.add_tetra([0, 1, 2, 3], 16., 400., 0.25).unwrap();
        mesh.set_positions(&[(1, Vec3::new(0.8, 0.6, 0.)), (2, Vec3::new(-0.6, 0.8, 0.))])
            .unwrap();
        let p = Vec3::new(0.2 + 0.6 * offset, 0.15 - 0.8 * offset, 0.5);
        let node = mesh.add_node_with_mass(p, false, 2.).unwrap();
        let links = [FaceLink {
            node,
            face: [0, 1, 3],
            area: [0.25, 0.5],
            offset,
        }];
        for trial in 1..=8 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 55);
            assert_eq!(
                row[..3],
                [offset, trial as f64, if trial == 5 { 1. } else { 0. }]
            );
            if trial == 5 {
                mesh.relax().unwrap();
            }
            let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
            mesh.set_load(3, xyz(3)).unwrap();
            mesh.set_load(node, xyz(6)).unwrap();
            let (count, reactions) = mesh.solve_static_faces(&links, 100, TOL).unwrap();
            assert_eq!(count as f64, row[54], "offset {offset}, trial {trial}");
            assert_eq!(reactions.len(), 1);
            assert_eq!(mesh.time(), 0.);
            let state = mesh.tetra_corotated(element).unwrap();
            let components = |v: Vec3| [v.x, v.y, v.z];
            let response = (0..5)
                .flat_map(|id| {
                    let n = mesh.node(id).unwrap();
                    assert_eq!(n.velocity, Vec3::ZERO);
                    components(n.position)
                })
                .chain(state.strain)
                .chain(state.stress)
                .chain(state.forces.into_iter().flat_map(components));
            for (index, actual) in response.enumerate() {
                let column = 9 + index;
                let expected = row[column];
                let tolerance = if column < 30 { TOL } else { 1e-9 };
                assert!(
                    (actual - expected).abs() < tolerance,
                    "offset {offset}, trial {trial}, column {column}: {actual} vs {expected}"
                );
            }
            // GetReactionOnNode negates the physical link force on the point.
            assert!((reactions[0] + xyz(48)).norm() < 2. * TOL);
            assert!((reactions[0] - xyz(51)).norm() < 2. * TOL);
            check_equilibrium(&mesh, offset, state.forces[3], reactions[0]);
        }
    }
    assert!(rows.next().is_none());
}
