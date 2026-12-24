//! Static ChLinkNodeFrameGeneric constraints in rotated attachment coordinates.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::FrameLink,
};

#[test]
fn rotated_frame_constraints_match_chrono_through_relaxation() {
    const TOL: f64 = 1e-11;
    let frame = Frame::new(Vec3::Z, Quat::new(0.8, 0., 0.6, 0.));
    let mut rows = include_str!("fea-static-frame.csv").lines();
    for mask in [1, 6, 7] {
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
        let axes = [1, 2, 4].map(|bit| mask & bit != 0);
        let links = [FrameLink {
            node: 3,
            frame,
            axes,
        }];
        for trial in 1..=8 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 49);
            assert_eq!(
                row[..3],
                [mask as f64, trial as f64, if trial == 5 { 1. } else { 0. }]
            );
            if trial == 5 {
                mesh.relax().unwrap();
            }
            let load = Vec3::new(row[3], row[4], row[5]);
            mesh.set_load(3, load).unwrap();
            let (count, reactions) = mesh.solve_static_frames(&links, 100, TOL).unwrap();
            assert_eq!(count as f64, row[48], "mask {mask}, trial {trial}");
            assert_eq!(reactions.len(), 1);
            assert_eq!(mesh.time(), 0.);
            let state = mesh.tetra_corotated(element).unwrap();
            let reaction = reactions[0];
            let local = frame.rotation.conjugate().rotate(reaction);
            let components = |v: Vec3| [v.x, v.y, v.z];
            let response = (0..4)
                .flat_map(|id| {
                    let node = mesh.node(id).unwrap();
                    assert_eq!(node.velocity, Vec3::ZERO);
                    components(node.position)
                })
                .chain(state.strain)
                .chain(state.stress)
                .chain(state.forces.into_iter().flat_map(components))
                .chain(components(local))
                .chain(components(reaction));
            for (index, actual) in response.enumerate() {
                let column = 6 + index;
                let expected = row[column];
                let tolerance = if column < 24 { TOL } else { 1e-9 };
                assert!(
                    (actual - expected).abs() < tolerance,
                    "mask {mask}, trial {trial}, column {column}: {actual} vs {expected}"
                );
            }

            // A free local direction carries no reaction, a locked one has no travel.
            let gap = frame.inverse_transform_point(mesh.node(3).unwrap().position);
            for (i, locked) in axes.into_iter().enumerate() {
                let residual = if locked { gap } else { local };
                assert!(
                    components(residual)[i].abs() < TOL,
                    "mask {mask}, trial {trial}, axis {i}"
                );
            }
            assert!((state.forces[3] + load + reaction).norm() < 2. * TOL);
        }
    }
    assert!(rows.next().is_none());
}
