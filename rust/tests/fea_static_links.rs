//! Static ChLinkNodeNode tying a loaded point mass to a corotated tetrahedron.
use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn linked_static_equilibria_and_reaction_on_tip_match_chrono() {
    const TOL: f64 = 1e-11;
    let mut mesh = Mesh::new(Vec3::ZERO);
    for (i, p) in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
        .into_iter()
        .enumerate()
    {
        mesh.add_node(p, i != 3).unwrap();
    }
    let element = mesh.add_tetra([0, 1, 2, 3], 16., 400., 0.25).unwrap();
    assert_eq!(mesh.add_node_with_mass(Vec3::Z, false, 2.).unwrap(), 4);
    mesh.set_positions(&[(1, Vec3::new(0.8, 0.6, 0.)), (2, Vec3::new(-0.6, 0.8, 0.))])
        .unwrap();

    let mut rows = include_str!("fea-static-links.csv").lines();
    for trial in 1..=8 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 51);
        assert_eq!(row[0], trial as f64);
        assert_eq!(row[1], if trial == 5 { 1. } else { 0. });
        if trial == 5 {
            mesh.relax().unwrap();
        }
        let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        mesh.set_load(3, xyz(2)).unwrap();
        mesh.set_load(4, xyz(5)).unwrap();
        let (count, reactions) = mesh.solve_static_links(&[[3, 4]], 100, TOL).unwrap();
        assert_eq!(count as f64, row[50], "trial {trial}");
        assert_eq!(reactions.len(), 1);
        assert_eq!(mesh.time(), 0.);
        for i in 0..5 {
            let node = mesh.node(i).unwrap();
            assert_eq!(node.velocity, Vec3::ZERO);
            assert!(
                (node.position - xyz(8 + i * 3)).norm() < TOL,
                "trial {trial}, node {i}"
            );
        }
        let state = mesh.tetra_corotated(element).unwrap();
        let response = state
            .strain
            .into_iter()
            .chain(state.stress)
            .chain(state.forces.into_iter().flat_map(|f| [f.x, f.y, f.z]));
        for (offset, actual) in response.enumerate() {
            let column = 23 + offset;
            let expected = row[column];
            let tolerance = if offset < 6 { TOL } else { 1e-9 };
            assert!(
                (actual - expected).abs() < tolerance,
                "trial {trial}, column {column}: {actual} vs {expected}"
            );
        }

        // Only the link balances the load on the free point mass. Its reaction
        // on the tetrahedral tip consequently has the same sign as that load.
        let tip = mesh.node(3).unwrap();
        let point = mesh.node(4).unwrap();
        let reaction = reactions[0];
        assert!((reaction - xyz(47)).norm() < 2. * TOL, "trial {trial}");
        assert!((tip.position - point.position).norm() < 2. * TOL);
        assert!((reaction - point.load).norm() < 2. * TOL);
        assert!((state.forces[3] + tip.load + reaction).norm() < 2. * TOL);
    }
    assert!(rows.next().is_none());
}
