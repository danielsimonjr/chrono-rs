//! Sequential nonlinear static equilibria of a ChElementTetraCorot_4.
use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn corotated_static_equilibria_match_chrono_through_relaxation() {
    replay(include_str!("fea-tetra-static.csv"), false);
}

#[test]
fn weighted_correction_stopping_matches_chrono_through_relaxation() {
    replay(include_str!("fea-tetra-correction.csv"), true);
}

fn replay(csv: &str, wrms: bool) {
    const TOL: f64 = 1e-11;
    let mut mesh = Mesh::new(Vec3::ZERO);
    let ids = [0, 1, 2, 3];
    for (i, p) in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
        .into_iter()
        .enumerate()
    {
        mesh.add_node(p, i != 3).unwrap();
    }
    let element = mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
    let base = [
        Vec3::ZERO,
        Vec3::new(0.8, 0.6, 0.),
        Vec3::new(-0.6, 0.8, 0.),
    ];
    mesh.set_positions(&[(1, base[1]), (2, base[2])]).unwrap();

    // Leave dynamic corotation disabled. Each solve starts from the previous equilibrium.
    let mut rows = csv.lines();
    let mut relaxed = false;
    // GetSolverSolveCount() is printed separately for the original residual fixture.
    let residual_counts = [1, 6, 6, 6, 9, 10, 9, 10];
    for (index, residual_count) in residual_counts.into_iter().enumerate() {
        let trial = index + 1;
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), if wrms { 42 } else { 41 });
        assert_eq!(row[0], trial as f64);
        if row[1] == 1. {
            mesh.relax().unwrap();
            relaxed = true;
        } else {
            assert_eq!(row[1], 0.);
        }
        let load = Vec3::new(row[2], row[3], row[4]);
        mesh.set_load(3, load).unwrap();
        if wrms {
            let corrections = mesh.solve_static_correction(20, 1e-4, 1e-8).unwrap();
            assert_eq!(corrections as f64, row[41], "trial {trial}");
        } else {
            let corrections = mesh.solve_static_nonlinear(100, TOL).unwrap();
            assert_eq!(corrections, residual_count, "trial {trial}");
        }
        assert_eq!(mesh.time(), 0.);
        for (i, fixed) in base.into_iter().enumerate() {
            assert_eq!(mesh.node(i).unwrap().position, fixed);
        }
        let state = mesh.tetra_corotated(element).unwrap();
        // Correction-based convergence can leave a larger force residual.
        if !wrms {
            assert!((state.forces[3] + load).norm() < 2. * TOL, "trial {trial}");
        }
        let xyz = |p: Vec3| [p.x, p.y, p.z];
        let actual = ids
            .into_iter()
            .flat_map(|i| {
                let node = mesh.node(i).unwrap();
                assert_eq!(node.velocity, Vec3::ZERO);
                xyz(node.position)
            })
            .chain(state.strain)
            .chain(state.stress)
            .chain(state.forces.into_iter().flat_map(xyz));
        for (offset, value) in actual.enumerate() {
            let column = offset + 5;
            let expected = row[column];
            let tol = if column < 23 { 1e-11 } else { 1e-9 };
            assert!(
                (value - expected).abs() < tol,
                "trial {trial}, column {column}: {value} vs {expected}"
            );
        }
    }
    assert!(relaxed);
    assert!(rows.next().is_none());
}
