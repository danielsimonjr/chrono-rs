//! ChSystem::DoStaticAnalysis and convenience calls in static-analysis.sh.
use chrono_rs::{
    fea::Mesh,
    math::Vec3,
    truss::{StaticAnalysis, StaticTolerance},
};

#[path = "common/static_mesh.rs"]
mod static_mesh;
use static_mesh::setup;

#[test]
fn deformed_tetrahedron_and_point_mass() {
    let mut rows = include_str!("static-analysis.csv").lines();
    let mut peak = [0f64; 2];
    let mut total = 0;
    let mut exhausted = 0;
    for tied in [false, true] {
        let links: &[[usize; 2]] = if tied { &[[3, 4]] } else { &[] };
        for id in 0..9 {
            let mut mesh = setup(tied);
            for sample in 0..5 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 28);
                let limit = [1, 1, 1, 10, 0, 20, 4, 2, 60][id];
                let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
                mesh.set_load(3, xyz(7)).unwrap();
                mesh.set_velocity(3, Vec3::new(0.5, -1., 0.25)).unwrap();
                if tied {
                    mesh.set_load(4, xyz(10)).unwrap();
                    mesh.set_velocity(4, Vec3::new(-0.5, 0.2, 1.)).unwrap();
                }
                let report = match id {
                    0 => mesh.do_static_linear(links),
                    2 | 3 => mesh.do_static_nonlinear(limit, links),
                    _ => {
                        let analysis = match id {
                            1 => StaticAnalysis::Linear,
                            5 => StaticAnalysis::default(),
                            _ => StaticAnalysis::Nonlinear {
                                max_iterations: limit,
                                tolerance: match id {
                                    6 => StaticTolerance::Correction {
                                        relative: 1e-6,
                                        absolute: 1e-10,
                                    },
                                    7 | 8 => StaticTolerance::Residual(1e-10),
                                    _ => StaticTolerance::default(),
                                },
                            },
                        };
                        if let StaticAnalysis::Nonlinear { max_iterations, .. } = analysis {
                            assert_eq!(max_iterations, limit);
                        }
                        mesh.do_static_analysis(analysis, links)
                    }
                }
                .unwrap();
                assert_eq!(
                    row[..7],
                    [
                        f64::from(tied),
                        id as f64,
                        sample as f64,
                        limit as f64,
                        report.iterations as f64,
                        report.iterations as f64,
                        mesh.time()
                    ]
                );
                assert_eq!(report.positions.len(), 1 + usize::from(tied));
                assert_eq!(report.reactions.len(), usize::from(tied));
                if id < 2 || report.iterations < limit {
                    assert!(report.converged);
                }
                if id == 4 || (id >= 7 && report.iterations == limit) {
                    assert!(!report.converged);
                }
                total += report.iterations;
                exhausted += usize::from(!report.converged);
                for (i, p) in report.positions.iter().enumerate() {
                    let node = mesh.node(3 + i).unwrap();
                    assert_eq!(*p, node.position);
                    assert_eq!(node.velocity, xyz(22 + i * 3));
                    let err = (*p - xyz(13 + i * 3)).norm();
                    peak[0] = peak[0].max(err);
                    assert!(
                        err < 1e-11,
                        "id {id} sample {sample} tied {tied} node {i}: {p:?} vs {:?}",
                        xyz(13 + i * 3)
                    );
                }
                if tied {
                    let err = (report.reactions[0] - xyz(19)).norm();
                    peak[1] = peak[1].max(err);
                    assert!(err < 1e-10, "id {id} sample {sample} reaction {err}");
                }
            }
        }
    }
    assert!(rows.next().is_none());
    assert_eq!((total, exhausted), (180, 32));
    eprintln!("total {total} exhausted {exhausted} peak {peak:?}");
}

#[test]
fn invalid_or_singular_input_rolls_back_but_iteration_limit_retains_progress() {
    let mut mesh = setup(true);
    mesh.set_velocity(3, Vec3::new(1., 2., 3.)).unwrap();
    let snapshot = |model: &Mesh| {
        [3, 4].map(|i| {
            let node = model.node(i).unwrap();
            (node.position, node.velocity, node.load)
        })
    };
    let before = snapshot(&mesh);
    for (max_iterations, tolerance) in [
        (10001, StaticTolerance::default()),
        (1, StaticTolerance::Residual(0.)),
        (
            1,
            StaticTolerance::Correction {
                relative: f64::NAN,
                absolute: 1e-8,
            },
        ),
        (
            1,
            StaticTolerance::Correction {
                relative: 0.,
                absolute: -1.,
            },
        ),
    ] {
        let bad = StaticAnalysis::Nonlinear {
            max_iterations,
            tolerance,
        };
        assert!(mesh.do_static_analysis(bad, &[[3, 4]]).is_err());
    }
    // Without its tie the free point mass has zero stiffness.
    assert!(mesh.do_static_linear(&[]).is_err());
    assert!(mesh.do_static_linear(&[[2, 1]]).is_err());
    assert!(mesh.do_static_linear(&[[3, 4], [4, 3]]).is_err());
    // Existing strict API retains its no-convergence rollback semantics.
    assert!(mesh.solve_static_links(&[[3, 4]], 1, 1e-13).is_err());
    assert_eq!(snapshot(&mesh), before);
    let partial = mesh.do_static_nonlinear(1, &[[3, 4]]).unwrap();
    assert!(!partial.converged);
    assert_eq!(partial.iterations, 1);
    assert_ne!(snapshot(&mesh), before);
}
