//! Verify the inherited ChIterativeSolverVI settings of ChSolverAPGD.
//! CHRONO_APGD_REWRITE_DIR optionally receives JSON for the C++ oracle.
use chrono_rs::chrono_archive::{AdmmArchive, ApgdArchive, BbArchive};
use chrono_rs::solver::{Apgd, Constraint};

const FIXTURES: [&str; 5] = [
    include_str!("solver-apgd-archive-0.json"),
    include_str!("solver-apgd-archive-1.json"),
    include_str!("solver-apgd-archive-2.json"),
    include_str!("solver-apgd-archive-3.json"),
    include_str!("solver-apgd-archive-4.json"),
];

#[test]
fn round_trip_and_solve_with_warm_seeds() {
    let csv = include_str!("solver-apgd-archive.csv");
    assert_eq!(csv.lines().count(), FIXTURES.len());
    for (i, (line, json)) in csv.lines().zip(FIXTURES).enumerate() {
        let data: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        assert_eq!(data.len(), 18);
        let a = ApgdArchive::from_json(json).unwrap();
        if i == 0 {
            assert_eq!(a, ApgdArchive::default());
        }
        assert_eq!(a.object_id, (i % 2 == 1).then_some(1_000_000_001));
        assert_eq!(a.verbose, i % 2 == 1);
        assert_eq!(a.solver.warm_start, i > 2);
        assert_eq!(a.solver.solver_type(), "APGD");
        let rewrite = a.to_json().unwrap();
        assert!(!rewrite.contains("_version_ChSolverAPGD"));
        assert!(!rewrite.contains("m_use_precond"));
        assert_eq!(ApgdArchive::from_json(&rewrite), Some(a));
        if let Some(dir) = std::env::var_os("CHRONO_APGD_REWRITE_DIR") {
            let path = std::path::Path::new(&dir).join(format!("solver-apgd-archive-{i}.json"));
            std::fs::write(path, &rewrite).unwrap();
        }
        assert_eq!(
            data[..6],
            [
                i as f64,
                f64::from(a.object_id.is_some()),
                a.solver.max_iterations as f64,
                a.solver.tolerance,
                a.omega,
                a.sharpness_lambda,
            ]
        );
        let mut rows = [
            Constraint::bilateral(vec![(0, 1.), (4, 1.)], 0.25),
            Constraint::unilateral(vec![(0, 1.), (3, -1.)], 0.),
            Constraint::bilateral(vec![(1, 1.), (4, -1.)], 0.),
            Constraint::bilateral(vec![(2, 1.), (5, -1.)], 0.),
        ];
        for (row, seed) in rows.iter_mut().zip([-0.25, 0.5, -0.125, 0.0625]) {
            row.lambda = seed;
        }
        let s = a
            .solver
            .solve_archived(
                &[1., 1., 1., 0.5, 0.5, 0.5],
                &[-2., 1., -0.5, 0.5, -1., 0.25],
                &mut rows,
                1,
                &[[0.5, 0., 0.]],
            )
            .unwrap();
        assert_eq!(s.iterations, data[6] as usize);
        let output = [s.residual]
            .into_iter()
            .chain(s.velocity)
            .chain(rows.iter().map(|r| r.lambda));
        for (x, &y) in output.zip(&data[7..]) {
            assert!((x - y).abs() < 1e-12, "case {i}, {x} vs {y}");
        }
    }
}

#[test]
fn reject_forged_tags_extra_fields_and_invalid_edited_controls() {
    assert!(AdmmArchive::from_json(FIXTURES[0]).is_none());
    assert!(BbArchive::from_json(FIXTURES[1]).is_none());
    assert!(ApgdArchive::from_json(include_str!("solver-bb-archive-1.json")).is_none());
    let a = ApgdArchive::from_json(FIXTURES[1]).unwrap();
    let json = a.to_json().unwrap();
    for (from, to) in [
        ("\"ChSolverAPGD\"", "\"ChSolverBB\""),
        ("\"APGD\"", "\"BB\""),
        ("1000000001", "0"),
        ("1000000001", "1.0"),
        (
            "\"_version_N6chrono8ChSolverE\":0",
            "\"_version_N6chrono8ChSolverE\":1",
        ),
        (
            "\"verbose\":true",
            "\"verbose\":true,\"_version_ChSolverAPGD\":0",
        ),
        (
            "\"verbose\":true",
            "\"verbose\":true,\"m_use_precond\":true",
        ),
        (
            "\"verbose\":true",
            "\"verbose\":true,\"verbos\\u0065\":true",
        ),
        ("\"m_max_iterations\":24", "\"m_max_iterations\":24.0"),
        ("\"m_warm_start\":false", "\"m_warm_start\":0"),
    ] {
        let bad = json.replacen(from, to, 1);
        assert_ne!(bad, json);
        assert!(ApgdArchive::from_json(&bad).is_none(), "{bad}");
    }
    let edit = ApgdArchive {
        object_id: None,
        solver: Apgd {
            warm_start: true,
            max_iterations: 3,
            tolerance: 0.125,
        },
        ..a
    };
    assert_eq!(ApgdArchive::from_json(&edit.to_json().unwrap()), Some(edit));
    for invalid in [
        ApgdArchive {
            object_id: Some(0),
            ..a
        },
        ApgdArchive { omega: 0., ..a },
        ApgdArchive {
            sharpness_lambda: f64::NAN,
            ..a
        },
        ApgdArchive {
            solver: Apgd {
                max_iterations: 0,
                ..a.solver
            },
            ..a
        },
        ApgdArchive {
            solver: Apgd {
                tolerance: -0.5,
                ..a.solver
            },
            ..a
        },
    ] {
        assert!(invalid.to_json().is_none());
    }
}
