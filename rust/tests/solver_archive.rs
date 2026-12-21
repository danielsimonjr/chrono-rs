//! Round trips and post-load solves against ChArchiveJSON and ChSolverADMM.
//! Set CHRONO_ADMM_REWRITE_DIR to an existing directory to export the five
//! rewrites for reverse verification by src/tests/rust/solver-archive.sh.
use chrono_rs::chrono_archive::AdmmArchive;
use chrono_rs::solver::{AdmmStepPolicy, Constraint};

const FIXTURES: [&str; 5] = [
    include_str!("solver-archive-0.json"),
    include_str!("solver-archive-1.json"),
    include_str!("solver-archive-2.json"),
    include_str!("solver-archive-3.json"),
    include_str!("solver-archive-4.json"),
];

#[test]
fn chrono_json_settings_and_mixed_solve() {
    let csv = include_str!("solver-archive.csv");
    assert_eq!(csv.lines().count(), FIXTURES.len());
    for (i, (json, line)) in FIXTURES.iter().zip(csv.lines()).enumerate() {
        let expected: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        assert_eq!(expected.len(), 29);
        let a = AdmmArchive::from_json(json).unwrap();
        if i == 0 {
            assert_eq!(a, AdmmArchive::default());
        }
        assert_eq!(a.object_id, (i % 2 == 1).then_some(1_000_000_001));
        assert_eq!(a.verbose, i % 2 == 1);
        assert_eq!(a.warm_start, i > 2);
        let rewrite = a.to_json().unwrap();
        assert_eq!(AdmmArchive::from_json(&rewrite), Some(a));
        if let Some(dir) = std::env::var_os("CHRONO_ADMM_REWRITE_DIR") {
            let path = std::path::Path::new(&dir).join(format!("solver-archive-{i}.json"));
            std::fs::write(path, &rewrite).unwrap();
        }
        let warm = [-0.25, 0.5, -0.125, 0.75, -0.25, 0.];
        assert!(a.configuration((!a.warm_start).then_some(&warm)).is_none());
        let (solver, options, steps) = a.configuration(a.warm_start.then_some(&warm)).unwrap();
        assert_eq!(solver.solver_type(), "ADMM");
        assert_eq!(solver.adaptive, steps.policy != AdmmStepPolicy::None);
        assert_eq!(
            expected[..17],
            [
                i as f64,
                f64::from(a.object_id.is_some()),
                solver.max_iterations as f64,
                a.tolerance,
                a.omega,
                a.sharpness_lambda,
                f64::from(options.precondition),
                solver.rho,
                options.rho_bilaterals,
                solver.sigma,
                steps.each as f64,
                steps.threshold,
                steps.max_factor,
                solver.primal_tolerance,
                solver.dual_tolerance,
                steps.policy as u8 as f64,
                f64::from(options.nesterov),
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
        let result = solver
            .solve_with_steps(
                &[1., 1., 1., 0.5, 0.5, 0.5],
                &[-2., 1., -0.5, 0.5, -1., 0.25],
                &mut rows,
                &[0.5],
                options,
                steps,
            )
            .unwrap();
        let actual = [result.primal, result.dual]
            .into_iter()
            .chain(result.velocity)
            .chain(rows.iter().map(|r| r.lambda));
        for (x, &y) in actual.zip(&expected[17..]) {
            assert!((x - y).abs() < 1e-12, "case {i}, {x} vs {y}");
        }
    }
}

#[test]
fn reject_lost_fields_invalid_metadata_and_wrong_types() {
    let doc = AdmmArchive::from_json(FIXTURES[1])
        .unwrap()
        .to_json()
        .unwrap();
    for (from, to) in [
        ("\"rho\":", "\"r\\u0068o\":1,\"rho\":"),
        ("\"rho\":", "\"acceleration\":1,\"rho\":"),
        ("\"rho\":", "\"missing\":"),
        ("\"verbose\":true", "\"verbose\":1"),
        ("\"_version_ChSolverADMM\":0", "\"_version_ChSolverADMM\":1"),
        ("1000000001", "0"),
        ("1000000001", "2147483648"),
        ("1000000001", "1.0"),
        ("\"ADMM\"", "\"PSOR\""),
        ("ChSolverADMM\"", "ChSolverBB\""),
        ("\"NONE\"", "\"INVALID\""),
        ("\"m_max_iterations\":24", "\"m_max_iterations\":2.4"),
        ("\"rho\":0.125", "\"rho\":1e500"),
    ] {
        let bad = doc.replacen(from, to, 1);
        assert_ne!(bad, doc);
        assert!(AdmmArchive::from_json(&bad).is_none(), "{bad}");
    }
}

#[test]
fn edits_revalidate_before_export_or_solve() {
    let mut a = AdmmArchive::from_json(FIXTURES[4]).unwrap();
    a.object_id = Some(323);
    a.warm_start = false;
    a.omega = 0.75;
    a.rho_bilaterals = 0.003;
    assert_eq!(AdmmArchive::from_json(&a.to_json().unwrap()), Some(a));
    for bad in [
        AdmmArchive {
            object_id: Some(0),
            ..a
        },
        AdmmArchive {
            tolerance: f64::NAN,
            ..a
        },
        AdmmArchive {
            sharpness_lambda: 0.,
            ..a
        },
        AdmmArchive {
            max_iterations: 0,
            ..a
        },
        AdmmArchive {
            rho_bilaterals: 0.,
            ..a
        },
        AdmmArchive {
            primal_tolerance: 0.,
            ..a
        },
        AdmmArchive {
            sigma: f64::INFINITY,
            ..a
        },
    ] {
        assert!(bad.to_json().is_none());
        assert!(bad.configuration(None).is_none());
    }
}
