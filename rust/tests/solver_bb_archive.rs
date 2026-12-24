//! Round-trip ChSolverBB settings. Optionally export port-generated JSON
//! via CHRONO_BB_REWRITE_DIR for src/tests/rust/solver-bb-archive.sh.
use chrono_rs::chrono_archive::{AdmmArchive, BbArchive};
use chrono_rs::solver::{Bb, Constraint};

const FIXTURES: [&str; 5] = [
    include_str!("solver-bb-archive-0.json"),
    include_str!("solver-bb-archive-1.json"),
    include_str!("solver-bb-archive-2.json"),
    include_str!("solver-bb-archive-3.json"),
    include_str!("solver-bb-archive-4.json"),
];

#[test]
fn reload_and_solve() {
    let csv = include_str!("solver-bb-archive.csv");
    assert_eq!(csv.lines().count(), FIXTURES.len());
    for (i, (line, json)) in csv.lines().zip(FIXTURES).enumerate() {
        let data: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        assert_eq!(data.len(), 20);
        let a = BbArchive::from_json(json).unwrap();
        if i == 0 {
            assert_eq!(a, BbArchive::default());
        }
        assert_eq!(a.object_id, (i % 2 == 1).then_some(1_000_000_001));
        assert_eq!(a.verbose, i % 2 == 1);
        assert_eq!(a.solver.warm_start, i > 2);
        assert_eq!(a.solver.precondition, i % 2 == 0);
        let rewrite = a.to_json().unwrap();
        assert_eq!(BbArchive::from_json(&rewrite), Some(a));
        if let Some(dir) = std::env::var_os("CHRONO_BB_REWRITE_DIR") {
            let path = std::path::Path::new(&dir).join(format!("solver-bb-archive-{i}.json"));
            std::fs::write(path, &rewrite).unwrap();
        }
        let (solver, options) = a.configuration().unwrap();
        assert_eq!(solver.solver_type(), "BARZILAIBORWEIN");
        assert!(!options.record_violation);
        assert_eq!(
            data[..8],
            [
                i as f64,
                f64::from(a.object_id.is_some()),
                solver.max_iterations as f64,
                solver.tolerance,
                a.omega,
                a.sharpness_lambda,
                options.armijo_window as f64,
                options.armijo_backtrace as f64,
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
        let (s, history) = solver
            .solve_chrono(
                &[1., 1., 1., 0.5, 0.5, 0.5],
                &[-2., 1., -0.5, 0.5, -1., 0.25],
                &mut rows,
                &[0.5],
                options,
            )
            .unwrap();
        assert!(history.is_none());
        assert_eq!(s.iterations, data[8] as usize);
        let output = [s.residual]
            .into_iter()
            .chain(s.velocity)
            .chain(rows.iter().map(|r| r.lambda));
        for (x, &y) in output.zip(&data[9..]) {
            assert!((x - y).abs() < 1e-12, "case {i}, {x} vs {y}");
        }
    }
}

#[test]
fn reject_cross_class_and_invalid_data() {
    assert!(AdmmArchive::from_json(FIXTURES[0]).is_none());
    assert!(BbArchive::from_json(include_str!("solver-archive-1.json")).is_none());
    let json = BbArchive::from_json(FIXTURES[1])
        .unwrap()
        .to_json()
        .unwrap();
    for (from, to) in [
        ("\"ChSolverBB\"", "\"ChSolverADMM\""),
        ("\"BARZILAIBORWEIN\"", "\"BB\""),
        ("1000000001", "0"),
        ("1000000001", "1.0"),
        ("\"_version_ChSolverBB\":0", "\"_version_ChSolverBB\":1"),
        ("\"n_armijo\":0", "\"n_armijo\":0.0"),
        ("\"n_armijo\":0", "\"n_armijo\":-1"),
        ("\"n_armijo\":0", "\"n_armijo\":0,\"n_armij\\u006f\":0"),
        ("\"n_armijo\":0", "\"lastgoodres\":0"),
        ("\"n_armijo\":0", "\"n_armijo\":0,\"lastgoodres\":0"),
        ("\"m_use_precond\":false", "\"m_use_precond\":0"),
    ] {
        let bad = json.replacen(from, to, 1);
        assert_ne!(bad, json);
        assert!(BbArchive::from_json(&bad).is_none(), "{bad}");
    }
}

#[test]
fn edits_require_valid_common_and_solver_settings() {
    let a = BbArchive {
        object_id: Some(42),
        solver: Bb {
            max_iterations: 12,
            tolerance: 0.01,
            warm_start: true,
            precondition: false,
        },
        armijo_window: 4,
        armijo_backtrace: 2,
        ..BbArchive::default()
    };
    assert_eq!(BbArchive::from_json(&a.to_json().unwrap()), Some(a));
    for invalid in [
        BbArchive {
            object_id: Some(0),
            ..a
        },
        BbArchive { omega: 0., ..a },
        BbArchive {
            sharpness_lambda: f64::NAN,
            ..a
        },
        BbArchive {
            armijo_backtrace: 257,
            ..a
        },
        BbArchive {
            armijo_window: i32::MAX as usize + 1,
            ..a
        },
        BbArchive {
            solver: Bb {
                max_iterations: 0,
                ..a.solver
            },
            ..a
        },
    ] {
        assert!(invalid.to_json().is_none());
        assert!(invalid.configuration().is_none());
    }
}
