//! CUSTOM records restore solver controls only. The original mass vector is
//! deliberately different from the one supplied after import.
use chrono_rs::chrono_archive::{ChronoPsorArchive, LumpedArchive, LumpedPsorArchive};
use chrono_rs::solver::{lumped_acceleration, Constraint, LumpedSolver};

const CASES: [&str; 8] = [
    include_str!("solver-lumped-archive-0.json"),
    include_str!("solver-lumped-archive-1.json"),
    include_str!("solver-lumped-archive-2.json"),
    include_str!("solver-lumped-archive-3.json"),
    include_str!("solver-lumped-archive-4.json"),
    include_str!("solver-lumped-archive-5.json"),
    include_str!("solver-lumped-archive-6.json"),
    include_str!("solver-lumped-archive-7.json"),
];

#[test]
fn replay_custom_solver_archives_with_replacement_diagonal() {
    let cases = include_str!("solver-lumped-archive.csv");
    assert_eq!(cases.lines().count(), CASES.len());
    let mass = [1.5, 3., 5.];
    let rhs = [-3., 2., 5.];
    for (i, (json, line)) in CASES.into_iter().zip(cases.lines()).enumerate() {
        let data: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let psor = i >= 4;
        let id = i % 4;
        let class = if psor {
            LumpedSolver::Psor
        } else {
            LumpedSolver::Explicit
        };
        assert_eq!(class.solver_type(), "CUSTOM");
        assert_eq!(data.len(), if psor { 15 } else { 10 });
        assert_eq!(
            data[..5],
            [
                f64::from(psor),
                id as f64,
                f64::from(class.is_iterative()),
                f64::from(class.is_direct()),
                f64::from(class.solve_requires_matrix())
            ]
        );
        assert!(ChronoPsorArchive::from_json(json).is_none());
        let object_id = (id % 2 == 1).then_some(1_000_000_001);
        let verbose = id == 1 || id == 2;
        let mut row = Constraint::bilateral(vec![(0, 1.), (1, 0.5), (2, -1.)], 0.25);
        row.compliance = 0.125;
        row.lambda = -0.25;
        let (rewrite, error, velocity) = if psor {
            assert!(LumpedArchive::from_json(json).is_none());
            let a = LumpedPsorArchive::from_json(json).unwrap();
            if id == 0 {
                assert_eq!(a, LumpedPsorArchive::default());
            }
            assert_eq!((a.object_id, a.verbose), (object_id, verbose));
            let rewrite = a.to_json().unwrap();
            let restored = LumpedPsorArchive::from_json(&rewrite).unwrap();
            assert_eq!(restored, a);
            let settings = restored.options;
            assert_eq!(settings.warm_start, id >= 2);
            let result = settings
                .solve_lumped(&mass, &rhs, std::slice::from_mut(&mut row))
                .unwrap();
            assert_eq!(
                data[10..],
                [
                    result.iterations as f64,
                    settings.max_iterations as f64,
                    settings.tolerance,
                    settings.omega,
                    settings.sharpness
                ]
            );
            (rewrite, result.max_violation, result.velocity)
        } else {
            assert!(LumpedPsorArchive::from_json(json).is_none());
            let a = LumpedArchive::from_json(json).unwrap();
            assert_eq!(a, LumpedArchive { object_id, verbose });
            let rewrite = a.to_json().unwrap();
            assert_eq!(LumpedArchive::from_json(&rewrite), Some(a));
            (rewrite, 0., lumped_acceleration(&mass, &rhs).unwrap())
        };
        if let Some(dir) = std::env::var_os("CHRONO_LUMPED_REWRITE_DIR") {
            let name = format!("solver-lumped-archive-{i}.json");
            std::fs::write(std::path::Path::new(&dir).join(name), &rewrite).unwrap();
        }
        assert_eq!(velocity.len(), 3);
        let values = [error].into_iter().chain(velocity).chain([row.lambda]);
        for (x, y) in values.zip(&data[5..10]) {
            assert!((x - y).abs() < 1e-13, "case {i}, {x} vs {y}");
        }
    }
}

#[test]
fn reject_wrong_class_transient_state_and_invalid_settings() {
    for i in [1, 5] {
        let text = CASES[i];
        for (from, to) in [
            ("ChSolverLumped", "ChSolver"),
            ("CUSTOM", "PSOR"),
            ("1000000001", "0"),
            ("\"verbose\"", "\"diagonal_M\":[1],\"verbose\""),
            ("\"verbose\"", "\"verbose\":true,\"verbose\""),
            ("\"verbose\"", "\"record_violation\":true,\"verbose\""),
        ] {
            let invalid = text.replace(from, to);
            assert_ne!(text, invalid);
            assert!(LumpedArchive::from_json(&invalid).is_none());
            assert!(LumpedPsorArchive::from_json(&invalid).is_none());
        }
    }
    let base = LumpedArchive {
        object_id: Some(u32::MAX),
        verbose: false,
    };
    assert!(base.to_json().is_none());
    let mut a = LumpedPsorArchive::default();
    a.options.omega = 2.;
    assert!(a.to_json().is_none());
    assert!(LumpedPsorArchive::from_json(include_str!("solver-psor-archive-0.json")).is_none());
}
