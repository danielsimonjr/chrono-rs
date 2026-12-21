//! Inherited ChIterativeSolverVI fields, applied directly to projected sweeps.
//! CHRONO_SWEEP_REWRITE_DIR optionally receives files for C++ reverse replay.
use chrono_rs::chrono_archive::{ChronoPsorArchive, PJacobiArchive, ProjectedSweepArchive};
use chrono_rs::solver::{Constraint, ProjectedSweep};

const JACOBI: [&str; 5] = [
    include_str!("solver-pjacobi-archive-0.json"),
    include_str!("solver-pjacobi-archive-1.json"),
    include_str!("solver-pjacobi-archive-2.json"),
    include_str!("solver-pjacobi-archive-3.json"),
    include_str!("solver-pjacobi-archive-4.json"),
];
const PSOR: [&str; 5] = [
    include_str!("solver-psor-archive-0.json"),
    include_str!("solver-psor-archive-1.json"),
    include_str!("solver-psor-archive-2.json"),
    include_str!("solver-psor-archive-3.json"),
    include_str!("solver-psor-archive-4.json"),
];

fn replay<const SEQUENTIAL: bool>(id: usize, json: &str, data: &[f64]) {
    let archive = ProjectedSweepArchive::<SEQUENTIAL>::from_json(json).unwrap();
    let s = archive.solver;
    let kind = if SEQUENTIAL { "PSOR" } else { "PJACOBI" };
    assert_eq!(s.solver_type(), kind);
    if id == 0 {
        assert_eq!(archive, ProjectedSweepArchive::default());
    }
    assert_eq!(archive.object_id, (id % 2 == 1).then_some(1_000_000_001));
    assert_eq!(archive.verbose, id % 2 == 1);
    assert_eq!(s.warm_start, id > 2);
    let rewrite = archive.to_json().unwrap();
    assert_eq!(ProjectedSweepArchive::from_json(&rewrite), Some(archive));
    if let Some(dir) = std::env::var_os("CHRONO_SWEEP_REWRITE_DIR") {
        let name = format!("solver-{}-archive-{id}.json", kind.to_ascii_lowercase());
        std::fs::write(std::path::Path::new(&dir).join(name), &rewrite).unwrap();
    }
    assert_eq!(data.len(), 19);
    assert_eq!(
        data[..7],
        [
            f64::from(SEQUENTIAL),
            id as f64,
            f64::from(archive.object_id.is_some()),
            s.max_iterations as f64,
            s.tolerance,
            s.omega,
            s.sharpness,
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
    let result = s
        .solve_contacts(
            &[1., 1., 1., 0.5, 0.5, 0.5],
            &[-2., 1., -0.5, 0.5, -1., 0.25],
            &mut rows,
            1,
            &[0.5],
        )
        .unwrap();
    assert_eq!(result.iterations, data[7] as usize);
    let output = [result.max_violation]
        .into_iter()
        .chain(result.velocity)
        .chain(rows.iter().map(|r| r.lambda));
    for (x, &y) in output.zip(&data[8..]) {
        assert!((x - y).abs() < 1e-12, "{kind} case {id}, {x} vs {y}");
    }
}

#[test]
fn fresh_restores_apply_inherited_omega_sharpness_and_warm_start() {
    let csv = include_str!("solver-sweep-archive.csv");
    assert_eq!(csv.lines().count(), 10);
    for (i, line) in csv.lines().enumerate() {
        let data: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        if i < 5 {
            replay::<false>(i, JACOBI[i], &data);
        } else {
            replay::<true>(i - 5, PSOR[i - 5], &data);
        }
    }
}

fn edits<const SEQUENTIAL: bool>(json: &str) {
    let mut a = ProjectedSweepArchive::<SEQUENTIAL>::from_json(json).unwrap();
    a.object_id = None;
    a.solver.omega = 1.25;
    a.solver.sharpness = 0.375;
    let doc = a.to_json().unwrap();
    assert_eq!(ProjectedSweepArchive::from_json(&doc), Some(a));
    for (from, to) in [
        (
            "\"verbose\":true",
            "\"verbose\":true,\"verbos\\u0065\":true",
        ),
        (
            "\"verbose\":true",
            "\"verbose\":true,\"m_use_precond\":true",
        ),
        ("\"m_omega\":1.25", "\"m_omega\":2"),
        ("\"m_shlambda\":0.375", "\"m_shlambda\":1.01"),
        ("\"m_max_iterations\":24", "\"m_max_iterations\":24.0"),
        ("\"m_warm_start\":false", "\"m_warm_start\":0"),
    ] {
        let invalid = doc.replacen(from, to, 1);
        assert_ne!(invalid, doc);
        assert!(ProjectedSweepArchive::<SEQUENTIAL>::from_json(&invalid).is_none());
    }
    for solver in [
        ProjectedSweep {
            omega: 0.,
            ..a.solver
        },
        ProjectedSweep {
            sharpness: 1.1,
            ..a.solver
        },
        ProjectedSweep {
            max_iterations: 0,
            ..a.solver
        },
        ProjectedSweep {
            tolerance: f64::NAN,
            ..a.solver
        },
    ] {
        assert!(ProjectedSweepArchive { solver, ..a }.to_json().is_none());
    }
}

#[test]
fn reject_cross_class_data_and_invalid_controls() {
    for i in 0..5 {
        assert!(PJacobiArchive::from_json(PSOR[i]).is_none());
        assert!(ChronoPsorArchive::from_json(JACOBI[i]).is_none());
    }
    edits::<false>(JACOBI[1]);
    edits::<true>(PSOR[1]);
}
