//! ChStaticNonLinearAnalysisIncremental from static-analysis.sh BUILD OUT --incremental.
#[path = "common/static_mesh.rs"]
mod static_mesh;
use chrono_rs::{
    linear::LinearError,
    math::Vec3,
    truss::{AnalysisError, IncrementalSettings, StaticTolerance},
};
use static_mesh::setup;

fn settings(id: usize) -> IncrementalSettings {
    let mut s = IncrementalSettings::default();
    match id {
        1 => {
            s.max_iterations = 10;
            s.incremental_steps = 4;
            s.tolerance = StaticTolerance::Correction {
                relative: 1e-6,
                absolute: 1e-9,
            };
            s.damping = 0.7;
        }
        2 => {
            s.max_iterations = 30;
            s.incremental_steps = 3;
            s.tolerance = StaticTolerance::Residual(1e-9);
        }
        3 | 4 => {
            s.max_iterations = 5;
            s.incremental_steps = 4;
            s.initial_delay = 0;
            s.growth_tolerance = 0.5;
            s.damping = 1.8;
            s.adaptive_newton = id != 4;
        }
        5 => {
            s.max_iterations = 0;
            s.incremental_steps = 2;
        }
        6 => {
            s.max_iterations = 12;
            s.incremental_steps = 3;
        }
        _ => {}
    }
    s
}

#[test]
fn match_incremental_loads_damping_and_growth_reductions() {
    let mut rows = include_str!("incremental-static.csv").lines();
    let mut total = [0; 3];
    let mut peak = 0f64;
    for tied in [false, true] {
        let links: &[[usize; 2]] = if tied { &[[3, 4]] } else { &[] };
        for id in 0..7 {
            let settings = settings(id);
            let mut mesh = setup(tied);
            mesh.set_velocity(3, Vec3::X).unwrap();
            if tied {
                mesh.set_velocity(4, Vec3::Y).unwrap();
            }
            let mut states = Vec::new();
            let mut loads = Vec::new();
            let report = mesh
                .do_incremental_static(settings, links, |scale, index, positions, reactions| {
                    assert_eq!(index, states.len());
                    assert_eq!(
                        scale,
                        (index + 1) as f64 / settings.incremental_steps as f64
                    );
                    assert_eq!(positions.len(), 1 + usize::from(tied));
                    assert_eq!(reactions.len(), usize::from(tied));
                    states.push((positions.to_vec(), reactions.to_vec()));
                    let offset = if id == 6 { positions[0].x } else { 0. };
                    let point = if tied {
                        Vec3::new(0.5, 1., 0.25) * scale
                    } else {
                        Vec3::ZERO
                    };
                    let tip = Vec3::new(3. + offset, -2., 1.) * scale - point;
                    loads.push([tip, point]);
                    let mut edits = vec![(3, tip)];
                    if tied {
                        edits.push((4, point));
                    }
                    Ok(edits)
                })
                .unwrap();
            states.push((report.positions.clone(), report.reactions.clone()));
            assert_eq!(report.increments.len(), settings.incremental_steps);
            for (i, step) in report.increments.iter().enumerate() {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 25);
                assert_eq!(
                    row[..10],
                    [
                        f64::from(tied),
                        id as f64,
                        i as f64,
                        step.scale,
                        settings.max_iterations as f64,
                        settings.incremental_steps as f64,
                        step.iterations as f64,
                        step.iterations as f64,
                        step.reductions as f64,
                        f64::from(step.converged)
                    ]
                );
                total[0] += step.iterations;
                total[1] += step.reductions;
                total[2] += usize::from(step.converged);
                let (p, r) = &states[i + 1];
                let vectors = [
                    loads[i][0],
                    loads[i][1],
                    p[0],
                    p.get(1).copied().unwrap_or(Vec3::ZERO),
                    r.first().copied().unwrap_or(Vec3::ZERO),
                ];
                for (v, expected) in vectors.iter().zip(row[10..].as_chunks::<3>().0) {
                    let error = (*v - Vec3::new(expected[0], expected[1], expected[2])).norm();
                    peak = peak.max(error);
                    assert!(
                        error < 1e-11,
                        "{tied} method {id} increment {i} {v:?} vs {expected:?}"
                    );
                }
            }
            for (i, p) in report.positions.iter().enumerate() {
                let node = mesh.node(i + 3).unwrap();
                assert_eq!(node.position, *p);
                assert_eq!(node.velocity, Vec3::ZERO);
                assert_eq!(node.load, loads.last().unwrap()[i]);
            }
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(total, [210, 32, 24]);
    eprintln!("peak {peak:e}");
}

#[test]
fn callback_or_solver_failure_rolls_back_all_prior_increments() {
    let mut mesh = setup(true);
    mesh.set_velocity(3, Vec3::X).unwrap();
    let before = mesh.clone();
    let error = AnalysisError::Solve(LinearError::NoConvergence);
    let settings = IncrementalSettings::default();
    let result = mesh.do_incremental_static(settings, &[[3, 4]], |scale, i, _, _| {
        if i == 3 {
            return Err(error);
        }
        Ok(vec![(3, Vec3::X * scale)])
    });
    assert_eq!(result, Err(error));
    for invalid in [
        IncrementalSettings {
            incremental_steps: 0,
            ..settings
        },
        IncrementalSettings {
            max_iterations: usize::MAX,
            ..settings
        },
        IncrementalSettings {
            damping: f64::NAN,
            ..settings
        },
        IncrementalSettings {
            growth_tolerance: 0.,
            ..settings
        },
    ] {
        assert!(mesh
            .do_incremental_static(invalid, &[[3, 4]], |_, _, _, _| panic!(
                "invalid settings invoked callback"
            ))
            .is_err());
    }
    for bad in [
        vec![(8, Vec3::ZERO)],
        vec![(3, Vec3::ZERO); 2],
        vec![(3, Vec3::new(f64::NAN, 1., 0.))],
    ] {
        assert!(mesh
            .do_incremental_static(settings, &[[3, 4]], |_, _, _, _| Ok(bad.clone()))
            .is_err());
    }
    assert!(mesh
        .do_incremental_static(settings, &[], |_, _, _, _| Ok(Vec::new()))
        .is_err());
    for i in 0..5 {
        let a = mesh.node(i).unwrap();
        let b = before.node(i).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}
