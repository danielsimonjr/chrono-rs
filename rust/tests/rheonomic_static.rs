//! ChStaticNonLinearRheonomicAnalysis callback and end states.
//! Regenerate with static-analysis.sh BUILD OUT --rheonomic.
#[path = "common/static_mesh.rs"]
mod static_mesh;
use chrono_rs::{
    linear::LinearError,
    math::Vec3,
    tetra::Rayleigh,
    truss::{AnalysisError, NodeMotion, RheonomicSettings, StaticTolerance},
};
use static_mesh::setup;

fn fields(p: &[Vec3], rates: &[NodeMotion], r: &[Vec3]) -> [Vec3; 7] {
    let second = rates.get(1).copied().unwrap_or_default();
    [
        p[0],
        p.get(1).copied().unwrap_or(Vec3::ZERO),
        rates[0].velocity,
        second.velocity,
        rates[0].acceleration,
        second.acceleration,
        r.first().copied().unwrap_or(Vec3::ZERO),
    ]
}

#[test]
fn prescribed_rotations_and_convergence() {
    let mut rows = include_str!("rheonomic-static.csv").lines();
    let mut peak = 0f64;
    let mut totals = [0; 3];
    for tied in [false, true] {
        let links: &[[usize; 2]] = if tied { &[[3, 4]] } else { &[] };
        for (id, limit) in [10, 20, 35, 2, 20, 20, 20].into_iter().enumerate() {
            let mut mesh = setup(tied);
            let omega = if id == 6 {
                0.
            } else if id < 2 {
                0.5
            } else {
                1.2
            };
            if id == 6 {
                mesh.set_position(3, Vec3::Z).unwrap();
                if tied {
                    mesh.set_position(4, Vec3::Z).unwrap();
                }
            } else {
                mesh.set_load(3, Vec3::new(1., -1., 0.25)).unwrap();
                if tied {
                    mesh.set_load(4, Vec3::new(0.5, 1., -0.25)).unwrap();
                }
            }
            if id == 5 {
                mesh.set_tetra_damping(
                    0,
                    Rayleigh {
                        alpha: 0.3,
                        beta: 0.015,
                    },
                )
                .unwrap();
            }
            mesh.set_velocity(3, Vec3::X).unwrap();
            let mut history = Vec::new();
            let spin = |i: usize, positions: &[Vec3], reactions: &[Vec3]| {
                assert_eq!(i, history.len());
                let rates: Vec<_> = positions
                    .iter()
                    .map(|p| NodeMotion {
                        velocity: Vec3::new(omega * p.z, 0., -omega * p.x),
                        acceleration: Vec3::new(-omega * omega * p.x, 0., -omega * omega * p.z),
                    })
                    .collect();
                history.push(fields(positions, &rates, reactions));
                Ok(rates)
            };
            let settings = RheonomicSettings {
                max_iterations: limit,
                tolerance: match id {
                    2 => StaticTolerance::Residual(1e-9),
                    4 => StaticTolerance::Correction {
                        relative: 1e-7,
                        absolute: 1e-10,
                    },
                    _ => StaticTolerance::default(),
                },
            };
            let result = if id == 0 {
                mesh.do_static_nonlinear_rheonomic(limit, links, spin)
            } else {
                mesh.do_rheonomic_static(settings, links, spin)
            }
            .unwrap();
            assert_eq!(result.calls, history.len());
            history.push(fields(&result.positions, &result.motion, &result.reactions));
            for (i, state) in history.iter().enumerate() {
                let r: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 30);
                let end = i == result.calls;
                let solves = if end { result.iterations } else { i };
                assert_eq!(
                    r[..9],
                    [
                        f64::from(tied),
                        id as f64,
                        i as f64,
                        f64::from(end),
                        limit as f64,
                        solves as f64,
                        solves as f64,
                        f64::from(end && result.converged),
                        omega
                    ]
                );
                for (v, &[x, y, z]) in state.iter().zip(r[9..].as_chunks::<3>().0) {
                    let error = (*v - Vec3::new(x, y, z)).norm();
                    peak = peak.max(error);
                    assert!(
                        error < 1e-10,
                        "{tied} case {id} index {i} {v:?} vs {x},{y},{z} diff {error}"
                    );
                }
            }
            for (i, m) in result.motion.iter().enumerate() {
                let node = mesh.node(i + 3).unwrap();
                assert_eq!(node.velocity, m.velocity);
                assert_eq!(node.position, result.positions[i]);
            }
            totals[0] += result.calls;
            totals[1] += result.iterations;
            totals[2] += usize::from(result.converged);
        }
    }
    assert_eq!(totals, [76, 74, 12]);
    assert!(rows.next().is_none());
    eprintln!("peak {peak:e}");
}

#[test]
fn rheonomic_errors_leave_the_original_state_intact() {
    let mut mesh = setup(true);
    mesh.set_velocity(3, Vec3::X).unwrap();
    let before = mesh.clone();
    let failure = AnalysisError::Solve(LinearError::NoConvergence);
    let links = &[[3, 4]];
    let result = mesh.do_static_nonlinear_rheonomic(10, links, |i, _, _| {
        if i == 3 {
            return Err(failure);
        }
        Ok(vec![NodeMotion::default(); 2])
    });
    assert_eq!(result, Err(failure));
    for rates in [
        vec![],
        vec![
            NodeMotion {
                velocity: Vec3::X,
                acceleration: Vec3::new(f64::INFINITY, 0., 0.)
            };
            2
        ],
    ] {
        assert!(mesh
            .do_rheonomic_static(RheonomicSettings::default(), links, |_, _, _| Ok(
                rates.clone()
            ))
            .is_err());
    }
    for i in 0..5 {
        let a = mesh.node(i).unwrap();
        let b = before.node(i).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}
