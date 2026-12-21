//! Automatic ChStaticNonLinearRheonomicAnalysis. The C++ PrescribedRate
//! subclass provides only Ct. Chrono computes every rate and reaction.
#[path = "common/static_mesh.rs"]
mod static_mesh;

use chrono_rs::{
    math::Vec3,
    tetra::Rayleigh,
    truss::{RheonomicSettings, StaticTolerance},
};
use static_mesh::setup;

#[test]
fn automatic_motion_and_final_reaction_corrections() {
    let mut rows = include_str!("automatic-static.csv").lines();
    let mut peak = [0f64; 4];
    for model in 0..4 {
        for limit in [1, 2, 5, 9, 20] {
            let mut mesh = setup(true);
            if model != 0 {
                mesh.add_tetra([0, 1, 2, 4], 8., 240., 0.25).unwrap();
            }
            if model == 2 {
                for i in 0..2 {
                    mesh.set_tetra_damping(
                        i,
                        Rayleigh {
                            alpha: 0.3,
                            beta: 0.015,
                        },
                    )
                    .unwrap();
                }
            }
            mesh.set_velocity(3, Vec3::X).unwrap();
            mesh.set_velocity(4, Vec3::Y).unwrap();
            mesh.set_load(3, Vec3::new(1., -1., 0.25)).unwrap();
            mesh.set_load(4, Vec3::new(0.5, 1., -0.25)).unwrap();
            let ct = if model == 3 {
                Vec3::ZERO
            } else {
                Vec3::new(0.4, -0.15, 0.2)
            };
            let settings = RheonomicSettings {
                max_iterations: limit,
                tolerance: if limit == 20 {
                    StaticTolerance::Residual(1e-9)
                } else {
                    StaticTolerance::default()
                },
            };
            let r = mesh
                .do_automatic_rheonomic(settings, &[[3, 4]], &[ct])
                .unwrap();
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            let total = (r.position_solves + r.velocity_solves) as f64;
            assert_eq!(r.velocity_solves, limit + 4);
            assert_eq!(row.len(), 29);
            assert_eq!(
                row[..8],
                [
                    model as f64,
                    limit as f64,
                    total,
                    total,
                    f64::from(r.converged),
                    ct.x,
                    ct.y,
                    ct.z
                ]
            );
            assert_eq!(r.positions.len(), 2);
            assert_eq!(r.motion.len(), 2);
            assert_eq!(r.reactions.len(), 1);
            assert!((r.motion[0].velocity - r.motion[1].velocity + ct).norm() < 1e-12);
            for i in 0..2 {
                let node = mesh.node(i + 3).unwrap();
                assert_eq!(node.position, r.positions[i]);
                assert_eq!(node.velocity, r.motion[i].velocity);
            }
            assert_eq!(
                r.motion[0].acceleration.norm() > 1e-3,
                matches!(model, 1 | 2)
            );
            let values = [
                r.positions[0],
                r.positions[1],
                r.motion[0].velocity,
                r.motion[1].velocity,
                r.motion[0].acceleration,
                r.motion[1].acceleration,
                r.reactions[0],
            ];
            for (i, (value, &[x, y, z])) in
                values.iter().zip(row[8..].as_chunks::<3>().0).enumerate()
            {
                let diff = (*value - Vec3::new(x, y, z)).norm();
                peak[i / 2] = peak[i / 2].max(diff);
                assert!(
                    diff < if i < 4 { 1e-11 } else { 1e-10 },
                    "model {model} limit {limit} index {i} {value:?} vs {x},{y},{z} diff {diff}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
    eprintln!("peak q/v/a/l {peak:?}");
}

#[test]
fn invalid_derivatives_and_singular_tangents_are_atomic() {
    let mut mesh = setup(true);
    mesh.set_velocity(3, Vec3::X).unwrap();
    let before = mesh.clone();
    for ct in [
        vec![],
        vec![Vec3::ZERO; 2],
        vec![Vec3::new(0., 0., f64::NAN)],
    ] {
        assert!(mesh
            .do_automatic_rheonomic(RheonomicSettings::default(), &[[3, 4]], &ct)
            .is_err());
    }
    assert!(mesh
        .do_automatic_rheonomic(RheonomicSettings::default(), &[], &[])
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
