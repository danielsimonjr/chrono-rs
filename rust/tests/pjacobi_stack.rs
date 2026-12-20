//! Spinning triangle stack from src/tests/rust/pjacobi-stack.sh, including
//! its --apgd and --apgd-custom runs.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    solver::{Apgd, PJacobi},
    surface::TriangleMesh,
};

const DT: f64 = 1. / 256.;
const IMPACT: usize = 22;

fn stack(apgd: Option<Apgd>) -> System {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = if let Some(settings) = apgd {
        assert!(world.set_apgd_settings(settings));
        Solver::Apgd
    } else {
        Solver::PJacobi
    };
    world.mesh_contact_mode = MeshContactMode::Scalar;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.5,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    for (id, size) in [1., 0.5, 0.25].into_iter().enumerate() {
        let mut vertices = vec![
            Vec3::new(-size, -0.5 * size, 0.),
            Vec3::new(size, -0.5 * size, 0.),
            size * Vec3::Y,
        ];
        // Only the top triangle faces down.
        if id == 2 {
            vertices.swap(1, 2);
        }
        let triangle = TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap();
        let mass = if id == 0 { 1. } else { 2. };
        let mut body = Body::new(mass, (id as f64 * 0.09375) * Vec3::Z).unwrap();
        body.fixed = id == 0;
        body.inertia = Vec3::new(1., 1., 1.);
        body.mesh = Some(CollisionMesh::new(triangle).unwrap());
        body.mesh_sweep_radius = 1. / 32.;
        body.velocity = (-0.375 * id as f64) * Vec3::Z;
        body.angular_velocity = [0., 0.5, -0.5][id] * Vec3::Z;
        world.add_body(body);
    }
    world
}

#[test]
fn spinning_stack_matches_chrono_before_and_after_impact() {
    replay_fixture(include_str!("pjacobi-stack.csv"), None, &[6, 2]);
}

#[test]
fn apgd_stack_matches_chrono_with_default_settings() {
    replay_fixture(
        include_str!("apgd-stack.csv"),
        Some(Apgd::default()),
        &[6, 3, 3],
    );
}

#[test]
fn apgd_stack_matches_chrono_with_custom_settings() {
    let settings = Apgd {
        max_iterations: 20,
        tolerance: 1.5,
        warm_start: false,
    };
    replay_fixture(
        include_str!("apgd-stack-custom.csv"),
        Some(settings),
        &[6, 3, 6, 3, 3],
    );
}

fn replay_fixture(csv: &str, apgd: Option<Apgd>, contact_counts: &[usize]) {
    let mut world = stack(apgd);
    let mut restarted = Vec::new();
    // Only projected Jacobi records a maximum change in the multipliers.
    let state_start = if apgd.is_some() { 4 } else { 5 };
    let loads_start = state_start + 2 * 13;
    let lines = csv.lines().skip(1);
    assert_eq!(lines.clone().count(), 64);
    for (step, line) in lines.enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), loads_start + 3 * 6);
        assert_eq!(row[0], step as f64);
        if step == IMPACT || step == IMPACT + 1 {
            // Resume both a free-flight state and the state after the first
            // simultaneous impact. Neither snapshot carries solver diagnostics.
            let saved = world.checkpoint().unwrap();
            let replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.joint_solver, world.joint_solver);
            assert_eq!(replay.jacobi_settings(), PJacobi::default());
            assert_eq!(replay.apgd_settings(), apgd.unwrap_or_default());
            assert_eq!(replay.mesh_contact_mode, MeshContactMode::Scalar);
            assert!(replay.jacobi_solve_stats().is_none());
            assert!(replay.apgd_solve_stats().is_none());
            assert_eq!(replay.checkpoint().unwrap(), saved);
            restarted.push(replay);
        }
        let before = [1, 2].map(|id| {
            let body = world.body(id).unwrap();
            (body.velocity, body.angular_velocity)
        });
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let expected = step
            .checked_sub(IMPACT)
            .and_then(|index| contact_counts.get(index))
            .copied()
            .unwrap_or(0);
        assert_eq!(hits.len(), expected, "step {step}");
        if step == IMPACT {
            let pairs: Vec<_> = hits.iter().map(|h| (h.a, h.b)).collect();
            assert_eq!(pairs, [(2, 1), (2, 1), (2, 1), (1, 0), (1, 0), (1, 0)]);
        }
        let free_flight = hits.is_empty();
        world.step(DT).unwrap();
        let loads = [0, 1, 2].map(|id| world.contact_load(id).unwrap());
        for replay in &mut restarted {
            replay.step(DT).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
            assert_eq!(replay.jacobi_solve_stats(), world.jacobi_solve_stats());
            assert_eq!(replay.apgd_solve_stats(), world.apgd_solve_stats());
            assert_eq!([0, 1, 2].map(|id| replay.contact_load(id).unwrap()), loads);
        }

        let check = |column: usize, value: f64| {
            let expected = row[column];
            assert!(
                (value - expected).abs() < 1e-10,
                "step {step} field {column}, {value} vs {expected}"
            );
        };
        let vector = |offset, v: Vec3| {
            check(offset, v.x);
            check(offset + 1, v.y);
            check(offset + 2, v.z);
        };
        if let Some(settings) = apgd {
            assert!(world.jacobi_solve_stats().is_none());
            let stats = world.apgd_solve_stats().unwrap();
            assert_eq!(stats.iterations as f64, row[2], "step {step}");
            check(3, stats.residual);
            if free_flight {
                assert_eq!(
                    (stats.iterations, stats.residual, stats.converged),
                    (0, 0., true)
                );
            } else {
                assert_eq!(stats.converged, stats.residual < settings.tolerance);
                assert_eq!(stats.converged, stats.iterations < settings.max_iterations);
                if settings.tolerance > 0. {
                    // The custom solve exits on its first trial except on
                    // the second simultaneous impact, where it needs six.
                    assert_eq!(stats.iterations, if step == IMPACT + 2 { 5 } else { 0 });
                }
            }
        } else {
            assert!(world.apgd_solve_stats().is_none());
            let stats = world.jacobi_solve_stats().unwrap();
            assert_eq!(stats.iterations, 50);
            assert_eq!(stats.iterations as f64, row[2]);
            if step != IMPACT {
                assert_eq!((stats.max_violation, stats.max_delta), (0., 0.));
            }
            check(3, stats.max_violation);
            check(4, stats.max_delta);
        }
        if free_flight || (apgd.is_none() && step != IMPACT) {
            assert!(loads
                .iter()
                .all(|load| load.force == Vec3::ZERO && load.torque == Vec3::ZERO));
        }
        for (index, (velocity, spin)) in before.into_iter().enumerate() {
            let body = world.body(index + 1).unwrap();
            let base = state_start + index * 13;
            vector(base, body.position);
            let q = body.orientation;
            for (i, value) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
                check(base + 3 + i, value);
            }
            vector(base + 7, body.velocity);
            vector(base + 10, body.angular_velocity);
            // The movers have unit principal moments and no external loads.
            let load = loads[index + 1];
            assert!((body.mass() * (body.velocity - velocity) - DT * load.force).norm() < 1e-10);
            assert!((body.angular_velocity - spin - DT * load.torque).norm() < 1e-10);
        }
        assert!((loads[0].force + loads[1].force + loads[2].force).norm() < 1e-10);
        for (id, load) in loads.into_iter().enumerate() {
            vector(loads_start + id * 6, load.force);
            vector(loads_start + id * 6 + 3, load.torque);
        }
    }
}
