//! Spinning triangle stack from src/tests/rust/pjacobi-stack.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    solver::PJacobi,
    surface::TriangleMesh,
};

const DT: f64 = 1. / 256.;
const IMPACT: usize = 22;

fn stack() -> System {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::PJacobi;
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
    let mut world = stack();
    let mut restarted = None;
    let lines = include_str!("pjacobi-stack.csv").lines().skip(1);
    assert_eq!(lines.clone().count(), 64);
    for (step, line) in lines.enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 49);
        assert_eq!(row[0], step as f64);
        if step == IMPACT {
            // Both interfaces already have allocated slots in free flight.
            let saved = world.checkpoint().unwrap();
            let replay = System::from_checkpoint(&saved).unwrap();
            assert_eq!(replay.joint_solver, Solver::PJacobi);
            assert_eq!(replay.jacobi_settings(), PJacobi::default());
            assert_eq!(replay.mesh_contact_mode, MeshContactMode::Scalar);
            assert!(replay.jacobi_solve_stats().is_none());
            assert_eq!(replay.checkpoint().unwrap(), saved);
            restarted = Some(replay);
        }
        let before = [1, 2].map(|id| {
            let body = world.body(id).unwrap();
            (body.velocity, body.angular_velocity)
        });
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        if step == IMPACT {
            let pairs: Vec<_> = hits.iter().map(|h| (h.a, h.b)).collect();
            assert_eq!(pairs, [(2, 1), (2, 1), (2, 1), (1, 0), (1, 0), (1, 0)]);
        } else if step == IMPACT + 1 {
            assert_eq!(hits.len(), 2);
        } else {
            assert!(hits.is_empty());
        }
        world.step(DT).unwrap();
        let stats = world.jacobi_solve_stats().unwrap();
        let loads = [0, 1, 2].map(|id| world.contact_load(id).unwrap());
        if let Some(replay) = &mut restarted {
            replay.step(DT).unwrap();
            assert_eq!(replay.checkpoint().unwrap(), world.checkpoint().unwrap());
            assert_eq!(replay.jacobi_solve_stats(), Some(stats));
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
        assert_eq!(stats.iterations, 50);
        assert_eq!(stats.iterations as f64, row[2]);
        // Even the two contacts remaining during separation carry no load.
        if step != IMPACT {
            assert_eq!((stats.max_violation, stats.max_delta), (0., 0.));
            assert!(loads
                .iter()
                .all(|load| load.force == Vec3::ZERO && load.torque == Vec3::ZERO));
        }
        check(3, stats.max_violation);
        check(4, stats.max_delta);
        for (index, (velocity, spin)) in before.into_iter().enumerate() {
            let body = world.body(index + 1).unwrap();
            let base = 5 + index * 13;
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
            vector(31 + id * 6, load.force);
            vector(34 + id * 6, load.torque);
        }
    }
}
