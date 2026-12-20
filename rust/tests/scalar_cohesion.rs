//! Scalar Bullet contacts from src/tests/rust/nsc-cohesion.sh.
//! Each row starts from rest in rotation and advances one independent step.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{Body, ContactResistance, MeshContactMode, Nsc, System},
};

#[test]
fn cohesive_sphere_against_box() {
    let mut cases = 0;
    for row in include_str!("scalar-cohesion.csv").lines().skip(1) {
        let (case, numbers) = row.split_once(',').unwrap();
        let values: [f64; 21] = numbers
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect::<Vec<_>>()
            .try_into()
            .unwrap();
        let [dt, friction, cohesion, speed, slip, contacts, combined, rhs, jz, fz, jx, vz, vx, wy, iterations, residual, converged, depth, envelope, rolling, spinning] =
            values;
        cases += 1;
        assert_eq!(rhs, 0.);
        let mut world = System::new(Vec3::ZERO);
        world.mesh_contact_mode = MeshContactMode::Scalar;
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc {
            friction,
            restitution: 0.,
            recovery: 0.,
            max_recovery_speed: 0.,
            ..Nsc::default()
        })));
        let mut floor = Body::cuboid(1., -0.125 * Vec3::Z, Vec3::new(4., 4., 0.25)).unwrap();
        floor.fixed = true;
        floor.collision_envelope = envelope;
        floor.mesh_box_margin = f64::from(0.01_f32);
        if case != "one-sided" {
            floor.cohesion_impulse = 2. * cohesion;
        }
        floor.resistance = ContactResistance { rolling, spinning };
        let mut ball = Body::new(2., (0.5 - depth) * Vec3::Z).unwrap();
        ball.inertia = Vec3::new(0.2, 0.2, 0.2);
        ball.radius = 0.5;
        ball.collision_envelope = envelope;
        ball.velocity = Vec3::new(slip, 0., speed);
        ball.resistance = floor.resistance;
        ball.cohesion_impulse = cohesion;
        assert_eq!(
            combined,
            contacts * f64::from(floor.cohesion_impulse.min(cohesion) as f32)
        );
        let base = world.add_body(floor);
        let id = world.add_body(ball);
        let before = world.checkpoint().unwrap();
        let mut replay = System::from_checkpoint(&before).unwrap();
        assert!(before == replay.checkpoint().unwrap());
        assert_eq!(world.contacts().unwrap().len() as f64, contacts, "{row}");
        world.step(dt).unwrap();
        replay.step(dt).unwrap();
        assert!(
            world.checkpoint().unwrap() == replay.checkpoint().unwrap(),
            "{row}"
        );

        let body = world.body(id).unwrap();
        let force = world.contact_load(id).unwrap().force;
        assert_eq!(force, -world.contact_load(base).unwrap().force, "{row}");
        assert_eq!(force.z, fz, "{row}");
        assert_eq!(dt * force.x, jx, "{row}");
        // Chrono reports the unscaled multiplier Jz and the scaled reaction Fz.
        assert!((dt * force.z - jz).abs() < 1e-14, "{row}");
        assert_eq!(body.velocity, Vec3::new(vx, 0., vz), "{row}");
        assert_eq!(body.angular_velocity, wy * Vec3::Y, "{row}");
        let stats = world.contact_solve_stats().unwrap();
        // The C++ recorder writes zero for an empty descriptor. BB counts
        // the free-flight iteration even when no constraints are assembled.
        assert_eq!(stats.iterations as f64, iterations.max(1.), "{row}");
        assert_eq!(stats.converged, converged == 1., "{row}");
        assert!((stats.relative_residual - residual).abs() < 1e-14, "{row}");
    }
    assert_eq!(cases, 166);
}
