//! Normal compliance of a supported mass against the implicit spring law.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{Body, ContactCompliance, Nsc, System},
};

fn supported(solver: Solver) -> System {
    let mut world = System::new(-10. * Vec3::Z);
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.joint_solver = solver;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        recovery: 1.,
        ..Nsc::default()
    })));
    let mut base = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(4., 4., 1.)).unwrap();
    base.fixed = true;
    base.compliance.normal = 1. / 32768.;
    base.compliance.damping = 1. / 32.;
    let mut ball = Body::new(2., 0.499 * Vec3::Z).unwrap();
    ball.radius = 0.5;
    ball.compliance.normal = 3. / 32768.;
    ball.compliance.damping = 1. / 64.;
    world.add_body(base);
    world.add_body(ball);
    world
}

#[test]
fn compression_matches_implicit_spring_damper_and_static_deflection() {
    let dt = 0.001;
    let stiffness = 8192.;
    let damping = stiffness / 64.;
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        let mut world = supported(solver);
        let (mut z, mut v) = (0.499, 0.);
        for step in 0..500 {
            // m(v_new-v)/dt = -mg + k(R-z_new) - b*v_new
            v = (2. * v + dt * (stiffness * (0.5 - z) - 20.))
                / (2. + dt * (dt * stiffness + damping));
            z += dt * v;
            let reaction = stiffness * (0.5 - z) - damping * v;
            world.step(dt).unwrap();
            let ball = world.body(1).unwrap();
            assert!((ball.velocity.z - v).abs() < 1e-8, "{solver:?} step {step}");
            assert!((ball.position.z - z).abs() < 1e-9);
            assert!((world.contact_load(1).unwrap().force.z - reaction).abs() < 1e-6);
            assert!((world.contact_load(0).unwrap().force.z + reaction).abs() < 1e-6);
            if step == 125 {
                let bytes = world.checkpoint().unwrap();
                world = System::from_checkpoint(&bytes).unwrap();
                assert_eq!(world.checkpoint().unwrap(), bytes);
            }
        }
        assert!((0.5 - z - 20. / stiffness).abs() < 1e-9);
    }
}

#[test]
fn invalid_compliance_and_overflow_cannot_commit_a_trial() {
    for invalid in [-1., f64::NAN, f64::INFINITY, f64::MAX, f64::MIN_POSITIVE] {
        assert!(!ContactCompliance {
            normal: invalid,
            ..Default::default()
        }
        .valid());
    }
    let mut world = supported(Solver::Psor);
    for id in [0, 1] {
        world.body_mut(id).unwrap().compliance.normal = f32::MAX.into();
    }
    let before = world.checkpoint().unwrap();
    assert!(world.step(0.001).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
}
