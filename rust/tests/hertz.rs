//! Sequential smooth contact, adapted from utest_SMC_cor_normal.cpp.
use chrono_rs::{
    math::Vec3,
    physics::{Body, Nsc, System},
};

fn impact(restitution: f64, dt: f64) -> f64 {
    let mut world = System::new(Vec3::ZERO);
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_hertz(true));
    for sign in [1., -1.] {
        let mut ball = Body::new(1., Vec3::Y * (sign * 0.625)).unwrap();
        ball.velocity = Vec3::Y * -sign;
        ball.radius = 0.5;
        ball.material.restitution = Some(restitution);
        ball.material.friction = Some(0.3);
        world.add_body(ball);
    }
    while world.time() < 0.5 {
        world.step(dt).unwrap();
    }
    let a = world.body(0).unwrap();
    let b = world.body(1).unwrap();
    assert_eq!(a.velocity, -b.velocity);
    assert_eq!(a.position, -b.position);
    a.velocity.y
}

#[test]
fn normal_restitution() {
    // The unilateral force cuts off tensile damping during unloading.
    // Check the resulting speed, not equality with the damping input.
    for (e, expected) in [
        (0., 0.1357034345),
        (0.25, 0.3605211005),
        (0.5, 0.5501424011),
        (0.75, 0.7625974002),
        (1., 0.9999999787),
    ] {
        let speed = impact(e, 3e-5);
        let fine = impact(e, 1.5e-5);
        assert!((speed - expected).abs() < 1e-9, "{e}: {speed}");
        assert!((speed - fine).abs() < 2e-4, "{e}: {speed} vs {fine}");
    }
}

#[test]
fn contact_modes_are_mutually_exclusive() {
    // Choosing SMC makes the system a ChSystemSMC and choosing NSC a ChSystemNSC: each replaces the other.
    let mut world = System::default();
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    world.set_spring_damper();
    assert!(!world.hertz());
    assert!(world.nsc().is_none() && world.smc().is_none());
    assert!(world.set_nsc(Some(Nsc::default())));
    assert!(world.set_hertz(true));
    assert!(world.hertz());
    assert!(world.nsc().is_none());
    assert!(world.set_smc_force_law(Some(chrono_rs::physics::PhysicalSmcLaw::Hooke)));
    assert!(world.set_nsc(Some(Nsc::default())));
    assert!(!world.hertz());
    assert!(world.smc().is_none() && world.smc_force_law().is_none());
    // Invalid settings leave the active law.
    assert!(!world.set_smc(Some(chrono_rs::physics::Smc {
        slip_threshold: -1.,
        ..Default::default()
    })));
    assert!(world.nsc().is_some());
    assert!(world.set_hertz(false));
    assert!(world.nsc().is_some());
    world.set_spring_damper();
    assert!(world.nsc().is_none() && world.smc().is_none());
}
