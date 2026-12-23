//! Exercise material composition and collision families through the full
//! contact pipeline, including multiple different pairs in one solve.

use chrono_rs::{
    math::Vec3,
    physics::{Body, Material, Nsc, System},
};

fn floor() -> Body {
    let mut body = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(4., 10., 1.)).unwrap();
    body.fixed = true;
    body
}

fn ball(y: f64) -> Body {
    let mut body = Body::new(1., Vec3::new(0., y, 0.49)).unwrap();
    body.radius = 0.5;
    body.velocity = -2. * Vec3::Z;
    body
}

fn near(value: Vec3, expected: Vec3) {
    assert!(
        (value - expected).norm() < 1e-8,
        "{value:?} vs {expected:?}"
    );
}

#[test]
fn simultaneous_impacts_mix_friction_and_restitution_per_pair() {
    let mut world = System::default();
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.35,
        restitution: 0.45,
        recovery: 0.,
        ..Nsc::default()
    })));
    let mut base = floor();
    base.material.friction = Some(0.55);
    base.material.restitution = Some(0.75);
    world.add_body(base);
    // (sphere friction, sphere restitution, effective friction, effective restitution)
    // Include overrides both above and below the world and floor coefficients.
    let cases = [
        (Some(0.), Some(0.2), 0., 0.2),
        (Some(0.1), None, 0.1, 0.45),
        (None, Some(0.), 0.35, 0.),
        (Some(0.8), Some(0.9), 0.55, 0.75),
    ];
    for (i, (friction, restitution, _, _)) in cases.iter().copied().enumerate() {
        let mut b = ball(2. * i as f64 - 3.);
        b.material.friction = friction;
        b.material.restitution = restitution;
        b.velocity.x = 10.; // All impacts slide, saturating the Coulomb disk.
        world.add_body(b);
    }
    world.step(0.001).unwrap();
    for (i, (_, _, mu, e)) in cases.into_iter().enumerate() {
        let normal_impulse = 2. * (1. + e);
        near(
            world.body(i + 1).unwrap().velocity,
            Vec3::new(10. - mu * normal_impulse, 0., 2. * e),
        );
    }
}

#[test]
fn penalty_contact_averages_each_coefficient_after_fallback() {
    let mut world = System::default();
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    world.contact_stiffness = 1000.;
    world.contact_damping = 4.;
    // World friction is zero. Explicit overrides on both bodies still apply.
    assert!(world.set_friction(0., 0.5));
    let mut base = floor();
    base.material.stiffness = Some(3000.);
    base.material.friction = Some(0.6);
    let mut b = ball(0.);
    b.material.damping = Some(8.);
    b.material.friction = Some(0.2);
    b.velocity.x = 1.;
    let id = world.add_body(b);
    world.add_body(base);
    let dt = 0.001;
    world.step(dt).unwrap();

    let normal = 0.01 * (3000. + 1000.) / 2. + 2. * (4. + 8.) / 2.;
    let friction = 0.2 * normal * 2_f64.tanh();
    near(
        world.body(id).unwrap().velocity,
        Vec3::new(1. - dt * friction, 0., -2. + dt * normal),
    );
}

#[test]
fn either_family_can_suppress_contact_in_both_models() {
    for nsc in [false, true] {
        for swapped in [false, true] {
            let mut world = System::default();
            world.set_spring_damper();
            world.joint_solver = chrono_rs::joints::Solver::Psor;
            if nsc {
                assert!(world.set_nsc(Some(Nsc {
                    recovery: 0.,
                    friction: 0.5,
                    restitution: 0.,
                    ..Nsc::default()
                })));
            }
            let mut base = floor();
            let mut projectile = ball(0.);
            base.family = 3;
            projectile.family = 15;
            let (base_id, ball_id) = if swapped {
                let b = world.add_body(projectile);
                (world.add_body(base), b)
            } else {
                (world.add_body(base), world.add_body(projectile))
            };
            // Change masks in place across steps to catch stale candidate pairs.
            // Each side initially accepts only its own family.
            for (floor_mask, ball_mask) in [(1 << 3, 1 << 15), (1 << 15, 1 << 15), (1 << 3, 1 << 3)]
            {
                world.body_mut(base_id).unwrap().mask = floor_mask;
                world.body_mut(ball_id).unwrap().mask = ball_mask;
                world.step(0.001).unwrap();
                near(world.body(ball_id).unwrap().velocity, -2. * Vec3::Z);
            }
            world.body_mut(base_id).unwrap().mask = 1 << 15;
            world.body_mut(ball_id).unwrap().mask = 1 << 3;
            world.step(0.001).unwrap();
            let expected_z = if nsc {
                0.
            } else {
                // Penetration increased by 0.006 m during the three excluded steps.
                -2. + 0.001 * (0.016 * world.contact_stiffness + 2. * world.contact_damping)
            };
            near(world.body(ball_id).unwrap().velocity, expected_z * Vec3::Z);
        }
    }
}

#[test]
fn invalid_overrides_or_family_do_not_advance_time_or_consume_loads() {
    let mut world = System::default();
    world.set_spring_damper();
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut body = ball(0.);
    assert_eq!(body.material, Material::default());
    assert_eq!((body.family, body.mask), (0, u16::MAX));
    body.apply_force(Vec3::X);
    body.family = 16;
    let id = world.add_body(body);
    assert!(world.step(0.1).is_err());
    world.body_mut(id).unwrap().family = 0;
    for bad in [
        Material {
            friction: Some(-1.),
            ..Material::default()
        },
        Material {
            restitution: Some(1.1),
            ..Material::default()
        },
        Material {
            stiffness: Some(f64::INFINITY),
            ..Material::default()
        },
        Material {
            damping: Some(f64::NAN),
            ..Material::default()
        },
    ] {
        assert!(!bad.valid());
        world.body_mut(id).unwrap().material = bad;
        assert!(world.step(0.1).is_err());
        assert_eq!(world.time(), 0.);
    }
    world.body_mut(id).unwrap().material = Material::default();
    world.step(0.1).unwrap();
    near(world.body(id).unwrap().velocity, Vec3::new(0.1, 0., -2.));
}
