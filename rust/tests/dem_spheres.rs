//! Boundary spheres exchange forces with grains one step out of phase.
use chrono_rs::{
    dem::{restitution_beta, Dem, Error, Friction, Integrator, Material, Sphere},
    math::Vec3,
};

const BALL: Sphere = Sphere {
    center: Vec3::ZERO,
    radius: 3.,
    mass: 6.,
    velocity: Vec3::ZERO,
    angular_velocity: Vec3::ZERO,
    outward: false,
    fixed: false,
};

fn bed(gravity: Vec3) -> Dem {
    Dem::new(
        1.,
        2.,
        200.,
        4.,
        gravity,
        Vec3::new(-20., -20., -20.),
        Vec3::new(20., 20., 20.),
    )
    .unwrap()
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-11, "{a:?} != {b:?}");
}

fn friction(d: &mut Dem) {
    assert!(d.set_multi_step_friction(Friction {
        coefficient: 1.,
        stiffness: 200.,
        damping: 0.
    }));
}

#[test]
fn gravity_and_previous_reaction_advance_before_contact_for_all_grain_methods() {
    for method in [
        Integrator::CenteredDifference,
        Integrator::ForwardEuler,
        Integrator::ExtendedTaylor,
        Integrator::Chung,
    ] {
        let dt = 0.01;
        let mut d = bed(10. * Vec3::X);
        d.set_integrator(method);
        let ball = d.add_sphere(BALL).unwrap();
        let id = d.add_particle(Vec3::X * 3.501, Vec3::X * 0.1).unwrap();
        d.set_fixed(id, true);
        d.step(dt).unwrap();
        near(d.spheres()[ball].center, Vec3::X * 0.001);
        near(d.spheres()[ball].velocity, Vec3::X * 0.1);
        near(d.sphere_forces()[ball], -50. * Vec3::X);
        let mut restored = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
        d.step(dt).unwrap();
        restored.step(dt).unwrap();
        let speed = 0.1 + dt * (10. - 50. / 6.);
        near(d.spheres()[ball].velocity, Vec3::X * speed);
        near(d.spheres()[ball].center, Vec3::X * (0.001 + dt * speed));
        assert_eq!(d.checkpoint(), restored.checkpoint());
    }
}

#[test]
fn fixed_boundaries_reverse_only_the_spring_and_use_relative_velocity() {
    let material = |young| Material {
        young,
        poisson: 0.,
        restitution: (-std::f64::consts::PI).exp(),
    };
    for materials in [true, false] {
        for outward in [true, false] {
            let mut d = bed(Vec3::ZERO);
            if materials {
                d.set_materials(material(200.), material(600.), 0.);
            }
            let ball = Sphere {
                velocity: -0.5 * Vec3::X,
                fixed: true,
                outward,
                ..BALL
            };
            d.add_sphere(ball).unwrap();
            d.add_particle(3.5 * Vec3::X, 0.5 * Vec3::X).unwrap();
            d.step(0.01).unwrap();
            // Combined Young's modulus 150 Pa, reduced mass 1.5 kg,
            // restitution beta = -1/sqrt(2) for a unit separating speed, as
            // the double formula gives it; the float lines of the C++ give
            // restitution_beta.
            let sn = 300. * 0.5_f64.sqrt();
            let beta = restitution_beta((-std::f64::consts::PI).exp(), true);
            let (spring, damper) = if materials {
                (sn / 3., (2.5 * sn).sqrt() * -beta * 2_f64.sqrt())
            } else {
                (50., 4.)
            };
            let force = if outward { -spring } else { spring };
            near(d.sphere_forces()[0], (damper - force) * Vec3::X);
            assert_eq!(d.spheres(), &[ball]);
        }
    }
}

#[test]
fn tangential_and_rolling_reactions_are_about_the_same_contact_point() {
    let mut d = bed(Vec3::ZERO);
    friction(&mut d);
    d.set_rolling_resistance(0., 0.1);
    d.add_sphere(Sphere {
        angular_velocity: 2. * Vec3::Z,
        ..BALL
    })
    .unwrap();
    d.add_particle(3.5 * Vec3::X, Vec3::ZERO).unwrap();
    d.set_angular_velocity(0, Vec3::Z);
    d.step(0.01).unwrap();
    // Contact arms split 3.5 m in a 1:3 ratio. Shear opposes
    // -0.875 - 2*2.625 m/s, while rolling applies opposite moments.
    let shear = 0.875 + 2. * 2.625;
    let rolling = 0.875 * 50. * 0.1;
    let reaction = -2.625 * shear - rolling;
    near(d.sphere_forces()[0], Vec3::new(-50., -shear, 0.));
    near(d.sphere_torques()[0], reaction * Vec3::Z);
    near(
        d.angular_velocity(0).unwrap(),
        Vec3::Z * (1. + 0.01 * (-0.875 * shear + rolling) / 0.8),
    );
    near(d.spheres()[0].angular_velocity, 2. * Vec3::Z);
    d.step(0.01).unwrap();
    near(
        d.spheres()[0].angular_velocity,
        Vec3::Z * (2. + 0.01 * reaction / 21.6),
    );
}

#[test]
fn simultaneous_contacts_conserve_linear_and_angular_momentum_including_pending_impulses() {
    let mut d = bed(Vec3::ZERO);
    friction(&mut d);
    d.set_rolling_resistance(0.02, 0.03);
    let dt = 0.001;
    d.add_sphere(Sphere {
        center: -3.5 * Vec3::X,
        velocity: Vec3::Y,
        ..BALL
    })
    .unwrap();
    d.add_sphere(Sphere {
        center: 3.25 * Vec3::X,
        angular_velocity: Vec3::Y,
        ..BALL
    })
    .unwrap();
    d.add_particle(Vec3::ZERO, 0.1 * Vec3::Z).unwrap();
    for _ in 0..200 {
        d.step(dt).unwrap();
        let p = d.particle(0).unwrap();
        let mut linear = p.velocity * 2.;
        let mut angular = p.position.cross(linear) + 0.8 * d.angular_velocity(0).unwrap();
        for (i, b) in d.spheres().iter().enumerate() {
            let momentum = b.mass * b.velocity + dt * d.sphere_forces()[i];
            linear += momentum;
            angular +=
                b.center.cross(momentum) + 21.6 * b.angular_velocity + dt * d.sphere_torques()[i];
        }
        near(linear, Vec3::new(0., 6., 0.2));
        near(angular, Vec3::new(0., 21.6, -21.));
    }
}

#[test]
fn invalid_and_overflowing_spheres_cannot_mutate_a_loaded_state() {
    let mut d = bed(Vec3::ZERO);
    friction(&mut d);
    for ball in [
        Sphere { radius: 0., ..BALL },
        Sphere { mass: -1., ..BALL },
        Sphere {
            velocity: Vec3::X * f64::INFINITY,
            ..BALL
        },
        Sphere {
            angular_velocity: Vec3::Z * f64::NAN,
            ..BALL
        },
    ] {
        assert_eq!(d.add_sphere(ball), None);
    }
    d.add_sphere(BALL).unwrap();
    d.add_sphere(Sphere {
        center: Vec3::Z * 10.,
        velocity: Vec3::Z * 10.,
        ..BALL
    })
    .unwrap();
    d.add_particle(3.5 * Vec3::X, Vec3::Y).unwrap();
    d.step(0.01).unwrap();
    assert_ne!(d.sphere_torques()[0], Vec3::ZERO);
    let saved = d.checkpoint().unwrap();
    assert_eq!(d.step(f64::MAX), Err(Error::NonFinite));
    assert_eq!(d.checkpoint().unwrap(), saved);
    let mut replay = Dem::from_checkpoint(&saved).unwrap();
    d.step(0.01).unwrap();
    replay.step(0.01).unwrap();
    assert_eq!(d.checkpoint(), replay.checkpoint());
}

#[test]
fn exact_coincidence_is_finite_and_inactive_spheres_move_without_grains() {
    let mut d = bed(Vec3::ZERO);
    d.add_sphere(Sphere {
        velocity: Vec3::X,
        ..BALL
    })
    .unwrap();
    d.add_sphere(Sphere {
        velocity: -Vec3::X,
        ..BALL
    })
    .unwrap();
    d.step(0.125).unwrap();
    near(d.spheres()[0].center, 0.125 * Vec3::X);
    near(d.spheres()[1].center, -0.125 * Vec3::X);
    assert_eq!(d.sphere_forces(), &[Vec3::ZERO; 2]);
    d.add_particle(0.25 * Vec3::X, Vec3::X).unwrap();
    d.step(0.125).unwrap();
    near(d.sphere_forces()[0], -Vec3::X * 800. * 2_f64.sqrt());
    assert_eq!(d.sphere_torques()[0], Vec3::ZERO);
}
