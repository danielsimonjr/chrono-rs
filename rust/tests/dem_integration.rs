//! Independent kinematic checks of the four updates in ChDemSMC.cuh.
use chrono_rs::{
    dem::{Dem, Error, Friction, Integrator},
    math::Vec3,
};

fn bed(gravity: Vec3) -> Dem {
    Dem::new(
        1.,
        2.,
        200.,
        0.,
        gravity,
        Vec3::new(-20., -20., 0.),
        Vec3::new(20., 20., 20.),
    )
    .unwrap()
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-12,
        "{actual:?} != {expected:?}"
    );
}

const LAW: Friction = Friction {
    coefficient: 1.,
    stiffness: 200.,
    damping: 0.,
};

#[test]
fn one_contact_then_free_motion_uses_previous_acceleration_only_for_chung() {
    let dt = 0.02;
    let x = Vec3::Z * 0.75;
    let v = Vec3::new(1., 0., 25.);
    // One floor impulse. Half Hertz factor, 0.25 m overlap, 1 m/s slip.
    let force = Vec3::new(-2., 0., 25.);
    let a = force / 2.;
    let alpha = 1.5 * Vec3::Y / 0.8;
    for (method, position_factor, velocity_factor) in [
        (Integrator::CenteredDifference, 1., 1.),
        (Integrator::ForwardEuler, 0., 1.),
        (Integrator::ExtendedTaylor, 0.5, 1.),
        (Integrator::Chung, 28. / 27., 1.5),
    ] {
        let mut d = bed(Vec3::ZERO);
        d.set_integrator(method);
        assert!(d.set_friction(LAW));
        let i = d.add_particle(x, v).unwrap();
        d.step(dt).unwrap();
        let p = d.particle(i).unwrap();
        near(p.position, x + dt * v + position_factor * dt * dt * a);
        near(p.velocity, v + velocity_factor * dt * a);
        near(d.angular_velocity(i).unwrap(), velocity_factor * dt * alpha);
        near(d.wall_forces()[4], -force);

        // The particle has separated. A zero torque must still apply the
        // previous angular acceleration correction for one Chung step.
        let mut restored = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
        assert_eq!(restored.integrator(), method);
        restored.set_integrator(method);
        d.step(dt).unwrap();
        restored.step(dt).unwrap();
        assert_eq!(restored.checkpoint(), d.checkpoint());
        assert_eq!(d.wall_forces(), &[Vec3::ZERO; 6]);
        let p = d.particle(i).unwrap();
        near(p.velocity, v + dt * a);
        near(d.angular_velocity(i).unwrap(), dt * alpha);
        let factor = if method == Integrator::Chung {
            2.
        } else {
            1. + position_factor
        };
        near(p.position, x + 2. * dt * v + factor * dt * dt * a);
        d.step(dt).unwrap();
        near(d.angular_velocity(i).unwrap(), dt * alpha);
    }
}

#[test]
fn switching_schemes_and_adding_or_releasing_particles_starts_fresh_history() {
    let g = -4. * Vec3::Z;
    let mut d = bed(g);
    let dt = 0.01;
    let first = d.add_particle(10. * Vec3::Z, Vec3::ZERO).unwrap();
    let baseline = d.checkpoint().unwrap();
    assert_eq!(d.integrator(), Integrator::CenteredDifference);
    d.set_integrator(Integrator::Chung);
    d.set_integrator(Integrator::CenteredDifference);
    assert_eq!(d.checkpoint().unwrap(), baseline);
    d.set_integrator(Integrator::Chung);
    d.step(dt).unwrap();
    let second = d.add_particle(5. * Vec3::Z, Vec3::ZERO).unwrap();
    d.step(dt).unwrap();
    near(d.particle(first).unwrap().velocity, g * (2.5 * dt));
    near(d.particle(second).unwrap().velocity, g * (1.5 * dt));
    let saved = *d.particle(first).unwrap();
    assert!(d.set_fixed(first, true));
    d.step(dt).unwrap();
    assert_eq!(d.particle(first), Some(&saved));
    assert!(d.set_fixed(first, false));
    d.step(dt).unwrap();
    near(
        d.particle(first).unwrap().velocity,
        saved.velocity + g * (1.5 * dt),
    );
    near(d.particle(second).unwrap().velocity, g * (3.5 * dt));
    d.set_integrator(Integrator::ExtendedTaylor);
    d.step(dt).unwrap();
    near(d.particle(second).unwrap().velocity, g * (4.5 * dt));
    d.set_integrator(Integrator::Chung);
    d.step(dt).unwrap();
    near(d.particle(second).unwrap().velocity, g * (6. * dt));
}

#[test]
fn fixed_surface_drives_slip_in_both_particle_orders() {
    for fixed in [0, 1] {
        let mut d = bed(Vec3::ZERO);
        assert!(d.set_multi_step_friction(LAW));
        for i in 0..2 {
            if i == fixed {
                d.add_particle(4. * Vec3::Z, Vec3::Y).unwrap();
            } else {
                d.add_particle(4. * Vec3::Z + 1.75 * Vec3::X, Vec3::ZERO)
                    .unwrap();
            }
        }
        let mobile = 1 - fixed;
        assert!(d.set_angular_velocity(fixed, 2. * Vec3::Z));
        assert!(d.set_fixed(fixed, true));
        let locked = *d.particle(fixed).unwrap();
        let saved = d.checkpoint().unwrap();
        assert!(!d.set_fixed(2, true));
        assert_eq!(d.is_fixed(2), None);
        assert_eq!(d.checkpoint().unwrap(), saved);
        d.step(0.01).unwrap();
        assert_eq!(d.particle(fixed), Some(&locked));
        near(d.angular_velocity(fixed).unwrap(), 2. * Vec3::Z);
        // Spin contributes 2 * 0.875 m/s to the moving contact surface.
        near(
            d.particle(mobile).unwrap().velocity,
            Vec3::new(25., 2.75, 0.) * 0.005,
        );
        near(
            d.angular_velocity(mobile).unwrap(),
            Vec3::Z * (-0.875 * 2.75 * 0.01 / 0.8),
        );
        assert!(d.set_fixed(mobile, true));
        let bytes = d.checkpoint().unwrap();
        let mut replay = Dem::from_checkpoint(&bytes).unwrap();
        replay.step(0.01).unwrap();
        assert_eq!(d.particles(), replay.particles());
        assert_eq!(replay.is_fixed(mobile), Some(true));
    }
}

#[test]
fn fixed_wall_contact_survives_failed_step_and_replay() {
    let mut d = bed(-10. * Vec3::Z);
    d.set_integrator(Integrator::Chung);
    assert!(d.set_multi_step_friction(LAW));
    let fixed = d.add_particle(0.75 * Vec3::Z, Vec3::X).unwrap();
    assert!(d.set_fixed(fixed, true));
    d.add_particle(4. * Vec3::Z, Vec3::ZERO).unwrap();
    d.step(0.01).unwrap();
    near(d.wall_forces()[4], Vec3::new(1., 0., -25.));
    let bytes = d.checkpoint().unwrap();
    let mut control = Dem::from_checkpoint(&bytes).unwrap();
    // Overflow in the mobile particle must not publish a new reaction or
    // spring history at the fixed sphere processed first.
    assert_eq!(d.step(1e154), Err(Error::NonFinite));
    assert_eq!(d.checkpoint().unwrap(), bytes);
    d.step(0.01).unwrap();
    control.step(0.01).unwrap();
    assert_eq!(d.checkpoint(), control.checkpoint());
    near(d.wall_forces()[4], Vec3::new(2., 0., -25.));
}
