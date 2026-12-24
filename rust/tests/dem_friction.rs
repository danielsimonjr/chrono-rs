//! Single-step tangential contact on equal solid spheres, in SI units.
use chrono_rs::{
    dem::{Dem, Error, Friction},
    math::Vec3,
};

const DT: f64 = 0.01;
const MASS: f64 = 2.;
const INERTIA: f64 = 0.8; // 2/5 m r² with r = 1 m
const FRICTION: Friction = Friction {
    coefficient: 0.4,
    stiffness: 200.,
    damping: 4.,
};

fn system(normal_damping: f64) -> Dem {
    let mut dem = Dem::new(
        1.,
        MASS,
        200.,
        normal_damping,
        Vec3::ZERO,
        Vec3::new(-10., -10., 0.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap();
    assert!(dem.set_friction(FRICTION));
    dem
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn momentum(dem: &Dem) -> (Vec3, Vec3) {
    let mut linear = Vec3::ZERO;
    let mut angular = Vec3::ZERO;
    for (i, p) in dem.particles().iter().enumerate() {
        linear += MASS * p.velocity;
        angular += p.position.cross(MASS * p.velocity) + INERTIA * dem.angular_velocity(i).unwrap();
    }
    (linear, angular)
}

#[test]
fn pair_uses_both_surface_velocities_and_conserves_momentum() {
    let mut dem = system(0.);
    let a = dem
        .add_particle(Vec3::new(-0.875, 0., 3.), Vec3::Y)
        .unwrap();
    let b = dem
        .add_particle(Vec3::new(0.875, 0., 3.), -0.25 * Vec3::Y)
        .unwrap();
    assert!(dem.set_angular_velocity(a, 2. * Vec3::Z));
    assert!(dem.set_angular_velocity(b, -0.5 * Vec3::Z));
    let before = momentum(&dem);
    dem.step(DT).unwrap();
    // The midpoint slip is 1.25 + 0.875 (2 - 0.5) = 2.5625 m/s.
    // With reduced mass 1 kg, Ft/v = 0.5 (2 + 4) = 3 N s/m,
    // below the 10 N friction cap at this slip.
    let force = Vec3::new(-25., -7.6875, 0.);
    near(
        dem.particle(a).unwrap().velocity,
        Vec3::Y + force * (DT / MASS),
    );
    near(
        dem.particle(b).unwrap().velocity,
        -0.25 * Vec3::Y - force * (DT / MASS),
    );
    let spin_change = -0.875 * 7.6875 * DT / INERTIA;
    near(
        dem.angular_velocity(a).unwrap(),
        (2. + spin_change) * Vec3::Z,
    );
    near(
        dem.angular_velocity(b).unwrap(),
        (-0.5 + spin_change) * Vec3::Z,
    );
    let after = momentum(&dem);
    near(after.0, before.0);
    near(after.1, before.1);
    assert_eq!(*dem.wall_forces(), [Vec3::ZERO; 6]);
}

#[test]
fn sliding_sphere_reaction_and_spin_use_the_coulomb_cap() {
    let mut dem = system(0.);
    let initial = Vec3::new(3., 4., 0.);
    let start = 0.75 * Vec3::Z;
    let id = dem.add_particle(start, initial).unwrap();
    dem.step(DT).unwrap();
    // A 25 N normal load limits friction to 10 N along the 3:4 slip.
    let reaction = Vec3::new(6., 8., -25.);
    near(dem.wall_forces()[4], reaction);
    let velocity = initial - reaction * (DT / MASS);
    near(dem.particle(id).unwrap().velocity, velocity);
    near(dem.particle(id).unwrap().position, start + DT * velocity);
    // Lever is 0.75 m to the plane, so torque is (-6, 4.5, 0) N m.
    near(
        dem.angular_velocity(id).unwrap(),
        Vec3::new(-0.075, 0.05625, 0.),
    );
}

#[test]
fn spin_drives_translation_until_the_contact_is_rolling() {
    for (speed, force) in [(0., 3.75), (0.75, 0.), (1., -1.25)] {
        let mut dem = system(0.);
        let id = dem.add_particle(0.75 * Vec3::Z, speed * Vec3::X).unwrap();
        assert!(dem.set_angular_velocity(id, Vec3::Y));
        dem.step(DT).unwrap();
        // The wall uses the full sphere mass, giving Ft/v = 5 N s/m.
        near(dem.wall_forces()[4], Vec3::new(-force, 0., -25.));
        near(
            dem.angular_velocity(id).unwrap(),
            (1. - 0.75 * force * DT / INERTIA) * Vec3::Y,
        );
    }
}

#[test]
fn separating_contact_opposes_slip_even_when_the_normal_force_reverses() {
    let mut dem = system(30.);
    dem.add_particle(0.75 * Vec3::Z, Vec3::X + Vec3::Z).unwrap();
    dem.step(DT).unwrap();
    // Signed normal force on the sphere is (50 - 60)/2 = -5 N.
    // The friction limit uses its magnitude, still opposing +X slip.
    near(dem.wall_forces()[4], Vec3::new(2., 0., 5.));
}

#[test]
fn failed_step_preserves_spins_reactions_and_restart_state() {
    let mut dem = system(0.);
    dem.add_particle(0.75 * Vec3::Z, Vec3::X).unwrap();
    dem.step(DT).unwrap();
    // Overflow the second trajectory after the first particle's trial update.
    dem.add_particle(5. * Vec3::Z, Vec3::new(f64::MAX, 0., 0.))
        .unwrap();
    let before = dem.checkpoint().unwrap();
    let spin = dem.angular_velocity(0).unwrap();
    assert!(spin.norm() > 0.);
    assert_eq!(dem.step(2.), Err(Error::NonFinite));
    assert_eq!(dem.angular_velocity(0), Some(spin));
    assert_eq!(dem.checkpoint().unwrap(), before);
    let mut replay = Dem::from_checkpoint(&before).unwrap();
    assert_eq!(replay.angular_velocity(0), Some(spin));
    dem.step(DT).unwrap();
    replay.step(DT).unwrap();
    assert_eq!(dem.checkpoint().unwrap(), replay.checkpoint().unwrap());
}

#[test]
fn invalid_parameters_do_not_overwrite_an_active_contact_law() {
    let mut dem = system(0.);
    let id = dem.add_particle(0.75 * Vec3::Z, Vec3::ZERO).unwrap();
    assert!(dem.set_angular_velocity(id, Vec3::Y));
    let before = dem.checkpoint().unwrap();
    for invalid in [
        Friction {
            coefficient: -1.,
            ..FRICTION
        },
        Friction {
            stiffness: f64::NAN,
            ..FRICTION
        },
        Friction {
            damping: f64::INFINITY,
            ..FRICTION
        },
    ] {
        assert!(!dem.set_friction(invalid));
    }
    assert!(!dem.set_angular_velocity(id, Vec3::new(0., f64::NAN, 0.)));
    assert!(!dem.set_angular_velocity(id + 1, Vec3::Z));
    assert_eq!(dem.angular_velocity(id + 1), None);
    assert_eq!(dem.checkpoint().unwrap(), before);
}

#[test]
fn overflowing_inertia_rejects_the_step_instead_of_discarding_torque() {
    let mut sim = Dem::new(
        2.,
        1.5e308,
        100.,
        0.,
        Vec3::ZERO,
        Vec3::new(-5., -5., 0.),
        Vec3::new(5., 5., 5.),
    )
    .unwrap();
    sim.add_particle(Vec3::Z, Vec3::X).unwrap();
    assert!(sim.set_friction(Friction {
        damping: 0.,
        ..FRICTION
    }));
    let before = sim.checkpoint().unwrap();
    assert_eq!(sim.step(DT), Err(Error::NonFinite));
    assert_eq!(sim.checkpoint().unwrap(), before);
}
