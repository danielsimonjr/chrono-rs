//! The public interface of `ChSystemDem` on one scene: setters before and
//! between steps, the grain queries and the checkpoint round trip, with
//! closed-form values (tolerance 1e-12).
use chrono_rs::{
    dem::{Dem, Friction, Integrator, Material},
    math::Vec3,
};

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-12, "{a} != {b}");
}

#[test]
fn max_speed_uses_all_translational_components() {
    let mut d = empty_scene();
    // The C++ query now returns NaN before a zero-block launch (#410).
    assert_eq!(d.max_particle_speed(), None);
    d.add_particle(Vec3::new(2., 2., 5.), Vec3::ZERO).unwrap();
    assert!(d.set_angular_velocity(0, Vec3::new(100., 0., 0.)));
    assert_eq!(d.max_particle_speed(), Some(0.));
    d.add_particle(Vec3::new(6., 6., 7.), Vec3::new(-3., 4., -12.))
        .unwrap();
    assert!(d.set_particle_velocity(0, Vec3::new(12.5, 0., 0.)));
    near(d.max_particle_speed().unwrap(), 13.);
    assert!(d.set_particle_velocity(1, Vec3::ZERO));
    near(d.max_particle_speed().unwrap(), 12.5);
}

#[test]
fn maximum_queries_leave_all_513_grains_unchanged() {
    let mut d = empty_scene();
    for i in 0..513 {
        let p = Vec3::new((i % 9) as f64, (i / 9 % 9) as f64, (i / 81) as f64) + Vec3::splat(1.);
        assert_eq!(d.add_particle(p, Vec3::ZERO), Some(i));
    }
    let mut total = 0;
    for row in include_str!("dem-speed.csv").lines() {
        let [count, x, y, z, expected, calls]: [&str; 6] =
            row.split(',').collect::<Vec<_>>().try_into().unwrap();
        assert_eq!(count, "513");
        let velocity = Vec3::new(x.parse().unwrap(), y.parse().unwrap(), z.parse().unwrap());
        assert!(d.set_particle_velocity(512, velocity));
        let maximum = expected.parse::<f64>().unwrap();
        let before = d.checkpoint().unwrap();
        for _ in 0..calls.parse::<usize>().unwrap() {
            assert_eq!(d.max_particle_speed(), Some(maximum));
            total += 1;
        }
        assert_eq!(before, d.checkpoint().unwrap());
    }
    assert_eq!(total, 1002);
}

fn empty_scene() -> Dem {
    Dem::new(
        0.5,
        2.,
        1e4,
        0.,
        Vec3::new(0., 0., -9.81),
        Vec3::ZERO,
        Vec3::new(10., 10., 10.),
    )
    .unwrap()
}

fn scene() -> Dem {
    let mut d = empty_scene();
    // SetParticles: positions, velocities and angular velocities.
    d.add_particle(Vec3::new(2., 2., 5.), Vec3::new(1., 0., 0.))
        .unwrap();
    d.add_particle(Vec3::new(6., 6., 7.), Vec3::ZERO).unwrap();
    assert!(d.set_angular_velocity(1, Vec3::new(0., 3., 0.)));
    d
}

#[test]
fn settings_and_setters_take_effect_or_leave_the_state_unchanged() {
    let mut d = scene();
    // GetParticleRadius and the mass of SetParticleDensity.
    assert_eq!((d.radius(), d.mass()), (0.5, 2.));
    assert_eq!(d.particles().len(), 2);
    // SetGravitationalAcceleration.
    assert_eq!(d.gravity(), Vec3::new(0., 0., -9.81));
    assert!(d.set_gravity(Vec3::new(0., 0., -2.)));
    assert!(!d.set_gravity(Vec3::new(f64::NAN, 0., 0.)));
    assert_eq!(d.gravity(), Vec3::new(0., 0., -2.));
    // SetSimTime and GetSimTime.
    assert!(d.set_time(3.));
    for bad in [-1., f64::INFINITY] {
        assert!(!d.set_time(bad));
    }
    assert_eq!(d.time(), 3.);
    // SetParticlePosition and SetParticleVelocity.
    assert!(d.set_particle_position(0, Vec3::new(3., 3., 5.)));
    assert!(d.set_particle_velocity(0, Vec3::new(0., 2., 0.)));
    assert!(!d.set_particle_position(2, Vec3::ZERO));
    assert!(!d.set_particle_velocity(0, Vec3::new(0., f64::NAN, 0.)));
    let p = d.particle(0).unwrap();
    assert_eq!(
        (p.position, p.velocity),
        (Vec3::new(3., 3., 5.), Vec3::new(0., 2., 0.))
    );
    // SetParticleFixed and IsFixed.
    assert!(d.set_fixed(1, true));
    assert_eq!(d.is_fixed(1), Some(true));
    assert_eq!(d.is_fixed(2), None);
    // SetTimeIntegrator.
    d.set_integrator(Integrator::ForwardEuler);
    assert_eq!(d.integrator(), Integrator::ForwardEuler);
    // AdvanceSimulation: one step of 0.01 s with forward Euler.
    d.step(0.01).unwrap();
    near(d.time(), 3.01);
    let p = d.particle(0).unwrap();
    near(p.velocity.z, -0.02);
    near(p.position.y, 3.02);
    near(p.position.z, 5.);
    // The fixed grain keeps its place and spin.
    assert_eq!(d.particle(1).unwrap().position, Vec3::new(6., 6., 7.));
    assert_eq!(d.angular_velocity(1), Some(Vec3::new(0., 3., 0.)));
}

#[test]
fn queries_report_the_grains() {
    let d = scene();
    // GetMaxParticleZ and GetMinParticleZ along any axis.
    assert_eq!(d.particle_range(2), Some([5., 7.]));
    // GetNumParticleAboveZ and GetNumParticleAboveX.
    assert_eq!(d.count_at_or_above(2, 6.), Some(1));
    assert_eq!(d.count_at_or_above(0, 2.), Some(2));
    // GetParticlesKineticEnergy: 1/2 m v² plus 1/2 (2/5 m r²) w².
    let energy = 0.5 * 2. * 1. + 0.5 * (0.4 * 2. * 0.25) * 9.;
    near(d.particles_kinetic_energy().unwrap(), energy);
    // GetParticlePosition, GetParticleVelocity, GetParticleAngVelocity.
    assert_eq!(d.particle(0).unwrap().velocity, Vec3::X);
    assert_eq!(d.angular_velocity(0), Some(Vec3::ZERO));
}

#[test]
fn contact_settings_and_checkpoints_round_trip() {
    let mut d = scene();
    // SetCohesionRatio and SetAdhesionRatio_SPH2WALL.
    assert!(d.set_attraction(0.5, 0.25));
    // SetFrictionMode with SetStaticFrictionCoeff and SetKt/SetGt.
    assert!(d.set_multi_step_friction(Friction {
        coefficient: 0.3,
        stiffness: 2e3,
        damping: 1.,
    }));
    // SetRollingCoeff_SPH2SPH and _SPH2WALL.
    assert!(d.set_rolling_resistance(0.01, 0.02));
    d.step(1e-3).unwrap();
    // WriteCheckpointFile and ReadCheckpointFile.
    let bytes = d.checkpoint().unwrap();
    let mut back = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(back.checkpoint().unwrap(), bytes);
    back.step(1e-3).unwrap();
    d.step(1e-3).unwrap();
    assert_eq!(back.particles(), d.particles());
    // UseMaterialBasedModel with SetYoungModulus, SetPoissonRatio and
    // SetRestitution of spheres and walls.
    let steel = Material {
        young: 2e5,
        poisson: 0.3,
        restitution: 0.6,
    };
    assert!(d.set_materials(steel, steel, 0.4));
    d.step(1e-3).unwrap();
}

#[test]
fn the_clock_does_not_return_to_zero_after_a_step() {
    // The checkpoint takes a clock of zero for a system that has not
    // stepped, so a stepped system with a zero clock could not be saved.
    let mut d = scene();
    assert!(d.set_time(0.));
    d.step(1e-3).unwrap();
    let before = d.checkpoint().unwrap();
    assert!(!d.set_time(0.));
    assert!(!d.set_time(-0.));
    assert_eq!(d.checkpoint().unwrap(), before);
    assert!(d.set_time(1e-300));
    assert!(d.checkpoint().is_some());
}
