//! Contact information of ChSystemDem: SetRecordingContactInfo, GetContacts
//! (ChSystemDem::Contact), getNormalForce, getSlidingFrictionForce,
//! getRollingFrictionTorque, getRollingVrot, getRollingCharContactTime,
//! getNeighbors and GetParticleLinAcc, and the delay of rolling resistance
//! of the material-based law. Closed-form values, tolerance 1e-11.
use chrono_rs::{
    dem::{
        json::FrictionMode,
        record::{
            collision_time, rolling_acts, ContactPartner, ContactRecord, BOUNDARY_PI, PAIR_PI,
        },
        restitution_beta, Dem, Friction, Material, Plane,
    },
    math::Vec3,
};

const FLOOR: Plane = Plane {
    position: Vec3::ZERO,
    normal: Vec3::Z,
    velocity: Vec3::ZERO,
    spin: 0.,
};

fn bed(gravity: Vec3) -> Dem {
    Dem::new(
        1.,
        2.,
        200.,
        0.,
        gravity,
        Vec3::new(-10., -10., -10.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap()
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} != {expected:?}"
    );
}

const SLIDE: Friction = Friction {
    coefficient: 1.,
    stiffness: 200.,
    damping: 0.,
};

#[test]
fn records_need_recording_and_friction() {
    let mut d = bed(Vec3::ZERO);
    d.add_particle(Vec3::ZERO, Vec3::Y).unwrap();
    d.add_particle(Vec3::new(1.5, 0., 0.), Vec3::ZERO).unwrap();
    assert!(!d.recording_contact_info());
    assert_eq!(d.friction_mode(), FrictionMode::Frictionless);
    d.step(0.01).unwrap();
    assert_eq!(d.contacts(), None);
    assert_eq!(d.normal_force(0, ContactPartner::Particle(1)), None);
    d.set_recording_contact_info(true);
    assert!(d.recording_contact_info());
    d.step(0.01).unwrap();
    // Frictionless: GetContacts returns false.
    assert_eq!(d.contacts(), None);
    assert!(d.set_friction(SLIDE));
    assert_eq!(d.friction_mode(), FrictionMode::SingleStep);
    assert!(d.set_multi_step_friction(SLIDE));
    assert_eq!(d.friction_mode(), FrictionMode::MultiStep);
    assert!(d.contacts().is_some());
}

#[test]
fn a_pair_is_reported_once_with_the_forces_on_the_smaller_index() {
    let mut d = bed(Vec3::ZERO);
    assert!(d.set_multi_step_friction(SLIDE));
    d.set_recording_contact_info(true);
    d.add_particle(Vec3::new(1.5, 0., 0.), Vec3::ZERO).unwrap();
    d.add_particle(Vec3::ZERO, Vec3::Y).unwrap();
    d.add_particle(Vec3::new(5., 5., 5.), Vec3::ZERO).unwrap();
    d.step(0.01).unwrap();
    let list = d.contacts().unwrap();
    assert_eq!(list.len(), 1);
    // GetNumContacts counts the same grain pair.
    assert_eq!(d.contact_count(), 1);
    let r = list[0];
    // Overlap 0.5 m over the radius 1 m: Hertz factor sqrt(0.5) and 100 N
    // of spring. Grain 0 sits on +X of grain 1.
    let hertz = 0.5_f64.sqrt();
    near(r.normal_force, Vec3::X * hertz * 200. * 0.5);
    // Grain 0 moves at -Y relative to grain 1; the multi-step spring
    // stretches by slip times dt and pulls back with kt hertz.
    let displacement = -Vec3::Y * 0.01;
    near(r.tangential_displacement, displacement);
    near(r.tangential_force, -displacement * 200. * hertz);
    assert_eq!((r.particle, r.partner, r.boundary), (0, 1, false));
    assert_eq!(r.rolling_torque, Vec3::ZERO);
    assert_eq!(r.collision_time, 0.);
    // Each getter flips the sign for the other grain.
    let p = ContactPartner::Particle;
    near(d.normal_force(0, p(1)).unwrap(), r.normal_force);
    near(d.normal_force(1, p(0)).unwrap(), -r.normal_force);
    near(
        d.sliding_friction_force(1, p(0)).unwrap(),
        -r.tangential_force,
    );
    near(d.rolling_friction_torque(0, p(1)).unwrap(), Vec3::ZERO);
    near(d.rolling_velocity(0, p(1)).unwrap(), Vec3::ZERO);
    assert_eq!(d.rolling_collision_time(0, p(1)), Some(0.));
    // No contact: zero, as in C++.
    near(d.normal_force(0, p(2)).unwrap(), Vec3::ZERO);
    assert_eq!(d.neighbors(0), Some(vec![p(1)]));
    assert_eq!(d.neighbors(2), Some(vec![]));
    assert_eq!(d.neighbors(3), None);
    // Records and partner lists survive a checkpoint.
    let copy = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    assert_eq!(copy.contacts(), d.contacts());
    assert_eq!(copy.neighbors(0), d.neighbors(0));
    assert_eq!(copy.checkpoint(), d.checkpoint());
    d.set_recording_contact_info(false);
    assert_eq!(d.contacts(), None);
    assert_eq!(d.rolling_velocity(0, p(1)), None);
}

#[test]
fn accelerations_include_gravity_and_fixed_grains() {
    let g = Vec3::new(0., 0., -9.81);
    let mut d = bed(g);
    assert_eq!(d.particle_acceleration(0), None);
    d.add_plane(FLOOR).unwrap();
    d.add_particle(Vec3::new(0., 0., 0.75), Vec3::ZERO).unwrap();
    d.add_particle(Vec3::new(4., 0., 0.75), Vec3::ZERO).unwrap();
    d.set_fixed(1, true);
    near(d.particle_acceleration(0).unwrap(), Vec3::ZERO);
    d.step(0.01).unwrap();
    // 25 N from the floor on 2 kg.
    near(d.particle_acceleration(0).unwrap(), g + Vec3::Z * 12.5);
    near(d.particle_acceleration(1).unwrap(), g + Vec3::Z * 12.5);
    assert_eq!(d.neighbors(0), Some(vec![ContactPartner::Boundary(6)]));
    let copy = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    assert_eq!(copy.particle_acceleration(1), d.particle_acceleration(1));
}

const GLASS: Material = Material {
    young: 5e4,
    poisson: 0.25,
    restitution: 0.5,
};

#[test]
fn the_collision_time_formula_and_its_threshold() {
    // A modulus E, radius R, mass m and beta = 0: kn = 4/3 E sqrt(R),
    // no damping, t = pi sqrt(m / kn).
    let t = collision_time(3e4, 0.25, 0., 2., PAIR_PI).unwrap();
    assert!((t - PAIR_PI * (2_f64 / (4. / 3. * 3e4 * 0.5)).sqrt()).abs() < 1e-15);
    assert!(!rolling_acts(3e4, 0.25, 0., 2., t, PAIR_PI));
    assert!(rolling_acts(3e4, 0.25, 0., 2., t * (1. + 1e-12), PAIR_PI));
    // Overdamped: no time, rolling acts at once.
    assert_eq!(collision_time(3e4, 0.25, -0.99, 2., BOUNDARY_PI), None);
    assert!(rolling_acts(3e4, 0.25, -0.99, 2., 0., BOUNDARY_PI));
    assert_eq!(
        (PAIR_PI.to_string(), BOUNDARY_PI.to_string()),
        ("3.1415926".into(), "3.141592654".into())
    );
}

#[test]
fn material_rolling_waits_one_collision_time_on_a_wall() {
    let mut d = Dem::from_materials(
        1.,
        2.,
        GLASS,
        GLASS,
        0.5,
        Vec3::ZERO,
        Vec3::new(-10., -10., 0.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap();
    assert!(d.set_rolling_resistance(0., 0.3));
    d.set_recording_contact_info(true);
    let id = d.add_particle(Vec3::new(0., 0., 0.99), Vec3::ZERO).unwrap();
    assert!(d.set_angular_velocity(id, Vec3::new(5., 0., 0.)));
    // E* of two equal materials and the beta of restitution 0.5.
    let e = 1. / (2. * (1. - 0.25 * 0.25) / 5e4);
    let beta = restitution_beta(0.5, true);
    let t = collision_time(e, 1., beta, 2., BOUNDARY_PI).unwrap();
    let dt = t / 3.5;
    let mut acted = Vec::new();
    for _ in 0..6 {
        d.step(dt).unwrap();
        let record: ContactRecord = d.contacts().unwrap()[0];
        assert!(record.boundary && record.partner == 4);
        assert!((record.collision_time - t).abs() < 1e-15 * t);
        // The boundary kernels record no v_rot (ChDemBoundaryConditions.cuh:591).
        assert_eq!(record.rolling_velocity, Vec3::ZERO);
        acted.push(record.rolling_torque != Vec3::ZERO);
    }
    // Durations dt, 2 dt and 3 dt are below t; 4 dt is above.
    assert_eq!(acted, [false, false, false, true, true, true]);
}

#[test]
fn material_pair_rolling_records_the_relative_spin() {
    let mut d = Dem::from_materials(
        1.,
        2.,
        GLASS,
        GLASS,
        0.5,
        Vec3::ZERO,
        Vec3::new(-10., -10., -10.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap();
    assert!(d.set_rolling_resistance(0.3, 0.));
    d.set_recording_contact_info(true);
    d.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
    d.add_particle(Vec3::new(1.98, 0., 0.), Vec3::ZERO).unwrap();
    assert!(d.set_angular_velocity(1, Vec3::new(0., 0., 4.)));
    let e = 1. / (2. * (1. - 0.25 * 0.25) / 5e4);
    let beta = restitution_beta(0.5, false);
    let t = collision_time(e, 0.5, beta, 1., PAIR_PI).unwrap();
    d.step(t * 1.01).unwrap();
    let r = d.contacts().unwrap()[0];
    assert!((r.collision_time - t).abs() < 1e-15 * t);
    // Duration above t: rolling acts. v_rot = (w1 - w0) x (point - centre 0).
    let arm = Vec3::new(0.99, 0., 0.);
    near(r.rolling_velocity, Vec3::new(0., 0., 4.).cross(-arm));
    assert_ne!(r.rolling_torque, Vec3::ZERO);
    near(
        d.rolling_velocity(1, ContactPartner::Particle(0)).unwrap(),
        r.rolling_velocity,
    );
}

#[test]
fn without_rolling_resistance_the_collision_time_reads_zero() {
    // getRollingCharContactTime returns 0 in NO_RESISTANCE
    // (ChSystemDem_impl.cpp:512), the mode of zero rolling coefficients.
    let mut d = Dem::from_materials(
        1.,
        2.,
        GLASS,
        GLASS,
        0.5,
        Vec3::ZERO,
        Vec3::new(-10., -10., -10.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap();
    d.set_recording_contact_info(true);
    d.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
    d.add_particle(Vec3::new(1.98, 0., 0.), Vec3::ZERO).unwrap();
    d.step(1e-3).unwrap();
    let p = ContactPartner::Particle;
    assert_eq!(d.rolling_collision_time(0, p(1)), Some(0.));
    assert_eq!(d.rolling_collision_time(1, p(0)), Some(0.));
    // With a rolling coefficient the time is the one of the material law.
    assert!(d.set_rolling_resistance(0.3, 0.));
    let e = 1. / (2. * (1. - 0.25 * 0.25) / 5e4);
    let t = collision_time(e, 0.5, restitution_beta(0.5, false), 1., PAIR_PI).unwrap();
    d.step(1e-3).unwrap();
    let got = d.rolling_collision_time(0, p(1)).unwrap();
    assert!((got - t).abs() < 1e-15 * t, "{got} {t}");
}
