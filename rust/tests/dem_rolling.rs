//! Schwartz rolling torques from ChDemHelpers.cuh::computeRollingAngAcc.
//! All spheres have radius 1 m, mass 2 kg and moment of inertia 0.8 kg m².
use chrono_rs::{
    dem::{Dem, Error, Friction},
    math::Vec3,
};

const DT: f64 = 0.01;

// Rolling resistance acts only outside the frictionless mode. A friction
// coefficient with no tangential stiffness or damping selects single-step
// friction without a tangential force.
fn system(damping: f64) -> Dem {
    let mut dem = frictionless(damping);
    assert!(dem.set_friction(Friction {
        coefficient: 1.,
        stiffness: 0.,
        damping: 0.,
    }));
    dem
}

fn frictionless(damping: f64) -> Dem {
    Dem::new(
        1.,
        2.,
        200.,
        damping,
        Vec3::ZERO,
        Vec3::new(-10., -10., 0.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap()
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-12,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn opposite_pair_torques_reduce_relative_spin_without_changing_translation() {
    let mut dem = system(0.);
    let a = dem
        .add_particle(Vec3::new(-0.875, 0., 3.), Vec3::ZERO)
        .unwrap();
    let b = dem
        .add_particle(Vec3::new(0.875, 0., 3.), Vec3::ZERO)
        .unwrap();
    let wa = Vec3::new(2., 4., 3.);
    let wb = Vec3::new(-7., 1., -1.);
    assert!(dem.set_angular_velocity(a, wa));
    assert!(dem.set_angular_velocity(b, wb));
    let mut free = dem.clone();
    assert!(dem.set_rolling_resistance(0.32, 0.));
    dem.step(DT).unwrap();
    free.step(DT).unwrap();
    assert_eq!(dem.particles(), free.particles());
    near(free.angular_velocity(a).unwrap(), wa);
    near(free.angular_velocity(b).unwrap(), wb);
    // Ignore the twist about X. The perpendicular difference is (0,-3,-4).
    // Torque magnitude = 0.32 * 25 N * 0.875 m = 7 N m.
    let change = Vec3::new(0., -0.6, -0.8) * (7. * DT / 0.8);
    let next_a = dem.angular_velocity(a).unwrap();
    let next_b = dem.angular_velocity(b).unwrap();
    near(next_a, wa + change);
    near(next_b, wb - change);
    near(next_a + next_b, wa + wb);
    assert!((next_a - next_b).norm() < (wa - wb).norm());
}

#[test]
fn wall_cutoff_is_on_surface_speed_and_excludes_normal_twist() {
    // The lever arm here is half a metre. The threshold therefore
    // corresponds to omega_x = 2e-4 rad/s, independent of omega_z.
    let dt = 1e-6;
    for (wx, active) in [
        (0., false),
        (1.99e-4, false),
        (2e-4, true),
        (-2.01e-4, true),
    ] {
        let mut dem = system(0.);
        assert!(dem.set_rolling_resistance(0., 0.2));
        let id = dem.add_particle(0.5 * Vec3::Z, 5. * Vec3::X).unwrap();
        let spin = Vec3::new(wx, 0., 100.);
        assert!(dem.set_angular_velocity(id, spin));
        dem.step(dt).unwrap();
        let normal = 100. * 0.5_f64.sqrt();
        let torque = if active {
            -wx.signum() * 0.2 * normal * 0.5
        } else {
            0.
        };
        near(
            dem.angular_velocity(id).unwrap(),
            spin + Vec3::X * (torque * dt / 0.8),
        );
        near(dem.wall_forces()[4], -normal * Vec3::Z);
    }
}

#[test]
fn damping_reversal_changes_torque_magnitude_but_never_drives_the_spin() {
    let mut dem = system(30.);
    assert!(dem.set_rolling_resistance(0., 0.4));
    let id = dem.add_particle(0.75 * Vec3::Z, Vec3::Z).unwrap();
    assert!(dem.set_angular_velocity(id, Vec3::Y));
    dem.step(DT).unwrap();
    // Normal force is (50 - 60) / 2 = -5 N. Resistance still removes
    // 0.4 * 5 * 0.75 = 1.5 N m from the Y rotation.
    near(dem.wall_forces()[4], 5. * Vec3::Z);
    near(
        dem.angular_velocity(id).unwrap(),
        (1. - 1.5 * DT / 0.8) * Vec3::Y,
    );
}

#[test]
fn sliding_and_rolling_torques_add_without_altering_the_wall_force() {
    let mut dem = system(0.);
    assert!(dem.set_rolling_resistance(0., 0.2));
    assert!(dem.set_friction(Friction {
        coefficient: 0.4,
        stiffness: 200.,
        damping: 4.
    }));
    let id = dem.add_particle(0.75 * Vec3::Z, 3. * Vec3::X).unwrap();
    assert!(dem.set_angular_velocity(id, Vec3::Y));
    dem.step(DT).unwrap();
    // Slip is 2.25 m/s, enough to reach 10 N of sliding resistance.
    // Sliding adds 7.5 N m about Y while rolling removes 3.75 N m.
    near(dem.wall_forces()[4], Vec3::new(10., 0., -25.));
    near(
        dem.angular_velocity(id).unwrap(),
        (1. + 3.75 * DT / 0.8) * Vec3::Y,
    );
}

#[test]
fn invalid_coefficients_and_late_failure_preserve_the_previous_state() {
    let mut dem = system(0.);
    assert!(dem.set_rolling_resistance(0.3, 0.2));
    let id = dem.add_particle(0.75 * Vec3::Z, Vec3::ZERO).unwrap();
    assert!(dem.set_angular_velocity(id, Vec3::X));
    dem.step(DT).unwrap();
    let spin = dem.angular_velocity(id).unwrap();
    // The second particle overflows after the first trial torque is applied.
    dem.add_particle(5. * Vec3::Z, Vec3::new(f64::MAX, 0., 0.))
        .unwrap();
    let before = dem.checkpoint().unwrap();
    for (pair, wall) in [(-1., 0.), (0., -1.), (f64::NAN, 0.), (0., f64::INFINITY)] {
        assert!(!dem.set_rolling_resistance(pair, wall));
    }
    assert_eq!(dem.step(2.), Err(Error::NonFinite));
    assert_eq!(dem.angular_velocity(id), Some(spin));
    assert_eq!(dem.checkpoint().unwrap(), before);
    let mut replay = Dem::from_checkpoint(&before).unwrap();
    dem.step(DT).unwrap();
    replay.step(DT).unwrap();
    assert!(dem.angular_velocity(id).unwrap().x < spin.x);
    assert_eq!(dem.checkpoint().unwrap(), replay.checkpoint().unwrap());
}

#[test]
fn frictionless_contacts_have_no_rolling_resistance() {
    // ChDemSMC.cuh evaluates computeRollingAngAcc inside the friction
    // branch, so SetRollingMode has no effect while the friction mode is
    // FRICTIONLESS (ChSystemDem.h, SetRollingMode).
    let mut dem = frictionless(0.);
    let a = dem
        .add_particle(Vec3::new(-0.875, 0., 3.), Vec3::ZERO)
        .unwrap();
    dem.add_particle(Vec3::new(0.875, 0., 3.), Vec3::ZERO)
        .unwrap();
    let w = Vec3::new(2., 4., 3.);
    assert!(dem.set_angular_velocity(a, w));
    assert!(dem.set_rolling_resistance(0.32, 0.32));
    dem.step(DT).unwrap();
    assert_eq!(dem.angular_velocity(a), Some(w));
}
