//! Multi-step displacement and Coulomb correction from ChDemHelpers.cuh.
//! Radius 1 m, mass 2 kg. A 0.25 m overlap gives a Hertz factor of 0.5
//! and a normal force of 25 N.
use chrono_rs::{
    dem::{Dem, Error, Friction},
    math::Vec3,
};

const LAW: Friction = Friction {
    coefficient: 1.,
    stiffness: 200.,
    damping: 0.,
};
const DT: f64 = 0.01;

fn system(gravity: Vec3, law: Friction) -> Dem {
    let mut dem = Dem::new(
        1.,
        2.,
        200.,
        0.,
        gravity,
        Vec3::new(-20., -20., 0.),
        Vec3::new(20., 20., 20.),
    )
    .unwrap();
    assert!(dem.set_multi_step_friction(law));
    dem
}

fn floor(speed: f64, law: Friction) -> Dem {
    // Balance the normal force to keep the lever arm and overlap constant.
    let mut dem = system(-12.5 * Vec3::Z, law);
    dem.add_particle(0.75 * Vec3::Z, speed * Vec3::X).unwrap();
    dem
}

fn set_slip(dem: &mut Dem, slip: f64) {
    let p = dem.particle(0).unwrap();
    let spin = (p.velocity.x - slip) / p.position.z;
    assert!(dem.set_angular_velocity(0, spin * Vec3::Y));
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-11, "{actual} vs {expected}");
}

#[test]
fn displacement_accumulates_through_zero_slip_and_unloads_on_reversal() {
    let mut multi = floor(1., LAW);
    let mut single = multi.clone();
    assert!(single.set_friction(LAW));
    for (slip, expected) in [
        (1., 1.),
        (1., 2.),
        (0., 2.),
        (-0.5, 1.5),
        (-1.5, 0.),
        (1e-8, 1e-8),
    ] {
        // A step adds 0.01 * slip metres and hence 1 * slip newtons.
        for (dem, reaction) in [(&mut multi, expected), (&mut single, slip)] {
            set_slip(dem, slip);
            dem.step(DT).unwrap();
            near(dem.wall_forces()[4].x, reaction);
        }
    }
}

#[test]
fn capped_force_stores_only_the_elastic_part_of_the_displacement() {
    let mut dem = floor(
        3.,
        Friction {
            coefficient: 0.12,
            damping: 0.5,
            ..LAW
        },
    );
    dem.step(DT).unwrap();
    // Trial force 3 N elastic + 1.5 N viscous exceeds mu*N = 3 N.
    near(dem.wall_forces()[4].x, 3.);
    // Removing slip removes the viscous part. The corrected spring
    // displacement is (3 / 0.5 - 0.5 * 2 * 3) / 200 = 0.015 m.
    set_slip(&mut dem, 0.);
    dem.step(DT).unwrap();
    near(dem.wall_forces()[4].x, 1.5);
}

#[test]
fn pair_history_is_projected_into_the_rotated_contact_plane() {
    let mut dem = system(Vec3::ZERO, LAW);
    dem.add_particle(Vec3::new(-0.875, 0., 5.), 4. * Vec3::Y)
        .unwrap();
    dem.add_particle(Vec3::new(0.875, 0., 5.), Vec3::ZERO)
        .unwrap();
    dem.step(DT).unwrap();
    // Initial normal is -X and the first slip is 4 Y m/s.
    let stored = 0.04 * Vec3::Y;
    let separation = dem.particle(0).unwrap().position - dem.particle(1).unwrap().position;
    let n = separation.normalized();
    assert!(n.y > 0.02);
    let projected = stored - n * stored.dot(n);
    let expected = -200. * (2. - separation.norm()).sqrt() * projected;
    // Identical kinematics with an empty history isolate the old spring
    // contribution, including its new normal component correction.
    let mut reset = dem.clone();
    assert!(reset.set_multi_step_friction(LAW));
    dem.step(DT).unwrap();
    reset.step(DT).unwrap();
    for (i, sign) in [(0, 1.), (1, -1.)] {
        let dv = dem.particle(i).unwrap().velocity - reset.particle(i).unwrap().velocity;
        let force = dv * (2. / DT);
        near(force.dot(n), 0.);
        near((force - sign * expected).norm(), 0.);
    }
}

#[test]
fn elastic_displacement_is_forgotten_after_liftoff() {
    let mut dem = system(-20. * Vec3::Z, LAW);
    dem.add_particle(0.75 * Vec3::Z, Vec3::new(1., 0., 3.))
        .unwrap();
    for _ in 0..3 {
        dem.step(0.05).unwrap();
    }
    assert!(dem.wall_forces()[4].x.abs() > 0.01);
    for _ in 0..2 {
        assert!(dem.particle(0).unwrap().position.z > 1.);
        dem.step(0.05).unwrap();
        assert_eq!(dem.wall_forces()[4], Vec3::ZERO);
    }
    assert!(dem.particle(0).unwrap().position.z < 1.);
    set_slip(&mut dem, 0.);
    dem.step(DT).unwrap();
    assert!(dem.wall_forces()[4].z < 0.);
    near(dem.wall_forces()[4].x, 0.);
}

#[test]
fn history_survives_rejected_changes_failed_steps_and_checkpoint_replay() {
    let mut dem = floor(1., LAW);
    dem.step(DT).unwrap();
    set_slip(&mut dem, 0.25);
    // The second particle will overflow during the long trial step.
    dem.add_particle(5. * Vec3::Z, Vec3::new(f64::MAX, 0., 0.))
        .unwrap();
    let bytes = dem.checkpoint().unwrap();
    let mut replay = Dem::from_checkpoint(&bytes).unwrap();
    for invalid in [
        Friction {
            stiffness: 0.,
            ..LAW
        },
        Friction {
            coefficient: -1.,
            ..LAW
        },
        Friction {
            damping: -1.,
            ..LAW
        },
    ] {
        assert!(!dem.set_multi_step_friction(invalid));
    }
    assert_eq!(dem.step(2.), Err(Error::NonFinite));
    assert_eq!(dem.checkpoint().unwrap(), bytes);
    for sim in [&mut dem, &mut replay] {
        sim.step(DT).unwrap();
        near(sim.wall_forces()[4].x, 1.25);
    }
    assert_eq!(dem.checkpoint().unwrap(), replay.checkpoint().unwrap());
}
