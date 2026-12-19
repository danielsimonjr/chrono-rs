//! Signed gaps, surface velocities and accepted-step reactions.
use chrono_rs::{
    dem::{Dem, Error, Friction, Integrator, Material, Plane},
    math::Vec3,
};

const FLOOR: Plane = Plane {
    position: Vec3::ZERO,
    normal: Vec3::Z,
    velocity: Vec3::ZERO,
    spin: 0.,
};

fn bed() -> Dem {
    Dem::new(
        1.,
        2.,
        200.,
        4.,
        Vec3::ZERO,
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

#[test]
fn motion_is_relative_to_the_translating_spin_axis() {
    let mut d = bed();
    d.set_integrator(Integrator::Chung);
    assert!(d.set_multi_step_friction(Friction {
        coefficient: 1.,
        stiffness: 200.,
        damping: 0.,
    }));
    let center = Vec3::new(2., 3., 0.);
    let velocity = Vec3::new(1., 0., 0.5);
    let floor = d
        .add_plane(Plane {
            position: center,
            velocity,
            spin: 2.,
            ..FLOOR
        })
        .unwrap();
    let grain = d
        .add_particle(center + Vec3::new(2., 0., 0.75), Vec3::Y)
        .unwrap();
    d.step(0.01).unwrap();
    // Surface velocity (1, 4, 0.5), Hertz factor 1/2, shear stiffness
    // times dt times Hertz factor = 1, damping adds 2 N to compression.
    let force = Vec3::new(1., 3., 27.);
    near(d.plane_forces()[floor], -force);
    near(d.planes()[floor].position, center + 0.01 * velocity);
    near(
        d.particle(grain).unwrap().velocity,
        Vec3::Y + 0.015 * force / 2.,
    );
    near(
        d.angular_velocity(grain).unwrap(),
        0.015 * (-0.75 * Vec3::Z).cross(force) / 0.8,
    );
    let before = d.checkpoint().unwrap();
    assert_eq!(d.step(f64::MAX), Err(Error::NonFinite));
    assert_eq!(d.checkpoint().unwrap(), before);
    let mut replay = Dem::from_checkpoint(&before).unwrap();
    for _ in 0..10 {
        d.step(0.01).unwrap();
        replay.step(0.01).unwrap();
    }
    assert_eq!(replay.checkpoint(), d.checkpoint());
}

#[test]
fn contacts_use_signed_distance_and_the_wall_material() {
    let mut d = bed();
    let material = |young| Material {
        young,
        poisson: 0.,
        restitution: 1.,
    };
    assert!(d.set_materials(material(300.), material(600.), 0.));
    let n = Vec3::new(0., 0.6, 0.8);
    d.add_plane(Plane {
        normal: n * 5.,
        ..FLOOR
    })
    .unwrap();
    // The fixed grain behind the boundary has 1.25 m penetration.
    // Both grains contact this plane, with combined modulus 200 Pa.
    for (x, gap) in [(-2., -0.25), (2., 0.75)] {
        let grain = d.add_particle(x * Vec3::X + gap * n, Vec3::ZERO).unwrap();
        assert!(d.set_fixed(grain, true));
    }
    d.step(0.001).unwrap();
    let force = (4. / 3.) * 200. * (1.25_f64.powf(1.5) + 0.125);
    near(d.plane_forces()[0], -force * n);
    assert_eq!(d.wall_forces(), &[Vec3::ZERO; 6]);
}

#[test]
fn coincident_planes_and_box_faces_keep_independent_shear_history() {
    let mut d = bed();
    assert!(d.set_multi_step_friction(Friction {
        coefficient: 1.,
        stiffness: 200.,
        damping: 0.,
    }));
    let grain = d.add_particle(-9.25 * Vec3::Z, Vec3::X).unwrap();
    d.set_fixed(grain, true);
    let conveyor = Plane {
        position: -10. * Vec3::Z,
        velocity: 2. * Vec3::X,
        ..FLOOR
    };
    d.add_plane(conveyor).unwrap();
    d.step(0.01).unwrap();
    d.add_plane(Plane {
        velocity: -Vec3::X,
        ..conveyor
    })
    .unwrap();
    assert_eq!(d.plane_forces()[1], Vec3::ZERO);
    d.step(0.01).unwrap();
    near(d.wall_forces()[4], Vec3::new(2., 0., -25.));
    near(d.plane_forces()[0], Vec3::new(-2., 0., -25.));
    near(d.plane_forces()[1], Vec3::new(2., 0., -25.));
}

#[test]
fn invalid_planes_and_failed_translation_leave_the_model_unchanged() {
    let mut d = bed();
    let bad = Vec3::new(0., f64::NAN, 0.);
    for plane in [
        Plane {
            position: bad,
            ..FLOOR
        },
        Plane {
            normal: bad,
            ..FLOOR
        },
        Plane {
            normal: Vec3::ZERO,
            ..FLOOR
        },
        Plane {
            velocity: bad,
            ..FLOOR
        },
        Plane {
            spin: f64::INFINITY,
            ..FLOOR
        },
    ] {
        assert_eq!(d.add_plane(plane), None);
    }
    for id in 0..63 {
        assert_eq!(d.add_plane(FLOOR), Some(id));
    }
    let huge = Vec3::new(f64::MAX, f64::MAX, 0.);
    assert_eq!(
        d.add_plane(Plane {
            normal: huge,
            velocity: huge,
            ..FLOOR
        }),
        Some(63)
    );
    near(d.planes()[63].normal, (Vec3::X + Vec3::Y).normalized());
    assert_eq!(d.add_plane(FLOOR), None);
    d.step(0.5).unwrap();
    let before = d.checkpoint().unwrap();
    assert_eq!(d.step(1.), Err(Error::NonFinite));
    assert_eq!(d.checkpoint().unwrap(), before);
}

#[test]
fn spin_does_not_change_normal_damping_on_a_tilted_plane() {
    let mut d = bed();
    let i = d.add_particle(Vec3::new(1., 4., -2.), Vec3::ZERO).unwrap();
    d.set_fixed(i, true);
    let tilted = Plane {
        normal: Vec3::new(1., 2., 3.),
        ..FLOOR
    };
    d.add_plane(tilted).unwrap();
    d.add_plane(Plane {
        spin: 1e10,
        ..tilted
    })
    .unwrap();
    d.step(0.001).unwrap();
    assert_ne!(d.plane_forces()[0], Vec3::ZERO);
    assert_eq!(d.plane_forces()[0], d.plane_forces()[1]);
}
