//! Independent contact checks for the cylindrical chamber and conical wall.
use chrono_rs::{
    dem::{Cone, Cylinder, Dem, Error, Friction, Integrator, Material, Plane},
    math::Vec3,
};

const CYLINDER: Cylinder = Cylinder {
    center: Vec3::ZERO,
    radius: 4.,
    outward: false,
    velocity: Vec3::ZERO,
    spin: 0.,
};

const CONE: Cone = Cone {
    tip: Vec3::ZERO,
    slope: 0.75,
    hmin: -8.,
    hmax: 8.,
    outward: false,
    velocity: Vec3::ZERO,
};

fn bed() -> Dem {
    Dem::new(
        1.,
        2.,
        200.,
        4.,
        Vec3::ZERO,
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
fn cylinder_uses_unsigned_overlap_and_an_independent_normal_direction() {
    let radial = Vec3::new(0.6, 0.8, 0.);
    for outward in [true, false] {
        for gap in [-1.1_f64, -0.75, 0., 0.75, 1.1] {
            let mut d = bed();
            let center = Vec3::new(2., -1., 9.);
            d.add_cylinder(Cylinder {
                center,
                outward,
                velocity: radial * 0.5,
                ..CYLINDER
            })
            .unwrap();
            let grain = d
                .add_particle(center + (4. + gap) * radial - 12. * Vec3::Z, Vec3::ZERO)
                .unwrap();
            d.step(0.001).unwrap();
            let n = if outward { radial } else { -radial };
            let overlap = (1. - gap.abs()).max(0.);
            let force = n * (overlap.sqrt() * (200. * overlap + 8. * 0.5 * radial.dot(n)));
            near(d.cylinder_forces()[0], -force);
            near(d.particle(grain).unwrap().velocity, 0.0005 * force);
            near(d.cylinders()[0].center, center + 0.0005 * radial);
        }
    }
}

#[test]
fn projected_cylinder_arm_and_relative_rolling_spin_have_the_correct_signs() {
    for (outward, rho) in [(false, 3.25), (true, 4.75)] {
        let mut d = bed();
        friction(&mut d);
        d.set_rolling_resistance(0., 0.1);
        d.add_cylinder(Cylinder {
            outward,
            spin: 2.,
            velocity: Vec3::Z,
            ..CYLINDER
        })
        .unwrap();
        let grain = d.add_particle(Vec3::X * rho, Vec3::ZERO).unwrap();
        d.step(0.01).unwrap();
        // 8 m/s at the curved surface and 1 m/s of axial translation.
        let tangent = Vec3::new(0., 8., 1.);
        let arm = Vec3::X * (4. - rho);
        let rolling = Vec3::Z * (0.1 * 25. * 0.75);
        near(d.cylinder_forces()[0], 25. * arm.normalized() - tangent);
        near(
            d.angular_velocity(grain).unwrap(),
            (arm.cross(tangent) + rolling) * 0.01 / 0.8,
        );
    }
}

#[test]
fn a_new_plane_cannot_inherit_a_cylinder_spring() {
    let mut d = bed();
    d.set_integrator(Integrator::Chung);
    friction(&mut d);
    let fixed = d.add_particle(Vec3::X * 3.25, Vec3::Y).unwrap();
    d.set_fixed(fixed, true);
    d.add_cylinder(CYLINDER).unwrap();
    d.step(0.01).unwrap();
    near(d.cylinder_forces()[0], Vec3::new(25., 1., 0.));
    d.add_plane(Plane {
        position: Vec3::X * 4.,
        normal: -Vec3::X,
        velocity: Vec3::ZERO,
        spin: 0.,
    })
    .unwrap();
    let mut restored = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    for sim in [&mut d, &mut restored] {
        sim.step(0.01).unwrap();
        near(sim.cylinder_forces()[0], Vec3::new(25., 2., 0.));
        near(sim.plane_forces()[0], Vec3::new(25., 1., 0.));
    }
    assert_eq!(d.checkpoint(), restored.checkpoint());
}

#[test]
fn cone_reverses_only_the_spring_and_has_no_shear_or_rolling_resistance() {
    for slope in [0.75, -0.75] {
        let up = Vec3::new(-slope, 0., 1.) / 1.25;
        for n in [up, -up] {
            for outward in [false, true] {
                let mut d = bed();
                friction(&mut d);
                d.set_rolling_resistance(0., 1.);
                let tip = Vec3::new(0., -2., 1.);
                d.add_cone(Cone {
                    tip,
                    slope,
                    outward,
                    velocity: n * 0.5,
                    ..CONE
                })
                .unwrap();
                let pos = tip + Vec3::new(4., 0., 4. * slope) + 0.75 * n;
                let grain = d.add_particle(pos, Vec3::Y * 3.).unwrap();
                d.set_angular_velocity(grain, Vec3::X * 2.);
                d.step(0.01).unwrap();
                let load = if outward { -25. + 2. } else { 25. + 2. };
                near(d.cone_forces()[0], -load * n);
                near(
                    d.particle(grain).unwrap().velocity,
                    Vec3::Y * 3. + 0.005 * load * n,
                );
                near(d.angular_velocity(grain).unwrap(), Vec3::X * 2.);
                near(d.cones()[0].tip, tip + n * 0.005);
            }
        }
    }
}

#[test]
fn translated_world_height_bounds_are_open_and_checked_before_motion() {
    let mut d = bed();
    // Centers at z=2,3,4 all lie on the generator. Only z=3 is
    // initially active. Moving +0.25 m activates the upper center too.
    for z in [2., 3., 4.] {
        let i = d.add_particle(Vec3::new(z, 0., z), Vec3::ZERO).unwrap();
        d.set_fixed(i, true);
    }
    d.add_cone(Cone {
        hmin: 2.,
        hmax: 4.,
        slope: 1.,
        velocity: Vec3::Z,
        ..CONE
    })
    .unwrap();
    let n = (Vec3::Z - Vec3::X).normalized();
    d.step(0.25).unwrap();
    near(d.cone_forces()[0], -n * (200. + 8. * n.z));
    assert_eq!((d.cones()[0].hmin, d.cones()[0].hmax), (2.25, 4.25));
    d.step(0.25).unwrap();
    let overlap = 1. - 0.25 * n.z;
    near(
        d.cone_forces()[0],
        2. * n * overlap.sqrt() * (200. * overlap - 8. * n.z),
    );
}

#[test]
fn axis_and_tip_use_deterministic_normals_with_wall_material() {
    let mut d = bed();
    let material = |young| Material {
        young,
        poisson: 0.,
        restitution: 1.,
    };
    assert!(d.set_materials(material(300.), material(600.), 0.));
    d.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
    d.add_cone(CONE).unwrap();
    d.add_cylinder(Cylinder {
        radius: 0.75,
        ..CYLINDER
    })
    .unwrap();
    d.step(0.001).unwrap();
    // Wall modulus is 200 Pa. At the tip the distance is zero.
    let force = (4. / 3.) * 200.;
    near(d.cylinder_forces()[0], force * 0.125 * Vec3::X);
    near(d.cone_forces()[0], force * Vec3::new(0.6, 0., -0.8));
}

#[test]
fn collapsed_height_interval_rejects_the_whole_step() {
    let mut d = bed();
    let i = d.add_particle(Vec3::X * 3.25, Vec3::Y).unwrap();
    d.set_fixed(i, true);
    friction(&mut d);
    d.add_cylinder(Cylinder {
        velocity: 0.25 * Vec3::X,
        ..CYLINDER
    })
    .unwrap();
    d.add_cone(Cone {
        velocity: Vec3::Z,
        ..CONE
    })
    .unwrap();
    d.step(0.01).unwrap();
    let before = d.checkpoint().unwrap();
    // Above 2^60 m the ULP is larger than the entire cone interval.
    assert_eq!(d.step(2_f64.powi(60)), Err(Error::NonFinite));
    assert_eq!(d.checkpoint().unwrap(), before);
    let mut copy = Dem::from_checkpoint(&before).unwrap();
    copy.step(0.01).unwrap();
    d.step(0.01).unwrap();
    assert_eq!(copy.checkpoint(), d.checkpoint());
}

#[test]
fn exact_generator_ties_select_the_upward_normal_for_both_slope_signs() {
    for slope in [-1., 1.] {
        let mut d = bed();
        d.add_particle(Vec3::new(7., 0., 7. * slope), Vec3::ZERO)
            .unwrap();
        d.add_cone(Cone { slope, ..CONE }).unwrap();
        d.step(0.001).unwrap();
        let up = Vec3::new(-slope, 0., 1.).normalized();
        near(d.cone_forces()[0], -200. * up);
    }
}
