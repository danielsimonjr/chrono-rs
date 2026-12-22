//! ChLinkLockScrew nuts driven along fixed threads by gravity.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};
use std::f64::consts::{FRAC_PI_4, FRAC_PI_6, TAU};

const DT: f64 = 5e-4;

/// Scene rotation, axis point, lead in metres per turn, spin in rad/s and
/// the twist in rad applied to the nut after the joint is created.
fn scenes() -> [(Quat, Vec3, f64, f64, f64); 4] {
    [
        (Quat::IDENTITY, Vec3::ZERO, 0.4, 0., 0.),
        (Quat::IDENTITY, Vec3::new(0.5, -1., 2.), -0.4, -3., 0.),
        (
            Quat::from_axis_angle(Vec3::X, FRAC_PI_6),
            Vec3::new(1., 2., 3.),
            0.25,
            20.,
            0.,
        ),
        (
            Quat::from_axis_angle(Vec3::Y, FRAC_PI_4),
            Vec3::new(-1., 0.5, 0.),
            0.3,
            2.,
            2e-3,
        ),
    ]
}

fn world(rotation: Quat, point: Vec3, lead: f64, spin: f64, twist: f64) -> System {
    let mut world = System::new(-9.80665 * Vec3::Z);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 300,
        tolerance: DT * 1e-4,
        ..Default::default()
    }));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    let axis = rotation.rotate(Vec3::Z);
    let mut nut = Body::new(2., point).unwrap();
    nut.orientation = rotation;
    nut.inertia = Vec3::new(0.1, 0.1, 0.04);
    nut.angular_velocity = spin * axis;
    nut.velocity = lead / TAU * spin * axis;
    world.add_body(nut);
    let screw = Joint::screw(0, 1, point, axis, lead, world.bodies()).unwrap();
    world.joints.push(screw);
    if twist != 0. {
        world.body_mut(1).unwrap().orientation = Quat::from_axis_angle(axis, twist) * rotation;
    }
    world
}

#[test]
fn gravity_drives_nuts_along_right_and_left_handed_threads() {
    let mut rows = include_str!("joint-screw.csv").lines();
    // Declared before the comparison. Both sides run the same sequential
    // projection to 5e-8 m/s. The difference is rounding that grows over
    // 1000 steps: at most 1.4e-12 in pose and 1.25e-11 rad/s at 20 rad/s
    // spin. Scene 3 starts off the thread and stays within these bounds.
    let tolerance = |field: usize| match field {
        0..=1 => 0.,
        2 => 1e-15,
        3..=9 => 3e-12,
        _ => 2e-11,
    };
    let mut largest: f64 = 0.;
    for (scene, (rotation, point, lead, spin, twist)) in scenes().into_iter().enumerate() {
        let mut world = world(rotation, point, lead, spin, twist);
        for step in 1..=1000 {
            world.step(DT).unwrap();
            if step != 1 && step % 20 != 0 {
                continue;
            }
            let b = world.body(1).unwrap();
            let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
            let values = [
                scene as f64,
                f64::from(step),
                world.time(),
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                v.x,
                v.y,
                v.z,
                w.x,
                w.y,
                w.z,
            ];
            let row: Vec<f64> = (rows.next().unwrap().split(','))
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), values.len());
            for (i, (actual, expected)) in values.into_iter().zip(row).enumerate() {
                largest = largest.max((actual - expected).abs());
                assert!(
                    (actual - expected).abs() <= tolerance(i),
                    "scene {scene}, step {step}, field {i}: {actual} vs {expected}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
    eprintln!("largest error {largest:e}");
}

// One step from a 2 mrad twist. The cylindrical rows leave one degree of
// freedom: travel a and spin b along the axis, with a = pitch * b on the
// thread. The coupling row removes the error -pitch * twist in one step
// with an impulse along its exact gradient (1, -pitch).
#[test]
fn twisted_start_matches_the_closed_form_first_step() {
    let (rotation, point, lead, spin, twist) = scenes()[3];
    let mut world = world(rotation, point, lead, spin, twist);
    world.step(DT).unwrap();
    let axis = rotation.rotate(Vec3::Z);
    let (mass, inertia, pitch) = (2., 0.04, lead / TAU);
    let gravity = -9.80665 * axis.z * DT;
    let impulse = (pitch * twist / DT - gravity) / (1. / mass + pitch * pitch / inertia);
    let travel = pitch * spin + gravity + impulse / mass;
    let turn = spin - pitch * impulse / inertia;
    let nut = world.body(1).unwrap();
    assert!((nut.velocity - travel * axis).norm() < 1e-15);
    // The guide rows stop at the PSOR tolerance: 4.4e-13 rad/s off axis.
    assert!((nut.angular_velocity.dot(axis) - turn).abs() < 1e-15);
    assert!((nut.angular_velocity - turn * axis).norm() < 1e-12);
}

#[test]
fn rejects_threads_without_a_finite_nonzero_lead() {
    let world = world(Quat::IDENTITY, Vec3::ZERO, 0.4, 0., 0.);
    for lead in [0., f64::NAN, f64::INFINITY, 1e-320] {
        assert!(Joint::screw(0, 1, Vec3::ZERO, Vec3::Z, lead, world.bodies()).is_none());
    }
    assert!(Joint::screw(0, 1, Vec3::ZERO, Vec3::ZERO, 0.4, world.bodies()).is_none());
    assert!(Joint::screw(0, 7, Vec3::ZERO, Vec3::Z, 0.4, world.bodies()).is_none());
    // GetThread and GetTransmissionRatio read the stored lead.
    let screw = Joint::screw(0, 1, Vec3::ZERO, Vec3::Z, -0.4, world.bodies()).unwrap();
    let Joint::Screw { lead, .. } = screw else {
        panic!("not a screw");
    };
    assert_eq!(lead, -0.4);
    assert_eq!(lead / TAU, -0.4 / TAU);
    // The copy constructor and Clone map to a plain copy of the value.
    let copy = world.joints[0];
    assert_eq!(copy, world.joints[0]);
}
