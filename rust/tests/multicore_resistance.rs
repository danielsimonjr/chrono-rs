//! Replays src/tests/rust/multicore-resistance.sh with `SystemNsc`: a fixed
//! wall that tilts about its translating center, a turntable under two
//! colliding balls and a ball spinning on a static plane with a zero
//! spinning coefficient, each a compiled ChSystemMulticoreNSC run in the
//! SPINNING layout. The wall gets its prescribed pose and velocity before
//! every step, as the generator sets them.
#[path = "common/multicore_replay.rs"]
mod replay;

use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::system::SystemNsc;
use chrono_rs::multicore_contact::Mode;
use replay::{
    body, compare, contact_columns, cuboid, material, omega_parent, push, rotate, sphere, system,
};

/// Largest absolute difference of any column (N, N·m, m, m/s, rad/s,
/// N·s), declared before the comparison. The step follows the compiled
/// operation order; the bound leaves room for the rounding of
/// `GetAngVelParent`, which the test forms as R ω of the body-frame value.
const TOL: f64 = 1e-12;
const DT: f64 = 1. / 256.;

fn quat_y(angle: f64) -> Quat {
    Quat::new((angle / 2.).cos(), 0., (angle / 2.).sin(), 0.)
}

fn quat_z(angle: f64) -> Quat {
    Quat::new((angle / 2.).cos(), 0., 0., (angle / 2.).sin())
}

fn scene(id: usize) -> SystemNsc {
    let mut sys = system(Mode::Spinning, 12);
    let mat = material(if id == 2 { 0. } else { 1. / 64. });
    let mut wall = body(
        1.,
        Vec3::new(1., 1., 1.),
        Vec3::ZERO,
        Vec3::new(0., 0., -0.125),
        Quat::IDENTITY,
        Vec3::ZERO,
        Vec3::ZERO,
    );
    wall.set_fixed(true);
    sys.add_body(wall, &[(cuboid(Vec3::new(2., 2., 0.125)), mat)])
        .unwrap();
    for i in 0..if id == 1 { 2 } else { 1 } {
        let mass = if i == 1 { 1.5 } else { 1. };
        let x = if id == 1 {
            if i == 1 {
                0.5
            } else {
                -0.5
            }
        } else {
            -0.375
        };
        let (v, w) = if id == 2 {
            (Vec3::ZERO, Vec3::new(0., 0., 0.75))
        } else {
            let vx = if i == 1 { -0.125 } else { 0.125 };
            (
                Vec3::new(vx, -0.25, -0.125),
                Vec3::new(0.5, 1., if i == 1 { -1. } else { 0.75 }),
            )
        };
        let b = body(
            mass,
            Vec3::new(1., 1., 1.) * (0.1 * mass),
            Vec3::ZERO,
            Vec3::new(x, 0.125, 0.5),
            Quat::IDENTITY,
            v,
            w,
        );
        sys.add_body(b, &[(sphere(0.5), mat)]).unwrap();
    }
    sys
}

// The wall pose, velocity and angular velocity of step `step`.
fn prescribe(sys: &mut SystemNsc, id: usize, step: usize) -> Quat {
    let t = (step - 1) as f64 * DT;
    let drift = if id == 2 {
        Vec3::ZERO
    } else {
        Vec3::new(0.0625, 0.03125, 0.125)
    };
    let omega = match id {
        0 => Vec3::new(0., 0.75, 0.),
        1 => Vec3::new(0., 0., 0.75),
        _ => Vec3::ZERO,
    };
    let q = if id == 0 {
        quat_y(0.75 * t)
    } else {
        quat_z(omega.z * t)
    };
    let wall = sys.body_mut(0).unwrap();
    assert!(wall.set_pose(Vec3::new(0., 0., -0.125) + drift * t, q));
    assert!(wall.set_velocity(drift));
    assert!(wall.set_angular_velocity_parent(omega));
    q
}

#[test]
fn rotating_walls_and_contact_couples_follow_the_compiled_system() {
    let mut csv = include_str!("multicore-resistance.csv").lines();
    let (mut worst, mut rows, mut contacts) = (0_f64, 0, 0);
    for id in 0..3 {
        let mut sys = scene(id);
        let count = if id == 1 { 2 } else { 1 };
        for step in 1..=if id == 2 { 4 } else { 64 } {
            let q = prescribe(&mut sys, id, step);
            let report = sys.step(DT).unwrap();
            let expected: Vec<f64> = csv
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            let what = format!("scene {id} step {step}");
            assert_eq!(
                expected[..3],
                [id as f64, step as f64, report.contacts as f64],
                "{what}"
            );
            let forces = sys.contact_forces().unwrap();
            let mut got = forces[..3].to_vec();
            push(
                &mut got,
                rotate(q, Vec3::new(forces[3], forces[4], forces[5])),
            );
            for i in 1..=2 {
                if i > count {
                    got.extend([0.; 9]);
                    continue;
                }
                let b = &sys.bodies()[i];
                for v in [b.position(), b.velocity(), omega_parent(b)] {
                    push(&mut got, v);
                }
            }
            got.extend(contact_columns(&sys, 1., true));
            compare(&got, &expected[3..], TOL, &what, &mut worst);
            rows += 1;
            contacts += report.contacts;
        }
    }
    assert_eq!(csv.next(), None);
    assert_eq!((rows, contacts), (132, 64 + 183 + 4));
    eprintln!("multicore resistance: {rows} rows, {contacts} contacts, largest error {worst:e}");
}

#[test]
fn zero_spinning_coefficient_leaves_the_twist_unprojected() {
    // In the SPINNING layout a zero spinning coefficient leaves the twist
    // impulse unclamped: the ball spinning at 0.75 rad/s about Z on the
    // static plane gets a twist couple although the coefficient is zero.
    let mut sys = scene(2);
    prescribe(&mut sys, 2, 1);
    sys.step(DT).unwrap();
    let n = sys.contacts().len();
    assert_eq!(n, 1);
    let twist = sys.impulses()[3 * n];
    assert!(twist.abs() > 1e-3, "twist impulse {twist}");
}

#[test]
fn rejected_pose_keeps_the_body() {
    let mut sys = scene(0);
    let before = sys.bodies()[0].clone();
    let wall = sys.body_mut(0).unwrap();
    assert!(!wall.set_pose(Vec3::new(0., f64::NAN, 0.), Quat::IDENTITY));
    assert!(!wall.set_pose(Vec3::ZERO, Quat::new(1., 1., 0., 0.)));
    assert!(!wall.set_pose(Vec3::ZERO, Quat::new(f64::INFINITY, 0., 0., 0.)));
    assert_eq!(sys.bodies()[0], before);
}
