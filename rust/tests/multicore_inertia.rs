//! Replays src/tests/rust/multicore-inertia.sh with `SystemNsc`: a free box
//! with a full inertia tensor in gyroscopic motion, a glancing ball impact
//! on it and a coupled impact of three balls with rolling and spinning
//! resistance, each a compiled ChSystemMulticoreNSC run.
#[path = "common/multicore_replay.rs"]
mod replay;

use chrono_rs::math::Vec3;
use chrono_rs::multicore_contact::system::SystemNsc;
use chrono_rs::multicore_contact::Mode;
use replay::{
    body, compare, contact_columns, cuboid, material, normalized, omega_parent, push, rotate,
    sphere, system,
};

/// Largest absolute difference of any column (N, N·m, m, m/s, rad/s,
/// N·s), declared before the comparison; it leaves room for the rounding
/// of `GetAngVelParent`, formed here as R ω of the body-frame value.
const TOL: f64 = 1e-12;
const DT: f64 = 1. / 256.;

fn scene(id: usize) -> SystemNsc {
    let spinning = id == 2;
    let mode = if spinning {
        Mode::Spinning
    } else {
        Mode::Sliding
    };
    let mut sys = system(mode, if spinning { 12 } else { 0 });
    let mat = material(1. / 64.);
    let q = normalized(9., 1., 2., -3.);
    let (p, v) = (
        Vec3::new(0.125, -0.125, 0.25),
        Vec3::new(0.125, -0.125, 0.25),
    );
    let cube = body(
        3.,
        Vec3::new(1.25, 1.5, 1.875),
        Vec3::new(0.09375, -0.125, 0.0625),
        p,
        q,
        v,
        Vec3::new(0.75, -0.375, 0.625),
    );
    sys.add_body(cube, &[(cuboid(Vec3::new(1.25, 1., 0.125)), mat)])
        .unwrap();
    let local = [
        Vec3::new(-0.5, 0.25, if id == 0 { 3. } else { 0.625 }),
        Vec3::new(0.5, 0.25, 0.625),
        Vec3::new(0.25, -0.25, -0.625),
    ];
    let speed = [
        Vec3::new(0.25, 0.125, -1.),
        Vec3::new(-0.25, 0., -0.75),
        Vec3::new(0., 0.125, 1.),
    ];
    for i in 0..if spinning { 3 } else { 1 } {
        let mass = 1. + 0.5 * i as f64;
        let w = Vec3::new(0.5, 1., if i == 0 { 0.75 } else { -1. });
        let ball = body(
            mass,
            Vec3::new(1., 1., 1.) * (0.1 * mass),
            Vec3::ZERO,
            p + rotate(q, local[i]),
            chrono_rs::math::Quat::IDENTITY,
            v + rotate(q, speed[i]),
            w,
        );
        sys.add_body(ball, &[(sphere(0.5), mat)]).unwrap();
    }
    sys
}

#[test]
fn full_tensor_box_and_glancing_impacts_follow_the_compiled_system() {
    let mut csv = include_str!("multicore-inertia.csv").lines();
    let (mut worst, mut rows, mut contacts) = (0_f64, 0, 0);
    for id in 0..3 {
        let mut sys = scene(id);
        for step in 1..=48 {
            let incoming = sys.bodies()[0].rotation();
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
                rotate(incoming, Vec3::new(forces[3], forces[4], forces[5])),
            );
            let b = &sys.bodies()[0];
            push(&mut got, b.position());
            let r = b.rotation();
            got.extend([r.w, r.x, r.y, r.z]);
            push(&mut got, b.velocity());
            push(&mut got, omega_parent(b));
            for b in &sys.bodies()[1..] {
                for v in [b.position(), b.velocity(), omega_parent(b)] {
                    push(&mut got, v);
                }
            }
            got.extend(contact_columns(&sys, 1., id == 2));
            compare(&got, &expected[3..], TOL, &what, &mut worst);
            rows += 1;
            contacts += report.contacts;
        }
    }
    assert_eq!(csv.next(), None);
    assert_eq!(rows, 144);
    assert!(contacts > 0);
    eprintln!("multicore inertia: {rows} rows, {contacts} contacts, largest error {worst:e}");
}

#[test]
fn free_box_conserves_its_angular_momentum_between_contacts() {
    // Scene 0 before the ball arrives: no contact, so the world angular
    // momentum R J ω of the box changes only by the integration error.
    let mut sys = scene(0);
    let momentum = |sys: &SystemNsc| {
        let b = &sys.bodies()[0];
        let w = b.angular_velocity_local();
        let j = [
            [1.25, 0.09375, -0.125],
            [0.09375, 1.5, 0.0625],
            [-0.125, 0.0625, 1.875],
        ];
        let l = Vec3::new(
            j[0][0] * w.x + j[0][1] * w.y + j[0][2] * w.z,
            j[1][0] * w.x + j[1][1] * w.y + j[1][2] * w.z,
            j[2][0] * w.x + j[2][1] * w.y + j[2][2] * w.z,
        );
        rotate(b.rotation(), l)
    };
    let start = momentum(&sys);
    for _ in 0..8 {
        assert_eq!(sys.step(DT).unwrap().contacts, 0);
    }
    let drift = momentum(&sys) - start;
    assert!(drift.norm() < 1e-3 * start.norm(), "drift {drift:?}");
    assert!(drift.norm() > 0.);
}
