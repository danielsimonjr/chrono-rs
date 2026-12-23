//! The default recovery clamp of the joint rows against src/tests/rust/joints-recovery-clamp.sh: with the linearized
//! implicit Euler, ChSystem clamps each C/dt of a link at its `max_penetration_recovery_speed`, 0.6 m/s by default
//! (ChSystem.cpp:1685-1687, ChLinkUniversal.cpp:284-289, ChLinkRevoluteSpherical.cpp:292, ChLinkLock.cpp:1033). A body on
//! a fixed ground starts 0.01 m off a universal, revolute-spherical, prismatic or revolute joint (C/dt = 10 m/s, clamped)
//! or 3.6e-4 m off it (below the clamp). Three steps of 1 ms with a PSOR solver of 2000 sweeps and tolerance zero. The
//! tolerance, declared before the comparison, is 1e-12 m and 1e-12 m/s absolute: the rows are linear in the offset.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("joints-recovery-clamp.csv");
const TOLERANCE: f64 = 1e-12;

fn world(scene: usize, recovery: Option<f64>) -> System {
    let mut w = System::new(Vec3::ZERO);
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    assert!(w.set_max_penetration_recovery_speed(recovery));
    w.joint_solver = Solver::ChronoPsor;
    let kind = scene % 4;
    let start = if kind == 1 {
        Vec3::new(0.5, 0., 0.)
    } else {
        Vec3::ZERO
    };
    let mut body = Body::new(2., start).unwrap();
    body.inertia = Vec3::new(0.1, 0.2, 0.3);
    w.add_body(body);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    w.add_body(ground);
    let b = w.bodies();
    let joint = match kind {
        0 => Joint::universal(0, 1, Vec3::ZERO, Vec3::X, Vec3::Y, b),
        1 => Joint::revolute_spherical(1, 0, Vec3::ZERO, Vec3::Z, start, b),
        2 => Joint::prismatic(0, 1, Vec3::ZERO, Vec3::Y, b),
        _ => Joint::lock_revolute(0, 1, Frame::IDENTITY, b),
    };
    w.joints.push(joint.unwrap());
    let offset = if scene < 4 {
        Vec3::new(0.01, 0., 0.)
    } else {
        Vec3::new(-3e-4, 0., 2e-4)
    };
    w.body_mut(0).unwrap().position = start + offset;
    w
}

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

#[test]
fn joint_rows_clamp_at_the_default_recovery_speed() {
    let rows = rows();
    assert_eq!(rows.len(), 24);
    let mut worst = 0f64;
    for scene in 0..8 {
        let mut w = world(scene, None);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            w.step(1e-3).unwrap();
            let b = &w.bodies()[0];
            let mut actual = vec![w.time()];
            for u in [b.position, b.velocity, b.angular_velocity] {
                actual.extend([u.x, u.y, u.z]);
            }
            for (i, (a, e)) in actual.iter().zip(&v[2..]).enumerate() {
                worst = worst.max((a - e).abs());
                assert!(
                    (a - e).abs() < TOLERANCE,
                    "scene {scene} step {} field {i}: {a} vs {e}",
                    v[1]
                );
            }
        }
    }
    println!("joints-recovery-clamp: 24 steps, largest error {worst:e}");
}

/// An explicit recovery speed replaces the default: 0.2 m/s moves the body by 0.2 mm in a step; zero holds it.
#[test]
fn an_explicit_recovery_speed_replaces_the_default() {
    for kind in 0..4 {
        for (limit, travel) in [(0.2, 2e-4), (0., 0.)] {
            let mut w = world(kind, Some(limit));
            let x = w.bodies()[0].position.x;
            w.step(1e-3).unwrap();
            let moved = x - w.bodies()[0].position.x;
            assert!((moved - travel).abs() < 1e-15, "kind {kind}: {moved}");
        }
    }
}
