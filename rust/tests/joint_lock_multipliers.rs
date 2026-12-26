//! Multipliers and reactions of ChLinkLockRevolute after each step (`System::link_reaction` on `Joint::lock_revolute`)
//! against the compiled hinge: a tilted hinge on a truss, a double pendulum, and the pendulum with a residual in its
//! second hinge. Reference: src/tests/rust/joint-lock-multipliers.sh.
//! Tolerance, relative above one: 1e-9 (measured 5.5e-10, native and Wasm): the multipliers are the impulses of the iterative solve
//! divided by the step, which multiplies their rounding by 1e3.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("joint-lock-multipliers.csv");
const TOL: f64 = 1e-9;
const DT: f64 = 1e-3;

fn world(scene: usize) -> System {
    let mut w = System::new(Vec3::new(0.5, 0.3, -9.81));
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    assert!(w.set_max_penetration_recovery_speed(Some(0.6)));
    w.joint_solver = Solver::ChronoPsor;
    let mut truss = Body::new(1., Vec3::ZERO).unwrap();
    truss.fixed = true;
    w.add_body(truss);
    let turn = |axis, angle| Quat::from_axis_angle(axis, angle);
    let mut b1 = Body::new(1.5, Vec3::new(0.4, 0.1, 0.1)).unwrap();
    b1.inertia = Vec3::new(0.02, 0.03, 0.04);
    b1.orientation = turn(Vec3::Y, 0.5);
    w.add_body(b1);
    let first = Frame::new(Vec3::new(0.1, 0., 0.2), turn(Vec3::new(0.6, 0.8, 0.), 0.7));
    let hinge = Joint::lock_revolute(1, 0, first, w.bodies()).unwrap();
    w.joints.push(hinge);
    if scene > 0 {
        let mut b2 = Body::new(3., Vec3::new(0.9, 0.2, 0.)).unwrap();
        b2.inertia = Vec3::new(0.2, 0.25, 0.3);
        b2.orientation = turn(Vec3::X, 0.3);
        w.add_body(b2);
        let second = Frame::new(
            Vec3::new(0.7, 0.1, 0.2),
            turn(Vec3::new(0.8, 0., 0.6), -1.1),
        );
        let hinge = Joint::lock_revolute(2, 1, second, w.bodies()).unwrap();
        w.joints.push(hinge);
        if scene == 2 {
            w.body_mut(2).unwrap().position = Vec3::new(0.9003, 0.1996, 0.);
        }
    }
    w
}

#[test]
fn a_hinge_keeps_the_multipliers_of_the_compiled_hinge() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 300);
    let mut worst = 0f64;
    for scene in 0..3 {
        let mut w = world(scene);
        assert!(w.link_reaction(0).is_none());
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let hinge = v[2] as usize;
            if hinge == 0 {
                w.step(DT).unwrap();
            }
            let reaction = w.link_reaction(hinge).unwrap();
            let mut got = reaction.multipliers.clone();
            assert_eq!(got.len(), 5);
            for load in &reaction.loads {
                let (f, t) = (load.force, load.torque);
                got.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            for (i, (g, e)) in got.iter().zip(&v[3..]).enumerate() {
                let error = (g - e).abs() / e.abs().max(1.);
                worst = worst.max(error);
                assert!(
                    error < TOL,
                    "scene {scene} step {} hinge {hinge} column {i}: {g} against {e}",
                    v[1]
                );
            }
        }
    }
    println!(
        "lock multipliers: {} rows, largest error {worst:e}",
        rows.len()
    );
}

/// A wheel that spins on its hinge against a rotational spring at the origin: the hinge carries the weight, 9.8 N along Y,
/// and nothing else. The compiled reaction after 60 steps is [-0, 9.8, -0, -0, -0].
#[test]
fn a_hinge_with_a_rotational_spring_carries_the_weight() {
    let mut w = System::new(Vec3::Y * -9.8);
    assert!(w.set_nsc(Some(Nsc::default())));
    w.joint_solver = Solver::ChronoPsor;
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    w.add_body(ground);
    let mut wheel = Body::new(1., Vec3::ZERO).unwrap();
    wheel.inertia = Vec3::new(0.2, 0.3, 0.45);
    wheel.angular_velocity = Vec3::Z * 130.;
    w.add_body(wheel);
    w.add_torsion(1, 0, Vec3::Z, 1., 0., 0.).unwrap();
    let hinge = Joint::lock_revolute(1, 0, Frame::IDENTITY, w.bodies()).unwrap();
    w.joints.push(hinge);
    for _ in 0..60 {
        w.step(DT).unwrap();
    }
    let got = &w.link_reaction(0).unwrap().multipliers;
    for (g, e) in got.iter().zip([0., 9.8, 0., 0., 0.]) {
        assert!((g - e).abs() < 1e-11, "{got:?}");
    }
    // The speed of the compiled wheel (rad/s).
    let speed = w.body(1).unwrap().angular_velocity.z;
    assert!((speed - 129.48900159700108).abs() < 1e-9, "{speed}");
}

/// The reaction is state of the last step only: a checkpoint drops it and the next step gives the same one.
#[test]
fn a_restored_world_gives_the_same_reaction_after_a_step() {
    let mut w = world(1);
    w.step(DT).unwrap();
    let mut other = System::from_checkpoint(&w.checkpoint().unwrap()).unwrap();
    assert!(other.link_reaction(1).is_none());
    w.step(DT).unwrap();
    other.step(DT).unwrap();
    for hinge in 0..2 {
        assert!(w.link_reaction(hinge).is_some());
        assert_eq!(w.link_reaction(hinge), other.link_reaction(hinge));
    }
}
