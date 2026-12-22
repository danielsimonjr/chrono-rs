//! ChLinkLockPulley against the C++ link with the belt length held. The C++ class sets
//! deltaC.pos to minus the belt length, but ChLinkLockLock::UpdateTime resets it to zero
//! in the same update, so the generator restores the belt length in UpdateTime and
//! nothing else (see src/tests/rust/joint-lock-pulley.sh). The table holds the multiplier
//! read through IntStateGatherReactions and the loads from the momentum change.
//! Tolerances: pose and velocity 3e-11 absolute, looser than the 1e-11 of the other joint replays.
//! The belt constraint is C = n.(P - Q) + length, which is zero up to rounding (about 1e-16 m).
//! The solver divides C by the step, so each step carries a velocity bias of about 2e-13 m/s that
//! differs between the C++ marker frames and the direct vector form, and 300 steps can add up to
//! 6e-11. The worst observed error is 1.05e-11. A multiplier or load is mass * dv / dt, so its
//! tolerance is the velocity tolerance times the largest mass over the step (2 kg / 5e-4 s),
//! plus 1e-11 relative.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const DT: f64 = 5e-4;
const G: f64 = -9.80665;

struct Scene {
    q: [Quat; 2],
    x: [Vec3; 2],
    shaft: [Vec3; 2],
    shaft_rot: [Quat; 2],
    radius: [f64; 2],
    fixed_second: bool,
    velocity: [Vec3; 2],
    spin: [Vec3; 2],
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn about(x: f64, y: f64, z: f64, angle: f64) -> Quat {
    Quat::from_axis_angle(v(x, y, z).normalized(), angle)
}

fn scenes() -> [Scene; 3] {
    let id = Quat::new(1., 0., 0., 0.);
    [
        Scene {
            q: [about(1., 0., 0., 0.05); 2],
            x: [Vec3::ZERO, v(1.0, 0.1, 0.05)],
            shaft: [v(0.02, 0., 0.01), v(0., -0.03, 0.)],
            shaft_rot: [id, id],
            radius: [0.3, 0.2],
            fixed_second: false,
            velocity: [v(0.1, 0., 0.), v(0., 0.05, 0.)],
            spin: [v(0., 0., 2.), v(0., 0., -1.)],
        },
        Scene {
            q: [id, about(0., 1., 0., 0.4)],
            x: [Vec3::ZERO, v(0.9, 0.2, 0.1)],
            shaft: [Vec3::ZERO, v(0.01, 0., 0.02)],
            shaft_rot: [id, id],
            radius: [0.25, 0.4],
            fixed_second: true,
            velocity: [v(0., 0., 0.1), Vec3::ZERO],
            spin: [v(0.1, 0.2, 1.5), Vec3::ZERO],
        },
        Scene {
            q: [about(1., 2., 3., 0.7), about(0., 1., 1., -0.5)],
            x: [v(0.1, 0., 0.2), v(0.8, -0.4, 0.3)],
            shaft: [v(0., 0.02, 0.), v(0.03, 0., 0.)],
            shaft_rot: [about(1., 0., 0., 0.3), about(0., 1., 0., -0.2)],
            radius: [0.3, 0.3],
            fixed_second: false,
            velocity: [v(0., 0.1, 0.), v(0.05, 0., 0.)],
            spin: [v(0.5, 0., 1.), v(0., 0.3, -0.5)],
        },
    ]
}

fn build(s: &Scene, gravity: f64) -> System {
    let mut world = System::new(Vec3::new(0., 0., gravity));
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 300,
        tolerance: DT * 1e-4,
        ..Default::default()
    }));
    for i in 0..2 {
        let mut body = Body::new([2., 1.][i], s.x[i]).unwrap();
        let inertia = [0.15, 0.08][i];
        body.orientation = s.q[i];
        body.inertia = v(inertia, inertia, inertia);
        body.fixed = i == 1 && s.fixed_second;
        if !body.fixed {
            body.velocity = s.velocity[i];
            body.angular_velocity = s.spin[i];
        }
        world.add_body(body);
    }
    let point = |i: usize| s.x[i] + s.q[i].rotate(s.shaft[i]);
    let axis = |i: usize| s.q[i].rotate(s.shaft_rot[i].rotate(Vec3::Z));
    let joint = Joint::pulley(
        0,
        1,
        point(0),
        axis(0),
        point(1),
        axis(1),
        s.radius[0],
        s.radius[1],
        world.bodies(),
    )
    .unwrap();
    world.joints.push(joint);
    world
}

fn tolerance(i: usize, expected: f64) -> f64 {
    if i <= 1 {
        0.
    } else if i <= 28 {
        3e-11
    } else {
        3e-11 * 2. / DT + 1e-11 * expected.abs()
    }
}

#[test]
fn replays_the_cpp_pulley_and_its_reactions() {
    let mut rows = include_str!("joint-lock-pulley.csv").lines();
    let (mut worst, mut worst_load) = (0_f64, 0_f64);
    let mut failures = Vec::new();
    for (scene, s) in scenes().iter().enumerate() {
        let mut world = build(s, G);
        assert!(world.link_reaction(0).is_none());
        let mut replay: Option<System> = None;
        for step in 1..=300 {
            let incoming: Vec<(Vec3, Quat)> = (0..2)
                .map(|i| {
                    let b = world.body(i).unwrap();
                    (b.velocity, b.orientation)
                })
                .collect();
            world.step(DT).unwrap();
            let reaction = world.link_reaction(0).unwrap().clone();
            assert_eq!(reaction.multipliers.len(), 1);
            if step == 150 {
                let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
                assert!(restored.link_reaction(0).is_none());
                replay = Some(restored);
            } else if let Some(other) = &mut replay {
                other.step(DT).unwrap();
                assert_eq!(
                    other.body(0).unwrap().moving_frame(),
                    world.body(0).unwrap().moving_frame()
                );
                assert_eq!(other.link_reaction(0), Some(&reaction));
            }
            let mut loads = Vec::new();
            for (i, &(v0, q0)) in incoming.iter().enumerate() {
                let b = world.body(i).unwrap();
                if b.fixed {
                    loads.extend([Vec3::ZERO; 2]);
                    continue;
                }
                let force = reaction.loads[i].force;
                let torque = q0.conjugate().rotate(reaction.loads[i].center_torque);
                let mass = b.mass();
                let m_force = (b.velocity - v0) * (mass / DT) - Vec3::new(0., 0., G * mass);
                assert!((force - m_force).norm() < 1e-8 * (1. + m_force.norm()));
                loads.extend([force, torque]);
            }
            if step != 1 && step % 6 != 0 {
                continue;
            }
            let mut values = vec![scene as f64, f64::from(step), world.time()];
            for i in 0..2 {
                let b = world.body(i).unwrap();
                let q = b.orientation;
                values.extend([b.position.x, b.position.y, b.position.z]);
                values.extend([q.w, q.x, q.y, q.z]);
                values.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
                values.extend([
                    b.angular_velocity.x,
                    b.angular_velocity.y,
                    b.angular_velocity.z,
                ]);
            }
            values.extend(reaction.multipliers.iter().copied());
            for l in loads {
                values.extend([l.x, l.y, l.z]);
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), values.len());
            let mut bad = Vec::new();
            for (i, (actual, expected)) in values.into_iter().zip(row).enumerate() {
                let error = (actual - expected).abs();
                if (2..=28).contains(&i) {
                    worst = worst.max(error);
                } else if i > 28 {
                    worst_load = worst_load.max(error);
                }
                if error > tolerance(i, expected) {
                    bad.push(format!("field {i}: {actual} vs {expected}"));
                }
            }
            if !bad.is_empty() {
                failures.push(format!("scene {scene}, step {step}: {}", bad.join("; ")));
            }
        }
    }
    assert!(rows.next().is_none());
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!("joint_lock_pulley native worst error: state {worst:e}, loads {worst_load:e}");
        eprintln!("{} failing samples", failures.len());
    }
    assert!(
        failures.is_empty(),
        "{}",
        failures[..failures.len().min(5)].join("\n")
    );
}

/// Equal radii, parallel shafts along Z at (0,0,0) and (1,0,0): the belt runs along X at
/// y = 0.3, so the tangent point of body A moves at vx - 0.3 wz and that of body B at the same
/// expression. One row, so the solver is exact. Linear momentum is conserved with no gravity.
#[test]
fn the_belt_keeps_equal_tangent_speeds_and_the_momentum() {
    let id = Quat::new(1., 0., 0., 0.);
    let s = Scene {
        q: [id, id],
        x: [Vec3::ZERO, v(1., 0., 0.)],
        shaft: [Vec3::ZERO; 2],
        shaft_rot: [id, id],
        radius: [0.3, 0.3],
        fixed_second: false,
        velocity: [v(0.4, 0., 0.), Vec3::ZERO],
        spin: [Vec3::ZERO; 2],
    };
    let mut world = build(&s, 0.);
    world.step(DT).unwrap();
    let (a, b) = (world.body(0).unwrap(), world.body(1).unwrap());
    let tangent_a = a.velocity.x - 0.3 * a.angular_velocity.z;
    let tangent_b = b.velocity.x - 0.3 * b.angular_velocity.z;
    assert!(
        (tangent_a - tangent_b).abs() < 1e-12,
        "{tangent_a} {tangent_b}"
    );
    let momentum = a.velocity * 2. + b.velocity;
    assert!((momentum - v(0.8, 0., 0.)).norm() < 1e-12);
    // The belt force changes the spin, so the constraint is not trivially satisfied.
    assert!(a.angular_velocity.z.abs() > 1e-3);
}

#[test]
fn rejects_invalid_definitions_and_keeps_the_state() {
    let all = scenes();
    let s = &all[0];
    let world = build(s, G);
    let bodies = world.bodies();
    let (p, z) = (v(0., 0., 0.), Vec3::Z);
    let far = v(1., 0., 0.);
    assert!(Joint::pulley(0, 0, p, z, far, z, 0.3, 0.2, bodies).is_none());
    assert!(Joint::pulley(0, 2, p, z, far, z, 0.3, 0.2, bodies).is_none());
    assert!(Joint::pulley(0, 1, p, z, far, z, 0., 0.2, bodies).is_none());
    assert!(Joint::pulley(0, 1, p, z, far, z, 0.3, -0.2, bodies).is_none());
    assert!(Joint::pulley(0, 1, p, z, far, z, f64::NAN, 0.2, bodies).is_none());
    assert!(Joint::pulley(0, 1, p, Vec3::ZERO, far, z, 0.3, 0.2, bodies).is_none());
    assert!(Joint::pulley(0, 1, p, z, v(f64::NAN, 0., 0.), z, 0.3, 0.2, bodies).is_none());
    // Shafts closer than the radius difference have no open belt: the step fails and the
    // last reaction stays.
    let mut world = build(s, G);
    world.step(DT).unwrap();
    let last = world.link_reaction(0).cloned();
    let before = world.body(0).unwrap().moving_frame();
    let tight = Joint::pulley(0, 1, p, z, v(0.1, 0., 0.), z, 1., 0.2, world.bodies()).unwrap();
    world.joints[0] = tight;
    assert!(world.step(DT).is_err());
    assert_eq!(world.link_reaction(0).cloned(), last);
    assert_eq!(world.body(0).unwrap().moving_frame(), before);
}
