//! Replay a weld (`Joint::weld_at`) whose frame-2 body turns, against a compiled ChLinkMateFix (scenes 0 and 2) and
//! ChLinkLockLock (scenes 1 and 3): body 1 is moved by under 0.6 mm and turned by under 1 mrad after the weld is set
//! up, so the residual, expressed in the axes of body 2, gains -omega_2 x C while it decays. Scenes 0 and 1 spin body 2
//! at 3 rad/s on a ChLinkLockRevolute under gravity; scenes 2 and 3 let both bodies tumble free. 150 steps of 1 ms
//! with the linearized implicit Euler and a PSOR solver of 2000 sweeps with tolerance zero, as in the C++. Scenes 4 and
//! 5 repeat scenes 0 and 2 with `Joint::lock_spherical` against ChLinkLockSpherical and ChLinkMateSpherical.
//! Scenes 6, 7 and 8 repeat the tumbling scene (ChLinkLockLock, ChLinkMateFix, ChLinkLockSpherical) with ten times the
//! offset, so every row exceeds the recovery clamp of 0.6 per second; body 2 is turned against the world axes of the
//! markers, so these scenes fail when the rows use the axes of body 2 in place of the axes of marker 2.
//! The tolerance, declared before the comparison, is 1e-11 relative to the larger of one and the expected value.
//! `System::link_reaction` gives GetReaction1 and GetReaction2 of each class in world axes (each load about the marker
//! of its body), as the C++ scatters the multipliers through the Jacobians at the end of the step.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("joint-weld-turning.csv");
const TOLERANCE: f64 = 1e-11;
/// The reactions are the multipliers of the iterative solve divided by the step, which carries the rounding of the
/// solved velocities times 1/dt: 1e-9 relative.
const REACTION: f64 = 1e-9;

/// Truss 0, body 1 and body 2; the hinge (scenes 0, 1 and 4) and the weld or ball joint last.
fn world(scene: usize) -> System {
    let offset = if scene >= 6 { 10. } else { 1. };
    let hinged = scene < 2 || scene == 4;
    let gravity = if hinged {
        Vec3::new(0., -9.81, 0.)
    } else {
        Vec3::ZERO
    };
    let mut w = System::new(gravity);
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    // ChSystem clamps each C/dt at max_penetration_recovery_speed, 0.6 by default.
    assert!(w.set_max_penetration_recovery_speed(Some(0.6)));
    w.joint_solver = Solver::ChronoPsor;
    let mut truss = Body::new(1., Vec3::ZERO).unwrap();
    truss.fixed = true;
    w.add_body(truss);
    let (p1, p2, q1, q2, omega, point) = if hinged {
        (
            Vec3::new(0.5, 0.2, 0.),
            Vec3::new(0.1, 0., 0.),
            Quat::IDENTITY,
            Quat::IDENTITY,
            Vec3::new(0., 0., 3.),
            Vec3::new(0.4, 0.1, 0.05),
        )
    } else {
        (
            Vec3::new(0.3, -0.2, 0.1),
            Vec3::ZERO,
            Quat::from_axis_angle(Vec3::Y, 0.5),
            Quat::from_axis_angle(Vec3::X, 0.3),
            Vec3::new(1., 2., 5.),
            Vec3::new(0.1, 0., 0.2),
        )
    };
    let mut b1 = Body::new(1.5, p1).unwrap();
    b1.inertia = Vec3::new(0.02, 0.03, 0.04);
    b1.orientation = q1;
    w.add_body(b1);
    let mut b2 = Body::new(3., p2).unwrap();
    b2.inertia = Vec3::new(0.2, 0.25, 0.3);
    b2.orientation = q2;
    w.add_body(b2);
    if hinged {
        let hinge = Joint::lock_revolute(2, 0, Frame::new(Vec3::ZERO, Quat::IDENTITY), w.bodies());
        w.joints.push(hinge.unwrap());
    }
    let joint = if scene < 4 || scene == 6 || scene == 7 {
        Joint::weld_at(1, 2, point, w.bodies())
    } else {
        Joint::lock_spherical(1, 2, point, w.bodies())
    };
    w.joints.push(joint.unwrap());
    let centre = if hinged { Vec3::ZERO } else { p2 };
    let b1 = w.body_mut(1).unwrap();
    b1.position = p1 + Vec3::new(4e-4, -3e-4, 2e-4) * offset;
    b1.orientation = q1 * Quat::from_axis_angle(Vec3::new(0.6, 0., 0.8), 9e-4 * offset);
    b1.angular_velocity = omega;
    b1.velocity = omega.cross(p1 - centre);
    let b2 = w.body_mut(2).unwrap();
    b2.angular_velocity = omega;
    b2.velocity = omega.cross(p2 - centre);
    w
}

fn same_sign(q: Quat, reference: &[f64]) -> [f64; 4] {
    let q = [q.w, q.x, q.y, q.z];
    let dot: f64 = q.iter().zip(reference).map(|(a, b)| a * b).sum();
    q.map(|v| if dot < 0. { -v } else { v })
}

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

#[test]
fn replays_the_cpp_welds() {
    let rows = rows();
    assert_eq!(rows.len(), 1350);
    let (mut worst, mut worst_reaction) = (0f64, 0f64);
    for scene in 0..9 {
        let mut w = world(scene);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let step = v[1] as usize;
            w.step(1e-3).unwrap();
            let mut actual = vec![w.time()];
            let mut expected = vec![v[2]];
            for (k, i) in [1, 2].into_iter().enumerate() {
                let b = &w.bodies()[i];
                let at = 3 + 13 * k;
                actual.extend([b.position.x, b.position.y, b.position.z]);
                actual.extend(same_sign(b.orientation, &v[at + 3..at + 7]));
                actual.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
                let omega = b.angular_velocity;
                actual.extend([omega.x, omega.y, omega.z]);
                expected.extend(&v[at..at + 13]);
            }
            // GetReaction1 and GetReaction2 in world axes: the force and torque on each body about its own marker.
            let joint = usize::from(scene < 2 || scene == 4);
            let loads = w.link_reaction(joint).unwrap().loads;
            for (k, load) in loads.iter().enumerate() {
                let at = 29 + 6 * k;
                let (f, t) = (load.force, load.torque);
                for (j, (a, e)) in [f.x, f.y, f.z, t.x, t.y, t.z]
                    .into_iter()
                    .zip(&v[at..at + 6])
                    .enumerate()
                {
                    let error = (a - e).abs() / e.abs().max(1.);
                    worst_reaction = worst_reaction.max(error);
                    assert!(
                        error < REACTION,
                        "scene {scene} step {step} reaction {k} field {j}: {a} vs {e}"
                    );
                }
            }
            for (i, (a, e)) in actual.iter().zip(&expected).enumerate() {
                let error = (a - e).abs() / e.abs().max(1.);
                worst = worst.max(error);
                assert!(
                    error < TOLERANCE,
                    "scene {scene} step {step} field {i}: {a} vs {e}"
                );
            }
        }
    }
    println!(
        "joint-weld-turning: {} samples, largest error {worst:e}, reactions {worst_reaction:e}",
        rows.len()
    );
}

#[test]
fn weld_at_rejects_bad_pairs() {
    let w = world(2);
    let point = Vec3::new(0.1, 0., 0.2);
    for make in [Joint::weld_at, Joint::lock_spherical] {
        assert!(make(1, 1, point, w.bodies()).is_none());
        assert!(make(1, 9, point, w.bodies()).is_none());
        assert!(make(1, 2, Vec3::new(f64::NAN, 0., 0.), w.bodies()).is_none());
    }
    let mut fixed = world(2);
    fixed.body_mut(1).unwrap().fixed = true;
    fixed.body_mut(2).unwrap().fixed = true;
    assert!(Joint::weld_at(1, 2, point, fixed.bodies()).is_none());
    assert!(Joint::lock_spherical(1, 2, point, fixed.bodies()).is_none());
}

/// The marker orientations of both joint kinds survive a checkpoint: the restored
/// world takes the same next step to the last bit, and a cut file is refused.
#[test]
fn checkpoints_keep_the_markers() {
    for scene in [2, 5] {
        let mut w = world(scene);
        w.step(1e-3).unwrap();
        let bytes = w.checkpoint().unwrap();
        // Anchored subtags 5 and 6: every cut file is refused.
        for n in 0..bytes.len() {
            assert!(System::from_checkpoint(&bytes[..n]).is_none());
        }
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.joints, w.joints);
        w.step(1e-3).unwrap();
        restored.step(1e-3).unwrap();
        for (a, b) in w.bodies().iter().zip(restored.bodies()) {
            assert_eq!((a.position, a.orientation), (b.position, b.orientation));
            assert_eq!(
                (a.velocity, a.angular_velocity),
                (b.velocity, b.angular_velocity)
            );
        }
    }
}

/// Checkpoints written before `Rotation::LockFixed` and the stale setpoint residual existed (the code at commit
/// 13ffe166): one row per scene with the scene number, the checkpoint bytes in hex and the 39 bits of the three body
/// states after one more step of 1 ms. Scene 0 holds a `Joint::weld` (anchored subtag 2), scene 1 a `Joint::prismatic`,
/// scenes 2 to 4 an angle drive with the drive tags 7, 11 and 12, scene 5 a linear position drive with a setpoint law
/// (tag 10). The bytes are those of that commit. The states of scenes 2 to 4 are those of the present motor row, which
/// holds the tilt of the hinge and moves them by one or two units in the last place. A reader must take the same next
/// step to the last bit, and refuse every cut file.
const BEFORE: &str = include_str!("checkpoints-before-lock-fixed.txt");

#[test]
fn checkpoints_written_before_lock_fixed_take_the_same_step() {
    let state = |w: &System| -> Vec<u64> {
        w.bodies()
            .iter()
            .flat_map(|b| {
                let (p, q, v, o) = (b.position, b.orientation, b.velocity, b.angular_velocity);
                [
                    p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, o.x, o.y, o.z,
                ]
            })
            .map(f64::to_bits)
            .collect()
    };
    let mut scenes = 0;
    for line in BEFORE.lines() {
        let fields: Vec<&str> = line.split(',').collect();
        let hex = fields[1];
        let bytes: Vec<u8> = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect();
        let expected: Vec<u64> = fields[2..].iter().map(|x| x.parse().unwrap()).collect();
        let mut w = System::from_checkpoint(&bytes).unwrap();
        w.step(1e-3).unwrap();
        assert_eq!(state(&w), expected, "scene {}", fields[0]);
        for n in 0..bytes.len() {
            assert!(System::from_checkpoint(&bytes[..n]).is_none());
        }
        scenes += 1;
    }
    assert_eq!(scenes, 6);
}
