//! ChLinkUniversal pendulums from utest_JOINT_universal.cpp and an offset case.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

const DT: f64 = 5e-4;

#[test]
fn rotated_universal_pendulums_and_signed_wrenches() {
    let mut rows = include_str!("joint-universal.csv").lines();
    let gravity = -9.80665 * Vec3::Z;
    for (scene, rotation) in [
        Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
        Quat::from_axis_angle(Vec3::Y, FRAC_PI_2),
        Quat::from_axis_angle(Vec3::X, FRAC_PI_4),
    ]
    .into_iter()
    .enumerate()
    {
        let mut world = System::new(gravity);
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
        let (point, arm) = if scene == 2 {
            (Vec3::new(1., 2., 3.), Vec3::new(0.25, 0., -2.))
        } else {
            (Vec3::ZERO, -2. * Vec3::Z)
        };
        let mut mass = Body::new(1., point + rotation.rotate(arm)).unwrap();
        mass.orientation = rotation;
        mass.inertia = Vec3::new(0.1, 0.1, 0.04);
        world.add_body(mass);
        let x = rotation.rotate(Vec3::X);
        world.joints.push(
            Joint::universal(0, 1, point, x, rotation.rotate(Vec3::Y), world.bodies()).unwrap(),
        );
        assert!(world.universal_reaction(0).is_none());
        assert!(world.prismatic_reaction(0).is_none());
        let mut replay: Option<System> = None;
        for step in 1..=1000 {
            let incoming = world.body(1).unwrap().velocity;
            world.step(DT).unwrap();
            let b = world.body(1).unwrap();
            let q = b.orientation;
            let v = b.velocity;
            let w = b.angular_velocity;
            let p = b.position;
            let y = q.rotate(Vec3::Y);
            let offset = p - q.rotate(arm) - point;
            let perpendicularity = x.dot(y);
            assert!(offset.norm() < 1.4e-6);
            assert!(perpendicularity.abs() < 5e-8);
            let load = world.universal_reaction(0).unwrap();
            let f = load.force;
            let t = load.torque;
            assert!((f + (v - incoming) / DT - gravity).norm() < 1e-9);
            assert!(t.dot(x).abs() < 1e-12 && t.dot(y).abs() < 1e-12);
            if step == 500 {
                let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
                assert!(restored.universal_reaction(0).is_none());
                replay = Some(restored);
            } else if let Some(other) = &mut replay {
                other.step(DT).unwrap();
                assert_eq!(other.body(1).unwrap().moving_frame(), b.moving_frame());
                assert_eq!(other.universal_reaction(0), Some(load));
            }
            if step != 1 && step % 20 != 0 {
                continue;
            }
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
                offset.x,
                offset.y,
                offset.z,
                perpendicularity,
                f.x,
                f.y,
                f.z,
                t.x,
                t.y,
                t.z,
            ];
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), values.len());
            for (i, (actual, expected)) in values.into_iter().zip(row).enumerate() {
                let tolerance = match i {
                    0..=1 => 0.,
                    10..=15 => 1e-10,
                    20..=22 => 2e-8,
                    23..=25 => 1e-9,
                    _ => 1e-12,
                };
                assert!(
                    (actual - expected).abs() <= tolerance,
                    "scene {scene}, step {step}, field {i}: {actual} vs {expected}"
                );
            }
        }
        assert!(world.prismatic_reaction(0).is_none());
        assert!(world.universal_reaction(1).is_none());
        let last = world.universal_reaction(0);
        // Align the two axes after a good solve. The dot row is now singular.
        world.body_mut(1).unwrap().orientation =
            rotation * Quat::from_axis_angle(Vec3::Z, -FRAC_PI_2);
        assert!(world.step(DT).is_err());
        assert_eq!(world.universal_reaction(0), last);
    }
    assert!(rows.next().is_none());
}
