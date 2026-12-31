//! ChLinkLockPrismatic::LimitZ on fixed, translated and moving guides.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::{checkpoint::Train, Shaft},
    solver::ChronoPsor,
};
const DT: f64 = 1. / 128.;
const LO: f64 = -1. / 32.;
const HI: f64 = 1. / 64.;

fn setup(scene: usize) -> (System, Vec3) {
    let mut w = System::new(-10. * Vec3::Y);
    assert!(w.set_nsc(Some(Nsc::default())));
    w.joint_solver = Solver::ChronoPsor;
    assert!(w.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 100,
        ..Default::default()
    }));
    assert!(w.set_max_penetration_recovery_speed(Some(0.5)));
    let (q, anchor) = if scene == 2 {
        (Quat::new(0.5, 0.5, 0.5, 0.5), 0.125 * Vec3::Y)
    } else {
        (Quat::IDENTITY, Vec3::ZERO)
    };
    let axis = q.rotate(Vec3::Z);
    let mut guide = Body::new(6., Vec3::ZERO).unwrap();
    guide.inertia = Vec3::new(2., 3., 4.);
    guide.fixed = scene != 3;
    guide.orientation = q;
    let mut slider = Body::new(2., Vec3::ZERO).unwrap();
    slider.velocity = axis * if scene == 1 { -1.25 } else { 1.25 };
    slider.orientation = q;
    slider.inertia = Vec3::new(0.25, 0.5, 1.);
    assert_eq!(slider.add_accumulator(), Some(0));
    w.add_body(guide);
    w.add_body(slider);
    w.joints
        .push(Joint::prismatic(0, 1, anchor, axis, w.bodies()).unwrap());
    (w, axis)
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn checkpoint_replays_loaded_stops() {
    for scene in [0, 1] {
        let (mut world, axis) = setup(scene);
        assert!(world.set_prismatic_limits(0, Some(LO), Some(HI)));
        let load = if scene == 0 { 128. } else { -128. };
        let advance = |w: &mut System| {
            let body = w.body_mut(1).unwrap();
            assert!(body.empty_accumulator(0));
            assert!(body.accumulate_force(0, load * axis, body.position, false));
            w.step(DT).unwrap();
            let rows = w.state_gather_reactions().unwrap();
            assert_eq!(rows.len(), 7);
            assert!(rows[6 - scene] > 0. && rows[5 + scene] == 0.);
            (w.body(1).unwrap().position, rows)
        };
        for _ in 0..8 {
            world.step(DT).unwrap();
        }
        advance(&mut world);
        let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        for _ in 0..8 {
            assert_eq!(advance(&mut world), advance(&mut restored));
        }
    }
}

#[test]
fn impacts_release_and_reactivation_match_chrono() {
    let mut rows = include_str!("joint-prismatic-limits.csv").lines();
    for scene in 0..6 {
        let (mut w, axis) = setup(scene);
        if scene == 5 {
            // The guide is fixed. Recover the offset slowly enough that
            // a transverse moment arm remains at the axial impact.
            w.body_mut(1).unwrap().position = Vec3::new(0.125, 0., HI);
        }
        let mut links = Couplings::default();
        let mut train = Train::default();
        if scene == 4 {
            train.shafts.push(Shaft {
                inertia: 0.5,
                speed: 1.25,
                ..Shaft::default()
            });
            links
                .add(
                    Coupling::Translation {
                        shaft: 0,
                        body: 1,
                        axis: Vec3::Z,
                        point: Vec3::ZERO,
                    },
                    &w,
                    &train,
                )
                .unwrap();
        }
        let min = (scene != 0).then_some(LO);
        let max = (scene != 1).then_some(HI);
        assert!(w.set_prismatic_limits(0, min, max));
        for step in 1..=24 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 34);
            if scene == 2 && step == 4 {
                assert!(w.set_prismatic_limits(0, None, None));
            }
            if scene == 2 && step == 6 {
                assert!(w.set_prismatic_limits(0, min, max));
            }
            let [lower, upper] = w.prismatic_limits(0).unwrap();
            let flags = u8::from(lower.is_some()) + 2 * u8::from(upper.is_some());
            let load = if (8..=16).contains(&step) ^ (scene == 1) {
                -128.
            } else {
                128.
            };
            assert_eq!(
                &row[..5],
                &[
                    scene as f64,
                    f64::from(step),
                    f64::from(step) * DT,
                    f64::from(flags),
                    load
                ]
            );
            let slider = w.body_mut(1).unwrap();
            let old = slider.velocity;
            assert!(slider.empty_accumulator(0));
            if scene == 4 {
                train.shafts[0].torque = load;
            } else {
                assert!(slider.accumulate_force(0, load * axis, slider.position, false));
            }
            if step == 2 || step == 6 {
                // restart immediately before impact or recovery
                if scene == 4 {
                    let saved = links.checkpoint(&w, &train).unwrap();
                    (links, w, train) = Couplings::restore(&saved).unwrap();
                } else {
                    let saved = w.checkpoint().unwrap();
                    w = System::from_checkpoint(&saved).unwrap();
                }
                assert_eq!(w.prismatic_limits(0), Some([lower, upper]));
            }
            let mut shaft = [0.; 3];
            let axial = if scene == 4 {
                let old_speed = train.shafts[0].speed;
                links.step(&mut w, &mut train, DT).unwrap();
                let load_on_slider = links
                    .shaft_body_state(0, &w, &train)
                    .unwrap()
                    .chrono_reaction
                    .unwrap()
                    .shaft;
                let s = &train.shafts[0];
                assert!((0.5 * (s.speed - old_speed) - DT * (load - load_on_slider)).abs() < 1e-12);
                shaft = [s.angle, s.speed, load_on_slider];
                load_on_slider
            } else {
                w.step(DT).unwrap();
                load
            };
            let guide = w.prismatic_reaction(0).unwrap();
            let [a, b] = w.prismatic_reactions(0).unwrap();
            assert_eq!(a.force, guide.force);
            assert_eq!(a.torque, guide.torque);
            assert_eq!(a.force, -b.force);
            let impulse = 2. * (w.body(1).unwrap().velocity - old);
            assert!((impulse - DT * (axis * axial - 20. * Vec3::Y - guide.force)).norm() < 1e-12);
            let mut values = Vec::new();
            for body in w.bodies() {
                for v in [body.position, body.velocity, body.angular_velocity] {
                    values.extend(xyz(v));
                }
            }
            values.extend(xyz(guide.force));
            values.extend(xyz(guide.torque));
            values.push(w.prismatic_travel(0).unwrap());
            values.push(w.prismatic_violation(0).unwrap());
            values.extend(shaft);
            assert_eq!(values.len(), row.len() - 5);
            for (i, value) in (5..).zip(values) {
                let tol = if (23..29).contains(&i) || i == 33 {
                    1e-10
                } else {
                    1e-13
                };
                assert!(
                    (value - row[i]).abs() <= tol,
                    "scene {scene}, step {step}, column {i}: {value} vs {}",
                    row[i]
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn bounds_and_failure_are_transactional() {
    let (mut w, _) = setup(0);
    let plain = w.checkpoint().unwrap();
    assert_eq!(w.prismatic_limits(0), Some([None, None]));
    assert!(w.set_prismatic_limits(0, Some(LO), Some(HI)));
    assert!(w.set_prismatic_limits(0, None, None));
    assert_eq!(w.checkpoint().unwrap(), plain);
    assert!(w.set_prismatic_limits(0, Some(0.), Some(0.)));
    w.step(DT).unwrap();
    assert_eq!(w.prismatic_travel(0), Some(0.));
    let saved = w.checkpoint().unwrap();
    let prior = w.prismatic_reactions(0);
    for (lo, hi) in [
        (Some(1.), Some(0.)),
        (Some(f64::NAN), None),
        (None, Some(f64::INFINITY)),
    ] {
        assert!(!w.set_prismatic_limits(0, lo, hi));
    }
    assert!(!w.set_prismatic_limits(1, None, None));
    assert!(w.prismatic_limits(1).is_none());
    assert!(w.step(0.).is_err());
    assert_eq!(w.prismatic_reactions(0), prior);
    assert_eq!(w.checkpoint().unwrap(), saved);
    w.joints[0] = Joint::spherical(0, 1, Vec3::ZERO, w.bodies()).unwrap();
    assert!(!w.set_prismatic_limits(0, Some(LO), None));
    assert!(w.prismatic_travel(0).is_none());
    assert!(w.prismatic_violation(0).is_none());
}

#[test]
fn invalid_raw_joint_cannot_advance_or_serialize() {
    let (mut world, _) = setup(0);
    assert!(world.set_prismatic_limits(0, Some(LO), Some(HI)));
    let good = world.joints[0];
    let saved = world.checkpoint().unwrap();
    for (lower, upper) in [
        (None, None),
        (Some(HI), Some(LO)),
        (Some(f64::NAN), Some(HI)),
    ] {
        let Joint::LimitedPrismatic { min, max, .. } = &mut world.joints[0] else {
            unreachable!();
        };
        *min = lower;
        *max = upper;
        assert!(world.checkpoint().is_none());
        assert!(world.step(DT).is_err());
        world.joints[0] = good;
        assert_eq!(world.checkpoint().unwrap(), saved);
    }
}
