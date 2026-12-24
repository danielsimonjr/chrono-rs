//! Universal or prismatic guide, universal joint and offset rod in a moving loop.
use chrono_rs::{
    joints::{Joint, Mode, Solver},
    math::Vec3,
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 1024.;

fn moving_loop(slider: bool) -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: if slider { 300 } else { 50 },
        tolerance: 0.,
        ..Default::default()
    }));
    for (mass, position) in [
        (2., Vec3::new(0., 0., 0.375)),
        (1., Vec3::new(0.625, -0.125, 0.125)),
        (3., Vec3::new(1.25, 0.25, -0.375)),
    ] {
        let mut b = Body::new(mass, position).unwrap();
        b.inertia = Vec3::new(0.5, 0.5, 0.5);
        b.velocity = Vec3::new(0.125, 0.25, -0.0625);
        world.add_body(b);
    }
    for (i, x) in [0.25, 1.].into_iter().enumerate() {
        let point = Vec3::new(x, 0.125, 0.);
        let link = if i == 0 && slider {
            Joint::prismatic(0, 1, point, Vec3::Z, world.bodies())
        } else {
            Joint::universal(i, i + 1, point, Vec3::X, Vec3::Y, world.bodies())
        };
        world.joints.push(link.unwrap());
    }
    world.joints.push(
        Joint::distance_at(
            0,
            2,
            Vec3::new(0., 0.25, 0.125),
            Vec3::new(1., 0.25, 0.5),
            1f64.hypot(0.375),
            Mode::Rod,
            world.bodies(),
        )
        .unwrap(),
    );
    world
}

#[test]
fn moving_closed_chain_matches_joint_wrenches_through_reversal() {
    compare(false, include_str!("joint-loop.csv"));
}

#[test]
fn sliding_guide_matches_both_marker_loads_and_constraint_work() {
    compare(true, include_str!("joint-slider-loop.csv"));
}

fn compare(slider: bool, trace: &str) {
    let mut world = moving_loop(slider);
    let mut rows = trace.lines();
    assert!(world.distance_reactions(2).is_none());
    assert!(world.prismatic_reactions(0).is_none());
    assert!(world.prismatic_reactions(1).is_none());
    let period = if slider { 128 } else { 256 };
    let mut work = 0.;
    for n in 1..=4 * period {
        let load = if slider {
            let sign = if (129..=384).contains(&n) { -1. } else { 1. };
            sign * Vec3::new(2., 0., 8.)
        } else if n <= period {
            8. * Vec3::Z
        } else if n <= 2 * period {
            -8. * Vec3::Z
        } else {
            Vec3::ZERO
        };
        world.body_mut(0).unwrap().apply_force(load);
        world.body_mut(2).unwrap().apply_force(-load);
        world.step(DT).unwrap();
        let first = if slider {
            let pair = world.prismatic_reactions(0).unwrap();
            let guide = world.prismatic_reaction(0).unwrap();
            assert_eq!(guide.force, pair[0].force);
            assert_eq!(guide.torque, pair[0].torque);
            let axis = world.bodies()[0].direction_to_world(Vec3::Z);
            assert!(axis.dot(guide.force).abs() < 1e-12);
            let delta = pair[1].anchor - pair[0].anchor;
            assert!(axis.cross(delta).norm() < 1e-5);
            assert!((pair[0].torque + pair[1].torque - delta.cross(guide.force)).norm() < 1e-12);
            for (r, body) in pair.iter().zip(world.bodies()) {
                work +=
                    DT * (r.force.dot(body.velocity) + r.center_torque.dot(body.angular_velocity));
            }
            pair
        } else {
            world.universal_reactions(0).unwrap()
        };
        let rod = world.distance_reactions(2).unwrap();
        let d = (rod[0].anchor - rod[1].anchor).norm();
        assert!((d - 1f64.hypot(0.375)).abs() < 1e-5);
        let tension = world.distance_reaction(2).unwrap();
        assert!((tension.abs() - rod[0].force.norm()).abs() < 1e-12);
        if n % 16 != 0 && n % period != 1 {
            continue;
        }
        let energy = world
            .bodies()
            .iter()
            .map(|b| {
                0.5 * b.mass() * b.velocity.norm_squared()
                    + 0.25 * b.angular_velocity.norm_squared()
            })
            .sum::<f64>();
        let mut values = vec![n as f64, world.time(), energy, d, tension];
        for pair in [first, world.universal_reactions(1).unwrap(), rod] {
            assert_eq!(pair[0].force, -pair[1].force);
            for r in pair {
                let shifted = r.torque + (r.anchor - r.center).cross(r.force);
                assert!((r.center_torque - shifted).norm() < 1e-12);
                for v in [r.anchor, r.force, r.torque] {
                    values.extend([v.x, v.y, v.z]);
                }
            }
        }
        if slider {
            values.push(work);
        }
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(values.len(), expected.len());
        for (i, (&x, y)) in values.iter().zip(expected).enumerate() {
            let tol = if i < 2 {
                0.
            } else if i == 59 {
                1e-12
            } else if i < 4 || (i >= 5 && (i - 5) % 9 < 3) {
                1e-10
            } else {
                1e-8
            };
            assert!((x - y).abs() <= tol, "step {n} field {i} {x} vs {y}");
        }
        if n == 2 * period {
            world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
            assert!(world.distance_reactions(2).is_none());
            assert!(world.prismatic_reactions(0).is_none());
        }
    }
    assert!(rows.next().is_none());
    let last_guide = world.prismatic_reactions(0);
    let last = world.distance_reactions(2).unwrap();
    assert!(world.step(-DT).is_err());
    world.body_mut(0).unwrap().position = Vec3::ZERO;
    assert_eq!(world.distance_reactions(2).unwrap(), last);
    assert_eq!(world.prismatic_reactions(0), last_guide);
    assert!(world.distance_reactions(1).is_none());
}

#[test]
fn coincident_slack_tether_returns_finite_zero_wrenches() {
    let mut world = System::new(Vec3::ZERO);
    for _ in 0..2 {
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    world.joints.push(Joint::Distance {
        a: 0,
        b: 1,
        length: 1.,
        mode: Mode::MaxDistance,
    });
    world.step(DT).unwrap();
    assert_eq!(world.distance_reaction(0), Some(0.));
    for r in world.distance_reactions(0).unwrap() {
        assert_eq!(r.force, Vec3::ZERO);
        assert_eq!(r.center_torque, Vec3::ZERO);
    }
}
