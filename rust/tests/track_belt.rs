//! Prescribed belt, external shoe loads and gravity via track-drive.sh.
use chrono_rs::{
    driveline::track::{M113Track, ShoeLoad, TrackBelt},
    math::Vec3,
};

const DT: f64 = 0.000125;
const GRAVITY: Vec3 = Vec3::new(0., 0., -9.81);

#[test]
fn both_chains_follow_cpp_belt_loads_and_reactions() {
    let mut rows = include_str!("track-belt.csv").lines();
    let mut peaks = [0_f64; 5];
    for (side, shaft) in [600., 120.].into_iter().enumerate() {
        let mut rig = M113Track::new(side == 0, 0.055, 8.).unwrap();
        let mut height = if side == 0 { -0.5828 } else { -0.6058 };
        let (mut supports, mut contacts) = (0, 0);
        for step in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 67);
            assert_eq!(&row[..2], &[side as f64, f64::from(step)]);
            let belt = TrackBelt {
                span: [-3.055, -0.92],
                height,
                velocity: if step <= 32 {
                    Vec3::new(-1.2, 0., 0.4)
                } else {
                    Vec3::new(0.85, 0., -0.55)
                },
                friction: if step <= 32 { 0.4 } else { 0.925 },
            };
            assert_eq!(
                &row[44..48],
                &[
                    height,
                    belt.velocity.x,
                    belt.velocity.z,
                    f64::from(belt.friction as f32)
                ]
            );
            let old = rig.state().clone();
            let loads = rig.belt_loads(DT, belt).unwrap();
            assert_eq!(rig.state(), &old);
            let active = loads.iter().filter(|l| l.force.z > 0.).count();
            supports += active;
            assert_eq!(row[48], active as f64);
            let mut force = Vec3::ZERO;
            let mut torque = 0.;
            for load in &loads {
                force += load.force;
                torque += (load.point.cross(load.force) + load.moment).y;
                assert!(
                    load.force.x.abs()
                        <= f64::from(belt.friction.min(0.8) as f32) * load.force.z + 1e-12
                );
            }
            let state = rig.step_loaded(DT, shaft, GRAVITY, &loads).unwrap();
            contacts += state.contacts;
            assert_eq!(state.contacts as f64, row[3]);
            let mut check = |i: usize, actual: f64, group: usize| {
                let error = (actual - row[i]).abs();
                peaks[group] = peaks[group].max(error);
                assert!(
                    error < [1e-12, 5e-10, 1e-6, 1e-4, 1e-7][group],
                    "{side}/{step} column {i}: {actual} vs {}",
                    row[i]
                );
            };
            check(2, state.time, 0);
            check(4, state.shaft_speed, 1);
            check(5, state.angle, 0);
            check(6, state.speed, 1);
            check(7, state.gear_force.x, 2);
            check(8, state.gear_force.z, 2);
            check(9, state.gear_torque, 2);
            check(10, state.chassis_force.x, 2);
            check(11, state.chassis_force.z, 2);
            for (k, i) in [0, 42, 49, 56].into_iter().enumerate() {
                let shoe = state.shoes[i];
                let j = 12 + 8 * k;
                check(j, shoe.frame.position.x, 0);
                check(j + 1, shoe.frame.position.z, 0);
                check(j + 2, shoe.velocity.x, 1);
                check(j + 3, shoe.velocity.z, 1);
                check(j + 4, shoe.speed, 1);
                check(j + 5, shoe.contact_force.x, 2);
                check(j + 6, shoe.contact_force.z, 2);
                check(j + 7, shoe.tension, 3);
            }
            check(49, force.x, 4);
            check(50, force.z, 4);
            check(51, torque, 4);
            for (k, i) in [42, 49, 56].into_iter().enumerate() {
                let l = loads[i];
                let j = 52 + 5 * k;
                check(j, l.point.x, 0);
                check(j + 1, l.point.z, 0);
                check(j + 2, l.force.x, 4);
                check(j + 3, l.force.z, 4);
                check(j + 4, l.moment.y, 4);
            }
            let mut impulse = Vec3::ZERO;
            for (a, b) in state.shoes.iter().zip(old.shoes) {
                impulse += (a.velocity - b.velocity - GRAVITY * DT) * 18.02;
            }
            // Shoe pins are internal to the loop. The two remaining loads
            // are belt force and the opposite of the tooth force on the gear.
            assert!((impulse - (force - state.gear_force) * DT).norm() < 1e-9);
            height += DT * belt.velocity.z;
        }
        assert_eq!((supports, contacts), [(825, 152), (285, 156)][side]);
    }
    assert!(rows.next().is_none());
    println!("Belt peak position, speed, gear loads, tension, external wrench errors {peaks:?}");
}

#[test]
fn load_equivalence_and_transactional_rejection() {
    let mut world = M113Track::new(true, 0.055, 8.).unwrap();
    let mut other = world.clone();
    let mut loads = vec![ShoeLoad::default(); 63];
    assert_eq!(
        world.step(DT, 5.),
        other.step_loaded(DT, 5., Vec3::ZERO, &loads)
    );
    let point = world.state().shoes[48].frame.position;
    let f = Vec3::new(150., 0., 300.);
    let offset = Vec3::new(0.02, 0., -0.03);
    loads[48] = ShoeLoad {
        point: point + offset,
        force: f,
        moment: Vec3::ZERO,
    };
    let moved = world.step_loaded(DT, 0., GRAVITY, &loads).unwrap().shoes[48];
    loads[48] = ShoeLoad {
        point,
        force: f,
        moment: offset.cross(f),
    };
    let direct = other.step_loaded(DT, 0., GRAVITY, &loads).unwrap().shoes[48];
    assert!((moved.speed - direct.speed).abs() < 1e-12);
    let before = world.state().clone();
    assert!(world.step_loaded(DT, 0., GRAVITY, &loads[..62]).is_none());
    assert!(world.step_loaded(DT, 0., Vec3::Y, &loads).is_none());
    for invalid in [
        ShoeLoad {
            force: Vec3::Y,
            ..loads[48]
        },
        ShoeLoad {
            moment: Vec3::X,
            ..loads[48]
        },
        ShoeLoad {
            point: point + Vec3::Y,
            ..loads[48]
        },
        ShoeLoad {
            force: Vec3::new(f64::NAN, 0., 0.),
            ..loads[48]
        },
        ShoeLoad {
            moment: Vec3::new(0., f64::INFINITY, 0.),
            ..loads[48]
        },
        ShoeLoad {
            point: Vec3::new(f64::MAX, point.y, 0.),
            ..loads[48]
        },
    ] {
        loads[62] = invalid;
        assert!(world.step_loaded(DT, 0., GRAVITY, &loads).is_none());
        assert_eq!(world.state(), &before);
    }
    let belt = TrackBelt {
        span: [-3., -1.],
        height: -0.58,
        velocity: Vec3::X,
        friction: 0.6,
    };
    for bad in [
        TrackBelt {
            span: [-1., -3.],
            ..belt
        },
        TrackBelt {
            height: f64::NAN,
            ..belt
        },
        TrackBelt {
            velocity: Vec3::Y,
            ..belt
        },
        TrackBelt {
            friction: -1.,
            ..belt
        },
    ] {
        assert!(world.belt_loads(DT, bad).is_none());
    }
    assert_eq!(world.state(), &before);
}
