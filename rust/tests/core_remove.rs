//! ChSystem::RemoveBody and RemoveLink during a simulation, and the item counts of ChSystem. Reference:
//! src/tests/rust/core-remove.sh, which writes rust/tests/core-remove.csv and describes the bodies, the links and the
//! step of each change. Columns: step, body, GetNumBodies, GetNumBodiesActive, GetNumBodiesSleeping,
//! GetNumBodiesFixed, GetNumLinks, asleep, position, rotation (w, x, y, z), velocity and angular velocity in world
//! axes. SI units. The bodies have the same indices in both programs, because a removed body keeps its index here.
//!
//! Tolerance, declared before the comparison: the counts and the flag exactly, every other value 1e-11 absolute.
use chrono_rs::{
    joints::{Joint, Mode},
    loads::{BodyLoad, Modulation},
    math::Vec3,
    physics::{Body, Spring, System},
};

const TOLERANCE: f64 = 1e-11;
const DT: f64 = 2e-3;
const TABLE: &str = include_str!("core-remove.csv");

fn body(mass: f64, inertia: f64, position: Vec3, radius: f64) -> Body {
    let mut body = Body::new(mass, position).unwrap();
    body.inertia = Vec3::new(inertia, inertia, inertia);
    body.radius = radius;
    body
}

fn push(body: usize) -> BodyLoad {
    BodyLoad {
        body,
        vector: Vec3::X,
        local: false,
        point: None,
        point_local: false,
        reaction: None,
        modulation: Modulation::Constant(1.),
        compiled_frame: None,
    }
}

/// The scene without sleeping, whose checkpoints are supported. No body falls asleep in this run: the spherical mate
/// wakes body 7 before the first step.
fn awake() -> System {
    let mut world = scene();
    world.set_sleeping_allowed(false);
    world.body_mut(7).unwrap().sleep.asleep = false;
    world
}

fn scene() -> System {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.set_sleeping_allowed(true);
    let mut floor = Body::cuboid(1., Vec3::new(2., 0., -0.1), Vec3::new(8., 4., 0.2)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    let mut cube = Body::cuboid(2., 0.2 * Vec3::Z, Vec3::new(0.4, 0.4, 0.4)).unwrap();
    cube.inertia = Vec3::new(0.05, 0.05, 0.05);
    world.add_body(cube);
    world.add_body(body(1., 0.02, Vec3::new(0.05, 0.02, 0.6), 0.2));
    world.add_body(body(1., 0.02, Vec3::new(0.1, 0.02, 0.9), 0.1));
    for id in 4..=7 {
        world.add_body(body(1., 0.02, Vec3::new(id as f64 - 2., 0., 1.), 0.));
    }
    world.body_mut(6).unwrap().angular_velocity = 2. * Vec3::Z;
    world.body_mut(7).unwrap().sleep.asleep = true;
    let floor = Vec3::new(2., 0., -0.1);
    world.joints.push(Joint::DistanceAt {
        a: 0,
        b: 4,
        local_a: Vec3::new(1.5, 0., 1.5) - floor,
        local_b: Vec3::ZERO,
        length: 0.5f64.hypot(0.5),
        mode: Mode::Rod,
    });
    world
        .add_link(Spring {
            a: 0,
            b: 5,
            local_a: Vec3::new(3., 0., 2.) - floor,
            local_b: Vec3::ZERO,
            rest_length: 0.9,
            stiffness: 200.,
            damping: 2.,
        })
        .unwrap();
    world.add_torsion(0, 6, Vec3::Z, 3., 0.1, 0.).unwrap();
    let ball = Joint::lock_spherical(0, 7, Vec3::new(5., 0.3, 1.), world.bodies()).unwrap();
    world.joints.push(ball);
    world
}

fn change(world: &mut System, step: usize) {
    match step {
        11 => assert!(world.remove_joint(1)),
        21 => assert!(world.remove_body(3)),
        31 => assert!(world.remove_joint(0)),
        36 => assert!(world.remove_spring(0)),
        41 => assert!(world.remove_torsion(0)),
        46 => assert!(world.remove_body(1)),
        51 => assert_eq!(
            world.add_body(body(1., 0.02, Vec3::new(1., 0., 0.1), 0.1)),
            8
        ),
        56 => assert!(world.remove_body(4)),
        _ => {}
    }
}

fn replay(restore_at: Option<usize>) -> f64 {
    let mut world = if restore_at.is_some() {
        awake()
    } else {
        scene()
    };
    let mut worst = 0f64;
    let mut last = 0;
    for line in TABLE.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let (step, id) = (row[0] as usize, row[1] as usize);
        if step != last {
            change(&mut world, step);
            if restore_at == Some(step) {
                world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
            }
            world.step(DT).unwrap();
            last = step;
        }
        let counts = world.body_counts();
        let b = world.body(id).unwrap();
        let flags = [
            counts.total(),
            counts.active,
            counts.sleeping,
            counts.fixed,
            world.link_count(),
            usize::from(b.sleep.asleep),
        ];
        assert_eq!(flags.map(|n| n as f64), row[2..8], "step {step}, body {id}");
        let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
        let values = [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ];
        for (value, expected) in values.iter().zip(&row[8..]) {
            let error = (value - expected).abs();
            assert!(error <= TOLERANCE, "step {step}, body {id}: {error:e}");
            worst = worst.max(error);
        }
    }
    assert_eq!(last, 80);
    worst
}

#[test]
fn removals_match_chrono() {
    println!("largest error {:e}", replay(None));
}

#[test]
fn a_checkpoint_keeps_the_removals() {
    for step in [11, 21, 31, 36, 41, 46, 56, 70] {
        replay(Some(step));
    }
}

#[test]
fn removed_items_are_gone_and_the_others_keep_their_indices() {
    let mut world = awake();
    world.body_mut(4).unwrap().set_name("bob");
    assert_eq!(world.search_body("bob"), Some(4));
    let before = world.checkpoint().unwrap();
    // A body with a link, an unknown body and unknown links are refused without a change.
    for id in [0, 4, 5, 6, 7, 9, usize::MAX] {
        assert!(!world.remove_body(id), "body {id}");
    }
    assert!(!world.remove_joint(2) && !world.remove_spring(1) && !world.remove_torsion(1));
    assert_eq!(world.checkpoint().unwrap(), before);
    assert!(world.remove_joint(0) && !world.remove_joint(0));
    assert!(world.remove_spring(0) && !world.remove_spring(0));
    assert!(world.remove_torsion(0) && !world.remove_torsion(0));
    let load = push(3);
    assert_eq!(world.add_load(load), Some(0));
    assert!(!world.remove_body(3));
    for id in [4, 5, 6] {
        assert!(world.remove_body(id) && !world.remove_body(id));
        assert!(world.body(id).is_none() && world.body_mut(id).is_none());
        assert!(world.bodies()[id].is_removed());
        assert!(!world.set_collision_enabled(id, true));
        assert!(!world.set_collision_filter(id, 1, 1));
    }
    assert_eq!(world.search_body("bob"), None);
    assert_eq!((world.body_counts().total(), world.link_count()), (5, 1));
    // The record of the removals survives, with a removed link between a fixed and a removed body.
    let saved = world.checkpoint().unwrap();
    let restored = System::from_checkpoint(&saved).unwrap();
    assert_eq!(restored.checkpoint().unwrap(), saved);
    assert!(restored.body(5).is_none());
    assert_eq!(
        (restored.body_counts(), restored.link_count()),
        (world.body_counts(), 1)
    );
    // A removed body is not a partner for new items and has no mass.
    assert_eq!(world.add_load(push(5)), None);
    assert!(world.add_torsion(0, 5, Vec3::Z, 1., 0., 0.).is_err());
    assert!(Joint::lock_spherical(1, 5, Vec3::X, world.bodies()).is_none());
    let mass = chrono_rs::composite::aggregate(world.bodies())
        .unwrap()
        .mass;
    assert!((mass - 6.).abs() < 1e-12, "{mass}");
    world.step(DT).unwrap();
}

#[test]
fn clear_keeps_the_time_and_the_settings() {
    let mut world = scene();
    world.gravity = Vec3::new(1., 2., 3.);
    for _ in 0..3 {
        world.step(DT).unwrap();
    }
    let time = world.time();
    world.clear();
    assert_eq!((world.time(), world.gravity), (time, Vec3::new(1., 2., 3.)));
    assert!(world.sleeping_allowed() && world.nsc().is_some());
    assert_eq!((world.body_counts().total(), world.link_count()), (0, 0));
    assert_eq!(world.add_body(body(1., 1., Vec3::ZERO, 0.)), 0);
    world.step(DT).unwrap();
    assert!((world.body(0).unwrap().velocity - DT * world.gravity).norm() < 1e-15);
}

#[test]
fn a_removed_link_does_not_wake_a_body() {
    for kind in 0..3 {
        for removed in [false, true] {
            let mut world = System::new(Vec3::ZERO);
            world.add_body(body(1., 1., Vec3::ZERO, 0.));
            world.add_body(body(1., 1., Vec3::X, 0.));
            world.body_mut(1).unwrap().velocity = Vec3::Y;
            match kind {
                0 => {
                    let ball = Joint::lock_spherical(0, 1, Vec3::X, world.bodies()).unwrap();
                    world.joints.push(ball);
                    assert!(!removed || world.remove_joint(0));
                }
                1 => {
                    world.add_spring(0, 1, 1., 1., 0.).unwrap();
                    assert!(!removed || world.remove_spring(0));
                }
                _ => {
                    world.add_torsion(0, 1, Vec3::Z, 1., 0., 0.).unwrap();
                    assert!(!removed || world.remove_torsion(0));
                }
            }
            // A restored system does not know the order in which its links were added.
            let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
            for mut world in [world, restored] {
                world.set_sleeping_allowed(true);
                world.body_mut(0).unwrap().sleep.asleep = true;
                world.step(DT).unwrap();
                let asleep = world.body(0).unwrap().sleep.asleep;
                assert_eq!(asleep, removed, "link kind {kind}");
            }
        }
    }
}

#[test]
fn a_fixed_sleeping_body_counts_as_fixed() {
    // ChAssembly::Setup (ChAssembly.cpp:690-696) tests IsFixed before IsSleeping.
    let mut sys = System::new(Vec3::ZERO);
    sys.set_sleeping_allowed(true);
    let id = sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
    sys.add_body(Body::new(1., Vec3::X).unwrap());
    let body = sys.body_mut(id).unwrap();
    body.fixed = true;
    body.sleep.asleep = true;
    let counts = sys.body_counts();
    assert_eq!(
        [counts.active, counts.sleeping, counts.fixed, counts.total()],
        [1, 0, 1, 2]
    );
}
