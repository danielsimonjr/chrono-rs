//! Sleeping with links (ChSystem::ManageSleepingBodies, ChLinkBase::IsRequiringWaking) in the step of
//! `physics::System`. Reference: src/tests/rust/core-sleeping-joints.sh, which writes
//! rust/tests/core-sleeping-joints.csv. Columns: scene, step, body, asleep, position, rotation (w, x, y, z), velocity
//! and angular velocity in world axes. SI units.
use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, System},
};

const TOLERANCE: f64 = 1e-11;
const DT: f64 = 1e-3;
const TABLE: &str = include_str!("core-sleeping-joints.csv");

fn rod() -> Joint {
    Joint::Distance {
        a: 0,
        b: 1,
        length: 1.,
        mode: Mode::Rod,
    }
}

/// The world of one scene and its step count: a new System is a ChSystemNSC with the PSOR solver.
fn scene(id: usize) -> (System, usize) {
    let mut world = System::new(Vec3::ZERO);
    world.set_sleeping_allowed(true);
    for i in 0..2 {
        world.add_body(Body::new(1., Vec3::X * i as f64).unwrap());
    }
    match id {
        0 => {
            for i in 0..2 {
                world.body_mut(i).unwrap().velocity = Vec3::X * 0.05;
            }
        }
        1 => {
            world.body_mut(0).unwrap().sleep.asleep = true;
            world.body_mut(1).unwrap().velocity = Vec3::Y * 0.5;
        }
        _ => {
            world.body_mut(0).unwrap().fixed = true;
            world.body_mut(1).unwrap().velocity = Vec3::Y * 0.02;
        }
    }
    world.joints.push(rod());
    (world, if id == 1 { 300 } else { 800 })
}

fn state(b: &Body) -> [f64; 13] {
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn replay(id: usize, rows: &[Vec<f64>]) -> f64 {
    let (mut world, steps) = scene(id);
    let mut rows = rows.iter();
    let mut worst = 0f64;
    for step in 1..=steps {
        if world.step(DT).is_err() {
            panic!("{id} {step} {:?}", world.step_failure());
        }
        for body in usize::from(id == 2)..2 {
            let b = world.body(body).unwrap();
            let row = rows.next().expect("a table row");
            let label = [id, step, body, usize::from(b.sleep.asleep)].map(|x| x as f64);
            assert_eq!(row[..4], label, "scene {id} step {step} body {body}");
            for (k, (&x, &y)) in state(b).iter().zip(&row[4..]).enumerate() {
                let error = (x - y).abs();
                worst = worst.max(error);
                assert!(
                    error <= TOLERANCE,
                    "scene {id} step {step} body {body} column {k}: {x} vs {y}"
                );
            }
        }
    }
    assert!(rows.next().is_none(), "scene {id}: rows left over");
    worst
}

#[test]
fn links_wake_bodies_as_chsystem() {
    let rows = rows();
    assert_eq!(rows.len(), 3000);
    for id in 0..3 {
        let block: Vec<Vec<f64>> = rows.iter().filter(|r| r[0] == id as f64).cloned().collect();
        let worst = replay(id, &block);
        println!("scene {id}: {} rows, largest error {worst:e}", block.len());
    }
}

#[test]
fn a_guide_keeps_its_body_awake_as_a_link_to_the_ground() {
    // A guide holds its body to the world, a fixed body: the link clears the candidate, so a slow body stays awake.
    let mut world = System::new(Vec3::ZERO);
    world.set_sleeping_allowed(true);
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.velocity = Vec3::X * 0.01;
    world.add_body(body.clone());
    world.joints.push(Joint::Guide {
        body: 0,
        origin: Vec3::ZERO,
        axis: Vec3::X,
    });
    for _ in 0..800 {
        world.step(DT).unwrap();
    }
    assert!(!world.body(0).unwrap().sleep.asleep);
    // Without the guide the same body falls asleep after 0.6 s.
    let mut free = System::new(Vec3::ZERO);
    free.set_sleeping_allowed(true);
    free.add_body(body);
    for _ in 0..800 {
        free.step(DT).unwrap();
    }
    assert!(free.body(0).unwrap().sleep.asleep);
}

#[test]
fn a_rejected_step_with_sleeping_links_leaves_the_state_unchanged() {
    let (mut world, _) = scene(1);
    world.body_mut(1).unwrap().sleep.min_speed = f32::NAN;
    assert!(world.step(DT).is_err());
    assert!(world.body(0).unwrap().sleep.asleep);
    assert_eq!(world.body(1).unwrap().position, Vec3::X);
    assert_eq!(world.time(), 0.);
}

#[test]
fn a_joint_to_an_asleep_body_stays_in_the_solve() {
    // Sleeping not allowed: no pass wakes body 0, which the rod holds as a fixed body, so body 1 circles it.
    let (mut world, _) = scene(1);
    world.set_sleeping_allowed(false);
    for _ in 0..100 {
        world.step(DT).unwrap();
    }
    let (a, b) = (world.body(0).unwrap(), world.body(1).unwrap());
    assert!(a.sleep.asleep);
    assert_eq!(a.position, Vec3::ZERO);
    assert!(((b.position - a.position).norm() - 1.).abs() < 1e-3);
    assert!(b.position.y > 0.04);
}
