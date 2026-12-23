//! ChSystem::ManageSleepingBodies visits the links once per step in the order they were added (ChAssembly::linklist),
//! across joints, springs and torsion links. Reference: src/tests/rust/core-sleeping-order.sh, which writes
//! rust/tests/core-sleeping-order.csv and describes the scenes: bodies A and B asleep, C moving, a rod B-C and a
//! spring (ChLinkTSDA) or a torsion link (ChLinkRSDA) A-B, added in one order or the other. Columns: scene, step,
//! body, asleep, position, rotation (w, x, y, z), velocity and angular velocity in world axes. SI units.
//!
//! Tolerance, declared before the comparison: the sleep flags exactly, every other value 1e-11 absolute (the same
//! rod and PSOR solve as core_sleeping_joints.rs).
use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, Spring, System},
};

const TOLERANCE: f64 = 1e-11;
const DT: f64 = 1e-3;
const TABLE: &str = include_str!("core-sleeping-order.csv");

/// The world of one scene: a new System is a ChSystemNSC with the PSOR solver.
pub fn scene(id: usize) -> System {
    let mut world = System::new(Vec3::ZERO);
    world.set_sleeping_allowed(true);
    for i in 0..3 {
        world.add_body(Body::new(1., Vec3::X * i as f64).unwrap());
    }
    for i in 0..2 {
        world.body_mut(i).unwrap().sleep.asleep = true;
    }
    world.body_mut(2).unwrap().velocity = Vec3::Y * 0.5;
    let rod = Joint::Distance {
        a: 1,
        b: 2,
        length: 1.,
        mode: Mode::Rod,
    };
    let spring = |world: &mut System| {
        if id < 2 {
            let spring = Spring {
                a: 0,
                b: 1,
                local_a: Vec3::ZERO,
                local_b: Vec3::ZERO,
                rest_length: 1.,
                stiffness: 10.,
                damping: 1.,
            };
            world.add_link(spring).unwrap();
        } else {
            world.add_torsion(0, 1, Vec3::Z, 10., 1., 0.).unwrap();
        }
    };
    if id.is_multiple_of(2) {
        spring(&mut world);
        world.joints.push(rod);
    } else {
        world.joints.push(rod);
        spring(&mut world);
    }
    world
}

fn state(b: &Body) -> [f64; 13] {
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    [
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
    ]
}

#[test]
fn links_wake_bodies_in_the_order_they_were_added() {
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 4 * 40 * 3);
    let mut rows = rows.iter();
    for id in 0..4 {
        let mut world = scene(id);
        let mut worst = 0f64;
        for step in 1..=40 {
            if world.step(DT).is_err() {
                panic!("{id} {step} {:?}", world.step_failure());
            }
            for body in 0..3 {
                let b = world.body(body).unwrap();
                let row = rows.next().unwrap();
                let label = [id, step, body, usize::from(b.sleep.asleep)].map(|x| x as f64);
                assert_eq!(row[..4], label, "scene {id} step {step} body {body}");
                for (k, (&x, &y)) in state(b).iter().zip(&row[4..]).enumerate() {
                    worst = worst.max((x - y).abs());
                    assert!(
                        (x - y).abs() < TOLERANCE,
                        "scene {id} step {step} body {body} column {k}: {x} against {y}"
                    );
                }
            }
        }
        eprintln!("scene {id}: largest error {worst:e}");
    }
}
