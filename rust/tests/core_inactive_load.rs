//! A load on an inactive body reads the velocity that body stores (ChLoadable::LoadableGetStateBlockVelLevel), while
//! the step keeps that body at rest. Reference: src/tests/rust/core-inactive-load.sh, which writes
//! rust/tests/core-inactive-load.csv and describes the four scenes: a fixed body with a stored velocity, a stored
//! angular velocity, both or none, joined to a free body by a ChLoadBodyBodyBushingGeneric. Columns: scene, step, then
//! for body 1 the position, velocity and angular velocity in world axes and the rotation (w, x, y, z). SI units.
//!
//! Tolerances, declared before the comparison. The bushing is evaluated as the compiled class leaves it
//! (`Bushing::compiled_quirks`), as the generator uses the real ChLoadBodyBodyBushingGeneric.
//! - 1e-11 absolute on every value of the scenes without a stored angular velocity (measured: 1.2e-25 and 1.9e-13).
//! - 1e-8 absolute with a stored angular velocity (measured: 2.6e-9 after 300 steps). The damping matrix of the step
//!   is a difference quotient over 1e-8 of `Q` (ChLoad.cpp:419), and the transport velocity of the spinning frame
//!   rounds differently in the two implementations: the quotients differ by about `eps |Q| / 1e-8`, as in
//!   loads_body_jacobian.rs. Measured after the first step of scene 2: R(7, 7) is 4.0000000645079581 in C++ and
//!   3.999999975690116 here, one rounding of |Q| = 3.98 over 1e-8; the other entries differ by 4.4e-8 or less. The
//!   first step differs by 1.8e-13 m/s (4.4e-11 of the velocity); the gap grows with the displacement.
use chrono_rs::{
    loads::Bushing,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

const TOLERANCE: f64 = 1e-11;
const SPIN_TOLERANCE: f64 = 1e-8;
const DT: f64 = 1e-3;
const TABLE: &str = include_str!("core-inactive-load.csv");

/// The world of one scene: a new System is a ChSystemNSC.
pub fn scene(id: usize) -> System {
    let mut world = System::new(Vec3::ZERO);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    if id == 0 || id == 1 {
        ground.velocity = Vec3::X * 0.5;
    }
    if id == 0 || id == 2 {
        ground.angular_velocity = Vec3::Z;
    }
    world.add_body(ground);
    let mut free = Body::new(1., Vec3::X).unwrap();
    if id == 3 {
        free.velocity = Vec3::Y * 0.2;
    }
    world.add_body(free);
    let (mut k, mut r) = ([[0.; 6]; 6], [[0.; 6]; 6]);
    for i in 0..3 {
        (k[i][i], r[i][i]) = (10., 4.);
    }
    let frame = Frame::new(Vec3::X, Quat::IDENTITY);
    let mut bushing = Bushing::new(0, 1, frame, k, r, world.bodies()).unwrap();
    bushing.compiled_quirks = true;
    world.add_bushing(bushing).unwrap();
    world
}

fn state(b: &Body) -> [f64; 13] {
    let (p, v, w, q) = (b.position, b.velocity, b.angular_velocity, b.orientation);
    [
        p.x, p.y, p.z, v.x, v.y, v.z, w.x, w.y, w.z, q.w, q.x, q.y, q.z,
    ]
}

#[test]
fn loads_read_the_stored_velocity_of_a_fixed_body() {
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let mut worst = [0f64; 4];
    for (id, worst) in worst.iter_mut().enumerate() {
        let mut world = scene(id);
        let stored = (
            world.bodies()[0].velocity,
            world.bodies()[0].angular_velocity,
        );
        let tolerance = if stored.1 == Vec3::ZERO {
            TOLERANCE
        } else {
            SPIN_TOLERANCE
        };
        for row in rows.iter().filter(|r| r[0] == id as f64) {
            let step = row[1] as usize;
            while world.time() < step as f64 * DT - 0.5 * DT {
                world.step(DT).unwrap();
            }
            for (k, (&x, &y)) in state(&world.bodies()[1]).iter().zip(&row[2..]).enumerate() {
                *worst = worst.max((x - y).abs());
                assert!(
                    (x - y).abs() < tolerance,
                    "scene {id} step {step} column {k}: {x} against {y}"
                );
            }
        }
        // The fixed body keeps its pose and its stored velocities.
        let ground = &world.bodies()[0];
        assert_eq!((ground.velocity, ground.angular_velocity), stored);
        assert_eq!(ground.position, Vec3::ZERO);
    }
    eprintln!("largest errors per scene: {worst:?}");
}
