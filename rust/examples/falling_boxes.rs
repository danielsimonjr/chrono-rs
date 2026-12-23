//! Cost of the two rigid contact paths of `physics::System` on 1,000 boxes that fall onto a fixed floor
//! (ChSystemNSC defaults: envelope 0.03 m, margin 0.01 m, default material, Chrono PSOR): the default scalar mode, which is
//! the dispatch of ChCollisionSystemBullet with its persistent manifolds, and the analytic feature manifolds of the
//! multicore narrow phase (PRIMS). Run with `cargo run --release --example falling_boxes [steps]`; prints the wall
//! time per step, the contact count and the mean height of the boxes for both paths.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
};
use std::time::Instant;

const SIDE: usize = 10;
const DT: f64 = 0.01;

fn scene(mode: MeshContactMode) -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.mesh_contact_mode = mode;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_nsc(Some(Nsc::default())));
    let mut floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(8., 8., 1.)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    for i in 0..SIDE * SIDE * SIDE {
        let (x, y, z) = (i % SIDE, (i / SIDE) % SIDE, i / (SIDE * SIDE));
        let position = Vec3::new(
            0.3 * x as f64 - 1.35,
            0.3 * y as f64 - 1.35,
            0.15 + 0.3 * z as f64,
        );
        world.add_body(Body::cuboid(1., position, Vec3::new(0.2, 0.2, 0.2)).unwrap());
    }
    world
}

fn main() {
    let steps: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(200);
    for (name, mode) in [
        ("scalar (Bullet)", MeshContactMode::Scalar),
        ("auto (PRIMS)", MeshContactMode::Auto),
    ] {
        let mut world = scene(mode);
        let start = Instant::now();
        let mut contacts = 0;
        for _ in 0..steps {
            world.step(DT).unwrap();
            contacts = world.contact_reports().len();
        }
        let seconds = start.elapsed().as_secs_f64();
        let mean = world.bodies()[1..]
            .iter()
            .map(|b| b.position.z)
            .sum::<f64>()
            / (SIDE * SIDE * SIDE) as f64;
        println!(
            "{name}: {:.3} ms per step over {steps} steps, {contacts} contacts at the end, mean height {mean:.4} m",
            1e3 * seconds / steps as f64
        );
    }
}
