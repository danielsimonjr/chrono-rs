//! Replay mesh-contact.mjs. A solid sphere slides and spins up in a
//! triangulated V-groove. Its two contact patches cross several seams.
use chrono_rs::{
    geometry::CollisionMesh,
    math::{Quat, Vec3},
    physics::{Body, System},
    surface::TriangleMesh,
};
use std::{env, fs};

const TRACK: &str = "
v 0 -0.4 0.3
v 0 0 0
v 0 0.4 0.3
v 0.4 -0.4 0.3
v 0.4 0 0
v 0.4 0.4 0.3
v 0.8 -0.4 0.3
v 0.8 0 0
v 0.8 0.4 0.3
v 1.2 -0.4 0.3
v 1.2 0 0
v 1.2 0.4 0.3
f 1 4 5 2
f 2 5 6 3
f 4 7 8 5
f 5 8 9 6
f 7 10 11 8
f 8 11 12 9";

const DT: f64 = 0.001;
const G: f64 = 9.81;
const DOWN: Vec3 = Vec3::new(99. / 101., 0., -20. / 101.);
const UP: Vec3 = Vec3::new(20. / 101., 0., 99. / 101.);
const RADIUS: f64 = 0.125;
const ARM: f64 = 0.8 * RADIUS;
const INERTIA: f64 = 0.4 * RADIUS * RADIUS; // 1 kg solid sphere
const INITIAL: f64 = 0.65;

fn scene() -> System {
    let mut world = System::new(-G * Vec3::Z);
    world.set_spring_damper();
    // One merged patch per groove face: the analytic contact of the spring-damper law.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_friction(0.25, 0.015));
    let mut track = Body::new(1., Vec3::ZERO).unwrap();
    track.fixed = true;
    track.mesh = Some(CollisionMesh::new(TriangleMesh::from_obj(TRACK).unwrap()).unwrap());
    track.orientation = Quat::new(10., 0., 1., 0.).normalized();
    world.add_body(track);
    // Each contact normal projects 0.8 onto UP. Preload the two springs
    // to balance the weight perpendicular to the channel.
    let depth = G * UP.z / (1.6 * world.contact_stiffness);
    let center = 0.025 * DOWN + (RADIUS - depth) / 0.8 * UP;
    let mut ball = Body::new(1., center).unwrap();
    ball.radius = RADIUS;
    ball.inertia = Vec3::new(INERTIA, INERTIA, INERTIA);
    ball.velocity = INITIAL * DOWN;
    world.add_body(ball);
    world
}

fn sample(world: &System, count: usize) -> [f64; 10] {
    let ball = world.body(1).unwrap();
    let speed = ball.velocity.dot(DOWN);
    let spin = ball.angular_velocity.y;
    let load = world.contact_load(1).unwrap();
    // The same friction impulse slows translation and increases spin.
    let free_speed = INITIAL - G * DOWN.z * world.time();
    assert!((speed + INERTIA * spin / ARM - free_speed).abs() < 1e-9);
    [
        world.time(),
        ball.position.dot(DOWN),
        ball.position.dot(UP),
        speed,
        spin,
        speed - ARM * spin,
        load.force.dot(UP),
        load.force.dot(DOWN),
        load.torque.y,
        count as f64,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected mesh-contact.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected mesh-contact.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for step in 0..=1000 {
        if step > 0 {
            native.step(DT).unwrap();
        }
        if step > 500 {
            replay.step(DT).unwrap();
        }
        let count = native.contacts().unwrap().len();
        assert_eq!(count, 2, "step {step}");
        if step % 25 != 0 {
            continue;
        }
        // The first post-restart step recomputes the contact loads.
        let resumed = (step > 500).then(|| {
            let n = replay.contacts().unwrap().len();
            sample(&replay, n)
        });
        let mut fields = rows.next().expect("missing mesh contact sample").split(',');
        for (j, value) in sample(&native, count).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(
                    error < 1e-8,
                    "step {step}, column {j}, {actual} vs {measured}"
                );
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 mesh contact samples, maximum absolute difference {worst:e}");
}
