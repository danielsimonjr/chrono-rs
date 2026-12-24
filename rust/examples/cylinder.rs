//! Compare the WebAssembly cylinder demo with a native simulation and
//! continue the Wasm checkpoint from t = 0.25 s.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::{env, f64::consts::FRAC_1_SQRT_2, fs};

const RADIUS: f64 = 0.12;
const HEIGHT: f64 = 0.123;
const DT: f64 = 0.0002;

fn scene() -> System {
    let mut world = System::new(-Vec3::Z * 9.81);
    world.set_spring_damper();
    assert!(world.set_friction(0.3, 0.1));
    let mut floor = Body::cuboid(1., -Vec3::Z * 0.1, Vec3::new(8., 2., 0.2)).unwrap();
    floor.fixed = true;
    world.add_body(floor);
    let cylinder = |center| Body::cylinder(1.5, center, RADIUS, HEIGHT).unwrap();
    let mut wheel = cylinder(Vec3::Z * (RADIUS + 0.01));
    wheel.orientation = Quat::new(FRAC_1_SQRT_2, -FRAC_1_SQRT_2, 0., 0.).normalized();
    wheel.velocity = Vec3::X * 1.5;
    world.add_body(wheel);
    world.add_body(cylinder(Vec3::new(0., 0.5, HEIGHT / 2. + 0.01)));
    world
}

fn sample(world: &mut System) -> [f64; 9] {
    let hits = world.contacts().unwrap();
    let count = |id| hits.iter().filter(|hit| hit.a == id || hit.b == id).count() as f64;
    let contacts = [count(1), count(2)];
    let wheel = world.body(1).unwrap();
    let speed = wheel.velocity.x;
    let spin = wheel.angular_velocity.y;
    [
        world.time(),
        wheel.position.x,
        wheel.position.z,
        speed,
        spin,
        speed - spin * RADIUS,
        world.body(2).unwrap().position.z,
        contacts[0],
        contacts[1],
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected cylinder.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected cylinder.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for i in 0..=10000 {
        if i > 0 {
            native.step(DT).unwrap();
        }
        if i > 1250 {
            replay.step(DT).unwrap();
        }
        if i % 50 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing cylinder sample").split(',');
        let reference = sample(&mut native);
        let resumed = (i >= 1250).then(|| sample(&mut replay));
        for (j, value) in reference.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(error < 1e-7, "step {i}, column {j}, {actual} vs {measured}");
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("201 cylinder samples, maximum absolute difference {worst:e}");
}
