//! Compare hertz.mjs with the native two-sphere impact and resume the
//! WebAssembly checkpoint during compression, at the middle CSV sample.
use chrono_rs::{
    math::Vec3,
    physics::{Body, HertzMaterial, System},
};
use std::{env, fs};

const DT: f64 = 3e-5;
const ELASTICITY: HertzMaterial = HertzMaterial {
    young: 2e5,
    poisson: 0.3_f32 as f64,
};

fn scene() -> System {
    let mut world = System::new(Vec3::ZERO);
    // The closed form uses the radius of the sphere pair (the analytic path).
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_hertz(true));
    for sign in [1., -1.] {
        let mut ball = Body::new(1., (sign * 0.625) * Vec3::Y).unwrap();
        ball.radius = 0.5;
        ball.inertia = Vec3::new(0.1, 0.1, 0.1);
        ball.velocity = -sign * Vec3::Y;
        ball.material.friction = Some(f64::from(0.3_f32));
        ball.material.restitution = Some(0.5);
        ball.hertz_material = ELASTICITY;
        world.add_body(ball);
    }
    world
}

fn sample(world: &System) -> [f64; 6] {
    let a = world.body(0).unwrap();
    let b = world.body(1).unwrap();
    let load = world.contact_load(0).unwrap().force;
    assert_eq!(a.position, -b.position);
    assert_eq!(a.velocity, -b.velocity);
    assert_eq!(load, -world.contact_load(1).unwrap().force);
    [
        world.time(),
        a.position.y,
        a.velocity.y,
        (1. - (a.position.y - b.position.y)).max(0.),
        load.y,
        a.kinetic_energy() + b.kinetic_energy(),
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let saved = fs::read(args.next().expect("expected hertz.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected hertz.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&saved).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), saved);
    assert!(replay.hertz());
    for id in [0, 1] {
        assert_eq!(replay.body(id).unwrap().hertz_material, ELASTICITY);
    }
    let mut step = 0;
    let mut worst = 0_f64;
    for row in 0..=40 {
        let target = match row {
            0 => 0,
            40 => 16667, // first step at or beyond 0.5 s
            _ => 3900 + 30 * row,
        };
        while step < target {
            native.step(DT).unwrap();
            if row > 20 {
                replay.step(DT).unwrap();
            }
            step += 1;
        }
        let mut fields = rows.next().expect("missing impact sample").split(',');
        let state = sample(&native);
        if row == 20 {
            assert_eq!(native.time(), replay.time());
            assert!(state[3] > 0. && state[4] > 0. && state[2] < 0.);
        }
        // Checkpoints omit transient loads. Compare them after the next step.
        let resumed = (row > 20).then(|| sample(&replay));
        for (i, value) in state.into_iter().enumerate() {
            let expected: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[i])].into_iter().flatten() {
                let error = (actual - expected).abs();
                assert!(
                    error < 1e-8,
                    "step {step}, column {i}: {actual} vs {expected}"
                );
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    let rebound = native.body(0).unwrap().velocity.y;
    assert!(rebound > 0. && rebound < 1.);
    println!("41 Hertz samples, measured restitution {rebound:.8}, maximum absolute difference {worst:e}");
}
