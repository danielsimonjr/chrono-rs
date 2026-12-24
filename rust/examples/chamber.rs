//! Compare the annular DEM chamber with chamber.mjs. Continue the Wasm
//! checkpoint at 50 ms with tangential displacement stored at both walls.
use chrono_rs::{
    dem::{Cylinder, Dem, Friction},
    math::Vec3,
};
use std::{env, fs};

const DT: f64 = 0.00005;

fn scene() -> Dem {
    let bounds = Vec3::new(0.2, 0.2, 0.1);
    let mut sim = Dem::new(0.025, 0.1, 50000., 600., Vec3::ZERO, -bounds, bounds).unwrap();
    assert!(sim.set_multi_step_friction(Friction {
        coefficient: 0.3,
        stiffness: 15000.,
        damping: 900.,
    }));
    for (radius, outward, spin) in [(0.1495, false, 4.), (0.1005, true, 0.)] {
        sim.add_cylinder(Cylinder {
            center: Vec3::ZERO,
            radius,
            outward,
            velocity: Vec3::ZERO,
            spin,
        })
        .unwrap();
    }
    for direction in [Vec3::X, Vec3::Y, -Vec3::X] {
        sim.add_particle(0.125 * direction, Vec3::ZERO).unwrap();
    }
    sim
}

fn sample(sim: &Dem) -> [f64; 11] {
    let grain = sim.particle(0).unwrap();
    let p = grain.position;
    let rho = p.x.hypot(p.y);
    let speed = p.cross(grain.velocity).z / rho;
    let spin = sim.angular_velocity(0).unwrap().z;
    let slip = |c: &Cylinder| speed + (c.radius - rho) * spin - c.radius * c.spin;
    let forces = sim.cylinder_forces();
    [
        sim.time(),
        p.x,
        p.y,
        speed,
        spin,
        slip(&sim.cylinders()[0]),
        slip(&sim.cylinders()[1]),
        forces[0].x,
        forces[0].y,
        forces[1].x,
        forces[1].y,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected chamber.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected chamber.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for i in 0..=2000 {
        if i > 0 {
            native.step(DT).unwrap();
        }
        if i > 1000 {
            replay.step(DT).unwrap();
        }
        if i % 50 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing chamber sample").split(',');
        let resumed = (i >= 1000).then(|| sample(&replay));
        for (j, value) in sample(&native).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(error < 1e-8, "step {i}, column {j}, {actual} vs {measured}");
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 DEM chamber samples, maximum absolute difference {worst:e}");
}
