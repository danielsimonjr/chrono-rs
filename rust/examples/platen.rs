//! Compare the opposing DEM platens with platen.mjs. Resume the loaded
//! checkpoint at 20 ms, preserving both plane reactions and shear history.
use chrono_rs::{
    dem::{Dem, Friction, Plane},
    math::Vec3,
};
use std::{env, fs};

const DT: f64 = 0.00005;

fn scene() -> Dem {
    let bounds = Vec3::new(0.1, 0.04, 0.1);
    let mut sim = Dem::new(0.025, 0.1, 50000., 300., Vec3::ZERO, -bounds, bounds).unwrap();
    assert!(sim.set_multi_step_friction(Friction {
        coefficient: 0.3,
        stiffness: 15000.,
        damping: 300.,
    }));
    for side in [1., -1.] {
        sim.add_plane(Plane {
            position: Vec3::new(-0.06, 0., side * 0.025),
            normal: -side * Vec3::Z,
            velocity: -side * 0.025 * Vec3::Z,
            spin: 2.,
        })
        .unwrap();
    }
    for x in [-0.06, 0., 0.06] {
        sim.add_particle(Vec3::new(x, 0., 0.), Vec3::ZERO).unwrap();
    }
    sim
}

fn sample(sim: &Dem) -> [f64; 9] {
    let gap = sim.planes()[0].position.z - sim.planes()[1].position.z;
    let top = sim.plane_forces()[0];
    let bottom = sim.plane_forces()[1];
    assert!((top + bottom).norm() < 1e-10);
    let pressure = top.z / (0.2 * 0.08); // nominal pressure over the box footprint
    let spin = |id| sim.angular_velocity(id).unwrap().x;
    [
        sim.time(),
        gap,
        top.z,
        bottom.z,
        pressure,
        top.y,
        spin(0),
        spin(1),
        spin(2),
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected platen.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected platen.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for i in 0..=800 {
        if i > 0 {
            native.step(DT).unwrap();
        }
        if i > 400 {
            replay.step(DT).unwrap();
        }
        if i % 20 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing platen sample").split(',');
        let resumed = (i >= 400).then(|| sample(&replay));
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
    println!("41 DEM platen samples, maximum absolute difference {worst:e}");
}
