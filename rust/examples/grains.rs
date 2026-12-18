//! Produce native DEM checkpoints for the Wasm replay in tests/grains.mjs.
use chrono_rs::{
    dem::{Dem, Friction},
    math::Vec3,
};
use std::{env, fs, path::PathBuf};

fn main() {
    let dir = PathBuf::from(env::args_os().nth(1).expect("output directory"));
    let bounds = Vec3::new(1., 1., 1.);
    let mut sim = Dem::new(0.05, 0.1, 10000., 20., -9.81 * Vec3::Z, Vec3::ZERO, bounds).unwrap();
    assert!(sim.set_friction(Friction {
        coefficient: 0.4,
        stiffness: 5000.,
        damping: 30.
    }));
    for x in [0.4, 0.498] {
        sim.add_particle(Vec3::new(x, 0.5, 0.049), Vec3::Y).unwrap();
    }
    assert!(sim.set_angular_velocity(0, 5. * Vec3::Z));
    for (steps, name) in [(5, "grains-start.bin"), (100, "grains-end.bin")] {
        for _ in 0..steps {
            sim.step(0.0001).unwrap();
        }
        fs::write(dir.join(name), sim.checkpoint().unwrap()).unwrap();
    }
}
