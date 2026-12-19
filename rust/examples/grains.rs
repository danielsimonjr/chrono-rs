//! Produce native DEM checkpoints for the Wasm replay in tests/grains.mjs.
use chrono_rs::{
    dem::{Dem, Friction, Material, Sphere},
    math::Vec3,
};
use std::{env, fs, path::PathBuf};

fn main() {
    let dir = PathBuf::from(env::args_os().nth(1).expect("output directory"));
    let bounds = Vec3::new(1., 1., 1.);
    let mut sim = Dem::new(0.05, 0.1, 10000., 20., -9.81 * Vec3::Z, Vec3::ZERO, bounds).unwrap();
    // A free boundary can move before the first grain enters the scene.
    let mut empty = sim.clone();
    empty
        .add_sphere(Sphere {
            center: Vec3::new(0.5, 0.5, 0.75),
            radius: 0.1,
            mass: 3.,
            velocity: Vec3::X,
            angular_velocity: Vec3::Y,
            outward: false,
            fixed: false,
        })
        .unwrap();
    fs::write(
        dir.join("grains-empty-start.bin"),
        empty.checkpoint().unwrap(),
    )
    .unwrap();
    for _ in 0..5 {
        empty.step(0.001).unwrap();
    }
    fs::write(
        dir.join("grains-empty-end.bin"),
        empty.checkpoint().unwrap(),
    )
    .unwrap();

    let friction = Friction {
        coefficient: 0.4,
        stiffness: 5000.,
        damping: 30.,
    };
    for x in [0.4, 0.498] {
        sim.add_particle(Vec3::new(x, 0.5, 0.049), Vec3::Y).unwrap();
    }
    assert!(sim.set_angular_velocity(0, 5. * Vec3::Z));
    for mode in [
        "single",
        "multi",
        "rolling",
        "material",
        "attraction",
        "sphere",
    ] {
        let mut sim = sim.clone();
        if mode == "sphere" {
            sim.add_sphere(Sphere {
                center: Vec3::new(0.45, 0.5, 0.188),
                radius: 0.1,
                mass: 0.8,
                velocity: -Vec3::Z,
                angular_velocity: 2. * Vec3::X,
                outward: false,
                fixed: false,
            })
            .unwrap();
        }
        if mode == "attraction" {
            assert!(sim.set_attraction(0.4, 0.15));
        }
        if matches!(mode, "rolling" | "attraction") {
            assert!(sim.set_rolling_resistance(0.01, 0.02));
        }
        if mode == "material" {
            let sphere = Material {
                young: 1e6,
                poisson: 0.25,
                restitution: 0.85,
            };
            let wall = Material {
                young: 2e6,
                poisson: 0.3,
                restitution: 0.65,
            };
            assert!(sim.set_materials(sphere, wall, friction.coefficient));
        } else if mode != "single" {
            assert!(sim.set_multi_step_friction(friction));
        } else {
            assert!(sim.set_friction(friction));
        }
        for (steps, phase) in [(5, "start"), (100, "end")] {
            let name = format!("grains-{mode}-{phase}.bin");
            for _ in 0..steps {
                sim.step(0.0001).unwrap();
            }
            fs::write(dir.join(name), sim.checkpoint().unwrap()).unwrap();
        }
    }
}
