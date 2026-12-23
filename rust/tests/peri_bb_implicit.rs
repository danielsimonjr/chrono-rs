//! Replay of src/tests/rust/peri-bb-implicit.sh: the compiled
//! ChMatterPeriBBimplicit with Euler implicit linearized and PSOR.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Fill, Implicit, Material, Shape, System},
};

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-bb-implicit.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn system(fracture: f64, brk: f64) -> System {
    let mut fill = Fill::new(0.5);
    fill.collision_factor = 0.2;
    let cloud = fill
        .generate(Shape::Box {
            lengths: Vec3::new(1.5, 1., 1.),
            randomness: 0.,
            seed: 0,
        })
        .unwrap();
    let mut nodes = cloud.nodes;
    for (i, node) in nodes.iter_mut().enumerate().skip(1) {
        let s = i as f64;
        node.velocity = Vec3::new(
            0.3 * (1.7 * s).sin(),
            -0.2 * (1.3 * s).cos(),
            0.05 * s - 0.25,
        );
    }
    nodes[0].fixed = true;
    System::new_implicit(
        nodes,
        Material {
            young: 3e3,
            density: 1000.,
            damping: 0.01,
            max_stretch: fracture,
        },
        cloud.horizon,
        Vec3::new(0., -9.81, 0.),
        Implicit {
            break_stretch: brk,
            tolerance: 1e-14,
            max_iterations: 100_000,
        },
    )
    .unwrap()
}

#[test]
fn implicit_bonds_replay_the_compiled_class() {
    // Both sides solve the same complementarity problem to convergence.
    // Measured: 6e-17 m and 8e-16 m/s; two C++ runs differ in the last digit.
    const POSITION: f64 = 1e-15;
    const VELOCITY: f64 = 1e-14;
    let rows = rows();
    assert_eq!(rows.len(), 12 * 12 + 4 * 12);
    let mut worst = [0f64; 2];
    for (case, fracture, brk, steps) in [(0, 1e30, 1e30, 12), (1, 0.002, 0.004, 4)] {
        let mut sim = system(fracture, brk);
        let first = 144 * case;
        for step in 1..=steps {
            sim.step(0.002, &[]).unwrap();
            for i in 0..12 {
                let r = &rows[first + (step - 1) * 12 + i];
                assert_eq!((r[0], r[1], r[2]), (case as f64, step as f64, i as f64));
                let node = &sim.nodes()[i];
                let errors = [
                    (node.position - Vec3::new(r[3], r[4], r[5])).norm(),
                    (node.velocity - Vec3::new(r[6], r[7], r[8])).norm(),
                ];
                worst = [worst[0].max(errors[0]), worst[1].max(errors[1])];
                assert!(
                    errors[0] < POSITION && errors[1] < VELOCITY,
                    "case {case} step {step} node {i}: {errors:?}"
                );
                // The implicit bonds act through constraints: no F_peridyn.
                assert_eq!((r[9], r[10], r[11]), (0., 0., 0.));
                assert_eq!(r[13], 42.);
            }
        }
        let damage = sim.damage();
        if case == 0 {
            assert_eq!((damage.fractured, damage.broken), (0, 0));
        } else {
            // Bonds fracture in step 3 and two break in step 4; the C++
            // keeps them in its map until Setup erases them (and crashes).
            assert_eq!((damage.fractured, damage.broken), (8, 2));
            assert_eq!(damage.first_fracture_time, Some(0.006));
        }
    }
    println!("largest position and velocity errors: {worst:?}");
}
