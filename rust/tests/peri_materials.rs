//! Explicit replay of src/tests/rust/peri-materials.sh: the compiled
//! ChMatterPeriSprings, ChMatterPeriLinearElastic, ChMatterPeriBB and
//! ChMatterPeriLiquid on one FillBox cloud with semi-implicit Euler.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Fill, LinearElastic, Liquid, Material, Node, Shape, Springs, System},
};

const DT: f64 = 0.002;
const STEPS: usize = 12;
const GRAVITY: Vec3 = Vec3::new(0., -9.81, 0.);

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-materials.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn cloud() -> (Vec<Node>, f64) {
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
    (nodes, cloud.horizon)
}

/// `order[i]` is the position of FillBox node `i` in the Rust cloud.
fn system(case: usize, order: &[usize]) -> System {
    let (fill, horizon) = cloud();
    let mut nodes = fill.clone();
    for (i, node) in fill.into_iter().enumerate() {
        nodes[order[i]] = node;
    }
    match case {
        0 => System::new_springs(
            nodes,
            Springs {
                density: 1000.,
                stiffness: 2000.,
                damping: 30.,
                max_stretch: None,
            },
            horizon,
            GRAVITY,
        ),
        1 => System::new_linear(
            nodes,
            LinearElastic {
                young: 2e4,
                density: 1000.,
                poisson: 0.3,
            },
            horizon,
            GRAVITY,
        ),
        2 => System::new_linear(
            nodes,
            LinearElastic::from_shear(2e4, 1000., 9e3).unwrap(),
            horizon,
            GRAVITY,
        ),
        3 => System::new(
            nodes,
            Material {
                young: 3e3,
                density: 1000.,
                damping: 0.01,
                max_stretch: 1e30,
            },
            horizon,
            GRAVITY,
        ),
        _ => System::new_liquid(
            nodes,
            Liquid {
                density: 1000.,
                viscosity: 0.5,
                pressure_stiffness: 40.,
                compiled_quirks: true,
            },
            horizon,
            GRAVITY,
        ),
    }
    .unwrap()
}

#[test]
fn material_laws_replay_the_compiled_classes() {
    // Twelve explicit steps; forces are sums of up to 17 bond terms whose
    // order differs from the C++ hash maps, so compare relative to scale.
    const STATE: f64 = 1e-12;
    const FORCE: f64 = 1e-11;
    let rows = rows();
    assert_eq!(rows.len(), 5 * STEPS * 12);
    let mut worst = [0f64; 3];
    for case in 0..5 {
        // The compiled liquid labels each bond by node address. Its pairs use
        // the lower Rust index as endpoint A, so sort nodes by that address.
        let order: Vec<usize> = if case == 4 {
            rows[case * STEPS * 12..][..12]
                .iter()
                .map(|r| r[13] as usize)
                .collect()
        } else {
            (0..12).collect()
        };
        let mut sim = system(case, &order);
        for step in 1..=STEPS {
            let start: Vec<_> = sim.response().forces.clone();
            let volumes: Vec<_> = sim.response().liquid.iter().map(|l| l.volume).collect();
            sim.step(DT, &[]).unwrap();
            for i in 0..12 {
                let k = order[i];
                let node = &sim.nodes()[k];
                let r = &rows[(case * STEPS + step - 1) * 12 + i];
                assert_eq!((r[0], r[1], r[2]), (case as f64, step as f64, i as f64));
                let v = |k: usize| Vec3::new(r[k], r[k + 1], r[k + 2]);
                let scale = v(9).norm().max(1.);
                let errors = [
                    (node.position - v(3)).norm(),
                    (node.velocity - v(6)).norm(),
                    (start[k] - v(9)).norm() / scale,
                ];
                for (w, e) in worst.iter_mut().zip(errors) {
                    *w = w.max(e);
                }
                assert!(
                    errors[2] < FORCE,
                    "case {case} step {step} node {i}: {:?} vs {:?}",
                    start[k],
                    v(9)
                );
                assert!(
                    errors[0] < STATE && errors[1] < STATE,
                    "case {case} step {step} node {i}: {errors:?}"
                );
                if case == 4 {
                    let volume = volumes[k];
                    assert!(
                        (volume - r[12]).abs() < 1e-12 * r[12],
                        "volume {volume} vs {}",
                        r[12]
                    );
                }
            }
        }
    }
    println!("largest position, velocity and relative force errors: {worst:?}");
}
