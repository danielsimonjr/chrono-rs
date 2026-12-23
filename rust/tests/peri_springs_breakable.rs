//! Explicit replay of src/tests/rust/peri-springs-breakable.sh: the compiled
//! ChMatterPeriSpringsBreakable with `compiled_quirks`, and the documented
//! breakable springs.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Error, Fill, Node, Shape, Springs, System},
};

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-springs-breakable.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

const LAW: Springs = Springs {
    density: 1000.,
    stiffness: 2000.,
    damping: 30.,
    max_stretch: Some(1.),
};

fn cloud(case: usize) -> (Vec<Node>, f64) {
    let mut fill = Fill::new(0.5);
    fill.collision_factor = 0.2;
    let lengths = if case == 0 {
        Vec3::new(1.5, 1., 1.)
    } else {
        Vec3::new(1., 0.5, 0.5)
    };
    let cloud = fill
        .generate(Shape::Box {
            lengths,
            randomness: 0.,
            seed: 0,
        })
        .unwrap();
    let mut nodes = cloud.nodes;
    if case == 0 {
        for (i, node) in nodes.iter_mut().enumerate().skip(1) {
            let s = i as f64;
            node.velocity = Vec3::new(
                0.3 * (1.7 * s).sin(),
                -0.2 * (1.3 * s).cos(),
                0.05 * s - 0.25,
            );
        }
        nodes[0].fixed = true;
    } else {
        nodes[0].velocity = Vec3::new(-0.25, 0., 0.);
        nodes[1].velocity = Vec3::new(0.25, 0., 0.);
    }
    (nodes, cloud.horizon)
}

fn system(case: usize, compiled: bool) -> System {
    let (nodes, horizon) = cloud(case);
    let (law, gravity) = if case == 0 {
        (LAW, Vec3::new(0., -9.81, 0.))
    } else {
        (
            Springs {
                max_stretch: Some(0.02),
                ..LAW
            },
            Vec3::ZERO,
        )
    };
    let mut model = System::new_springs(nodes, law, horizon, gravity).unwrap();
    model.set_compiled_quirks(compiled).unwrap();
    model
}

#[test]
fn breakable_springs_replay_the_compiled_class() {
    // Forces are sums of up to 17 bond terms in an order that differs from
    // the C++ hash map: compare relative to their scale. Measured: 6e-17 m,
    // 2e-16 m/s and 6e-14 relative force; two C++ runs differ by 5e-16.
    const STATE: f64 = 1e-14;
    const FORCE: f64 = 1e-12;
    let rows = rows();
    assert_eq!(rows.len(), 12 * 12 + 4 * 2);
    let mut worst = [0f64; 3];
    for (case, (dt, steps, count)) in [(0.002, 12, 12), (0.01, 4, 2)].into_iter().enumerate() {
        let mut sim = system(case, true);
        let first = rows.iter().position(|r| r[0] == case as f64).unwrap();
        for step in 1..=steps {
            let start = sim.response().forces.clone();
            sim.step(dt, &[]).unwrap();
            for i in 0..count {
                let r = &rows[first + (step - 1) * count + i];
                assert_eq!((r[0], r[1], r[2]), (case as f64, step as f64, i as f64));
                let v = |k: usize| Vec3::new(r[k], r[k + 1], r[k + 2]);
                let node = &sim.nodes()[i];
                let scale = v(9).norm().max(1.);
                let errors = [
                    (node.position - v(3)).norm(),
                    (node.velocity - v(6)).norm(),
                    (start[i] - v(9)).norm() / scale,
                ];
                for (w, e) in worst.iter_mut().zip(errors) {
                    *w = w.max(e);
                }
                assert!(
                    errors[0] < STATE && errors[1] < STATE && errors[2] < FORCE,
                    "case {case} step {step} node {i}: {errors:?} {:?} vs {:?}",
                    start[i],
                    v(9)
                );
                assert_eq!(sim.bonds().len() as f64, r[13]);
            }
        }
        if case == 1 {
            // The evaluation at the start of step 4 breaks the bond.
            assert!(sim.bonds()[0].broken);
            assert_eq!(sim.damage().broken, 1);
        }
    }
    println!("largest position, velocity and relative force errors: {worst:?}");
}

#[test]
fn compiled_quirks_divide_by_volume_and_zero_both_endpoints_on_a_break() {
    // Three nodes on a line, 0.5 m apart, horizon 0.8: two bonds. The left
    // bond is stretched past the limit, the right bond is compressed.
    let node = |x: f64, volume: f64| Node {
        position: Vec3::new(x, 0., 0.),
        velocity: Vec3::ZERO,
        volume,
        fixed: false,
        boundary: false,
    };
    let volumes = [0.25, 0.25, 0.5];
    let nodes = vec![
        node(-0.5, volumes[0]),
        node(0., volumes[1]),
        node(0.5, volumes[2]),
    ];
    let law = Springs {
        max_stretch: Some(0.1),
        damping: 0.,
        ..LAW
    };
    let mut model = System::new_springs(nodes, law, 0.8, Vec3::ZERO).unwrap();
    // One unit step from rest with loads m * dx moves the nodes by dx
    // (semi-implicit Euler, no initial force).
    let dt = 1.;
    let loads = |m: &System| -> Vec<Vec3> {
        let target = [-0.1, 0., -0.05];
        (0..3)
            .map(|i| Vec3::new(target[i] * 1000. * volumes[i], 0., 0.) - m.response().forces[i])
            .collect()
    };
    model.set_compiled_quirks(true).unwrap();
    let l = loads(&model);
    model.step(dt, &l).unwrap();
    let x: Vec<f64> = model.nodes().iter().map(|n| n.position.x).collect();
    assert!(
        (x[0] + 0.6).abs() < 1e-12 && (x[2] - 0.45).abs() < 1e-12,
        "{x:?}"
    );
    // Left bond: stretch 0.2 > 0.1, broken; its endpoints lose every force
    // accumulated so far. The right bond follows in bond order and adds
    // k * 0.05 = 100 N divided by each node volume: on node 1 towards -x,
    // on node 2 towards +x.
    let f = &model.response().forces;
    let right = 2000. * 0.05;
    assert_eq!(model.response().breaks.len(), 1);
    assert!(f[0].norm() < 1e-9, "{f:?}");
    assert!(
        (f[1].x + right / 0.25).abs() < 1e-9 && (f[2].x - right / 0.5).abs() < 1e-9,
        "{f:?}"
    );
    model.set_compiled_quirks(false).unwrap();
    // Documented: the broken bond carries nothing; the right bond is in newtons.
    let f = &model.response().forces;
    assert!(
        (f[1].x + right).abs() < 1e-9 && (f[2].x - right).abs() < 1e-9 && f[0].norm() < 1e-9,
        "{f:?}"
    );
}

#[test]
fn compiled_quirks_need_a_breakable_spring_network() {
    let (nodes, horizon) = cloud(1);
    let plain = Springs {
        max_stretch: None,
        ..LAW
    };
    let mut model = System::new_springs(nodes.clone(), plain, horizon, Vec3::ZERO).unwrap();
    let before = model.clone();
    assert_eq!(model.set_compiled_quirks(true), Err(Error::InvalidInput));
    assert_eq!(model, before);
}
