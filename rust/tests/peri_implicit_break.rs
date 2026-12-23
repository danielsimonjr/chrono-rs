//! The step in which a bond of ChMatterPeriBBimplicit breaks, from
//! src/tests/rust/peri-implicit-break.sh: the compiled C++ keeps the row of
//! the broken bond, which only pushes, until the next Setup erases it; the
//! port drops it by default and keeps it with `set_compiled_quirks`.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Error, Material, Matter, Node, Part, Springs, System},
};

/// Absolute tolerance of positions (m) and velocities (m/s): both sides
/// solve the complementarity problem of each step to 1e-15 or below.
const TOL: f64 = 1e-12;
const DT: f64 = 0.01;

/// Two nodes 1 m apart, 1 kg and 1e-3 m³ each, moving apart at 1 m/s each:
/// an implicit part (E 1e5 Pa, fracture 0.005, break 0.01) and a stiff
/// spring part (3e4 N/m) after it.
fn system() -> System {
    let node = |x: f64, v: f64| Node {
        position: Vec3::new(x, 0., 0.),
        velocity: Vec3::new(v, 0., 0.),
        volume: 1e-3,
        fixed: false,
        boundary: false,
    };
    let parts = vec![
        Part {
            matter: Matter::Implicit {
                material: Material {
                    young: 1e5,
                    density: 1000.,
                    damping: 0.,
                    max_stretch: 0.005,
                },
                break_stretch: 0.01,
            },
            nodes: vec![0, 1],
            horizon: None,
        },
        Part {
            matter: Matter::Springs(Springs {
                density: 1000.,
                stiffness: 3e4,
                damping: 0.,
                max_stretch: None,
            }),
            nodes: vec![0, 1],
            horizon: None,
        },
    ];
    let mut model = System::new_composite(
        vec![node(0., -1.), node(1., 1.)],
        vec![1., 1.],
        parts,
        1.5,
        Vec3::ZERO,
    )
    .unwrap();
    model.set_solver(1e-15, 10000).unwrap();
    model
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("peri-implicit-break.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// Largest difference of the node states from a row of the table.
fn error(model: &System, row: &[f64]) -> f64 {
    let mut e = 0f64;
    for (i, node) in model.nodes().iter().enumerate() {
        let r = &row[4 + 6 * i..];
        let p = node.position;
        let v = node.velocity;
        for (a, b) in [p.x, p.y, p.z, v.x, v.y, v.z].iter().zip(r) {
            e = e.max((a - b).abs());
        }
    }
    e
}

#[test]
fn compiled_quirks_keep_the_row_of_the_breaking_bond_for_one_step() {
    let rows = rows();
    assert_eq!(rows.len(), 3);
    let mut model = system();
    model.set_compiled_quirks(true).unwrap();
    assert!(error(&model, &rows[0]) <= TOL);
    for row in &rows[1..] {
        model.step(DT, &[]).unwrap();
        let e = error(&model, row);
        assert!(e <= TOL, "step {}: {e}", row[0]);
    }
    // ACTIVE, FRACTURED, BROKEN after step 2: the bond broke.
    assert_eq!(&rows[2][1..4], &[0., 0., 1.]);
    assert!(model.bonds()[0].broken && !model.bonds()[1].broken);
}

#[test]
fn by_default_a_broken_bond_transmits_no_force_in_its_breaking_step() {
    let rows = rows();
    let mut model = system();
    model.step(DT, &[]).unwrap();
    assert!(error(&model, &rows[1]) <= TOL);
    // Step 2 sees the bond beyond its break stretch: only the spring acts.
    let before: Vec<Node> = model.nodes().to_vec();
    let extension = before[1].position.x - before[0].position.x - 1.;
    assert!(extension > 0.01);
    model.step(DT, &[]).unwrap();
    let force = 3e4 * extension;
    for (i, sign) in [(0, 1.), (1, -1.)] {
        let v = before[i].velocity.x + sign * force * DT;
        assert!((model.nodes()[i].velocity.x - v).abs() <= TOL);
        let x = before[i].position.x + v * DT;
        assert!((model.nodes()[i].position.x - x).abs() <= TOL);
    }
    // The compiled row pushes: the C++ closes 0.38 m/s slower.
    assert!(model.nodes()[0].velocity.x - rows[2][7] > 0.3);
    assert!(model.bonds()[0].broken);
}

#[test]
fn compiled_quirks_need_breakable_springs_or_implicit_bonds() {
    let node = Node {
        position: Vec3::ZERO,
        velocity: Vec3::ZERO,
        volume: 1.,
        fixed: false,
        boundary: false,
    };
    let nodes = vec![
        node,
        Node {
            position: Vec3::new(1., 0., 0.),
            ..node
        },
    ];
    let material = Material {
        young: 1e3,
        density: 1.,
        damping: 0.,
        max_stretch: 1.,
    };
    let mut explicit = System::new(nodes, material, 1.5, Vec3::ZERO).unwrap();
    assert_eq!(explicit.set_compiled_quirks(true), Err(Error::InvalidInput));
    let mut implicit = system();
    assert_eq!(implicit.set_compiled_quirks(true), Ok(()));
    assert_eq!(implicit.set_compiled_quirks(false), Ok(()));
}

/// A single implicit matter (System::new_implicit): an external load that
/// closes the nodes in the breaking step meets the push-only row only with
/// compiled quirks.
#[test]
fn a_single_implicit_matter_keeps_the_breaking_row_under_quirks() {
    use chrono_rs::peridynamics::Implicit;
    let run = |quirks: bool| {
        let node = |x: f64, v: f64| Node {
            position: Vec3::new(x, 0., 0.),
            velocity: Vec3::new(v, 0., 0.),
            volume: 1e-3,
            fixed: false,
            boundary: false,
        };
        let material = Material {
            young: 1e5,
            density: 1000.,
            damping: 0.,
            max_stretch: 0.005,
        };
        let options = Implicit {
            break_stretch: 0.01,
            tolerance: 1e-15,
            max_iterations: 10000,
        };
        let nodes = vec![node(0., -1.), node(1., 1.)];
        let mut model = System::new_implicit(nodes, material, 1.5, Vec3::ZERO, options).unwrap();
        model.set_compiled_quirks(quirks).unwrap();
        model.step(DT, &[]).unwrap();
        let extension = model.nodes()[1].position.x - model.nodes()[0].position.x - 1.;
        assert!(extension > 0.01);
        // 600 N toward each other: free closing speed 12 m/s - 2 v.
        let v = model.nodes()[1].velocity.x;
        let push = [Vec3::new(600., 0., 0.), Vec3::new(-600., 0., 0.)];
        model.step(DT, &push).unwrap();
        assert!(model.bonds()[0].broken);
        (v, model.nodes()[1].velocity.x)
    };
    let (v, plain) = run(false);
    assert!((plain - (v - 600. * DT)).abs() <= TOL);
    let (_, compiled) = run(true);
    assert!(compiled - plain > 0.1, "{compiled} {plain}");
}
