//! ChLoaderPressure on ChHexahedronFace in a stepped mesh of ChElementHexaCorot_8 and _20 against the compiled
//! classes (`src/tests/rust/fea-hexa-pressure.sh`): a static linear solve and 20 linearized implicit steps with the
//! loaders plain and stiff, all with the compiled load (`compiled_quirks`, four times the pressure times the area,
//! no Jacobian); the default exact load is checked against it on rectangular faces.
//!
//! Tolerances, declared before comparing. Positions and velocities use `|a - b| <= 1e-9 (1 + |b|)`, as the
//! hexahedron mesh replays: the sparse LU of the mixed mesh and ChSolverSparseLU eliminate in different orders, on
//! a system whose stiffness (2e4 Pa) and lumped masses (0.1 kg) differ by five orders. The default load on a
//! rectangular face equals the compiled load of a quarter of the pressure to `1e-12 (1 + |b|)`, the rounding of the
//! two determinants.
use chrono_rs::{
    hexa::{Error, Kind, Material, Mesh},
    math::Vec3,
    tetra::Rayleigh,
};

const TOLERANCE: f64 = 1e-9;
const EXACT_TOLERANCE: f64 = 1e-12;
const CORNERS: [[i32; 3]; 20] = [
    [-1, -1, -1],
    [1, -1, -1],
    [1, 1, -1],
    [-1, 1, -1],
    [-1, -1, 1],
    [1, -1, 1],
    [1, 1, 1],
    [-1, 1, 1],
    [0, -1, -1],
    [1, 0, -1],
    [0, 1, -1],
    [-1, 0, -1],
    [0, -1, 1],
    [1, 0, 1],
    [0, 1, 1],
    [-1, 0, 1],
    [-1, -1, 0],
    [1, -1, 0],
    [1, 1, 0],
    [-1, 1, 0],
];
/// Element, face, pressure (Pa) and Gauss points of the four loads.
const LOADS: [(usize, usize, f64, usize); 4] =
    [(1, 1, 3., 2), (1, 5, -2., 2), (2, 2, 4., 3), (2, 4, 1.5, 3)];

fn skew(p: Vec3) -> Vec3 {
    Vec3::new(
        1.2 * p.x + 0.15 * p.y - 0.05 * p.z + 0.04 * p.y * p.z + 0.5,
        0.9 * p.y + 0.1 * p.x + 0.03 * p.z * p.x - 0.2,
        1.1 * p.z - 0.12 * p.x + 0.06 * p.x * p.y + 0.1,
    )
}

/// The mesh of the generator; `shape` maps the lattice to the reference positions.
fn mesh(shape: fn(Vec3) -> Vec3) -> Mesh {
    let mut mesh = Mesh::new(Vec3::new(0., 0., -9.81)).unwrap();
    mesh.set_compiled_quirks(true);
    let material = Material::new(2e4, 0.3, 1.)
        .unwrap()
        .with_damping(Rayleigh {
            alpha: 0.1,
            beta: 0.002,
        })
        .unwrap();
    for i in 0..=2 {
        for j in 0..=1 {
            for k in 0..=1 {
                let p = Vec3::new(f64::from(i), f64::from(j), f64::from(k));
                mesh.add_node(shape(p), i == 0).unwrap();
            }
        }
    }
    let half = |s: i32| (1 + s) as usize / 2;
    for e in 0..2 {
        let ids: Vec<usize> = CORNERS[..8]
            .iter()
            .map(|s| ((e + half(s[0])) * 2 + half(s[1])) * 2 + half(s[2]))
            .collect();
        mesh.add_element(Kind::Hexa8, &ids, material, None).unwrap();
    }
    let ids: Vec<usize> = CORNERS
        .iter()
        .map(|s| {
            let at = |c: i32| 0.5 * f64::from(c + 1);
            let p = Vec3::new(at(s[0]), at(s[1]) + 3., at(s[2]));
            mesh.add_node(shape(p), s[0] == -1).unwrap()
        })
        .collect();
    mesh.add_element(Kind::Hexa20, &ids, material, None)
        .unwrap();
    mesh
}

fn loaded(shape: fn(Vec3) -> Vec3, scale: f64, stiff: bool, compiled_quirks: bool) -> Mesh {
    let mut m = mesh(shape);
    for (element, face, pressure, points) in LOADS {
        m.add_face_pressure(
            element,
            face,
            scale * pressure,
            points,
            stiff,
            compiled_quirks,
        )
        .unwrap();
    }
    m
}

fn state(mesh: &Mesh) -> Vec<f64> {
    (0..mesh.node_count())
        .flat_map(|i| {
            let (p, v) = (mesh.position(i).unwrap(), mesh.velocity(i).unwrap());
            [p.x, p.y, p.z, v.x, v.y, v.z]
        })
        .collect()
}

fn compare(label: &str, actual: &[f64], expected: &[f64], tolerance: f64) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{label}");
    let mut worst = 0f64;
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        let error = (a - b).abs() / (1. + b.abs());
        assert!(error <= tolerance, "{label}[{i}]: {a} vs {b} ({error})");
        worst = worst.max(error);
    }
    worst
}

#[test]
fn hexahedron_face_pressure_matches_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("fea-hexa-pressure.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 41);
    let mut statics = loaded(skew, 1., false, true);
    statics.solve_static_linear().unwrap();
    let mut worst = compare("static", &state(&statics), &rows[0][3..], TOLERANCE);
    for (run, stiff) in [(1., false), (2., true)] {
        let mut m = loaded(skew, 1., stiff, true);
        for row in rows.iter().filter(|r| r[0] == run) {
            m.step_chrono_implicit(0.01).unwrap();
            assert!((m.time() - row[2]).abs() < 1e-15);
            worst = worst.max(compare(
                &format!("run {run} step {}", row[1]),
                &state(&m),
                &row[3..],
                TOLERANCE,
            ));
        }
    }
    println!("largest scaled error {worst:.2e}");
}

#[test]
fn the_exact_load_is_a_quarter_of_the_compiled_one_on_rectangles() {
    let box_shape: fn(Vec3) -> Vec3 = |p| p;
    let mut exact = loaded(box_shape, 4., false, false);
    let mut compiled = loaded(box_shape, 1., false, true);
    exact.solve_static_linear().unwrap();
    compiled.solve_static_linear().unwrap();
    compare("static", &state(&exact), &state(&compiled), EXACT_TOLERANCE);
    let (mut exact, mut compiled) = (
        loaded(box_shape, 4., false, false),
        loaded(box_shape, 1., false, true),
    );
    exact.step_chrono_implicit(0.01).unwrap();
    compiled.step_chrono_implicit(0.01).unwrap();
    compare("step", &state(&exact), &state(&compiled), EXACT_TOLERANCE);
    // The stiff exact load adds a Jacobian, so the second step departs from the plain one.
    let (mut stiff, mut plain) = (
        loaded(skew, 1., true, false),
        loaded(skew, 1., false, false),
    );
    for _ in 0..2 {
        stiff.step_chrono_implicit(0.01).unwrap();
        plain.step_chrono_implicit(0.01).unwrap();
    }
    let gap = state(&stiff)
        .iter()
        .zip(state(&plain))
        .fold(0f64, |g, (a, b)| g.max((a - b).abs()));
    assert!(gap > 1e-12 && gap < 1e-3, "{gap}");
}

#[test]
fn rejected_face_pressures_leave_the_mesh_unchanged() {
    let mut m = mesh(skew);
    for (element, face, pressure, points) in [
        (3, 0, 1., 2),
        (0, 6, 1., 2),
        (0, 0, f64::NAN, 2),
        (0, 0, 1., 0),
        (0, 0, 1., 65),
    ] {
        assert_eq!(
            m.add_face_pressure(element, face, pressure, points, false, false)
                .unwrap_err(),
            Error::InvalidInput
        );
    }
    let mut reference = mesh(skew);
    m.step_chrono_implicit(0.01).unwrap();
    reference.step_chrono_implicit(0.01).unwrap();
    assert_eq!(state(&m), state(&reference));
    assert_eq!(m.add_face_pressure(2, 5, 1., 10, true, false).unwrap(), 0);
}
