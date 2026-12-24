//! ChLoad<ChLoaderPressure> on ChTetrahedronFace faces in the mixed mesh of `fea::step`: two ChElementTetraCorot_4
//! with three fixed nodes, a stiff pressure on one face and a plain one on another, in a ChLoadContainer of a
//! ChSystemSMC stepped by ChTimestepperEulerImplicitLinearized with ChSolverSparseLU (src/tests/rust/fea-mixed-face.sh).
//!
//! Both elements are right-handed, so the compiled normal of `ChTetrahedronFace::ComputeNormal` points into them, and
//! the compiled face reads the stored node positions instead of the differenced state, so the stiff load adds no
//! Jacobian: the replay takes `compiled_quirks`. Tolerance, declared before the comparison: 1e-12 on positions and
//! velocities (largest error 1.7e-15 over 50 steps).
use chrono_rs::{
    fea::step::{CorotTetra, Element, Mesh},
    math::Vec3,
    tetra::Rayleigh,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-mixed-face.csv");
const STATE_TOL: f64 = 1e-12;

fn build(rows: &[Vec<f64>], stiff: bool) -> Mesh {
    build_with(rows, stiff, true)
}

/// The mesh with the two face pressures, `compiled_quirks` selecting the compiled normal and Jacobian.
fn build_with(rows: &[Vec<f64>], stiff: bool, compiled_quirks: bool) -> Mesh {
    let mut mesh = bare(rows);
    assert_eq!(
        mesh.add_face_pressure(1, 1, 2000., 3, stiff, compiled_quirks),
        Ok(0)
    );
    assert_eq!(
        mesh.add_face_pressure(0, 0, -1000., 1, false, compiled_quirks),
        Ok(1)
    );
    mesh
}

/// The two tetrahedra without loads.
fn bare(rows: &[Vec<f64>]) -> Mesh {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    for r in rows.iter().filter(|r| r[0] == 1.) {
        mesh.add_node(&r[2..5], &r[5..8], r[1] < 3.).unwrap();
    }
    let damping = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    for ids in [[0, 1, 2, 3], [1, 2, 3, 4]] {
        let p = ids.map(|i| {
            let x = mesh.node(i).unwrap().0;
            Vec3::new(x[0], x[1], x[2])
        });
        let tetra = CorotTetra::new(p, 1000., 1e5, 0.3, damping).unwrap();
        mesh.add_element(&ids, Element::Tetra(Box::new(tetra)))
            .unwrap();
    }
    mesh
}

fn replay(mesh: &mut Mesh, rows: &[Vec<f64>]) -> f64 {
    let mut error = 0f64;
    for step in 1..=50 {
        mesh.step_chrono_implicit(1e-3).unwrap();
        let r = rows
            .iter()
            .find(|r| r[0] == 2. && r[1] == step as f64)
            .unwrap();
        for n in 0..5 {
            let (x, v) = mesh.node(n).unwrap();
            for (a, b) in x.iter().chain(v).zip(&r[3 + 6 * n..9 + 6 * n]) {
                error = error.max((a - b).abs());
            }
        }
    }
    error
}

#[test]
fn face_pressures_replay_the_compiled_steps() {
    let rows = csv::rows(FIXTURE);
    let error = replay(&mut build(&rows, true), &rows);
    println!("largest error {error:e}");
    assert!(error <= STATE_TOL, "{error:e}");
}

/// The documented normal points out of the element: on these right-handed elements it reverses the compiled load.
#[test]
fn the_documented_normal_points_outward() {
    let rows = csv::rows(FIXTURE);
    let none = bare(&rows).residual_forces().unwrap();
    let compiled = build_with(&rows, false, true).residual_forces().unwrap();
    let documented = build_with(&rows, false, false).residual_forces().unwrap();
    for ((n, c), d) in none.iter().zip(&compiled).zip(&documented) {
        assert!((c + d - 2. * n).abs() < 1e-12, "{n} {c} {d}");
    }
    assert!(compiled.iter().zip(&none).any(|(c, n)| (c - n).abs() > 1.));
}

/// The documented stiff load adds the Jacobian of the face, which changes the steps slightly; the replay still
/// follows the plain load of the compiled one.
#[test]
fn the_documented_stiff_load_adds_its_jacobian() {
    let rows = csv::rows(FIXTURE);
    let mut stiff = build_with(&rows, true, false);
    let mut plain = build_with(&rows, false, false);
    let mut largest = 0f64;
    for _ in 0..50 {
        stiff.step_chrono_implicit(1e-3).unwrap();
        plain.step_chrono_implicit(1e-3).unwrap();
    }
    for n in 3..5 {
        let (a, b) = (stiff.node(n).unwrap(), plain.node(n).unwrap());
        for (x, y) in a.0.iter().chain(a.1).zip(b.0.iter().chain(b.1)) {
            largest = largest.max((x - y).abs());
        }
    }
    assert!(largest > 1e-9 && largest < 1e-2, "{largest:e}");
}

/// Invalid face pressures are refused with the mesh unchanged.
#[test]
fn invalid_face_pressures_are_refused() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = build(&rows, true);
    let before = mesh.residual_forces().unwrap();
    for (element, face, pressure, points) in [
        (2, 0, 1., 1),
        (0, 4, 1., 1),
        (0, 0, f64::NAN, 1),
        (0, 0, f64::INFINITY, 1),
        (0, 0, 1., 0),
        (0, 0, 1., 6),
    ] {
        assert!(mesh
            .add_face_pressure(element, face, pressure, points, true, true)
            .is_err());
    }
    assert_eq!(mesh.residual_forces().unwrap(), before);
    assert!(replay(&mut mesh, &rows) <= STATE_TOL);
}
