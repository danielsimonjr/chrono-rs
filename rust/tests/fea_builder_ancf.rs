//! ChBuilderBeamANCF_3243::BuildBeam: four ChElementBeamANCF_3243 between two points with three nodal directions,
//! then 30 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU under gravity with the first node fixed
//! (src/tests/rust/fea-builder-ancf.sh).
//!
//! Tolerances, declared before the comparison: the built nodes and element sizes are exact up to one rounding
//! (1e-15); the states 1e-10, the bound of the ANCF beam tables of fea_ancf_beam.rs.
use chrono_rs::{
    beam_ancf::MaterialBeamAncf,
    beam_ancf_3243::{build_beam, BuiltBeam, Method, MAX_BUILT_ELEMENTS},
    fea::step::Mesh,
    math::Vec3,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-builder-ancf.csv");
const BUILD_TOL: f64 = 1e-15;
const STATE_TOL: f64 = 1e-10;

fn material() -> MaterialBeamAncf {
    MaterialBeamAncf::isotropic(1000., 1e7, 0.3, 0.83, 0.83).unwrap()
}

fn directions() -> [Vec3; 3] {
    [
        Vec3::new(1., 0.2, 0.),
        Vec3::new(-0.2, 1., 0.),
        Vec3::new(0., 0., 1.),
    ]
}

fn build(mesh: &mut Mesh, method: Method) -> Result<BuiltBeam, chrono_rs::ancf_core::Error> {
    build_beam(
        mesh,
        &material(),
        4,
        Vec3::new(0., 0., 0.),
        Vec3::new(1., 0.2, 0.),
        [0.02, 0.03],
        directions(),
        0.01,
        method,
        true,
    )
}

#[test]
fn the_built_beam_steps_as_compiled() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    let built = build(&mut mesh, Method::ContInt).unwrap();
    assert_eq!(built.nodes, [0, 1, 2, 3, 4]);
    assert_eq!(built.elements, [0, 1, 2, 3]);
    let mut error = 0f64;
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (x, _) = mesh.node(r[1] as usize).unwrap();
        for (a, b) in x.iter().zip(&r[3..15]) {
            error = error.max((a - b).abs());
        }
    }
    for r in rows.iter().filter(|r| r[0] == 3.) {
        assert_eq!(&r[2..4], &[r[1], r[1] + 1.]);
        error = error.max((r[4] - (1f64 + 0.2 * 0.2).sqrt() / 4.).abs());
    }
    println!("largest build error {error:e}");
    assert!(error <= BUILD_TOL, "{error:e}");
    let mut error = 0f64;
    for r in rows.iter().filter(|r| r[0] == 2.) {
        mesh.step_chrono_implicit(1e-3).unwrap();
        for n in 0..5 {
            let (x, v) = mesh.node(n).unwrap();
            for (a, b) in x.iter().chain(v).zip(&r[3 + 24 * n..]) {
                error = error.max((a - b).abs());
            }
        }
    }
    println!("largest state error {error:e}");
    assert!(error <= STATE_TOL, "{error:e}");
}

/// The sections of a built beam carry the builder's sizes: a thicker cross section changes the steps.
#[test]
fn the_section_reaches_the_elements() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    build_beam(
        &mut mesh,
        &material(),
        4,
        Vec3::new(0., 0., 0.),
        Vec3::new(1., 0.2, 0.),
        [0.03, 0.02],
        directions(),
        0.01,
        Method::ContInt,
        true,
    )
    .unwrap();
    for _ in 0..30 {
        mesh.step_chrono_implicit(1e-3).unwrap();
    }
    let last = rows.last().unwrap();
    let (x, _) = mesh.node(4).unwrap();
    assert!((x[2] - last[3 + 24 * 4 + 2]).abs() > 1e-6);
}

/// Invalid builds are refused with the mesh unchanged; a second beam continues the numbering.
#[test]
fn invalid_builds_are_refused() {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    let a = Vec3::new(0., 0., 0.);
    let b = Vec3::new(1., 0.2, 0.);
    let nan = Vec3::new(f64::NAN, 0., 0.);
    let m = material();
    let d = directions();
    for (n, a, b, section, d) in [
        (0, a, b, [0.02, 0.03], d),
        (MAX_BUILT_ELEMENTS + 1, a, b, [0.02, 0.03], d),
        (4, nan, b, [0.02, 0.03], d),
        (4, a, nan, [0.02, 0.03], d),
        (4, a, b, [0., 0.03], d),
        (4, a, b, [0.02, f64::NAN], d),
        (4, a, b, [0.02, 0.03], [nan, d[1], d[2]]),
        (4, a, a, [0.02, 0.03], d),
    ] {
        assert!(build_beam(
            &mut mesh,
            &m,
            n,
            a,
            b,
            section,
            d,
            0.01,
            Method::ContInt,
            true
        )
        .is_err());
        assert!(mesh.node(0).is_none());
    }
    build(&mut mesh, Method::PreInt).unwrap();
    let second = build(&mut mesh, Method::PreInt).unwrap();
    assert_eq!(second.nodes, [5, 6, 7, 8, 9]);
    assert_eq!(second.elements, [4, 5, 6, 7]);
}
