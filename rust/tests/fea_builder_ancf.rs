//! ChBuilderBeamANCF_3243::BuildBeam (four ChElementBeamANCF_3243 between two points with three nodal directions) and
//! ChBuilderBeamANCF_3333::BuildBeam (three ChElementBeamANCF_3333 with middle nodes), then 30 steps of
//! ChTimestepperEulerImplicitLinearized with ChSolverSparseLU under gravity with the first node fixed
//! (src/tests/rust/fea-builder-ancf.sh, with --3333 for the second table).
//!
//! Tolerances, declared before the comparison: the built nodes and element sizes are exact up to one rounding
//! (1e-15); the states 1e-10, the bound of the ANCF beam tables of fea_ancf_beam.rs.
use chrono_rs::{
    beam_ancf::MaterialBeamAncf,
    beam_ancf::{BuiltBeam, Segment, MAX_BUILT_ELEMENTS},
    beam_ancf_3243::{build_beam, Method},
    beam_ancf_3333,
    fea::step::Mesh,
    math::Vec3,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-builder-ancf.csv");
const FIXTURE_3333: &str = include_str!("fea-builder-ancf-3333.csv");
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

fn segment(n: usize) -> Segment {
    Segment {
        n,
        a: Vec3::new(0., 0., 0.),
        b: Vec3::new(1., 0.2, 0.),
        fix_first: true,
    }
}

fn build(mesh: &mut Mesh, method: Method) -> Result<BuiltBeam, chrono_rs::ancf_core::Error> {
    build_beam(
        mesh,
        &material(),
        segment(4),
        [0.02, 0.03],
        directions(),
        0.01,
        method,
    )
}

/// The largest difference of the built nodes from the table, then of the 30 steps.
fn replay(mesh: &mut Mesh, rows: &[Vec<f64>], width: usize) -> (f64, f64) {
    let mut built = 0f64;
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let (x, _) = mesh.node(r[1] as usize).unwrap();
        assert_eq!(x.len(), width);
        assert_eq!(r[2] == 1., r[1] == 0.);
        for (a, b) in x.iter().zip(&r[3..]) {
            built = built.max((a - b).abs());
        }
    }
    let nodes = rows.iter().filter(|r| r[0] == 1.).count();
    let mut state = 0f64;
    for r in rows.iter().filter(|r| r[0] == 2.) {
        mesh.step_chrono_implicit(1e-3).unwrap();
        for n in 0..nodes {
            let (x, v) = mesh.node(n).unwrap();
            for (a, b) in x.iter().chain(v).zip(&r[3 + 2 * width * n..]) {
                state = state.max((a - b).abs());
            }
        }
    }
    (built, state)
}

#[test]
fn the_built_beam_steps_as_compiled() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    let built = build(&mut mesh, Method::ContInt).unwrap();
    assert_eq!(built.nodes, [0, 1, 2, 3, 4]);
    assert_eq!(built.elements, [0, 1, 2, 3]);
    for r in rows.iter().filter(|r| r[0] == 3.) {
        assert_eq!(&r[2..4], &[r[1], r[1] + 1.]);
        assert!((r[4] - (1f64 + 0.2 * 0.2).sqrt() / 4.).abs() <= BUILD_TOL);
    }
    let (built, state) = replay(&mut mesh, &rows, 12);
    println!("largest build error {built:e}, state error {state:e}");
    assert!(built <= BUILD_TOL, "{built:e}");
    assert!(state <= STATE_TOL, "{state:e}");
}

/// ChBuilderBeamANCF_3333 numbers the nodes A, then middle and end of each element, and lists (start, end, middle).
#[test]
fn the_built_3333_beam_steps_as_compiled() {
    let rows = csv::rows(FIXTURE_3333);
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    let gradients = [Vec3::new(-0.2, 1., 0.), Vec3::new(0., 0., 1.)];
    let built = beam_ancf_3333::build_beam(
        &mut mesh,
        &material(),
        segment(3),
        [0.02, 0.03],
        gradients,
        0.01,
        Method::ContInt,
    )
    .unwrap();
    assert_eq!(built.nodes, [0, 1, 2, 3, 4, 5, 6]);
    assert_eq!(built.elements, [0, 1, 2]);
    for r in rows.iter().filter(|r| r[0] == 3.) {
        let e = r[1];
        assert_eq!(&r[2..5], &[2. * e, 2. * e + 2., 2. * e + 1.]);
    }
    let (built, state) = replay(&mut mesh, &rows, 9);
    println!("largest build error {built:e}, state error {state:e}");
    assert!(built <= BUILD_TOL, "{built:e}");
    assert!(state <= STATE_TOL, "{state:e}");
}

/// The sections of a built beam carry the builder's sizes: a thicker cross section changes the steps.
#[test]
fn the_section_reaches_the_elements() {
    let rows = csv::rows(FIXTURE);
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    build_beam(
        &mut mesh,
        &material(),
        segment(4),
        [0.03, 0.02],
        directions(),
        0.01,
        Method::ContInt,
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
    mesh.set_compiled_quirks(true);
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
        let segment = Segment {
            n,
            a,
            b,
            fix_first: true,
        };
        assert!(build_beam(&mut mesh, &m, segment, section, d, 0.01, Method::ContInt).is_err());
        assert!(mesh.node(0).is_none());
    }
    let degenerate = [Vec3::new(1., 0.2, 0.), Vec3::new(0., 0., 0.)];
    for gradients in [
        degenerate,
        [Vec3::new(f64::NAN, 1., 0.), Vec3::new(0., 0., 1.)],
    ] {
        let built = beam_ancf_3333::build_beam(
            &mut mesh,
            &m,
            segment(3),
            [0.02, 0.03],
            gradients,
            0.01,
            Method::ContInt,
        );
        assert!(built.is_err());
        assert!(mesh.node(0).is_none());
    }
    build(&mut mesh, Method::PreInt).unwrap();
    let second = build(&mut mesh, Method::PreInt).unwrap();
    assert_eq!(second.nodes, [5, 6, 7, 8, 9]);
    assert_eq!(second.elements, [4, 5, 6, 7]);
}
