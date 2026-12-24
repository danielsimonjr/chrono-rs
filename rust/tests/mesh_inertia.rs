//! Manufacture a complex displacement u(x,y,z) = y d on Chrono's TetGen beam.
//! The clamp at y=0 is exact for arbitrary axial and transverse components
//! of d. Constant stress gives surface tractions, while acceleration and
//! mass-proportional damping require a linearly varying volume load.
use chrono_rs::{
    math::Vec3,
    mesh_io::{HarmonicOptions, MeshData},
};
use std::f64::consts::TAU;

const YOUNG: f64 = 1e6;
const POISSON: f64 = 0.25;
const DENSITY: f64 = 1000.;
const FREQUENCY: f64 = 9.;
const ALPHA: f64 = 0.8;
const BETA: f64 = 0.001;

// Compute integral rho N_i y dV by the symmetric four-point tetrahedral
// quadrature, exact for degree two. This avoids assembling a mass matrix.
fn mass_moments(mesh: &MeshData) -> Vec<f64> {
    let mut moments = vec![0.; mesh.points.len()];
    let small = (5. - 5_f64.sqrt()) / 20.;
    let large = 1. - 3. * small;
    for &nodes in &mesh.tetrahedra {
        let points = nodes.map(|i| mesh.points[i]);
        let [a, b, c, d] = points;
        let volume = (b - a).dot((c - a).cross(d - a)).abs() / 6.;
        for corner in 0..4 {
            let mut shape = [small; 4];
            shape[corner] = large;
            let y: f64 = points.iter().zip(shape).map(|(p, n)| p.y * n).sum();
            for (i, n) in nodes.into_iter().zip(shape) {
                moments[i] += DENSITY * volume * 0.25 * n * y;
            }
        }
    }
    // Integral over the full prism is rho * area * length² / 2.
    assert!((moments.iter().sum::<f64>() - 2.4).abs() < 1e-12);
    moments
}

// For u = y d, sigma = lambda d_y I + mu (d ⊗ e_y + e_y ⊗ d).
// Integrate sigma n over each triangle, sharing it equally among its nodes.
fn surface_load(mesh: &MeshData, faces: &[[usize; 3]], d: Vec3) -> Vec<Vec3> {
    let mut forces = vec![Vec3::ZERO; mesh.points.len()];
    let mu = YOUNG / (2. * (1. + POISSON));
    let lambda = 2. * mu * POISSON / (1. - 2. * POISSON);
    let center = 0.5 * Vec3::Y;
    for &face in faces {
        let [a, b, c] = face.map(|i| mesh.points[i]);
        let mut area = 0.5 * (b - a).cross(c - a);
        if area.dot(a - center) < 0. {
            area = -area;
        }
        let force = lambda * d.y * area + mu * (area.y * d + d.dot(area) * Vec3::Y);
        for i in face {
            forces[i] += force / 3.;
        }
    }
    forces
}

#[test]
fn tetrahedral_beam_reproduces_complex_uniform_strain_with_distributed_inertia() {
    let mesh = MeshData::tetgen(
        include_str!("../../data/fea/beam.node"),
        include_str!("../../data/fea/beam.ele"),
    )
    .unwrap();
    assert_eq!(mesh.points.len(), 208);
    assert_eq!(mesh.tetrahedra.len(), 450);
    let fixed: Vec<_> = mesh.points.iter().map(|p| p.y == 0.).collect();
    let faces = mesh.boundary().unwrap();
    let moments = mass_moments(&mesh);
    let re = Vec3::new(0.0007, -0.001, 0.0003);
    let im = Vec3::new(-0.0004, 0.0002, 0.0008);
    let omega = TAU * FREQUENCY;
    // Split (1+i omega beta) K u + (-omega²+i omega alpha) M u
    // into the two spatial load fields before integrating.
    let mut real = surface_load(&mesh, &faces, re - omega * BETA * im);
    let mut imaginary = surface_load(&mesh, &faces, im + omega * BETA * re);
    for (i, moment) in moments.into_iter().enumerate() {
        real[i] -= moment * (omega * omega * re + omega * ALPHA * im);
        imaginary[i] += moment * (omega * ALPHA * re - omega * omega * im);
    }
    let factor = mesh
        .factor_harmonic(
            &fixed,
            HarmonicOptions {
                young: YOUNG,
                poisson: POISSON,
                density: DENSITY,
                frequency: FREQUENCY,
                alpha: ALPHA,
                beta: BETA,
                max_entries: 1_000_000,
            },
        )
        .unwrap();
    let (u, v) = factor.solve(&real, &imaginary).unwrap();
    assert_eq!(u.len(), mesh.points.len());
    assert_eq!(v.len(), mesh.points.len());
    for (i, p) in mesh.points.iter().enumerate() {
        let error = (u[i] - p.y * re).norm().hypot((v[i] - p.y * im).norm());
        assert!(
            error < 1e-10,
            "node {i} complex displacement error {error} m"
        );
        if fixed[i] {
            assert_eq!(u[i], Vec3::ZERO);
            assert_eq!(v[i], Vec3::ZERO);
        }
    }
}
