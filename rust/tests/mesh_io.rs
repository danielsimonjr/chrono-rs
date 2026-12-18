//! Import an original Chrono TetGen fixture and compare its static response
//! to the constant-strain solution for a uniformly compressed prism.

use chrono_rs::{fea::Mesh, math::Vec3, mesh_io::MeshData};

const NODES: &str = include_str!("../../data/fea/beam.node");
const ELEMENTS: &str = include_str!("../../data/fea/beam.ele");
const PRESSURE: f64 = 1_000.;
const YOUNG: f64 = 1_000_000.;
const DENSITY: f64 = 1_000.;
const AREA: f64 = 0.12 * 0.04;
const LENGTH: f64 = 1.;

fn resultant(data: &MeshData, forces: &[Vec3]) -> (Vec3, Vec3) {
    assert_eq!(forces.len(), data.points.len());
    let mut total = Vec3::ZERO;
    let mut moment = Vec3::ZERO;
    for (&point, &force) in data.points.iter().zip(forces) {
        total += force;
        moment += point.cross(force);
    }
    (total, moment)
}

#[test]
fn closed_boundary_pressure_balances_force_and_moment() {
    let data = MeshData::tetgen(NODES, ELEMENTS).unwrap();
    let boundary = data.boundary().unwrap();
    assert_eq!(boundary.len(), 412);
    let forces = data.pressure_load(&boundary, PRESSURE).unwrap();
    let (total, moment) = resultant(&data, &forces);
    assert!(total.norm() < 1e-12);
    assert!(moment.norm() < 1e-12);
    // At every vertex of this convex beam the local resultant points inward.
    let center = Vec3::Y * (LENGTH * 0.5);
    for (&point, &force) in data.points.iter().zip(&forces) {
        assert!(force.dot(center - point) > 0.);
    }
}

#[test]
fn tetgen_beam_end_pressure_gives_uniform_axial_compression() {
    let data = MeshData::tetgen(NODES, ELEMENTS).unwrap();
    assert_eq!(data.points.len(), 208);
    assert_eq!(data.tetrahedra.len(), 450);
    let end: Vec<_> = data
        .boundary()
        .unwrap()
        .into_iter()
        .filter(|face| face.iter().all(|&i| data.points[i].y == LENGTH))
        .collect();
    assert_eq!(end.len(), 6);
    let forces = data.pressure_load(&end, PRESSURE).unwrap();
    let (total, moment) = resultant(&data, &forces);
    assert!((total + Vec3::Y * (AREA * PRESSURE)).norm() < 1e-12);
    assert!(moment.norm() < 1e-12);

    let mut mesh = Mesh::default();
    for (&point, &force) in data.points.iter().zip(&forces) {
        let id = mesh.add_node(point, point.y == 0.).unwrap();
        mesh.set_load(id, force).unwrap();
    }
    for &ids in &data.tetrahedra {
        // Zero Poisson ratio prevents the clamp from opposing lateral strain.
        mesh.add_tetra(ids, DENSITY, YOUNG, 0.).unwrap();
    }
    let mass: f64 = (0..data.points.len())
        .map(|i| mesh.node(i).unwrap().mass)
        .sum();
    assert!((mass - DENSITY * AREA * LENGTH).abs() < 1e-12);

    mesh.solve_static().unwrap();
    for (i, &point) in data.points.iter().enumerate() {
        let expected = point - Vec3::Y * (point.y * PRESSURE / YOUNG);
        let error = (mesh.node(i).unwrap().position - expected).norm();
        assert!(error < 1e-10, "node {i} position error {error} m");
    }
    for i in 0..data.tetrahedra.len() {
        let measured = mesh.tetra_stress(i).unwrap();
        let expected = [0., -PRESSURE, 0., 0., 0., 0.];
        for (actual, target) in measured.into_iter().zip(expected) {
            assert!(
                (actual - target).abs() < PRESSURE * 1e-8,
                "tetrahedron {i} stress {measured:?} Pa"
            );
        }
    }
}
