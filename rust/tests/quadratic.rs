//! C3D10 patch tests for the same unit-cube mesh used by WebAssembly.

use chrono_rs::{
    harmonic,
    math::Vec3,
    mesh_io::MeshData,
    tetra10::{self, Element},
};

const INPUT: &str = include_str!("../web/quadratic.inp");
const YOUNG: f64 = 1e6;
const DENSITY: f64 = 1000.;
const PRESSURE: f64 = 1000.;

fn cube() -> (MeshData, Vec<f64>, Vec<f64>) {
    let data = MeshData::abaqus_quadratic(INPUT).unwrap();
    assert_eq!(data.points.len(), 27);
    assert_eq!(data.quadratic.len(), 6);
    assert_eq!(data.sets["BASE"], (0..9).collect::<Vec<_>>());
    assert_eq!(data.sets["TOP"], (18..27).collect::<Vec<_>>());
    let fixed: Vec<_> = (0..data.points.len())
        .map(|i| data.sets["BASE"].contains(&i))
        .collect();
    let elements: Vec<_> = data
        .quadratic
        .iter()
        .map(|&nodes| Element {
            nodes,
            young: YOUNG,
            poisson: 0.,
            density: DENSITY,
        })
        .collect();
    let (k, m) = tetra10::assemble(&data.points, &fixed, &elements).unwrap();
    assert_eq!(k.len(), 54 * 54);
    assert_eq!(m.len(), k.len());
    (data, k, m)
}

#[test]
fn top_pressure_gives_uniform_axial_compression() {
    let (data, k, m) = cube();
    let boundary = data.quadratic_boundary().unwrap();
    assert_eq!(boundary.len(), 12);
    let top: Vec<_> = boundary
        .into_iter()
        .filter(|face| face.iter().all(|i| data.sets["TOP"].contains(i)))
        .collect();
    assert_eq!(top.len(), 2);
    let forces = data.quadratic_pressure_load(&top, PRESSURE).unwrap();
    assert_eq!(forces.len(), data.points.len());
    // A constant pressure integrates to zero at the quadratic corners and
    // one third of the triangle force at each midside node. Label 23 lies
    // on the diagonal shared by both loaded triangles.
    for (index, &force) in forces.iter().enumerate() {
        let area = match index + 1 {
            20 | 22 | 24 | 26 => 1. / 6.,
            23 => 1. / 3.,
            _ => 0.,
        };
        assert!(
            (force + Vec3::Z * (PRESSURE * area)).norm() < 1e-10,
            "node {} force {force:?}",
            index + 1
        );
    }

    // The first nine nodes are fixed. Use the zero-frequency limit of the
    // dynamic stiffness solve to obtain the static displacement.
    let load: Vec<_> = forces[9..].iter().flat_map(|p| [p.x, p.y, p.z]).collect();
    let response = harmonic::solve(&k, &m, &load, 0., 0., 0.).unwrap();
    assert!(response.imaginary.iter().all(|&v| v == 0.));
    for (p, u) in data.points[9..]
        .iter()
        .zip(response.real.as_chunks::<3>().0)
    {
        let displacement = Vec3::new(u[0], u[1], u[2]);
        let expected = -Vec3::Z * (p.z * PRESSURE / YOUNG);
        assert!(
            (displacement - expected).norm() < 1e-12,
            "point {p:?}, displacement {displacement:?}"
        );
    }
}

#[test]
fn quadratic_field_integrates_exact_strain_and_kinetic_energy() {
    let (data, k, m) = cube();
    // C3D10 interpolates u=(0,0,z²) exactly, including the center node.
    // The clamped face has zero displacement in this field.
    let u: Vec<_> = data.points[9..]
        .iter()
        .flat_map(|p| [0., 0., p.z * p.z])
        .collect();
    let energy = |matrix: &[f64]| -> f64 {
        matrix
            .chunks_exact(u.len())
            .zip(&u)
            .map(|(row, ui)| 0.5 * ui * row.iter().zip(&u).map(|(a, b)| a * b).sum::<f64>())
            .sum()
    };
    // Integrate E(2z)²/2 and ρ(z²)²/2 over the unit cube.
    assert!((energy(&k) / YOUNG - 2. / 3.).abs() < 1e-12);
    assert!((energy(&m) / DENSITY - 1. / 10.).abs() < 1e-12);

    // The axial stress varies linearly with z inside every tetrahedron.
    let bary = [0.1, 0.2, 0.3, 0.4];
    for nodes in &data.quadratic {
        let points = nodes.map(|i| data.points[i]);
        let local = points.map(|p| Vec3::Z * p.z.powi(2));
        let stress = tetra10::stress(&points, &local, YOUNG, 0., bary).unwrap();
        let z: f64 = points.iter().zip(bary).map(|(p, w)| p.z * w).sum();
        let expected = [0., 0., 2. * z, 0., 0., 0.];
        for (s, strain) in stress.into_iter().zip(expected) {
            assert!((s / YOUNG - strain).abs() < 1e-12);
        }
    }
}
