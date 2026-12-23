//! ChElementHexaCorot_8 and ChElementHexaCorot_20 against the compiled Chrono
//! classes (`src/tests/rust/fea-hexa-corot.sh`), plus the hexahedron face
//! loader and a static and a transient mesh problem.
//!
//! Tolerances, declared before comparing. Closed-form element values (shape
//! data, stiffness, forces, loads) use `|a - b| <= 1e-11 (1 + |b|)`: the
//! values are O(1) to O(1e3) and only the summation order differs. The mesh
//! solves compare the sparse LU solution of the mixed mesh with Chrono's
//! sparse QR solution; the matrices differ in pivot order, so they use 1e-9.
use chrono_rs::{
    hexa::{
        face_determinant, face_normal, pressure_forces, shape_derivatives, shape_functions,
        Element, Jacobian, Kind, Material, Mesh, FACE_NODES,
    },
    hexa_ancf::MaterialHexaAncf,
    math::Vec3,
    tetra::Rayleigh,
};

const ELEMENT_TOLERANCE: f64 = 1e-11;
const MESH_TOLERANCE: f64 = 1e-9;

#[derive(Default)]
struct Report {
    compared: usize,
    worst: f64,
}

impl Report {
    fn check(&mut self, label: &str, actual: f64, expected: f64, tolerance: f64) {
        let error = (actual - expected).abs() / (1. + expected.abs());
        self.compared += 1;
        self.worst = self.worst.max(error);
        assert!(
            error <= tolerance,
            "{label}: {actual} vs {expected} (error {error})"
        );
    }

    fn all(&mut self, label: &str, actual: &[f64], expected: &[f64], tolerance: f64) {
        assert_eq!(actual.len(), expected.len(), "{label} length");
        for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
            self.check(&format!("{label}[{i}]"), *a, *e, tolerance);
        }
    }
}

fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn vectors(values: &[f64]) -> Vec<Vec3> {
    values
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| Vec3::new(c[0], c[1], c[2]))
        .collect()
}

fn flat(vectors: &[Vec3]) -> Vec<f64> {
    vectors.iter().flat_map(|v| [v.x, v.y, v.z]).collect()
}

fn material(young: f64, poisson: f64, density: f64, alpha: f64, beta: f64) -> Material {
    Material::new(young, poisson, density)
        .unwrap()
        .with_damping(Rayleigh { alpha, beta })
        .unwrap()
}

fn replay_element(kind: Kind, csv: &str) -> Report {
    let (n, d) = (kind.nodes(), kind.dofs());
    let mut report = Report::default();
    let mut geometry: Vec<Vec<Vec3>> = Vec::new();
    let mut positions = Vec::new();
    let mut counts = [0usize; 10];
    for row in rows(csv) {
        let code = row[0] as usize;
        counts[code] += 1;
        match code {
            0 => {
                assert_eq!(row[1] as usize, geometry.len());
                geometry.push(vectors(&row[2..]));
                assert_eq!(geometry[geometry.len() - 1].len(), n);
            }
            1 => {
                let z = Vec3::new(row[1], row[2], row[3]);
                let e = Element::new(kind, &geometry[0], material(300., 0.3, 8., 0., 0.), None)
                    .unwrap();
                let mut at = 4;
                report.all(
                    "N",
                    &shape_functions(kind, z),
                    &row[at..at + n],
                    ELEMENT_TOLERANCE,
                );
                at += n;
                let (jacobian, det) = e.jacobian(z);
                report.all("J", &flat(&jacobian), &row[at..at + 9], ELEMENT_TOLERANCE);
                at += 9;
                let derivatives = shape_derivatives(kind, z);
                let j1: Vec<f64> = (0..3)
                    .flat_map(|axis| derivatives.iter().map(move |g| [g.x, g.y, g.z][axis]))
                    .collect();
                report.all("J1", &j1, &row[at..at + 3 * n], ELEMENT_TOLERANCE);
                at += 3 * n;
                report.check("detJ", det, row[at], ELEMENT_TOLERANCE);
                let (b, _) = e.strain_matrix(z).unwrap();
                report.all("B", &b, &row[at + 1..at + 1 + 6 * d], ELEMENT_TOLERANCE);
            }
            2 => {
                let case = row[1] as usize;
                let e = Element::new(
                    kind,
                    &geometry[case],
                    material(row[3], row[4], row[5], 0., 0.),
                    Some(row[2] as usize),
                )
                .unwrap();
                report.check("volume", e.volume(), row[6], ELEMENT_TOLERANCE);
                report.check("mass", e.lumped_node_mass(), row[7], ELEMENT_TOLERANCE);
                report.all("K", e.stiffness(), &row[8..], ELEMENT_TOLERANCE);
            }
            3 => {
                let e = Element::new(
                    kind,
                    &geometry[0],
                    material(300., 0.3, 8., row[2], row[3]),
                    None,
                )
                .unwrap();
                positions = vectors(&row[4..4 + d]);
                let velocities = vectors(&row[4 + d..4 + 2 * d]);
                let state = e.corotated(&positions, &velocities).unwrap();
                let a: Vec<f64> = state.rotation.iter().flatten().copied().collect();
                let mut at = 4 + 2 * d;
                report.all("A", &a, &row[at..at + 9], ELEMENT_TOLERANCE);
                at += 9;
                report.all(
                    "u",
                    &state.displacement,
                    &row[at..at + d],
                    ELEMENT_TOLERANCE,
                );
                report.all(
                    "Fi",
                    &flat(&state.forces),
                    &row[at + d..at + 2 * d],
                    ELEMENT_TOLERANCE,
                );
            }
            4 => {
                let e = Element::new(kind, &geometry[0], material(300., 0.3, 8., 0., 0.), None)
                    .unwrap();
                let z = Vec3::new(row[2], row[3], row[4]);
                report.all(
                    "strain",
                    &e.strain(&positions, z).unwrap(),
                    &row[5..11],
                    ELEMENT_TOLERANCE,
                );
                report.all(
                    "stress",
                    &e.stress(&positions, z).unwrap(),
                    &row[11..17],
                    ELEMENT_TOLERANCE,
                );
            }
            5 => {
                let e = Element::new(
                    kind,
                    &geometry[0],
                    material(300., 0.3, 8., row[2], row[3]),
                    None,
                )
                .unwrap();
                let h = e.krm(&positions, row[4], row[5], row[6]).unwrap();
                report.all("KRM", &h, &row[7..], ELEMENT_TOLERANCE);
            }
            6 => {
                let e = Element::new(kind, &geometry[0], material(300., 0.3, 8., 0., 0.), None)
                    .unwrap();
                let (loads, det) = e
                    .nodal_load(
                        Vec3::new(row[1], row[2], row[3]),
                        Vec3::new(row[4], row[5], row[6]),
                    )
                    .unwrap();
                report.all("NF", &flat(&loads), &row[7..7 + d], ELEMENT_TOLERANCE);
                report.check("NF detJ", det, row[7 + d], ELEMENT_TOLERANCE);
            }
            7 => {
                let e = Element::new(kind, &geometry[0], material(300., 0.3, 8., 0., 0.), None)
                    .unwrap();
                let g = Vec3::new(row[2], row[3], row[4]);
                let q = e.gravity_forces(g, row[1] as usize).unwrap();
                report.all("gravity", &flat(&q), &row[5..], ELEMENT_TOLERANCE);
            }
            8 => {
                let case = row[1] as usize;
                let corners = FACE_NODES[row[2] as usize].map(|i| geometry[case][i]);
                let det = face_determinant(&corners, 0.3, -0.2, Jacobian::Chrono);
                report.check("face detJ", det, row[5], ELEMENT_TOLERANCE);
                let normal = face_normal(&corners);
                report.all(
                    "normal",
                    &[normal.x, normal.y, normal.z],
                    &row[6..9],
                    ELEMENT_TOLERANCE,
                );
                let (points, pressure) = (row[3] as usize, row[4]);
                let q = pressure_forces(corners, pressure, points, Jacobian::Chrono).unwrap();
                report.all("face Q", &flat(&q), &row[9..], ELEMENT_TOLERANCE);
                assert_eq!(Jacobian::default(), Jacobian::Exact);
                if case == 1 {
                    // A rectangle: Chrono's determinant is four times the true one.
                    let exact =
                        pressure_forces(corners, pressure, points, Jacobian::Exact).unwrap();
                    let total = |q: &[Vec3; 4]| q.iter().fold(Vec3::ZERO, |a, &b| a + b).norm();
                    report.check(
                        "Chrono / exact",
                        total(&q) / total(&exact),
                        4.,
                        ELEMENT_TOLERANCE,
                    );
                    // The box is 2 x 0.5 x 1.5, so the face areas are 1, 3, 0.75, 3, 0.75, 1.
                    let area = [1., 3., 0.75, 3., 0.75, 1.][row[2] as usize];
                    let exact_load =
                        pressure_forces(corners, pressure, points, Jacobian::default());
                    report.check(
                        "pressure x area",
                        total(&exact_load.unwrap()),
                        pressure * area,
                        ELEMENT_TOLERANCE,
                    );
                }
            }
            9 => {
                // A second ComputeStiffnessMatrix call doubles K in Chrono.
                assert!(row[2] < 1e-12, "K2 = 2 K1 within {}", row[2]);
                assert_eq!(row[3], 1.);
            }
            _ => panic!("unknown record {code}"),
        }
    }
    assert_eq!(geometry.len(), 2);
    assert_eq!(counts[1..], [8, 5, 6, 4, 4, 3, 3, 36, 2]);
    report
}

fn replay_mesh(kind: Kind, csv: &str) -> Report {
    let mut report = Report::default();
    let mut nodes = Vec::new();
    let mut elements = Vec::new();
    let mut solution = Vec::new();
    let mut history = Vec::new();
    for row in rows(csv) {
        match row[0] as usize {
            10 => nodes.push((
                Vec3::new(row[2], row[3], row[4]),
                row[5] != 0.,
                row[6] != 0.,
            )),
            11 => elements.push(row[2..].iter().map(|&v| v as usize).collect::<Vec<_>>()),
            12 => solution.push(Vec3::new(row[2], row[3], row[4])),
            13 => history.push(row),
            code => panic!("unknown record {code}"),
        }
    }
    assert_eq!(history.len(), 10);
    assert_eq!(solution.len(), nodes.len());
    let steel = material(2.0e4, 0.3, 1., 0.1, 0.002);
    let build = || {
        let mut mesh = Mesh::new(Vec3::new(0., 0., -9.81)).unwrap();
        mesh.set_compiled_quirks(true);
        for &(position, fixed, _) in &nodes {
            mesh.add_node(position, fixed).unwrap();
        }
        for ids in &elements {
            mesh.add_element(kind, ids, steel, None).unwrap();
        }
        for (id, &(_, _, loaded)) in nodes.iter().enumerate() {
            if loaded {
                mesh.set_load(id, Vec3::new(0., 0.2, -0.5)).unwrap();
            }
        }
        mesh
    };
    let mut stat = build();
    stat.solve_static_linear().unwrap();
    for (id, expected) in solution.iter().enumerate() {
        let p = stat.position(id).unwrap();
        report.all(
            "static",
            &[p.x, p.y, p.z],
            &[expected.x, expected.y, expected.z],
            MESH_TOLERANCE,
        );
    }
    let mut mesh = build();
    for (step, row) in history.iter().enumerate() {
        mesh.step_chrono_implicit(0.01).unwrap();
        assert_eq!(row[1] as usize, step + 1);
        report.check("time", mesh.time(), row[2], 1e-14);
        for id in 0..nodes.len() {
            let (p, v) = (mesh.position(id).unwrap(), mesh.velocity(id).unwrap());
            report.all(
                "transient",
                &[p.x, p.y, p.z, v.x, v.y, v.z],
                &row[3 + 6 * id..9 + 6 * id],
                MESH_TOLERANCE,
            );
        }
    }
    report
}

fn summary(name: &str, report: &Report) {
    println!(
        "{name}: {} values compared, largest scaled error {:e}",
        report.compared, report.worst
    );
}

#[test]
fn hexa8_matches_chrono() {
    summary(
        "hexa8",
        &replay_element(Kind::Hexa8, include_str!("fea-hexa8.csv")),
    );
}

#[test]
fn hexa20_matches_chrono() {
    summary(
        "hexa20",
        &replay_element(Kind::Hexa20, include_str!("fea-hexa20.csv")),
    );
}

#[test]
fn hexa8_mesh_matches_chrono() {
    summary(
        "hexa8 mesh",
        &replay_mesh(Kind::Hexa8, include_str!("fea-hexa8-mesh.csv")),
    );
}

#[test]
fn hexa20_mesh_matches_chrono() {
    summary(
        "hexa20 mesh",
        &replay_mesh(Kind::Hexa20, include_str!("fea-hexa20-mesh.csv")),
    );
}

#[test]
fn ancf_material_matches_chrono() {
    let mut report = Report::default();
    let table = rows(include_str!("fea-hexa-ancf-material.csv"));
    assert_eq!(table.len(), 4);
    for (i, row) in table.iter().enumerate() {
        assert_eq!(row[0] as usize, 14);
        let (e, nu, g) = (
            [row[2], row[3], row[4]],
            [row[5], row[6], row[7]],
            [row[8], row[9], row[10]],
        );
        let material = if i == 0 {
            MaterialHexaAncf::isotropic(row[1], e[0], nu[0])
        } else {
            MaterialHexaAncf::orthotropic(row[1], e, nu, g)
        }
        .unwrap();
        let d: Vec<f64> = material.stiffness().iter().flatten().copied().collect();
        report.all("D", &d, &row[11..], ELEMENT_TOLERANCE);
    }
    summary("ancf material", &report);
}
