//! ChMaterialShellReissner and ChElementShellReissner4 against the compiled
//! Chrono classes (`src/tests/rust/fea-reissner-shell.sh`): layer stresses and
//! tangent and damping matrices, element shape data, internal forces, K, R and
//! M at six states of four layered elements, nodal loads, and a static and a
//! transient mesh problem.
//!
//! Tolerances, declared before comparing. Every record is compared as a whole:
//! `max|a - b| <= TOLERANCE * max(1, max|expected|, scale)`. For the layer
//! records `scale` is zero. For the element records `scale` is the largest
//! internal force of the element over its states: forces and matrices are sums
//! of terms of that size, so round-off in a nearly cancelling state (a rigid
//! motion) is proportional to it and not to the small result. The tolerance is
//! 1e-11, the same as the closed-form checks of the other element replays.
//! The mesh solves compare a dense LU solution with Chrono's sparse QR
//! solution of a shell system whose bending stiffness is about 1e-4 of its
//! membrane stiffness, so positions, rotations and velocities use 1e-8.
use chrono_rs::{
    math::{Quat, Vec3},
    shell_reissner::{Elasticity, Element, Error, Layer, Material, Mesh, Node},
};

const TOLERANCE: f64 = 1e-11;
const MESH_TOLERANCE: f64 = 1e-8;

#[derive(Default)]
struct Report {
    compared: usize,
    worst: f64,
}

impl Report {
    fn check(&mut self, label: &str, actual: &[f64], expected: &[f64], scale: f64, tolerance: f64) {
        assert_eq!(actual.len(), expected.len(), "{label} length");
        let reach = expected.iter().fold(scale.max(1.), |m, v| m.max(v.abs()));
        let error = actual
            .iter()
            .zip(expected)
            .fold(0., |m: f64, (a, e)| m.max((a - e).abs()))
            / reach;
        self.compared += expected.len();
        self.worst = self.worst.max(error);
        assert!(error <= tolerance, "{label}: relative error {error}");
    }
}

fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn generic_matrix() -> [[f64; 12]; 12] {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            if i == j {
                4.0e5 * (1. + 0.1 * i as f64)
            } else {
                1.0e3 / (1. + (i + j) as f64)
            }
        })
    })
}

fn material(kind: f64, p: &[f64], rho: f64, damping: f64) -> Material {
    let elasticity = match kind as u32 {
        0 => Elasticity::isotropic(p[0], p[2], p[6], p[7]),
        1 => Elasticity::orthotropic(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]),
        2 => Elasticity::orthotropic_isotropic(p[0], p[2], p[6], p[7]),
        _ => Elasticity::generic(generic_matrix()),
    }
    .unwrap();
    Material::new(rho, elasticity, (damping > 0.).then_some(damping)).unwrap()
}

fn flat<const R: usize>(m: &[[f64; R]]) -> Vec<f64> {
    m.iter().flatten().copied().collect()
}

fn nodes(x: &[f64], q: &[f64], v: &[f64], w: &[f64]) -> [Node; 4] {
    std::array::from_fn(|i| Node {
        position: Vec3::new(x[3 * i], x[3 * i + 1], x[3 * i + 2]),
        rotation: Quat::new(q[4 * i], q[4 * i + 1], q[4 * i + 2], q[4 * i + 3]),
        velocity: Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]),
        angular_velocity: Vec3::new(w[3 * i], w[3 * i + 1], w[3 * i + 2]),
    })
}

fn replay_material(csv: &str) -> Report {
    let mut report = Report::default();
    let mut count = 0;
    for row in rows(csv) {
        assert_eq!(row[0] as usize, 6);
        assert_eq!(row.len(), 351);
        let (kind, p) = (row[1], &row[2..10]);
        let (rho, damping, z_inf, z_sup, angle) = (row[10], row[11], row[12], row[13], row[14]);
        let strain: [f64; 12] = row[15..27].try_into().unwrap();
        let mut m = material(kind, p, rho, damping);
        report.check(
            "stress",
            &m.stress(&strain, z_inf, z_sup, angle),
            &row[27..39],
            0.,
            TOLERANCE,
        );
        report.check(
            "C",
            &flat(&m.stiffness(z_inf, z_sup, angle)),
            &row[39..183],
            0.,
            TOLERANCE,
        );
        let rate: [f64; 12] = row[183..195].try_into().unwrap();
        report.check(
            "damping stress",
            &m.damping_stress(&rate, z_inf, z_sup, angle),
            &row[195..207],
            0.,
            TOLERANCE,
        );
        report.check(
            "R",
            &flat(&m.damping_matrix(z_inf, z_sup, angle)),
            &row[207..351],
            0.,
            TOLERANCE,
        );
        count += 1;
    }
    assert_eq!(count, 24);
    report
}

struct Case {
    element: Element,
    scale: f64,
    state2: Option<[Node; 4]>,
}

fn replay_element(csv: &str) -> Report {
    let mut report = Report::default();
    let all = rows(csv);
    let mut counts = [0usize; 6];
    let mut layers: Vec<Layer> = Vec::new();
    let mut case: Option<Case> = None;
    for (at, row) in all.iter().enumerate() {
        let code = row[0] as usize;
        counts[code] += 1;
        match code {
            1 => {
                if row[2] == 0. {
                    layers.clear();
                }
                layers.push(Layer {
                    thickness: row[3],
                    angle: row[4],
                    material: material(row[5], &row[6..14], row[14], row[15]),
                });
            }
            2 => {
                let reference = nodes(&row[3..15], &row[15..31], &[0.; 12], &[0.; 12]);
                let z_bottom = (row[2] < 1e8).then_some(row[2]);
                let element =
                    Element::new(&reference, std::mem::take(&mut layers), z_bottom).unwrap();
                report.check(
                    "thickness",
                    &[element.thickness()],
                    &[row[31]],
                    0.,
                    TOLERANCE,
                );
                report.check("density", &[element.density()], &[row[32]], 0., TOLERANCE);
                report.check("lenX", &[element.length_x()], &[row[33]], 0., TOLERANCE);
                report.check("lenY", &[element.length_y()], &[row[34]], 0., TOLERANCE);
                // Largest internal force of this case, the size of the cancelling terms.
                let scale = all[at + 1..]
                    .iter()
                    .take_while(|r| r[0] as usize != 2 && r[0] as usize != 1)
                    .filter(|r| r[0] as usize == 3)
                    .flat_map(|r| r[55..79].iter())
                    .fold(0., |m: f64, v| m.max(v.abs()));
                case = Some(Case {
                    element,
                    scale,
                    state2: None,
                });
            }
            3 => {
                let c = case.as_mut().unwrap();
                let state = nodes(&row[3..15], &row[15..31], &row[31..43], &row[43..55]);
                let label = format!("case {} state {}", row[1], row[2]);
                let fi = c.element.internal_forces(&state).unwrap();
                report.check(
                    &format!("{label} Fi"),
                    &fi,
                    &row[55..79],
                    c.scale,
                    TOLERANCE,
                );
                let m = c.element.matrices(&state).unwrap();
                report.check(
                    &format!("{label} K"),
                    &flat(&m.stiffness),
                    &row[79..655],
                    c.scale,
                    TOLERANCE,
                );
                report.check(
                    &format!("{label} R"),
                    &flat(&m.damping),
                    &row[655..1231],
                    c.scale,
                    TOLERANCE,
                );
                report.check(
                    &format!("{label} M"),
                    &flat(&m.mass),
                    &row[1231..1807],
                    0.,
                    TOLERANCE,
                );
                let combined = c.element.krm(&state, 0.7, 0.3, 1.9).unwrap();
                let expected: Vec<f64> = (0..576)
                    .map(|i| 0.7 * row[79 + i] + 0.3 * row[655 + i] + 1.9 * row[1231 + i])
                    .collect();
                report.check(
                    &format!("{label} KRM"),
                    &flat(&combined),
                    &expected,
                    c.scale,
                    TOLERANCE,
                );
                if row[2] == 2. {
                    c.state2 = Some(state);
                }
            }
            4 => {
                let c = case.as_ref().unwrap();
                let (x, y) = (row[2], row[3]);
                let n = chrono_rs::shell_reissner::shape_functions([x, y]);
                report.check("N", &n, &row[4..8], 0., TOLERANCE);
                let d = chrono_rs::shell_reissner::shape_derivatives([x, y]);
                let dx: Vec<f64> = d.iter().map(|v| v[0]).collect();
                let dy: Vec<f64> = d.iter().map(|v| v[1]).collect();
                report.check("Nx", &dx, &row[8..12], 0., TOLERANCE);
                report.check("Ny", &dy, &row[12..16], 0., TOLERANCE);
                let normal = c.element.normal(c.state2.as_ref().unwrap(), x, y);
                report.check(
                    "normal",
                    &[normal.x, normal.y, normal.z],
                    &row[16..19],
                    0.,
                    TOLERANCE,
                );
            }
            5 => {
                let c = case.as_ref().unwrap();
                let f: [f64; 6] = row[5..11].try_into().unwrap();
                let (q2, det2) = c.element.nodal_load(row[2], row[3], &f, false);
                report.check("Qi", &q2, &row[11..35], 0., TOLERANCE);
                report.check("detJ", &[det2], &[row[35]], 0., TOLERANCE);
                let (q3, det3) = c.element.nodal_load(row[2], row[3], &f, true);
                report.check("Qi volume", &q3, &row[36..60], 0., TOLERANCE);
                report.check("detJ volume", &[det3], &[row[60]], 0., TOLERANCE);
            }
            other => panic!("unknown record {other}"),
        }
    }
    assert_eq!(counts, [0, 6, 4, 24, 16, 16]);
    report
}

// The layers of the mesh elements of the generator.
fn mesh_layers() -> Vec<Layer> {
    vec![
        Layer {
            thickness: 0.01,
            angle: 0.,
            material: material(0., &[2.0e7, 0., 0.3, 0., 0., 0., 1., 0.1], 1000., 0.004),
        },
        Layer {
            thickness: 0.01,
            angle: 0.5,
            material: material(
                1.,
                &[3.0e7, 1.0e7, 0.3, 4.0e6, 3.0e6, 2.5e6, 0.85, 0.1],
                1500.,
                0.004,
            ),
        },
    ]
}

fn replay_mesh(csv: &str) -> Report {
    let mut report = Report::default();
    let all = rows(csv);
    let mut ids = Vec::new();
    let mut element_nodes: Vec<[usize; 4]> = Vec::new();
    let mut statics = Vec::new();
    let mut steps = Vec::new();
    for row in &all {
        match row[0] as usize {
            10 => ids.push(row[1] as usize),
            11 => element_nodes.push([
                row[2] as usize,
                row[3] as usize,
                row[4] as usize,
                row[5] as usize,
            ]),
            12 => statics.push(row.clone()),
            13 => steps.push(row.clone()),
            other => panic!("unknown record {other}"),
        }
    }
    let build = || {
        let mut m = Mesh::new();
        for row in all.iter().filter(|r| r[0] as usize == 10) {
            let node = Node::new(
                Vec3::new(row[2], row[3], row[4]),
                Quat::new(row[5], row[6], row[7], row[8]),
            );
            let id = m.add_node(node, row[9] == 1.).unwrap();
            m.set_load(
                id,
                Vec3::new(row[10], row[11], row[12]),
                Vec3::new(row[13], row[14], row[15]),
            )
            .unwrap();
        }
        for ids in &element_nodes {
            let reference: [Node; 4] = std::array::from_fn(|i| *m.node(ids[i]).unwrap());
            let element = Element::new(&reference, mesh_layers(), None).unwrap();
            m.add_element(*ids, element).unwrap();
        }
        m
    };
    let compare = |m: &Mesh,
                   row: &[f64],
                   first: usize,
                   with_velocity: bool,
                   report: &mut Report,
                   label: &str| {
        let count = ids.len();
        let stride = if with_velocity { 13 } else { 7 };
        for id in 0..count {
            let node = m.node(id).unwrap();
            let at = first + stride * id;
            let mut actual = vec![
                node.position.x,
                node.position.y,
                node.position.z,
                node.rotation.w,
                node.rotation.x,
                node.rotation.y,
                node.rotation.z,
            ];
            if with_velocity {
                actual.extend([
                    node.velocity.x,
                    node.velocity.y,
                    node.velocity.z,
                    node.angular_velocity.x,
                    node.angular_velocity.y,
                    node.angular_velocity.z,
                ]);
            }
            report.check(
                &format!("{label} node {id}"),
                &actual,
                &row[at..at + stride],
                0.,
                MESH_TOLERANCE,
            );
        }
    };
    // Static: one linear step.
    let mut m = build();
    m.solve_static_linear().unwrap();
    for row in &statics {
        let id = row[1] as usize;
        let node = m.node(id).unwrap();
        let mut actual = vec![
            node.position.x,
            node.position.y,
            node.position.z,
            node.rotation.w,
            node.rotation.x,
            node.rotation.y,
            node.rotation.z,
        ];
        actual.extend([
            node.velocity.x,
            node.velocity.y,
            node.velocity.z,
            node.angular_velocity.x,
            node.angular_velocity.y,
            node.angular_velocity.z,
        ]);
        report.check(
            &format!("static node {id}"),
            &actual,
            &row[2..15],
            0.,
            MESH_TOLERANCE,
        );
    }
    // Transient: ten steps from the initial velocities of the generator.
    let mut m = build();
    for id in 0..ids.len() {
        if all
            .iter()
            .any(|r| r[0] as usize == 10 && r[1] as usize == id && r[9] == 0.)
        {
            m.set_velocity(
                id,
                Vec3::new(0., 0.05 * id as f64, 0.1),
                Vec3::new(0.02 * id as f64, 0.01, 0.),
            )
            .unwrap();
        }
    }
    for row in &steps {
        m.step_chrono_implicit(0.005).unwrap();
        report.check("time", &[m.time()], &[row[2]], 0., TOLERANCE);
        compare(&m, row, 3, true, &mut report, &format!("step {}", row[1]));
    }
    assert_eq!(steps.len(), 10);
    assert_eq!(statics.len(), 6);
    report
}

#[test]
fn material_matches_chrono() {
    let report = replay_material(include_str!("fea-reissner-material.csv"));
    println!(
        "material: {} values, worst {:e}",
        report.compared, report.worst
    );
}

#[test]
fn element_matches_chrono() {
    let report = replay_element(include_str!("fea-reissner-element.csv"));
    println!(
        "element: {} values, worst {:e}",
        report.compared, report.worst
    );
}

#[test]
fn mesh_matches_chrono() {
    let report = replay_mesh(include_str!("fea-reissner-mesh.csv"));
    println!("mesh: {} values, worst {:e}", report.compared, report.worst);
}

fn square(thickness: f64, rho: f64) -> (Element, [Node; 4]) {
    let q = Quat::IDENTITY;
    let reference = [
        Node::new(Vec3::new(1., 1., 0.), q),
        Node::new(Vec3::new(0., 1., 0.), q),
        Node::new(Vec3::new(0., 0., 0.), q),
        Node::new(Vec3::new(1., 0., 0.), q),
    ];
    let layer = Layer {
        thickness,
        angle: 0.,
        material: Material::new(
            rho,
            Elasticity::isotropic(2.1e7, 0.3, 1., 0.1).unwrap(),
            None,
        )
        .unwrap(),
    };
    (
        Element::new(&reference, vec![layer], None).unwrap(),
        reference,
    )
}

#[test]
fn mass_and_translation_are_analytic() {
    let (mut element, mut nodes) = square(0.02, 900.);
    for n in &mut nodes {
        n.position += Vec3::new(0.3, -0.2, 0.5);
    }
    let fi = element.internal_forces(&nodes).unwrap();
    assert!(fi.iter().all(|f| f.abs() < 1e-8), "translation: {fi:?}");
    let m = element.matrices(&nodes).unwrap().mass;
    let translation: f64 = (0..4).map(|n| m[6 * n][6 * n]).sum();
    // Unit square: mass = rho t A.
    assert!((translation - 18.).abs() < 1e-12, "{translation}");
    for n in 0..4 {
        for c in 0..3 {
            assert_eq!(m[6 * n + c][6 * n + c], m[6 * n][6 * n]);
        }
    }
}

#[test]
fn centered_membrane_stiffness_is_closed_form() {
    let e = Elasticity::isotropic(2.1e7, 0.3, 1., 0.1).unwrap();
    let h = 0.02;
    let c = e.stiffness(-h / 2., h / 2., 0.);
    let membrane = 2.1e7 * h / (1. - 0.09);
    assert!((c[0][0] - membrane).abs() < 1e-9 * membrane);
    assert!((c[0][4] - 0.3 * membrane).abs() < 1e-9 * membrane);
    // The orthotropic law of the same isotropic solid agrees on the membrane block.
    let o = Elasticity::orthotropic_isotropic(2.1e7, 0.3, 1., 0.1).unwrap();
    let d = o.stiffness(-h / 2., h / 2., 0.);
    assert!((d[0][0] - membrane).abs() < 1e-9 * membrane);
    assert!((d[0][4] - 0.3 * membrane).abs() < 1e-9 * membrane);
}

#[test]
fn invalid_input_is_rejected_with_state_unchanged() {
    assert_eq!(
        Elasticity::isotropic(-1., 0.3, 1., 0.1),
        Err(Error::InvalidMaterial)
    );
    assert_eq!(
        Elasticity::isotropic(1e7, 1.0, 1., 0.1),
        Err(Error::InvalidMaterial)
    );
    assert_eq!(
        Elasticity::orthotropic(1e7, 1e7, 1.2, 1e6, 1e6, 1e6, 1., 0.1),
        Err(Error::InvalidMaterial)
    );
    assert_eq!(
        Elasticity::isotropic(1e7, 0.3, f64::NAN, 0.1),
        Err(Error::InvalidMaterial)
    );
    let e = Elasticity::isotropic(1e7, 0.3, 1., 0.1).unwrap();
    assert!(Material::new(-1., e.clone(), None).is_err());
    assert!(Material::new(1., e.clone(), Some(f64::NAN)).is_err());

    let (mut element, nodes) = square(0.02, 900.);
    assert_eq!(
        Element::new(&nodes, vec![], None).err(),
        Some(Error::InvalidLayer)
    );
    let flat_layer = |t: f64| Layer {
        thickness: t,
        angle: 0.,
        material: Material::new(1., e.clone(), None).unwrap(),
    };
    assert_eq!(
        Element::new(&nodes, vec![flat_layer(0.)], None).err(),
        Some(Error::InvalidLayer)
    );
    let mut bad = nodes;
    bad[1].position.x = f64::NAN;
    assert_eq!(
        Element::new(&bad, vec![flat_layer(0.01)], None).err(),
        Some(Error::InvalidGeometry)
    );
    let mut bad = nodes;
    bad[2].rotation = Quat::new(2., 0., 0., 0.);
    assert_eq!(
        Element::new(&bad, vec![flat_layer(0.01)], None).err(),
        Some(Error::InvalidGeometry)
    );
    // Collapsed element: two coincident corners leave no area at a Gauss point.
    let mut collapsed = nodes;
    collapsed[1].position = collapsed[0].position;
    collapsed[2].position = collapsed[3].position;
    assert_eq!(
        Element::new(&collapsed, vec![flat_layer(0.01)], None).err(),
        Some(Error::Degenerate)
    );
    // Matrices need a force evaluation first.
    assert_eq!(element.matrices(&nodes).err(), Some(Error::InvalidInput));
    // A bad state is refused and the previous evaluation stays.
    let fi = element.internal_forces(&nodes).unwrap();
    let mut bad = nodes;
    bad[0].velocity.y = f64::INFINITY;
    assert_eq!(
        element.internal_forces(&bad).err(),
        Some(Error::InvalidGeometry)
    );
    assert!(element.matrices(&nodes).is_ok());
    assert!(fi.iter().all(|f| f.abs() < 1e-9));
    assert_eq!(
        element.krm(&nodes, f64::NAN, 0., 0.).err(),
        Some(Error::InvalidInput)
    );
}

#[test]
fn mesh_rejects_invalid_input() {
    let mut mesh = Mesh::new();
    let q = Quat::IDENTITY;
    let a = mesh.add_node(Node::new(Vec3::ZERO, q), true).unwrap();
    assert!(mesh
        .add_node(Node::new(Vec3::new(f64::NAN, 0., 0.), q), false)
        .is_err());
    assert_eq!(mesh.node_count(), 1);
    assert!(mesh.set_load(7, Vec3::ZERO, Vec3::ZERO).is_err());
    assert!(mesh
        .set_velocity(a, Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO)
        .is_err());
    // No free node: there is nothing to solve.
    assert_eq!(mesh.solve_static_linear().err(), Some(Error::InvalidInput));
    assert_eq!(
        mesh.step_chrono_implicit(0.).err(),
        Some(Error::InvalidInput)
    );
    let (element, _) = square(0.02, 900.);
    assert_eq!(
        mesh.add_element([a, a, a, a], element).err(),
        Some(Error::InvalidInput)
    );
}
