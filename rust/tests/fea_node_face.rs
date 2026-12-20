//! Spherical bar tip against a triangular face supported by three other bars
//! (src/tests/rust/fea-node-face.sh).
use chrono_rs::{
    fea::{Error, ExplicitMethod, Mesh, NodeFace, Projection},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADIUS: f64 = 1. / 8.;

fn contact(friction: f64) -> NodeFace {
    NodeFace {
        node: 0,
        face: [1, 2, 3],
        radius: RADIUS,
        friction,
    }
}

fn bars(tip: Vec3, fixed: [bool; 3]) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    let points = [
        tip,
        Vec3::new(-1., -1., 0.),
        Vec3::new(1., -1., 0.),
        Vec3::Y,
    ];
    mesh.add_node(tip, false).unwrap();
    for (p, fixed) in points[1..].iter().zip(fixed) {
        mesh.add_node(*p, fixed).unwrap();
    }
    for (id, point) in points.into_iter().enumerate() {
        let direction = if id == 0 { Vec3::Z } else { -Vec3::Z };
        mesh.add_node(point + direction, true).unwrap();
        mesh.add_bar(id, id + 4, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh
}

fn step(mesh: &mut Mesh, faces: &[NodeFace]) -> Result<Vec<Vec3>, Error> {
    let projection = Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    };
    mesh.step_projected_faces(DT, ExplicitMethod::SemiImplicit, &[], faces, projection)
}

#[test]
fn moving_face_and_nodal_impulses_match_chrono() {
    let mut rows = include_str!("fea-node-face.csv").lines();
    for mu in [0., 0.5] {
        let mut mesh = bars(Vec3::Z * RADIUS, [false; 3]);
        mesh.set_load(0, Vec3::new(1., 0., -8.)).unwrap();
        for index in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 31);
            assert_eq!(row[..3], [mu, index as f64, index as f64 * DT]);
            if index == 33 {
                mesh.set_load(0, Vec3::Z * 8.).unwrap();
            }
            // Independent signed-area weights on the incoming face. The
            // projected tip remains inside the triangle for this trajectory.
            let [p, a, b, c] = [0, 1, 2, 3].map(|id| mesh.node(id).unwrap().position);
            let area = (b - a).cross(c - a);
            let normal = area.normalized();
            let weights = [
                (b - p).cross(c - p),
                (c - p).cross(a - p),
                (a - p).cross(b - p),
            ]
            .map(|v| v.dot(area) / area.norm_squared());
            assert!(weights.iter().all(|&w| w > 0.));
            let gap = (p - a).dot(normal) - RADIUS;
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let forces = step(&mut mesh, &[contact(mu)]).unwrap();
            assert_eq!(forces.len(), 1);
            assert_eq!(mesh.time(), row[2]);
            let force = forces[0];
            let compare = |column: usize, v: Vec3, tolerance: f64| {
                for (i, component) in [v.x, v.y, v.z].into_iter().enumerate() {
                    let expected = row[column + i];
                    assert!(
                        (component - expected).abs() < tolerance,
                        "friction {mu}, step {index}, field {}, {component} vs {expected}",
                        column + i
                    );
                }
            };
            compare(28, force, 1e-12);
            let touching = index <= 33 && !(mu == 0. && index == 26);
            assert_eq!(row[27], f64::from(touching));
            assert_eq!(force != Vec3::ZERO, touching && index < 33);
            if touching {
                assert!(gap <= 1e-14);
                let load = force.dot(normal);
                assert!(load >= 0.);
                assert!((force - normal * load).norm() <= mu * load + 1e-13);
            } else {
                assert!(gap >= -1e-14);
            }
            let mut total = Vec3::ZERO;
            for id in 0..4 {
                let node = mesh.node(id).unwrap();
                compare(3 + 6 * id, node.position, 1e-13);
                compare(6 + 6 * id, node.velocity, 1e-13);
                let predicted = free.node(id).unwrap();
                let dv = node.velocity - predicted.velocity;
                let impulse = dv * node.mass;
                total += impulse;
                let reaction = if id == 0 {
                    force
                } else {
                    -force * weights[id - 1]
                };
                assert!((impulse - reaction * DT).norm() < 1e-13);
                assert!((node.position - predicted.position - dv * DT).norm() < 1e-13);
            }
            assert!(total.norm() < 1e-13);
        }
    }
    assert!(rows.next().is_none());
}

fn unchanged(mesh: &Mesh, before: &Mesh) {
    assert_eq!(mesh.time(), before.time());
    let mut id = 0;
    while let Some(old) = before.node(id) {
        let node = mesh.node(id).unwrap();
        assert_eq!(
            (node.position, node.velocity, node.load),
            (old.position, old.velocity, old.load)
        );
        id += 1;
    }
    assert!(mesh.node(id).is_none());
}

#[test]
fn projection_that_collapses_the_tip_bar_rolls_back_all_four_nodes() {
    let mut mesh = bars(Vec3::Z * RADIUS, [false; 3]);
    // The free face displacement is 11/8 m. With weights (1/4, 1/4, 1/2),
    // the projected tip moves exactly 1 m and reaches its fixed anchor.
    for id in 1..=3 {
        mesh.set_load(id, Vec3::Z * (2. * (11. / 8.) / (DT * DT)))
            .unwrap();
    }
    let before = mesh.clone();
    mesh.clone().step(DT).unwrap();
    assert_eq!(step(&mut mesh, &[contact(0.)]), Err(Error::DegenerateBar));
    unchanged(&mesh, &before);
}

#[test]
fn only_free_face_nodes_contribute_to_effective_mass() {
    let weights = [0.25, 0.25, 0.5];
    for (fixed, side) in [
        ([false; 3], Vec3::Z),
        ([false; 3], -Vec3::Z),
        ([true, false, true], Vec3::Z),
        ([true; 3], Vec3::Z),
    ] {
        let mut mesh = bars(side * RADIUS, fixed);
        mesh.set_load(0, -side * 8.).unwrap();
        let far = NodeFace {
            face: [5, 6, 7],
            ..contact(0.)
        };
        let forces = step(&mut mesh, &[far, contact(0.)]).unwrap();
        let mut denominator = 1.;
        for (w, locked) in weights.into_iter().zip(fixed) {
            if !locked {
                denominator += w * w;
            }
        }
        let expected = side * (8. / denominator);
        assert_eq!(forces.len(), 2);
        assert_eq!(forces[0], Vec3::ZERO);
        assert!((forces[1] - expected).norm() < 1e-13);
        for (i, w) in weights.into_iter().enumerate() {
            let node = mesh.node(i + 1).unwrap();
            if fixed[i] {
                assert_eq!(node.position, node.reference);
                assert_eq!(node.velocity, Vec3::ZERO);
            } else {
                assert!((node.velocity * node.mass + expected * (DT * w)).norm() < 1e-13);
            }
        }
    }
}

#[test]
fn edge_and_corner_distribute_load_only_to_incident_nodes() {
    for (direction, weights) in [(-Vec3::Y, [0.5, 0.5, 0.]), (Vec3::Y, [0., 0., 1.])] {
        let mut mesh = bars(direction * (1. + RADIUS), [false; 3]);
        mesh.set_load(0, -direction * 8.).unwrap();
        let force = step(&mut mesh, &[contact(0.)]).unwrap()[0];
        let expected = direction * (8. / (1. + weights.iter().map(|w| w * w).sum::<f64>()));
        assert!((force - expected).norm() < 1e-13);
        for (i, weight) in weights.into_iter().enumerate() {
            let support = mesh.node(i + 1).unwrap();
            assert!((support.velocity * support.mass + force * (weight * DT)).norm() < 1e-13);
        }
    }
}

#[test]
fn invalid_face_rejects_the_whole_step() {
    let good = contact(0.5);
    let mut mesh = bars(Vec3::Z * RADIUS, [false; 3]);
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    step(&mut mesh, &[good]).unwrap();
    // Collinear with the fixed anchors of the first two face nodes.
    mesh.add_node(Vec3::new(0., -1., -1.), true).unwrap();
    let before = mesh.clone();
    let mut reject = |bad, error| {
        assert_eq!(step(&mut mesh, &[good, bad]), Err(error));
        unchanged(&mesh, &before);
    };
    reject(NodeFace { node: 9, ..good }, Error::InvalidNode);
    reject(
        NodeFace {
            face: [1, 9, 3],
            ..good
        },
        Error::InvalidNode,
    );
    reject(NodeFace { node: 4, ..good }, Error::InvalidProjection);
    for face in [[0, 2, 3], [1, 1, 3], [5, 6, 8]] {
        reject(NodeFace { face, ..good }, Error::InvalidProjection);
    }
    for radius in [0., -1., f64::NAN, f64::INFINITY] {
        reject(NodeFace { radius, ..good }, Error::InvalidProjection);
    }
    for friction in [-1., f64::NAN, f64::INFINITY] {
        reject(NodeFace { friction, ..good }, Error::InvalidProjection);
    }
}
