//! Spherical bar tip against a finite, two-sided triangle (fea-plane.sh --triangle).
use chrono_rs::{
    fea::{Error, ExplicitMethod, FaceContact, Mesh, NodeFace, NodeTriangle, Projection},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADIUS: f64 = 1. / 8.;
const EDGE: f64 = 1. / 32.;

fn triangle(friction: f64) -> NodeTriangle {
    NodeTriangle {
        node: 1,
        vertices: [Vec3::new(EDGE, -1., 0.), Vec3::new(EDGE, 1., 0.), -Vec3::X],
        radius: RADIUS,
        friction,
    }
}

fn bar(tip: Vec3, load: Vec3) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    mesh.add_node(tip + Vec3::Z, true).unwrap();
    mesh.add_node(tip, false).unwrap();
    mesh.add_bar(0, 1, 0.25, 16., 400., 1. / 64.).unwrap();
    mesh.set_load(1, load).unwrap();
    mesh
}

fn settings() -> Projection {
    Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    }
}

fn step(mesh: &mut Mesh, surfaces: &[NodeTriangle]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_triangles(DT, ExplicitMethod::SemiImplicit, &[], surfaces, settings())
}

#[test]
fn face_and_edge_reactions_match_chrono() {
    replay_chrono(false);
}

#[test]
fn mixed_selection_keeps_one_reaction_on_the_triangle_boundary() {
    replay_chrono(true);
}

fn mixed_step(mesh: &mut Mesh, mu: f64, index: usize, active: bool) -> Vec3 {
    let faces = [[2, 3, 4]];
    let edges = [[0, 1], [2, 3]];
    let candidate = mesh.edge_contacts(&edges, RADIUS, mu).unwrap();
    let boundary_hit = (mu == 0. && matches!(index, 25 | 26 | 28 | 30 | 33))
        || (mu == 0.25 && matches!(index, 37 | 46));
    let distinct = mu == 0.25 && index == 32;
    assert_eq!(candidate.len(), usize::from(boundary_hit || distinct));
    // The C++ reference contains only the nearest triangle contact. Supply
    // its edge as an additional candidate when the tip projects onto it.
    let outside = mesh.node(1).unwrap().position.x >= EDGE;
    assert_eq!(outside && active, boundary_hit);
    if distinct {
        // Just before crossing, the projection is still in the interior.
        // Asking for both geometries must retain two different witnesses.
        let both = mesh
            .mixed_contacts(&[1], &faces, &edges, RADIUS, mu)
            .unwrap();
        assert_eq!(both.faces.len(), 1);
        assert_eq!(both.edges, candidate);
    }
    let selected = mesh
        .mixed_contacts(&[1], &faces, if outside { &edges } else { &[] }, RADIUS, mu)
        .unwrap();
    let face = NodeFace {
        node: 1,
        face: faces[0],
        radius: RADIUS,
        friction: mu,
    };
    assert_eq!(selected.faces.as_slice(), active.then_some(face).as_slice());
    assert!(selected.edges.is_empty());
    let impacts: Vec<_> = selected.faces.into_iter().map(FaceContact::from).collect();
    let forces = mesh
        .step_projected_mixed(
            DT,
            ExplicitMethod::SemiImplicit,
            &[],
            &impacts,
            &selected.edges,
            settings(),
        )
        .unwrap();
    assert_eq!(forces.len(), usize::from(active));
    forces.first().copied().unwrap_or(Vec3::ZERO)
}

fn replay_chrono(mixed: bool) {
    let mut rows = include_str!("fea-triangle.csv").lines();
    for (mu, expected) in [(0., [23, 5]), (0.25, [14, 2]), (1., [128, 0])] {
        let mut mesh = bar(Vec3::Z * RADIUS, Vec3::new(4., 0., -8.));
        if mixed {
            for p in triangle(mu).vertices {
                mesh.add_node(p, true).unwrap();
            }
        }
        let mut hits = [0; 2];
        for index in 1..=128 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 13);
            assert_eq!(row[..3], [mu, index as f64, index as f64 * DT]);
            // By symmetry the nearest point is on the X axis and stays
            // at the right edge once the tip passes the end of the face.
            let pos = mesh.node(1).unwrap().position;
            assert!(pos.x >= -1. && pos.y.abs() < 1e-13);
            let delta = pos - Vec3::X * pos.x.min(EDGE);
            let active = delta.norm() <= RADIUS;
            assert_eq!(row[9], f64::from(active));
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let force = if mixed {
                mixed_step(&mut mesh, mu, index, active)
            } else {
                let forces = step(&mut mesh, &[triangle(mu)]).unwrap();
                assert_eq!(forces.len(), 1);
                forces[0]
            };
            assert_eq!(mesh.time(), row[2]);
            let tip = mesh.node(1).unwrap();
            for (column, v) in [(3, tip.position), (6, tip.velocity), (10, force)] {
                for (i, component) in [v.x, v.y, v.z].into_iter().enumerate() {
                    let expected = row[column + i];
                    assert!(
                        (component - expected).abs() < 1e-12,
                        "friction {mu}, step {index}, field {}, {component} vs {expected}",
                        column + i
                    );
                }
            }
            if active {
                let n = delta.normalized();
                let normal = force.dot(n);
                assert!(normal > 0.);
                hits[usize::from(pos.x > EDGE)] += 1;
                assert!((force - n * normal).norm() <= mu * normal + 1e-13);
            } else {
                assert_eq!(force, Vec3::ZERO);
            }
            let predicted = free.node(1).unwrap();
            let dv = tip.velocity - predicted.velocity;
            assert!((dv * tip.mass - force * DT).norm() < 1e-13);
            assert!((tip.position - predicted.position - dv * DT).norm() < 1e-13);
        }
        assert_eq!(hits, expected);
    }
    assert!(rows.next().is_none());
}

#[test]
fn oblique_face_is_two_sided_and_uses_winding_at_zero_distance() {
    let u = Vec3::Z;
    let v = Vec3::new(4., 3., 0.);
    let n = Vec3::new(-0.6, 0.8, 0.);
    let mut face = NodeTriangle {
        vertices: [-u - v, u - v, v],
        ..triangle(0.)
    };
    for winding in [n, -n] {
        for side in [n, -n, Vec3::ZERO] {
            let outward = if side == Vec3::ZERO { winding } else { side };
            let mut mesh = bar(side * (RADIUS / 2.), -outward * 4.);
            let force = step(&mut mesh, &[face]).unwrap()[0];
            // The 2 kg tip needs another 1 N to attain the recovery cap.
            assert!(
                (force - outward * 5.).norm() < 1e-13,
                "side {side:?}, winding {winding:?}, force {force:?}"
            );
        }
        face.vertices.swap(0, 1);
    }
}

#[test]
fn vertex_contact_uses_the_radial_normal_and_ends_beyond_the_corner() {
    let face = triangle(0.);
    let corner = face.vertices[1];
    let n = Vec3::new(0., 0.6, 0.8);
    let mut mesh = bar(corner + Vec3::new(0., 3., 4.) / 64., -n * 4.);
    let far = NodeTriangle {
        vertices: face.vertices.map(|v| v - Vec3::Z),
        ..face
    };
    let forces = step(&mut mesh, &[far, face]).unwrap();
    assert_eq!(forces.len(), 2);
    assert_eq!(forces[0], Vec3::ZERO);
    assert!((forces[1] - n * 5.).norm() < 1e-13);
    // A coplanar tip beyond the vertex must retain its radial normal.
    let mut beyond = bar(corner + Vec3::Y * (RADIUS / 2.), -Vec3::Y * 4.);
    assert_eq!(step(&mut beyond, &[face]).unwrap(), [Vec3::Y * 5.]);
    // Still close to the plane and the extended edge, outside the finite triangle.
    let mut outside = bar(corner + Vec3::new(0., 8., 4.) / 64., -n * 4.);
    assert_eq!(step(&mut outside, &[face]).unwrap(), [Vec3::ZERO]);
}

#[test]
fn invalid_triangle_leaves_the_accepted_state_unchanged() {
    let good = triangle(0.);
    let mut mesh = bar(Vec3::Z * RADIUS, Vec3::new(1., 0., -4.));
    step(&mut mesh, &[good]).unwrap();
    let before = mesh.clone();
    let mut reject = |bad, error| {
        assert_eq!(step(&mut mesh, &[good, bad]), Err(error));
        assert_eq!(mesh.time(), before.time());
        for id in [0, 1] {
            let a = mesh.node(id).unwrap();
            let b = before.node(id).unwrap();
            assert_eq!(
                (a.position, a.velocity, a.load),
                (b.position, b.velocity, b.load)
            );
        }
    };
    reject(NodeTriangle { node: 2, ..good }, Error::InvalidNode);
    reject(NodeTriangle { node: 0, ..good }, Error::InvalidProjection);
    for radius in [0., -1., f64::INFINITY, f64::NAN] {
        reject(NodeTriangle { radius, ..good }, Error::InvalidProjection);
    }
    for friction in [-1., f64::INFINITY, f64::NAN] {
        reject(NodeTriangle { friction, ..good }, Error::InvalidProjection);
    }
    for vertices in [
        [Vec3::X, Vec3::X, Vec3::Z],
        [-Vec3::X, Vec3::ZERO, Vec3::X],
        [Vec3::X, Vec3::Y, Vec3::new(0., 0., f64::NAN)],
    ] {
        reject(NodeTriangle { vertices, ..good }, Error::InvalidProjection);
    }
}
