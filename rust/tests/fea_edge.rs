//! Projected edge contact against src/tests/rust/fea-edge.sh.
use chrono_rs::{
    fea::{EdgePair, Error, ExplicitMethod, Mesh, Projection},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADIUS: f64 = 1. / 8.;
const CROSSED: [Vec3; 4] = [
    Vec3::new(-0.375, 0., RADIUS),
    Vec3::new(0.625, 0., RADIUS),
    Vec3::new(0., -0.625, 0.),
    Vec3::new(0., 0.375, 0.),
];

fn pair(friction: f64) -> EdgePair {
    EdgePair {
        first: [0, 1],
        second: [2, 3],
        radius: RADIUS,
        friction,
    }
}

fn bars(points: [Vec3; 4], fixed: [bool; 4]) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for (p, fixed) in points.into_iter().zip(fixed) {
        mesh.add_node(p, fixed).unwrap();
    }
    for (id, p) in points.into_iter().enumerate() {
        let axis = if id < 2 { Vec3::Z } else { -Vec3::Z };
        mesh.add_node(p + axis, true).unwrap();
        mesh.add_bar(id, id + 4, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh
}

fn step(mesh: &mut Mesh, edges: &[EdgePair]) -> Result<Vec<Vec3>, Error> {
    let settings = Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    };
    mesh.step_projected_edges(DT, ExplicitMethod::SemiImplicit, &[], edges, settings)
}

#[test]
fn crossing_segments_match_chrono_forces_and_nodal_impulses() {
    let mut rows = include_str!("fea-edge.csv").lines();
    for mu in [0., 0.5] {
        let mut mesh = bars(CROSSED, [false; 4]);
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
            // The two closest points stay inside their respective segments.
            // Resolve the incoming weights independently using cross products.
            let [a, b, c, d] = [0, 1, 2, 3].map(|id| mesh.node(id).unwrap().position);
            let (u, v) = (b - a, d - c);
            let area = u.cross(v);
            let s = (c - a).cross(v).dot(area) / area.norm_squared();
            let t = (c - a).cross(u).dot(area) / area.norm_squared();
            assert!(s > 0. && s < 1. && t > 0. && t < 1.);
            let normal = area.normalized();
            let gap = (a - c).dot(normal) - RADIUS;
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let forces = step(&mut mesh, &[pair(mu)]).unwrap();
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
            assert_eq!(row[27], f64::from(index <= 33));
            assert_eq!(force != Vec3::ZERO, index <= 32);
            if row[27] == 1. {
                assert!(gap <= 1e-14);
                let load = force.dot(normal);
                assert!(load >= 0.);
                assert!((force - normal * load).norm() <= mu * load + 1e-13);
            } else {
                assert!(gap >= -1e-14);
            }
            let mut total = Vec3::ZERO;
            for (id, weight) in [1. - s, s, t - 1., -t].into_iter().enumerate() {
                let node = mesh.node(id).unwrap();
                compare(3 + 6 * id, node.position, 1e-13);
                compare(6 + 6 * id, node.velocity, 1e-13);
                let predicted = free.node(id).unwrap();
                let dv = node.velocity - predicted.velocity;
                let impulse = dv * node.mass;
                total += impulse;
                assert!((impulse - force * (weight * DT)).norm() < 1e-13);
                assert!((node.position - predicted.position - dv * DT).norm() < 1e-13);
            }
            assert!(total.norm() < 1e-13);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn endpoint_to_interior_uses_only_free_witness_weights() {
    let a = Vec3::Z * RADIUS;
    let points = [a, a + Vec3::X, -Vec3::Y * 0.25, Vec3::Y * 0.75];
    // The first edge touches at node 0 and the other at weights (3/4, 1/4).
    for (fixed, driven, expected) in [
        ([false; 4], 0, 64. / 13.),
        ([false, false, true, true], 0, 8.),
        ([true, true, false, false], 2, 48. / 5.),
    ] {
        let mut mesh = bars(points, fixed);
        mesh.set_load(driven, Vec3::Z * if driven == 0 { -8. } else { 8. })
            .unwrap();
        let far = EdgePair {
            first: [driven, driven + 1],
            second: [4, 5],
            ..pair(0.)
        };
        let mut free = mesh.clone();
        free.step(DT).unwrap();
        let forces = step(&mut mesh, &[far, pair(0.)]).unwrap();
        assert_eq!(forces.len(), 2);
        assert_eq!(forces[0], Vec3::ZERO);
        assert!((forces[1] - Vec3::Z * expected).norm() < 1e-13);
        for (id, weight) in [1., 0., -0.75, -0.25].into_iter().enumerate() {
            let node = mesh.node(id).unwrap();
            if fixed[id] {
                assert_eq!(node.position, points[id]);
                assert_eq!(node.velocity, Vec3::ZERO);
            } else {
                let dv = node.velocity - free.node(id).unwrap().velocity;
                assert!((dv * node.mass - forces[1] * (DT * weight)).norm() < 1e-13);
            }
        }
    }
}

#[test]
fn one_sweep_solves_links_before_touching_edge_endpoints() {
    let a = Vec3::Z * RADIUS;
    let mut mesh = bars([a, a + Vec3::X, Vec3::ZERO, Vec3::Y], [false; 4]);
    let pin = mesh.add_node(a, true).unwrap();
    mesh.set_load(0, -Vec3::Z * 4.).unwrap();
    mesh.set_load(2, Vec3::Z * 4.).unwrap();
    let settings = Projection {
        solver: ChronoPsor {
            max_iterations: 1,
            ..ChronoPsor::default()
        },
        ..Projection::default()
    };
    let forces = mesh
        .step_projected_edges(
            DT,
            ExplicitMethod::SemiImplicit,
            &[[0, pin]],
            &[pair(0.)],
            settings,
        )
        .unwrap();
    // Pinning node 0 cancels its applied load. The contact then shares
    // node 2's upward momentum equally between the two endpoints.
    assert_eq!(forces, [Vec3::Z * 4., Vec3::Z * 2.]);
    for id in [0, 2] {
        assert_eq!(mesh.node(id).unwrap().velocity, Vec3::Z * DT);
    }
}

#[test]
fn parallel_disjoint_segments_use_endpoint_normal_and_pair_order() {
    let d = Vec3::new(-3., 0., 4.) / 64.;
    let points = [d - Vec3::X, d, Vec3::ZERO, Vec3::X];
    let n = Vec3::new(-0.6, 0., 0.8);
    for (first, second, sign) in [([0, 1], [2, 3], 1.), ([3, 2], [1, 0], -1.)] {
        let mut mesh = bars(points, [false; 4]);
        mesh.set_load(1, -n * 8.).unwrap();
        let contact = EdgePair {
            first,
            second,
            ..pair(0.)
        };
        let force = step(&mut mesh, &[contact]).unwrap()[0];
        // Equal endpoint masses absorb half the approach and recovery speeds.
        assert!((force - n * (sign * 4.5)).norm() < 1e-13);
        assert_eq!(mesh.node(0).unwrap().velocity, Vec3::ZERO);
        assert_eq!(mesh.node(3).unwrap().velocity, Vec3::ZERO);
        let relative = mesh.node(1).unwrap().velocity - mesh.node(2).unwrap().velocity;
        assert!((relative - n / 256.).norm() < 1e-13);
    }
}

fn unchanged(mesh: &Mesh, before: &Mesh) {
    assert_eq!(mesh.time(), before.time());
    for id in 0..8 {
        let node = mesh.node(id).unwrap();
        let old = before.node(id).unwrap();
        assert_eq!(
            (node.position, node.velocity, node.load),
            (old.position, old.velocity, old.load)
        );
    }
}

#[test]
fn invalid_pairs_leave_the_accepted_state_unchanged() {
    let mut mesh = bars(CROSSED, [false; 4]);
    let good = pair(0.);
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    step(&mut mesh, &[good]).unwrap();
    let before = mesh.clone();
    let mut reject = |bad, error| {
        assert_eq!(step(&mut mesh, &[good, bad]), Err(error));
        unchanged(&mesh, &before);
    };
    reject(
        EdgePair {
            second: [2, 8],
            ..good
        },
        Error::InvalidNode,
    );
    for first in [[0, 0], [1, 2], [3, 0]] {
        reject(EdgePair { first, ..good }, Error::InvalidProjection);
    }
    reject(
        EdgePair {
            first: [4, 5],
            second: [6, 7],
            ..good
        },
        Error::InvalidProjection,
    );
    for radius in [0., -1., f64::NAN, f64::INFINITY] {
        reject(EdgePair { radius, ..good }, Error::InvalidProjection);
    }
    for friction in [-1., f64::NAN, f64::INFINITY] {
        reject(EdgePair { friction, ..good }, Error::InvalidProjection);
    }
}

#[test]
fn edge_projection_rolls_back_if_an_endpoint_reaches_its_anchor() {
    let a = Vec3::Z * RADIUS;
    let mut mesh = bars([a, a + Vec3::X, Vec3::ZERO, Vec3::Y], [false; 4]);
    // A 2 m free displacement at node 2 moves each endpoint 1 m
    // after projection, collapsing the first bar.
    mesh.set_load(2, Vec3::Z * (4. / (DT * DT))).unwrap();
    let before = mesh.clone();
    mesh.clone().step(DT).unwrap();
    assert_eq!(step(&mut mesh, &[pair(0.)]), Err(Error::DegenerateBar));
    unchanged(&mesh, &before);
}

#[test]
fn degenerate_segments_and_immobile_witnesses_cannot_project() {
    let mut coincident = CROSSED;
    coincident[0].z = 0.;
    coincident[1].z = 0.;
    let mut collapsed = CROSSED;
    collapsed[0] = collapsed[1];
    let a = Vec3::Z * RADIUS;
    let endpoints = [a, a + Vec3::X, Vec3::ZERO, Vec3::Y];
    for (points, fixed) in [
        (coincident, [false; 4]),
        (collapsed, [false; 4]),
        (endpoints, [true, false, true, false]),
        (CROSSED, [true; 4]),
    ] {
        let mut mesh = bars(points, fixed);
        let before = mesh.clone();
        assert_eq!(step(&mut mesh, &[pair(0.)]), Err(Error::InvalidProjection));
        unchanged(&mesh, &before);
    }
}
