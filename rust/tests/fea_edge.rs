//! Projected edge contact against src/tests/rust/fea-edge.sh, including --rebound and --radii.
use chrono_rs::{
    fea::{EdgeContact, EdgePair, Error, ExplicitMethod, Mesh, Projection, SweptEdgeContact},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADIUS: f64 = 1. / 8.;
const RADII: [f64; 2] = [1. / 32., 3. / 32.];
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

fn step(mesh: &mut Mesh, edges: &[EdgePair]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_edges(DT, ExplicitMethod::SemiImplicit, &[], edges, settings())
}

fn impact(mesh: &mut Mesh, edges: &[EdgeContact]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_edge_impacts(DT, ExplicitMethod::SemiImplicit, &[], edges, settings())
}

fn swept_step(mesh: &mut Mesh, edges: &[SweptEdgeContact]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_swept_edges(DT, ExplicitMethod::SemiImplicit, &[], edges, settings())
}

fn rebound(pair: EdgePair) -> EdgeContact {
    EdgeContact {
        pair,
        restitution: 0.5,
        bounce_threshold: 1. / 256.,
    }
}

fn swept(pair: EdgePair) -> SweptEdgeContact {
    SweptEdgeContact {
        radii: RADII,
        ..rebound(pair).into()
    }
}

enum Replay {
    Explicit,
    Selected,
    Rebound,
    Radii,
}

#[test]
fn crossing_segments_match_chrono_forces_and_nodal_impulses() {
    replay_chrono(Replay::Explicit);
}

#[test]
fn automatic_edge_contacts_match_chrono_activation_and_trajectory() {
    replay_chrono(Replay::Selected);
}

#[test]
fn selected_impacts_match_chrono_rebound_and_release() {
    replay_chrono(Replay::Rebound);
}

#[test]
fn unequal_radii_match_chrono_rebound_and_release() {
    replay_chrono(Replay::Radii);
}

fn replay_chrono(mode: Replay) {
    let bounces = matches!(mode, Replay::Rebound | Replay::Radii);
    let csv = match mode {
        Replay::Radii => include_str!("fea-edge-radii.csv"),
        Replay::Rebound => include_str!("fea-edge-rebound.csv"),
        _ => include_str!("fea-edge.csv"),
    };
    let mut rows = csv.lines();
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
            let touching = if bounces {
                matches!(index, 1 | 34) || (index <= 33 && index % 3 == 0)
            } else {
                index <= 33
            };
            assert_eq!(row[27], f64::from(touching));
            let pairs = if matches!(mode, Replay::Explicit) {
                vec![pair(mu)]
            } else {
                let hits = mesh.edge_contacts(&[[0, 1], [2, 3]], RADIUS, mu).unwrap();
                assert_eq!(hits.as_slice(), touching.then_some(pair(mu)).as_slice());
                hits
            };
            let forces = match mode {
                Replay::Radii => {
                    let mut impacts = mesh
                        .swept_edge_contacts(&[[0, 1], [2, 3]], &RADII, mu)
                        .unwrap();
                    for hit in &mut impacts {
                        assert_eq!((hit.restitution, hit.bounce_threshold), (0., 0.1));
                        hit.restitution = 0.5;
                        hit.bounce_threshold = 1. / 256.;
                    }
                    assert_eq!(
                        impacts.as_slice(),
                        touching.then_some(swept(pair(mu))).as_slice()
                    );
                    swept_step(&mut mesh, &impacts)
                }
                Replay::Rebound => {
                    let impacts: Vec<_> = pairs.iter().copied().map(rebound).collect();
                    impact(&mut mesh, &impacts)
                }
                _ => step(&mut mesh, &pairs),
            }
            .unwrap();
            assert_eq!(forces.len(), pairs.len());
            assert_eq!(mesh.time(), row[2]);
            let force = forces.first().copied().unwrap_or(Vec3::ZERO);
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
            let release = if bounces { 34 } else { 33 };
            assert_eq!(force != Vec3::ZERO, touching && index < release);
            if touching {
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
fn swapping_edges_and_radii_reverses_force_and_preserves_node_motion() {
    let mut mesh = bars(CROSSED, [false; 4]);
    mesh.set_load(0, Vec3::new(1., 0., -8.)).unwrap();
    let pair = swept(pair(0.5));
    for radii in [pair.radii, [0., RADIUS], [RADIUS, 0.]] {
        let mut forward = mesh.clone();
        let mut swapped = mesh.clone();
        let reverse = SweptEdgeContact {
            first: pair.second,
            second: pair.first,
            radii: [radii[1], radii[0]],
            ..pair
        };
        let force = swept_step(&mut forward, &[SweptEdgeContact { radii, ..pair }]).unwrap()[0];
        let other = swept_step(&mut swapped, &[reverse]).unwrap()[0];
        assert!(force.z > 0. && (force + other).norm() < 1e-13);
        for id in 0..4 {
            let a = forward.node(id).unwrap();
            let b = swapped.node(id).unwrap();
            assert!((a.position - b.position).norm() < 1e-13);
            assert!((a.velocity - b.velocity).norm() < 1e-13);
        }
    }
}

#[test]
fn invalid_sweep_radii_reject_even_separated_pairs_without_advancing() {
    let mut mesh = bars(CROSSED, [false; 4]);
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    let before = mesh.clone();
    let active = swept(pair(0.));
    for radii in [
        [0., 0.],
        [-0.01, RADIUS],
        [RADIUS, -0.01],
        [f64::NAN, RADIUS],
        [RADIUS, f64::INFINITY],
        [f64::MAX; 2],
    ] {
        let bad = SweptEdgeContact {
            second: [6, 7],
            radii,
            ..active
        };
        assert_eq!(
            swept_step(&mut mesh, &[active, bad]),
            Err(Error::InvalidProjection)
        );
        unchanged(&mesh, &before);
    }
}

#[test]
fn rebound_uses_the_predicted_relative_speed_and_a_strict_threshold() {
    let mut mesh = bars(CROSSED, [false; 4]);
    for id in [2, 3] {
        mesh.set_load(id, Vec3::Z * 2.).unwrap();
    }
    // The lower edge rises at DT after prediction. The upper edge starts
    // at rest. At restitution 1/2 the candidate rebound speed is DT/2.
    let threshold = DT / 2.;
    for (bounce_threshold, target) in [(threshold, 0.), (threshold.next_down(), threshold)] {
        let mut trial = mesh.clone();
        let surface = EdgeContact {
            pair: pair(0.),
            restitution: 0.5,
            bounce_threshold,
        };
        let force = impact(&mut trial, &[surface]).unwrap()[0];
        let speed = |id| trial.node(id).unwrap().velocity.z;
        let relative = 0.625 * (speed(0) - speed(3)) + 0.375 * (speed(1) - speed(2));
        assert!((relative - target).abs() < 1e-14);
        let inverse_mass = 0.625 * 0.625 + 0.375 * 0.375;
        assert!((force * (DT * inverse_mass) - Vec3::Z * (DT + target)).norm() < 1e-14);
    }
    let mut converted = mesh.clone();
    let forces = impact(&mut converted, &[pair(0.).into()]).unwrap();
    assert_eq!(forces, step(&mut mesh, &[pair(0.)]).unwrap());
    unchanged(&converted, &mesh);
}

#[test]
fn collapse_of_the_predicted_edge_rejects_an_active_impact() {
    let mut mesh = bars(CROSSED, [false; 4]);
    // Move node 0 onto node 1 in the unconstrained prediction.
    mesh.set_load(0, Vec3::X * (2. / (DT * DT))).unwrap();
    let before = mesh.clone();
    let mut free = mesh.clone();
    free.step(DT).unwrap();
    assert_eq!(
        free.node(0).unwrap().position,
        free.node(1).unwrap().position
    );
    let active = EdgeContact {
        pair: pair(0.),
        restitution: 1.,
        bounce_threshold: 0.,
    };
    assert_eq!(impact(&mut mesh, &[active]), Err(Error::InvalidProjection));
    unchanged(&mesh, &before);
}

#[test]
fn invalid_impact_settings_reject_even_separated_pairs() {
    let mut mesh = bars(CROSSED, [false; 4]);
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    let before = mesh.clone();
    let far: EdgeContact = EdgePair {
        second: [6, 7],
        ..pair(0.)
    }
    .into();
    let mut reject = |bad| {
        assert_eq!(
            impact(&mut mesh, &[pair(0.).into(), bad]),
            Err(Error::InvalidProjection)
        );
        unchanged(&mesh, &before);
    };
    for restitution in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
        reject(EdgeContact { restitution, ..far });
    }
    for bounce_threshold in [-1., f64::NAN, f64::INFINITY] {
        reject(EdgeContact {
            bounce_threshold,
            ..far
        });
    }
}

// Independent minimization on the parameter square. Compare all four
// boundary minima and the stationary point of the unconstrained quadratic.
fn separation([a, b]: [Vec3; 2], [c, d]: [Vec3; 2]) -> f64 {
    let endpoint = |p: Vec3, q: Vec3, axis: Vec3| {
        let t = ((p - q).dot(axis) / axis.norm_squared()).clamp(0., 1.);
        (p - q - axis * t).norm()
    };
    let (u, v) = (b - a, d - c);
    let mut best = endpoint(a, c, v)
        .min(endpoint(b, c, v))
        .min(endpoint(c, a, u))
        .min(endpoint(d, a, u));
    let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
    let det = uu * vv - uv * uv;
    if det > 0. {
        let (x, y) = ((c - a).dot(u), (c - a).dot(v));
        let s = (vv * x - uv * y) / det;
        let t = (uv * x - uu * y) / det;
        if (0. ..=1.).contains(&s) && (0. ..=1.).contains(&t) {
            best = best.min((a + u * s - c - v * t).norm());
        }
    }
    best
}

#[test]
fn sweep_matches_exhaustive_search_in_input_order_across_all_axes() {
    let mut seed = 173u32;
    let mut sample = || {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f64::from(seed) / f64::from(u32::MAX) - 0.5
    };
    for axis in 0..3 {
        let mut mesh = Mesh::default();
        let mut edges = Vec::new();
        for i in 0..96 {
            let mut edge = std::array::from_fn(|_| {
                let mut p = [sample(), sample(), sample()];
                p[axis] *= 4.;
                mesh.add_node(Vec3::new(p[0], p[1], p[2]), false).unwrap()
            });
            if i % 2 == 0 {
                edge.reverse();
            }
            edges.push(edge);
        }
        edges.reverse();
        let radii: Vec<_> = (0..edges.len())
            .map(|i| ((i * 7) % 11) as f64 / 64.)
            .collect();
        let mut expected = Vec::new();
        let mut varying = Vec::new();
        for (i, &first) in edges.iter().enumerate() {
            for (j, &second) in edges.iter().enumerate().skip(i + 1) {
                let positions = |edge: [usize; 2]| edge.map(|id| mesh.node(id).unwrap().position);
                let distance = separation(positions(first), positions(second));
                assert!(distance > 1e-10 && (distance - RADIUS).abs() > 1e-10);
                if distance < RADIUS {
                    expected.push(EdgePair {
                        first,
                        second,
                        ..pair(0.375)
                    });
                }
                let combined = radii[i] + radii[j];
                assert!((distance - combined).abs() > 1e-10);
                if distance < combined {
                    varying.push(SweptEdgeContact {
                        first,
                        second,
                        radii: [radii[i], radii[j]],
                        friction: 0.375,
                        restitution: 0.,
                        bounce_threshold: 0.1,
                    });
                }
            }
        }
        assert!(expected.len() > 100);
        assert_eq!(mesh.edge_contacts(&edges, RADIUS, 0.375).unwrap(), expected);
        assert!(varying.len() > 100);
        assert_eq!(
            mesh.swept_edge_contacts(&edges, &radii, 0.375).unwrap(),
            varying
        );
    }
}

#[test]
fn unequal_sweeps_choose_the_largest_combined_radius_at_a_shared_vertex_pair() {
    let top = Vec3::Z * RADIUS;
    let mut mesh = bars([top, top + Vec3::X, -Vec3::Y, Vec3::ZERO], [false; 4]);
    let left = mesh.add_node(top - Vec3::X, true).unwrap();
    let far = mesh.add_node(Vec3::Y, true).unwrap();
    let edges = [[0, 1], [2, 3], [left, 0], [3, far]];
    // Four candidates use witness nodes 0 and 3. Equal depth keeps input order.
    for (radii, i, j) in [
        ([2., 2., 3., 4.], 2, 3),
        ([2., 2., 3., 2.], 1, 2),
        ([2.; 4], 0, 1),
    ] {
        let radii = radii.map(|x| x / 32.);
        assert_eq!(
            mesh.swept_edge_contacts(&edges, &radii, 0.).unwrap(),
            [SweptEdgeContact {
                first: edges[i],
                second: edges[j],
                radii: [radii[i], radii[j]],
                friction: 0.,
                restitution: 0.,
                bounce_threshold: 0.1,
            }]
        );
    }
}

#[test]
fn sweep_includes_tangency_and_excludes_incident_and_fixed_pairs() {
    let mesh = bars(CROSSED, [false, false, true, true]);
    let edges = [[3, 2], [1, 0], [2, 0]];
    let expected = EdgePair {
        first: edges[0],
        second: edges[1],
        ..pair(0.)
    };
    assert_eq!(mesh.edge_contacts(&edges, RADIUS, 0.).unwrap(), [expected]);
    let radii = [0., RADIUS, RADIUS];
    assert_eq!(
        mesh.swept_edge_contacts(&edges, &radii, 0.).unwrap(),
        [SweptEdgeContact {
            radii: [0., RADIUS],
            ..EdgeContact::from(expected).into()
        }]
    );
    assert!(mesh
        .edge_contacts(&edges, RADIUS.next_down(), 0.)
        .unwrap()
        .is_empty());
    assert!(mesh.edge_contacts(&[], RADIUS, 0.).unwrap().is_empty());
    assert!(mesh
        .edge_contacts(&edges[..1], RADIUS, 0.)
        .unwrap()
        .is_empty());
    let fixed = bars(CROSSED, [true; 4]);
    assert!(fixed.edge_contacts(&edges, RADIUS, 0.).unwrap().is_empty());
    assert!(fixed
        .swept_edge_contacts(&edges, &radii, 0.)
        .unwrap()
        .is_empty());
}

#[test]
fn shared_endpoint_owner_ignores_edges_incident_on_the_opposite_segment() {
    let top = Vec3::Z * RADIUS;
    let mut mesh = bars([top, top + Vec3::X, -Vec3::Y, Vec3::ZERO], [false; 4]);
    let left = mesh.add_node(top - Vec3::X, true).unwrap();
    let far = mesh.add_node(Vec3::Y, true).unwrap();
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    // Four possible pairs have the same two witness nodes. The connector
    // [0, 3] descends directly toward the other witness but shares an
    // endpoint with every candidate, so it must neither win nor veto.
    let connector = [0, 3];
    for (edges, sign) in [
        ([connector, [left, 0], [2, 3], [0, 1], [3, far]], 1.),
        ([[3, far], [0, 1], connector, [left, 0], [2, 3]], -1.),
    ] {
        let hits = mesh.edge_contacts(&edges, RADIUS, 0.).unwrap();
        let first = usize::from(edges[0] == connector);
        assert_eq!(
            hits,
            [EdgePair {
                first: edges[first],
                second: edges[first + 1],
                ..pair(0.)
            }]
        );
        let mut trial = mesh.clone();
        assert_eq!(step(&mut trial, &hits).unwrap(), [Vec3::Z * (sign * 4.)]);
        for id in [0, 3] {
            assert_eq!(trial.node(id).unwrap().velocity, -Vec3::Z * (2. * DT));
        }
    }
}

#[test]
fn closer_interior_contact_displaces_a_shared_endpoint() {
    let top = Vec3::Z * RADIUS;
    let mut mesh = bars([top, top + Vec3::X, -Vec3::Y, Vec3::Y], [false; 4]);
    let level = [0, 1];
    let lower = [2, 3];
    let flat = [mesh.add_node(top - Vec3::X, true).unwrap(), 0];
    let slope = [
        mesh.add_node(top - Vec3::X - Vec3::Z * 0.5, true).unwrap(),
        0,
    ];
    for (neighbor, owner) in [(flat, level), (slope, slope)] {
        let hits = mesh
            .edge_contacts(&[level, neighbor, lower], RADIUS, 0.)
            .unwrap();
        assert_eq!(
            hits,
            [EdgePair {
                first: owner,
                second: lower,
                ..pair(0.)
            }]
        );
    }
    // A thinner sloping neighbour may have the closer centre line yet
    // miss the opposite edge. It cannot suppress the thicker segment.
    for (neighbor_radius, owner) in [(0., level), (RADII[0], slope)] {
        let hits = mesh
            .swept_edge_contacts(
                &[level, slope, lower],
                &[RADII[0], neighbor_radius, RADII[1]],
                0.,
            )
            .unwrap();
        assert_eq!(hits.len(), 1);
        assert_eq!((hits[0].first, hits[0].second), (owner, lower));
    }
}

#[test]
fn sweep_rejects_invalid_edge_lists_and_coincident_witnesses() {
    let mesh = bars(CROSSED, [false; 4]);
    let before = mesh.clone();
    let invalid = Err(Error::InvalidProjection);
    let query = |edges: &[[usize; 2]]| mesh.edge_contacts(edges, RADIUS, 0.);
    assert_eq!(query(&[[0, 8]]), Err(Error::InvalidNode));
    assert_eq!(query(&[[0, 0]]), invalid);
    assert_eq!(query(&[[0, 1], [0, 1]]), invalid);
    assert_eq!(query(&[[0, 1], [1, 0]]), invalid);
    let edges = [[0, 1], [2, 3]];
    for radius in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(mesh.edge_contacts(&edges, radius, 0.), invalid);
    }
    for friction in [-1., f64::NAN, f64::INFINITY] {
        assert_eq!(mesh.edge_contacts(&edges, RADIUS, friction), invalid);
    }
    unchanged(&mesh, &before);
    let mut points = CROSSED;
    points[0].z = 0.;
    points[1].z = 0.;
    let crossing = bars(points, [false; 4]);
    assert_eq!(crossing.edge_contacts(&edges, RADIUS, 0.), invalid);
    points[1] = points[0];
    let collapsed = bars(points, [false; 4]);
    assert_eq!(collapsed.edge_contacts(&edges[..1], RADIUS, 0.), invalid);
}

#[test]
fn swept_selection_validates_each_radius_and_skips_two_zero_radii() {
    let mesh = bars(CROSSED, [false; 4]);
    let edges = [[0, 1], [2, 3]];
    let invalid = Err(Error::InvalidProjection);
    for radii in [
        &[0.][..],
        &[0.; 3],
        &[-0.01, RADIUS],
        &[RADIUS, -0.01],
        &[f64::NAN, RADIUS],
        &[RADIUS, f64::INFINITY],
        &[f64::MAX; 2],
    ] {
        assert_eq!(mesh.swept_edge_contacts(&edges, radii, 0.), invalid);
    }
    for mu in [-1., f64::NAN, f64::INFINITY] {
        assert_eq!(mesh.swept_edge_contacts(&edges, &RADII, mu), invalid);
    }
    assert_eq!(
        mesh.swept_edge_contacts(&[[0, 1], [1, 0]], &RADII, 0.),
        invalid
    );
    assert_eq!(
        mesh.swept_edge_contacts(&[[0, 8]], &[0.], 0.),
        Err(Error::InvalidNode)
    );
    assert!(mesh.swept_edge_contacts(&[], &[], 0.).unwrap().is_empty());
    let mut points = CROSSED;
    points[0].z = 0.;
    points[1].z = 0.;
    let crossing = bars(points, [false; 4]);
    assert_eq!(crossing.swept_edge_contacts(&edges, &RADII, 0.), invalid);
    assert!(crossing
        .swept_edge_contacts(&edges, &[0.; 2], 0.)
        .unwrap()
        .is_empty());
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

#[test]
fn independently_rounded_bounds_preserve_decimal_tangency() {
    let radii = [0.1_f64, 0.2];
    let gap = radii[0] + radii[1];
    for distance in [gap, gap.next_up()] {
        let h = Vec3::Z * distance;
        let mesh = bars([-Vec3::X, Vec3::X, h - Vec3::Y, h + Vec3::Y], [false; 4]);
        let hits = mesh
            .swept_edge_contacts(&[[0, 1], [2, 3]], &radii, 0.)
            .unwrap();
        assert_eq!(hits.len(), usize::from(distance == gap));
    }
}
