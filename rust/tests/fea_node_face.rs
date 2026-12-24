//! Spherical bar tip against a triangular face supported by three other bars
//! (src/tests/rust/fea-node-face.sh with and without --rebound).
use chrono_rs::{
    fea::{Error, ExplicitMethod, FaceContact, Mesh, NodeFace, Projection},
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

fn step(mesh: &mut Mesh, faces: &[NodeFace]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_faces(DT, ExplicitMethod::SemiImplicit, &[], faces, settings())
}

fn impact(mesh: &mut Mesh, faces: &[FaceContact]) -> Result<Vec<Vec3>, Error> {
    mesh.step_projected_face_impacts(DT, ExplicitMethod::SemiImplicit, &[], faces, settings())
}

enum Replay {
    Explicit,
    Selected,
    Rebound,
}

#[test]
fn moving_face_and_nodal_impulses_match_chrono() {
    replay_chrono(Replay::Explicit);
}

#[test]
fn selected_contacts_reproduce_chrono_activation_and_trajectory() {
    replay_chrono(Replay::Selected);
}

#[test]
fn selected_impacts_match_chrono_rebound_and_release() {
    replay_chrono(Replay::Rebound);
}

fn replay_chrono(mode: Replay) {
    let rebound = matches!(mode, Replay::Rebound);
    let csv = if rebound {
        include_str!("fea-node-rebound.csv")
    } else {
        include_str!("fea-node-face.csv")
    };
    let mut rows = csv.lines();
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
            let touching = if rebound {
                matches!(index, 1 | 34) || (index <= 33 && index % 3 == 0)
            } else {
                index <= 33 && !(mu == 0. && index == 26)
            };
            assert_eq!(row[27], f64::from(touching));
            let faces = if matches!(mode, Replay::Explicit) {
                vec![contact(mu)]
            } else {
                let hits = mesh
                    .node_face_contacts(&[0], &[[1, 2, 3]], RADIUS, mu)
                    .unwrap();
                assert_eq!(hits.as_slice(), touching.then_some(contact(mu)).as_slice());
                hits
            };
            let forces = if rebound {
                let impacts: Vec<_> = faces
                    .iter()
                    .map(|&pair| FaceContact {
                        pair,
                        restitution: 0.5,
                        bounce_threshold: 1. / 256.,
                    })
                    .collect();
                impact(&mut mesh, &impacts)
            } else {
                step(&mut mesh, &faces)
            }
            .unwrap();
            assert_eq!(forces.len(), faces.len());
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
            let release = if rebound { 34 } else { 33 };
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

#[test]
fn rebound_threshold_is_strict_and_relative_to_the_predicted_face_speed() {
    let mut mesh = bars(Vec3::Z * RADIUS, [false; 3]);
    // Every support rises at DT after prediction, while the tip is at rest.
    // Restitution 1/2 therefore gives a candidate rebound speed of DT/2.
    for id in 1..=3 {
        mesh.set_load(id, Vec3::Z * 2.).unwrap();
    }
    let threshold = DT / 2.;
    for (bounce_threshold, expected) in [(threshold, 0.), (threshold.next_down(), threshold)] {
        let mut trial = mesh.clone();
        let surface = FaceContact {
            pair: contact(0.),
            restitution: 0.5,
            bounce_threshold,
        };
        let force = impact(&mut trial, &[surface]).unwrap()[0];
        let velocity = |id| trial.node(id).unwrap().velocity.z;
        let relative = velocity(0) - (velocity(1) + velocity(2) + 2. * velocity(3)) / 4.;
        assert!((relative - expected).abs() < 1e-14);
        let inverse_mass = (1. + 0.25 * 0.25 + 0.25 * 0.25 + 0.5 * 0.5) / 2.;
        assert!((force * (DT * inverse_mass) - Vec3::Z * (DT + expected)).norm() < 1e-14);
    }
    let mut converted = mesh.clone();
    let from_pair = impact(&mut converted, &[contact(0.).into()]).unwrap();
    assert_eq!(from_pair, step(&mut mesh, &[contact(0.)]).unwrap());
    unchanged(&converted, &mesh);
}

#[test]
fn rebound_rejects_a_face_that_collapses_during_prediction() {
    let mut mesh = bars(Vec3::Z * RADIUS, [false; 3]);
    // Move vertex 3 onto the midpoint of edge 1-2 in the free prediction.
    // The incoming face is valid, but its rebound speed is now undefined.
    mesh.set_load(3, -Vec3::Y * (4. / (DT * DT))).unwrap();
    let before = mesh.clone();
    let mut free = mesh.clone();
    free.step(DT).unwrap();
    assert_eq!(free.node(3).unwrap().position, -Vec3::Y);
    let active = FaceContact {
        restitution: 1.,
        bounce_threshold: 0.,
        pair: contact(0.),
    };
    assert_eq!(impact(&mut mesh, &[active]), Err(Error::InvalidProjection));
    unchanged(&mesh, &before);
}

#[test]
fn invalid_impact_settings_on_separated_faces_reject_the_entire_step() {
    let mut mesh = bars(Vec3::Z * RADIUS, [false; 3]);
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    let before = mesh.clone();
    let far: FaceContact = NodeFace {
        face: [5, 6, 7],
        ..contact(0.)
    }
    .into();
    let mut reject = |bad| {
        assert_eq!(
            impact(&mut mesh, &[contact(0.).into(), bad]),
            Err(Error::InvalidProjection)
        );
        unchanged(&mesh, &before);
    };
    for restitution in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
        reject(FaceContact { restitution, ..far });
    }
    for bounce_threshold in [-1., f64::NAN, f64::INFINITY] {
        reject(FaceContact {
            bounce_threshold,
            ..far
        });
    }
}

#[test]
fn selection_preserves_probe_then_face_order_and_skips_incident_faces() {
    let mut mesh = bars(-Vec3::Z * 0.5, [false; 3]);
    let other = mesh.add_node(Vec3::new(0.25, 0., -0.5), false).unwrap();
    let probes = [other, 0];
    let faces = [[5, 6, 7], [1, 2, 3]];
    let before = mesh.clone();
    let query = |nodes: &[usize], triangles: &[[usize; 3]]| {
        mesh.node_face_contacts(nodes, triangles, 0.5, 0.375)
            .unwrap()
    };
    let hits = query(&probes, &faces);
    let expected = probes.map(|node| {
        faces.map(|face| NodeFace {
            node,
            face,
            radius: 0.5,
            friction: 0.375,
        })
    });
    assert_eq!(hits, expected.as_flattened());
    assert!(query(&[], &faces).is_empty());
    assert!(query(&probes, &[]).is_empty());
    assert_eq!(query(&[0], &[[0, 1, 2], faces[0]]), [expected[1][0]]);
    unchanged(&mesh, &before);
}

#[test]
fn search_retains_exact_tangency_at_both_ends_of_the_face_bounds() {
    let mut mesh = bars(Vec3::Z * RADIUS, [false; 3]);
    let limit = 1. + RADIUS;
    let [right, beyond, before, left] = [limit, limit.next_up(), -limit.next_up(), -limit]
        .map(|x| mesh.add_node(Vec3::new(x, -1., 0.), false).unwrap());
    let hits = mesh
        .node_face_contacts(&[right, beyond, before, left], &[[1, 2, 3]], RADIUS, 0.)
        .unwrap();
    assert_eq!(
        hits,
        [right, left].map(|node| NodeFace {
            node,
            ..contact(0.)
        })
    );
}

const UPPER: [usize; 3] = [1, 2, 3];
const LOWER: [usize; 3] = [2, 1, 8];

fn seam(tip: Vec3) -> Mesh {
    let mut mesh = bars(tip, [false; 3]);
    mesh.add_node(Vec3::new(0., -3., 0.), true).unwrap();
    mesh
}

#[test]
fn touching_shared_edge_has_one_owner_and_one_distributed_reaction() {
    for [first, second] in [[UPPER, LOWER], [LOWER, UPPER]] {
        let mut mesh = seam(Vec3::new(0., -1., RADIUS));
        mesh.set_load(0, -Vec3::Z * 8.).unwrap();
        let hits = mesh
            .node_face_contacts(&[0], &[first, second], RADIUS, 0.)
            .unwrap();
        assert_eq!(
            hits,
            [NodeFace {
                face: first,
                ..contact(0.)
            }]
        );
        let forces = step(&mut mesh, &hits).unwrap();
        assert_eq!(forces.len(), 1);
        assert!((forces[0] - Vec3::Z * (16. / 3.)).norm() < 1e-13);
        for id in [1, 2] {
            let node = mesh.node(id).unwrap();
            assert!((node.velocity * node.mass + forces[0] * (DT / 2.)).norm() < 1e-13);
        }
        assert_eq!(mesh.node(3).unwrap().velocity, Vec3::ZERO);
    }
}

#[test]
fn selection_keeps_shared_features_only_when_all_incident_faces_agree() {
    let half = RADIUS / 2.;
    for faces in [[UPPER, LOWER], [LOWER, UPPER]] {
        for (tip, owner) in [
            // The two triangles agree on their leftmost vertex.
            (Vec3::new(-1., -1., RADIUS), faces[0]),
            // The upper triangle now finds a closer point on its outer edge.
            (Vec3::new(-1., -1. + half, half), UPPER),
            // Both lie within the radius, but one has an interior projection.
            (Vec3::new(0., -1. + half, half), UPPER),
            (Vec3::new(0., -1. - half, half), LOWER),
        ] {
            let mesh = seam(tip);
            // Two additional incident faces contain the probe and cannot vote.
            let all = [faces[0], [0, 1, 3], [0, 1, 8], faces[1]];
            let hits = mesh.node_face_contacts(&[0], &all, RADIUS, 0.5).unwrap();
            assert_eq!(
                hits,
                [NodeFace {
                    face: owner,
                    ..contact(0.5)
                }],
                "tip {tip:?}"
            );
        }
    }
}

#[test]
fn selection_rejects_invalid_probes_surfaces_and_materials() {
    let mesh = bars(Vec3::Z * RADIUS, [false; 3]);
    let invalid = Err(Error::InvalidProjection);
    let query =
        |nodes: &[usize], faces: &[[usize; 3]]| mesh.node_face_contacts(nodes, faces, RADIUS, 0.5);
    assert_eq!(query(&[0, 8], &[UPPER]), Err(Error::InvalidNode));
    assert_eq!(query(&[0], &[[1, 2, 8]]), Err(Error::InvalidNode));
    assert_eq!(query(&[0, 0], &[UPPER]), invalid);
    assert_eq!(query(&[4], &[UPPER]), invalid);
    for bad in [UPPER, [2, 3, 1], [3, 2, 1], [1, 1, 3]] {
        assert_eq!(query(&[0], &[UPPER, bad]), invalid);
    }
    for radius in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(mesh.node_face_contacts(&[0], &[UPPER], radius, 0.), invalid);
    }
    for friction in [-1., f64::NAN, f64::INFINITY] {
        assert_eq!(
            mesh.node_face_contacts(&[0], &[UPPER], RADIUS, friction),
            invalid
        );
    }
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

#[test]
fn sweep_matches_independent_queries_across_each_axis() {
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        let mut mesh = Mesh::default();
        let mut faces = Vec::new();
        let mut probes = Vec::new();
        for i in 0..25 {
            let center = axis * (4. * ((i * 13) % 25) as f64);
            faces.push(
                [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y]
                    .map(|offset| mesh.add_node(center + offset, true).unwrap()),
            );
            for height in [RADIUS, RADIUS * 2., -RADIUS] {
                probes.push(mesh.add_node(center + Vec3::Z * height, false).unwrap());
            }
        }
        probes.reverse();
        let all = mesh
            .node_face_contacts(&probes, &faces, RADIUS, 0.)
            .unwrap();
        let mut expected = Vec::new();
        for &probe in &probes {
            for &face in &faces {
                expected.extend(
                    mesh.node_face_contacts(&[probe], &[face], RADIUS, 0.)
                        .unwrap(),
                );
            }
        }
        assert_eq!(all.len(), 50);
        assert_eq!(all, expected);
    }
}

#[test]
fn incident_probe_faces_do_not_veto_a_shared_edge() {
    let mesh = seam(Vec3::new(0., -1., RADIUS));
    let pairs = mesh
        .node_face_contacts(&[0], &[[0, 1, 2], LOWER, UPPER], RADIUS, 0.)
        .unwrap();
    assert_eq!(pairs.len(), 1);
    assert_eq!(pairs[0].face, LOWER);
}
