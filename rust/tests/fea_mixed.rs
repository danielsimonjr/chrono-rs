//! Simultaneous node/face and edge/edge projection
//! (src/tests/rust/fea-mixed.sh, including --materials, --rebound and --radii).
use chrono_rs::{
    fea::{
        ContactSettings, EdgeContact, EdgePair, Error, ExplicitMethod, FaceContact, Mesh, NodeFace,
        Projection, SweptEdgeContact,
    },
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADIUS: f64 = 1. / 8.;
const RADII: [f64; 2] = [1. / 32., 3. / 32.];
const WIDER: f64 = RADIUS + 1. / 1024.;
const METHOD: ExplicitMethod = ExplicitMethod::SemiImplicit;

fn material(radius: f64, friction: f64) -> ContactSettings {
    ContactSettings { radius, friction }
}

fn bars() -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    let points = [
        Vec3::Z * RADIUS,
        Vec3::new(-1., -1., 0.),
        Vec3::new(1., -1., 0.),
        Vec3::Y,
        Vec3::new(1., 0., RADIUS),
        Vec3::new(0.375, -0.625, 0.),
        Vec3::new(0.375, 0.375, 0.),
    ];
    for p in points {
        mesh.add_node(p, false).unwrap();
    }
    for (id, p) in points.into_iter().enumerate() {
        let axis = if matches!(id, 0 | 4) {
            Vec3::Z
        } else {
            -Vec3::Z
        };
        mesh.add_node(p + axis, true).unwrap();
        mesh.add_bar(id, id + 7, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh.set_load(0, Vec3::new(1., 0., -8.)).unwrap();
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

fn face(friction: f64) -> FaceContact {
    NodeFace {
        node: 0,
        face: [1, 2, 3],
        radius: RADIUS,
        friction,
    }
    .into()
}

fn edge(friction: f64) -> EdgePair {
    EdgePair {
        first: [0, 4],
        second: [5, 6],
        radius: RADIUS,
        friction,
    }
}

// The reference uses interior witnesses. Compute weights independently
// from the incoming geometry to check how both contacts share node 0.
fn reactions(
    [p, a, b, c, q, d, e]: [Vec3; 7],
    [tip, edge]: [Vec3; 2],
    mask: usize,
    [face_material, edge_material]: [ContactSettings; 2],
) -> [Vec3; 7] {
    let check = |delta: Vec3, n: Vec3, force: Vec3, bit: usize, props: ContactSettings| {
        let gap = delta.dot(n) - props.radius;
        if mask & bit != 0 {
            assert!(gap <= 1e-14);
            let load = force.dot(n);
            assert!(load >= 0.);
            assert!((force - n * load).norm() <= props.friction * load + 1e-13);
        } else {
            assert!(gap >= -1e-14);
            assert_eq!(force, Vec3::ZERO);
        }
    };
    let area = (b - a).cross(c - a);
    check(p - a, area.normalized(), tip, 1, face_material);
    let [wa, wb, wc] = [
        (b - p).cross(c - p),
        (c - p).cross(a - p),
        (a - p).cross(b - p),
    ]
    .map(|v| v.dot(area) / area.norm_squared());
    let (u, v) = (q - p, e - d);
    let cross = u.cross(v);
    check(p - d, cross.normalized(), edge, 2, edge_material);
    let s = (d - p).cross(v).dot(cross) / cross.norm_squared();
    let t = (d - p).cross(u).dot(cross) / cross.norm_squared();
    assert!([wa, wb, wc, s, t].into_iter().all(|w| w > 0. && w < 1.));
    [
        tip + edge * (1. - s),
        -tip * wa,
        -tip * wb,
        -tip * wc,
        edge * s,
        edge * (t - 1.),
        -edge * t,
    ]
}

enum Replay {
    Shared,
    Materials,
    Rebound,
    Radii,
}

impl Replay {
    fn bounces(&self) -> bool {
        matches!(self, Self::Rebound | Self::Radii)
    }

    fn step(&self, mesh: &mut Mesh, faces: &[FaceContact], edges: &[EdgePair]) -> Vec<Vec3> {
        let impacts = edges.iter().map(|&pair| EdgeContact {
            pair,
            restitution: 0.5,
            bounce_threshold: 1. / 256.,
        });
        if matches!(self, Self::Radii) {
            let swept: Vec<_> = impacts
                .map(|impact| SweptEdgeContact {
                    radii: RADII,
                    ..impact.into()
                })
                .collect();
            mesh.step_projected_swept_mixed(DT, METHOD, &[], faces, &swept, settings())
                .unwrap()
        } else if matches!(self, Self::Rebound) {
            let impacts: Vec<_> = impacts.collect();
            mesh.step_projected_mixed_impacts(DT, METHOD, &[], faces, &impacts, settings())
                .unwrap()
        } else {
            mesh.step_projected_mixed(DT, METHOD, &[], faces, edges, settings())
                .unwrap()
        }
    }
}

#[test]
fn coupled_projection_matches_chrono_and_conserves_contact_momentum() {
    replay(include_str!("fea-mixed.csv"), Replay::Shared);
}

#[test]
fn distinct_face_and_edge_materials_match_chrono() {
    replay(include_str!("fea-materials.csv"), Replay::Materials);
}

#[test]
fn mixed_contacts_with_rebounding_edges_match_chrono() {
    replay(include_str!("fea-mixed-rebound.csv"), Replay::Rebound);
}

#[test]
fn mixed_contacts_with_unequal_radii_match_chrono() {
    replay(include_str!("fea-mixed-radii.csv"), Replay::Radii);
}

fn replay(csv: &str, mode: Replay) {
    let separate = matches!(mode, Replay::Materials);
    let mut rows = csv.lines();
    for mu in [0., 0.5] {
        let face_material = material(RADIUS, mu);
        let edge_material = if separate {
            material(WIDER, 0.5 - mu)
        } else {
            face_material
        };
        let line_pair = EdgePair {
            radius: edge_material.radius,
            ..edge(edge_material.friction)
        };
        let mut mesh = bars();
        let mut automatic = mesh.clone();
        let mut masks = [0; 4];
        let mut loaded = [0; 2];
        for index in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 52);
            assert_eq!(row[..3], [mu, index as f64, index as f64 * DT]);
            if index == 33 {
                mesh.set_load(0, Vec3::Z * 8.).unwrap();
                automatic.set_load(0, Vec3::Z * 8.).unwrap();
            }
            let points = std::array::from_fn(|id| mesh.node(id).unwrap().position);
            let selected = automatic
                .mixed_contacts_with(
                    &[0],
                    &[[1, 2, 3]],
                    &[[0, 4], [5, 6]],
                    face_material,
                    edge_material,
                )
                .unwrap();
            if !separate {
                assert_eq!(
                    selected,
                    automatic
                        .mixed_contacts(&[0], &[[1, 2, 3]], &[[0, 4], [5, 6]], RADIUS, mu)
                        .unwrap()
                );
            }
            let mask = selected.faces.len() + 2 * selected.edges.len();
            assert_eq!(row[45], mask as f64, "friction {mu}, step {index}");
            masks[mask] += 1;
            let faces: Vec<_> = selected
                .faces
                .iter()
                .copied()
                .map(FaceContact::from)
                .collect();
            let active = if matches!(mode, Replay::Radii) {
                let mut swept = automatic
                    .swept_mixed_contacts(
                        &[0],
                        &[[1, 2, 3]],
                        &[[0, 4], [5, 6]],
                        &RADII,
                        face_material,
                        mu,
                    )
                    .unwrap();
                assert_eq!(swept.faces, selected.faces);
                assert_eq!(swept.edges.len(), selected.edges.len());
                for hit in &mut swept.edges {
                    assert_eq!(
                        *hit,
                        SweptEdgeContact {
                            radii: RADII,
                            ..EdgeContact::from(line_pair).into()
                        }
                    );
                    hit.restitution = 0.5;
                    hit.bounce_threshold = 1. / 256.;
                }
                automatic
                    .step_projected_swept_mixed(DT, METHOD, &[], &faces, &swept.edges, settings())
                    .unwrap()
            } else {
                mode.step(&mut automatic, &faces, &selected.edges)
            };
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let forces = mode.step(&mut mesh, &[face(mu)], &[line_pair]);
            let [tip, line]: [Vec3; 2] = forces.try_into().unwrap();
            let mut expected = Vec::new();
            if mask & 1 != 0 {
                expected.push(tip);
            }
            if mask & 2 != 0 {
                expected.push(line);
            }
            assert_eq!(active, expected);
            same_state(&automatic, &mesh);
            loaded[0] += usize::from(tip != Vec3::ZERO);
            loaded[1] += usize::from(line != Vec3::ZERO);
            if mode.bounces() {
                let impacts = if mu == 0. {
                    [1, 3, 10, 16, 22, 29]
                } else {
                    [1, 3, 10, 17, 23, 30]
                };
                assert_eq!(line != Vec3::ZERO, impacts.contains(&index));
            }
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
            assert_eq!(mesh.time(), row[2]);
            compare(46, tip, 2e-12);
            compare(49, line, 2e-12);
            let mut total = Vec3::ZERO;
            for (id, reaction) in
                reactions(points, [tip, line], mask, [face_material, edge_material])
                    .into_iter()
                    .enumerate()
            {
                let node = mesh.node(id).unwrap();
                compare(3 + 6 * id, node.position, 1e-13);
                compare(6 + 6 * id, node.velocity, 1e-13);
                let predicted = free.node(id).unwrap();
                let dv = node.velocity - predicted.velocity;
                let impulse = dv * node.mass;
                total += impulse;
                assert!((impulse - reaction * DT).norm() < 1e-13);
                assert!((node.position - predicted.position - dv * DT).norm() < 1e-13);
            }
            assert!(total.norm() < 1e-13);
        }
        if mode.bounces() {
            assert_eq!(masks, [34, 24, 0, 6]);
            assert_eq!(loaded, [28, 6]);
        } else if !separate {
            assert_eq!(masks, [31, 8, 4, 21]);
            assert_eq!(loaded, [28, 20]);
        } else if mu == 0. {
            assert_eq!(masks, [31, 3, 4, 26]);
            assert_eq!(loaded, [28, 25]);
        } else {
            assert_eq!(masks, [31, 1, 4, 28]);
            assert_eq!(loaded, [28, 26]);
        }
    }
    assert!(rows.next().is_none());
}

// The probe at node 0 is also an endpoint of the upper edge 0–4.
// Face 1–2–3 lies below it, and 0–4–5 forms the upper face.
fn junction(x: f64, y: f64) -> Mesh {
    let points = [
        Vec3::Z * RADIUS,
        Vec3::new(x, y, 0.),
        Vec3::new(x, 1., 0.),
        -Vec3::X,
        Vec3::new(1., 0., RADIUS),
        Vec3::new(0., -1., RADIUS),
    ];
    let mut mesh = Mesh::new(Vec3::ZERO);
    for p in points {
        mesh.add_node(p, false).unwrap();
    }
    for (id, p) in points.into_iter().enumerate() {
        let anchor = mesh.add_node(p + Vec3::Z, true).unwrap();
        mesh.add_bar(id, anchor, 0.25, 16., 400., 1. / 64.).unwrap();
    }
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    mesh
}

#[test]
fn node_face_owns_the_shared_vertex_to_edge_witness() {
    for edges in [[[0, 4], [1, 2]], [[2, 1], [4, 0]]] {
        let mut mesh = junction(0., -1.);
        assert_eq!(mesh.edge_contacts(&edges, RADIUS, 0.).unwrap().len(), 1);
        let hits = mesh
            .mixed_contacts(&[0], &[[1, 2, 3]], &edges, RADIUS, 0.)
            .unwrap();
        assert_eq!(hits.faces, [face(0.).pair]);
        assert!(hits.edges.is_empty());
        let forces = mesh
            .step_projected_mixed(
                DT,
                METHOD,
                &[],
                &[hits.faces[0].into()],
                &hits.edges,
                settings(),
            )
            .unwrap();
        // The supporting edge shares its impulse equally between nodes 1 and 2.
        assert_eq!(forces.len(), 1);
        assert!((forces[0] - Vec3::Z * (16. / 3.)).norm() < 1e-13);
        for id in [1, 2] {
            let node = mesh.node(id).unwrap();
            assert!((node.velocity * node.mass + forces[0] * (DT / 2.)).norm() < 1e-13);
        }
    }
}

#[test]
fn reciprocal_vertex_contacts_keep_the_first_face_pair() {
    let (lower, upper) = ([1, 2, 3], [0, 4, 5]);
    let edges = [[0, 4], [1, 2]];
    for (nodes, faces, sign) in [([0, 1], [upper, lower], 1.), ([1, 0], [lower, upper], -1.)] {
        let mut mesh = junction(0., 0.);
        let pairs = mesh.node_face_contacts(&nodes, &faces, RADIUS, 0.).unwrap();
        assert_eq!(pairs.len(), 2);
        assert_eq!(mesh.edge_contacts(&edges, RADIUS, 0.).unwrap().len(), 1);
        let hits = mesh
            .mixed_contacts(&nodes, &faces, &edges, RADIUS, 0.)
            .unwrap();
        assert_eq!(hits.faces, [pairs[0]]);
        assert_eq!(hits.faces[0].node, nodes[0]);
        assert!(hits.edges.is_empty());
        let forces = mesh
            .step_projected_mixed(
                DT,
                METHOD,
                &[],
                &[hits.faces[0].into()],
                &hits.edges,
                settings(),
            )
            .unwrap();
        assert_eq!(forces, [Vec3::Z * (4. * sign)]);
        for id in [0, 1] {
            assert_eq!(mesh.node(id).unwrap().velocity, -Vec3::Z * (2. * DT));
        }
    }
}

#[test]
fn close_interior_witnesses_remain_distinct() {
    // Shift the lower edge slightly right. The node now projects inside
    // the face and both segment witnesses lie inside their edges.
    let mesh = junction(2f64.powi(-30), -1.);
    let edges = [[0, 4], [1, 2]];
    let hits = mesh
        .mixed_contacts(&[0], &[[1, 2, 3]], &edges, RADIUS, 0.5)
        .unwrap();
    assert_eq!(hits.faces, [face(0.5).pair]);
    assert_eq!(
        hits.edges,
        [EdgePair {
            second: [1, 2],
            ..edge(0.5)
        }]
    );
}

#[test]
fn separate_radii_activate_face_and_edge_independently() {
    let mesh = bars();
    for face_active in [false, true] {
        for edge_active in [false, true] {
            let radius = |active| if active { RADIUS } else { RADIUS.next_down() };
            let hits = mesh
                .mixed_contacts_with(
                    &[0],
                    &[[1, 2, 3]],
                    &[[0, 4], [5, 6]],
                    material(radius(face_active), 0.125),
                    material(radius(edge_active), 0.75),
                )
                .unwrap();
            assert_eq!(
                hits.faces.as_slice(),
                face_active.then_some(face(0.125).pair).as_slice()
            );
            assert_eq!(
                hits.edges.as_slice(),
                edge_active.then_some(edge(0.75)).as_slice()
            );
            let swept = mesh
                .swept_mixed_contacts(
                    &[0],
                    &[[1, 2, 3]],
                    &[[0, 4], [5, 6]],
                    &[0., radius(edge_active)],
                    material(radius(face_active), 0.125),
                    0.75,
                )
                .unwrap();
            assert_eq!(swept.faces, hits.faces);
            assert_eq!(swept.edges.len(), hits.edges.len());
        }
    }
}

#[test]
fn swept_edges_compete_with_each_other_and_the_face_at_one_witness() {
    for y in [-1., 0.] {
        let mut mesh = junction(0., y);
        let left = mesh.add_node(Vec3::new(-1., 0., RADIUS), true).unwrap();
        let edges = [[0, 4], [1, 2], [left, 0]];
        // The first segment only touches. The last penetrates slightly
        // deeper against the same lower segment at the same vertex.
        let radii = [RADII[0], RADII[1], WIDER - RADII[1]];
        for face_radius in [RADIUS, WIDER, WIDER + 1. / 1024.] {
            let hits = mesh
                .swept_mixed_contacts(
                    &[0],
                    &[[1, 2, 3]],
                    &edges,
                    &radii,
                    material(face_radius, 0.125),
                    0.75,
                )
                .unwrap();
            if WIDER > face_radius {
                assert!(hits.faces.is_empty());
                assert_eq!(
                    hits.edges,
                    [SweptEdgeContact {
                        first: edges[1],
                        second: edges[2],
                        radii: [radii[1], radii[2]],
                        friction: 0.75,
                        restitution: 0.,
                        bounce_threshold: 0.1,
                    }]
                );
            } else {
                assert!(hits.edges.is_empty());
                assert_eq!(
                    hits.faces,
                    [NodeFace {
                        radius: face_radius,
                        ..face(0.125).pair
                    }]
                );
            }
        }
        let hits = mesh
            .swept_mixed_contacts(
                &[0],
                &[[1, 2, 3]],
                &edges,
                &[0.; 3],
                material(RADIUS, 0.),
                0.,
            )
            .unwrap();
        assert_eq!(hits.faces, [face(0.).pair]);
        assert!(hits.edges.is_empty());
    }
}

#[test]
fn shared_witness_uses_the_larger_radius_and_its_friction_with_face_first_on_ties() {
    let edges = [[0, 4], [1, 2]];
    for y in [-1., 0.] {
        // The lower witness is either inside segment 1–2 or at vertex 1.
        let mesh = junction(0., y);
        for (face_radius, edge_radius) in [(RADIUS, WIDER), (WIDER, RADIUS), (WIDER, WIDER)] {
            let hits = mesh
                .mixed_contacts_with(
                    &[0],
                    &[[1, 2, 3]],
                    &edges,
                    material(face_radius, 0.),
                    material(edge_radius, 0.5),
                )
                .unwrap();
            if edge_radius > face_radius {
                assert!(hits.faces.is_empty());
                assert_eq!(
                    hits.edges,
                    [EdgePair {
                        second: edges[1],
                        radius: WIDER,
                        ..edge(0.5)
                    }]
                );
            } else {
                assert!(hits.edges.is_empty());
                assert_eq!(
                    hits.faces,
                    [NodeFace {
                        radius: WIDER,
                        ..face(0.).pair
                    }]
                );
            }
            let mut trial = mesh.clone();
            trial.set_load(0, Vec3::new(2., 0., -8.)).unwrap();
            let faces: Vec<_> = hits.faces.into_iter().map(FaceContact::from).collect();
            let forces = trial
                .step_projected_mixed(DT, METHOD, &[], &faces, &hits.edges, settings())
                .unwrap();
            // Recovery adds 1 N to the free load. Only the edge has enough
            // friction to stop the tangential slip at the contact.
            let x = if edge_radius > face_radius { -2. } else { 0. };
            let mass_factor = if y == 0. { 2. } else { 1.5 };
            assert_eq!(forces.len(), 1);
            assert!((forces[0] - Vec3::new(x, 0., 9.) / mass_factor).norm() < 1e-13);
        }
    }
}

#[test]
fn mixed_selection_validates_both_lists_and_the_contact_parameters() {
    let mesh = bars();
    let before = mesh.clone();
    let faces = [[1, 2, 3]];
    let edges = [[0, 4], [5, 6]];
    let query = |nodes: &[usize], faces: &[[usize; 3]], edges: &[[usize; 2]]| {
        mesh.mixed_contacts(nodes, faces, edges, RADIUS, 0.)
    };
    assert_eq!(
        query(&[0, 0], &faces, &edges).unwrap_err(),
        Error::InvalidProjection
    );
    assert_eq!(
        query(&[0], &[[1, 2, 3], [3, 2, 1]], &edges).unwrap_err(),
        Error::InvalidProjection
    );
    assert_eq!(
        query(&[0], &faces, &[[0, 4], [4, 0]]).unwrap_err(),
        Error::InvalidProjection
    );
    assert_eq!(
        query(&[0], &faces, &[[0, 14]]).unwrap_err(),
        Error::InvalidNode
    );
    assert_eq!(
        query(&[0], &[[14, 2, 3]], &edges).unwrap_err(),
        Error::InvalidNode
    );
    for (radius, mu) in [
        (0., 0.),
        (-1., 0.),
        (f64::NAN, 0.),
        (f64::INFINITY, 0.),
        (RADIUS, -1.),
        (RADIUS, f64::NAN),
        (RADIUS, f64::INFINITY),
    ] {
        assert_eq!(
            mesh.mixed_contacts(&[0], &faces, &edges, radius, mu)
                .unwrap_err(),
            Error::InvalidProjection
        );
        let valid = material(RADIUS, 0.5);
        let bad = material(radius, mu);
        assert_eq!(
            mesh.swept_mixed_contacts(&[0], &faces, &edges, &RADII, bad, 0.)
                .unwrap_err(),
            Error::InvalidProjection
        );
        for (node, line) in [(valid, bad), (bad, valid)] {
            assert_eq!(
                mesh.mixed_contacts_with(&[0], &faces, &edges, node, line),
                Err(Error::InvalidProjection)
            );
        }
    }
    for radii in [
        &[0.][..],
        &[-0.01, RADIUS],
        &[f64::NAN, RADIUS],
        &[f64::MAX; 2],
    ] {
        assert_eq!(
            mesh.swept_mixed_contacts(&[0], &faces, &edges, radii, material(RADIUS, 0.), 0.)
                .unwrap_err(),
            Error::InvalidProjection
        );
    }
    same_state(&mesh, &before);
}

#[test]
fn one_sweep_projects_links_then_faces_then_edges_and_keeps_inactive_slots() {
    let mut mesh = bars();
    let pin = mesh.add_node(Vec3::Z * RADIUS, true).unwrap();
    mesh.set_load(0, -Vec3::Z * 8.).unwrap();
    for id in 1..=3 {
        mesh.set_load(id, Vec3::Z * 5.5).unwrap();
    }
    for id in 5..=6 {
        mesh.set_load(id, Vec3::Z * 8.875).unwrap();
    }
    let mut far_face = face(0.);
    far_face.pair.face = [8, 9, 10];
    let far_edge = EdgePair {
        second: [12, 13],
        ..edge(0.)
    };
    let mut projection = settings();
    projection.stabilization = 0.;
    projection.solver.max_iterations = 1;
    let forces = mesh
        .step_projected_mixed(
            DT,
            METHOD,
            &[[0, pin]],
            &[far_face, face(0.)],
            &[edge(0.), far_edge],
            projection,
        )
        .unwrap();
    // After the pin cancels 8 N, the moving face imparts 4 N at node 0.
    // The upper edge then rises at 5/8 of the tip speed at its witness.
    assert_eq!(
        forces,
        [
            Vec3::Z * 8.,
            Vec3::ZERO,
            Vec3::Z * 4.,
            Vec3::Z * 6.,
            Vec3::ZERO
        ]
    );
    assert_eq!(mesh.node(0).unwrap().velocity, Vec3::Z * (3.875 * DT));
}

fn same_state(a: &Mesh, b: &Mesh) {
    assert_eq!(a.time(), b.time());
    for id in 0..14 {
        let left = a.node(id).unwrap();
        let right = b.node(id).unwrap();
        assert_eq!(
            (left.position, left.velocity, left.load),
            (right.position, right.velocity, right.load)
        );
    }
}

#[test]
fn single_contact_families_match_dedicated_methods() {
    let bounce = FaceContact {
        restitution: 0.5,
        bounce_threshold: 0.,
        ..face(0.5)
    };
    for method in [
        METHOD,
        ExplicitMethod::Euler,
        ExplicitMethod::Heun,
        ExplicitMethod::RungeKutta,
    ] {
        let mut direct = bars();
        let mut mixed = direct.clone();
        let expected = direct
            .step_projected_face_impacts(DT, method, &[], &[bounce], settings())
            .unwrap();
        assert_eq!(
            mixed
                .step_projected_mixed(DT, method, &[], &[bounce], &[], settings())
                .unwrap(),
            expected
        );
        same_state(&mixed, &direct);
        let mut direct = bars();
        let mut mixed = direct.clone();
        let expected = direct
            .step_projected_edges(DT, method, &[], &[edge(0.5)], settings())
            .unwrap();
        assert_eq!(
            mixed
                .step_projected_mixed(DT, method, &[], &[], &[edge(0.5)], settings())
                .unwrap(),
            expected
        );
        same_state(&mixed, &direct);
    }
}

#[test]
fn invalid_pair_or_post_projection_collapse_rolls_back_every_node() {
    let mut mesh = bars();
    let bad = EdgePair {
        second: [4, 6],
        ..edge(0.)
    };
    let before = mesh.clone();
    assert_eq!(
        mesh.step_projected_mixed(DT, METHOD, &[], &[face(0.)], &[edge(0.), bad], settings()),
        Err(Error::InvalidProjection)
    );
    same_state(&mesh, &before);
    let invalid_impact = EdgeContact {
        restitution: 1.1,
        ..edge(0.).into()
    };
    assert_eq!(
        mesh.step_projected_mixed_impacts(
            DT,
            METHOD,
            &[],
            &[face(0.)],
            &[invalid_impact],
            settings()
        ),
        Err(Error::InvalidProjection)
    );
    same_state(&mesh, &before);
    let invalid_sweep = SweptEdgeContact {
        radii: [0., 0.],
        ..EdgeContact::from(edge(0.)).into()
    };
    assert_eq!(
        mesh.step_projected_swept_mixed(DT, METHOD, &[], &[face(0.)], &[invalid_sweep], settings()),
        Err(Error::InvalidProjection)
    );
    same_state(&mesh, &before);
    // Free motion raises the face by 11/8 m. Projection moves the tip by
    // exactly 1 m, collapsing the bar between the tip and its fixed anchor.
    mesh.set_load(0, Vec3::ZERO).unwrap();
    for id in 1..=3 {
        mesh.set_load(id, Vec3::Z * (2. * (11. / 8.) / (DT * DT)))
            .unwrap();
    }
    let before = mesh.clone();
    mesh.clone().step(DT).unwrap();
    assert_eq!(
        mesh.step_projected_mixed(DT, METHOD, &[], &[face(0.)], &[edge(0.)], settings()),
        Err(Error::DegenerateBar)
    );
    same_state(&mesh, &before);
}
