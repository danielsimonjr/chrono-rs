//! Simultaneous node/face and edge/edge projection (src/tests/rust/fea-mixed.sh).
use chrono_rs::{
    fea::{EdgePair, Error, ExplicitMethod, FaceContact, Mesh, NodeFace, Projection},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const RADIUS: f64 = 1. / 8.;
const METHOD: ExplicitMethod = ExplicitMethod::SemiImplicit;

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
    mu: f64,
) -> [Vec3; 7] {
    let check = |delta: Vec3, n: Vec3, force: Vec3, bit: usize| {
        let gap = delta.dot(n) - RADIUS;
        if mask & bit != 0 {
            assert!(gap <= 1e-14);
            let load = force.dot(n);
            assert!(load >= 0.);
            assert!((force - n * load).norm() <= mu * load + 1e-13);
        } else {
            assert!(gap >= -1e-14);
            assert_eq!(force, Vec3::ZERO);
        }
    };
    let area = (b - a).cross(c - a);
    check(p - a, area.normalized(), tip, 1);
    let [wa, wb, wc] = [
        (b - p).cross(c - p),
        (c - p).cross(a - p),
        (a - p).cross(b - p),
    ]
    .map(|v| v.dot(area) / area.norm_squared());
    let (u, v) = (q - p, e - d);
    let cross = u.cross(v);
    check(p - d, cross.normalized(), edge, 2);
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

#[test]
fn coupled_projection_matches_chrono_and_conserves_contact_momentum() {
    let mut rows = include_str!("fea-mixed.csv").lines();
    for mu in [0., 0.5] {
        let mut mesh = bars();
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
            }
            let points = std::array::from_fn(|id| mesh.node(id).unwrap().position);
            let faces = mesh
                .node_face_contacts(&[0], &[[1, 2, 3]], RADIUS, mu)
                .unwrap();
            let edges = mesh.edge_contacts(&[[0, 4], [5, 6]], RADIUS, mu).unwrap();
            let mask = faces.len() + 2 * edges.len();
            assert_eq!(row[45], mask as f64, "friction {mu}, step {index}");
            masks[mask] += 1;
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let forces = mesh
                .step_projected_mixed(DT, METHOD, &[], &[face(mu)], &[edge(mu)], settings())
                .unwrap();
            let [tip, line]: [Vec3; 2] = forces.try_into().unwrap();
            loaded[0] += usize::from(tip != Vec3::ZERO);
            loaded[1] += usize::from(line != Vec3::ZERO);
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
            // The scaled segment projection rounds differently from
            // ChUtilsGeometry::ClosestLinesPoints in the coupled solve.
            compare(46, tip, 2e-12);
            compare(49, line, 2e-12);
            let mut total = Vec3::ZERO;
            for (id, reaction) in reactions(points, [tip, line], mask, mu)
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
        assert_eq!(masks, [31, 8, 4, 21]);
        assert_eq!(loaded, [28, 20]);
    }
    assert!(rows.next().is_none());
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
