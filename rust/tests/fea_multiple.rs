//! Two independently moving supports under a suspended XYZ triangle.
//! Reference from src/tests/rust/fea-bullet-multiple.sh.
use chrono_rs::{
    fea::{
        Error, Mesh, Projection, RigidContact, RigidHistory, RigidMesh, RigidTriangle,
        RigidTriangleHistory,
    },
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const FACES: [[usize; 3]; 1] = [[0, 1, 2]];
const RADII: [f64; 2] = [3. / 32., 1. / 32.];
const ENVELOPES: [f64; 2] = [1. / 64., 1. / 128.];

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

fn scene() -> (Mesh, [RigidTriangle; 2]) {
    let a = RigidTriangle {
        vertices: [
            Vec3::new(-1., -1., 0.),
            Vec3::new(1.125, -1., 0.),
            Vec3::new(-1., 1.125, 0.),
        ],
        mass: 8.,
        inertia: Vec3::new(2., 2., 2.),
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    };
    let b = RigidTriangle {
        vertices: [a.vertices[1], Vec3::new(1.125, 1.125, 0.), a.vertices[2]],
        mass: 12.,
        inertia: Vec3::new(4., 4., 4.),
        ..a
    };
    let mut mesh = Mesh::new(Vec3::ZERO);
    let points = [
        Vec3::new(0., 0., 0.125),
        Vec3::new(0.25, 0., 0.125),
        Vec3::new(0., 0.25, 0.125),
    ];
    for point in points {
        mesh.add_node(point, false).unwrap();
    }
    for (id, point) in points.into_iter().enumerate() {
        let fixed = mesh.add_node(point + Vec3::Z, true).unwrap();
        mesh.add_bar(id, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
        mesh.set_load(id, Vec3::new(1., 0., -8.)).unwrap();
    }
    (mesh, [a, b])
}

fn compound([a, b]: [RigidTriangle; 2]) -> [RigidMesh; 2] {
    let [p, q, r] = a.vertices;
    let vertices = vec![p, q, r, b.vertices[1]];
    let shifted = vertices.iter().map(|&v| v - Vec3::Y / 8.).collect();
    [
        RigidMesh {
            vertices,
            faces: vec![[0, 1, 2], [1, 3, 2]],
            ..a.into()
        },
        RigidMesh {
            vertices: shifted,
            faces: vec![[0, 1, 3], [0, 3, 2]],
            ..b.into()
        },
    ]
}

fn advance_meshes(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    mu: f64,
    history: &mut RigidTriangleHistory,
) -> Result<Vec<(usize, RigidContact)>, Error> {
    mesh.step_rigid_meshes(
        DT,
        bodies,
        &FACES,
        RADII,
        ENVELOPES,
        mu,
        0.,
        1. / 256.,
        settings(),
        history,
    )
}

fn advance(
    mesh: &mut Mesh,
    bodies: &mut [RigidTriangle],
    mu: f64,
    restitution: f64,
    history: &mut RigidTriangleHistory,
) -> Result<Vec<(usize, RigidContact)>, Error> {
    mesh.step_rigid_triangles(
        DT,
        bodies,
        &FACES,
        RADII,
        ENVELOPES,
        mu,
        restitution,
        1. / 256.,
        settings(),
        history,
    )
}

#[test]
fn two_supports_match_chrono_order_motion_and_reactions() {
    replay(include_str!("fea-bullet-multiple.csv"), false);
}

#[test]
fn compound_supports_match_chrono_child_order_motion_and_reactions() {
    replay(include_str!("fea-bullet-multiple-compound.csv"), true);
}

fn replay(csv: &str, connected: bool) {
    let mut rows = csv.lines();
    for mu in [0., 0.5] {
        let (mut mesh, mut triangles) = scene();
        let mut bodies = if connected {
            compound(triangles)
        } else {
            triangles.map(RigidMesh::from)
        };
        let mut history = RigidTriangleHistory::default();
        let mut contacts = [0; 2];
        let mut loaded = [0; 2];
        for step in 1..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row[..3], [mu, step as f64, step as f64 * DT]);
            let check = |column: usize, value: f64, tolerance| {
                let expected = row[column];
                assert!(
                    (value - expected).abs() < tolerance,
                    "friction {mu}, step {step}, column {column}, {value} vs {expected}"
                );
            };
            let vector = |column: usize, v: Vec3, tolerance| {
                for (i, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                    check(column + i, x, tolerance);
                }
            };
            if step == 33 {
                for id in 0..3 {
                    mesh.set_load(id, Vec3::Z * 8.).unwrap();
                }
            }
            let incoming = bodies.clone();
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            if connected && step == 45 {
                // Every remaining contact is now outside the envelope.
                // Dropping the history on failure would lose all of them.
                reject_after_separation(&mut history);
                let fresh = advance_meshes(
                    &mut mesh.clone(),
                    &mut bodies.clone(),
                    mu,
                    &mut RigidTriangleHistory::default(),
                )
                .unwrap();
                assert!(fresh.is_empty());
            }
            let hits = if connected {
                advance_meshes(&mut mesh, &mut bodies, mu, &mut history).unwrap()
            } else {
                let hits = advance(&mut mesh, &mut triangles, mu, 0., &mut history).unwrap();
                bodies = triangles.map(RigidMesh::from);
                hits
            };
            assert_eq!(mesh.time(), row[2]);
            assert_eq!(hits.len() as f64, row[21], "friction {mu}, step {step}");
            if connected {
                let count = match step {
                    1..=44 => 6,
                    45 if mu > 0. => 6,
                    45..=51 => 4,
                    52 if mu > 0. => 1,
                    _ => 0,
                };
                assert_eq!(hits.len(), count);
            } else {
                assert_eq!(hits.len(), if step <= 44 { 3 } else { 0 });
            }
            let end = 22 + 14 * hits.len();
            assert_eq!(row.len(), end + 2 * 19);
            let mut impulse = Vec3::ZERO;
            for id in 0..3 {
                let node = mesh.node(id).unwrap();
                vector(3 + 6 * id, node.position, 1e-13);
                vector(6 + 6 * id, node.velocity, 1e-13);
                impulse += (node.velocity - free.node(id).unwrap().velocity) * node.mass;
            }
            let mut force = [Vec3::ZERO; 2];
            let mut torque = [Vec3::ZERO; 2];
            let mut incoming_torque = [Vec3::ZERO; 2];
            for (i, (id, hit)) in hits.into_iter().enumerate() {
                let base = 22 + 14 * i;
                assert_eq!(id as f64, row[base], "friction {mu}, step {step}, hit {i}");
                assert_eq!(hit.face, FACES[0]);
                if connected {
                    // The callback exposes the incoming witness. Recover
                    // the face from each support's distinct local diagonal.
                    let prior = &incoming[id];
                    let p = prior
                        .rotation
                        .conjugate()
                        .rotate(hit.point_a - prior.position);
                    let second = if id == 0 {
                        p.x + p.y > 0.125
                    } else {
                        p.x - p.y < 0.125
                    };
                    assert_eq!(hit.rigid_face, usize::from(second));
                    assert_eq!(hit.distance > ENVELOPES[0] + ENVELOPES[1], step > 44);
                } else {
                    assert_eq!(id, [1, 1, 0][i]);
                    assert_eq!(hit.rigid_face, 0);
                }
                vector(base + 1, hit.force, 2e-12);
                check(base + 4, hit.distance, 1e-13);
                vector(base + 5, hit.normal, 1e-13);
                vector(base + 8, hit.point_a, 1e-13);
                vector(base + 11, hit.point_b, 1e-13);
                let n = hit.force.dot(hit.normal);
                assert!(n >= 0.);
                assert_eq!(n > 0., step <= 32);
                assert_eq!(n > 0., row[base + 1..base + 4].iter().any(|&v| v != 0.));
                assert!((hit.force - hit.normal * n).norm() <= mu * n + 1e-12);
                contacts[id] += 1;
                loaded[id] += usize::from(n > 0.);
                force[id] -= hit.force;
                // GetContactTorque uses the updated COM. The velocity
                // projection uses the pre-step arm in the principal frame.
                torque[id] -= (hit.point_a - bodies[id].position).cross(hit.force);
                incoming_torque[id] -= (hit.point_a - incoming[id].position).cross(hit.force);
            }
            for (id, body) in bodies.iter().enumerate() {
                let base = end + 19 * id;
                vector(base, force[id], 2e-12);
                vector(base + 3, torque[id], 2e-12);
                vector(base + 6, body.position, 1e-13);
                check(base + 9, body.rotation.w, 1e-13);
                vector(base + 10, body.rotation.vector(), 1e-13);
                vector(base + 13, body.velocity, 1e-13);
                vector(base + 16, body.angular_velocity, 1e-13);
                let dp = (body.velocity - incoming[id].velocity) * body.mass;
                let dl = (body.angular_velocity - incoming[id].angular_velocity) * body.inertia.x;
                let local = incoming[id]
                    .rotation
                    .conjugate()
                    .rotate(incoming_torque[id]);
                assert!((dp - force[id] * DT).norm() < 1e-13);
                assert!((dl - local * DT).norm() < 1e-13);
                impulse += dp;
            }
            assert!(impulse.norm() < 1e-13);
        }
        if connected {
            assert_eq!(contacts, if mu == 0. { [139, 153] } else { [141, 154] });
            assert_eq!(loaded, [96, 96]);
        } else {
            assert_eq!(contacts, [44, 88]);
            assert_eq!(loaded, [32, 64]);
        }
    }
    assert!(rows.next().is_none());
}

fn reject_after_separation(history: &mut RigidTriangleHistory) {
    let (mut trial, triangles) = scene();
    let mut bodies = compound(triangles);
    for body in &mut bodies {
        body.position.z = -4.;
        body.velocity.x = 0.25;
    }
    // Move both supports away, then collapse the first bar so the
    // projection fails after the candidate histories have been updated.
    trial.set_load(0, Vec3::Z * (2. / (DT * DT))).unwrap();
    let before = trial.clone();
    let original = bodies.clone();
    assert_eq!(
        advance_meshes(&mut trial, &mut bodies, 0.5, history),
        Err(Error::DegenerateBar)
    );
    assert_same_mesh(&trial, &before);
    assert_eq!(bodies, original);
}

fn assert_same_mesh(a: &Mesh, b: &Mesh) {
    assert_eq!(a.time(), b.time());
    for id in 0..6 {
        let a = a.node(id).unwrap();
        let b = b.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}

#[test]
fn one_compound_support_agrees_with_the_tracked_mesh_api_through_separation() {
    let (scene, triangles) = scene();
    for mut body in compound(triangles) {
        let mut single = scene.clone();
        let mut multiple = scene.clone();
        let mut one = [body.clone()];
        let mut prior = RigidHistory::default();
        let mut history = RigidTriangleHistory::default();
        let mut retained = 0;
        for step in 1..=64 {
            if step == 33 {
                for id in 0..3 {
                    single.set_load(id, Vec3::Z * 8.).unwrap();
                    multiple.set_load(id, Vec3::Z * 8.).unwrap();
                }
            }
            let expected = single
                .step_rigid_mesh_tracked(
                    DT,
                    &mut body,
                    &FACES,
                    RADII,
                    ENVELOPES,
                    0.5,
                    0.,
                    1. / 256.,
                    settings(),
                    &mut prior,
                )
                .unwrap();
            let hits = advance_meshes(&mut multiple, &mut one, 0.5, &mut history).unwrap();
            retained += hits
                .iter()
                .filter(|(_, h)| h.distance > ENVELOPES[0] + ENVELOPES[1])
                .count();
            assert_eq!(
                hits,
                expected.into_iter().map(|h| (0, h)).collect::<Vec<_>>(),
                "step {step}"
            );
            assert_eq!(one[0], body);
            assert_same_mesh(&multiple, &single);
        }
        assert!(retained > 0);
    }
}

#[test]
fn single_and_compound_supports_keep_their_own_face_indices() {
    let (mesh, triangles) = scene();
    let [_, square] = compound(triangles);
    let triangle = RigidMesh::from(triangles[0]);
    for index in 0..2 {
        let mut bodies = [triangle.clone(), square.clone()];
        bodies.swap(0, index);
        let hits = advance_meshes(
            &mut mesh.clone(),
            &mut bodies,
            0.,
            &mut RigidTriangleHistory::default(),
        )
        .unwrap();
        let mut counts = [[0; 2]; 2];
        let mut forces = [Vec3::ZERO; 2];
        for (id, hit) in hits {
            counts[id][hit.rigid_face] += 1;
            forces[id] -= hit.force;
        }
        assert_eq!(counts[index], [1, 0]);
        assert_eq!(counts[1 - index], [1, 2]);
        for (body, force) in bodies.iter().zip(forces) {
            assert!(force.z < 0.);
            assert!((body.velocity * body.mass - force * DT).norm() < 1e-13);
        }
    }
}

#[test]
fn invalid_second_support_cannot_advance_the_mesh_or_the_first_support() {
    let (mut mesh, triangles) = scene();
    let mut bodies = compound(triangles);
    bodies[0].velocity.x = 0.25;
    let before = mesh.clone();
    let mut history = RigidTriangleHistory::default();
    for bad in [[1, 2, 4], [3, 1, 0], [1, 2, 2]] {
        let mut trial = bodies.clone();
        trial[1].faces[1] = bad;
        let original = trial.clone();
        assert_eq!(
            advance_meshes(&mut mesh, &mut trial, 0.5, &mut history),
            Err(Error::InvalidProjection)
        );
        assert_eq!(trial, original);
        assert_same_mesh(&mesh, &before);
    }
    // A single body would fit within the 65,536 vertex budget,
    // but together the supports exceed it by one.
    bodies[1].vertices.resize(65_533, Vec3::ZERO);
    let original = bodies.clone();
    assert_eq!(
        advance_meshes(&mut mesh, &mut bodies, 0.5, &mut history),
        Err(Error::InvalidProjection)
    );
    assert_eq!(bodies, original);
    assert_same_mesh(&mesh, &before);
}

#[test]
fn one_support_agrees_with_the_single_triangle_impact_api() {
    let (mesh, bodies) = scene();
    for mut body in bodies {
        body.velocity = Vec3::new(0.25, -0.125, 0.03125);
        body.angular_velocity = Vec3::new(0.125, 0.25, -0.25);
        body.inertia = Vec3::new(2., 3., 4.);
        let mut single = mesh.clone();
        let mut multiple = mesh.clone();
        let mut one = [body];
        let mut history = RigidTriangleHistory::default();
        for _ in 0..8 {
            let expected = single
                .step_rigid_triangle_impact(
                    DT,
                    &mut body,
                    &FACES,
                    RADII,
                    ENVELOPES,
                    0.5,
                    0.5,
                    1. / 256.,
                    settings(),
                )
                .unwrap();
            let hits = advance(&mut multiple, &mut one, 0.5, 0.5, &mut history).unwrap();
            assert!(hits.into_iter().eq(expected.into_iter().map(|h| (0, h))));
            assert_eq!(one[0], body);
            assert_same_mesh(&multiple, &single);
        }
    }
}

#[test]
fn last_of_256_supports_uses_its_own_velocity_and_restitution() {
    let (mut mesh, [mut body, _]) = scene();
    let mut bodies = vec![body; 256];
    for (i, other) in bodies[..255].iter_mut().enumerate() {
        other.position.x = (i + 1) as f64 * 4.;
        other.velocity = -Vec3::Z;
    }
    // Put the COM at the swept witness so all three diagonal entries
    // used by the contact projection are equal even at finite sweeps.
    body.position.z = RADII[0];
    for vertex in &mut body.vertices {
        vertex.z = -RADII[0];
    }
    body.velocity.z = 1. / 64.;
    bodies[255] = body;
    let hits = advance(
        &mut mesh,
        &mut bodies,
        0.,
        0.5,
        &mut RigidTriangleHistory::default(),
    )
    .unwrap();
    assert_eq!(hits.len(), 1);
    let (id, hit) = hits[0];
    assert_eq!(id, 255);
    assert_eq!(hit.normal, Vec3::Z);
    // With a centered normal, the only two participating masses are
    // the 2 kg tip and the 8 kg support. Approach speed is 3/64 m/s.
    let rebound = 0.5 * (3. / 64.);
    let impulse = (3. / 64. + rebound) / (1. / 2. + 1. / 8.);
    assert!((hit.force * DT - Vec3::Z * impulse).norm() < 1e-13);
    let relative = mesh.node(0).unwrap().velocity.z - bodies[255].velocity.z;
    assert!((relative - rebound).abs() < 1e-13);
    assert_eq!(bodies[255].angular_velocity, Vec3::ZERO);
    for other in &bodies[..255] {
        assert_eq!(other.velocity, -Vec3::Z);
        assert_eq!(other.position.z, -DT);
    }
}

#[test]
fn invalid_counts_and_late_body_errors_leave_all_states_unchanged() {
    let (mut mesh, [mut a, b]) = scene();
    a.velocity = Vec3::X;
    let before = mesh.clone();
    let mut history = RigidTriangleHistory::default();
    for mut bodies in [
        vec![],
        vec![a; 257],
        vec![a, RigidTriangle { mass: 0., ..b }],
        vec![
            a,
            RigidTriangle {
                inertia: Vec3::X,
                ..b
            },
        ],
        vec![
            a,
            RigidTriangle {
                vertices: [Vec3::ZERO; 3],
                ..b
            },
        ],
    ] {
        let original = bodies.clone();
        assert_eq!(
            advance(&mut mesh, &mut bodies, 0.5, 0., &mut history),
            Err(Error::InvalidProjection)
        );
        assert_eq!(bodies, original);
        assert_same_mesh(&mesh, &before);
    }
}

#[test]
fn failed_projection_preserves_the_previous_support_order() {
    let (mesh, bodies) = scene();
    let mut history = RigidTriangleHistory::default();
    // Register triangle 0 first. Once triangle 1 arrives, its two
    // contacts should follow triangle 0 rather than precede it.
    let mut staged = bodies;
    staged[1].position.z = -4.;
    let first = advance(&mut mesh.clone(), &mut staged, 0.5, 0., &mut history).unwrap();
    assert_eq!(first.len(), 1);
    assert_eq!(first[0].0, 0);
    let mut trial = mesh.clone();
    trial.set_load(0, Vec3::Z * (2. / (DT * DT))).unwrap();
    let before = trial.clone();
    for body in &mut staged {
        body.position.z = -4.;
        body.velocity.x = 1.;
    }
    let original = staged;
    assert_eq!(
        advance(&mut trial, &mut staged, 0.5, 0., &mut history),
        Err(Error::DegenerateBar)
    );
    assert_same_mesh(&trial, &before);
    assert_eq!(staged, original);
    let order = |history: &mut RigidTriangleHistory| {
        let mut reset = bodies;
        advance(&mut mesh.clone(), &mut reset, 0.5, 0., history)
            .unwrap()
            .into_iter()
            .map(|(id, _)| id)
            .collect::<Vec<_>>()
    };
    assert_eq!(order(&mut history), [0, 1, 1]);
    history.clear();
    assert_eq!(order(&mut history), [1, 1, 0]);
}
