//! Two independently moving supports under a suspended XYZ triangle.
//! Reference from src/tests/rust/fea-bullet-multiple.sh.
use chrono_rs::{
    fea::{Error, Mesh, Projection, RigidContact, RigidTriangle, RigidTriangleHistory},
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
    let mut rows = include_str!("fea-bullet-multiple.csv").lines();
    for mu in [0., 0.5] {
        let (mut mesh, mut bodies) = scene();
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
            let incoming = bodies;
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let hits = advance(&mut mesh, &mut bodies, mu, 0., &mut history).unwrap();
            assert_eq!(mesh.time(), row[2]);
            assert_eq!(hits.len() as f64, row[21], "friction {mu}, step {step}");
            assert_eq!(hits.len(), if step <= 44 { 3 } else { 0 });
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
                assert_eq!(id, [1, 1, 0][i]);
                assert_eq!((hit.rigid_face, hit.face), (0, FACES[0]));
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
        assert_eq!(contacts, [44, 88]);
        assert_eq!(loaded, [32, 64]);
    }
    assert!(rows.next().is_none());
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
