//! One rigid triangle and three suspended nodes. Reference from
//! src/tests/rust/fea-bullet-rigid.sh (mobile.csv).
use chrono_rs::{
    fea::{Error, Mesh, Projection, RigidTriangle},
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const FACES: [[usize; 3]; 1] = [[0, 1, 2]];
const RADII: [f64; 2] = [3. / 32., 1. / 32.];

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

fn scene() -> (Mesh, RigidTriangle) {
    let body = RigidTriangle {
        vertices: [
            Vec3::new(-1., -1., 0.),
            Vec3::new(2., -1., 0.),
            Vec3::new(-1., 2., 0.),
        ],
        mass: 8.,
        inertia: Vec3::new(2., 2., 2.),
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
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
    (mesh, body)
}

#[test]
fn moving_support_matches_chrono_contacts_motion_and_reactions() {
    let mut rows = include_str!("fea-bullet-mobile.csv").lines();
    for mu in [0., 0.5] {
        let (mut mesh, mut body) = scene();
        let mut contacts = 0;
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
            let incoming = body;
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let hits = mesh
                .step_rigid_triangle(DT, &mut body, &FACES, RADII, mu, settings())
                .unwrap();
            assert_eq!(mesh.time(), row[2]);
            assert_eq!(hits.len() as f64, row[21], "friction {mu}, step {step}");
            assert_eq!(!hits.is_empty(), (2..=33).contains(&step));
            contacts += hits.len();
            let end = 22 + 13 * hits.len();
            assert_eq!(row.len(), end + 19);
            let mut impulse = Vec3::ZERO;
            for id in 0..3 {
                let node = mesh.node(id).unwrap();
                vector(3 + 6 * id, node.position, 1e-13);
                vector(6 + 6 * id, node.velocity, 1e-13);
                impulse += (node.velocity - free.node(id).unwrap().velocity) * node.mass;
            }
            let mut force = Vec3::ZERO;
            let mut torque = Vec3::ZERO;
            let mut incoming_torque = Vec3::ZERO;
            for (i, hit) in hits.iter().enumerate() {
                assert_eq!(hit.face, FACES[0]);
                let base = 22 + 13 * i;
                vector(base, hit.force, 2e-12);
                check(base + 3, hit.distance, 1e-13);
                vector(base + 4, hit.normal, 1e-13);
                vector(base + 7, hit.point_a, 1e-13);
                vector(base + 10, hit.point_b, 1e-13);
                let normal = hit.force.dot(hit.normal);
                assert!(normal >= 0.);
                assert_eq!(normal > 0., step <= 32);
                assert!((hit.force - hit.normal * normal).norm() <= mu * normal + 1e-12);
                // The solver uses the incoming center. GetContactTorque
                // uses the updated center and the same contact witness.
                force -= hit.force;
                torque -= (hit.point_a - body.position).cross(hit.force);
                incoming_torque -= (hit.point_a - incoming.position).cross(hit.force);
            }
            vector(end, force, 2e-12);
            vector(end + 3, torque, 2e-12);
            vector(end + 6, body.position, 1e-13);
            check(end + 9, body.rotation.w, 1e-13);
            vector(end + 10, body.rotation.vector(), 1e-13);
            vector(end + 13, body.velocity, 1e-13);
            vector(end + 16, body.angular_velocity, 1e-13);
            let dp = (body.velocity - incoming.velocity) * body.mass;
            let dl = (body.angular_velocity - incoming.angular_velocity) * 2.;
            let local = incoming.rotation.conjugate().rotate(incoming_torque);
            assert!((impulse + dp).norm() < 1e-13);
            assert!((dp - force * DT).norm() < 1e-13);
            assert!((dl - local * DT).norm() < 1e-13);
        }
        assert_eq!(contacts, if mu == 0. { 86 } else { 89 });
    }
    assert!(rows.next().is_none());
}

fn unchanged(mesh: &Mesh, before: &Mesh) {
    assert_eq!(mesh.time(), before.time());
    for id in 0..6 {
        let a = mesh.node(id).unwrap();
        let b = before.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}

#[test]
fn rejected_steps_preserve_both_participants() {
    let (mut mesh, mut body) = scene();
    body.velocity = Vec3::X * 0.25;
    let before = mesh.clone();
    let mut reject = |mut bad: RigidTriangle, faces: &[[usize; 3]], radii, mu, projection| {
        let original = bad;
        assert!(mesh
            .step_rigid_triangle(DT, &mut bad, faces, radii, mu, projection)
            .is_err());
        assert_eq!(bad, original);
        unchanged(&mesh, &before);
    };
    for bad in [
        RigidTriangle { mass: 0., ..body },
        RigidTriangle {
            mass: f64::INFINITY,
            ..body
        },
        RigidTriangle {
            inertia: Vec3::new(1., -1., 1.),
            ..body
        },
        RigidTriangle {
            rotation: Quat::new(0., 0., 0., 0.),
            ..body
        },
        RigidTriangle {
            angular_velocity: Vec3::new(0., f64::INFINITY, 0.),
            ..body
        },
        RigidTriangle {
            vertices: [Vec3::ZERO; 3],
            ..body
        },
    ] {
        reject(bad, &FACES, RADII, 0.5, settings());
    }
    reject(body, &[[0, 1, 6]], RADII, 0.5, settings());
    reject(body, &[[0, 1, 2], [2, 1, 0]], RADII, 0.5, settings());
    for radii in [[0.; 2], [0.25, -0.125], [f64::INFINITY, 0.]] {
        reject(body, &FACES, radii, 0.5, settings());
    }
    reject(body, &FACES, RADII, f64::NAN, settings());
    let mut warm = settings();
    warm.solver.warm_start = true;
    reject(body, &FACES, RADII, 0.5, warm);
}

#[test]
fn free_flight_applies_gravity_and_local_gyroscopic_acceleration() {
    let (mut mesh, mut body) = scene();
    mesh.gravity = Vec3::new(1., 0., -10.);
    body.position = -Vec3::Z * 2.;
    body.velocity = Vec3::new(0.25, -0.5, 0.125);
    body.rotation = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_3);
    body.inertia = Vec3::new(2., 3., 4.);
    body.angular_velocity = Vec3::new(1., -2., 3.);
    let incoming = body;
    let hits = mesh
        .step_rigid_triangle(DT, &mut body, &FACES, RADII, 0.5, settings())
        .unwrap();
    assert!(hits.is_empty());
    let velocity = incoming.velocity + mesh.gravity * DT;
    assert_eq!(body.velocity, velocity);
    assert_eq!(body.position, incoming.position + velocity * DT);
    // In principal axes, Iω=(2,-6,12) and ω × Iω=(-6,-6,-2).
    let spin = incoming.angular_velocity + Vec3::new(3., 2., 0.5) * DT;
    assert_eq!(body.angular_velocity, spin);
    let expected = incoming.rotation * Quat::from_axis_angle(spin, spin.norm() * DT);
    assert!((body.rotation.w - expected.w).abs() < 1e-14);
    assert!((body.rotation.vector() - expected.vector()).norm() < 1e-14);
    let node = mesh.node(0).unwrap();
    assert_eq!(node.velocity, (mesh.gravity + node.load / node.mass) * DT);
}

#[test]
fn a_collapsed_bar_rolls_back_the_moving_support() {
    let (mut mesh, mut body) = scene();
    // The three contacts are already active. The first tip moves all
    // the way to its anchor while the other two push the support away.
    body.position.z = 1. / 1024.;
    body.velocity = Vec3::X * 0.25;
    mesh.set_load(0, Vec3::Z * (2. / (DT * DT))).unwrap();
    let original = body;
    let before = mesh.clone();
    assert_eq!(
        mesh.step_rigid_triangle(DT, &mut body, &FACES, RADII, 0.5, settings())
            .unwrap_err(),
        Error::DegenerateBar
    );
    assert_eq!(body, original);
    unchanged(&mesh, &before);
}
