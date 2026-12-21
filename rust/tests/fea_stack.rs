//! Rigid contact and deformable contact in the same projected step.
//! Reference from src/tests/rust/fea-bullet-stack.sh.
use chrono_rs::{
    fea::{
        Error, Mesh, Projection, RigidMesh, RigidTriangleHistory, StackContacts, SurfaceMaterial,
    },
    math::{Quat, Vec3},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const FACES: [[usize; 3]; 1] = [[0, 1, 2]];
const RADII: [f64; 2] = [3. / 32., 1. / 32.];
const ENVELOPES: [f64; 2] = [1. / 64., 1. / 128.];

fn scene() -> (Mesh, [RigidMesh; 2]) {
    let support = |scale: f64, z, mass, moment| RigidMesh {
        vertices: vec![
            Vec3::new(-1., -1., 0.) * scale,
            Vec3::new(2., -1., 0.) * scale,
            Vec3::new(-1., 2., 0.) * scale,
        ],
        faces: vec![[0, 1, 2]],
        mass,
        inertia: Vec3::new(moment, moment, moment),
        position: Vec3::Z * z,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    };
    let mut mesh = Mesh::new(Vec3::ZERO);
    let tips = [
        Vec3::new(0., 0., 0.125),
        Vec3::new(0.25, 0., 0.125),
        Vec3::new(0., 0.25, 0.125),
    ];
    for point in tips {
        mesh.add_node(point, false).unwrap();
    }
    for (id, point) in tips.into_iter().enumerate() {
        let fixed = mesh.add_node(point + Vec3::Z, true).unwrap();
        mesh.add_bar(id, fixed, 0.25, 16., 400., 1. / 64.).unwrap();
        mesh.set_load(id, Vec3::new(1., 0., -8.)).unwrap();
    }
    (
        mesh,
        [support(2., -3. / 16., 8., 2.), support(1., 0., 12., 4.)],
    )
}

fn materials(friction: f64) -> [SurfaceMaterial; 3] {
    [SurfaceMaterial {
        friction,
        restitution: 0.,
    }; 3]
}

fn advance(
    mesh: &mut Mesh,
    bodies: &mut [RigidMesh],
    materials: &[SurfaceMaterial],
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    mesh.step_rigid_stack(
        DT,
        bodies,
        &FACES,
        RADII,
        ENVELOPES,
        materials,
        1. / 256.,
        Projection {
            stabilization: 0.75,
            max_recovery_speed: 1. / 256.,
            solver: ChronoPsor {
                max_iterations: 4,
                ..ChronoPsor::default()
            },
        },
        history,
    )
}

#[test]
fn support_stack_matches_chrono_motion_order_and_reactions() {
    let mut rows = include_str!("fea-bullet-stack.csv").lines();
    for mu in [0., 0.5] {
        let (mut mesh, mut bodies) = scene();
        let mut history = RigidTriangleHistory::default();
        let mut contacts = [0; 3];
        let mut loaded = [0; 3];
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
            let result = advance(&mut mesh, &mut bodies, &materials(mu), &mut history).unwrap();
            assert_eq!(mesh.time(), row[2]);
            assert!(result.surface.internal.is_empty());
            assert_eq!(result.pairs.len(), 3);
            assert_eq!(result.surface.rigid.len(), if step <= 44 { 3 } else { 0 });
            let count = result.pairs.len() + result.surface.rigid.len();
            assert_eq!(count as f64, row[21], "friction {mu}, step {step}");
            let end = 22 + 14 * count;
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
            // The velocity solve uses the incoming COM. Chrono reports
            // torque about the updated COM at the same witness.
            let mut apply = |id: usize, point: Vec3, load: Vec3| {
                force[id] += load;
                torque[id] += (point - bodies[id].position).cross(load);
                incoming_torque[id] += (point - incoming[id].position).cross(load);
            };
            let mut pair = result.pairs.into_iter();
            let mut surface = result.surface.rigid.into_iter();
            let mut tip_force = Vec3::ZERO;
            for i in 0..count {
                let base = 22 + 14 * i;
                // ChContactContainerNSC reports all rigid pairs first,
                // followed by the upper support against the free nodes.
                let (id, load, gap, normal, a, b) = if i < 3 {
                    let hit = pair.next().unwrap();
                    assert_eq!(hit.bodies, [0, 1]);
                    assert_eq!(hit.faces, [0, 0]);
                    apply(0, hit.point_a, -hit.force);
                    apply(1, hit.point_b, hit.force);
                    (
                        2,
                        hit.force,
                        hit.distance,
                        hit.normal,
                        hit.point_a,
                        hit.point_b,
                    )
                } else {
                    let (id, hit) = surface.next().unwrap();
                    assert_eq!(id, 1);
                    assert_eq!((hit.rigid_face, hit.face), (0, FACES[0]));
                    apply(id, hit.point_a, -hit.force);
                    tip_force += hit.force;
                    (
                        id,
                        hit.force,
                        hit.distance,
                        hit.normal,
                        hit.point_a,
                        hit.point_b,
                    )
                };
                assert_eq!(id as f64, row[base], "friction {mu}, step {step}, hit {i}");
                vector(base + 1, load, 2e-12);
                check(base + 4, gap, 1e-13);
                vector(base + 5, normal, 1e-13);
                vector(base + 8, a, 1e-13);
                vector(base + 11, b, 1e-13);
                let n = load.dot(normal);
                assert!(n >= 0.);
                assert_eq!(n > 0., row[base + 1..base + 4].iter().any(|&v| v != 0.));
                assert!((load - normal * n).norm() <= mu * n + 1e-12);
                contacts[id] += 1;
                loaded[id] += usize::from(n > 0.);
            }
            assert!((impulse - tip_force * DT).norm() < 1e-13);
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
        assert_eq!(contacts, [0, 132, 192]);
        assert_eq!(loaded, [0, 96, if mu == 0. { 160 } else { 102 }]);
    }
    assert!(rows.next().is_none());
}

fn assert_same_mesh(actual: &Mesh, expected: &Mesh) {
    assert_eq!(actual.time(), expected.time());
    for id in 0..6 {
        let a = actual.node(id).unwrap();
        let b = expected.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}

#[test]
fn invalid_stack_inputs_preserve_every_participant() {
    let (mut mesh, mut bodies) = scene();
    bodies[0].velocity = Vec3::X;
    let initial = mesh.clone();
    let mut history = RigidTriangleHistory::default();
    let mut reject = |mut trial: Vec<RigidMesh>, laws: &[SurfaceMaterial]| {
        let before = trial.clone();
        assert!(matches!(
            advance(&mut mesh, &mut trial, laws, &mut history),
            Err(Error::InvalidProjection)
        ));
        assert_eq!(trial, before);
        assert_same_mesh(&mesh, &initial);
    };
    let laws = materials(0.5);
    reject(vec![bodies[0].clone()], &laws[..2]);
    let mut extra = bodies.to_vec();
    extra.push(bodies[1].clone());
    reject(extra, &[laws[0]; 4]);
    reject(bodies.to_vec(), &laws[..2]);
    reject(bodies.to_vec(), &[laws[0]; 4]);
    for i in 0..3 {
        let mut invalid = laws;
        invalid[i].friction = f64::NAN;
        reject(bodies.to_vec(), &invalid);
        let mut invalid = laws;
        invalid[i].restitution = 1.01;
        reject(bodies.to_vec(), &invalid);
    }
    for i in 0..2 {
        let mut invalid = bodies.to_vec();
        invalid[i].inertia.y = 0.;
        reject(invalid, &laws);
        let mut compound = bodies.to_vec();
        compound[i].vertices.push(Vec3::new(4., 4., 0.));
        compound[i].faces.push([1, 3, 2]);
        reject(compound, &laws);
    }
}

#[test]
fn failed_projection_rolls_back_motion_and_the_next_solve() {
    let (mut mesh, mut bodies) = scene();
    let mut history = RigidTriangleHistory::default();
    let laws = materials(0.5);
    advance(&mut mesh, &mut bodies, &laws, &mut history).unwrap();
    let mut reference = history.clone();
    // Evict the support pair in the trial collision pass, then make
    // the first bar collapse as positions are integrated.
    let (mut trial, mut far) = scene();
    far[0].position.z = -4.;
    far[1].position.z = -2.;
    far[1].velocity.x = 0.25;
    trial.set_load(0, Vec3::Z * (2. / (DT * DT))).unwrap();
    let before = trial.clone();
    let original = far.clone();
    assert!(matches!(
        advance(&mut trial, &mut far, &laws, &mut history),
        Err(Error::DegenerateBar)
    ));
    assert_same_mesh(&trial, &before);
    assert_eq!(far, original);
    let mut expected_mesh = mesh.clone();
    let mut expected_bodies = bodies.clone();
    let expected = advance(
        &mut expected_mesh,
        &mut expected_bodies,
        &laws,
        &mut reference,
    )
    .unwrap();
    let actual = advance(&mut mesh, &mut bodies, &laws, &mut history).unwrap();
    assert_eq!(actual, expected);
    assert_eq!(bodies, expected_bodies);
    assert_same_mesh(&mesh, &expected_mesh);
}
