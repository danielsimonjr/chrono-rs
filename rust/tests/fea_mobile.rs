//! A rigid support and three suspended nodes. Reference from
//! src/tests/rust/fea-bullet-rigid.sh.
use chrono_rs::{
    fea::{Error, Mesh, Projection, RigidContact, RigidHistory, RigidMesh, RigidTriangle},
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

fn step_enveloped(
    mesh: &mut Mesh,
    body: &mut RigidTriangle,
    envelopes: [f64; 2],
    mu: f64,
) -> Result<Vec<RigidContact>, Error> {
    mesh.step_rigid_triangle_with_envelopes(DT, body, &FACES, RADII, envelopes, mu, settings())
}

fn compound(body: RigidTriangle) -> RigidMesh {
    RigidMesh {
        vertices: vec![
            Vec3::new(-1., -1., 0.),
            Vec3::new(1.125, -1., 0.),
            Vec3::new(-1., 1.125, 0.),
            Vec3::new(1.125, 1.125, 0.),
        ],
        faces: vec![[0, 1, 2], [1, 3, 2]],
        ..body.into()
    }
}

fn step_mesh(mesh: &mut Mesh, floor: &mut RigidMesh, mu: f64) -> Result<Vec<RigidContact>, Error> {
    mesh.step_rigid_mesh(DT, floor, &FACES, RADII, ENVELOPES, mu, 0., 0.1, settings())
}

fn step_tracked(
    mesh: &mut Mesh,
    floor: &mut RigidMesh,
    mu: f64,
    history: &mut RigidHistory,
) -> Result<Vec<RigidContact>, Error> {
    mesh.step_rigid_mesh_tracked(
        DT,
        floor,
        &FACES,
        RADII,
        ENVELOPES,
        mu,
        0.,
        0.1,
        settings(),
        history,
    )
}

fn impact(
    mesh: &mut Mesh,
    body: &mut RigidTriangle,
    mu: f64,
    restitution: f64,
    threshold: f64,
) -> Result<Vec<RigidContact>, Error> {
    mesh.step_rigid_triangle_impact(
        DT,
        body,
        &FACES,
        RADII,
        ENVELOPES,
        mu,
        restitution,
        threshold,
        settings(),
    )
}

enum Case {
    Base,
    Envelope,
    Bounce,
    Compound,
    Tracked,
}

#[test]
fn moving_support_matches_chrono_contacts_motion_and_reactions() {
    replay(include_str!("fea-bullet-mobile.csv"), Case::Base);
}

#[test]
fn moving_support_with_unequal_envelopes_matches_chrono() {
    replay(
        include_str!("fea-bullet-mobile-envelope.csv"),
        Case::Envelope,
    );
}

#[test]
fn repeated_impacts_within_the_envelope_match_chrono() {
    replay(include_str!("fea-bullet-mobile-bounce.csv"), Case::Bounce);
}

#[test]
fn connected_rigid_faces_match_chrono_contact_and_solver_order() {
    replay(
        include_str!("fea-bullet-mobile-compound.csv"),
        Case::Compound,
    );
}

#[test]
fn tracked_rigid_faces_match_chrono_retained_contacts_through_release() {
    replay(
        include_str!("fea-bullet-mobile-compound.csv"),
        Case::Tracked,
    );
}

fn release(mesh: &mut Mesh) {
    for id in 0..3 {
        mesh.set_load(id, Vec3::Z * 8.).unwrap();
    }
}

fn replay(csv: &str, case: Case) {
    let mut rows = csv.lines();
    let connected = matches!(case, Case::Compound | Case::Tracked);
    for mu in [0., 0.5] {
        let (mut mesh, mut triangle) = scene();
        let mut body = if connected {
            compound(triangle)
        } else {
            triangle.into()
        };
        let mut history = RigidHistory::default();
        let mut contacts = 0;
        let mut loaded = 0;
        let mut separated = 0;
        let mut touching = 0;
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
                release(&mut mesh);
            }
            let incoming = body.clone();
            let mut free = mesh.clone();
            free.step(DT).unwrap();
            let hits = match case {
                Case::Base => {
                    mesh.step_rigid_triangle(DT, &mut triangle, &FACES, RADII, mu, settings())
                }
                Case::Envelope => step_enveloped(&mut mesh, &mut triangle, ENVELOPES, mu),
                Case::Bounce => impact(&mut mesh, &mut triangle, mu, 0.5, 1. / 256.),
                Case::Compound => step_mesh(&mut mesh, &mut body, mu),
                Case::Tracked => step_tracked(&mut mesh, &mut body, mu, &mut history),
            }
            .unwrap();
            if !connected {
                body = triangle.into();
            }
            assert_eq!(mesh.time(), row[2]);
            let reported = row[21] as usize;
            assert_eq!(row[21], reported as f64);
            let end = 22 + 13 * reported;
            assert_eq!(row.len(), end + 19);
            if connected && step > 43 {
                // Bullet retains unloaded child manifolds after the faces
                // leave the envelope. The stateless query drops them, while
                // both trajectories and both resultant loads still agree.
                assert_eq!(
                    reported,
                    match step {
                        44 => 3,
                        45..=48 => 1,
                        _ => 0,
                    }
                );
                for record in row[22..end].as_chunks::<13>().0 {
                    assert_eq!(record[..3], [0.; 3]);
                    assert!(record[3] > ENVELOPES[0] + ENVELOPES[1]);
                }
            }
            if matches!(case, Case::Compound) && step > 43 {
                assert!(hits.is_empty());
            } else {
                assert_eq!(hits.len(), reported, "friction {mu}, step {step}");
            }
            if matches!(case, Case::Base) {
                assert_eq!(!hits.is_empty(), (2..=33).contains(&step));
            } else if !connected || step <= 43 {
                assert_eq!(hits.len(), if step <= 43 { 3 } else { 0 });
            }
            contacts += hits.len();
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
                if connected {
                    // In the incoming body frame the seam is x+y=1/8.
                    let p = incoming
                        .rotation
                        .conjugate()
                        .rotate(hit.point_a - incoming.position);
                    assert_eq!(hit.rigid_face, usize::from(p.x + p.y > 0.125));
                    assert_eq!(hit.rigid_face, if step <= 44 { [1, 1, 0][i] } else { 0 });
                } else {
                    assert_eq!(hit.rigid_face, 0);
                }
                let base = 22 + 13 * i;
                vector(base, hit.force, 2e-12);
                check(base + 3, hit.distance, 1e-13);
                assert_eq!(
                    hit.distance.partial_cmp(&0.),
                    row[base + 3].partial_cmp(&0.)
                );
                separated += usize::from(hit.distance > 0.);
                touching += usize::from(hit.distance == 0.);
                vector(base + 4, hit.normal, 1e-13);
                vector(base + 7, hit.point_a, 1e-13);
                vector(base + 10, hit.point_b, 1e-13);
                let normal = hit.force.dot(hit.normal);
                assert!(normal >= 0.);
                if matches!(case, Case::Bounce) {
                    assert_eq!(hit.distance > 0., step > 1);
                    assert_eq!(normal > 0., row[base..base + 3].iter().any(|&v| v != 0.));
                    if step == 1 {
                        // Initial witnesses lie directly below each tip. Four
                        // solver sweeps bring the relative speed close to 1/64.
                        let floor_speed = body.velocity + body.angular_velocity.cross(hit.point_a);
                        let relative = mesh.node(i).unwrap().velocity - floor_speed;
                        assert!((relative.dot(hit.normal) - 1. / 64.).abs() < 1e-5);
                    }
                } else {
                    assert_eq!(normal > 0., step <= 32);
                }
                loaded += usize::from(normal > 0.);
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
        match case {
            Case::Base => assert_eq!(contacts, if mu == 0. { 86 } else { 89 }),
            Case::Envelope => assert_eq!(
                (separated, touching),
                if mu == 0. { (112, 6) } else { (85, 7) }
            ),
            Case::Bounce => {
                assert_eq!((separated, touching), (126, 3));
                assert_eq!(loaded, if mu == 0. { 54 } else { 59 });
            }
            Case::Compound => assert_eq!((contacts, loaded), (129, 96)),
            Case::Tracked => assert_eq!((contacts, loaded), (136, 96)),
        }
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

// The next frame has three retained witnesses, all beyond the envelope.
fn after_separation() -> (Mesh, RigidMesh, RigidHistory) {
    let (mut mesh, triangle) = scene();
    let mut floor = compound(triangle);
    let mut history = RigidHistory::default();
    for step in 1..=43 {
        if step == 33 {
            release(&mut mesh);
        }
        step_tracked(&mut mesh, &mut floor, 0.5, &mut history).unwrap();
    }
    (mesh, floor, history)
}

#[test]
fn clearing_or_rebinding_discards_retained_witnesses() {
    let (mesh, floor, history) = after_separation();
    let trial =
        |mut body: RigidMesh, faces: [[usize; 3]; 1], radii, envelopes, mut cache: RigidHistory| {
            mesh.clone()
                .step_rigid_mesh_tracked(
                    DT,
                    &mut body,
                    &faces,
                    radii,
                    envelopes,
                    0.5,
                    0.,
                    0.1,
                    settings(),
                    &mut cache,
                )
                .unwrap()
        };
    let normal = |body, cache| trial(body, FACES, RADII, ENVELOPES, cache);
    assert_eq!(normal(floor.clone(), history.clone()).len(), 3);
    let mut cleared = history.clone();
    cleared.clear();
    assert!(normal(floor.clone(), cleared).is_empty());
    // Keep the combined range identical while redistributing either
    // the search margins or the physical sweep radii.
    for (radii, envelopes) in [
        (RADII, [ENVELOPES[1], ENVELOPES[0]]),
        ([RADII[1], RADII[0]], ENVELOPES),
    ] {
        assert!(trial(floor.clone(), FACES, radii, envelopes, history.clone()).is_empty());
    }
    let mut edited = floor.clone();
    edited.vertices[3].x += 1. / 1024.;
    assert!(normal(edited, history.clone()).is_empty());
    assert!(trial(
        floor.clone(),
        [[1, 2, 0]],
        RADII,
        ENVELOPES,
        history.clone()
    )
    .is_empty());
    let mut reordered = floor;
    reordered.faces.swap(0, 1);
    assert!(normal(reordered, history).is_empty());
}

#[test]
fn a_failed_step_cannot_evict_existing_manifolds() {
    let (mut mesh, mut floor, mut history) = after_separation();
    let mut reference = history.clone();
    // Translating the support removes all cached contacts. Collapse a
    // bar on the trial step to force rejection after collision detection.
    let (mut trial, triangle) = scene();
    let mut far = compound(triangle);
    far.position.z = -2.;
    trial.set_load(0, Vec3::Z * (2. / (DT * DT))).unwrap();
    let before = trial.clone();
    let original = far.clone();
    assert_eq!(
        step_tracked(&mut trial, &mut far, 0.5, &mut history),
        Err(Error::DegenerateBar)
    );
    unchanged(&trial, &before);
    assert_eq!(far, original);
    let expected =
        step_tracked(&mut mesh.clone(), &mut floor.clone(), 0.5, &mut reference).unwrap();
    assert_eq!(expected.len(), 3);
    assert_eq!(
        step_tracked(&mut mesh, &mut floor, 0.5, &mut history).unwrap(),
        expected
    );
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
fn invalid_rigid_faces_preserve_both_participants() {
    let (mut mesh, body) = scene();
    let before = mesh.clone();
    for faces in [
        vec![],
        vec![[0, 1, 2], [1, 4, 2]],
        vec![[0, 1, 2], [1, 3, 3]],
        vec![[0, 1, 2], [2, 1, 0]],
    ] {
        let mut floor = compound(body);
        floor.faces = faces;
        floor.velocity = Vec3::Z;
        let original = floor.clone();
        assert_eq!(
            step_mesh(&mut mesh, &mut floor, 0.5),
            Err(Error::InvalidProjection)
        );
        assert_eq!(floor, original);
        unchanged(&mesh, &before);
    }
}

#[test]
fn envelope_cutoff_leaves_the_physical_contact_points_unchanged() {
    let (mesh, mut body) = scene();
    let gap = 1. / 256.;
    body.position.z = -gap;
    let trial = |envelopes| {
        let mut floor = body;
        step_enveloped(&mut mesh.clone(), &mut floor, envelopes, 0.).unwrap()
    };
    assert!(trial([gap / 2.; 2]).is_empty());
    let hits = trial(ENVELOPES);
    assert_eq!(hits.len(), 3);
    for (id, hit) in hits.iter().enumerate() {
        let upper = mesh.node(id).unwrap().position - Vec3::Z * RADII[1];
        assert_eq!(hit.distance, gap);
        assert_eq!(hit.normal, Vec3::Z);
        assert_eq!(hit.point_a, upper - Vec3::Z * gap);
        assert_eq!(hit.point_b, upper);
        assert_eq!(hit.force, Vec3::ZERO);
    }
}

#[test]
fn invalid_envelopes_preserve_both_participants() {
    let (mut mesh, mut body) = scene();
    body.velocity = Vec3::Z;
    let original = body;
    let before = mesh.clone();
    for bad in [-0.01, f64::NAN, f64::INFINITY, f64::MAX] {
        for envelopes in [[bad, 0.], [0., bad]] {
            assert_eq!(
                step_enveloped(&mut mesh, &mut body, envelopes, 0.5),
                Err(Error::InvalidProjection)
            );
            assert_eq!(body, original);
            unchanged(&mesh, &before);
        }
    }
}

#[test]
fn rebound_requires_strict_speed_and_distance_thresholds() {
    let (mut mesh, mut body) = scene();
    // After the free step, the tips move down at 1/256 m/s and the floor
    // moves up at that speed. Restitution 1/2 predicts 1/256 m/s rebound.
    let threshold: f64 = 1. / 256.;
    body.velocity = Vec3::Z * threshold;
    for id in 0..3 {
        mesh.set_load(id, -Vec3::Z).unwrap();
    }
    let trial = |gap: f64, restitution, minimum| {
        let mut floor = body;
        floor.position.z = -gap;
        let hits = impact(&mut mesh.clone(), &mut floor, 0., restitution, minimum).unwrap();
        assert_eq!(hits.len(), 3);
        assert!(hits.iter().all(|h| h.distance == gap));
        hits.into_iter().map(|h| h.force.z).sum::<f64>()
    };
    let settled = trial(0., 0., 0.);
    assert!(settled > 0.);
    assert_eq!(trial(0., 0.5, threshold), settled);
    let bouncing = trial(0., 0.5, threshold.next_down());
    assert!((bouncing - 1.5 * settled).abs() < 1e-13);
    let travel = threshold * DT;
    assert_eq!(trial(travel, 0.5, 0.), trial(travel, 0., 0.));
    assert_eq!(trial(travel / 2., 0.5, 0.), bouncing);
}

#[test]
fn invalid_impact_parameters_preserve_both_participants() {
    let (mut mesh, mut body) = scene();
    body.velocity = Vec3::Z;
    let original = body;
    let before = mesh.clone();
    let mut reject = |coefficient, threshold| {
        assert_eq!(
            impact(&mut mesh, &mut body, 0.5, coefficient, threshold),
            Err(Error::InvalidProjection)
        );
        assert_eq!(body, original);
        unchanged(&mesh, &before);
    };
    for bad in [-0.01, f64::NAN, f64::INFINITY] {
        reject(bad, 0.);
        reject(0.5, bad);
    }
    reject(1.01, 0.);
}

#[test]
fn free_flight_applies_gravity_and_local_gyroscopic_acceleration() {
    let (mut mesh, mut body) = scene();
    mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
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
    let mut floor = compound(body);
    let original = floor.clone();
    assert_eq!(
        step_mesh(&mut mesh, &mut floor, 0.5),
        Err(Error::DegenerateBar)
    );
    assert_eq!(floor, original);
    unchanged(&mesh, &before);
}
