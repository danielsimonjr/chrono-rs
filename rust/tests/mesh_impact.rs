//! Predictive mesh contacts on live body poses and reference offsets.
use chrono_rs::{
    geometry::{CollisionMesh, RotationSweepError},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    surface::TriangleMesh,
};

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;

fn surface(points: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(points, faces).unwrap()).unwrap()
}

#[test]
fn simultaneous_spins_and_offset_origins_match_chrono_auxref() {
    let patch = surface(
        vec![
            Vec3::new(-0.5, -0.25, 0.125),
            Vec3::new(0.75, -0.25, 0.),
            Vec3::new(-0.5, 0.75, -0.25),
            Vec3::new(0.75, 0.75, 0.25),
        ],
        vec![[0, 1, 2], [1, 3, 2]],
    );
    let mut peak = [0_f64; 5];
    let mut hits = 0;
    let mut misses = 0;
    for (i, line) in include_str!("mesh-impact.csv").lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 75);
        assert_eq!(v[0], i as f64);
        let p = |k: usize| Vec3::new(v[k], v[k + 1], v[k + 2]);
        let pose = |k: usize| Frame::new(p(k), Quat::new(v[k + 3], v[k + 4], v[k + 5], v[k + 6]));
        let mut world = System::new(-9.81 * Z);
        world.set_spring_damper();
        // This test checks the analytic contact path, not the Bullet default.
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
        for k in [2, 24] {
            let mut body = Body::new(1., p(k + 2)).unwrap();
            body.fixed = v[k] != 0.;
            body.mesh_sweep_radius = v[k + 1];
            body.mesh = Some(patch.clone());
            body.orientation = pose(k + 2).rotation;
            body.velocity = p(k + 9);
            body.angular_velocity = p(k + 12);
            body.set_reference_to_com(pose(k + 15)).unwrap();
            body.collision_envelope = 0.25;
            world.add_body(body);
        }
        let saved = world.checkpoint().unwrap();
        for (a, b, sign) in [(0, 1, 1.), (1, 0, -1.)] {
            let hit = world
                .mesh_impact(a, b, v[1], 1e-10)
                .unwrap_or_else(|err| panic!("{i}: {err:?}"));
            let t = v[46];
            if t < 0. {
                misses += 1;
                assert_eq!(hit, None);
                continue;
            }
            hits += 1;
            let h = hit.unwrap();
            assert!(
                h.lower <= t + 1e-13 && t - 1e-13 <= h.upper,
                "trial {i}: {h:?} vs {t}"
            );
            assert!(0. <= h.lower && h.lower <= h.upper && h.upper <= v[1]);
            assert!(h.upper - h.lower <= 1e-10 * v[1]);
            assert_eq!(h.faces, [v[47 + a] as usize, v[47 + b] as usize]);
            peak[0] = peak[0].max((h.upper - t).abs());
            for (f, id) in h.frames.into_iter().zip([a, b]) {
                let expected = pose(49 + 7 * id);
                peak[1] = peak[1].max((f.position - expected.position).norm());
                for axis in [X, Y, Z] {
                    peak[1] = peak[1]
                        .max((f.rotation.rotate(axis) - expected.rotation.rotate(axis)).norm());
                }
            }
            let w = h.witness.unwrap();
            peak[2] = peak[2]
                .max((w.point_a - p(63 + 3 * a)).norm())
                .max((w.point_b - p(63 + 3 * b)).norm());
            peak[3] = peak[3].max((w.normal - sign * p(69)).norm());
            peak[4] = peak[4].max((w.relative_velocity - sign * p(72)).norm());
            assert!((w.normal.norm() - 1.).abs() < 1e-12);
            assert!((w.point_b - w.point_a - w.depth * w.normal).norm() < 1e-12);
            assert!(w.relative_velocity.dot(w.normal) < 0.);
        }
        assert_eq!(world.checkpoint().unwrap(), saved);
    }
    eprintln!("Hits {hits}, misses {misses}, peak errors {peak:?}");
    assert_eq!((hits, misses), (76, 20));
    for (error, limit) in peak.into_iter().zip([2.5e-11, 1e-9, 1e-9, 5e-9, 1e-8]) {
        assert!(error < limit);
    }
}

fn scene() -> System {
    let mut world = System::new(O);
    world.set_spring_damper();
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    for points in [[-X, X, Y - Z], [-Y, Y, X + Z]] {
        let mut body = Body::new(1., O).unwrap();
        body.mesh = Some(surface(points.to_vec(), vec![[0, 1, 2]]));
        body.mesh_sweep_radius = 0.125;
        world.add_body(body);
    }
    let base = world.body_mut(0).unwrap();
    base.fixed = true;
    base.velocity = 10. * X;
    base.angular_velocity = -3. * Z;
    let tip = world.body_mut(1).unwrap();
    tip.velocity = -8. * Z;
    tip.position = Z;
    world
}

#[test]
fn speed_caps_masks_and_fixed_motion_are_read_without_mutation() {
    let mut world = scene();
    let tip = world.body_mut(1).unwrap();
    tip.limit_speed = true;
    tip.max_linear_speed = 2.;
    tip.collision_envelope = 1.;
    let saved = world.checkpoint().unwrap();
    let hit = world.mesh_impact(0, 1, 0.5, 1e-9).unwrap().unwrap();
    assert_eq!(hit.lower, 0.375);
    assert_eq!(hit.upper, hit.lower);
    assert_eq!(hit.frames[0], Frame::IDENTITY);
    assert_eq!(hit.frames[1].position, 0.25 * Z);
    let w = hit.witness.unwrap();
    assert_eq!(w.normal, Z);
    assert_eq!(w.point_a, 0.125 * Z);
    assert_eq!(w.point_b, w.point_a);
    assert_eq!(w.relative_velocity, -2. * Z);
    assert_eq!(world.checkpoint().unwrap(), saved);
    assert_eq!(world.mesh_impact(0, 1, 0.25, 1e-9), Ok(None));
    assert!(world.set_collision_filter(0, 3, 0));
    assert_eq!(world.mesh_impact(0, 1, 0.5, 1e-9), Ok(None));
    assert!(world.set_collision_filter(0, 3, u16::MAX));
    assert!(world.set_collision_filter(1, 2, 1));
    assert_eq!(world.mesh_impact(0, 1, 0.5, 1e-9), Ok(None));
    assert!(world.set_collision_filter(1, 2, 1 << 3));
    assert!(world.mesh_impact(0, 1, 0.5, 1e-9).unwrap().is_some());
    for id in [0, 1] {
        assert!(world.set_collision_enabled(id, false));
        assert_eq!(world.mesh_impact(0, 1, 0.5, 1e-9), Ok(None));
        assert!(world.set_collision_enabled(id, true));
    }
    assert!(world.mesh_impact(0, 1, 0.5, 1e-9).unwrap().is_some());
    world.body_mut(1).unwrap().fixed = true;
    assert_eq!(world.mesh_impact(0, 1, 0.5, 1e-9), Ok(None));
}

#[test]
fn intersecting_cores_and_invalid_requests() {
    let mut world = scene();
    world.body_mut(1).unwrap().position = O;
    let hit = world.mesh_impact(0, 1, 1., 1e-9).unwrap().unwrap();
    assert_eq!(hit.upper, 0.);
    assert_eq!(hit.witness, None);
    let error = Err(RotationSweepError::InvalidInput);
    for (b, dt, tol) in [
        (0, 1., 1e-9),
        (2, 1., 1e-9),
        (1, 0., 1e-9),
        (1, f64::NAN, 1e-9),
        (1, 1., 0.),
    ] {
        assert_eq!(world.mesh_impact(0, b, dt, tol), error);
    }
    for i in 0..2 {
        world.body_mut(i).unwrap().mesh_sweep_radius = 0.;
    }
    assert_eq!(world.mesh_impact(0, 1, 1., 1e-9), error);
    world.body_mut(0).unwrap().mesh_sweep_radius = 0.1;
    world.body_mut(1).unwrap().mesh = None;
    assert_eq!(world.mesh_impact(0, 1, 1., 1e-9), error);
}

#[test]
fn stepping_to_a_rotating_reference_hit_preserves_discrete_response() {
    let mut world = System::new(O);
    world.set_spring_damper();
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    let mut floor = Body::new(1., O).unwrap();
    floor.mesh = Some(surface(
        vec![-4. * Y - 4. * Z, 4. * Y - 4. * Z, 4. * Z],
        vec![[0, 1, 2]],
    ));
    floor.mesh_sweep_radius = 0.0625;
    floor.fixed = true;
    world.add_body(floor);
    let mut blade = Body::new(1., 0.625 * X).unwrap();
    blade.mesh = Some(surface(
        vec![O, -0.5 * X + 0.25 * Z, -0.5 * X - 0.25 * Z],
        vec![[0, 1, 2]],
    ));
    blade.mesh_sweep_radius = 0.0625;
    blade
        .set_reference_to_com(Frame::new(X, Quat::IDENTITY))
        .unwrap();
    blade.angular_velocity = 4. * Z;
    blade.limit_speed = true;
    blade.max_angular_speed = 1.;
    world.add_body(blade);
    let hit = world.mesh_impact(0, 1, 4., 1e-10).unwrap().unwrap();
    let expected = (-0.5_f64).acos();
    assert!(hit.lower <= expected && expected <= hit.upper);
    let witness = hit.witness.unwrap();
    assert!((witness.point_a - (X * 0.0625 + Y * (0.75_f64).sqrt())).norm() < 1e-9);
    assert!((witness.relative_velocity - Vec3::new(-(0.75_f64).sqrt(), -0.5625, 0.)).norm() < 1e-9);
    assert!((witness.normal - X).norm() < 1e-10);
    world.step(hit.upper).unwrap();
    let body = world.body(1).unwrap();
    assert_eq!(body.position, hit.frames[1].position);
    assert!((body.orientation.rotate(X) - hit.frames[1].rotation.rotate(X)).norm() < 1e-12);
    assert!(world.contact_reports().is_empty());
    world.step(1e-4).unwrap();
    let reports = world.contact_reports().to_vec();
    assert!(!reports.is_empty());
    assert!(world.contact_load(1).unwrap().force.x > 0.);
    let saved = world.checkpoint().unwrap();
    assert_eq!(
        world.mesh_impact(0, 1, 1., 1e-9).unwrap().unwrap().upper,
        0.
    );
    assert_eq!(world.contact_reports(), reports);
    assert_eq!(world.checkpoint().unwrap(), saved);
}
