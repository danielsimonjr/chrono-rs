//! Mesh contact under changing world torques and full local inertia tensors.
//! Physical pose is read in REF, independently of the principal basis.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, MeshStepError, Nsc, System},
    surface::TriangleMesh,
};
const DT: f64 = 1. / 1024.;

fn scene(reverse: bool) -> (System, [usize; 2]) {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.0625,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 0.002,
        ..Nsc::default()
    })));
    for lower in [!reverse, reverse] {
        let mut b = if lower {
            Body::from_local_inertia(
                5.,
                Frame::IDENTITY,
                Vec3::new(1.5, 2., 2.25),
                Vec3::new(-0.125, 0.25, 0.0625),
            )
        } else {
            Body::from_local_inertia(
                3.,
                Frame::new(Vec3::new(-0.0625, 0., 0.0625 - DT), Quat::IDENTITY),
                Vec3::new(1.25, 1.5, 2.),
                Vec3::new(0.125, 0.0625, -0.125),
            )
        }
        .unwrap();
        // mesh-torque.sh uses no envelope.
        b.collision_envelope = 0.;
        let vertices = if lower {
            b.velocity = Vec3::new(-0.05, 0.1, 0.);
            b.angular_velocity = Vec3::new(-0.125, 0.25, -0.5);
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::new(0., 2., 0.),
            ]
        } else {
            b.velocity = Vec3::new(0.1, 0.02, -0.125);
            b.angular_velocity = Vec3::new(0.5, 1., 2.);
            vec![
                Vec3::new(0.0625, 0., 0.),
                Vec3::new(-0.2, 0.2, 0.25),
                Vec3::new(0.2, 0.2, 0.25),
            ]
        };
        b.mesh = Some(
            CollisionMesh::new(TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap()).unwrap(),
        );
        b.mesh_sweep_radius = 1. / 32.;
        world.add_body(b);
    }
    (world, if reverse { [0, 1] } else { [1, 0] })
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn apply(w: &mut System, [tip, plate]: [usize; 2], r: &[f64]) {
    for (id, sign, k) in [(tip, -1., 5), (plate, 1., 8)] {
        let b = w.body_mut(id).unwrap();
        b.apply_force(Vec3::Z * (sign * r[4]));
        b.apply_torque(Vec3::new(r[k], r[k + 1], r[k + 2]));
    }
}

fn compare(w: &System, [tip, plate]: [usize; 2], r: &[f64]) {
    let mut actual = vec![w.time(), w.contact_reports().len() as f64];
    for id in [tip, plate] {
        let b = w.body(id).unwrap();
        let f = b.reference_moving_frame();
        let q = f.frame.rotation;
        actual.extend(xyz(f.frame.position));
        actual.extend([q.w, q.x, q.y, q.z]);
        actual.extend(xyz(b.velocity));
        actual.extend(xyz(b.angular_velocity));
        let load = w.contact_load_at(id, b.position).unwrap();
        actual.extend(xyz(load.force));
        actual.extend(xyz(load.torque));
    }
    let [hit] = w.contact_reports() else {
        panic!("expected sustained contact")
    };
    let c = hit.hit.contact;
    let (n, p, q, f) = if hit.hit.a == plate {
        (c.normal, c.point_a, c.point_b, hit.force)
    } else {
        (-c.normal, c.point_b, c.point_a, -hit.force)
    };
    actual.push(c.depth);
    for v in [n, p, q, f] {
        actual.extend(xyz(v));
    }
    for (i, x) in actual.into_iter().enumerate() {
        let index = if i < 2 { i + 2 } else { i + 9 };
        let tolerance = match index {
            24..=29 | 43..=48 | 59..=61 => 1e-8,
            _ => 1e-11,
        };
        assert!(
            (x - r[index]).abs() < tolerance,
            "order {}, step {}, field {index}: {x} vs {}",
            r[0],
            r[1],
            r[index]
        );
    }
}

#[test]
fn changing_torques_match_chrono_and_substeps() {
    let mut rows = include_str!("mesh-torque.csv").lines();
    for reverse in [false, true] {
        let (mut w, ids) = scene(reverse);
        let mut group = w.clone();
        for block in 0..24 {
            let trace: [Vec<f64>; 4] = std::array::from_fn(|_| {
                rows.next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect()
            });
            apply(&mut group, ids, &trace[0]);
            if block == 11 {
                let saved = group.checkpoint().unwrap();
                let reports = group.contact_reports().to_vec();
                assert_eq!(
                    group.step_loaded_mesh_group(4. * DT, DT, 3),
                    Err(MeshStepError::BudgetExceeded)
                );
                assert_eq!(group.checkpoint().unwrap(), saved);
                assert_eq!(group.contact_reports(), reports);
            }
            let result = group.step_loaded_mesh_group(4. * DT, DT, 4).unwrap();
            assert_eq!((result.steps, result.impulses.len()), (4, 4));
            for (k, r) in trace.iter().enumerate() {
                assert_eq!(r.len(), 62);
                assert_eq!(&r[..2], &[f64::from(reverse), (block * 4 + k + 1) as f64]);
                assert_eq!(r[4..11], trace[0][4..11]);
                apply(&mut w, ids, r);
                w.step(DT).unwrap();
                compare(&w, ids, r);
                let j = &result.impulses[k];
                assert_eq!(j.bodies, [0, 1]);
                assert_eq!(j.time, k as f64 * DT);
                let on_tip = Vec3::new(r[59], r[60], r[61]);
                assert!((j.impulse - on_tip * if reverse { -DT } else { DT }).norm() < 1e-11);
            }
            assert_eq!(w.checkpoint(), group.checkpoint());
            if block == 11 {
                group = System::from_checkpoint(&group.checkpoint().unwrap()).unwrap();
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn from_rest_bounds_linear_and_rotational_acceleration() {
    for spin in [false, true] {
        let (mut w, [tip, plate]) = scene(false);
        let lower = w.body_mut(plate).unwrap();
        lower.fixed = true;
        let b = w.body_mut(tip).unwrap();
        b.position.z = 10.;
        b.velocity = Vec3::ZERO;
        b.angular_velocity = Vec3::ZERO;
        if spin {
            b.apply_torque(Vec3::Z * 600.);
        } else {
            b.apply_force(Vec3::X * 600.);
        }
        let before = w.checkpoint().unwrap();
        assert_eq!(
            w.step_loaded_mesh_group(0.02, 0.02, 1),
            Err(MeshStepError::BudgetExceeded)
        );
        assert_eq!(w.checkpoint().unwrap(), before);
        let result = w.step_loaded_mesh_group(0.02, 0.02, 128).unwrap();
        assert!(result.steps > 1 && result.impulses.is_empty());
        let b = w.body(tip).unwrap();
        if spin {
            assert!(b.angular_velocity.z > 5.);
        } else {
            assert!((b.velocity.x - 4.).abs() < 1e-13);
        }
    }
}

#[test]
fn signed_products_survive_a_rotated_reference() {
    let q = Quat::from_axis_angle(Vec3::X, 0.7);
    let pose = Frame::new(Vec3::X, q);
    let inertia = Vec3::new(1., 2., 3.);
    for off in [Vec3::new(3., 0., 0.), Vec3::new(0., f64::NAN, 0.)] {
        assert!(Body::from_local_inertia(1., pose, inertia, off).is_err());
    }
    let mut b =
        Body::from_local_inertia(1., pose, inertia, Vec3::new(-0.125, 0.25, 0.125)).unwrap();
    // The first column of I produces unit acceleration about REF x.
    b.apply_torque(q.rotate(Vec3::new(1., -0.125, 0.25)));
    let mut w = System::new(Vec3::ZERO);
    let id = w.add_body(b);
    w.step(DT).unwrap();
    assert!((w.body(id).unwrap().angular_velocity - Vec3::X * DT).norm() < 1e-16);
}

#[test]
fn gravity_and_persistent_accumulators_survive_a_macro_step() {
    let (mut world, [tip, plate]) = scene(false);
    world.gravity = -Vec3::Z;
    world.body_mut(plate).unwrap().fixed = true;
    let mut third = world.body(tip).unwrap().clone();
    third.position.z = 10.;
    third.velocity = Vec3::ZERO;
    third.angular_velocity = Vec3::ZERO;
    let slot = third.add_accumulator().unwrap();
    assert!(third.accumulate_force(slot, 3. * Vec3::Y, third.position, false));
    third.apply_force(6. * Vec3::X);
    let id = world.add_body(third);
    let run = world.step_loaded_mesh_group(4. * DT, DT, 4).unwrap();
    assert_eq!(run.steps, 4);
    assert!(run.impulses.iter().all(|j| j.bodies == [0, 1]));
    assert_eq!(
        world.body(id).unwrap().velocity,
        Vec3::new(8. * DT, 4. * DT, -4. * DT)
    );
    world.step_loaded_mesh_group(2. * DT, DT, 2).unwrap();
    assert_eq!(
        world.body(id).unwrap().velocity,
        Vec3::new(8. * DT, 6. * DT, -6. * DT)
    );
}

#[test]
fn speed_caps_cannot_hide_large_post_impact_steps() {
    let (mut w, [tip, plate]) = scene(false);
    assert!(w.set_nsc(Some(Nsc {
        recovery: 1.,
        max_recovery_speed: 16.,
        friction: 0.,
        restitution: 0.,
        ..Nsc::default()
    })));
    w.body_mut(plate).unwrap().fixed = true;
    let b = w.body_mut(tip).unwrap();
    b.velocity = Vec3::ZERO;
    b.angular_velocity = Vec3::ZERO;
    b.position.z = 0.01;
    b.apply_torque(0.001 * Vec3::X);
    b.limit_speed = true;
    b.max_linear_speed = 0.01;
    b.max_angular_speed = 0.1;
    let saved = w.checkpoint().unwrap();
    assert_eq!(
        w.step_loaded_mesh_group(0.01, 0.01, 1),
        Err(MeshStepError::TravelLimit)
    );
    assert_eq!(w.checkpoint().unwrap(), saved);
    assert!(w.step_loaded_mesh_group(0.01, 0.00025, 128).is_ok());
}
