//! An intra-step tip contact can be missed even with a strict travel bound.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, MeshContactMode, MeshStepError, Nsc, System},
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;
const LOAD: Vec3 = Vec3::new(0.5, 0.25, -1.5);
const ARM: Vec3 = Vec3::new(0.25, -0.125, 0.125);

fn triangle(vertices: [Vec3; 3]) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(vertices.to_vec(), vec![[0, 1, 2]]).unwrap()).unwrap()
}

fn scene(reverse: bool, sign: f64, case: usize) -> System {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.0625,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 0.02,
        ..Nsc::default()
    })));
    let phase = if case == 2 { 0.8 } else { 0.625 };
    let drop = [4e-6, -4e-6, 1.25e-6][case];
    let pose = Frame::new(
        (0.1875 - drop) * Vec3::Z,
        Quat::from_axis_angle(Vec3::Y, -sign * phase * 32. * DT),
    );
    let mut tip = Body::from_local_inertia(
        3.,
        pose,
        Vec3::new(1.25, 1.5, 2.),
        Vec3::new(0.125, 0.0625, -0.125),
    )
    .unwrap();
    // mesh-grazing.sh uses no envelope.
    tip.collision_envelope = 0.;
    tip.angular_velocity = sign * 32. * Vec3::Y;
    tip.mesh = Some(triangle([
        -0.125 * Vec3::Z,
        Vec3::new(-0.09, 0.1, 0.075),
        Vec3::new(0.09, 0.1, 0.075),
    ]));
    tip.mesh_sweep_radius = 1. / 32.;
    let mut plate = Body::from_local_inertia(
        5.,
        Frame::IDENTITY,
        Vec3::new(1.5, 2., 2.25),
        Vec3::new(-0.125, 0.25, 0.0625),
    )
    .unwrap();
    // mesh-grazing.sh uses no envelope.
    plate.collision_envelope = 0.;
    plate.fixed = true;
    plate.mesh = Some(triangle([
        Vec3::new(-2., -2., 0.),
        Vec3::new(2., -2., 0.),
        2. * Vec3::Y,
    ]));
    plate.mesh_sweep_radius = 1. / 32.;
    for body in if reverse { [tip, plate] } else { [plate, tip] } {
        world.add_body(body);
    }
    world
}

fn vector(r: &[f64], i: usize) -> Vec3 {
    Vec3::new(r[i], r[i + 1], r[i + 2])
}
fn compare(w: &System, id: usize, r: &[f64]) {
    assert_eq!(w.time(), r[6]);
    assert_eq!(w.contact_reports().len(), r[7] as usize);
    let b = w.body(id).unwrap();
    let pose = b.reference_moving_frame().frame;
    let q = pose.rotation;
    assert!((pose.position - vector(r, 8)).norm() < 1e-12);
    assert!([q.w, q.x, q.y, q.z]
        .iter()
        .zip(&r[11..15])
        .all(|(x, y)| (x - y).abs() < 1e-12));
    assert!((b.velocity - vector(r, 15)).norm() < 1e-11);
    assert!((b.angular_velocity - vector(r, 18)).norm() < 1e-11);
    let load = w.contact_load(id).unwrap();
    assert!((load.force - vector(r, 21)).norm() < 1e-8);
    assert!((load.torque - vector(r, 24)).norm() < 1e-9);
    if let [hit] = w.contact_reports() {
        let c = hit.hit.contact;
        let (n, p, t) = if hit.hit.b == id {
            (c.normal, c.point_a, c.point_b)
        } else {
            (-c.normal, c.point_b, c.point_a)
        };
        assert!((c.depth - r[27]).abs() < 1e-12);
        assert!((n - vector(r, 28)).norm() < 1e-12);
        assert!((p - vector(r, 31)).norm() < 1e-12);
        assert!((t - vector(r, 34)).norm() < 1e-12);
    }
}

fn apply(w: &mut System, id: usize) {
    let b = w.body_mut(id).unwrap();
    b.apply_force_at(LOAD, b.position + ARM);
}

// Evaluate the discrete angular momentum balance in the supplied reference
// axes, independently of the principal-axis decomposition in the integrator.
fn inertia(q: Quat, w: Vec3) -> Vec3 {
    let Vec3 { x, y, z } = q.conjugate().rotate(w);
    q.rotate(Vec3::new(
        1.25 * x + 0.125 * y + 0.0625 * z,
        0.125 * x + 1.5 * y - 0.125 * z,
        0.0625 * x - 0.125 * y + 2. * z,
    ))
}

#[test]
fn coarse_miss_and_adaptive_contact_match_their_chrono_runs() {
    let mut rows = include_str!("mesh-grazing.csv").lines().map(|line| {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(r.len(), 37);
        r
    });
    for reverse in [false, true] {
        let tip = usize::from(!reverse);
        for sign in [1., -1.] {
            for (case, steps) in [(0, 2), (1, 1), (2, 3)] {
                let ordinary = scene(reverse, sign, case);
                let mut adaptive = ordinary.clone();
                apply(&mut adaptive, tip);
                let saved = adaptive.checkpoint().unwrap();
                if steps > 1 {
                    assert_eq!(
                        adaptive.step_loaded_mesh_group(DT, DT, steps - 1),
                        Err(MeshStepError::BudgetExceeded)
                    );
                    assert_eq!(saved, adaptive.checkpoint().unwrap());
                }
                let result = adaptive.step_loaded_mesh_group(DT, DT, steps).unwrap();
                assert_eq!(result.steps, steps);
                assert_eq!(result.impulses.len(), usize::from(steps > 1));
                for coarse in [true, false] {
                    let mut w = ordinary.clone();
                    for step in 1..=if coarse { 1 } else { steps } {
                        let r = rows.next().unwrap();
                        assert_eq!(
                            &r[..5],
                            &[
                                f64::from(reverse),
                                sign,
                                case as f64,
                                f64::from(coarse),
                                step as f64
                            ]
                        );
                        assert_eq!(r[7], f64::from(!coarse && steps > 1 && step == steps));
                        let h = r[5];
                        let before = w.body(tip).unwrap().reference_moving_frame();
                        apply(&mut w, tip);
                        w.step(h).unwrap();
                        compare(&w, tip, &r);
                        let after = w.body(tip).unwrap();
                        let omega = before.angular_velocity;
                        let q = before.frame.rotation;
                        let contact = vector(&r, 24);
                        let change = inertia(q, after.angular_velocity - omega);
                        let expected =
                            h * (ARM.cross(LOAD) + contact - omega.cross(inertia(q, omega)));
                        assert!((change - expected).norm() < 1e-11);
                        if r[7] > 0. {
                            let j = &result.impulses[0];
                            assert_eq!(j.bodies, [0, 1]);
                            assert_eq!(j.time, DT - h);
                            let applied = if reverse { -j.impulse } else { j.impulse };
                            assert!((applied - h * vector(&r, 21)).norm() < 1e-11);
                            let arm = vector(&r, 34) - before.frame.position;
                            assert!((arm.cross(applied) - h * contact).norm() < 1e-11);
                        }
                        if !coarse && step == steps {
                            compare(&adaptive, tip, &r);
                        }
                    }
                    if !coarse {
                        assert_eq!(adaptive.checkpoint().unwrap(), w.checkpoint().unwrap());
                    }
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn displacement_uses_applied_motion_and_excludes_filtered_pairs() {
    let mut w = scene(false, 1., 0);
    // The beginning-of-step angular velocity alone predicts a transient
    // hit. The actual downward load leaves the tip touching at the end.
    let tip = w.body_mut(1).unwrap();
    tip.limit_speed = true;
    tip.max_linear_speed = 0.;
    tip.max_angular_speed = 64.;
    tip.apply_force(-24. * Vec3::Z);
    let result = w.step_loaded_mesh_group(DT, DT, 1).unwrap();
    assert_eq!(result.steps, 1);
    assert!(result.impulses.is_empty());
    assert_eq!(w.body(1).unwrap().velocity, Vec3::ZERO);
    assert_eq!(w.contacts().unwrap().len(), 1);
    let mut w = scene(false, 1., 0);
    w.body_mut(1).unwrap().mask = 0;
    assert_eq!(w.step_loaded_mesh_group(DT, DT, 1).unwrap().steps, 1);
}

#[test]
fn translation_between_exposed_vertices_never_invents_an_impulse() {
    let mut w = scene(false, 1., 0);
    w.body_mut(0).unwrap().mesh = Some(triangle([
        Vec3::ZERO,
        Vec3::new(-0.1, -0.1, 0.),
        Vec3::new(0.1, -0.1, 0.),
    ]));
    let b = w.body_mut(1).unwrap();
    b.set_reference_to_world(Frame::new(Vec3::new(-0.003, 0.06248, 0.), Quat::IDENTITY))
        .unwrap();
    b.mesh = Some(triangle([
        Vec3::ZERO,
        Vec3::new(-0.1, 0.1, 0.),
        Vec3::new(0.1, 0.1, 0.),
    ]));
    b.angular_velocity = Vec3::ZERO;
    b.velocity = Vec3::X * (0.006 / DT);
    // Two-sided sweeps detect a crossing. The discrete connected mesh
    // solver has no vertex-vertex impulse for this coplanar configuration.
    let result = w.step_loaded_mesh_group(DT, DT, 2).unwrap();
    assert_eq!(result.steps, 2);
    assert!(result.impulses.is_empty());
}

#[test]
fn failed_rotation_search_keeps_pending_load_for_retry() {
    use chrono_rs::geometry::RotationSweepError;
    let mut w = scene(false, 1., 0);
    let mut tip = Body::new(3., 2. * Vec3::Z).unwrap();
    // mesh-grazing.sh uses no envelope unless the case sets one.
    tip.collision_envelope = 0.;
    tip.mesh = Some(triangle([Vec3::ZERO, -1e-7 * Vec3::X, 1e-7 * Vec3::Y]));
    tip.mesh_sweep_radius = 1. / 32.;
    // The linear travel limit does not restrict a tiny surface enough
    // to respect the sweep's separate 1024-turn angle cap.
    tip.angular_velocity = (1025. * std::f64::consts::TAU / DT) * Vec3::Z;
    *w.body_mut(1).unwrap() = tip;
    apply(&mut w, 1);
    let before = w.checkpoint().unwrap();
    assert_eq!(
        w.step_loaded_mesh_group(DT, DT, 4),
        Err(MeshStepError::Prediction(RotationSweepError::InvalidInput))
    );
    assert_eq!(w.checkpoint().unwrap(), before);
    let result = w.step_loaded_mesh_group(DT, DT / 2., 2).unwrap();
    assert_eq!(result.steps, 2);
    assert!((w.body(1).unwrap().velocity - DT * LOAD / 3.).norm() < 1e-15);
}
