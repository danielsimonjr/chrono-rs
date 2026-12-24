// Reference data and column layout in src/tests/rust/mesh-slide-release.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, ContactLoad, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn scenario(nsc: bool, reverse: bool, sweep: f64) -> (System, usize, usize) {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    if nsc {
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(Some(Nsc {
            friction: 0.25,
            restitution: 0.,
            recovery: 1.,
            max_recovery_speed: 0.2,
            ..Nsc::default()
        })));
    } else {
        assert!(world.set_hertz(true));
    }
    let mut add = |fixed| {
        let points = if fixed {
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::new(0., 2., 0.),
            ]
        } else {
            vec![
                Vec3::new(0.0625, 0., 0.),
                Vec3::new(-0.2, 0.2, 0.25),
                Vec3::new(0.2, 0.2, 0.25),
            ]
        };
        let mut body = Body::new(if fixed { 1. } else { 3. }, Vec3::ZERO).unwrap();
        // mesh-slide-release.sh uses no envelope.
        body.collision_envelope = 0.;
        body.fixed = fixed;
        if !fixed {
            body.position.z = 2. * sweep - 1. / 1024.;
            body.velocity = Vec3::new(1.25, -0.25, -0.125);
        }
        let mesh = TriangleMesh::new(points, vec![[0, 1, 2]]).unwrap();
        body.mesh = Some(CollisionMesh::new(mesh).unwrap());
        body.mesh_sweep_radius = sweep;
        world.add_body(body)
    };
    let first = add(!reverse);
    let second = add(reverse);
    if reverse {
        (world, second, first)
    } else {
        (world, first, second)
    }
}

#[test]
fn compare_sliding_release_and_reactions() {
    let mut rows = include_str!("mesh-slide-release.csv").lines();
    for nsc in [false, true] {
        for reverse in [false, true] {
            for sweep in [1. / 64., 1. / 32.] {
                for dt in [1. / 512., 1. / 1024.] {
                    let (mut world, floor, tip) = scenario(nsc, reverse, sweep);
                    for step in 1..=8 {
                        if step == 5 {
                            world.body_mut(tip).unwrap().velocity.z = 1.;
                        }
                        let count = world.contacts().unwrap().len();
                        let velocity = world.body(tip).unwrap().velocity;
                        world.step(dt).unwrap();
                        let body = world.body(tip).unwrap();
                        let q = body.orientation;
                        let mut actual = vec![
                            f64::from(nsc),
                            f64::from(reverse),
                            sweep,
                            dt,
                            step as f64,
                            world.time(),
                            count as f64,
                        ];
                        let xyz = |p: Vec3| [p.x, p.y, p.z];
                        actual.extend(xyz(body.position));
                        actual.extend([q.w, q.x, q.y, q.z]);
                        actual.extend(xyz(body.velocity));
                        actual.extend(xyz(body.angular_velocity));
                        for id in [tip, floor] {
                            let load = world
                                .contact_load_at(id, world.body(id).unwrap().position)
                                .unwrap();
                            actual.extend(xyz(load.force));
                            actual.extend(xyz(load.torque));
                        }
                        let expected: Vec<f64> = rows
                            .next()
                            .unwrap()
                            .split(',')
                            .map(|s| s.parse().unwrap())
                            .collect();
                        assert_eq!(expected.len(), actual.len());
                        assert_eq!(actual[..7], expected[..7]);
                        for k in 7..actual.len() {
                            let tol = if k < 20 { 1e-12 } else { 1e-10 };
                            assert!(
                                (actual[k] - expected[k]).abs() < tol,
                                "case {:?}, field {k}: {} vs {}",
                                &actual[..5],
                                actual[k],
                                expected[k]
                            );
                        }
                        let impulse = dt * Vec3::new(expected[20], expected[21], expected[22]);
                        assert!((3. * (body.velocity - velocity) - impulse).norm() < 1e-12);
                    }
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn contact_moment_keeps_the_original_witness_after_edits_and_failed_steps() {
    let (mut world, _, tip) = scenario(false, false, 1. / 32.);
    let origin = world.body(tip).unwrap().position;
    let point = Vec3::new(-1., 2., 0.25);
    let zero = Some(ContactLoad::default());
    assert_eq!(world.contact_load_at(tip, point), zero);
    assert_eq!(world.contact_load_at(tip + 1, point), None);
    assert_eq!(
        world.contact_load_at(tip, Vec3::new(0., f64::NAN, 0.)),
        None
    );
    world.step(0.001).unwrap();
    let load = world.contact_load(tip).unwrap();
    let shifted = world.contact_load_at(tip, point).unwrap();
    assert_eq!(load.force, shifted.force);
    assert!(shifted.force.norm() > 1.);
    assert_eq!(
        shifted.torque,
        load.torque + (origin - point).cross(load.force)
    );
    assert_eq!(world.contact_load_at(tip, Vec3::X * f64::MAX), None);
    let copy = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    assert_eq!(copy.contact_load_at(tip, point), zero);
    world.body_mut(tip).unwrap().position = point;
    world.body_mut(tip).unwrap().velocity.x = f64::NAN;
    assert!(world.step(0.001).is_err());
    assert_eq!(world.contact_load_at(tip, point), Some(shifted));
    world.body_mut(tip).unwrap().velocity.x = 0.;
    world.step(0.001).unwrap();
    assert_eq!(world.contact_load_at(tip, point), zero);
}
