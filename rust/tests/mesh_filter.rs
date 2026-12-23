use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

fn scene(reverse: bool) -> System {
    let mut world = System::new(Vec3::new(0., 0., -4.));
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.125,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 0.01,
        ..Nsc::default()
    })));
    assert!(world.set_max_penetration_recovery_speed(Some(0.01)));
    for id in 0..3 {
        let role = if reverse { 2 - id } else { id };
        let mut b = Body::new(2., Vec3::ZERO).unwrap();
        // mesh-filter.sh uses no envelope unless the case sets one.
        b.collision_envelope = 0.;
        b.fixed = role == 0;
        b.inertia = Vec3::new(1., 1., 1.);
        b.mesh_sweep_radius = 0.0625;
        let p = Vec3::new;
        let vertices = if role == 0 {
            vec![p(-4., -3., 0.), p(4., -3., 0.), p(0., 4., 0.)]
        } else {
            b.position = p(if role == 1 { -0.75 } else { 0.75 }, 0., 0.1171875);
            b.velocity = p(0., 0., if role == 1 { -0.5 } else { -0.75 });
            vec![p(0., -0.125, 0.), p(0., 0.125, 0.), p(0.25, 0., 0.25)]
        };
        b.mesh = CollisionMesh::new(TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap());
        world.add_body(b);
    }
    world
}

#[test]
fn persistent_edge_contacts_with_pair_and_point_vetoes() {
    replay(include_str!("mesh-filter.csv"), false);
    replay(include_str!("mesh-callback.csv"), true);
}

fn replay(rows: &str, edit: bool) {
    use std::sync::{
        atomic::{AtomicUsize, Ordering::Relaxed},
        Arc,
    };
    let mut peaks = [0_f64; 5];
    let mut totals = [0; 3];
    let mut world = System::default();
    for (index, line) in rows.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 37);
        let reverse = (index / 12) % 2 == 1;
        let mode = (index / 24 + (index % 12) / 3) % 4;
        assert_eq!(
            row[..4],
            [
                (index / 24) as f64,
                f64::from(reverse),
                (index % 12) as f64,
                mode as f64
            ]
        );
        if index % 12 == 0 {
            world = scene(reverse);
        }
        let role = move |id: usize| if reverse { 2 - id } else { id };
        let mut broad = 0;
        let mut narrow = 0;
        if edit {
            let pairs = Arc::new(AtomicUsize::new(0));
            let points = Arc::new(AtomicUsize::new(0));
            let counter = pairs.clone();
            world.register_broadphase_callback(Some(Arc::new(move |a, b| {
                counter.fetch_add(1, Relaxed);
                mode & 1 == 0 || role(a).max(role(b)) != 2
            })));
            let counter = points.clone();
            world.register_narrowphase_callback(Some(Arc::new(move |_, _, c| {
                counter.fetch_add(1, Relaxed);
                let upper = c.point_a.y + c.point_b.y > 0.;
                let shift = if upper { 0.03125 } else { -0.0625 };
                c.point_a.x += shift;
                c.point_b.x += shift;
                c.depth = -1. / 1048576.;
                mode & 2 == 0 || upper
            })));
            world.step(1. / 2048.).unwrap();
            broad = pairs.load(Relaxed);
            narrow = points.load(Relaxed);
        } else {
            world
                .step_filtered(
                    1. / 2048.,
                    |a, b| {
                        broad += 1;
                        mode & 1 == 0 || role(a).max(role(b)) != 2
                    },
                    |hit| {
                        narrow += 1;
                        mode & 2 == 0 || hit.contact.point_a.y + hit.contact.point_b.y > 0.
                    },
                )
                .unwrap();
        }
        for (k, count) in [broad, narrow, world.contact_reports().len()]
            .into_iter()
            .enumerate()
        {
            assert_eq!(count, row[4 + k] as usize, "step {index} callback {k}");
            totals[k] += count;
        }
        for (i, id) in [role(1), role(2)].into_iter().enumerate() {
            let b = world.body(id).unwrap();
            let wrench = world.contact_wrench(id).unwrap();
            let actual = [
                b.position,
                b.velocity,
                b.angular_velocity,
                wrench.force,
                wrench.torque,
            ];
            for (k, value) in actual.into_iter().enumerate() {
                let j = 7 + 15 * i + 3 * k;
                let delta = (value - Vec3::new(row[j], row[j + 1], row[j + 2])).norm();
                assert!(delta.is_finite());
                peaks[k] = peaks[k].max(delta);
            }
        }
    }
    assert_eq!(totals, [192, 288, 216]);
    println!("mesh filter errors {peaks:?}");
    for (peak, tol) in peaks.into_iter().zip([1e-13, 1e-11, 1e-11, 1e-7, 1e-7]) {
        assert!(peak < tol, "{peak}");
    }
}

#[test]
fn veto_changes_only_the_solver_and_reports() {
    let mut world = scene(false);
    assert_eq!(world.contacts().unwrap().len(), 4);
    world
        .step_filtered(1. / 2048., |_, _| false, |_| unreachable!())
        .unwrap();
    assert!(world.contact_reports().is_empty());
    assert_eq!(world.contact_wrench(1).unwrap().force, Vec3::ZERO);
    assert_eq!(world.body(1).unwrap().velocity.z, -0.5 - 4. / 2048.);
    assert_eq!(world.contacts().unwrap().len(), 4);
    world.step(1. / 2048.).unwrap();
    assert_eq!(world.contact_reports().len(), 4);
    let t = world.time();
    assert!(world
        .step_filtered(0., |_, _| unreachable!(), |_| unreachable!())
        .is_err());
    assert_eq!(world.time(), t);
    assert_eq!(world.contact_reports().len(), 4);
}

#[test]
fn callback_lifetime_and_invalid_geometry() {
    use std::sync::Arc;
    let mut world = scene(false);
    let dt = 1. / 2048.;
    world.register_broadphase_callback(Some(Arc::new(|_, _| false)));
    assert!(world.broadphase_callback().is_some());
    for _ in 0..2 {
        world.step(dt).unwrap();
        assert!(world.contact_reports().is_empty());
    }
    world.register_broadphase_callback(None);
    assert!(world.broadphase_callback().is_none());
    world.step(dt).unwrap();
    let before = world.contact_reports().to_vec();
    assert_eq!(before.len(), 4);
    let t = world.time();
    for kind in 0..4 {
        world.register_narrowphase_callback(Some(Arc::new(move |_, _, c| {
            match kind {
                0 => c.normal = Vec3::ZERO,
                1 => c.depth = f64::NAN,
                2 => c.effective_radius = -1.,
                _ => c.point_b.x = f64::INFINITY,
            }
            true
        })));
        assert!(world.narrowphase_callback().is_some());
        assert!(world.step(dt).is_err());
        assert_eq!(world.time(), t);
        assert_eq!(world.contact_reports(), before);
    }
    world.register_narrowphase_callback(None);
    assert!(world.narrowphase_callback().is_none());
    world.step(dt).unwrap();
}
