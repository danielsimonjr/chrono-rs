//! Compare automatic splitting with an independently scheduled ChSystemNSC.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, MeshStepError, Nsc, System},
    surface::TriangleMesh,
};

const DT: f64 = 0.125;
const H: f64 = 1. / 1024.;
const Z: Vec3 = Vec3::Z;

fn scene(z: f64, spin: bool, reverse: bool) -> System {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.,
        restitution: 0.5,
        recovery: 1.,
        max_recovery_speed: 0.,
        ..Nsc::default()
    })));
    for plate in [!reverse, reverse] {
        let mut body = Body::new(2., Vec3::ZERO).unwrap();
        // mesh-response.sh uses no envelope unless the case sets one.
        body.collision_envelope = 0.;
        body.inertia = Vec3::new(2., 2., 2.);
        body.mesh_sweep_radius = 1. / 16.;
        let vertices = if plate {
            body.velocity = Z;
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::new(0., 2., 0.),
            ]
        } else {
            body.velocity = -3. * Z;
            body.position = z * Z;
            if spin {
                body.angular_velocity = 2. * Z;
            }
            vec![
                Vec3::new(if spin { 0.25 } else { 0. }, 0., 0.),
                Vec3::new(-0.25, 0.25, 0.25),
                Vec3::new(0.25, 0.25, 0.25),
            ]
        };
        body.mesh = CollisionMesh::new(TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap());
        world.add_body(body);
    }
    world
}

fn invariants(world: &System) -> (f64, Vec3, Vec3) {
    // Equal masses 2 and isotropic inertias 2.
    let mut e = 0.;
    let mut p = Vec3::ZERO;
    let mut l = Vec3::ZERO;
    for b in world.bodies() {
        e += b.velocity.norm_squared() + b.angular_velocity.norm_squared();
        p += 2. * b.velocity;
        l += 2. * (b.position.cross(b.velocity) + b.angular_velocity);
    }
    (e, p, l)
}

#[test]
fn reference_and_conservation_in_both_orders() {
    let mut peak = 0_f64;
    let mut loaded = 0;
    let cases = include_str!("mesh-response.csv");
    assert_eq!(cases.lines().count(), 28);
    for (i, line) in cases.lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 35);
        let spin = v[1] != 0.;
        let reverse = v[2] != 0.;
        let mut world = scene(v[0], spin, reverse);
        let (e, p, l) = invariants(&world);
        let report = world.step_mesh_pair(DT, H, 128).unwrap();
        assert_eq!(world.time(), DT);
        assert_eq!(report.steps, v[4] as usize, "case {i}");
        assert_eq!(report.loaded_steps, v[5] as usize);
        loaded += report.loaded_steps;
        if let Some(first) = report.first {
            assert!(first.lower <= v[3] && v[3] <= first.upper);
            assert_eq!(first.faces, [0, 0]);
            assert!((first.witness.unwrap().relative_velocity.z.abs() - 4.).abs() < 1e-12);
        } else {
            assert_eq!(v[3], -1.);
        }
        let tip_impulse = if reverse {
            -report.impulse
        } else {
            report.impulse
        };
        let mut actual = vec![tip_impulse.x, tip_impulse.y, tip_impulse.z];
        for id in [reverse as usize, !reverse as usize] {
            let b = world.body(id).unwrap();
            let (x, q, u, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
            actual.extend([
                x.x, x.y, x.z, q.w, q.x, q.y, q.z, u.x, u.y, u.z, w.x, w.y, w.z,
            ]);
        }
        for (k, (&got, &expected)) in actual.iter().zip(&v[6..]).enumerate() {
            peak = peak.max((got - expected).abs());
            assert!(
                (got - expected).abs() < 1e-10,
                "case {i} field {k}: {got} vs {expected}"
            );
        }
        let (energy, momentum, angular) = invariants(&world);
        let inverse_mass = if spin { 1.0625 } else { 1. };
        let loss = if v[5] == 1. {
            0.5 * (1. - 0.5 * 0.5) * 4. * 4. / inverse_mass
        } else {
            0.
        };
        assert!(
            (e - energy - loss).abs() < 1e-6,
            "case {i}: loss {}",
            e - energy
        );
        assert!((p - momentum).norm() < 1e-11);
        assert!((l - angular).norm() < 1e-6);
    }
    assert_eq!(loaded, 20);
    eprintln!("peak trajectory or impulse error {peak:e}");
}

#[test]
fn budget_failure_after_impulse_is_atomic() {
    let mut w = scene(0.375, true, false);
    let saved = w.checkpoint().unwrap();
    assert_eq!(
        w.step_mesh_pair(DT, H, 8),
        Err(MeshStepError::BudgetExceeded)
    );
    assert!(w.contact_reports().is_empty());
    assert_eq!(w.checkpoint().unwrap(), saved);
    let mut discrete = w.clone();
    discrete.step(DT).unwrap();
    assert!(discrete.contact_reports().is_empty());
    assert!(discrete.body(1).unwrap().position.z < discrete.body(0).unwrap().position.z);
    let report = w.step_mesh_pair(DT, DT, 128).unwrap();
    assert!(report.steps > 2);
    assert_eq!(report.loaded_steps, 1);
    assert!(w.body(1).unwrap().position.z > w.body(0).unwrap().position.z);
    assert_eq!(w.step_mesh_pair(DT, H, 1).unwrap().loaded_steps, 0);
}

#[test]
fn endpoint_contact_waits_for_next_interval() {
    let mut w = scene(0.625, false, false);
    assert_eq!(w.step_mesh_pair(DT, H, 1).unwrap().loaded_steps, 0);
    assert_eq!(w.step_mesh_pair(2. * H, H, 2).unwrap().loaded_steps, 1);
    assert!(!w.contact_reports().is_empty());
    let prev = w.contact_reports().to_vec();
    let saved = w.checkpoint().unwrap();
    assert_eq!(
        w.step_mesh_pair(DT, H, 1),
        Err(MeshStepError::BudgetExceeded)
    );
    assert_eq!(w.checkpoint().unwrap(), saved);
    assert_eq!(w.contact_reports(), prev);
    assert_eq!(w.step_mesh_pair(DT, H, 128).unwrap().loaded_steps, 0);
}

#[test]
fn rejects_unmodeled_loads_and_respects_filters() {
    let mut w = scene(0.375, false, false);
    w.body_mut(0).unwrap().mask = 0;
    let mut filtered = w.clone();
    assert_eq!(filtered.step_mesh_pair(DT, H, 1).unwrap().first, None);
    w.body_mut(0).unwrap().apply_force(Z);
    let saved = w.checkpoint().unwrap();
    assert_eq!(
        w.step_mesh_pair(DT, H, 128),
        Err(MeshStepError::UnsupportedScene)
    );
    assert_eq!(w.checkpoint().unwrap(), saved);
    for (dt, h, n) in [(0., H, 1), (DT, f64::NAN, 1), (DT, H, 0), (DT, H, 4097)] {
        assert_eq!(w.step_mesh_pair(dt, h, n), Err(MeshStepError::InvalidInput));
    }
}

#[test]
fn spin_alone_drives_a_displaced_reference_into_a_fixed_plate() {
    let mut w = scene(0., false, false);
    let surface = |v| CollisionMesh::new(TriangleMesh::new(v, vec![[0, 1, 2]]).unwrap());
    let plate = w.body_mut(0).unwrap();
    plate.fixed = true;
    plate.velocity = Vec3::ZERO;
    plate.mesh = surface(vec![
        Vec3::new(0., -4., -4.),
        Vec3::new(0., 4., -4.),
        Vec3::new(0., 0., 4.),
    ]);
    let blade = w.body_mut(1).unwrap();
    blade.position = Vec3::new(0.625, 0., 0.);
    blade.velocity = Vec3::ZERO;
    blade.angular_velocity = 4. * Z;
    blade.limit_speed = true;
    blade.max_angular_speed = 1.;
    blade.max_linear_speed = 2.;
    blade.reference_to_com.position = Vec3::X;
    blade.mesh = surface(vec![
        Vec3::ZERO,
        Vec3::new(-0.5, 0., 0.25),
        Vec3::new(-0.5, 0., -0.25),
    ]);
    // Tip center at (5/8 + cos(t), sin(t), 0), with mass=I=2.
    let s = w.step_mesh_pair(2.2, 0.0001, 1200).unwrap();
    let first = s.first.unwrap();
    let arrival = (-0.5_f64).acos();
    assert!(first.lower <= arrival && arrival <= first.upper);
    assert_eq!(s.loaded_steps, 1);
    let expected = 1.5 * 0.75_f64.sqrt() / (0.5 + 0.75 / 2.);
    assert!(
        (s.impulse - expected * Vec3::X).norm() < 0.0003,
        "{:?}",
        s.impulse
    );
    let blade = w.body(1).unwrap();
    assert!((2. * blade.velocity - s.impulse).norm() < 1e-10);
    assert!(blade.angular_velocity.z < 0.36);
}

#[test]
fn decimal_contact_steps_do_not_exhaust_an_exact_budget() {
    let mut w = scene(0.125, false, false);
    assert_eq!(w.step_mesh_pair(0.01, 0.001, 10).unwrap().steps, 10);
    // One hundred 0.0001 steps otherwise leave one rounding-size remainder.
    let mut w = scene(0.125, false, false);
    assert_eq!(w.step_mesh_pair(0.01, 0.0001, 100).unwrap().steps, 100);
}

#[test]
fn outgoing_speed_caps_do_not_hide_excess_displacement() {
    let mut w = scene(0.0625, false, false);
    assert!(w.set_nsc(Some(Nsc {
        friction: 0.,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 2.,
        ..Nsc::default()
    })));
    for id in 0..2 {
        let b = w.body_mut(id).unwrap();
        b.velocity = Vec3::ZERO;
        b.limit_speed = true;
        b.max_linear_speed = 0.01;
    }
    let saved = w.checkpoint().unwrap();
    assert_eq!(w.step_mesh_pair(DT, DT, 1), Err(MeshStepError::TravelLimit));
    assert_eq!(w.checkpoint().unwrap(), saved);
}

#[test]
fn speed_guard_resolves_a_pass_of_64_contact_widths() {
    // The requested horizon and cap are both 1/128 s. Relative travel at
    // 1024 m/s is 8 m. The 1/8 m contact band starts 2 m from the tip.
    let mut w = scene(2.125, false, false);
    w.body_mut(0).unwrap().velocity = 256. * Z;
    w.body_mut(1).unwrap().velocity = -768. * Z;
    let step = w.step_mesh_pair(1. / 128., 1. / 128., 256).unwrap();
    assert_eq!(step.first.unwrap().upper, 1. / 512.);
    assert!(step.steps > 100);
    assert_eq!(step.loaded_steps, 1);
    assert!((step.impulse - 1536. * Z).norm() < 1e-7);
    assert!(w.body(1).unwrap().position.z > w.body(0).unwrap().position.z);
}

#[test]
fn requires_an_isolated_scalar_pair() {
    let valid = scene(0.375, false, false);
    for case in 0..8 {
        let mut w = valid.clone();
        match case {
            0 => w.gravity = -Z,
            1 => w.body_mut(1).unwrap().inertia.z = 1.,
            2 => w.body_mut(0).unwrap().collision_envelope = 0.01,
            3 => w.mesh_contact_mode = MeshContactMode::Patch,
            4 => w.body_mut(1).unwrap().mesh_sweep_radius = 0.,
            5 => {
                w.add_body(Body::new(1., Z).unwrap());
            }
            6 => {
                assert!(w.set_nsc(None));
            }
            _ => w.body_mut(1).unwrap().cohesion_impulse = 0.1,
        }
        let saved = w.checkpoint().unwrap();
        assert_eq!(
            w.step_mesh_pair(DT, H, 128),
            Err(MeshStepError::UnsupportedScene)
        );
        assert_eq!(w.checkpoint().unwrap(), saved);
    }
}
