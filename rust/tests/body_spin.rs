//! Body spin edit followed by free flight and a coupled sliding impact.
//! src/tests/rust/body-spin.sh generates the ChSystemNSC trajectory.
//! The checkpoint lines are the native QD01 bytes before the edit and
//! the same system with the new world spin and a QP01 pose-only record.
use chrono_rs::{
    chrono_checkpoint::BodyState,
    geometry::CollisionMesh,
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};

const DT: f64 = 1. / 256.;

fn initial() -> System {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.125,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 8.,
        ..Nsc::default()
    })));
    let sphere = || {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.radius = 0.5;
        body.inertia = Vec3::new(1., 1., 1.);
        body.collision_envelope = 0.;
        body
    };
    let mut probe = sphere();
    BodyState {
        position: (1. + 15.5 * DT) * Vec3::Z,
        orientation: Quat::new(0., 1. + f64::EPSILON, 0., 0.),
        velocity: Vec3::new(0., 0., -1.),
        orientation_rate: Quat::new(0., 0., 1., 0.),
    }
    .apply(&mut probe)
    .unwrap();
    world.add_body(probe);
    let mut floor = sphere();
    floor.fixed = true;
    world.add_body(floor);
    world
}

fn checkpoint(line: usize) -> Vec<u8> {
    let s = include_str!("body-spin-checkpoints.txt")
        .lines()
        .nth(line)
        .unwrap();
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

#[test]
fn raw_pose_survives_spin_edit_and_contact_reentry() {
    let mut world = initial();
    let legacy = checkpoint(0);
    assert_eq!(world.checkpoint().unwrap(), legacy);
    assert_eq!(
        System::from_checkpoint(&legacy)
            .unwrap()
            .checkpoint()
            .unwrap(),
        legacy
    );

    let spin = Vec3::new(-0.5, 0.75, 0.125);
    world.body_mut(0).unwrap().angular_velocity = spin;
    let edited = checkpoint(1);
    assert_eq!(world.checkpoint().unwrap(), edited);
    let mut resumed = System::from_checkpoint(&edited).unwrap();
    assert_eq!(resumed.body(0).unwrap().angular_velocity, spin);
    assert_eq!(resumed.checkpoint().unwrap(), edited);

    let rows: Vec<_> = include_str!("body-spin.csv").lines().collect();
    assert_eq!(rows.len(), 18);
    for (step, line) in rows.iter().enumerate() {
        if step > 0 {
            world.step(DT).unwrap();
            resumed.step(DT).unwrap();
            assert_eq!(
                resumed.checkpoint().unwrap(),
                world.checkpoint().unwrap(),
                "step {step}"
            );
        }
        let row: Vec<_> = line
            .split(',')
            .map(|field| field.parse::<f64>().unwrap())
            .collect();
        assert_eq!(row.len(), 17);
        assert_eq!(row[0], step as f64);
        let body = resumed.body(0).unwrap();
        let q = BodyState::from_body(body).unwrap().orientation;
        let p = body.position;
        let v = body.velocity;
        let w = body.angular_velocity;
        let slip = v + w.cross(-0.5 * Vec3::Z);
        let values = [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, slip.x, slip.y,
        ];
        // The first product differs by one ulp if normalized at the spin edit.
        if step <= 1 {
            assert_eq!(q.x, row[5]);
        }
        assert_eq!(body.orientation, q.normalized());
        let tolerance = if step == 17 { 5e-12 } else { 2e-14 };
        for (index, (actual, expected)) in values.into_iter().zip(&row[1..]).enumerate() {
            assert!(
                (actual - expected).abs() <= tolerance,
                "step {step}, column {}: {actual} vs {expected}",
                index + 1
            );
        }
        if step > 0 {
            assert_eq!(resumed.contact_load(0).unwrap().force.z > 0., row[16] == 1.);
        }
    }
}

#[test]
fn spinning_sphere_and_mesh_retain_the_pose_through_fixed_and_free_changes() {
    for mesh in [false, true] {
        let mut world = initial();
        let probe = world.body_mut(0).unwrap();
        if mesh {
            let surface = TriangleMesh::from_obj("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n").unwrap();
            probe.radius = 0.;
            probe.mesh = Some(CollisionMesh::new(surface).unwrap());
        }
        let raw = BodyState::from_body(probe).unwrap().orientation;
        probe.angular_velocity = Vec3::new(-0.5, 0.75, 0.125);
        probe.fixed = true;
        let bytes = world.checkpoint().unwrap();
        assert!(bytes.windows(4).any(|tag| tag == b"QP01"));
        assert!(!bytes.windows(4).any(|tag| tag == b"QD01"));
        let mut restored = System::from_checkpoint(&bytes).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), bytes);
        for system in [&mut world, &mut restored] {
            let probe = system.body_mut(0).unwrap();
            probe.fixed = false;
            assert_eq!(BodyState::from_body(probe).unwrap().orientation, raw);
            system.step(DT).unwrap();
        }
        assert_eq!(restored.checkpoint().unwrap(), world.checkpoint().unwrap());
        let probe = restored.body_mut(0).unwrap();
        assert_eq!(
            BodyState::from_body(probe).unwrap().orientation.x,
            0.9999984204773295
        );
        probe.orientation = Quat::IDENTITY;
        assert_eq!(
            BodyState::from_body(probe).unwrap().orientation,
            Quat::IDENTITY
        );
        let bytes = restored.checkpoint().unwrap();
        assert!(!bytes.windows(4).any(|tag| tag == b"QP01" || tag == b"QD01"));
    }
}
