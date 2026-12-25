//! Registered role permutations and NSC reference in src/tests/rust/mesh-group.sh.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, MeshContactMode, MeshStepError, Nsc, System},
    surface::TriangleMesh,
};
use std::sync::{
    atomic::{AtomicUsize, Ordering},
    Arc,
};

const H: f64 = 1. / 2048.;
const Z: Vec3 = Vec3::Z;

fn scene(mode: usize, order: [usize; 3]) -> System {
    let mut w = System::default();
    w.mesh_contact_mode = MeshContactMode::Scalar;
    w.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(w.set_nsc(Some(Nsc {
        friction: 0.,
        restitution: 1.,
        recovery: 1.,
        max_recovery_speed: 0.,
        ..Nsc::default()
    })));
    let floor = |z| {
        [
            Vec3::new(-2., -2., z),
            Vec3::new(2., -2., z),
            Vec3::new(0., 2., z),
        ]
    };
    let tip = [
        -0.125 * Z,
        Vec3::new(-0.25, 0.25, 0.),
        Vec3::new(0.25, 0.25, 0.),
    ];
    for role in order {
        let mut b = Body::new(2., Vec3::ZERO).unwrap();
        // mesh-group.sh uses no envelope.
        b.collision_envelope = 0.;
        b.inertia = Vec3::new(2., 2., 2.);
        b.mesh_sweep_radius = 1. / 16.;
        b.fixed = matches!(mode, 0 | 3) && role != 1;
        let triangles = match role {
            0 => {
                b.position = -0.75 * Z;
                if !b.fixed {
                    b.velocity = 8. * Z;
                }
                vec![floor(0.)]
            }
            1 => {
                if mode == 3 {
                    b.mask &= !(1 << 1);
                }
                if matches!(mode, 0 | 3) {
                    b.velocity = -8. * Z;
                }
                let upper = if mode == 1 {
                    floor(0.125)
                } else {
                    [
                        0.125 * Z,
                        Vec3::new(-0.25, -0.25, 0.),
                        Vec3::new(0.25, -0.25, 0.),
                    ]
                };
                vec![tip, upper]
            }
            2 if mode == 1 => {
                b.position = 0.875 * Z;
                vec![tip]
            }
            2 if mode == 3 => {
                b.position = -0.5 * Z;
                b.family = 1;
                vec![floor(0.)]
            }
            2 => {
                b.position = 0.75 * Z;
                if mode == 2 {
                    b.velocity = -8. * Z;
                }
                let mut ceiling = floor(0.);
                ceiling.swap(0, 1);
                vec![ceiling]
            }
            _ => unreachable!(),
        };
        let faces = (0..triangles.len())
            .map(|i| [i * 3, i * 3 + 1, i * 3 + 2])
            .collect();
        let points = triangles.into_iter().flatten().collect();
        b.mesh = CollisionMesh::new(TriangleMesh::new(points, faces).unwrap());
        w.add_body(b);
    }
    w
}

#[test]
fn replay_ricochet_transfer_tied_and_filtered_pairs() {
    let mut peak = 0_f64;
    let cases = include_str!("mesh-group.csv");
    assert_eq!(cases.lines().count(), 24);
    for (i, line) in cases.lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let mode = v[0] as usize;
        assert_eq!(mode, i / 6);
        let order = [1, 2, 3].map(|k| v[k] as usize);
        let mut w = scene(mode, order);
        let before = [0, 1, 2].map(|id| w.body(id).unwrap().velocity);
        let result = w.step_mesh_group(v[4], H, 641).unwrap();
        assert_eq!(w.time(), v[4]);
        assert_eq!(result.steps, v[5] as usize);
        assert_eq!(result.impulses.len(), v[6] as usize);
        assert_eq!(result.impulses.len(), [3, 2, 2, 1][mode]);
        let first = result.first.unwrap();
        assert_eq!(first.bodies, result.impulses[0].bodies);
        assert_eq!(first.prediction.upper, 1. / 16.);
        for (id, face) in first.bodies.into_iter().zip(first.prediction.faces) {
            assert_eq!(
                face,
                usize::from(order[id] == 1 && order[first.bodies[0]] + order[first.bodies[1]] == 3)
            );
        }
        let mut actual = Vec::new();
        let mut energy = 0.;
        for b in w.bodies() {
            let (x, q, u, a) = (b.position, b.orientation, b.velocity, b.angular_velocity);
            actual.extend([
                x.x, x.y, x.z, q.w, q.x, q.y, q.z, u.x, u.y, u.z, a.x, a.y, a.z,
            ]);
            energy += u.norm_squared() + a.norm_squared();
        }
        assert!((energy - before.iter().map(|u| u.norm_squared()).sum::<f64>()).abs() < 1e-8);
        let mut net = [Vec3::ZERO; 3];
        for sample in &result.impulses {
            let [a, b] = sample.bodies;
            let j = sample.impulse;
            assert!(a < b);
            net[a] -= j;
            net[b] += j;
            actual.extend([a as f64, b as f64, sample.time, j.x, j.y, j.z]);
        }
        for (id, b) in w.bodies().iter().enumerate() {
            if !b.fixed {
                assert!((2. * (b.velocity - before[id]) - net[id]).norm() < 1e-10);
            }
        }
        assert_eq!(actual.len(), v.len() - 7);
        for (k, (&got, &expected)) in actual.iter().zip(&v[7..]).enumerate() {
            peak = peak.max((got - expected).abs());
            assert!(
                (got - expected).abs() < 1e-10,
                "case {i} field {k}: {got} vs {expected}"
            );
        }
    }
    eprintln!("group trajectory and impulse peak error {peak:e}");
}

#[test]
fn failed_after_the_second_bounce_restores_every_body() {
    let mut w = scene(0, [0, 1, 2]);
    let saved = w.checkpoint().unwrap();
    assert_eq!(
        w.step_mesh_group(0.375, H, 500),
        Err(MeshStepError::BudgetExceeded)
    );
    assert_eq!(w.checkpoint().unwrap(), saved);
    assert!(w.contact_reports().is_empty());
    let r = w.step_mesh_group(0.375, H, 641).unwrap();
    assert_eq!(r.impulses.len(), 3);
    assert_eq!(r.impulses[0].bodies, r.impulses[2].bodies);
    assert_ne!(r.impulses[0].bodies, r.impulses[1].bodies);
}

#[test]
fn impulse_on_one_pair_must_respect_an_initially_stationary_pairs_travel_limit() {
    // A-B still have a combined 1/8 m sweep. B-C have only 1/512 m.
    // The first strike transfers 8 m/s to B, breaching B-C's outgoing
    // guard even though their initial speed bound was zero.
    let mut w = scene(1, [0, 1, 2]);
    for (i, r) in [127. / 1024., 1. / 1024., 1. / 1024.]
        .into_iter()
        .enumerate()
    {
        w.body_mut(i).unwrap().mesh_sweep_radius = r;
    }
    let saved = w.checkpoint().unwrap();
    let end = 5. / 64.;
    assert_eq!(
        w.step_mesh_group(end, H, 128),
        Err(MeshStepError::TravelLimit)
    );
    assert_eq!(w.checkpoint().unwrap(), saved);
    assert!(w.contact_reports().is_empty());
    let retried = w.step_mesh_group(end, 1. / 65536., 1025).unwrap();
    assert_eq!(retried.impulses.len(), 1);
    assert_eq!(retried.impulses[0].bodies, [0, 1]);
    assert!((retried.impulses[0].impulse.z - 16.).abs() < 1e-9);
}

/// The substeps of a group are trials of the system: the callback of the end of a step runs in none of them and stays for
/// the next step.
#[test]
fn a_group_step_keeps_the_end_of_step_callback() {
    let mut w = scene(0, [0, 1, 2]);
    let count = Arc::new(AtomicUsize::new(0));
    let calls = count.clone();
    w.set_end_of_step_callback(Some(Arc::new(move |_: &mut System| {
        calls.fetch_add(1, Ordering::Relaxed);
    })));
    w.step_mesh_group(1. / 64., H, 512).unwrap();
    assert_eq!(count.load(Ordering::Relaxed), 0);
    w.step(H).unwrap();
    assert_eq!(count.load(Ordering::Relaxed), 1);
}
