//! Three free meshes in sustained contact, with sliding, rolling and spinning
//! resistance, off-center world loads and full inertia tensors. The two C++
//! reports are oriented upward along the stack, independent of insertion IDs.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3 as V},
    physics::{
        Body, ContactResistance, MeshBodyImpulse, MeshContactMode, MeshStepError, MeshStepImpulse,
        Nsc, System,
    },
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;
const GRAVITY: V = V::new(0., 0., -9.81);

fn body(role: usize) -> Body {
    let (diag, off, velocity, spin, vertices) = match role {
        0 => (
            V::new(1.5, 2., 2.25),
            V::new(-0.125, 0.25, 0.0625),
            V::new(-0.0005, 0.001, 0.1),
            V::new(-0.00125, 0.0025, -0.005),
            vec![V::new(-1., -1., 0.), V::new(1., -1., 0.), V::Y],
        ),
        1 => (
            V::new(1.5, 1.875, 2.),
            V::new(0.125, -0.0625, 0.125),
            V::new(0.0008, -0.0004, 0.),
            V::new(0.00125, -0.00125, 0.005),
            vec![
                V::new(0.0625, 0., -0.125),
                V::new(-0.2, 0.2, 0.),
                V::new(0.2, 0.2, 0.),
                V::new(-0.5, -0.5, 0.125),
                V::new(0.5, -0.5, 0.125),
                V::new(0., 0.5, 0.125),
            ],
        ),
        2 => (
            V::new(1.25, 1.5, 2.),
            V::new(0.125, 0.0625, -0.125),
            V::new(0.001, 0.0002, -0.125),
            V::new(0.005, 0.01, 0.02),
            vec![
                V::new(-0.0625, 0., 0.),
                V::new(-0.2, 0.2, 0.25),
                V::new(0.2, 0.2, 0.25),
            ],
        ),
        _ => unreachable!(),
    };
    let pose = Frame::new(V::Z * (role as f64 * (0.1875 - DT)), Quat::IDENTITY);
    let mut body = Body::from_local_inertia(5. - role as f64, pose, diag, off).unwrap();
    let mut faces = vec![[0, 1, 2]];
    if role == 1 {
        faces.push([3, 4, 5]);
    }
    body.mesh = Some(CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap());
    body.mesh_sweep_radius = 1. / 32.;
    body.velocity = velocity;
    body.angular_velocity = spin;
    body.resistance = ContactResistance {
        rolling: 1. / 128.,
        spinning: 1. / 256.,
    };
    body
}

fn scene(order: [usize; 3]) -> System {
    let mut world = System::new(GRAVITY);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::BarzilaiBorweinContact;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.0625,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 0.002,
        ..Nsc::default()
    })));
    for role in order {
        world.add_body(body(role));
    }
    world
}

fn load(role: usize, push: f64) -> V {
    V::new(push / 8., -push / 16., push) * (1. - role as f64)
}

fn apply(w: &mut System, order: [usize; 3], push: f64) {
    for (id, role) in order.into_iter().enumerate() {
        let b = w.body_mut(id).unwrap();
        b.apply_force_at(
            load(role, push),
            b.position + V::new(0.125, -0.0625, 0.) * (1. - role as f64),
        );
    }
}

fn close(a: V, b: V, tol: f64) {
    assert!((a - b).norm() < tol, "{a:?} != {b:?}");
}

fn at(row: &[f64], k: usize) -> V {
    V::new(row[k], row[k + 1], row[k + 2])
}

fn poses(w: &System, order: [usize; 3], r: &[f64]) {
    assert_eq!(w.time(), DT * r[3]);
    for (id, role) in order.into_iter().enumerate() {
        let k = 5 + 13 * role;
        let b = w.body(id).unwrap();
        let f = b.reference_moving_frame().frame;
        close(f.position, at(r, k), 1e-11);
        let q = f.rotation;
        assert!((q.w - r[k + 3]).abs() < 1e-11);
        close(V::new(q.x, q.y, q.z), at(r, k + 4), 1e-11);
        close(b.velocity, at(r, k + 7), 1e-11);
        close(b.angular_velocity, at(r, k + 10), 1e-11);
    }
}

fn compare_interfaces(
    w: &System,
    order: [usize; 3],
    center: [V; 3],
    r: &[f64],
    impulses: &[MeshStepImpulse],
    totals: &mut [MeshBodyImpulse; 3],
) {
    assert_eq!(w.contact_reports().len(), 2);
    for role in 0..2 {
        let get_id = |n| order.iter().position(|&x| x == n).unwrap();
        let (lo, hi) = (get_id(role), get_id(role + 1));
        let ids = [lo.min(hi), lo.max(hi)];
        let report = w
            .contact_reports()
            .iter()
            .find(|x| {
                let (a, b) = (x.hit.a, x.hit.b);
                [a.min(b), a.max(b)] == ids
            })
            .unwrap();
        let c = report.hit.contact;
        let (s, p, q) = if report.hit.a == lo {
            (1., c.point_a, c.point_b)
        } else {
            (-1., c.point_b, c.point_a)
        };
        let j = 44 + 16 * role;
        let (force, couple) = (at(r, j + 10), at(r, j + 13));
        assert!((c.depth - r[j]).abs() < 1e-11);
        close(s * c.normal, at(r, j + 1), 1e-11);
        close(p, at(r, j + 4), 1e-11);
        close(q, at(r, j + 7), 1e-11);
        close(s * report.force, force, 1e-8);
        close(s * report.torque, couple, 1e-8);
        let pair = impulses.iter().find(|x| x.bodies == ids).unwrap();
        close(pair.impulse, force * if lo < hi { DT } else { -DT }, 1e-11);
        for (id, point, h) in [(lo, at(r, j + 4), -DT), (hi, at(r, j + 7), DT)] {
            totals[id].linear += h * force;
            totals[id].angular += h * ((point - center[id]).cross(force) + couple);
        }
    }
}

// Recover each contact's angular impulse independently from the discrete
// Euler equation, subtracting applied torque and restoring the gyroscopic term.
fn angular_input(before: (Quat, V), after: &Body, role: usize, push: f64) -> V {
    let (q, omega) = before;
    let inertia = |w| {
        let v = q.conjugate().rotate(w);
        let i = after.inertia;
        q.rotate(V::new(v.x * i.x, v.y * i.y, v.z * i.z))
    };
    let arm = V::new(0.125, -0.0625, 0.) * (1. - role as f64);
    inertia(after.angular_velocity - omega)
        + DT * (omega.cross(inertia(omega)) - arm.cross(load(role, push)))
}

#[test]
fn two_loaded_interfaces_transfer_impulses_in_every_body_order() {
    let rows: Vec<Vec<f64>> = include_str!("mesh-balance.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 96);
    let mut seen = std::collections::BTreeSet::new();
    for run in rows.as_chunks::<16>().0 {
        let order = std::array::from_fn(|k| run[0][k] as usize);
        assert!(seen.insert(order));
        let mut w = scene(order);
        let mut group = w.clone();
        for (block, trace) in run.as_chunks::<4>().0.iter().enumerate() {
            let push = trace[0][4];
            let initial: [_; 3] = std::array::from_fn(|id| group.body(id).unwrap().velocity);
            apply(&mut group, order, push);
            if block == 1 {
                let saved = group.checkpoint().unwrap();
                let reports = group.contact_reports().to_vec();
                assert_eq!(
                    group.step_loaded_mesh_group_with_balance(4. * DT, DT, 3),
                    Err(MeshStepError::BudgetExceeded)
                );
                assert_eq!(group.checkpoint().unwrap(), saved);
                assert_eq!(group.contact_reports(), reports);
            }
            let result = group
                .step_loaded_mesh_group_with_balance(4. * DT, DT, 4)
                .unwrap();
            assert_eq!(
                (
                    result.steps,
                    result.impulses.len(),
                    result.body_impulses.len()
                ),
                (4, 8, 3)
            );
            let mut totals = [MeshBodyImpulse::default(); 3];
            let mut from_spin = [V::ZERO; 3];
            for (k, r) in trace.iter().enumerate() {
                assert_eq!(r.len(), 76);
                assert_eq!(r[..3], order.map(|id| id as f64));
                assert_eq!(r[3], (block * 4 + k + 1) as f64);
                assert_eq!(r[4], push);
                let center: [_; 3] = std::array::from_fn(|id| w.body(id).unwrap().position);
                let before: [_; 3] = std::array::from_fn(|id| {
                    let b = w.body(id).unwrap();
                    (b.orientation, b.angular_velocity)
                });
                apply(&mut w, order, push);
                w.step(DT).unwrap();
                poses(&w, order, r);
                let pairs = &result.impulses[k * 2..k * 2 + 2];
                assert!(pairs.iter().all(|p| p.time == k as f64 * DT));
                assert!(pairs[0].bodies < pairs[1].bodies);
                compare_interfaces(&w, order, center, r, pairs, &mut totals);
                for (id, role) in order.into_iter().enumerate() {
                    from_spin[id] += angular_input(before[id], w.body(id).unwrap(), role, push);
                }
            }
            poses(&group, order, &trace[3]);
            let mut net = V::ZERO;
            for (id, role) in order.into_iter().enumerate() {
                let b = group.body(id).unwrap();
                let impulse = result.body_impulses[id];
                let applied = load(role, push) + b.mass() * GRAVITY;
                close(
                    impulse.linear,
                    b.mass() * (b.velocity - initial[id]) - 4. * DT * applied,
                    1e-11,
                );
                close(impulse.linear, totals[id].linear, 1e-11);
                close(impulse.angular, totals[id].angular, 1e-11);
                close(impulse.angular, from_spin[id], 1e-11);
                net += impulse.linear;
            }
            close(net, V::ZERO, 1e-11);
            if block == 1 {
                group = System::from_checkpoint(&group.checkpoint().unwrap()).unwrap();
            }
        }
    }
}

#[test]
fn invalid_coefficients_keep_pending_loads_and_prior_reports() {
    let order = [2, 0, 1];
    let mut world = scene(order);
    world.step(DT).unwrap();
    apply(&mut world, order, 64.);
    let before = world.checkpoint().unwrap();
    let reports = world.contact_reports().to_vec();
    let good = world.body(2).unwrap().resistance;
    for value in [-1., f64::NAN, f64::INFINITY] {
        for bad in [
            ContactResistance {
                rolling: value,
                ..good
            },
            ContactResistance {
                spinning: value,
                ..good
            },
        ] {
            world.body_mut(2).unwrap().resistance = bad;
            assert_eq!(
                world.step_loaded_mesh_group_with_balance(DT, DT, 1),
                Err(MeshStepError::Dynamics(
                    chrono_rs::physics::Error::InvalidBody
                ))
            );
            world.body_mut(2).unwrap().resistance = good;
            assert_eq!(world.contact_reports(), reports);
            assert_eq!(world.checkpoint().unwrap(), before);
        }
    }
    let mut legacy = world.clone();
    let result = world
        .step_loaded_mesh_group_with_balance(DT, DT, 1)
        .unwrap();
    let ordinary = legacy.step_loaded_mesh_group(DT, DT, 1).unwrap();
    assert_eq!(result.impulses, ordinary.impulses);
    assert_eq!(world.checkpoint(), legacy.checkpoint());
}

#[test]
fn fixed_support_receives_reactions_and_isolated_body_keeps_its_slot() {
    let mut w = scene([0, 1, 2]);
    let base = w.body_mut(0).unwrap();
    base.fixed = true;
    base.velocity = V::ZERO;
    base.angular_velocity = V::ZERO;
    w.body_mut(1).unwrap().velocity = -V::Z * 0.1;
    w.body_mut(2).unwrap().position = V::Z * 2.;
    let result = w.step_loaded_mesh_group_with_balance(DT, DT, 1).unwrap();
    let [support, middle, isolated] = result.body_impulses.as_slice() else {
        panic!()
    };
    assert!(support.linear.z < 0.);
    assert_eq!(support.linear, -middle.linear);
    assert_eq!(*isolated, MeshBodyImpulse::default());
    assert_eq!(support.angular, DT * w.contact_load(0).unwrap().torque);
    assert_ne!(support.angular, V::ZERO);
}
