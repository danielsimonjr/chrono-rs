//! The timesteppers, solvers and collision callback of the C interface that rust/bindings use, against
//! core-system-implicit.csv and binding-callback.csv, as rust/bindings/test_stepper.py and TestStepper.cs replay them.
#![cfg(not(target_arch = "wasm32"))]
use chrono_rs::native::*;
use std::sync::atomic::{AtomicU32, Ordering};

/// Absolute, on every state column (m, rad, s). The largest error is in the test output.
const TOLERANCE: f64 = 1e-11;
static CALLS: AtomicU32 = AtomicU32::new(0);

extern "C" fn plane(world: u32, contacts: u32) -> i32 {
    CALLS.fetch_add(1, Ordering::Relaxed);
    let p = chrono_rs_motion(world, 1);
    let distance = p.z - 0.25;
    if distance >= 0.03 {
        return 1;
    }
    chrono_rs_custom_contact(
        contacts, 0, 1, distance, 0., 0., 1., p.x, p.y, 0., p.x, p.y, distance,
    )
}

extern "C" fn failing(_: u32, _: u32) -> i32 {
    0
}

/// Fills the list to its limit, then fails.
extern "C" fn full(_: u32, contacts: u32) -> i32 {
    let add = || chrono_rs_custom_contact(contacts, 0, 1, 1., 0., 0., 1., 0., 0., 0., 0., 0., 0.);
    assert!((0..MAX_CALLBACK_CONTACTS).all(|_| add() == 1));
    add()
}

/// Removes itself, then steps the world.
extern "C" fn once(world: u32, _: u32) -> i32 {
    assert_eq!(chrono_rs_step(world, 0.001), 1);
    chrono_rs_collision_callback(world, None)
}

fn ball() -> u32 {
    let world = chrono_rs_create(0., 0., -9.81, 300, 5e-8);
    assert_eq!(
        chrono_rs_body(world, 1., 1, 0., 0., 0., 1., 0., 0., 0., 1., 1., 1.),
        0
    );
    assert_eq!(
        chrono_rs_body(world, 2., 0, 0.1, -0.2, 0.6, 1., 0., 0., 0., 0.05, 0.05, 0.05),
        1
    );
    assert_eq!(chrono_rs_velocity(world, 1, 1., 0.3, 0., 1., -2., 3.), 1);
    world
}

fn state(world: u32) -> [f64; 14] {
    let (m, r) = (chrono_rs_motion(world, 1), chrono_rs_rotation(world, 1));
    [
        m.time, m.x, m.y, m.z, r.w, r.x, r.y, r.z, m.vx, m.vy, m.vz, r.wx, r.wy, r.wz,
    ]
}

#[test]
fn a_callback_keeps_the_ball_on_the_plane() {
    let world = ball();
    assert_eq!(chrono_rs_collision_callback(world, Some(plane)), 1);
    let mut worst = 0f64;
    let rows = include_str!("binding-callback.csv").lines();
    assert_eq!(rows.clone().count(), 61);
    for (i, line) in rows.enumerate() {
        let expected: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        for _ in 0..if i == 0 { 0 } else { 5 } {
            assert_eq!(chrono_rs_step(world, 0.002), 1);
        }
        for (a, b) in state(world).iter().zip(&expected) {
            worst = worst.max((a - b).abs());
        }
        assert_eq!(
            f64::from(chrono_rs_contact_count(world).count),
            expected[14]
        );
    }
    println!("callback contacts: {worst:.1e}");
    assert!(worst < TOLERANCE);
    assert_eq!(CALLS.load(Ordering::Relaxed), 300);

    // A failed callback and one contact more than the limit fail the step and change nothing.
    let before = state(world);
    for callback in [failing as CollisionCallback, full] {
        assert_eq!(chrono_rs_collision_callback(world, Some(callback)), 1);
        assert_eq!(chrono_rs_step(world, 0.002), 0);
        assert_eq!(state(world), before);
    }
    // The step inside a callback runs without it, and a callback can remove itself.
    assert_eq!(chrono_rs_collision_callback(world, Some(once)), 1);
    assert_eq!(chrono_rs_step(world, 0.002), 1);
    assert_eq!(chrono_rs_step(world, 0.002), 1);
    assert!((state(world)[0] - before[0] - 0.005).abs() < 1e-12);
    assert_eq!(
        chrono_rs_custom_contact(world, 0, 1, 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.),
        0
    );
    assert_eq!(chrono_rs_destroy(world), 1);
    assert_eq!(chrono_rs_collision_callback(world, Some(plane)), 0);
}

/// The free body (0) and the rod pendulums (1, 3) of core-system-implicit.sh.
fn timed_scene(kind: u32, stepper: u32) -> u32 {
    let world = chrono_rs_create(0., -9.81, 0., 50, 0.);
    let ground = chrono_rs_body(world, 1., 1, 0., 0., 0., 1., 0., 0., 0., 1., 1., 1.);
    assert_eq!(ground, 0);
    let (sin, cos) = 0.15f64.sin_cos();
    let n = 14f64.sqrt();
    let [x, y, z] = [1., 2., 3.].map(|v| sin * v / n);
    let free = kind == 0;
    let (mass, i, v) = if free {
        (2., [0.4, 0.7, 1.1], [1., 0.5, 0.])
    } else {
        (1.5, [0.2, 0.3, 0.4], [0., 0., 0.5])
    };
    let body = chrono_rs_body(world, mass, 0, 1., 0.5, 0., cos, x, y, z, i[0], i[1], i[2]);
    assert_eq!(body, 1);
    assert_eq!(
        chrono_rs_velocity(world, 1, v[0], v[1], v[2], 1.5, -2., 3.),
        1
    );
    if !free {
        assert_eq!(chrono_rs_rod(world, 0, 1, 0., 0., 0., -0.2, 0.1, 0.), 0);
        assert_eq!(
            chrono_rs_step(world, if kind == 3 { 0.02 } else { 0.01 }),
            1
        );
    }
    let set = match (kind, stepper) {
        (3, 12) => chrono_rs_implicit_timestepper(world, 12, -0.3, 0., 3, 1e-6, 1e-6, 1e-6),
        (3, 11) => chrono_rs_implicit_timestepper(world, 11, 0.5, 0.25, 3, 1e-6, 1e-6, 1e-6),
        (3, _) => chrono_rs_implicit_timestepper(world, stepper, 0., 0., 3, 1e-6, 1e-6, 1e-6),
        _ => chrono_rs_timestepper(world, stepper),
    };
    assert_eq!(set, 1);
    // SPARSE_QR for the pendulums, SPARSE_LU for the free body.
    let solver = if free { 4 } else { 5 };
    assert_eq!(chrono_rs_solver(world, solver), 1);
    world
}

#[test]
fn timesteppers_match_the_compiled_system() {
    let (mut worst, mut count, mut refused) = (0f64, 0, 0);
    let (mut world, mut last) = (0, None);
    let mut types = std::collections::BTreeSet::new();
    for line in include_str!("core-system-implicit.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let (kind, stepper) = (v[0] as u32, v[1] as u32);
        // Scene 2 has no bindings; ChSystemNSC steps the free body of HHT with its PSOR solver.
        if kind == 2 || kind == 0 && stepper == 12 {
            continue;
        }
        if last != Some((kind, stepper)) {
            chrono_rs_destroy(world);
            world = timed_scene(kind, stepper);
            last = Some((kind, stepper));
            assert_eq!(v[2], 1.);
            assert_eq!(chrono_rs_timestepper_type(world), stepper as i32);
        }
        let dt = if kind == 3 { 0.02 } else { 0.01 };
        if v.len() == 4 {
            let before = state(world);
            assert_eq!(chrono_rs_step(world, dt), 0);
            assert_eq!(state(world), before);
            refused += 1;
            continue;
        }
        assert_eq!(chrono_rs_step(world, dt), 1);
        let expected = [&v[3..4], &v[11..24]].concat();
        for (a, b) in state(world).iter().zip(&expected) {
            worst = worst.max((a - b).abs());
        }
        types.insert(stepper);
        count += 1;
    }
    chrono_rs_destroy(world);
    println!("timesteppers: {count} states of the types {types:?}, {refused} refused, {worst:.1e}");
    // The table omits the default type of a system (7), which binding_pendulum.rs replays.
    assert_eq!((count, refused), (320, 1));
    assert!(types.into_iter().eq([6, 8, 9, 10, 11, 12]));
    assert!(worst < TOLERANCE);
}

#[test]
fn refused_selections_change_nothing() {
    let world = ball();
    assert_eq!(chrono_rs_timestepper_type(world), 7);
    for solver in [4, 5, 9] {
        assert_eq!(chrono_rs_solver(world, solver), 0);
    }
    // CUSTOM (13) keeps the type.
    assert_eq!(chrono_rs_timestepper(world, 13), 1);
    for kind in [0, 14] {
        assert_eq!(chrono_rs_timestepper(world, kind), 0);
    }
    // Type, first, second, iterations, tolerances.
    for (kind, a, b, n, t) in [
        (12, 0.1, 0., 4, 1e-6),
        (12, -0.2, 0.1, 4, 1e-6),
        (12, -0.2, 0., 1001, 1e-6),
        (12, -0.2, 0., 4, f64::NAN),
        (6, 0.1, 0., 4, 1e-6),
        (11, f64::INFINITY, 0.3, 4, 1e-6),
        (7, 0., 0., 4, 1e-6),
    ] {
        assert_eq!(
            chrono_rs_implicit_timestepper(world, kind, a, b, n, t, 1e-6, 1e-6),
            0
        );
        assert_eq!(chrono_rs_timestepper_type(world), 7);
    }
    assert_eq!(
        chrono_rs_implicit_timestepper(world, 12, -0.2, 0., -1, 1e-4, 1e-10, 1e-10),
        1
    );
    assert_eq!(chrono_rs_solver(world, 5), 1);
    assert_eq!(chrono_rs_timestepper(world, 7), 1);
    // The world is again that of the default solver: its steps are those of a new one.
    let other = ball();
    for w in [world, other] {
        assert_eq!(chrono_rs_collision_callback(w, Some(plane_only)), 1);
        assert!((0..200).all(|_| chrono_rs_step(w, 0.002) == 1));
    }
    assert_eq!(state(world), state(other));
    assert_eq!(chrono_rs_rod(world, 0, 0, 0., 0., 0., 1., 0., 0.), -1);
    assert_eq!(chrono_rs_rod(world, 0, 1, 0., f64::NAN, 0., 1., 0., 0.), -1);
    assert_eq!(chrono_rs_rod(world, 0, 1, 0., 0., 0., 0.1, 0., 0.), 0);
    for w in [world, other] {
        chrono_rs_destroy(w);
    }
    assert_eq!(
        (
            chrono_rs_timestepper_type(world),
            chrono_rs_solver(world, 0)
        ),
        (-1, 0)
    );
}

/// As [plane], without the count.
extern "C" fn plane_only(world: u32, contacts: u32) -> i32 {
    let p = chrono_rs_motion(world, 1);
    let d = p.z - 0.25;
    chrono_rs_custom_contact(contacts, 0, 1, d, 0., 0., 1., p.x, p.y, 0., p.x, p.y, d)
}

/// chrono_rs_solver selects the solver that its documentation names, and chrono_rs_rod keeps the distance of two points
/// off the body origins: the steps are those of a System with the same solver and joint, bit for bit.
#[test]
fn each_solver_number_steps_as_the_solver_that_it_names() {
    use chrono_rs::joints::{Joint, Solver};
    use chrono_rs::linear::IterativeLsMethod;
    use chrono_rs::math::Vec3;
    use chrono_rs::physics::{Body, Nsc, System};
    use chrono_rs::solver::ChronoPsor;
    let solvers = [
        (0, Solver::ChronoPsor),
        (1, Solver::PJacobi),
        (2, Solver::BarzilaiBorweinContact),
        (3, Solver::Apgd),
        (6, Solver::Krylov(IterativeLsMethod::Gmres)),
        (7, Solver::Krylov(IterativeLsMethod::Bicgstab)),
        (8, Solver::Krylov(IterativeLsMethod::Minres)),
    ];
    let (local_a, local_b) = (Vec3::new(0.3, -0.2, 0.5), Vec3::new(-0.2, 0.1, 0.4));
    let place = [Vec3::new(0.4, 0.7, -0.6), Vec3::new(1., 0.5, 0.)];
    let length = (place[1] + local_b - place[0] - local_a).norm();
    let mut ends = Vec::new();
    for (number, solver) in solvers {
        let world = chrono_rs_create(0., -9.81, 0., 7, 0.);
        let mut system = System::new(Vec3::new(0., -9.81, 0.));
        assert!(system.set_nsc(Some(Nsc::default())));
        system.set_chrono_psor_settings(ChronoPsor {
            max_iterations: 7,
            tolerance: 0.,
            ..Default::default()
        });
        system.joint_solver = solver;
        for (k, p) in place.into_iter().enumerate() {
            let fixed = k == 0;
            let id = chrono_rs_body(
                world,
                1.5,
                fixed.into(),
                p.x,
                p.y,
                p.z,
                1.,
                0.,
                0.,
                0.,
                0.2,
                0.3,
                0.4,
            );
            assert_eq!(id, k as i32);
            let mut body = Body::new(1.5, p).unwrap();
            body.fixed = fixed;
            body.inertia = Vec3::new(0.2, 0.3, 0.4);
            system.add_body(body);
        }
        let (a, b) = (local_a, local_b);
        assert_eq!(chrono_rs_rod(world, 0, 1, a.x, a.y, a.z, b.x, b.y, b.z), 0);
        system.joints.push(Joint::DistanceAt {
            a: 0,
            b: 1,
            local_a,
            local_b,
            length,
            mode: chrono_rs::joints::Mode::Rod,
        });
        assert_eq!(chrono_rs_solver(world, number), 1);
        for _ in 0..20 {
            assert_eq!(chrono_rs_step(world, 0.01), 1);
            system.step(0.01).unwrap();
        }
        let body = &system.bodies()[1];
        let (p, v) = (body.position, body.velocity);
        let got = state(world);
        assert_eq!([got[1], got[2], got[3]], [p.x, p.y, p.z], "solver {number}");
        assert_eq!(
            [got[8], got[9], got[10]],
            [v.x, v.y, v.z],
            "solver {number}"
        );
        // The projected iterations give distinguishable states. A one-row rod
        // has the same exact solution with each of the three Krylov methods.
        if number <= 3 {
            assert!(!ends.contains(&got), "solver {number} steps as another one");
            ends.push(got);
        }
        chrono_rs_destroy(world);
    }
}
