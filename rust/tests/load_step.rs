//! Custom loads in the rigid step (System::add_custom_load), replayed against a ChLoadContainer of a ChSystemNSC with
//! EULER_IMPLICIT_LINEARIZED and ChSolverSparseLU (scenes and row layout: src/tests/rust/load-step.sh): the added mass,
//! gyroscopic damping and inertial stiffness of ChLoadBodyInertia, and stiff ChLoadCustom / ChLoadCustomMultiple loads
//! with finite-difference Jacobians, in the system matrix of each step.
use chrono_rs::{
    loads::{
        BodyInertiaLoad, BodyLoadable, CenterSpringLoad, HydrodynamicLoad, LoadCustom, LoadModel,
        PairSpringLoad, MAX_SYSTEM_LOADS,
    },
    math::{Quat, Vec3},
    physics::{Body, System},
    quaternion_rate::QuaternionRate,
    tdpf::added_mass::{AddedMass, AddedMassFrame},
};

const TABLE: &str = include_str!("load-step.csv");
const DT: f64 = 0.01;
/// One step from the compiled state of the row before, relative above 1. The inertia load alone (variant 1, analytic
/// Jacobians) matches to 9.2e-14. The springs of variants 0 and 2 take forward differences of 1e-8 with the
/// compiled Q left at the last one; the angular velocity of body 1 then differs by up to 1e-9 rad/s (2.5e-12 m in a
/// position), and the accelerations, velocity differences over 0.01 s, by up to 1.03e-7 (body 1, step 17).
const TOLERANCE: [f64; 3] = [2.5e-7, 2.5e-13, 2.5e-7];

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn v3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// Set a body to the 19 values of a row: position, quaternion, velocity, angular velocity, acceleration and angular
/// acceleration (world axes).
fn set_state(body: &mut Body, s: &[f64]) {
    body.position = v3(s);
    body.orientation = Quat::new(s[3], s[4], s[5], s[6]);
    body.velocity = v3(&s[7..]);
    body.angular_velocity = v3(&s[10..]);
    body.acceleration = v3(&s[13..]);
    body.angular_acceleration = v3(&s[16..]);
}

fn state(body: &Body) -> Vec<f64> {
    let (p, q, v, w, a, al) = (
        body.position,
        body.orientation,
        body.velocity,
        body.angular_velocity,
        body.acceleration,
        body.angular_acceleration,
    );
    vec![
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, a.x, a.y, a.z, al.x, al.y,
        al.z,
    ]
}

fn custom(world: &System, ids: &[usize], model: Box<dyn LoadModel>, quirks: bool) -> LoadCustom {
    let loadables = ids
        .iter()
        .enumerate()
        .map(|(k, &id)| BodyLoadable::from_body(&world.bodies()[id], 6 * k).unwrap())
        .collect();
    let mut load = LoadCustom::new(loadables, model).unwrap();
    // The compiled ChLoadCustom::ComputeJacobian leaves Q at its last forward difference.
    load.set_compiled_quirks(quirks);
    load
}

fn scene(variant: usize, start: &[f64]) -> System {
    let mut world = System::new(Vec3::Z * -9.81);
    let mut b0 = Body::new(2., Vec3::ZERO).unwrap();
    b0.inertia = Vec3::new(0.1, 0.2, 0.3);
    set_state(&mut b0, &start[3..22]);
    let mut b1 = Body::new(1.5, Vec3::ZERO).unwrap();
    b1.inertia = Vec3::new(0.05, 0.06, 0.07);
    set_state(&mut b1, &start[22..41]);
    let mut b2 = Body::new(1., Vec3::X).unwrap();
    b2.fixed = true;
    world.add_body(b0);
    world.add_body(b1);
    world.add_body(b2);
    if variant != 2 {
        // The compiled inertia load takes its body-axes terms as world ones.
        let mut inertia = BodyInertiaLoad::new(
            Vec3::new(0.05, -0.1, 0.2),
            0.7,
            Vec3::new(0.02, 0.03, 0.04),
            Vec3::new(0.002, -0.001, 0.003),
        )
        .unwrap();
        inertia.compiled_quirks = true;
        let load = custom(&world, &[0], Box::new(inertia), false);
        assert_eq!(world.add_custom_load(&[0], load), Some(0));
    }
    if variant == 0 {
        let fixed =
            BodyInertiaLoad::new(Vec3::X * 0.1, 3., Vec3::new(1., 1., 1.), Vec3::ZERO).unwrap();
        let load = custom(&world, &[2], Box::new(fixed), false);
        world.add_custom_load(&[2], load).unwrap();
    }
    if variant != 1 {
        let spring = CenterSpringLoad {
            rest: Vec3::new(0.3, -0.1, 0.05),
            stiffness: 40.,
            cubic: 900.,
            damping: 3.,
            rotational_stiffness: 5.,
            rotational_damping: 0.2,
        };
        let load = custom(&world, &[1], Box::new(spring), true);
        world.add_custom_load(&[1], load).unwrap();
        let pair = PairSpringLoad {
            rest: Vec3::new(0.2, 0., 0.),
            stiffness: 25.,
            damping: 1.5,
        };
        let load = custom(&world, &[0, 1], Box::new(pair), true);
        world.add_custom_load(&[0, 1], load).unwrap();
    }
    world
}

/// The largest error of each variant, relative above 1, over the steps that restart from the row before.
fn replay(variant: usize) -> f64 {
    let rows: Vec<_> = rows()
        .into_iter()
        .filter(|r| r[0] == variant as f64)
        .collect();
    assert_eq!(rows.len(), 41);
    let mut world = scene(variant, &rows[0]);
    let mut worst: f64 = 0.;
    for (n, pair) in rows.windows(2).enumerate() {
        let (before, after) = (&pair[0], &pair[1]);
        // The compiled step updates the loads (and the inertial stiffness K, which reads the body accelerations) in
        // StateScatter, before StateScatterAcceleration (ChTimestepperImplicit.cpp:593-594): K holds the accelerations
        // of the step before the last one. The port reads the accelerations that the body holds, so each step gets
        // those of the row before the row it starts from (zero at the first two steps).
        let lagged = &rows[n.saturating_sub(1)];
        for k in 0..2 {
            let body = world.body_mut(k).unwrap();
            set_state(body, &before[3 + 19 * k..22 + 19 * k]);
            body.acceleration = v3(&lagged[16 + 19 * k..]);
            // ChFrameMoving keeps the second derivative of the quaternion, which the step leaves from the lagged row;
            // GetAngAccLocal reads it with the new quaternion: 2 (q* q'') (ChFrameMoving.h:199-201).
            let at = &lagged[3 + 19 * k..];
            let rotation = Quat::new(at[3], at[4], at[5], at[6]);
            // Before the first step the compiled body holds a zero second derivative (SetAngVelParent sets only the
            // first one).
            let qddot = if n < 2 {
                Quat::new(0., 0., 0., 0.)
            } else {
                QuaternionRate::from_parent(rotation, v3(&at[10..]), v3(&at[16..]))
                    .unwrap()
                    .dt2()
            };
            let local = (body.orientation.conjugate() * qddot).vector() * 2.;
            body.angular_acceleration = body.orientation.rotate(local);
        }
        world.step(DT).unwrap();
        assert!((world.time() - after[2]).abs() < 1e-15);
        for k in 0..2 {
            let got = state(&world.bodies()[k]);
            for (i, (g, w)) in got.iter().zip(&after[3 + 19 * k..22 + 19 * k]).enumerate() {
                let error = (g - w).abs() / w.abs().max(1.);
                assert!(
                    error <= TOLERANCE[variant],
                    "variant {variant} step {} body {k} [{i}]: {g} vs {w}",
                    after[1]
                );
                worst = worst.max(error);
            }
        }
    }
    worst
}

#[test]
fn custom_loads_step_as_the_compiled_load_container() {
    for variant in 0..3 {
        let worst = replay(variant);
        eprintln!("variant {variant}: largest error {worst:e}");
    }
}

/// Without the custom loads the motion departs from the compiled one: the replay measures the loads.
#[test]
fn the_replay_fails_without_the_loads() {
    let rows = rows();
    let mut world = scene(1, &rows[41]);
    let mut bare = System::new(Vec3::Z * -9.81);
    for b in world.bodies() {
        bare.add_body(b.clone());
    }
    world.step(DT).unwrap();
    bare.step(DT).unwrap();
    let gap = (world.bodies()[0].velocity - bare.bodies()[0].velocity).norm();
    assert!(gap > 1e-3, "{gap}");
    let reference = v3(&rows[42][10..]);
    assert!((world.bodies()[0].velocity - reference).norm() < 1e-9);
}

#[test]
fn custom_loads_are_refused_with_the_system_unchanged() {
    let rows = rows();
    let mut world = scene(1, &rows[41]);
    let inertia = BodyInertiaLoad::new(Vec3::ZERO, 1., Vec3::ZERO, Vec3::ZERO).unwrap();
    let one = custom(&world, &[0], Box::new(inertia), false);
    let pair = PairSpringLoad {
        rest: Vec3::ZERO,
        stiffness: 1.,
        damping: 0.,
    };
    let two = custom(&world, &[0, 1], Box::new(pair), false);
    assert_eq!(
        world.add_custom_load(&[0, 1], one.clone()),
        None,
        "count of loadables"
    );
    assert_eq!(
        world.add_custom_load(&[7], one.clone()),
        None,
        "unknown body"
    );
    assert_eq!(world.add_custom_load(&[], one.clone()), None);
    assert_eq!(
        world.add_custom_load(&[1, 1], two.clone()),
        None,
        "the same body twice"
    );
    assert_eq!(world.add_custom_load(&[0, 1, 2], two), None);
    assert!(world.custom_load(1).is_none());
    assert_eq!(world.custom_load_bodies(0), Some(&[0usize][..]));
    // The stored load updates at the body state: Q of the inertia load is the centrifugal force and gyroscopic torque.
    let load = world.custom_load(0).unwrap();
    assert!(load.jacobians().is_some() && load.q().iter().any(|q| *q != 0.));
    // A system with a load whose model is code has no checkpoint.
    assert!(load.supports_checkpoint() && world.checkpoint().is_some());
    let pair = PairSpringLoad {
        rest: Vec3::ZERO,
        stiffness: 1.,
        damping: 0.,
    };
    let two = custom(&world, &[0, 1], Box::new(pair), false);
    let mut other = world.clone();
    other.add_custom_load(&[0, 1], two).unwrap();
    assert!(other.checkpoint().is_none());
    // A body that a custom load uses stays in the system, as for the other loads.
    assert!(!world.remove_body(0));
    assert!(world.body(0).is_some());
}

/// `ChLoadBodyInertia::SupportsCheckpoint`: a checkpoint of the system stores the load, beside a hydrodynamic load too, and
/// the restored system moves alike.
#[test]
fn a_checkpoint_restores_an_inertia_load() {
    for hydrodynamic in [false, true] {
        let mut world = scene(1, &rows()[41]);
        let tensor = [[0.02, 0.001, 0.], [0.002, 0.03, 0.], [0., 0.003, 0.04]];
        let mut inertia = BodyInertiaLoad::new(OFFSET, 0.7, Vec3::ZERO, Vec3::ZERO).unwrap();
        inertia.set_inertia(tensor).unwrap();
        inertia.stiffness_matrix = false;
        inertia.compiled_quirks = true;
        let load = custom(&world, &[1], Box::new(inertia), true);
        assert_eq!(world.add_custom_load(&[1], load), Some(1));
        if hydrodynamic {
            let blocks = [(0..36).map(|i| f64::from(u8::from(i % 7 == 0))).collect()];
            let mass = AddedMass::new(&blocks, AddedMassFrame::Body).unwrap();
            let load = HydrodynamicLoad {
                mass,
                compiled_quirks: false,
            };
            assert_eq!(world.add_hydrodynamic_load(&[0], load), Some(2));
        }
        for _ in 0..3 {
            world.step(DT).unwrap();
        }
        let saved = world.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.checkpoint().as_ref(), Some(&saved));
        assert_eq!(restored.custom_load_bodies(1), Some(&[1usize][..]));
        let [own, other] = [&world, &restored].map(|w| w.custom_load(1).unwrap());
        assert!(other.compiled_quirks() && own.q() == other.q());
        assert_eq!(own.jacobians().unwrap().k, other.jacobians().unwrap().k);
        for _ in 0..5 {
            world.step(DT).unwrap();
            restored.step(DT).unwrap();
        }
        for (a, b) in world.bodies().iter().zip(restored.bodies()) {
            assert_eq!(state(a), state(b));
        }
        // A cut record and an unknown body are refused.
        let at = saved.windows(4).position(|w| w == b"CL01").unwrap();
        for end in at + 1..saved.len() {
            assert!(System::from_checkpoint(&saved[..end]).is_none(), "{end}");
        }
        let mut bad = saved.clone();
        bad[at + 9] = 200;
        assert!(System::from_checkpoint(&bad).is_none());
    }
}

/// ChLoadBodyInertia on a body turned by `q`, in a scene turned with it, for a step of `dt` without gravity: the linear
/// and angular acceleration over the step, turned back to the axes of the scene.
fn turned(q: Quat, dt: f64, set: impl Fn(&mut BodyInertiaLoad)) -> [Vec3; 2] {
    let mut world = System::new(Vec3::ZERO);
    let mut body = Body::new(2., Vec3::ZERO).unwrap();
    body.inertia = Vec3::new(0.1, 0.2, 0.3);
    body.orientation = q * start();
    (body.velocity, body.angular_velocity) = (q.rotate(V0), q.rotate(W0));
    body.acceleration = q.rotate(Vec3::new(3., -1., 2.));
    body.angular_acceleration = q.rotate(Vec3::new(-4., 5., 1.));
    world.add_body(body);
    let xx = Vec3::new(0.02, 0.03, 0.04);
    let mut inertia = BodyInertiaLoad::new(OFFSET, 0.7, xx, Vec3::ZERO).unwrap();
    set(&mut inertia);
    let load = custom(&world, &[0], Box::new(inertia), false);
    world.add_custom_load(&[0], load).unwrap();
    world.step(dt).unwrap();
    let b = &world.bodies()[0];
    let back = |x: Vec3| q.conjugate().rotate(x);
    [back(b.velocity) - V0, back(b.angular_velocity) - W0].map(|d| d / dt)
}

const V0: Vec3 = Vec3::new(0.4, -0.3, 0.2);
const W0: Vec3 = Vec3::new(1.2, -0.7, 2.5);
const OFFSET: Vec3 = Vec3::new(0.05, -0.1, 0.2);

fn start() -> Quat {
    Quat::from_axis_angle(Vec3::new(1., 2., -1.), 0.8)
}

/// The added mass moves with the body, so a rotation of the whole scene rotates its motion. The compiled class fails
/// this, because it loads body-axes forces as world forces (ChLoadsBody.cpp:221-227).
#[test]
fn the_inertia_load_does_not_depend_on_the_world_axes() {
    let q = Quat::from_axis_angle(Vec3::new(0.3, -1., 0.5), 1.1);
    let gap = |quirks| {
        let run = |q| turned(q, 0.01, |load| load.compiled_quirks = quirks);
        let ([a, al], [b, bl]) = (run(Quat::IDENTITY), run(q));
        (a - b).norm().max((al - bl).norm())
    };
    // Differences of velocities near 3 over 0.01 s: a rounding noise of 1e-13.
    assert!(gap(false) < 1e-11, "{}", gap(false));
    assert!(gap(true) > 0.1, "{}", gap(true));
}

/// Without gravity the center of mass of the body and of the offset mass has no acceleration. The damping matrix is
/// off: the linearized step takes the terms of `R` at the new velocity beside the `Q` at the old one.
#[test]
fn the_offset_mass_keeps_the_linear_momentum() {
    let sum = |quirks| {
        let [a, al] = turned(Quat::IDENTITY, 1e-6, |load| {
            (load.compiled_quirks, load.damping_matrix) = (quirks, false);
        });
        let c = start().rotate(OFFSET);
        (a * 2. + (a + al.cross(c) + W0.cross(W0.cross(c))) * 0.7).norm()
    };
    // The step is of first order in 1e-6 s.
    assert!(sum(false) < 1e-5, "{}", sum(false));
    assert!(sum(true) > 0.1, "{}", sum(true));
}

/// The applied load of a body (ChSystem::GetBodyAppliedForce) holds the `Q` of its custom loads. The steppers and
/// matrices without the `M`, `R` and `K` blocks of a custom load refuse the system in place of dropping the load.
#[test]
fn custom_loads_are_applied_or_refused_everywhere() {
    use chrono_rs::physics::Error;
    use chrono_rs::timestepper::Type;
    let mut world = scene(1, &rows()[41]);
    world.step(DT).unwrap();
    let load = world.custom_load(0).unwrap();
    let applied = world.applied_load(0).unwrap();
    let body = &world.bodies()[0];
    let bare = {
        let (i, w) = (body.inertia, body.direction_to_local(body.angular_velocity));
        -w.cross(Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z))
    };
    let q = load.q();
    assert!(v3(q).norm() > 0.1);
    let weight = Vec3::Z * (-9.81 * body.mass());
    assert!((applied.force - weight - v3(q)).norm() < 1e-13);
    assert!((applied.torque - bare - v3(&q[3..])).norm() < 1e-13);

    let n = 12;
    let failed = Err(Error::ConstraintFailure);
    let mut r = vec![0.; n];
    assert_eq!(world.load_residual_mv(&mut r, &vec![1.; n], 1.), failed);
    assert_eq!(
        world.load_lumped_mass_md(&mut r, 0., 1.),
        Err(Error::ConstraintFailure)
    );
    assert_eq!(r, vec![0.; n]);
    assert_eq!(world.mass_matrix().unwrap_err(), Error::ConstraintFailure);
    assert_eq!(
        world.stiffness_matrix().unwrap_err(),
        Error::ConstraintFailure
    );
    let before = world.bodies()[0].clone();
    for kind in [
        Type::EulerImplicit,
        Type::Hht,
        Type::Newmark,
        Type::RungeKutta,
        Type::Heun,
    ] {
        let mut other = world.clone();
        other.set_timestepper_type(kind).unwrap();
        assert_eq!(other.step(DT), failed, "{kind:?}");
        assert_eq!(other.bodies()[0].velocity, before.velocity, "{kind:?}");
    }
}

/// A load without Jacobians has only `Q`, which every stepper applies.
#[test]
fn a_custom_load_without_jacobians_moves_the_body_in_every_stepper() {
    use chrono_rs::timestepper::Type;
    #[derive(Debug, Clone)]
    struct Push;
    impl LoadModel for Push {
        fn clone_model(&self) -> Box<dyn LoadModel> {
            Box::new(Push)
        }
        fn compute_q(&self, _: &[BodyLoadable], _: &[f64], _: &[f64], q: &mut [f64]) -> Option<()> {
            q[0] = 3.;
            Some(())
        }
    }
    for kind in [
        Type::EulerImplicitLinearized,
        Type::EulerImplicit,
        Type::Hht,
        Type::RungeKutta,
        Type::Heun,
    ] {
        let mut world = System::new(Vec3::ZERO);
        world.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let load = custom(&world, &[0], Box::new(Push), false);
        world.add_custom_load(&[0], load).unwrap();
        world.set_timestepper_type(kind).unwrap();
        for _ in 0..10 {
            world.step(DT).unwrap();
        }
        // 3 N on 2 kg over 0.1 s. HHT starts from a zero acceleration, which its first step weighs with
        // 1 - gamma = 0.3 at alpha = -0.2.
        let expected = if kind == Type::Hht { 0.1455 } else { 0.15 };
        let v = world.bodies()[0].velocity;
        assert!((v - Vec3::X * expected).norm() < 1e-12, "{kind:?}: {v:?}");
    }
}

/// CompiledQuirks::cached_weight: a new item marks the system out of date, so the next step reads the current gravity.
#[test]
fn a_custom_load_marks_the_system_out_of_date() {
    let velocity = |add: bool| {
        let mut world = System::new(Vec3::ZERO);
        world.set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
            cached_weight: true,
            ..Default::default()
        });
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        world.step(DT).unwrap();
        world.gravity = Vec3::Z;
        if add {
            let none = BodyInertiaLoad::new(Vec3::ZERO, 0., Vec3::ZERO, Vec3::ZERO).unwrap();
            let load = custom(&world, &[0], Box::new(none), false);
            world.add_custom_load(&[0], load).unwrap();
        }
        world.step(DT).unwrap();
        world.bodies()[0].velocity.z
    };
    assert_eq!(velocity(false), 0.);
    assert_eq!(velocity(true), DT);
}

/// CompiledQuirks::cached_loads: the free run of 40 steps, without a restart or a given acceleration, follows the compiled one.
/// The errors of the steps add up to at most twice the bound of one step (measured 1.4e-7, 1.5e-13 and 2.5e-7).
#[test]
fn cached_loads_follow_the_compiled_system_in_a_free_run() {
    let run = |variant: usize, cached: bool| {
        let rows: Vec<_> = rows()
            .into_iter()
            .filter(|r| r[0] == variant as f64)
            .collect();
        let mut world = scene(variant, &rows[0]);
        world.set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
            cached_loads: cached,
            ..Default::default()
        });
        let mut worst: f64 = 0.;
        for after in &rows[1..] {
            world.step(DT).unwrap();
            for k in 0..2 {
                let got = state(&world.bodies()[k]);
                for (g, w) in got.iter().zip(&after[3 + 19 * k..22 + 19 * k]) {
                    worst = worst.max((g - w).abs() / w.abs().max(1.));
                }
            }
        }
        worst
    };
    for (variant, tolerance) in TOLERANCE.into_iter().enumerate() {
        let worst = run(variant, true);
        eprintln!("free run {variant}: largest error {worst:e}");
        assert!(
            worst <= 2. * tolerance,
            "variant {variant}: largest error {worst:e}"
        );
    }
    // The inertial stiffness at the accelerations of the start of the step, the default, gives another motion.
    assert!(run(1, false) > 1e-6);
}

/// The analytic case of CompiledQuirks::cached_loads: a force of 1 N on 2 kg changed to 4 N after the first step gives the
/// speeds 0.5 dt (1 + 4 + 4) by default and 0.5 dt (1 + 1 + 4) with the quirk; ForceUpdate or a new item renews the loads.
#[test]
fn a_changed_load_acts_one_step_late_with_cached_loads() {
    let speed = |cached: bool, renew: fn(&mut System)| {
        let mut world = System::new(Vec3::ZERO);
        world.set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
            cached_loads: cached,
            ..Default::default()
        });
        let body = world.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let id = world
            .add_load(chrono_rs::loads::BodyLoad {
                body,
                vector: Vec3::X,
                local: false,
                point: Some(Vec3::ZERO),
                point_local: true,
                reaction: None,
                modulation: chrono_rs::loads::Modulation::Constant(1.),
                compiled_frame: None,
            })
            .unwrap();
        world.step(0.5).unwrap();
        world.set_body_load_force(id, Vec3::X * 4., false).unwrap();
        renew(&mut world);
        world.step(0.5).unwrap();
        world.step(0.5).unwrap();
        world.bodies()[body].velocity.x
    };
    let add = |w: &mut System| {
        w.add_body(Body::new(1., Vec3::X * 5.).unwrap());
    };
    assert_eq!(speed(false, |_| {}), 2.25);
    assert_eq!(speed(true, |_| {}), 1.5);
    assert_eq!(speed(true, System::force_update), 2.25);
    assert_eq!(speed(true, add), 2.25);
}

#[test]
fn a_system_holds_max_system_loads() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let none = BodyInertiaLoad::new(Vec3::ZERO, 1e-3, Vec3::ZERO, Vec3::ZERO).unwrap();
    let load = custom(&world, &[0], Box::new(none), false);
    for i in 0..MAX_SYSTEM_LOADS {
        assert_eq!(world.add_custom_load(&[0], load.clone()), Some(i));
    }
    assert_eq!(world.add_custom_load(&[0], load), None);
    assert!(world.custom_load(MAX_SYSTEM_LOADS).is_none());
    world.step(DT).unwrap();
}
