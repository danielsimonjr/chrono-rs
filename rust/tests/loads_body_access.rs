//! The accessors of the ChLoadsBody classes on registered loads and bushings, replayed against the compiled classes
//! through 20 steps (scene and row layout: src/tests/rust/loads-body-access.sh): `GetForce`, `GetTorque` and
//! `GetApplicationPoint` of the body loads with their setters between steps, the parameters of four bushings, their
//! absolute frames and wrenches, and the motion that the changed loads give.
use chrono_rs::{
    loads::{BodyLoad, Bushing, Modulation},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
};

const TABLE: &str = include_str!("loads-body-access.csv");
/// The getters return stored values or one product: the same double operations as the C++.
const EXACT: f64 = 1e-15;
/// One step from the compiled state of the row before, and the values that depend on it. The four bushings are stiff,
/// and the compiled step takes their damping matrices R from forward differences of 1e-8 (ChLoad.cpp:449-457). Their
/// entries carry a rounding noise of ε |Q| / δ, which the port, with the same differences of another rounding of Q,
/// cannot reproduce: with |Q| up to 60 N after the frames of B0 change at step 9, that is 1.3e-6 N·s/m, and a step
/// of 0.01 s on 1.5 kg moves a velocity by up to 1e-8 m/s per unit of speed. The largest error measured is 9.2e-8,
/// relative above 1; before step 9, with |Q| near 5 N, it is 6.4e-9.
const STEPPED: f64 = 2.5e-7;
const DT: f64 = 0.01;

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn parameter(rows: &[Vec<f64>], bushing: f64, kind: f64) -> &[f64] {
    &rows
        .iter()
        .find(|r| r[0] == 0. && r[1] == bushing && r[2] == kind)
        .unwrap()[3..]
}

fn v3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// A frame with the quaternion as given: `Frame::new` would normalize it again.
fn frame(v: &[f64]) -> Frame {
    Frame {
        position: v3(v),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
    }
}

fn frame_values(f: Frame) -> [f64; 7] {
    let (p, q) = (f.position, f.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn diagonal(translation: [f64; 3], rotation: [f64; 3]) -> [[f64; 6]; 6] {
    let mut m = [[0.; 6]; 6];
    for i in 0..3 {
        (m[i][i], m[i + 3][i + 3]) = (translation[i], rotation[i]);
    }
    m
}

struct Scene {
    world: System,
    loads: [usize; 3],
    bushings: [usize; 4],
}

fn scene(rows: &[Vec<f64>]) -> Scene {
    let start = rows.iter().find(|r| r[0] == 1. && r[1] == 0.).unwrap();
    let mut world = System::new(Vec3::Z * -9.81);
    let body = |mass: f64, inertia: Vec3, state: &[f64]| {
        let mut b = Body::new(mass, v3(state)).unwrap();
        b.inertia = inertia;
        b.orientation = Quat::new(state[3], state[4], state[5], state[6]);
        b.velocity = v3(&state[7..]);
        b.angular_velocity = v3(&state[10..]);
        b
    };
    world.add_body(body(2., Vec3::new(0.1, 0.2, 0.3), &start[15..28]));
    let mut fixed = Body::new(1., Vec3::X).unwrap();
    fixed.fixed = true;
    world.add_body(fixed);
    world.add_body(body(1.5, Vec3::new(0.05, 0.06, 0.07), &start[28..41]));
    let force = |body, vector, local, point, modulation| BodyLoad {
        body,
        vector,
        local,
        point: Some(point),
        point_local: true,
        reaction: None,
        modulation,
        compiled_frame: None,
    };
    let sine = Modulation::Sine {
        amplitude: 1.5,
        frequency_hz: 5.,
        phase: 0.2,
        shift: 0.,
    };
    let l0 = world
        .add_load(force(
            0,
            Vec3::new(1., -2., 0.5),
            true,
            Vec3::new(0.1, 0.2, -0.3),
            sine,
        ))
        .unwrap();
    let ramp = |intercept, slope| Modulation::Ramp { intercept, slope };
    let l1 = world
        .add_load(force(
            1,
            Vec3::new(0., 0., 3.),
            false,
            Vec3::ZERO,
            ramp(0.5, 2.),
        ))
        .unwrap();
    let l2 = world
        .add_load(BodyLoad {
            point: None,
            ..force(
                2,
                Vec3::new(0.3, 0., -0.2),
                false,
                Vec3::ZERO,
                ramp(1., -20.),
            )
        })
        .unwrap();
    let full = |kind| -> [[f64; 6]; 6] {
        let m = parameter(rows, 3., kind);
        std::array::from_fn(|i| std::array::from_fn(|j| m[6 * i + j]))
    };
    let pairs = [(0, 2), (2, 1), (0, 1), (0, 2)];
    let matrices = [
        (
            diagonal([100., 200., 300.], [0.; 3]),
            diagonal([1., 2., 3.], [0.; 3]),
        ),
        (
            diagonal([150.; 3], [10., 20., 30.]),
            diagonal([1.; 3], [0.1; 3]),
        ),
        (
            diagonal([500., 400., 300.], [0.; 3]),
            diagonal([2.; 3], [0.; 3]),
        ),
        (full(8.), full(9.)),
    ];
    let mut bushings = [0; 4];
    for (k, ((a, b), (stiffness, damping))) in pairs.into_iter().zip(matrices).enumerate() {
        let mut mount =
            Bushing::new(a, b, Frame::IDENTITY, stiffness, damping, world.bodies()).unwrap();
        // The frames that the compiled constructor stored, so that both start from the same bits.
        mount.local_a = frame(parameter(rows, k as f64, 0.));
        mount.local_b = frame(parameter(rows, k as f64, 1.));
        if k == 2 {
            mount.yield_force = Some(Vec3::new(60., 60., 60.));
        }
        if k == 3 {
            mount.preload = [0.2, -0.1, 0.3, 0.01, 0.02, -0.03];
            mount.neutral = Frame::new(
                Vec3::new(0.01, -0.02, 0.005),
                Quat::from_axis_angle(Vec3::Y, 0.05),
            );
        }
        // Each bushing of the scene is stiff: the compiled update leaves Q and the stored wrench at the last
        // forward difference.
        mount.compiled_quirks = true;
        bushings[k] = world.add_bushing(mount).unwrap();
    }
    Scene {
        world,
        loads: [l0, l1, l2],
        bushings,
    }
}

fn close(label: &str, got: &[f64], want: &[f64], tolerance: f64) -> f64 {
    assert_eq!(got.len(), want.len(), "{label}");
    let mut worst: f64 = 0.;
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        // Relative above 1: the wrenches of the bushings reach 14 N.
        let error = (g - w).abs() / w.abs().max(1.);
        assert!(error <= tolerance, "{label}[{i}]: {g} vs {w}");
        worst = worst.max(error);
    }
    worst
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn bushing_parameters_read_back_as_the_compiled_getters() {
    let rows = rows();
    let s = scene(&rows);
    let get = |k: usize| s.world.bushing(s.bushings[k]).unwrap();
    for k in 0..4 {
        let b = get(k);
        close(
            "GetApplicationFrameA",
            &frame_values(b.local_a),
            parameter(&rows, k as f64, 0.),
            EXACT,
        );
        close(
            "GetApplicationFrameB",
            &frame_values(b.local_b),
            parameter(&rows, k as f64, 1.),
            EXACT,
        );
        close(
            "GetBodyA GetBodyB",
            &[b.a as f64, b.b as f64],
            parameter(&rows, k as f64, 2.),
            0.,
        );
    }
    let diag = |m: &[[f64; 6]; 6], from: usize| {
        [m[from][from], m[from + 1][from + 1], m[from + 2][from + 2]]
    };
    // ChLoadBodyBodyBushingSpherical::GetStiffness and GetDamping.
    close(
        "spherical stiffness",
        &diag(&get(0).stiffness, 0),
        parameter(&rows, 0., 3.),
        0.,
    );
    close(
        "spherical damping",
        &diag(&get(0).damping, 0),
        parameter(&rows, 0., 4.),
        0.,
    );
    // ChLoadBodyBodyBushingPlastic: GetStiffness, GetDamping and GetYield.
    close(
        "plastic stiffness",
        &diag(&get(2).stiffness, 0),
        parameter(&rows, 2., 3.),
        0.,
    );
    close(
        "plastic damping",
        &diag(&get(2).damping, 0),
        parameter(&rows, 2., 4.),
        0.,
    );
    close(
        "GetYield",
        &xyz(get(2).yield_force.unwrap()),
        parameter(&rows, 2., 5.),
        0.,
    );
    // ChLoadBodyBodyBushingMate: GetRotationalStiffness and GetRotationalDamping.
    close(
        "mate stiffness",
        &diag(&get(1).stiffness, 0),
        parameter(&rows, 1., 3.),
        0.,
    );
    close(
        "mate damping",
        &diag(&get(1).damping, 0),
        parameter(&rows, 1., 4.),
        0.,
    );
    close(
        "GetRotationalStiffness",
        &diag(&get(1).stiffness, 3),
        parameter(&rows, 1., 6.),
        0.,
    );
    close(
        "GetRotationalDamping",
        &diag(&get(1).damping, 3),
        parameter(&rows, 1., 7.),
        0.,
    );
    // ChLoadBodyBodyBushingGeneric: GetStiffnessMatrix, GetDampingMatrix, GetNeutralForce and GetNeutralTorque.
    let flat = |m: &[[f64; 6]; 6]| m.iter().flatten().copied().collect::<Vec<_>>();
    close(
        "GetStiffnessMatrix",
        &flat(&get(3).stiffness),
        parameter(&rows, 3., 8.),
        0.,
    );
    close(
        "GetDampingMatrix",
        &flat(&get(3).damping),
        parameter(&rows, 3., 9.),
        0.,
    );
    close(
        "GetNeutralForce",
        &get(3).preload[..3],
        parameter(&rows, 3., 10.),
        0.,
    );
    close(
        "GetNeutralTorque",
        &get(3).preload[3..],
        parameter(&rows, 3., 11.),
        0.,
    );
}

/// The getters of one step row against the port, with the setters of the generator applied before steps 5, 6, 8
/// and 9. Returns the largest errors of the getters and of the stepped values.
fn replay() -> (f64, f64) {
    let rows = rows();
    let mut s = scene(&rows);
    let [l0, l1, l2] = s.loads;
    let (mut exact, mut stepped) = (0f64, 0f64);
    let mut previous: Option<&Vec<f64>> = None;
    for row in rows.iter().filter(|r| r[0] == 1.) {
        let step = row[1] as usize;
        if step > 0 {
            let w = &mut s.world;
            // Each step starts from the compiled state of the row before: the finite-difference damping of the
            // compiled bushings carries a noise of ε |Q| / δ, which a free run would integrate.
            let before = previous.as_ref().unwrap();
            for (k, &id) in [0usize, 2].iter().enumerate() {
                let state = &before[15 + 13 * k..28 + 13 * k];
                let b = w.body_mut(id).unwrap();
                b.position = v3(state);
                b.orientation = Quat::new(state[3], state[4], state[5], state[6]);
                b.velocity = v3(&state[7..]);
                b.angular_velocity = v3(&state[10..]);
            }
            w.step(DT).unwrap();
            // The compiled step loads the Q of the last update, which ran at the end of the step before: a setter
            // called before step n changes the motion from step n + 1. The port applies it in the next step
            // (setters_act_in_the_next_step), so the replay calls each setter after its step.
            match step {
                5 => w
                    .set_body_load_force(l0, Vec3::new(-0.5, 1., 2.), false)
                    .unwrap(),
                6 => w
                    .set_body_load_torque(l2, Vec3::new(0., 0.4, 0.1), true)
                    .unwrap(),
                8 => w
                    .set_body_load_application_point(l0, Vec3::new(0.05, -0.1, 0.2), false)
                    .unwrap(),
                9 => w
                    .set_bushing_application_frames(
                        s.bushings[0],
                        Frame::new(Vec3::new(0.2, 0.1, 0.), Quat::from_axis_angle(Vec3::Z, 0.1)),
                        Frame::new(
                            Vec3::new(-0.3, -0.2, 0.1),
                            Quat::from_axis_angle(Vec3::X, -0.1),
                        ),
                    )
                    .unwrap(),
                _ => {}
            }
        }
        let w = &s.world;
        stepped = stepped.max(close("time", &[w.time()], &row[2..3], 1e-15));
        // GetForce of a modulated load: the compiled scale is 1 before the first update of the system.
        let scale = if step == 0 {
            1. / 1.5 / (0.2f64).sin()
        } else {
            1.
        };
        let f0 = w.body_load_force(l0).unwrap() * scale;
        exact = exact.max(close(
            &format!("L0 GetForce {step}"),
            &xyz(f0),
            &row[3..6],
            EXACT,
        ));
        let (point, _) = w.body_load_application_point(l0).unwrap();
        exact = exact.max(close("L0 GetApplicationPoint", &xyz(point), &row[6..9], 0.));
        // The fixed body keeps the scale 1 whatever the ramp gives.
        exact = exact.max(close(
            "L1 GetForce",
            &xyz(w.body_load_force(l1).unwrap()),
            &row[9..12],
            EXACT,
        ));
        let torque = w.body_load_torque(l2).unwrap();
        exact = exact.max(close(
            &format!("L2 GetTorque {step}"),
            &xyz(torque),
            &row[12..15],
            2. * EXACT,
        ));
        for (k, &id) in [0usize, 2].iter().enumerate() {
            let b = &w.bodies()[id];
            let q = b.orientation;
            let state = [
                xyz(b.position).as_slice(),
                &[q.w, q.x, q.y, q.z],
                &xyz(b.velocity),
                &xyz(b.angular_velocity),
            ]
            .concat();
            let at = 15 + 13 * k;
            stepped = stepped.max(close(
                &format!("body {id} step {step}"),
                &state,
                &row[at..at + 13],
                STEPPED,
            ));
        }
        let mut at = 41;
        if step == 0 {
            // Before the first update the compiled bushings hold their default values: identity frames and a zero
            // wrench. The port evaluates them at the state, as the header documents ("last computed").
            for k in 0..4 {
                let n = if k == 2 { 23 } else { 20 };
                let mut idle = vec![0.; n];
                (idle[3], idle[10]) = (1., 1.);
                close(
                    "bushing before the first update",
                    &row[at..at + n],
                    &idle,
                    0.,
                );
                at += n;
            }
            assert_eq!(at, row.len());
            previous = Some(row);
            continue;
        }
        for (k, &id) in s.bushings.iter().enumerate() {
            let bushing = w.bushing(id).unwrap();
            let [a, b] = bushing.absolute_frames(w.bodies()).unwrap();
            let response = bushing.response(w.bodies()).unwrap();
            let mut got = [frame_values(a), frame_values(b)].concat();
            // GetForce and GetTorque: the wrench on B in its attachment axes.
            got.extend_from_slice(&response.wrench);
            if k == 2 {
                // GetPlasticDeformation.
                got.extend_from_slice(&xyz(bushing.plastic));
            }
            let n = got.len();
            stepped = stepped.max(close(
                &format!("bushing {k} step {step}"),
                &got,
                &row[at..at + n],
                STEPPED,
            ));
            at += n;
        }
        assert_eq!(at, row.len());
        previous = Some(row);
    }
    (exact, stepped)
}

#[test]
fn registered_loads_and_bushings_follow_the_compiled_accessors() {
    let (exact, stepped) = replay();
    eprintln!("largest error: getters {exact:e}, stepped {stepped:e}");
}

#[test]
fn the_documented_force_before_the_first_update_is_the_modulated_one() {
    let rows = rows();
    let s = scene(&rows);
    // ChLoadBodyForce::GetForce returns the current force: base times the modulation at t = 0, 1.5 sin(0.2).
    let f = s.world.body_load_force(s.loads[0]).unwrap();
    let k = 1.5 * (0.2f64).sin();
    assert_eq!(xyz(f), [k, -2. * k, 0.5 * k]);
    assert_eq!(s.world.body_load_torque(s.loads[0]), None);
    assert_eq!(s.world.body_load_force(s.loads[2]), None);
    assert_eq!(s.world.body_load_application_point(s.loads[2]), None);
    assert_eq!(s.world.body_load_force(99), None);
}

#[test]
fn rejected_setters_leave_the_loads_and_bushings_unchanged() {
    let rows = rows();
    let mut s = scene(&rows);
    let [l0, _, l2] = s.loads;
    let before = (
        *s.world.body_load(l0).unwrap(),
        *s.world.body_load(l2).unwrap(),
    );
    let w = &mut s.world;
    assert_eq!(
        w.set_body_load_force(l2, Vec3::X, true),
        None,
        "a torque load has no force"
    );
    assert_eq!(w.set_body_load_application_point(l2, Vec3::X, true), None);
    assert_eq!(
        w.set_body_load_torque(l0, Vec3::X, true),
        None,
        "a force load has no torque"
    );
    assert_eq!(
        w.set_body_load_force(l0, Vec3::new(f64::NAN, 0., 0.), true),
        None
    );
    assert_eq!(
        w.set_body_load_application_point(l0, Vec3::new(0., f64::INFINITY, 0.), true),
        None
    );
    assert_eq!(
        w.set_body_load_torque(l2, Vec3::new(0., 0., f64::NAN), true),
        None
    );
    assert_eq!(w.set_body_load_force(7, Vec3::X, true), None);
    assert_eq!(
        (*w.body_load(l0).unwrap(), *w.body_load(l2).unwrap()),
        before
    );
    let mount = w.bushing(s.bushings[0]).unwrap().clone();
    let good = Frame::IDENTITY;
    let bad = [
        frame(&[f64::NAN, 0., 0., 1., 0., 0., 0.]),
        frame(&[0., 0., 0., 2., 0., 0., 0.]),
        frame(&[0., 0., 0., 0., 0., 0., 0.]),
    ];
    for frame in bad {
        assert_eq!(
            w.set_bushing_application_frames(s.bushings[0], frame, good),
            None
        );
        assert_eq!(
            w.set_bushing_application_frames(s.bushings[0], good, frame),
            None
        );
    }
    assert_eq!(w.set_bushing_application_frames(9, good, good), None);
    assert_eq!(w.bushing(s.bushings[0]).unwrap(), &mount);
    // An accepted change takes effect, a further rejection keeps it.
    w.set_body_load_force(l0, Vec3::Y, false).unwrap();
    let load = w.body_load(l0).unwrap();
    assert_eq!((load.vector, load.local), (Vec3::Y, false));
}

/// CompiledQuirks::cached_loads: a free run of the 20 steps with each setter called before the step, where the generator
/// calls it, follows the compiled bodies. Without the quirk the setters act one step early. The errors of
/// the steps add up to at most twice the bound of one step (measured 3.1e-7).
#[test]
fn cached_loads_take_the_setters_where_the_compiled_system_does() {
    let rows = rows();
    let run = |cached: bool| {
        let mut s = scene(&rows);
        let [l0, _, l2] = s.loads;
        s.world
            .set_compiled_quirks(chrono_rs::physics::CompiledQuirks {
                cached_loads: cached,
                ..Default::default()
            });
        let mut worst: f64 = 0.;
        for row in rows.iter().filter(|r| r[0] == 1. && r[1] > 0.) {
            let w = &mut s.world;
            match row[1] as usize {
                5 => w.set_body_load_force(l0, Vec3::new(-0.5, 1., 2.), false),
                6 => w.set_body_load_torque(l2, Vec3::new(0., 0.4, 0.1), true),
                8 => w.set_body_load_application_point(l0, Vec3::new(0.05, -0.1, 0.2), false),
                9 => w.set_bushing_application_frames(
                    s.bushings[0],
                    Frame::new(Vec3::new(0.2, 0.1, 0.), Quat::from_axis_angle(Vec3::Z, 0.1)),
                    Frame::new(
                        Vec3::new(-0.3, -0.2, 0.1),
                        Quat::from_axis_angle(Vec3::X, -0.1),
                    ),
                ),
                _ => Some(()),
            }
            .unwrap();
            w.step(DT).unwrap();
            for (k, id) in [0usize, 2].into_iter().enumerate() {
                let b = &w.bodies()[id];
                let q = b.orientation;
                let got = [
                    xyz(b.position).as_slice(),
                    &[q.w, q.x, q.y, q.z],
                    &xyz(b.velocity),
                    &xyz(b.angular_velocity),
                ]
                .concat();
                for (g, c) in got.iter().zip(&row[15 + 13 * k..28 + 13 * k]) {
                    worst = worst.max((g - c).abs() / c.abs().max(1.));
                }
            }
        }
        worst
    };
    let worst = run(true);
    eprintln!("free run: largest error {worst:e}");
    assert!(worst <= 2. * STEPPED, "{worst:e}");
    assert!(run(false) > 1e-2);
}

/// The port applies a setter in the next step; the compiled class applies it one step later (see the replay).
#[test]
fn setters_act_in_the_next_step() {
    let mut w = System::new(Vec3::ZERO);
    let body = w.add_body(Body::new(2., Vec3::ZERO).unwrap());
    let load = w
        .add_load(BodyLoad {
            body,
            vector: Vec3::X,
            local: false,
            point: Some(Vec3::ZERO),
            point_local: true,
            reaction: None,
            modulation: Modulation::Constant(1.),
            compiled_frame: None,
        })
        .unwrap();
    w.step(0.5).unwrap();
    assert_eq!(w.bodies()[body].velocity, Vec3::new(0.25, 0., 0.));
    w.set_body_load_force(load, Vec3::new(0., 4., 0.), false)
        .unwrap();
    w.step(0.5).unwrap();
    assert_eq!(w.bodies()[body].velocity, Vec3::new(0.25, 1., 0.));
    assert_eq!(xyz(w.body_load_force(load).unwrap()), [0., 4., 0.]);
}

/// `SupportsCheckpoint` of the body loads and the bushings: a checkpoint keeps the changed loads, the frames set on a
/// bushing and the plastic history, and the restored system steps as the original one.
#[test]
fn checkpoints_keep_changed_loads_and_bushings() {
    let rows = rows();
    let mut s = scene(&rows);
    let w = &mut s.world;
    w.set_body_load_force(s.loads[0], Vec3::new(-0.5, 1., 2.), false)
        .unwrap();
    w.set_body_load_torque(s.loads[2], Vec3::new(0., 0.4, 0.1), true)
        .unwrap();
    w.set_bushing_application_frames(
        s.bushings[0],
        Frame::new(Vec3::new(0.2, 0.1, 0.), Quat::from_axis_angle(Vec3::Z, 0.1)),
        Frame::new(Vec3::new(-0.3, -0.2, 0.1), Quat::IDENTITY),
    )
    .unwrap();
    for _ in 0..3 {
        w.step(DT).unwrap();
    }
    let saved = w.checkpoint().unwrap();
    let mut copy = System::from_checkpoint(&saved).unwrap();
    for (k, &l) in s.loads.iter().enumerate() {
        assert_eq!(copy.body_load(l), w.body_load(l), "load {k}");
    }
    for &b in &s.bushings {
        assert_eq!(copy.bushing(b), w.bushing(b));
    }
    for _ in 0..3 {
        w.step(DT).unwrap();
        copy.step(DT).unwrap();
    }
    for (a, b) in w.bodies().iter().zip(copy.bodies()) {
        assert_eq!((a.position, a.velocity), (b.position, b.velocity));
    }
}

/// `SetStiffness`, `SetDamping`, `SetRotationalStiffness`, `SetRotationalDamping`, `SetStiffnessMatrix`,
/// `SetDampingMatrix`, `SetNeutralForce`, `SetNeutralTorque` and `SetYield` on a registered bushing: the changed system
/// steps bit for bit as one built with the new values, whose steps the replay compares with the compiled classes.
#[test]
fn a_changed_bushing_law_steps_as_one_built_with_it() {
    let rows = rows();
    let mut built = scene(&rows);
    let mut changed = scene(&rows);
    let mut plain = scene(&rows);
    for (k, &id) in built.bushings.iter().enumerate() {
        let law = built.world.bushing(id).unwrap().clone();
        // Start from another law in the same class: half the coefficients, no preload and twice the limit.
        let half = |m: [[f64; 6]; 6]| m.map(|r| r.map(|v| 0.5 * v));
        let set = |w: &mut System, b: &Bushing| {
            w.set_bushing_law(
                id,
                b.stiffness,
                b.damping,
                b.neutral,
                b.preload,
                b.yield_force,
            )
        };
        let mut other = law.clone();
        (other.stiffness, other.damping) = (half(law.stiffness), half(law.damping));
        (other.neutral, other.preload) = (Frame::IDENTITY, [0.; 6]);
        other.yield_force = law.yield_force.map(|y| y * 2.);
        for w in [&mut changed.world, &mut plain.world] {
            set(w, &other).unwrap();
            assert_eq!(w.bushing(id), Some(&other), "bushing {k}");
        }
        set(&mut changed.world, &law).unwrap();
        assert_eq!(changed.world.bushing(id), Some(&law), "bushing {k}");
    }
    for s in [&mut built, &mut changed, &mut plain] {
        for _ in 0..5 {
            s.world.step(DT).unwrap();
        }
    }
    let state = |s: &Scene| -> Vec<_> {
        let bodies = s.world.bodies();
        bodies.iter().map(|b| (b.position, b.velocity)).collect()
    };
    assert_eq!(state(&built), state(&changed));
    assert_ne!(state(&built), state(&plain));
}

/// A plastic bushing keeps its history through a new law, and a refused law changes nothing.
#[test]
fn a_bushing_law_keeps_the_plastic_history_and_refuses_invalid_values() {
    let mut w = System::new(Vec3::ZERO);
    let mut fixed = Body::new(1., Vec3::ZERO).unwrap();
    fixed.fixed = true;
    let a = w.add_body(fixed);
    let b = w.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let (k, r) = (diagonal([100.; 3], [0.; 3]), diagonal([1.; 3], [0.; 3]));
    let mut mount = Bushing::new(a, b, Frame::IDENTITY, k, r, w.bodies()).unwrap();
    mount.yield_force = Some(Vec3::new(1., 1., 1.));
    let id = w.add_bushing(mount).unwrap();
    w.body_mut(b).unwrap().position = Vec3::X * 0.5;
    w.step(0.001).unwrap();
    let yielded = w.bushing(id).unwrap().clone();
    assert!(yielded.plastic.x < -0.4, "{:?}", yielded.plastic);
    let limit = Some(Vec3::new(2., 3., 4.));
    w.set_bushing_law(id, k, r, Frame::IDENTITY, [0.; 6], limit)
        .unwrap();
    let now = w.bushing(id).unwrap().clone();
    assert_eq!((now.plastic, now.yield_force), (yielded.plastic, limit));
    let mut nan = k;
    nan[2][2] = f64::NAN;
    let mut coupled = k;
    coupled[0][1] = 1.;
    let one = Frame::IDENTITY;
    let bad = frame(&[0., 0., 0., 2., 0., 0., 0.]);
    assert_eq!(w.set_bushing_law(id, nan, r, one, [0.; 6], limit), None);
    assert_eq!(w.set_bushing_law(id, k, nan, one, [0.; 6], limit), None);
    assert_eq!(w.set_bushing_law(id, coupled, r, one, [0.; 6], limit), None);
    assert_eq!(w.set_bushing_law(id, k, r, bad, [0.; 6], limit), None);
    let mut torque = [0.; 6];
    torque[3] = 1.;
    assert_eq!(w.set_bushing_law(id, k, r, one, torque, limit), None);
    assert_eq!(w.set_bushing_law(id, k, r, one, [0.; 6], None), None);
    let zero = Some(Vec3::ZERO);
    assert_eq!(w.set_bushing_law(id, k, r, one, [0.; 6], zero), None);
    assert_eq!(w.set_bushing_law(id + 1, k, r, one, [0.; 6], limit), None);
    assert_eq!(w.bushing(id), Some(&now));
}
