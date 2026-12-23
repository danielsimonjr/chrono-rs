//! ChLoadBodyBodyTorque between two free bodies (`BodyLoad::body_body_torque`). With `compiled_quirks` the load replays
//! the compiled class of src/tests/rust/loads-body-torque.sh, where the torque turns with `R_B(t) R_B0^T` from the
//! rotation of body B when the load was made (ChLoadsBody.cpp:304, :333, :385): local and world torques, with B as
//! made and with B turned after the load is made. Tolerance, declared before the comparison: 1e-11 relative to the
//! larger of one and the expected value. The default applies the torque as documented, in the axes of B or in world
//! axes, which a closed form checks.
use chrono_rs::{
    loads::{BodyLoad, Modulation},
    math::{Quat, Vec3},
    physics::{Body, System},
};

const CSV: &str = include_str!("loads-body-torque.csv");
const TOLERANCE: f64 = 1e-11;
const TORQUE: Vec3 = Vec3::new(0.3, -0.2, 0.5);

fn world() -> System {
    let mut w = System::new(Vec3::ZERO);
    let mut a = Body::new(2., Vec3::ZERO).unwrap();
    a.inertia = Vec3::new(0.2, 0.3, 0.4);
    w.add_body(a);
    let mut b = Body::new(3., Vec3::X).unwrap();
    b.inertia = Vec3::new(0.5, 0.4, 0.3);
    b.orientation = Quat::from_axis_angle(Vec3::new(1., 1., 1.).normalized(), 0.6);
    w.add_body(b);
    w
}

/// The world of a scene, with the load and the motion at the start.
fn scene(index: usize, compiled_quirks: bool) -> System {
    let mut w = world();
    let local = index.is_multiple_of(2);
    let load = BodyLoad::body_body_torque(
        0,
        1,
        TORQUE,
        local,
        Modulation::Constant(1.),
        compiled_quirks,
        w.bodies(),
    );
    w.add_load(load.unwrap()).unwrap();
    let b = w.body_mut(1).unwrap();
    if index >= 2 {
        b.orientation = Quat::from_axis_angle(Vec3::Y, 0.4) * b.orientation;
    }
    b.angular_velocity = Vec3::new(1., -0.5, 2.);
    w.body_mut(0).unwrap().angular_velocity = Vec3::new(0.2, 0.1, -0.3);
    w
}

fn state(w: &System, expected: &[f64]) -> Vec<f64> {
    let mut out = vec![w.time()];
    for (k, b) in w.bodies().iter().enumerate() {
        let q = b.orientation;
        let s = if q.w * expected[1 + 7 * k] < 0. {
            -1.
        } else {
            1.
        };
        out.extend([q.w, q.x, q.y, q.z].map(|x| s * x));
        out.extend([
            b.angular_velocity.x,
            b.angular_velocity.y,
            b.angular_velocity.z,
        ]);
    }
    out
}

#[test]
fn compiled_quirks_replay_the_compiled_torque() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 400);
    let mut worst = 0f64;
    for index in 0..4 {
        let mut w = scene(index, true);
        let mut documented = scene(index, false);
        let mut gap = 0f64;
        for v in rows.iter().filter(|v| v[0] as usize == index) {
            w.step(5e-3).unwrap();
            documented.step(5e-3).unwrap();
            let expected = &v[2..];
            for (i, (a, e)) in state(&w, expected).iter().zip(expected).enumerate() {
                let error = (a - e).abs() / e.abs().max(1.);
                worst = worst.max(error);
                assert!(
                    error < TOLERANCE,
                    "scene {index} step {} field {i}: {a} vs {e}",
                    v[1]
                );
            }
            let other = state(&documented, expected);
            gap = gap.max(
                other
                    .iter()
                    .zip(expected)
                    .map(|(a, e)| (a - e).abs())
                    .fold(0., f64::max),
            );
        }
        // B starts turned, so the documented torque gives another motion.
        assert!(gap > 1e-3, "scene {index}: {gap}");
    }
    println!(
        "loads-body-torque: {} samples, largest error {worst:e}",
        rows.len()
    );
}

/// The default applies a local torque in the axes of B and a world torque as given: one step of a body at rest, whose
/// angular velocity after `dt` is `dt I^-1 R^T T` in the body frame, and the opposite on A.
#[test]
fn documented_torque_axes() {
    let dt = 1e-3;
    for local in [true, false] {
        let mut w = world();
        let rb = w.bodies()[1].orientation;
        let load = BodyLoad::body_body_torque(
            0,
            1,
            TORQUE,
            local,
            Modulation::Constant(1.),
            false,
            w.bodies(),
        );
        w.add_load(load.unwrap()).unwrap();
        w.step(dt).unwrap();
        let world_torque = if local { rb.rotate(TORQUE) } else { TORQUE };
        for (k, (torque, inertia)) in [
            (-world_torque, Vec3::new(0.2, 0.3, 0.4)),
            (world_torque, Vec3::new(0.5, 0.4, 0.3)),
        ]
        .into_iter()
        .enumerate()
        {
            let q = w.bodies()[k].orientation;
            let spin = q.conjugate().rotate(w.bodies()[k].angular_velocity);
            let start = if k == 0 { Quat::IDENTITY } else { rb };
            let t = start.conjugate().rotate(torque);
            let expected = Vec3::new(t.x / inertia.x, t.y / inertia.y, t.z / inertia.z) * dt;
            assert!(
                (spin - expected).norm() < 1e-12,
                "{local} body {k}: {spin:?} vs {expected:?}"
            );
        }
    }
}

#[test]
fn rejects_bad_torque_pairs() {
    let w = world();
    let bodies = w.bodies();
    let make = |a, b, t: Vec3, q| {
        BodyLoad::body_body_torque(a, b, t, true, Modulation::Constant(1.), q, bodies)
    };
    for quirks in [false, true] {
        assert!(make(1, 1, TORQUE, quirks).is_none());
        assert!(make(0, 2, TORQUE, quirks).is_none());
        assert!(make(2, 0, TORQUE, quirks).is_none());
        assert!(make(0, 1, Vec3::new(f64::NAN, 0., 0.), quirks).is_none());
    }
    // A compiled frame is only for a torque pair.
    let mut load = make(0, 1, TORQUE, true).unwrap();
    load.reaction = None;
    assert!(!load.valid(bodies));
    let mut load = make(0, 1, TORQUE, true).unwrap();
    load.compiled_frame = Some(Quat::new(2., 0., 0., 0.));
    assert!(!load.valid(bodies));
}

/// A checkpoint keeps the compiled frame, and the restored world steps on identically.
#[test]
fn checkpoint_keeps_the_compiled_frame() {
    for quirks in [false, true] {
        let mut w = scene(2, quirks);
        w.step(5e-3).unwrap();
        let mut restored = System::from_checkpoint(&w.checkpoint().unwrap()).unwrap();
        w.step(5e-3).unwrap();
        restored.step(5e-3).unwrap();
        assert_eq!(
            w.bodies()[1].angular_velocity,
            restored.bodies()[1].angular_velocity
        );
        assert_eq!(w.bodies()[1].orientation, restored.bodies()[1].orientation);
    }
}
