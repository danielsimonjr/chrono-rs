//! ChLinkRSDA replayed against the compiled C++ class (src/tests/rust/link-rsda.sh): the linear law and a torque functor
//! over several full turns of both signs, stiff and not. The rows hold the inputs, so this file and link_rsda.mjs run
//! the same cases.
//!
//! Tolerances, relative above one: 5e-13 for the angles and torques (measured 5.6e-14, native and Wasm); the Jacobians
//! are differences over 1e-8, which multiply the last bits of torques up to 4.6e4 by 1e8: 2e-4 (measured 2.3e-5).
use chrono_rs::{
    joints::LockBodyState,
    json::Value,
    links::{LinkRsda, RsdaSample, RsdaTorque},
    math::{Frame, Quat, Vec3},
    torque_functors::TorqueFunctor,
};
use std::{
    f64::consts::{FRAC_PI_2, TAU},
    rc::Rc,
};

const TOL: f64 = 5e-13;
const JACOBIAN_TOL: f64 = 2e-4;

struct Cubic;
impl RsdaTorque for Cubic {
    fn evaluate(&self, s: &RsdaSample) -> f64 {
        let x = s.angle - s.rest_angle;
        5. * s.time - 4. * x * x * x - 3. * s.velocity * s.velocity.abs()
    }
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}
fn frame(v: &[f64]) -> Frame {
    Frame::new(vec3(v), Quat::new(v[3], v[4], v[5], v[6]))
}
fn body(v: &[f64]) -> LockBodyState {
    LockBodyState {
        velocity: vec3(&v[7..]),
        angular_velocity: vec3(&v[10..]),
        ..LockBodyState::at_rest(frame(v))
    }
}
fn bodies(v: &[f64]) -> [LockBodyState; 2] {
    [body(v), body(&v[13..])]
}

struct Case {
    input: Vec<f64>,
    /// Each update with its matrices (none, or K, R and KRM).
    updates: Vec<(Vec<f64>, Vec<Vec<f64>>)>,
}

fn table() -> (Vec<Case>, Vec<Vec<f64>>) {
    let (mut cases, mut quarter) = (Vec::<Case>::new(), Vec::new());
    for line in include_str!("link-rsda.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let row = v[2..].to_vec();
        match v[0] as u32 {
            0 => cases.push(Case {
                input: row,
                updates: vec![],
            }),
            1 => cases.last_mut().unwrap().updates.push((row, vec![])),
            5 => quarter.push(row),
            _ => {
                let last = cases.last_mut().unwrap().updates.last_mut().unwrap();
                last.1.push(row);
            }
        }
    }
    assert_eq!((cases.len(), quarter.len()), (6, 3));
    assert!(cases.iter().all(|c| c.updates.len() == 25));
    (cases, quarter)
}

fn link(v: &[f64], compiled: bool) -> LinkRsda {
    let mut l = LinkRsda::new();
    l.set_compiled_quirks(compiled);
    assert_eq!(l.compiled_quirks(), compiled);
    if v[3] == 1. {
        assert!(l.set_rest_angle(v[4]));
    }
    assert!(l.set_spring_coefficient(v[5]) && l.set_damping_coefficient(v[6]));
    assert!(l.set_actuator_torque(v[7]));
    l.set_num_init_revolutions(v[8] as i32);
    if v[0] == 1. {
        l.register_torque_functor(Some(Rc::new(Cubic)));
    }
    let (f1, f2, start) = (frame(&v[9..]), frame(&v[16..]), bodies(&v[23..]));
    assert!(if v[2] == 0. {
        l.initialize(&start, f1)
    } else {
        l.initialize_frames(&start, v[2] == 1., [f1, f2])
    });
    l
}

fn step(l: &mut LinkRsda, v: &[f64]) {
    l.set_disabled(v[1] == 1.);
    l.set_stiff(v[3] == 1.);
    l.update(v[0], &bodies(&v[4..])).unwrap();
}

fn state(l: &LinkRsda, body1: &LockBodyState, fixed: bool) -> Vec<f64> {
    let mut v = vec![
        l.rest_angle(),
        l.angle(),
        l.deformation(),
        l.velocity(),
        l.torque(),
    ];
    let [f1, f2] = l.frames_rel();
    for f in [l.visual_model_frame(body1), f1, f2] {
        let (p, q) = (f.position, f.rotation);
        v.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    }
    let (turns, last) = l.save_internal_state();
    v.extend([f64::from(l.is_active()), f64::from(turns), last]);
    for t in l.load_residual_f(1.5, [!fixed, true]) {
        v.extend([t.x, t.y, t.z]);
    }
    v
}

fn compare(got: &[f64], want: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let mut worst = 0f64;
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        let error = (g - w).abs() / w.abs().max(1.);
        assert!(error <= tol, "{what} column {i}: {g} against {w}");
        worst = worst.max(error);
    }
    worst
}

#[test]
fn compiled_link_matches_chrono() {
    let (mut worst, mut worst_jacobian) = (0f64, 0f64);
    for (c, case) in table().0.iter().enumerate() {
        let mut l = link(&case.input, true);
        for (i, (v, matrices)) in case.updates.iter().enumerate() {
            step(&mut l, v);
            let got = state(&l, &body(&v[4..]), v[2] == 1.);
            let what = format!("case {c} update {i}");
            worst = worst.max(compare(&got, &v[30..], TOL, &what));
            assert_eq!(l.jacobians().is_some(), case.input[1] == 1.);
            if matrices.len() == 3 {
                let [k, r] = l.jacobians().unwrap();
                let krm = l.load_krm(0.7, 0.3).unwrap();
                for (m, want) in [k, r, &krm].into_iter().zip(matrices) {
                    worst_jacobian = worst_jacobian.max(compare(m, want, JACOBIAN_TOL, &what));
                }
            }
        }
    }
    println!("link-rsda worst {worst:e}, jacobians {worst_jacobian:e}");
}

/// ChLinkRSDA.h: GetAngle is the current angle with its turns, and the functor gets the relative angle of rotation. The
/// angle follows the bodies through every turn, a cubic spring sees it whole, and a link that is no longer stiff has no
/// Jacobians.
#[test]
fn default_angle_and_functor_follow_the_full_turns() {
    let (cases, _) = table();
    let (mut functor_differs, mut turns_differ) = (0, 0);
    for case in &cases {
        let (mut l, mut compiled) = (link(&case.input, false), link(&case.input, true));
        let mut last = l.angle();
        for (v, _) in &case.updates {
            step(&mut l, v);
            step(&mut compiled, v);
            assert!((l.angle() - last).abs() < 3.1, "{} after {last}", l.angle());
            last = l.angle();
            let x = l.deformation();
            assert_eq!(x, l.angle() - l.rest_angle());
            let (rate, time) = (l.velocity(), v[0]);
            let want = if case.input[0] == 1. {
                5. * time - 4. * x * x * x - 3. * rate * rate.abs()
            } else {
                2.5 - 12. * x - 0.7 * rate
            };
            assert!((l.torque() - want).abs() < 1e-12 * want.abs().max(1.));
            let turn = (l.angle() - compiled.angle()) / TAU;
            assert!((turn - turn.round()).abs() < 1e-14);
            turns_differ += usize::from(turn.round() != 0.);
            if case.input[0] == 1. {
                functor_differs += usize::from((l.torque() - compiled.torque()).abs() > 1.);
            }
            if l.stiff() != compiled.stiff() || !l.stiff() {
                assert!(l.jacobians().is_none() && l.load_krm(1., 1.).is_none());
            }
        }
    }
    assert!(functor_differs > 0 && turns_differ > 0);
    // The last update of case 4 is not stiff, and the compiled link keeps its Jacobians.
    let mut compiled = link(&cases[4].input, true);
    cases[4]
        .updates
        .iter()
        .for_each(|u| step(&mut compiled, &u.0));
    assert!(!compiled.stiff() && compiled.jacobians().is_some());
}

/// ChLinkRSDA.cpp, AdjustAngle: three turns move into an angle that comes below zero, and the next update gives back
/// one of them.
#[test]
fn compiled_link_loses_turns_after_three_revolutions() {
    let at = |angle: f64| {
        let q = Quat::from_rotation_vector(Vec3::Z * angle).unwrap();
        [
            LockBodyState::at_rest(Frame::IDENTITY),
            LockBodyState::at_rest(Frame::new(Vec3::ZERO, q)),
        ]
    };
    let run = |turns: i32, compiled: bool| {
        let mut l = LinkRsda::default();
        l.set_compiled_quirks(compiled);
        l.set_num_init_revolutions(turns);
        assert!(l.initialize(&at(0.), Frame::IDENTITY));
        [-0.1, -0.2].map(|a| {
            l.update(0., &at(a)).unwrap();
            l.angle()
        })
    };
    for turns in [-4, -3, 0, 2, 3, 5] {
        let full = TAU * f64::from(turns);
        let [a, b] = run(turns, false);
        assert!((a - full + 0.1).abs() < 1e-14 && (b - full + 0.2).abs() < 1e-14);
        let [a, b] = run(turns, true);
        assert!((a - full + 0.1).abs() < 1e-14);
        let lost = if turns > 2 {
            TAU * f64::from(turns - 2)
        } else {
            0.
        };
        assert!((b - full + 0.2 + lost).abs() < 1e-14, "{turns}: {b}");
    }
}

/// `CalcAngle` takes the arc sine of a product that rounding can make larger than one: the compiled angle of a quarter turn
/// is then not a number.
#[test]
fn a_quarter_turn_has_an_angle() {
    for v in table().1 {
        let at = |q: &[f64]| {
            LockBodyState::at_rest(Frame::new(Vec3::ZERO, Quat::new(q[0], q[1], q[2], q[3])))
        };
        let mut l = LinkRsda::new();
        assert!(l.initialize_frames(&[at(&v), at(&v[4..])], true, [Frame::IDENTITY; 2]));
        assert_eq!(v[8], 1.);
        assert!((l.angle() - FRAC_PI_2).abs() < 3e-8);
    }
}

/// A coaxial link: `dQ/dx` about the axis is the stiffness and `dQ/dv` the damping.
#[test]
fn jacobian_about_the_axis_is_the_stiffness() {
    let bodies = [LockBodyState::at_rest(Frame::IDENTITY); 2];
    let mut l = LinkRsda::new();
    assert!(l.set_spring_coefficient(12.) && l.set_damping_coefficient(0.7));
    l.set_stiff(true);
    assert!(l.set_rest_angle(0.5) && l.initialize(&bodies, Frame::IDENTITY));
    l.update(0., &bodies).unwrap();
    assert_eq!((l.torque(), l.axis()), (6., Vec3::Z));
    assert_eq!(l.generalized_torques(), [Vec3::Z * -6., Vec3::Z * 6.]);
    assert_eq!(
        (
            l.spring_coefficient(),
            l.damping_coefficient(),
            l.actuator_torque()
        ),
        (12., 0.7, 0.)
    );
    let [k, r] = l.jacobians().unwrap();
    for (m, want) in [(k, 12.), (r, 0.7)] {
        for (at, sign) in [((5, 5), -1.), ((5, 11), 1.), ((11, 5), 1.), ((11, 11), -1.)] {
            assert!((m[12 * at.0 + at.1] - sign * want).abs() < 1e-6);
        }
    }
}

#[test]
fn a_chrono_torque_functor_gives_the_linear_law() {
    let (cases, _) = table();
    let case = &cases[4];
    let functor = TorqueFunctor::linear_spring_damper(12., 0.7, 2.5).unwrap();
    let (mut with, mut plain) = (link(&case.input, false), link(&case.input, false));
    with.register_torque_functor(Some(Rc::new(functor.clone())));
    for (v, _) in &case.updates {
        step(&mut with, v);
        step(&mut plain, v);
        assert!((with.torque() - plain.torque()).abs() < 1e-12);
    }
    let json = with.torque_functor().unwrap().export_json();
    assert_eq!(json, Some(functor.to_json()));
    assert!(matches!(json, Some(Value::Object(_))));
    with.register_torque_functor(Some(Rc::new(Cubic)));
    assert!(with.torque_functor().unwrap().export_json().is_none());
    with.register_torque_functor(None);
    assert!(with.torque_functor().is_none());
}

#[test]
fn rejected_input_leaves_the_link_unchanged() {
    let (cases, _) = table();
    let v = &cases[1].updates[4].0;
    let (time, pair) = (v[0], bodies(&v[4..]));
    let mut l = link(&cases[1].input, false);
    step(&mut l, v);
    let read = |l: &LinkRsda| (state(l, &pair[0], false), l.write_archive());
    let before = read(&l);
    for bad in [f64::NAN, f64::INFINITY] {
        assert!(!l.set_rest_angle(bad) && !l.set_spring_coefficient(bad));
        assert!(!l.set_damping_coefficient(bad) && !l.set_actuator_torque(bad));
        assert!(!l.load_internal_state(5, bad));
        assert!(l.update(bad, &pair).is_none());
        let mut moved = pair;
        moved[0].angular_velocity.x = bad;
        assert!(l.update(time, &moved).is_none());
        assert!(!l.initialize(&moved, Frame::IDENTITY));
        assert!(!l.initialize(&pair, Frame::new(Vec3::X * bad, Quat::IDENTITY)));
        assert_eq!(read(&l), before);
    }
    let tilted = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(2., 0., 0., 0.),
    };
    assert!(!l.initialize_frames(&pair, true, [Frame::IDENTITY, tilted]));
    assert!(l.finish(time, &pair, Some(&[1.; 24])).is_none());
    assert!(l.finish(time, &pair, Some(&[f64::NAN; 25])).is_none());
    // Turns that leave 32 bits.
    assert_eq!(read(&l), before);
    for compiled in [false, true] {
        let mut far = LinkRsda::new();
        far.set_compiled_quirks(compiled);
        assert!(far.load_internal_state(i32::MAX, 3.));
        let q = Quat::from_rotation_vector(Vec3::Z * 0.1).unwrap();
        let turned = [
            LockBodyState::at_rest(Frame::IDENTITY),
            LockBodyState::at_rest(Frame::new(Vec3::ZERO, q)),
        ];
        // From 3 rad on, 0.1 rad is not in reach of one update; 5 rad completes a turn.
        assert!(far.load_internal_state(i32::MAX, 5.));
        assert!(far.update(0., &turned).is_none());
        assert_eq!(far.save_internal_state(), (i32::MAX, 5.));
    }
}

/// ArchiveOut and ArchiveIn, and the internal state: a restored link goes on with the same turns.
#[test]
fn archive_and_internal_state_continue_the_turns() {
    for case in &table().0 {
        let mut l = link(&case.input, false);
        case.updates[..12].iter().for_each(|u| step(&mut l, &u.0));
        let bytes = l.write_archive();
        let mut restored = LinkRsda::read_archive(&bytes).unwrap();
        assert_eq!(restored.write_archive(), bytes);
        assert_eq!(
            (restored.angle(), restored.velocity()),
            (l.angle(), l.velocity())
        );
        assert!(restored.torque_functor().is_none());
        let mut internal = link(&case.input, false);
        let (turns, last) = l.save_internal_state();
        assert!(internal.load_internal_state(turns, last));
        if case.input[0] == 1. {
            restored.register_torque_functor(Some(Rc::new(Cubic)));
        }
        for (v, _) in &case.updates[12..] {
            for l in [&mut l, &mut restored, &mut internal] {
                step(l, v);
            }
            let read = |l: &LinkRsda| state(l, &body(&v[4..]), false);
            assert_eq!(read(&restored), read(&l));
            assert_eq!(read(&internal), read(&l));
        }
        for i in 0..bytes.len() {
            let mut bad = bytes.clone();
            bad[i] ^= 1;
            assert!(LinkRsda::read_archive(&bad).is_none(), "byte {i}");
        }
    }
    let mut broken = LinkRsda::new();
    broken.set_broken(true);
    assert!(!broken.is_active() && !broken.compiled_quirks());
}
