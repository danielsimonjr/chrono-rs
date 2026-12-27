//! ChLinkTSDA replayed against the compiled C++ class (src/tests/rust/link-tsda.sh): the linear law, a force functor and
//! internal states with an ODE, stiff and not, on two moving bodies. The rows hold the inputs, so this file and
//! link_tsda.mjs run the same cases.
//!
//! Tolerances, absolute: 4e-13 for the kinematics, forces and solver terms of order 100 (measured 4.3e-14, native and
//! Wasm); the Jacobians are differences over 1e-8, which multiply the last bit of a force of order 100 (1.4e-14) by 1e8:
//! 4e-5 (measured 4.3e-6, native and Wasm).
use chrono_rs::{
    joints::LockBodyState,
    json::Value,
    links::{LinkTsda, TsdaForce, TsdaOde, TsdaResponse, TsdaSample},
    math::{Frame, Quat, Vec3},
    tsda::{ForceLaw, Response},
};
use std::sync::Arc;

const TOL: f64 = 4e-13;
const JACOBIAN_TOL: f64 = 4e-5;

struct Cubic;
impl TsdaForce for Cubic {
    fn evaluate(&self, s: &TsdaSample) -> f64 {
        let x = s.length - s.rest_length;
        5. * s.time - 40. * x * x * x - 3. * s.velocity * s.velocity.abs()
    }
    fn export_json(&self) -> Option<Value> {
        Some(Value::Str("cubic".to_owned()))
    }
}

struct OfStates;
impl TsdaForce for OfStates {
    fn evaluate(&self, s: &TsdaSample) -> f64 {
        100. * s.states[0] - 20. * s.velocity
    }
}

struct Coupled(bool);
impl TsdaOde for Coupled {
    fn initial_conditions(&self, _: &LinkTsda) -> Vec<f64> {
        vec![0.3, -0.2]
    }
    fn rhs(&self, s: &TsdaSample) -> Vec<f64> {
        let y = &s.states;
        vec![
            -3. * y[0] + y[1] * s.time + y[0] * y[1],
            2. * y[0] * y[0] - y[1] + s.length * s.velocity,
        ]
    }
    fn jacobian(&self, s: &TsdaSample, f: &[f64]) -> Option<Vec<Vec<f64>>> {
        let y = &s.states;
        self.0.then(|| {
            vec![
                vec![-3. + y[1], s.time + y[0]],
                vec![4. * y[0] + 1000. * f[0], -1.],
            ]
        })
    }
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn body(v: &[f64]) -> LockBodyState {
    LockBodyState {
        position: vec3(v),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
        velocity: vec3(&v[7..]),
        angular_velocity: vec3(&v[10..]),
        acceleration: Vec3::ZERO,
        angular_acceleration: Vec3::ZERO,
    }
}

/// The rows of each case, without their two leading fields.
fn cases() -> Vec<Vec<Vec<f64>>> {
    let mut out: Vec<Vec<Vec<f64>>> = Vec::new();
    for line in include_str!("link-tsda.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] == 0. {
            out.push(Vec::new());
        }
        assert_eq!(v[1] as usize, out.len() - 1);
        out.last_mut().unwrap().push(v[2..].to_vec());
    }
    assert_eq!(out.len(), 11);
    out
}

/// The link of the input row `v` before its update, with the time and the bodies of the update.
fn link(v: &[f64], compiled: bool) -> (LinkTsda, f64, [LockBodyState; 2]) {
    let mut link = LinkTsda::new();
    link.set_compiled_quirks(compiled);
    assert_eq!(link.compiled_quirks(), compiled);
    assert!(!link.stiff());
    if v[4] == 1. {
        assert!(link.set_rest_length(v[5]));
    }
    assert!(link.set_spring_coefficient(v[6]));
    assert!(link.set_damping_coefficient(v[7]));
    assert!(link.set_actuator_force(v[8]));
    link.set_stiff(v[2] == 1.);
    match v[0] as u32 {
        1 => link.register_force_functor(Some(Arc::new(Cubic))),
        2 => link.register_force_functor(Some(Arc::new(OfStates))),
        _ => assert!(link.force_functor().is_none()),
    }
    if v[1] > 0. {
        assert!(link.register_ode(Arc::new(Coupled(v[1] == 2.))));
    }
    let start = [body(&v[19..]), body(&v[32..])];
    assert!(link.initialize(&start, v[3] == 1., [vec3(&v[13..]), vec3(&v[16..])]));
    link.set_disabled(v[9] == 1.);
    (link, v[12], [body(&v[45..]), body(&v[58..])])
}

fn updated(v: &[f64], compiled: bool) -> LinkTsda {
    let (mut link, time, bodies) = link(v, compiled);
    link.update(time, &bodies).unwrap();
    if v[11] == 1. {
        link.set_stiff(false);
        link.update(time, &bodies).unwrap();
    }
    link
}

/// The values of the state row, in the order of the generator.
fn state(l: &LinkTsda, fixed: bool) -> Vec<f64> {
    let mut v = vec![
        l.rest_length(),
        l.length(),
        l.deformation(),
        l.velocity(),
        l.force(),
    ];
    let [a, b] = l.points_rel();
    let [c, d] = l.points_abs();
    let [e, f] = l.frames_rel().map(|f| f.position);
    for p in [a, b, c, d, e, f, l.reaction_force()] {
        v.extend([p.x, p.y, p.z]);
    }
    v.extend([l.num_states() as f64, f64::from(l.is_active())]);
    v.extend(l.generalized_force());
    let n = l.num_states();
    let full = |s: &[f64]| {
        let mut s = s.to_vec();
        s.resize(n, 0.);
        s
    };
    v.extend(full(l.state_gather()));
    v.extend(full(l.state_gather_acceleration()));
    v.extend(l.load_residual_f(1.5, [!fixed, true]));
    let speeds: Vec<f64> = (1..=n).map(|i| i as f64).collect();
    v.extend(l.load_residual_mv(&speeds, 2.).unwrap());
    v.extend(l.load_lumped_mass(3.));
    v
}

fn compare(got: &[f64], want: &[f64], tol: f64, what: &str) -> f64 {
    assert_eq!(got.len(), want.len(), "{what}");
    let mut worst = 0f64;
    for (i, (g, w)) in got.iter().zip(want).enumerate() {
        assert!((g - w).abs() <= tol, "{what} column {i}: {g} against {w}");
        worst = worst.max((g - w).abs());
    }
    worst
}

#[test]
fn compiled_link_matches_chrono() {
    let (mut worst, mut worst_jacobian) = (0f64, 0f64);
    for (c, rows) in cases().iter().enumerate() {
        let l = updated(&rows[0], true);
        let got = state(&l, rows[0][10] == 1.);
        worst = worst.max(compare(&got, &rows[1], TOL, &format!("case {c}")));
        assert_eq!(l.jacobians().is_some(), rows.len() == 5, "case {c}");
        if let Some([k, r]) = l.jacobians() {
            let krm = l.load_krm(0.7, 0.3).unwrap();
            for (m, row) in [k, r, &krm].into_iter().zip(&rows[2..]) {
                let e = compare(m, row, JACOBIAN_TOL, &format!("case {c} matrix"));
                worst_jacobian = worst_jacobian.max(e);
            }
        }
    }
    println!("link-tsda worst {worst:e}, jacobians {worst_jacobian:e}");
}

/// ChLinkTSDA.h: the getters give the current length, rate and force. The compiled forward differences leave those of
/// the last perturbed state.
#[test]
fn getters_of_a_stiff_link_give_the_current_state() {
    for (c, rows) in cases().iter().enumerate() {
        let v = &rows[0];
        let stiff = updated(v, false);
        let mut plain = v.clone();
        plain[2] = 0.;
        let plain = updated(&plain, false);
        assert_eq!(state(&stiff, false), state(&plain, false), "case {c}");
        assert_eq!(stiff.states(), plain.states());
        let compiled = updated(v, true);
        // The default differs from the compiled class only by the increment of 1e-8, and it does differ. The last
        // increment of a link with states is in y1, which its force does not use.
        assert!((stiff.force() - compiled.force()).abs() < 3e-6);
        if v[2] == 1. && v[11] == 0. && v[1] == 0. {
            assert_ne!(stiff.force(), compiled.force(), "case {c}");
        }
        // A link that is no longer stiff has no Jacobians; the compiled one keeps them.
        if v[11] == 1. {
            assert!(stiff.jacobians().is_none() && stiff.load_krm(1., 1.).is_none());
            assert!(compiled.jacobians().is_some());
        }
        // Md += c diag(M) (ChPhysicsItem.h:284); the compiled method adds one.
        if v[1] > 0. && v[9] == 0. {
            assert_eq!(stiff.load_lumped_mass(3.), [3., 3.]);
            assert_eq!(compiled.load_lumped_mass(3.), [1., 1.]);
        }
    }
}

/// `CalculateJac` gets the current states by default (ChLinkTSDA.h) and those of the last perturbation as compiled.
#[test]
fn the_ode_jacobian_uses_the_current_states() {
    let rows = cases();
    let v = &rows[6][0];
    let entry = |l: &LinkTsda| l.jacobians().unwrap()[1][13 * 14 - 1];
    let block = |l: &LinkTsda| l.jacobians().unwrap()[1][12 * 14 + 12];
    let (now, compiled) = (updated(v, false), updated(v, true));
    // The first entry is y1 - 3, and y1 = -0.2 is the state that is moved last; the second is t + y0.
    assert_eq!(block(&now), -3. - 0.2);
    assert_eq!(block(&compiled), -3. + (-0.2 + 1e-8));
    assert_eq!(entry(&now), v[12] + 0.3);
}

/// The forward differences of a linear link against the derivative of its force for a motion along the axis.
#[test]
fn jacobian_of_an_axial_spring_is_its_stiffness() {
    let at = |x: f64| LockBodyState {
        position: Vec3::X * x,
        rotation: Quat::IDENTITY,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
        acceleration: Vec3::ZERO,
        angular_acceleration: Vec3::ZERO,
    };
    let bodies = [at(2.), at(0.)];
    let mut l = LinkTsda::default();
    assert!(
        l.set_rest_length(1.5) && l.set_spring_coefficient(120.) && l.set_damping_coefficient(7.)
    );
    l.set_stiff(true);
    assert!(l.stiff());
    assert!(l.initialize(&bodies, true, [Vec3::ZERO; 2]));
    l.update(0., &bodies).unwrap();
    assert_eq!(l.force(), -60.);
    assert_eq!(
        (
            l.spring_coefficient(),
            l.damping_coefficient(),
            l.actuator_force()
        ),
        (120., 7., 0.)
    );
    let [k, r] = l.jacobians().unwrap();
    // x of body 1 and x of body 2; across the axis the force turns with the line: -F / length = 30 N/m.
    for (m, along, across) in [(k, -120., -30.), (r, -7., 0.)] {
        for (i, want) in [(0, along), (6, -along), (13, across)] {
            assert!((m[i] - want).abs() < 2e-5, "{i}: {} against {want}", m[i]);
        }
    }
    let krm = l.load_krm(2., 3.).unwrap();
    assert!((krm[0] - 261.).abs() < 5e-5);
}

/// C++ `Vnorm` of a zero vector is X, so a link of coincident points pushes along X.
#[test]
fn coincident_points_push_along_x() {
    let bodies = [LockBodyState::at_rest(Frame::IDENTITY); 2];
    let mut l = LinkTsda::new();
    assert!(l.set_rest_length(0.5) && l.set_spring_coefficient(8.));
    assert!(l.initialize(&bodies, true, [Vec3::ZERO; 2]));
    l.update(0., &bodies).unwrap();
    assert_eq!((l.length(), l.velocity(), l.force()), (0., 0., 4.));
    assert_eq!(
        l.generalized_force(),
        [4., 0., 0., 0., 0., 0., -4., 0., 0., 0., 0., 0.]
    );
}

#[test]
fn a_chrono_force_law_takes_the_rest_length_of_the_link() {
    let law = ForceLaw {
        rest_length: 9.,
        spring: Response::Linear(100.),
        damper: Response::Linear(10.),
        stops: None,
        preload: 4.,
        stop_curves: None,
    };
    let rows = cases();
    let (mut l, time, bodies) = link(&rows[3][0], false);
    l.register_force_functor(Some(Arc::new(law)));
    l.update(time, &bodies).unwrap();
    let want = 4. - 100. * l.deformation() - 10. * l.velocity();
    assert!((l.force() - want).abs() < 1e-13);
    assert!(l.force_functor().unwrap().export_json().is_none());
    l.register_force_functor(Some(Arc::new(Cubic)));
    assert_eq!(
        l.force_functor().unwrap().export_json(),
        Some(Value::Str("cubic".to_owned()))
    );
    l.register_force_functor(None);
    l.update(time, &bodies).unwrap();
    assert!((l.force() - (2.5 - 120. * l.deformation() - 7. * l.velocity())).abs() < 1e-13);
}

#[test]
fn state_scatter_updates_the_link_with_new_states() {
    let rows = cases();
    let v = &rows[5][0];
    let (mut l, time, bodies) = link(v, false);
    l.state_scatter(&[0.7, 0.1], time, &bodies).unwrap();
    assert_eq!(l.states(), [0.7, 0.1]);
    assert_eq!(l.force(), 100. * 0.7 - 20. * l.velocity());
    let mut direct = link(v, false).0;
    assert!(direct.set_states(&[0.7, 0.1]));
    direct.update(time, &bodies).unwrap();
    assert_eq!(state(&l, false), state(&direct, false));
    // An inactive link keeps its states and gives none.
    l.set_broken(true);
    assert!(!l.is_active());
    l.state_scatter(&[5., 6.], time, &bodies).unwrap();
    assert_eq!(l.states(), [0.7, 0.1]);
    assert!(l.state_gather().is_empty() && l.state_gather_acceleration().is_empty());
    assert_eq!(l.load_residual_f(1., [true; 2]), [0.; 14]);
}

/// A functor outside of Rust: the answers at `samples` give the same link as `update`.
#[test]
fn finish_takes_the_answers_at_the_samples() {
    for (c, rows) in cases().iter().enumerate() {
        let direct = updated(&rows[0], false);
        let (mut l, time, bodies) = link(&rows[0], false);
        let states = l.states().to_vec();
        if !states.is_empty() {
            assert!(l.register_states(states));
            // Without an ODE only the caller can evaluate the states.
            assert!(l.update(time, &bodies).is_none());
        }
        for stiff in [rows[0][2] == 1., rows[0][2] == 1. && rows[0][11] == 0.] {
            l.set_stiff(stiff);
            let samples = l.samples(time, &bodies).unwrap();
            assert_eq!(samples.len(), if stiff { 25 + l.num_states() } else { 1 });
            let ode = Coupled(rows[0][1] == 2.);
            let answers: Vec<_> = samples
                .iter()
                .map(|s| TsdaResponse {
                    force: match rows[0][0] as u32 {
                        1 => Some(Cubic.evaluate(s)),
                        2 => Some(OfStates.evaluate(s)),
                        _ => None,
                    },
                    rhs: if s.states.is_empty() {
                        vec![]
                    } else {
                        ode.rhs(s)
                    },
                })
                .collect();
            let at = l.jacobian_sample(samples.len());
            let jac = (stiff && l.num_states() > 0)
                .then(|| ode.jacobian(&samples[at], &answers[0].rhs))
                .flatten();
            assert!(l.finish(time, &bodies, &answers[1..], None).is_none());
            l.finish(time, &bodies, &answers, jac.as_deref()).unwrap();
        }
        assert_eq!(state(&l, false), state(&direct, false), "case {c}");
        assert_eq!(l.jacobians(), direct.jacobians(), "case {c}");
    }
}

#[test]
fn rejected_input_leaves_the_link_unchanged() {
    let rows = cases();
    let (mut l, time, bodies) = link(&rows[5][0], false);
    l.update(time, &bodies).unwrap();
    let before = (
        state(&l, false),
        l.jacobians().map(|j| j.map(<[f64]>::to_vec)),
    );
    let same = |l: &LinkTsda| {
        assert_eq!(state(l, false), before.0);
        assert_eq!(l.jacobians().map(|j| j.map(<[f64]>::to_vec)), before.1);
    };
    for bad in [f64::NAN, f64::INFINITY] {
        assert!(!l.set_rest_length(bad) && !l.set_spring_coefficient(bad));
        assert!(!l.set_damping_coefficient(bad) && !l.set_actuator_force(bad));
        assert!(!l.set_states(&[0., bad]) && !l.register_states(vec![bad]));
        assert!(l.update(bad, &bodies).is_none());
        let mut moved = bodies;
        moved[1].velocity.y = bad;
        assert!(l.update(time, &moved).is_none());
        assert!(!l.initialize(&moved, true, [Vec3::ZERO; 2]));
        assert!(!l.initialize(&bodies, false, [Vec3::ZERO, Vec3::X * bad]));
        assert!(l.state_scatter(&[bad, 0.], time, &bodies).is_none());
        same(&l);
    }
    assert!(!l.set_states(&[1.]) && !l.set_states(&[1.; 3]));
    assert!(!l.register_states(vec![]) && !l.register_states(vec![0.; 65]));
    assert!(l.load_residual_mv(&[1.], 1.).is_none());
    // Finite inputs whose product overflows.
    let mut far = bodies;
    far[0].position.x = 1e300;
    assert!(l.update(time, &far).is_none());
    assert!(!l.initialize(&far, true, [Vec3::ZERO; 2]));
    same(&l);
    assert!(l.state_scatter(&[1e200, 1e200], time, &bodies).is_none());
    same(&l);
    assert!(l.register_states(vec![0.; LinkTsda::MAX_STATES]));
}

#[test]
fn write_archive_and_read_archive_restore_the_link() {
    for (c, rows) in cases().iter().enumerate() {
        let v = &rows[0];
        let l = updated(v, false);
        let bytes = l.write_archive();
        let mut restored = LinkTsda::read_archive(&bytes).unwrap();
        assert_eq!(restored.write_archive(), bytes);
        assert_eq!(
            (restored.length(), restored.velocity()),
            (l.length(), l.velocity())
        );
        assert_eq!(restored.points_abs(), l.points_abs());
        // The functor and the ODE are not saved: give them again.
        assert!(restored.force_functor().is_none() && restored.num_states() == 0);
        restored.register_force_functor(l.force_functor().cloned());
        if v[1] > 0. {
            assert!(restored.register_ode(Arc::new(Coupled(v[1] == 2.))));
        }
        restored
            .update(v[12], &[body(&v[45..]), body(&v[58..])])
            .unwrap();
        assert_eq!(state(&restored, false), state(&l, false), "case {c}");
        assert_eq!(restored.jacobians(), l.jacobians());
        for i in 0..bytes.len() {
            let mut bad = bytes.clone();
            bad[i] ^= 1;
            assert!(LinkTsda::read_archive(&bad).is_none(), "byte {i}");
        }
    }
}
