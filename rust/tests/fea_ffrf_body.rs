//! Replay fea-ffrf-body.{csv,txt} and fea-ffrf-body-history.txt (src/tests/rust/fea-ffrf-body.sh): ChFfrfBody and
//! ChFfrfHistoryWriter (ChFfrfBody.h, ChFfrfHistoryWriter.h) in a compiled system with the EULER_IMPLICIT_LINEARIZED
//! timestepper, each of the 20 steps restarted from the compiled state of the row before.
use chrono_rs::{
    ffrf::body::{Body, BoundaryNode, Evaluation, EvaluationStatistics, HistoryWriter},
    ffrf::reduction::{ReducedModel, ReductionResult},
    math::{Frame, Quat, Vec3},
    timestepper::{Integrable, Timestepper, TimestepperKind},
};
use std::collections::HashMap;

/// Relative to the largest magnitude of each record: the evaluation is a reordering of the compiled sums (1e-12,
/// measured 1.4e-13); a step goes through a different direct solver (dense LU in place of the sparse LU of the
/// system), 1e-11 (measured 4.8e-12). The boundary coordinates q are differences of absolute positions, so they are
/// compared to the size of those positions; the mean-axis reactions of a free body are roundoff of its constraint
/// forces (1.5e-7 for model 0), so they are compared to the largest generalized force of the body.
const EVALUATION_TOLERANCE: f64 = 1e-12;
const STEP_TOLERANCE: f64 = 1e-11;
const GRAVITY: Vec3 = Vec3::new(0.3, -9.81, 0.5);

fn fixture(name: &str) -> String {
    std::fs::read_to_string(format!("{}/tests/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

type Rows = HashMap<(u32, u32), Vec<Vec<f64>>>;

fn rows() -> Rows {
    let mut out: Rows = HashMap::new();
    for line in fixture("fea-ffrf-body.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        out.entry((v[0] as u32, v[1] as u32))
            .or_default()
            .push(v[2..].to_vec());
    }
    out
}

fn model(m: u32) -> ReducedModel {
    let name = if m == 0 {
        "fea-ffrf-body-xyz.json"
    } else {
        "fea-ffrf-body-rot.json"
    };
    ReductionResult::read_file(name, fixture(name).as_bytes())
        .unwrap()
        .model
}

fn compare(label: &str, actual: &[f64], expected: &[f64], tolerance: f64) -> f64 {
    compare_to(label, actual, expected, tolerance, 0.)
}

fn compare_to(label: &str, actual: &[f64], expected: &[f64], tolerance: f64, floor: f64) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{label}");
    let scale = expected
        .iter()
        .fold(floor.max(1e-300), |m, x| m.max(x.abs()));
    let worst = actual
        .iter()
        .zip(expected)
        .map(|(a, e)| (a - e).abs() / scale)
        .fold(0., f64::max);
    assert!(worst <= tolerance, "{label}: {worst:e}");
    worst
}

fn initialized(m: u32, rows: &Rows) -> Body {
    let init = &rows[&(m, 0)][0];
    let mut body = Body::new(model(m)).unwrap();
    body.set_gravity(GRAVITY).unwrap();
    let nd = body.num_coordinates_modal();
    let frame = Frame::new(
        Vec3::new(init[0], init[1], init[2]),
        Quat::new(init[3], init[4], init[5], init[6]),
    );
    let v = |k: usize| Vec3::new(init[k], init[k + 1], init[k + 2]);
    body.initialize(
        &frame,
        v(7),
        v(10),
        &init[13..13 + nd],
        &init[13 + nd..13 + 2 * nd],
    )
    .unwrap();
    body
}

#[test]
fn evaluates_as_compiled() {
    let rows = rows();
    let mut worst = 0_f64;
    for m in 0..2 {
        let mut body = initialized(m, &rows);
        let row = |code: u32| rows[&(m, code)][0].clone();
        let matrix = |code: u32| row(code)[2..].to_vec();
        body.reset_evaluation_statistics(false);
        body.evaluate(false).unwrap();
        body.evaluate(false).unwrap();
        let e: Evaluation = body.evaluate(true).unwrap().clone();
        let r = e.r.as_flattened().to_vec();
        let constraint_scale = |v: &[f64; 6]| v.to_vec();
        let positions = body
            .boundary_nodes()
            .iter()
            .fold(0_f64, |s, n| s.max(n.position.norm()));
        worst = worst.max(compare_to(
            "q",
            &e.q,
            &row(2),
            EVALUATION_TOLERANCE,
            positions,
        ));
        for (label, actual, code) in [
            ("qd", e.qd.clone(), 3),
            ("z", e.z.clone(), 4),
            ("conv", e.conv.clone(), 5),
            ("force", e.force.clone(), 6),
            ("R", r, 9),
        ] {
            worst = worst.max(compare(label, &actual, &row(code), EVALUATION_TOLERANCE));
        }
        // The mean-axis residuals of a state on the constraints are roundoff: compare them to the scale of q.
        let q_scale = e.q.iter().fold(0_f64, |s, x| s.max(x.abs()));
        for (label, actual, code) in [
            ("constraint", constraint_scale(&e.constraint), 7),
            ("constraint_rate", constraint_scale(&e.constraint_rate), 8),
        ] {
            let scale = if code == 7 {
                q_scale
            } else {
                e.qd.iter().fold(0_f64, |s, x| s.max(x.abs()))
            };
            for (a, x) in actual.iter().zip(row(code)) {
                assert!((a - x).abs() <= 1e-12 * scale, "{label}: {a} {x}");
            }
        }
        for (label, actual, code) in [
            ("B", &e.b, 10),
            ("Mz", &e.mz, 11),
            ("mass", &e.mass, 12),
            ("jac", &e.jac, 13),
            ("stiffness", &e.stiffness, 14),
        ] {
            worst = worst.max(compare(label, actual, &matrix(code), EVALUATION_TOLERANCE));
        }
        worst = worst.max(compare(
            "local speed",
            &body.local_speed(),
            &row(15),
            EVALUATION_TOLERANCE,
        ));
        let s: EvaluationStatistics = body.evaluation_statistics();
        assert_eq!(
            [s.requests, s.evaluations, s.tangents]
                .map(|x| x as f64)
                .to_vec(),
            row(16)
        );
        let f = body.frame();
        let frame = [
            f.position.x,
            f.position.y,
            f.position.z,
            f.rotation.w,
            f.rotation.x,
            f.rotation.y,
            f.rotation.z,
        ];
        worst = worst.max(compare("frame", &frame, &row(17), EVALUATION_TOLERANCE));
        let counts = [
            body.num_coordinates_modal(),
            e.q.len(),
            body.num_positions(),
            body.num_velocities(),
            body.num_constraints(),
        ];
        assert_eq!(counts.map(|x| x as f64).to_vec(), row(18));
        let nodes: &[BoundaryNode] = body.boundary_nodes();
        assert_eq!(nodes.len(), body.reduced_model().boundary_reference.len());
    }
    println!("fea_ffrf_body evaluation: largest relative error {worst:e}");
}

/// Each step of `states` from the compiled state before it; the largest relative error.
fn steps(m: u32, mut body: Body, states: &[Vec<f64>]) -> f64 {
    let (np, nv) = (body.num_positions(), body.num_velocities());
    let mut worst = 0_f64;
    for k in 1..states.len() {
        let before = &states[k - 1];
        body.state_scatter(
            &before[2..2 + np],
            &before[2 + np..2 + np + nv],
            before[1],
            true,
        );
        body.state_scatter_reactions(&before[2 + np + nv..]);
        let forces = body
            .evaluate(false)
            .unwrap()
            .force
            .iter()
            .fold(0_f64, |s, f| s.max(f.abs()));
        let mut stepper = Timestepper::new(TimestepperKind::EulerImplicitLinearized, body).unwrap();
        stepper.set_recovery_speed(Some(0.6)).unwrap();
        stepper.advance(1e-3).unwrap();
        body = stepper.into_integrable();
        let after = &states[k];
        let (mut x, mut v, mut l) = (vec![0.; np], vec![0.; nv], [0.; 6]);
        let t = body.state_gather(&mut x, &mut v);
        body.state_gather_reactions(&mut l);
        assert!((t - after[1]).abs() < 1e-15, "time");
        worst = worst.max(compare(
            &format!("model {m} step {k} x"),
            &x,
            &after[2..2 + np],
            STEP_TOLERANCE,
        ));
        worst = worst.max(compare(
            &format!("model {m} step {k} v"),
            &v,
            &after[2 + np..2 + np + nv],
            STEP_TOLERANCE,
        ));
        worst = worst.max(compare_to(
            &format!("model {m} step {k} reactions"),
            &l,
            &after[2 + np + nv..],
            STEP_TOLERANCE,
            forces,
        ));
    }
    worst
}

#[test]
fn steps_as_compiled() {
    let rows = rows();
    let mut worst = 0_f64;
    for m in 0..2 {
        let body = initialized(m, &rows);
        let states = &rows[&(m, 1)];
        let (np, nv) = (body.num_positions(), body.num_velocities());
        // The state gathered after Initialize is the compiled one.
        let (mut x, mut v) = (vec![0.; np], vec![0.; nv]);
        body.state_gather(&mut x, &mut v);
        worst = worst.max(compare(
            "initial x",
            &x,
            &states[0][2..2 + np],
            EVALUATION_TOLERANCE,
        ));
        worst = worst.max(compare(
            "initial v",
            &v,
            &states[0][2 + np..2 + np + nv],
            EVALUATION_TOLERANCE,
        ));
        worst = worst.max(steps(m, body, states));
    }
    println!("fea_ffrf_body steps: largest relative error {worst:e}");
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// `IntLoadResidual_F` and `IntLoadResidual_F_applied` with loads on every boundary node, and five steps under them.
#[test]
fn boundary_loads_as_compiled() {
    let rows = rows();
    let mut worst = 0_f64;
    for m in 0..2 {
        let mut body = initialized(m, &rows);
        let states = &rows[&(m, 22)];
        let (np, nv) = (body.num_positions(), body.num_velocities());
        let s = &states[0];
        body.state_scatter(&s[2..2 + np], &s[2 + np..2 + np + nv], s[1], true);
        let width = if m == 0 { 3 } else { 6 };
        for (i, load) in rows[&(m, 19)][0].chunks(width).enumerate() {
            let torque = if m == 0 {
                Vec3::ZERO
            } else {
                vector(&load[3..])
            };
            body.set_boundary_load(i, vector(load), torque).unwrap();
        }
        let mut all = vec![1.; nv];
        let mut applied = vec![1.; nv];
        body.load_residual_f(&mut all, 0.7);
        body.load_residual_f_applied(&mut applied, 0.7);
        worst = worst
            .max(compare("F", &all, &rows[&(m, 20)][0], EVALUATION_TOLERANCE))
            .max(compare("applied", &applied, &rows[&(m, 21)][0], 1e-15));
        // Refused loads leave the loads.
        let bad = Vec3::new(f64::NAN, 0., 0.);
        let nodes = body.boundary_nodes().to_vec();
        assert!(body.set_boundary_load(0, bad, Vec3::ZERO).is_err());
        assert!(body.set_boundary_load(0, Vec3::X, bad).is_err());
        assert!(body
            .set_boundary_load(nodes.len(), Vec3::X, Vec3::ZERO)
            .is_err());
        assert_eq!(
            body.set_boundary_load(0, nodes[0].force, Vec3::X).is_err(),
            m == 0
        );
        body.set_boundary_load(0, nodes[0].force, nodes[0].torque)
            .unwrap();
        assert_eq!(body.boundary_nodes(), nodes);
        worst = worst.max(steps(m, body, states));
    }
    println!("fea_ffrf_body loads: largest relative error {worst:e}");
}

thread_local! {
    static CLOCK: std::cell::Cell<(u64, u64)> = const { std::cell::Cell::new((0, 0)) };
}

/// Reading `n` is `n (n + 1) / 2` seconds, so the interval after reading `n` takes `n + 1` seconds.
fn clock() -> u64 {
    let (n, now) = CLOCK.get();
    CLOCK.set((n + 1, now + (n + 1) * 1_000_000_000));
    now
}

fn times(s: &EvaluationStatistics) -> [f64; 5] {
    [s.lookup, s.mapping, s.invariants, s.projection, s.tangent]
}

/// `ResetEvaluationStatistics(true)`: one clock reading at the start and one after each part, as in the C++.
#[test]
fn times_the_parts_of_an_evaluation() {
    let rows = rows();
    let mut body = initialized(1, &rows);
    body.set_evaluation_clock(Some(clock));
    body.reset_evaluation_statistics(false);
    body.evaluate(true).unwrap();
    assert_eq!(times(&body.evaluation_statistics()), [0.; 5]);
    assert_eq!(CLOCK.get().0, 0);
    let gravity = GRAVITY;
    body.set_gravity(gravity * 2.).unwrap();
    body.reset_evaluation_statistics(true);
    body.evaluate(true).unwrap();
    let s = body.evaluation_statistics();
    assert_eq!(times(&s), [1., 2., 3., 4., 5.]);
    assert_eq!((s.requests, s.evaluations, s.tangents), (1, 1, 1));
    // An unchanged state is looked up only: the readings 6 and 7.
    body.evaluate(true).unwrap();
    assert_eq!(times(&body.evaluation_statistics()), [8., 2., 3., 4., 5.]);
    // A new state without the tangent: 8 to 12; then the lookup 13 and the tangent 14.
    body.set_gravity(gravity).unwrap();
    body.evaluate(false).unwrap();
    assert_eq!(
        times(&body.evaluation_statistics()),
        [17., 12., 14., 16., 5.]
    );
    body.evaluate(true).unwrap();
    assert_eq!(
        times(&body.evaluation_statistics()),
        [31., 12., 14., 16., 20.]
    );
    // A clock that runs backwards adds nothing, and without a clock the times stay.
    fn backwards() -> u64 {
        u64::MAX - clock()
    }
    body.set_evaluation_clock(Some(backwards));
    body.evaluate(true).unwrap();
    body.set_evaluation_clock(None);
    body.set_gravity(gravity * 2.).unwrap();
    body.evaluate(true).unwrap();
    let s = body.evaluation_statistics();
    assert_eq!(times(&s), [31., 12., 14., 16., 20.]);
    assert_eq!((s.requests, s.evaluations, s.tangents), (6, 3, 3));
    body.reset_evaluation_statistics(true);
    assert_eq!(
        body.evaluation_statistics(),
        EvaluationStatistics::default()
    );
}

/// The compiled component files of both bodies, read and written again, come back byte for byte: the RapidJSON
/// layout and the Grisu2 digits of a few thousand real numbers.
#[test]
fn rewrites_the_compiled_models() {
    for name in ["fea-ffrf-body-xyz.json", "fea-ffrf-body-rot.json"] {
        let text = fixture(name);
        let result = ReductionResult::read_file(name, text.as_bytes()).unwrap();
        assert_eq!(result.write_file().unwrap(), text, "{name}");
    }
}

#[test]
fn writes_the_compiled_history() {
    let rows = rows();
    let mut body = initialized(1, &rows);
    let states = &rows[&(1, 1)];
    let (np, nv) = (body.num_positions(), body.num_velocities());
    let mut history = HistoryWriter::new(&body);
    for k in [0, 10, 20] {
        let s = &states[k];
        body.state_scatter(&s[2..2 + np], &s[2 + np..2 + np + nv], s[1], true);
        history.write(&mut body, s[1]).unwrap();
    }
    let text = history.close();
    let expected = fixture("fea-ffrf-body-history.txt");
    let (mut lines, mut reference) = (text.lines(), expected.lines());
    assert_eq!(lines.next(), reference.next());
    for (a, e) in lines.zip(reference) {
        let parse = |l: &str| {
            l.split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        };
        compare("history", &parse(a), &parse(e), EVALUATION_TOLERANCE);
    }
    assert_eq!(text.lines().count(), expected.lines().count());
}

#[test]
fn refuses_as_compiled() {
    let texts: HashMap<String, String> = fixture("fea-ffrf-body.txt")
        .lines()
        .map(|l| {
            let (a, b) = l.split_once('\t').unwrap();
            (a.to_owned(), b.to_owned())
        })
        .collect();
    let base = model(0);
    let rot = model(1);
    let nq = base.kbar.len().isqrt();
    let refused = |label: &str, edit: &dyn Fn(&mut ReducedModel), from: &ReducedModel| {
        let mut bad = from.clone();
        edit(&mut bad);
        assert_eq!(Body::new(bad).unwrap_err().0, texts[label], "{label}");
    };
    refused("dimensions", &|m| m.h.truncate(m.h.len() - 3 * nq), &base);
    refused("nonfinite", &|m| m.c[2 * (6 + nq) + 3] = f64::NAN, &base);
    refused(
        "mass",
        &|m| (0..3).for_each(|i| (0..3).for_each(|j| m.m0[i * (6 + nq) + j] *= -1.)),
        &base,
    );
    refused(
        "gyration",
        &|m| (3..6).for_each(|i| (3..6).for_each(|j| m.m0[i * (6 + nq) + j] = 0.)),
        &base,
    );
    refused(
        "rbar_size",
        &|m| m.rbar.truncate((nq - 1) * (nq - 1)),
        &base,
    );
    refused(
        "rbar_symmetry",
        &|m| {
            let norm = m.rbar.iter().map(|x| x * x).sum::<f64>().sqrt();
            m.rbar[1] += 1e-3 * norm;
        },
        &base,
    );
    refused(
        "orientation",
        &|m| m.boundary_rotations[1] = Quat::new(1., 1e-3, 0., 0.),
        &rot,
    );
    refused(
        "mean_axis_row",
        &|m| (0..nq).for_each(|k| m.gamma[6 * k + 2] = 0.),
        &base,
    );
    refused(
        "mean_axis_rank",
        &|m| (0..nq).for_each(|k| m.gamma[6 * k + 5] = 2. * m.gamma[6 * k + 4]),
        &base,
    );
    let mut body = Body::new(base.clone()).unwrap();
    let nd = body.num_coordinates_modal();
    let (z6, znd) = (vec![0.; 6 + nd], vec![0.; nd]);
    let before = body.frame();
    let identity = Frame::IDENTITY;
    let state = |body: &mut Body, frame: Frame, eta: &[f64], v: &[f64], a: &[f64]| {
        body.set_state(&frame, eta, v, a).unwrap_err().0
    };
    let nan_frame = Frame {
        position: Vec3::new(f64::NAN, 0., 0.),
        rotation: Quat::IDENTITY,
    };
    assert_eq!(
        state(&mut body, nan_frame, &znd, &z6, &z6),
        texts["state_position"]
    );
    let skewed = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(1., 0.1, 0., 0.),
    };
    assert_eq!(
        state(&mut body, skewed, &znd, &z6, &z6),
        texts["state_quaternion"]
    );
    assert_eq!(
        state(&mut body, identity, &vec![0.; nd + 1], &z6, &z6),
        texts["state_eta"]
    );
    assert_eq!(
        state(&mut body, identity, &znd, &vec![0.; 5 + nd], &z6),
        texts["state_velocity"]
    );
    let mut a = z6.clone();
    a[0] = f64::INFINITY;
    assert_eq!(
        state(&mut body, identity, &znd, &z6, &a),
        texts["state_acceleration"]
    );
    let init = |body: &mut Body, q: &[f64]| {
        body.initialize(&identity, Vec3::ZERO, Vec3::ZERO, q, &[])
            .unwrap_err()
            .0
    };
    assert_eq!(init(&mut body, &vec![0.; nd + 1]), texts["elastic_size"]);
    let mut q = znd.clone();
    q[0] = f64::NAN;
    assert_eq!(init(&mut body, &q), texts["elastic_nonfinite"]);
    let mut q = vec![0.; nq];
    q[0] = 1e-3;
    assert_eq!(init(&mut body, &q), texts["mean_axes"]);
    assert_eq!(body.load_lumped_mass().unwrap_err().0, texts["lumped_mass"]);
    assert_eq!(body.clone_item().unwrap_err().0, texts["clone"]);
    assert_eq!(
        body.archive_out().unwrap_err().0,
        "FFRF serialization would omit reduced data and boundary references"
    );
    assert_eq!(
        body.archive_in().unwrap_err().0,
        "FFRF deserialization cannot restore reduced data and boundary references"
    );
    // Every refusal left the body as it was.
    assert_eq!(body.frame(), before);
    assert_eq!(body.local_speed(), vec![0.; body.num_velocities()]);
    body.force_to_rest();
    assert_eq!(texts.len(), 19);
}

/// IntLoadConstraint_C clamps each stabilization term `c C_i` to the recovery speed when the timestepper asks for it
/// (ChFfrfBody.cpp:723), and adds the plain term otherwise.
#[test]
fn clamps_the_constraint_stabilization() {
    let rows = rows();
    let mut body = initialized(1, &rows);
    let (np, nv) = (body.num_positions(), body.num_velocities());
    let (mut x, mut v) = (vec![0.; np], vec![0.; nv]);
    let t = body.state_gather(&mut x, &mut v);
    // A modal coordinate off the mean axes: the six constraint residuals are no longer zero.
    x[np - 1] += 1e-3;
    body.state_scatter(&x, &v, t, true);
    let residual = body.evaluate(false).unwrap().constraint;
    let largest = residual.iter().fold(0_f64, |m, r| m.max(r.abs()));
    assert!(largest > 1e-9, "{residual:?}");
    let c = 1e3 / largest;
    let limit = 0.25;
    let mut clamped = [0.; 6];
    body.load_constraint_c(&mut clamped, c, 0., Some(limit));
    let mut plain = [0.; 6];
    body.load_constraint_c(&mut plain, c, 0., None);
    for i in 0..6 {
        assert_eq!(plain[i], c * residual[i]);
        assert_eq!(clamped[i], (c * residual[i]).clamp(-limit, limit));
    }
    assert!(clamped.iter().any(|x| x.abs() == limit));
}

/// ForceToRest zeroes the velocities and accelerations of the boundary nodes (linear and angular) and the frame and
/// modal speeds and accelerations, and keeps the positions (ChFfrfBody.cpp:324).
#[test]
fn forces_the_body_to_rest() {
    let rows = rows();
    let mut body = initialized(1, &rows);
    let (np, nv) = (body.num_positions(), body.num_velocities());
    let (mut x, mut v) = (vec![0.; np], vec![0.; nv]);
    let t = body.state_gather(&mut x, &mut v);
    let a: Vec<f64> = (0..nv).map(|i| 0.1 + i as f64).collect();
    let w: Vec<f64> = (0..nv).map(|i| 0.2 - i as f64).collect();
    body.state_scatter(&x, &w, t, true);
    body.state_scatter_acceleration(&a);
    assert!(body
        .boundary_nodes()
        .iter()
        .all(|n| n.angular_velocity.norm() > 0. && n.velocity.norm() > 0.));
    body.force_to_rest();
    let (mut x2, mut v2, mut a2) = (vec![0.; np], vec![0.; nv], vec![0.; nv]);
    body.state_gather(&mut x2, &mut v2);
    body.state_gather_acceleration(&mut a2);
    assert_eq!(x2, x);
    assert!(v2.iter().chain(&a2).all(|&s| s == 0.), "{v2:?} {a2:?}");
    assert!(body.local_speed().iter().all(|&s| s == 0.));
    for n in body.boundary_nodes() {
        assert_eq!(
            [
                n.velocity,
                n.angular_velocity,
                n.acceleration,
                n.angular_acceleration
            ],
            [Vec3::ZERO; 4]
        );
    }
}

/// `HistoryWriter::write_within` refuses a row that would make the text longer than the given byte count and keeps the
/// text as it was, so that repeated rows through WebAssembly stay bounded (the C++ writes to a file).
#[test]
fn bounds_the_history_text() {
    let rows = rows();
    let mut body = initialized(1, &rows);
    let mut free = HistoryWriter::new(&body);
    free.write(&mut body, 0.).unwrap();
    let full = free.close();
    let mut history = HistoryWriter::new(&body);
    let header = history.text_len();
    assert!(header > 0 && full.len() > header);
    // One byte short of header plus row: refused, the text unchanged.
    let error = history
        .write_within(&mut body, 0., full.len() - 1)
        .unwrap_err();
    assert_eq!(
        error.0,
        format!(
            "FFRF history text would exceed {} bytes, the limit of this port",
            full.len() - 1
        )
    );
    assert_eq!(history.text_len(), header);
    // Exactly header plus row: accepted.
    history.write_within(&mut body, 0., full.len()).unwrap();
    assert_eq!(history.close(), full);
}

/// `IntStateGetIncrement` inverts the timestepper increment `IntStateIncrement` (ChFfrfBody.cpp:643-661) for the xyz
/// body and the xyzrot body: positions and modal coordinates by difference, each node and frame rotation by the
/// rotation vector of `q⁻¹ q_new`. Wrong lengths and nonfinite values are refused.
#[test]
fn inverts_the_state_increment() {
    let rows = rows();
    for m in 0..2 {
        let body = initialized(m, &rows);
        let (np, nv) = (body.num_positions(), body.num_velocities());
        let (mut x, mut v) = (vec![0.; np], vec![0.; nv]);
        body.state_gather(&mut x, &mut v);
        let dv: Vec<f64> = (0..nv).map(|i| 1e-2 * (1. + i as f64).sin()).collect();
        let mut x_new = vec![0.; np];
        body.state_increment_x(&mut x_new, &x, &dv);
        let back = body.state_get_increment(&x_new, &x).unwrap();
        compare(&format!("increment {m}"), &back, &dv, 1e-13);
        // A pure translation of the frame: the frame block of dv holds it, every other entry is zero.
        let mut shifted = x.clone();
        let frame = np - body.num_coordinates_modal() - 7;
        shifted[frame] += 0.5;
        let d = body.state_get_increment(&shifted, &x).unwrap();
        let at = nv - body.num_coordinates_modal() - 6;
        for (i, &value) in d.iter().enumerate() {
            let expected = if i == at {
                shifted[frame] - x[frame]
            } else {
                0.
            };
            assert_eq!(value, expected, "entry {i}");
        }
        assert!(body.state_get_increment(&x[1..], &x).is_err());
        shifted[0] = f64::NAN;
        assert!(body.state_get_increment(&shifted, &x).is_err());
    }
}
