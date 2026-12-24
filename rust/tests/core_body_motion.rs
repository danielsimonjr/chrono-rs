//! Replay core-body-motion.csv: the frame setters of the compiled ChBodyAuxRef (SetRot with a matrix and a
//! quaternion, SetCoordsys, SetRotDt, SetAngVelLocal, SetCoordsysDt, SetPos, SetFrameCOMToAbs) and the two ChFrameMoving
//! assignments of ChBodyFrame on a ChBody, from the same start state of each case. The angular rates of the C++ are
//! quaternion derivatives and those of the body are vectors in world axes, so the last bits differ: the tolerance is
//! 1e-14 times (1 + |value|) (largest measured 4.4e-16), declared before the comparison (largest entries about 2e3 m on the far body).
//!
//! A new rotation keeps the quaternion derivative of the C++, which then has a part `s q` along the quaternion
//! (`s = dot(q, q̇)`, the last four columns). The body keeps the angular velocity `Gw(q) q̇`, which that part does not
//! change, but `ChFrameMoving::PointSpeedLocalToParent` (ChFrameMoving.h:330) adds `2 s R p` to the speed of the
//! reference point `p`, which no rotation gives. The replay removes that term from the reference speed of the C++
//! and checks that it is there for the rotation setters of a spinning body.
use chrono_rs::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    mbd_matrix::Matrix,
    physics::Body,
};

const RELATIVE: f64 = 1e-14;
const COLUMNS: usize = 2 + 19 + 13 + 4;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-body-motion.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v(r: &[f64], i: usize) -> Vec3 {
    Vec3::new(r[i], r[i + 1], r[i + 2])
}

fn q(r: &[f64], i: usize) -> Quat {
    Quat::new(r[i], r[i + 1], r[i + 2], r[i + 3])
}

/// The inputs of each case, as the generator lists them.
struct Case {
    offset: Frame,
    p0: Vec3,
    q0: Quat,
    v0: Vec3,
    w0: Vec3,
    a0: Vec3,
    al0: Vec3,
    p1: Vec3,
    q1: Quat,
    v1: Vec3,
    w1: Vec3,
    a1: Vec3,
    al1: Vec3,
}

fn axis(angle: f64, x: f64, y: f64, z: f64) -> Quat {
    Quat::from_axis_angle(Vec3::new(x, y, z).normalized(), angle)
}

fn cases() -> Vec<Case> {
    let z = Vec3::ZERO;
    let n = Vec3::new;
    let h = std::f64::consts::FRAC_PI_2;
    let pi = std::f64::consts::PI;
    vec![
        Case {
            offset: Frame::new(n(0.1, -0.2, 0.3), axis(0.4, 0., 0., 1.)),
            p0: z,
            q0: Quat::IDENTITY,
            v0: z,
            w0: z,
            a0: z,
            al0: z,
            p1: n(1., 2., 3.),
            q1: axis(0.3, 1., 0., 0.),
            v1: n(0.5, 0., -1.),
            w1: n(0.2, -0.1, 0.3),
            a1: n(1., 1., 0.),
            al1: n(0., 0.5, 0.),
        },
        Case {
            offset: Frame::new(n(-0.5, 0.25, 1.), axis(0.7, 1., 2., -2.)),
            p0: n(1., -2., 0.5),
            q0: axis(0.9, 0., 1., 1.),
            v0: n(0.3, 0.1, -2.),
            w0: n(1.5, -0.5, 2.),
            a0: n(0., -9.81, 0.),
            al0: n(0.4, 0.3, -0.2),
            p1: n(-3., 0.25, 7.),
            q1: axis(-2.3, -3., 1., 4.),
            v1: n(-1., 2., 0.5),
            w1: n(-2., 1., 0.75),
            a1: n(0.1, 0.2, 0.3),
            al1: n(-1., 0., 2.),
        },
        Case {
            offset: Frame::new(n(0., 0., 0.5), Quat::IDENTITY),
            p0: n(2., 2., 2.),
            q0: axis(h, 0., 1., 0.),
            v0: n(0., 1., 0.),
            w0: n(0., 0., 3.),
            a0: z,
            al0: n(0., 0., -1.),
            p1: n(2., 2., 2.),
            q1: axis(h, 0., 0., 1.),
            v1: z,
            w1: n(3., 0., 0.),
            a1: z,
            al1: z,
        },
        Case {
            offset: Frame::new(n(1., 1., 1.), axis(pi, 1., 0., 0.)),
            p0: n(-1., 0., 4.),
            q0: axis(pi, 1., 0., 0.),
            v0: n(1., 1., 1.),
            w0: n(-0.5, 0.25, 0.125),
            a0: n(2., 0., 0.),
            al0: n(0., 0., 0.5),
            p1: z,
            q1: axis(1.1, 0., 1., 1.),
            v1: z,
            w1: n(0., 0., -4.),
            a1: n(1., 2., 3.),
            al1: n(0.5, 0.5, 0.5),
        },
        Case {
            offset: Frame::new(n(3., -2., 1.), axis(0.3, 1., 0., 1.)),
            p0: n(1e3, -2e3, 5e2),
            q0: axis(0.3, 1., 0., 1.),
            v0: n(7., 8., 9.),
            w0: n(-1., 2., -3.),
            a0: n(0.1, 0., 0.),
            al0: n(0., 0.1, 0.),
            p1: n(1e3 + 1., -2e3, 5e2 - 2.),
            q1: axis(-0.2, 2., -1., 1.),
            v1: n(-7., 0., 1.),
            w1: n(0.5, -1., 0.),
            a1: n(0., 0., 0.2),
            al1: n(0.3, 0., 0.),
        },
    ]
}

/// The start state of each operation: the reference offset, then the pose, then the rates in world axes.
fn prepare(c: &Case, aux: bool) -> Body {
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    if aux {
        body.set_com_to_reference(c.offset).unwrap();
    }
    body.position = c.p0;
    body.orientation = c.q0;
    body.velocity = c.v0;
    body.angular_velocity = c.w0;
    body.acceleration = c.a0;
    body.angular_acceleration = c.al0;
    body
}

fn state(body: &Body) -> Vec<f64> {
    let r = body.reference_moving_frame();
    let mut out = Vec::new();
    let mut put = |x: Vec3| out.extend([x.x, x.y, x.z]);
    put(body.position);
    let o = body.orientation;
    put(body.velocity);
    put(body.angular_velocity);
    put(body.acceleration);
    put(body.angular_acceleration);
    put(r.frame.position);
    put(r.velocity);
    put(r.angular_velocity);
    let rq = r.frame.rotation;
    // Reorder to the columns of the CSV: COM position, quaternion, rates; reference position, quaternion, rates.
    let mut row = out[0..3].to_vec();
    row.extend([o.w, o.x, o.y, o.z]);
    row.extend(&out[3..15]);
    row.extend(&out[15..18]);
    row.extend([rq.w, rq.x, rq.y, rq.z]);
    row.extend(&out[18..24]);
    row
}

fn apply(c: &Case, op: usize) -> Body {
    let mut body = prepare(c, op <= 9);
    let qdt = body.orientation * Quat::from_scalar_vector(0., c.w1 * 0.5);
    let m1 = Frame::new(Vec3::ZERO, c.q1).rotation_matrix().unwrap();
    match op {
        0 => body.set_rotation_matrix(Matrix(m1.0)).unwrap(),
        1 => body.set_coordsys(Frame::new(body.position, c.q1)).unwrap(),
        2 | 3 | 8 => body.set_coordsys(Frame::new(c.p1, c.q1)).unwrap(),
        4 => body.set_rot_dt(qdt).unwrap(),
        5 => body.set_angular_velocity_local(c.w1).unwrap(),
        6 => body.set_coordsys_dt(c.v1, qdt).unwrap(),
        7 => body.position = c.p1,
        9 => {}
        10 => body
            .set_moving_frame(MovingFrame {
                frame: Frame::new(c.p1, c.q1),
                velocity: c.v1,
                angular_velocity: c.w1,
                acceleration: c.a1,
                angular_acceleration: c.al1,
            })
            .unwrap(),
        _ => body.assign_frame(Frame::new(c.p1, c.q1)).unwrap(),
    }
    body
}

#[test]
fn body_motion_setters_match_cpp() {
    let rows = rows();
    let cases = cases();
    assert_eq!(rows.len(), cases.len() * 12);
    let mut worst: f64 = 0.;
    for r in &rows {
        assert_eq!(r.len(), COLUMNS);
        let (k, op) = (r[0] as usize, r[1] as usize);
        let body = apply(&cases[k], op);
        let actual = state(&body);
        let mut expected = r[2..34].to_vec();
        let s = q(r, 5).w * r[34] + q(r, 5).vector().dot(v(r, 35));
        let spurious = q(r, 5).rotate(body.reference_to_com.position) * (2. * s);
        for (j, x) in [spurious.x, spurious.y, spurious.z].into_iter().enumerate() {
            expected[26 + j] -= x;
        }
        let spinning_turn = matches!(op, 0..=3 | 8) && cases[k].w0 != Vec3::ZERO;
        assert_eq!(
            s.abs() > 1e-6,
            spinning_turn,
            "case {k} op {op}: dot(q, q_dt) = {s}"
        );
        assert_eq!(actual.len(), expected.len());
        for (i, (a, e)) in actual.iter().zip(&expected).enumerate() {
            let error = (a - e).abs();
            worst = worst.max(error / (1. + e.abs()));
            assert!(
                error <= RELATIVE * (1. + e.abs()),
                "case {k} op {op} value {i}: {a} vs {e}"
            );
        }
    }
    println!("largest scaled error {worst:e}");
}

#[test]
fn a_new_rotation_keeps_the_quaternion_derivative() {
    // ChFrame::SetRot keeps q̇: a body spinning about world z at 2 rad/s, turned a quarter about x, spins at
    // Gw(q1) q̇ = 2 vec(q̇ q1*), which is no longer the old world vector.
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.angular_velocity = Vec3::new(0., 0., 2.);
    let q1 = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
    let qdt = Quat::from_scalar_vector(0., Vec3::new(0., 0., 1.)) * Quat::IDENTITY;
    body.set_coordsys(Frame::new(Vec3::ZERO, q1)).unwrap();
    let expected = (qdt * q1.conjugate()).vector() * 2.;
    assert!((body.angular_velocity - expected).norm() < 1e-15);
    assert!((body.angular_velocity - Vec3::new(0., 0., 2.)).norm() > 1.);
}

#[test]
fn rejected_setters_leave_the_body_unchanged() {
    let c = &cases()[1];
    let reference = prepare(c, true);
    let snapshot = |b: &Body| state(b);
    let nan = f64::NAN;
    let mut body = reference.clone();
    assert!(body
        .set_coordsys(Frame {
            position: Vec3::new(nan, 0., 0.),
            rotation: Quat::IDENTITY
        })
        .is_err());
    assert!(body
        .set_coordsys(Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.)
        })
        .is_err());
    assert!(body
        .set_rotation_matrix(Matrix([[1., 0., 0.], [0., 1., 0.], [0., 0., -1.]]))
        .is_err());
    assert!(body.set_rot_dt(Quat::new(nan, 0., 0., 0.)).is_err());
    assert!(body
        .set_angular_velocity_local(Vec3::new(0., f64::INFINITY, 0.))
        .is_err());
    assert!(body
        .set_coordsys_dt(Vec3::new(nan, 0., 0.), Quat::IDENTITY)
        .is_err());
    assert!(body
        .set_coordsys_dt(Vec3::ZERO, Quat::new(0., nan, 0., 0.))
        .is_err());
    let bad = MovingFrame {
        velocity: Vec3::new(0., 0., nan),
        ..MovingFrame::default()
    };
    assert!(body.set_moving_frame(bad).is_err());
    assert!(body
        .assign_frame(Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.)
        })
        .is_err());
    assert_eq!(snapshot(&body), snapshot(&reference));
}

#[test]
fn a_copy_drops_the_accumulators_and_an_assignment_keeps_them() {
    // ChBodyFrame(const ChBodyFrame&) does not copy the accumulators; operator= with a frame leaves them.
    let mut body = Body::new(2., Vec3::new(1., 2., 3.)).unwrap();
    let a = body.add_accumulator().unwrap();
    assert!(body.accumulate_force(a, Vec3::X, Vec3::ZERO, false));
    let copy = body.clone();
    assert_eq!(copy.accumulator_count(), 0);
    assert_eq!(copy.position, body.position);
    body.assign_frame(Frame::new(Vec3::ZERO, Quat::IDENTITY))
        .unwrap();
    assert_eq!(body.accumulator_count(), 1);
    assert_eq!(body.accumulator(a).unwrap().force, Vec3::X);
}
