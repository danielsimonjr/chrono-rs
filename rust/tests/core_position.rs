//! Differential tests for the three ChFunctionPosition motion laws.
use chrono_rs::{
    functions::{polynomial, ramp, sine, Sample},
    line_path::{LinePath, Piece},
    line_spline::LineBSpline,
    math::Vec3,
    nurbs::Nurbs,
    position_law::{PositionFunction, PositionLine, PositionSample, PositionXYZ},
};

fn space(t: f64) -> Sample {
    polynomial(t, &[0.125, 0.75, -0.25])
}

fn cubic(scaled: bool) -> LineBSpline {
    let points = vec![
        Vec3::new(1., 0., 0.5),
        Vec3::new(2., -1., 0.),
        Vec3::new(-1., 1., 1.),
        Vec3::new(0., 0.5, -1.),
    ];
    let knots = scaled.then(|| vec![-2., -2., -2., -2., 4., 4., 4., 4.]);
    LineBSpline::new(3, points, knots, false).unwrap()
}

fn circle() -> Nurbs {
    Nurbs::new(
        2,
        vec![Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
        None,
        Some(vec![1., std::f64::consts::FRAC_1_SQRT_2, 1.]),
    )
    .unwrap()
}

fn sample(id: usize, t: f64) -> PositionSample {
    match id {
        0 => PositionXYZ::new(
            |s| ramp(s, -0.125, 0.875),
            |s| sine(s, 0.625, 0.5, 0.125, -0.25),
            space,
        )
        .evaluate(t),
        1 => {
            let segment = Piece::Segment {
                start: Vec3::new(1., -2., 0.5),
                end: Vec3::new(-3., 1., 1.),
            };
            let path = LinePath::new(vec![(segment, 1.)], false).unwrap();
            PositionLine::new(&path, space)
                .with_compiled_quirks(true)
                .evaluate(t)
        }
        2 => PositionLine::unit_ramp(&cubic(false))
            .with_compiled_quirks(true)
            .evaluate(t),
        3 => PositionLine::new(&cubic(false), space)
            .with_compiled_quirks(true)
            .evaluate(t),
        4 => PositionLine::new(&cubic(true), |s| ramp(s, 1., -1.))
            .with_compiled_quirks(true)
            .evaluate(t),
        5 => PositionLine::new(&circle(), |s| ramp(s, 0.125, 0.75))
            .with_compiled_quirks(true)
            .evaluate(t),
        6 => PositionFunction::new(|s| Vec3::new(s * s * s, 0.5 - s * s, s + 0.25)).evaluate(t),
        _ => unreachable!(),
    }
    .unwrap()
}

#[test]
fn compare_cpp_trajectories() {
    let rows = include_str!("core-position.csv").lines();
    assert_eq!(rows.clone().count(), 7 * 15);
    for (i, row) in rows.enumerate() {
        let v: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        let id = i / 15;
        let t = (i % 15 + 1) as f64 / 16.;
        assert_eq!(v.len(), 11);
        assert_eq!(&v[..2], &[id as f64, t]);
        let s = sample(id, t);
        let actual = [s.position, s.velocity, s.acceleration]
            .into_iter()
            .flat_map(|p| [p.x, p.y, p.z]);
        for (k, (a, b)) in actual.zip(&v[2..]).enumerate() {
            let tol = if k >= 6 && id != 0 {
                2e-7
            } else if id == 1 && k >= 3 {
                1e-7
            } else {
                1e-12
            };
            assert!(
                (a - b).abs() <= tol,
                "case {id}, t={t}, component {k}: {a} vs {b}"
            );
        }
    }
}

#[test]
fn retiming_does_not_change_chronos_line_acceleration() {
    // ChFunctionPositionLine.cpp:62-73 differences the line around the time and ignores the space function.
    let line = cubic(false);
    let unit = PositionLine::unit_ramp(&line).with_compiled_quirks(true);
    let retimed = PositionLine::new(&line, space).with_compiled_quirks(true);
    let t = 0.5;
    let a = unit.evaluate(t).unwrap();
    let b = retimed.evaluate(t).unwrap();
    assert_ne!(a.position, b.position);
    assert_ne!(a.velocity, b.velocity);
    assert_eq!(a.acceleration, b.acceleration);
    assert_eq!(retimed.position(t), Some(b.position));
    let circle = circle();
    let arc = PositionLine::unit_ramp(&circle);
    assert_eq!(arc.position(0.), Some(Vec3::X));
    assert!(arc.evaluate(0.).is_none());
}

/// The cubic of `cubic(false)` is the Bezier curve of its four points on [0, 1].
fn bezier(u: f64) -> [Vec3; 3] {
    let p = [
        Vec3::new(1., 0., 0.5),
        Vec3::new(2., -1., 0.),
        Vec3::new(-1., 1., 1.),
        Vec3::new(0., 0.5, -1.),
    ];
    let v = 1. - u;
    let position =
        p[0] * (v * v * v) + p[1] * (3. * v * v * u) + p[2] * (3. * v * u * u) + p[3] * (u * u * u);
    let first =
        (p[1] - p[0]) * (3. * v * v) + (p[2] - p[1]) * (6. * v * u) + (p[3] - p[2]) * (3. * u * u);
    let second = (p[2] - p[1] * 2. + p[0]) * (6. * v) + (p[3] - p[2] * 2. + p[1]) * (6. * u);
    [position, first, second]
}

#[test]
fn acceleration_is_the_derivative_of_the_motion() {
    // p''(u) u'^2 + p'(u) u'' against the closed form of the cubic, for a space law with u' != 1 and u'' != 0 and for
    // the unit ramp. The second difference of a cubic is exact up to the roundoff of the points (1e-16 / 1e-8).
    const TOLERANCE: f64 = 1e-7;
    let line = cubic(false);
    let law = PositionLine::new(&line, space);
    let unit = PositionLine::unit_ramp(&line);
    for k in 1..16 {
        let t = f64::from(k) / 16.;
        let [u, du, ddu, _] = space(t);
        let [p, dp, ddp] = bezier(u);
        let s = law.evaluate(t).unwrap();
        assert!((s.position - p).norm() < 1e-14 && (s.velocity - dp * du).norm() < 1e-13);
        let expected = ddp * (du * du) + dp * ddu;
        assert!(
            (s.acceleration - expected).norm() < TOLERANCE,
            "{t}: {:?} {expected:?}",
            s.acceleration
        );
        // The compiled value differs where u is not t.
        let compiled = law.with_compiled_quirks(true).evaluate(t).unwrap();
        assert!((compiled.acceleration - bezier(t)[2]).norm() < TOLERANCE);
        assert!((compiled.acceleration - expected).norm() > 0.1);
        // With u = t both agree.
        let a = unit.evaluate(t).unwrap().acceleration;
        assert!((a - bezier(t)[2]).norm() < TOLERANCE);
        assert_eq!(
            a,
            unit.with_compiled_quirks(true)
                .evaluate(t)
                .unwrap()
                .acceleration
        );
    }
    // A segment has no curvature: the acceleration is the tangent times u''.
    let segment = Piece::Segment {
        start: Vec3::new(1., -2., 0.5),
        end: Vec3::new(-3., 1., 1.),
    };
    let path = LinePath::new(vec![(segment, 1.)], false).unwrap();
    let s = PositionLine::new(&path, space).evaluate(0.5).unwrap();
    assert!((s.acceleration - Vec3::new(-4., 3., 0.5) * space(0.5)[2]).norm() < TOLERANCE);
}

#[test]
fn defaults_and_invalid_inputs() {
    let origin = PositionXYZ::default();
    assert_eq!(origin.position(2.), Some(Vec3::ZERO));
    assert_eq!(origin.evaluate(2.).unwrap().velocity, Vec3::ZERO);
    assert!(origin.evaluate(f64::NAN).is_none());
    let bad = PositionXYZ::new(|_| [f64::NAN; 4], space, space);
    assert!(bad.position(0.).is_none() && bad.evaluate(0.).is_none());
    let line = cubic(false);
    assert!(PositionLine::new(&line, |_| [f64::NAN; 4])
        .evaluate(0.5)
        .is_none());
    let f = PositionFunction::new(|t| Vec3::X * if t > 0. { f64::MAX } else { 0. });
    assert_eq!(f.position(0.), Some(Vec3::ZERO));
    assert!(f.evaluate(0.).is_none() && f.position(f64::INFINITY).is_none());
}
