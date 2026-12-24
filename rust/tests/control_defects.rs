//! The defects of the compiled steering and speed controllers that the Rust
//! port does not copy (see `src/tests/rust/control-defects.sh`). Each scenario
//! was run through the compiled C++ classes. The file holds the compiled
//! output and the output that the documented behaviour gives. The Rust output
//! must equal the documented one, and the compiled one must differ from it.
use chrono_rs::{
    controller::{PathSteeringPp, PathSteeringSr, PathSteeringStanley, PathSteeringXt},
    curve::BezierCurve,
    driver::AdaptiveSpeedController,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

const TOLERANCE: f64 = 1e-11;

fn with_controls(knots: &[(f64, f64, f64)], handle: f64) -> BezierCurve {
    let h = Vec3::X * handle;
    BezierCurve::with_controls(
        knots
            .iter()
            .map(|&(x, y, z)| {
                let p = Vec3::new(x, y, z);
                [p, p - h, p + h]
            })
            .collect(),
        false,
    )
    .unwrap()
}

fn axis() -> BezierCurve {
    with_controls(
        &[
            (-100., 0., 0.),
            (0., 0., 0.),
            (100., 0., 0.),
            (200., 0., 0.),
        ],
        100. / 3.,
    )
}

fn dlc() -> BezierCurve {
    with_controls(
        &[
            (-30., 0., 0.),
            (15., 0., 0.1),
            (45., 4.825, 0.1),
            (70., 4.825, 0.1),
            (95., 0.2, 0.1),
            (210., 0.2, 0.1),
        ],
        25. / 3.,
    )
}

/// The generator's `Pose`: heading `yaw`, velocity along `yaw + slip`.
fn pose(x: f64, y: f64, yaw: f64, speed: f64, slip: f64) -> MovingFrame {
    MovingFrame {
        frame: Frame {
            position: Vec3::new(x, y, 0.),
            rotation: Quat::new((yaw / 2.).cos(), 0., 0., (yaw / 2.).sin()),
        },
        velocity: Vec3::new(speed * (yaw + slip).cos(), speed * (yaw + slip).sin(), 0.),
        ..MovingFrame::default()
    }
}

fn scenarios(id: u32) -> Vec<Vec<f64>> {
    include_str!("control-defects.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|row| row[0] == f64::from(id))
        .collect()
}

fn close(value: f64, reference: f64, tolerance: f64, what: &str) {
    assert!(
        (value - reference).abs() < tolerance,
        "{what}: {value} vs {reference}"
    );
}

#[test]
fn pure_pursuit_tracks_its_target_and_uses_the_angle() {
    let rows = scenarios(1);
    assert_eq!(rows.len(), 6);
    for r in rows {
        let (x, y, yaw) = (r[2], r[3], r[4]);
        let (compiled, documented, expected, area, angle) = (r[5], r[6], r[7], r[8], r[9]);
        let mut c = PathSteeringPp::new(axis(), 0.5, 2.8).unwrap();
        assert!(c.set_preview_distance(4.));
        let frame = pose(x, y, yaw, 5., 0.);
        c.reset(frame.frame).unwrap();
        let s = c.advance(frame, 0., 0.1).unwrap();
        // Same tracker as the documented C++ class. The exact projection differs by the tracker tolerance.
        close(s.raw, documented, TOLERANCE, "documented output");
        close(s.raw, expected, 1e-3, "analytic output");
        close(s.target.x, r[10], 1e-3, "tracked target");
        assert!(
            (s.raw - compiled).abs() > 0.05,
            "compiled {compiled} agrees"
        );
        assert!(
            (area - angle).abs() > 0.1,
            "area {area} is not the angle {angle}"
        );
    }
}

#[test]
fn sr_keeps_its_gains_and_the_documented_arguments_apply() {
    let sr = |gains_first: bool, row: &[f64]| {
        let mut c = PathSteeringSr::new(dlc(), false, 0.5, 3.0).unwrap();
        let first = pose(-15., 1.2, 0.1, 7., 0.);
        if gains_first {
            assert!(c.set_gains(0.05, 2.));
        }
        c.reset(first.frame).unwrap();
        assert!(c.set_gains(0.05, 2.));
        let frame = pose(row[2], row[3], row[4], row[5], 0.);
        (c, frame)
    };
    // 2. The driver with the documented constructor arguments: the compiled driver steers other values.
    let mut c = sr(false, &scenarios(2)[0]).0;
    for r in scenarios(2) {
        let frame = pose(r[2], r[3], r[4], r[5], 0.);
        let s = c.advance(frame, 0., 0.125).unwrap();
        close(s.raw.clamp(-1., 1.), r[7], TOLERANCE, "documented steering");
        if r[1] > 0. {
            assert!(
                (s.raw - r[6]).abs() > 0.05,
                "compiled driver {} agrees",
                r[6]
            );
        }
    }
    // 3. A reset keeps the gains. The compiled controller outputs zero after a reset that came after SetGains.
    let mut c = sr(true, &scenarios(3)[0]).0;
    for r in scenarios(3) {
        let frame = pose(r[2], r[3], r[4], r[5], 0.);
        let s = c.advance(frame, 0., 0.125).unwrap();
        close(s.raw, r[7], TOLERANCE, "output after reset");
        assert_eq!(r[6], 0., "compiled output after the reset");
        assert!(s.raw != 0.);
    }
    // 4. The compiled search on a closed path has no end (exit status 124 of the time limit). Here it ends.
    assert_eq!(scenarios(4)[0][2], 124.);
    let square: Vec<Vec3> = [(0., 0.), (100., 0.), (100., 100.), (0., 100.)]
        .iter()
        .map(|&(x, y)| Vec3::new(x, y, 0.))
        .collect();
    let mut c =
        PathSteeringSr::new(BezierCurve::new(square, true).unwrap(), true, 0.5, 3.).unwrap();
    assert!(c.set_gains(0.1, 0.));
    let frame = pose(999., 1000., 0., 0., 0.);
    c.reset(frame.frame).unwrap();
    assert!(c.advance(frame, 0., 0.1).is_some());
}

#[test]
fn xt_heading_error_uses_the_chassis_heading_below_one_metre_per_second() {
    let rows = scenarios(5);
    assert_eq!(rows.len(), 5);
    for r in rows {
        let (speed, compiled, expected) = (r[2], r[3], r[4]);
        let mut c = PathSteeringXt::new(axis(), 0.45).unwrap();
        assert!(c.set_look_ahead_distance(3.) && c.set_gains(0.4, 0., 1., 0.));
        let frame = pose(0., 1., 0.5, speed, 0.3);
        c.reset(frame.frame).unwrap();
        let s = c.advance(frame, 0., 0.1).unwrap();
        close(s.raw, expected, 1e-9, "documented heading channel");
        if speed < 1. {
            assert!(
                (s.raw - compiled).abs() > 0.2,
                "compiled {compiled} agrees at {speed} m/s"
            );
        } else {
            close(compiled, expected, 1e-9, "compiled above 1 m/s");
        }
    }
}

#[test]
fn stanley_timer_clears_the_integral() {
    let rows = scenarios(6);
    assert_eq!(rows.len(), 40);
    let mut c = PathSteeringStanley::new(axis(), 0.5).unwrap();
    assert!(c.set_look_ahead_distance(5.) && c.set_gains(0., 0.01, 0.));
    let first = pose(-50., 1., 0., 2., 0.);
    c.reset(first.frame).unwrap();
    for r in rows {
        let k = r[1];
        let s = c
            .advance(pose(-50. + 2. * k, 1., 0., 2., 0.), r[2], 1.)
            .unwrap();
        close(s.raw, r[4], 1e-5, "output with the integral reset");
        if k < 30. {
            close(r[3], r[4], 1e-5, "compiled before the timer");
        } else {
            assert!(
                (r[3] - r[4]).abs() > 0.05,
                "compiled {} follows the reset at step {k}",
                r[3]
            );
        }
    }
}

#[test]
fn adaptive_speed_scales_the_distance_and_rejects_a_zero_time_gap() {
    let rows = scenarios(7);
    assert_eq!(rows.len(), 6);
    let at_rest = pose(0., 0., 0., 1., 0.);
    for r in rows {
        let (distance, compiled, expected) = (r[2], r[3], r[4]);
        let mut c = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
        c.reset(&at_rest).unwrap();
        let out = c.advance(&at_rest, 12., 3., 2., distance, 0., 0.1).unwrap();
        close(out, expected, TOLERANCE, "documented output");
        if distance == 1. {
            close(compiled, expected, TOLERANCE, "compiled below the minimum");
        } else {
            assert!(
                (out - compiled).abs() > 0.3,
                "compiled {compiled} agrees at {distance} m"
            );
        }
    }
    let row = &scenarios(8)[0];
    assert_eq!((row[2], row[3]), (-1., 1.));
    let mut c = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
    c.reset(&at_rest).unwrap();
    assert!(c.advance(&at_rest, 12., 0., 2., 5., 0., 0.1).is_none());
    assert!(c
        .advance(&at_rest, 12., 3., 2., 5., 0., 0.1)
        .unwrap()
        .is_finite());
}

// ChAdaptiveSpeedController.cpp:85-121 scales the distance as
// `(gap * d - d_min) / (gap - d_min)` and compares the scaled distance with
// the minimum. `compiled_quirks` gives that result: the compiled column of
// scenario 7, computed by the real C++ class. The default stays documented.
#[test]
fn adaptive_speed_compiled_quirks_give_the_cpp_scaling() {
    let at_rest = pose(0., 0., 0., 1., 0.);
    for r in scenarios(7) {
        let (distance, compiled, expected) = (r[2], r[3], r[4]);
        let mut c = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
        assert!(!c.compiled_quirks());
        c.set_compiled_quirks(true);
        assert!(c.compiled_quirks());
        c.reset(&at_rest).unwrap();
        let out = c.advance(&at_rest, 12., 3., 2., distance, 0., 0.1).unwrap();
        close(out, compiled, TOLERANCE, "compiled output");
        c.set_compiled_quirks(false);
        c.reset(&at_rest).unwrap();
        let out = c.advance(&at_rest, 12., 3., 2., distance, 0., 0.1).unwrap();
        close(out, expected, TOLERANCE, "documented output");
    }
    // Analytic, at 1 m/s with gain 1: gap 12 / 3 = 4 m, minimum 2 m,
    // distance 2.2 m. Documented: 4 (2.2 - 2) / 2 = 0.4 m, so 0.4 / 3 - 1.
    // Compiled: (8.8 - 2) / 2 = 3.4 m, so 3.4 / 3 - 1.
    for (quirks, want) in [(false, 0.4 / 3. - 1.), (true, 3.4 / 3. - 1.)] {
        let mut c = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
        c.set_compiled_quirks(quirks);
        c.reset(&at_rest).unwrap();
        let out = c.advance(&at_rest, 12., 3., 2., 2.2, 0., 0.1).unwrap();
        close(out, want, 1e-12, "analytic output");
    }
    // Distance 1.5 m: below the minimum, full braking documented; the
    // scaled distance (6 - 2) / 2 = 2 m is not above the minimum either.
    // Distance 1.9 m: scaled (7.6 - 2) / 2 = 2.8 m is above the minimum, so
    // the C++ does not brake: output 2.8 / 3 - 1.
    for (quirks, d, want) in [
        (false, 1.5, -1.),
        (true, 1.5, -1.),
        (false, 1.9, -1.),
        (true, 1.9, 2.8 / 3. - 1.),
    ] {
        let mut c = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
        c.set_compiled_quirks(quirks);
        c.reset(&at_rest).unwrap();
        let out = c.advance(&at_rest, 12., 3., 2., d, 0., 0.1).unwrap();
        close(out, want, 1e-12, "braking branch");
    }
}
