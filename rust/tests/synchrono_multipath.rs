//! ChMultiplePathSteeringController against the C++ class
//! (synchrono-multipath.csv, src/tests/rust/synchrono-multipath.sh): three
//! lanes, one added later, lane changes and a reset along a weaving motion.
use chrono_rs::curve::BezierCurve;
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::synchrono::multipath::MultiPathSteering;

const CSV: &str = include_str!("synchrono-multipath.csv");
/// The closest-point search of ChBezierCurveTracker in the same order, and
/// the same PID arithmetic: 1e-11 relative to the value (the error derivative
/// reaches 8e2 when the controller jumps to a new lane).
const TOL: f64 = 1e-11;

fn lane(offset: f64) -> BezierCurve {
    let points = (0..=12)
        .map(|k| {
            let k = k as f64;
            Vec3::new(-10. + 10. * k, offset + 0.8 * (0.35 * k).sin(), 0.02 * k)
        })
        .collect();
    BezierCurve::new(points, false).unwrap()
}

fn controller() -> MultiPathSteering {
    let mut c = MultiPathSteering::new(vec![lane(0.), lane(3.5)], 0).unwrap();
    assert!(c.set_look_ahead_distance(5.));
    assert!(c.set_gains(0.5, 0.05, 0.1));
    c
}

#[test]
fn multi_path_steering_matches_the_cpp_class() {
    let mut c = controller();
    let mut worst = 0f64;
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 64);
    for f in &rows {
        let i = f[0] as usize;
        match i {
            20 => assert!(c.change_path(1)),
            35 => assert_eq!(c.add_path(lane(-3.5)), 2),
            40 => assert!(c.change_path(2)),
            55 => assert!(c.change_path(0)),
            _ => {}
        }
        assert_eq!(c.lane(), f[1] as usize);
        let pose = Frame {
            position: Vec3::new(f[4], f[5], f[6]),
            rotation: Quat::new(f[7], f[8], f[9], f[10]),
        };
        if f[2] == 1. {
            c.reset(pose).unwrap();
        }
        let s = c.advance(pose, f[3]).unwrap();
        let got = [
            s.sentinel.x,
            s.sentinel.y,
            s.sentinel.z,
            s.target.x,
            s.target.y,
            s.target.z,
            s.raw,
        ]
        .into_iter()
        .chain(c.errors());
        for (k, (a, b)) in got.zip(&f[11..]).enumerate() {
            let e = (a - b).abs() / b.abs().max(1.);
            assert!(e <= TOL, "step {i} column {}: {a} against {b}", 11 + k);
            worst = worst.max(e);
        }
        assert_eq!(s.steering, s.raw.clamp(-1., 1.));
    }
    println!("synchrono-multipath: 64 rows, largest relative error {worst:e}");
}

#[test]
fn invalid_input_is_rejected() {
    assert!(MultiPathSteering::new(vec![], 0).is_none());
    assert!(MultiPathSteering::new(vec![lane(0.)], 1).is_none());
    let mut c = controller();
    let pose = Frame {
        position: Vec3::new(0., 0., 0.),
        rotation: Quat::new(1., 0., 0., 0.),
    };
    c.reset(pose).unwrap();
    c.advance(pose, 0.1).unwrap();
    let before = format!("{c:?}");
    assert!(!c.change_path(2));
    assert!(!c.set_gains(f64::NAN, 0., 0.));
    assert!(!c.set_look_ahead_distance(f64::INFINITY));
    assert!(c.advance(pose, 0.).is_none());
    // A negative step gives finite numbers but is refused.
    assert!(c.advance(pose, -0.1).is_none());
    assert!(c.advance(pose, f64::NAN).is_none());
    let bad = Frame {
        position: Vec3::new(0., 0., 0.),
        rotation: Quat::new(0., 0., 0., 0.),
    };
    assert!(c.advance(bad, 0.1).is_none());
    assert!(c.reset(bad).is_none());
    assert_eq!(format!("{c:?}"), before);
    c.set_rear_steering(true);
    let a = c.clone().advance(pose, 0.1).unwrap();
    c.set_rear_steering(false);
    assert_eq!(c.advance(pose, 0.1).unwrap().raw, -a.raw);
}
