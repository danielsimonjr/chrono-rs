//! Replay core-body-frame.csv: the frame transforms, the two applied-force
//! wrenches and the accumulators of ChBodyFrame on a ChBody. Chrono rotates
//! with the rotation matrix of the frame and Rust with the quaternion, so
//! the last bits differ (largest scaled error 1.8e-15): the tolerance is
//! 1e-14 times (1 + |value|), which
//! holds the largest entries (about 1e4 N m on the far body) to 1e-10 N m.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::Body,
};

const RELATIVE: f64 = 1e-14;

fn rows() -> Vec<Vec<f64>> {
    include_str!("core-body-frame.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v(r: &[f64], i: usize) -> Vec3 {
    Vec3::new(r[i], r[i + 1], r[i + 2])
}

/// The values of one row after its 17 inputs, in the order of the CSV.
fn replay(r: &[f64]) -> Vec<f64> {
    let mut body = Body::new(1., v(r, 1)).unwrap();
    body.orientation = Quat::new(r[4], r[5], r[6], r[7]);
    let (force, point, torque) = (v(r, 8), v(r, 11), v(r, 14));
    let wl = body
        .applied_force_local_to_wrench_parent(force, point)
        .unwrap();
    let wp = body.applied_force_parent_to_wrench_parent(force, point);
    let mut out = Vec::new();
    let mut put = |x: Vec3| out.extend([x.x, x.y, x.z]);
    put(wl.force);
    put(wl.torque);
    put(wp.force);
    put(wp.torque);
    put(body.point_local_to_parent(point).unwrap());
    put(body.point_parent_to_local(point).unwrap());
    put(body.direction_local_to_parent(force).unwrap());
    put(body.direction_parent_to_local(force).unwrap());
    let a = body.add_accumulator().unwrap();
    assert!(body.accumulate_force(a, force, point, true));
    assert!(body.accumulate_force(a, force, point, false));
    assert!(body.accumulate_torque(a, torque, true));
    assert!(body.accumulate_torque(a, torque, false));
    let slot = body.accumulator(a).unwrap();
    put(slot.force);
    put(slot.torque);
    assert!(body.empty_accumulator(a));
    let slot = body.accumulator(a).unwrap();
    put(slot.force);
    put(slot.torque);
    out
}

#[test]
fn body_frame_matches_cpp() {
    let rows = rows();
    assert_eq!(rows.len(), 9);
    let mut worst: f64 = 0.;
    for r in &rows {
        assert_eq!(r.len(), 17 + 12 * 3);
        let actual = replay(r);
        for (k, (a, e)) in actual.iter().zip(&r[17..]).enumerate() {
            let error = (a - e).abs();
            worst = worst.max(error / (1. + e.abs()));
            assert!(
                error <= RELATIVE * (1. + e.abs()),
                "case {} value {k}: {a} vs {e}",
                r[0]
            );
        }
    }
    println!("largest scaled error {worst:e}");
}

#[test]
fn degenerate_orientation_is_rejected_unchanged() {
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    let a = body.add_accumulator().unwrap();
    body.orientation = Quat::new(0., 0., 0., 0.);
    let f = Vec3::new(1., 2., 3.);
    assert!(body.applied_force_local_to_wrench_parent(f, f).is_none());
    assert!(body.point_local_to_parent(f).is_none());
    assert!(body.point_parent_to_local(f).is_none());
    assert!(body.direction_local_to_parent(f).is_none());
    assert!(body.direction_parent_to_local(f).is_none());
    assert!(!body.accumulate_force(a, f, f, true));
    assert!(!body.accumulate_force(a, f, f, false));
    assert!(!body.accumulate_torque(a, f, false));
    assert_eq!(body.accumulator(a).unwrap().force, Vec3::ZERO);
    assert_eq!(body.accumulator(a).unwrap().torque, Vec3::ZERO);
    assert!(!body.accumulate_force(a + 1, f, f, false));
}
