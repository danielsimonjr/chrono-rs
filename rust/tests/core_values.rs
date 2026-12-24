//! ChVector2, ChVector3, ChFrame and ChFrameMoving value semantics.
use chrono_rs::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec2, Vec3},
};

fn append_vec(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn append_pose(out: &mut Vec<f64>, f: Frame) {
    append_vec(out, f.position);
    out.extend(f.rotation.components());
}

// Set(v) and assignment copy all components. Check that overwriting the
// source and then clearing it leave the earlier copies intact.
fn values<T: Copy + Default>(v: T, scalar: T, zero: T) -> [T; 8] {
    let mut a = T::default();
    let initial = a;
    let mut b = v;
    let original = b;
    a = b;
    b = scalar;
    let copied = a;
    a = b;
    let before_clear = b;
    b = zero;
    [initial, scalar, original, copied, before_clear, a, b, v]
}

#[test]
fn value_copies_survive_assignment_and_pose_edits() {
    let mut count = 0;
    for line in include_str!("core-values.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 106);
        let s = row[0];
        let v = Vec3::new(row[1], row[2], row[3]);
        let q = Quat::new(row[4], row[5], row[6], row[7]);
        let mut out = Vec::new();

        let p = Vec2::new(v.x, v.y);
        for x in values(p, Vec2::splat(s), Vec2::ZERO) {
            out.extend([x.x, x.y]);
        }
        for x in values(v, Vec3::splat(s), Vec3::ZERO) {
            append_vec(&mut out, x);
        }
        for axis in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            append_vec(&mut out, axis);
        }
        let base = Frame::new(v, q);
        let mut copy = base;
        let assigned = copy;
        copy.position = Vec3::splat(s);
        copy.rotation = Quat::FLIP_AROUND_X;
        for f in [base, assigned, copy] {
            append_pose(&mut out, f);
        }
        for f in [copy, assigned] {
            append_vec(&mut out, f.transform_point(v));
        }
        let motion = MovingFrame {
            frame: base,
            velocity: v,
            acceleration: Vec3::splat(s),
            ..MovingFrame::default()
        };
        let mut temp = motion;
        let result = temp;
        temp.velocity = Vec3::Z;
        append_pose(&mut out, result.frame);
        for x in [
            result.velocity,
            result.acceleration,
            temp.velocity,
            motion.velocity,
        ] {
            append_vec(&mut out, x);
        }
        assert_eq!(out, row[8..]);
        count += 1;
    }
    assert_eq!(count, 6);
}
