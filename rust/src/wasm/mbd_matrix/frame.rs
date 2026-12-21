//! A frame occupies seven doubles (position XYZ and rotation WXYZ).
use super::{flat, read, run};
use crate::math::{Frame, Quat, Vec3, Wrench};

fn v(d: &[f64]) -> Vec3 {
    Vec3::new(d[0], d[1], d[2])
}
fn q(d: &[f64]) -> Quat {
    Quat::new(d[0], d[1], d[2], d[3])
}
fn unit(d: &[f64]) -> Option<Quat> {
    let rotation = q(d);
    ((rotation.norm() - 1.).abs() <= 1e-10).then_some(rotation)
}
fn pose(d: &[f64]) -> Option<Frame> {
    Some(Frame {
        position: v(d),
        rotation: unit(&d[3..])?,
    })
}
fn xyz(v: Vec3) -> Vec<f64> {
    vec![v.x, v.y, v.z]
}
fn packed(frame: Frame) -> Vec<f64> {
    let mut out = xyz(frame.position);
    out.extend(frame.rotation.components());
    out
}

/// 0 normalizes, 1–4 construct and describe rotations, 5–10 transform
/// points, directions and wrenches. 11–19 compose or compare poses.
#[no_mangle]
pub extern "C" fn frame_op(mode: u32) -> usize {
    run(|data| {
        if mode <= 2 {
            return Some(packed(match (mode, data.len()) {
                (0, 7) => Frame::new(v(data), q(&data[3..])),
                (1, 12) => Frame::from_rotation_matrix(v(data), read::<3, 3>(&data[3..])?)?,
                (2, 7) => Frame::from_angle_axis(v(data), data[3], v(&data[4..]))?,
                _ => return None,
            }));
        }
        let (base, rest) = data.split_at_checked(7)?;
        let a = pose(base)?;
        Some(match (mode, rest.len()) {
            (3, 0) => flat(a.rotation_matrix()?),
            (4, 0) => {
                let (angle, axis) = a.rotation.angle_axis()?;
                vec![angle, axis.x, axis.y, axis.z]
            }
            (5, 3) => xyz(a * v(rest)),
            (6, 3) => xyz(a.inverse_transform_point(v(rest))),
            (7, 3) => xyz(a.transform_direction(v(rest))),
            (8, 3) => xyz(a.inverse_transform_direction(v(rest))),
            (9 | 10, 6) => {
                let wrench = Wrench {
                    force: v(rest),
                    torque: v(&rest[3..]),
                };
                let w = if mode == 9 {
                    a.transform_wrench(wrench)
                } else {
                    a.inverse_transform_wrench(wrench)
                };
                let mut out = xyz(w.force);
                out.extend(xyz(w.torque));
                out
            }
            (11, 7) => packed(a * pose(rest)?),
            (12, 7) => packed(a.then(pose(rest)?)),
            (13, 7) => packed(a.inverse_transform_frame(pose(rest)?)),
            (14, 0) => packed(a.inverse()),
            (15, 3) => packed(v(rest) * a),
            (16, 4) => packed(unit(rest)? * a),
            (17, 4) => (a * unit(rest)?).components().to_vec(),
            (18, 7) => vec![f64::from(u8::from(a == pose(rest)?))],
            (19, 8) if rest[7] >= 0. => {
                vec![f64::from(u8::from(a.equals_within(pose(rest)?, rest[7])))]
            }
            _ => return None,
        })
    })
}
