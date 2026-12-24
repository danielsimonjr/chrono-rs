//! A frame occupies seven doubles (position XYZ and rotation WXYZ).
use super::{flat, read, run};
use crate::math::{Coordsys, Frame, Quat, Vec3, Wrench};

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

fn wrench(data: &[f64], apply: impl FnOnce(Wrench) -> Wrench) -> Vec<f64> {
    let w = apply(Wrench {
        force: v(data),
        torque: v(&data[3..]),
    });
    let mut out = xyz(w.force);
    out.extend(xyz(w.torque));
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
            (9, 6) => wrench(rest, |w| a.transform_wrench(w)),
            (10, 6) => wrench(rest, |w| a.inverse_transform_wrench(w)),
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

/// Raw coordinate pairs. 0 packs XYZ and WXYZ, 1 projects to 2D and 2
/// constructs from an angle and axis. Modes 5..13 and 15..19 correspond
/// to frame_op with raw coefficients. Modes 20..23 compare or mix frames.
#[no_mangle]
pub extern "C" fn coordsys_op(mode: u32) -> usize {
    run(|data| {
        let (base, rest) = data.split_at_checked(7)?;
        let a = Coordsys::from_components(base.try_into().ok()?);
        let b = || Coordsys::new(v(rest), q(&rest[3..]));
        let pack = |c: Coordsys| c.components().to_vec();
        Some(match (mode, rest.len()) {
            (0, 0) => pack(a),
            (1, 0) => pack(a.force_2d()),
            (2, 0) => pack(Coordsys::from_angle_axis(v(base), base[3], v(&base[4..]))?),
            (5, 3) => xyz(a * v(rest)),
            (6, 3) => xyz(a.inverse_transform_point(v(rest))),
            (7, 3) => xyz(a.transform_direction(v(rest))),
            (8, 3) => xyz(a.inverse_transform_direction(v(rest))),
            (9, 6) => wrench(rest, |w| a.transform_wrench(w)),
            (10, 6) => wrench(rest, |w| a.inverse_transform_wrench(w)),
            (11, 7) => pack(a * b()),
            (12, 7) => pack(a.then(b())),
            (13, 7) => pack(a.inverse_transform_coordsys(b())),
            (15, 3) => pack(v(rest) * a),
            (16, 4) => pack(q(rest) * a),
            (17, 4) => (a * q(rest)).components().to_vec(),
            (18, 7) => vec![f64::from(u8::from(a == b()))],
            (19, 8) if rest[7] >= 0. => vec![f64::from(u8::from(a.equals_within(b(), rest[7])))],
            (20, 7) => vec![f64::from(u8::from(a.all_less_equal(b())))],
            (21, 0) => packed(a.to_frame()?),
            (22, 7) => packed(a.transform_frame(pose(rest)?)?),
            (23, 7) => pack(pose(base)? * b()),
            _ => return None,
        })
    })
}
