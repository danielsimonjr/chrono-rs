//! Rotation input and output share the geometry scratch buffer.
use super::geometry::DATA;
use crate::{
    math::{Quat, Vec3},
    rotation::{self, AngleSequence},
};

pub(super) fn sequence(code: u32) -> Option<AngleSequence> {
    match code {
        2 => Some(AngleSequence::EulerZxz),
        3 => Some(AngleSequence::CardanZxy),
        4 => Some(AngleSequence::CardanZyx),
        5 => Some(AngleSequence::CardanXyz),
        _ => None,
    }
}

fn convert(data: &mut Vec<f64>, from: u32, to: u32) -> Option<i32> {
    let input = data.as_slice();
    let vector = || {
        let &[x, y, z] = input else { return None };
        Some(Vec3::new(x, y, z))
    };
    let quat = || {
        let &[w, x, y, z] = input else { return None };
        Some(Quat::new(w, x, y, z))
    };
    if to == 0 {
        let q = match from {
            1 => rotation::quat_from_rodrigues(vector()?),
            _ => rotation::quat_from_angles(sequence(from)?, vector()?),
        }?;
        data.clear();
        data.extend([q.w, q.x, q.y, q.z]);
    } else {
        let v = match (from, to) {
            (0, 1) => rotation::rodrigues_from_quat(quat()?),
            (0, _) => rotation::angles_from_quat(sequence(to)?, quat()?),
            (1, _) => rotation::angles_from_rodrigues(sequence(to)?, vector()?),
            (_, 1) => rotation::rodrigues_from_angles(sequence(from)?, vector()?),
            _ => rotation::convert_angles(sequence(from)?, vector()?, sequence(to)?),
        }?;
        data.clear();
        data.extend([v.x, v.y, v.z]);
    }
    Some(data.len() as i32)
}

/// Codes 0 through 5 select quaternion, Rodrigues, ZXZ, ZXY, ZYX and XYZ.
/// Return the output length, or -1 without modifying the input on failure.
#[no_mangle]
pub extern "C" fn rotation_convert(from: u32, to: u32) -> i32 {
    DATA.with_borrow_mut(|data| convert(data, from, to).unwrap_or(-1))
}

fn operation(input: &[f64], kind: u32, seq: u32) -> Option<[f64; 4]> {
    let v = |i: usize| Vec3::new(input[i], input[i + 1], input[i + 2]);
    let q = |i: usize| Quat::new(input[i], input[i + 1], input[i + 2], input[i + 3]);
    let out = match (kind, seq, input.len()) {
        (0, 0, 4) => {
            let rotation::AngleAxis { angle, axis } = rotation::angle_axis_from_quat(q(0))?;
            return Some([angle, axis.x, axis.y, axis.z]);
        }
        (1, 0, 4) => rotation::quat_from_angle_axis(input[0], v(1))?,
        (2, 0, 8) => rotation::quat_dt_from_angle_axis(q(0), input[4], v(5))?,
        (3, 0, 12) => rotation::quat_dt2_from_angle_axis(input[0], v(1), q(4), q(8))?,
        (4, 0, 3) => Quat::from_rotation_vector(v(0))?,
        (5, 0, 4) => {
            let axis = q(0).rotation_vector()?;
            return Some([axis.x, axis.y, axis.z, 0.]);
        }
        (6, 0, 6) => rotation::quat_from_vectors(v(0), v(3))?,
        (7, 1, 7) => rotation::quat_dt_from_rodrigues(v(0), q(3))?,
        (8, 1, 7) => rotation::quat_dt2_from_rodrigues(v(0), q(3))?,
        (7, _, 7) => rotation::quat_dt_from_angles(sequence(seq)?, v(0), q(3))?,
        (8, _, 7) => rotation::quat_dt2_from_angles(sequence(seq)?, v(0), q(3))?,
        _ => return None,
    };
    Some([out.w, out.x, out.y, out.z])
}

/// Modes 0–3 angle-axis, 4–5 rotation vector, 6 direction alignment.
/// Modes 7–8 take rates and a WXYZ quaternion. Sequence codes 1–5 match
/// rotation_convert. Invalid inputs leave the shared DATA buffer intact.
#[no_mangle]
pub extern "C" fn rotation_operation(kind: u32, seq: u32) -> i32 {
    DATA.with_borrow_mut(|data| {
        let Some(values) = operation(data, kind, seq) else {
            return -1;
        };
        let len = if kind == 5 { 3 } else { 4 };
        data.clear();
        data.extend_from_slice(&values[..len]);
        len as i32
    })
}
