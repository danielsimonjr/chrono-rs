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
