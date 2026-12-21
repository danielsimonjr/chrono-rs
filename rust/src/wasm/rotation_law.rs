use super::{geometry::DATA, rotation::sequence};
use crate::{
    math::Vec3,
    rotation::quat_from_angles,
    rotation_law::{RotationAxis, RotationSample},
};

fn sample(data: &mut Vec<f64>, mode: u32, rates: u32) -> Option<usize> {
    if rates > 1 {
        return None;
    }
    let sample = if mode == 1 {
        // JS has already evaluated the scalar function and its derivatives.
        let &[x, y, z, angle, speed, acceleration] = data.as_slice() else {
            return None;
        };
        RotationAxis::new(Vec3::new(x, y, z), |_| [angle, speed, acceleration, 0.])?.evaluate(0.)?
    } else {
        let seq = sequence(mode)?;
        let rotation = |&[x, y, z]: &[f64; 3]| quat_from_angles(seq, Vec3::new(x, y, z));
        match (rates, data.as_chunks::<3>()) {
            (0, ([angles], [])) => {
                let q = rotation(angles)?;
                data.clear();
                data.extend([q.w, q.x, q.y, q.z]);
                return Some(4);
            }
            (1, ([a, q, b], [])) => {
                RotationSample::from_neighbors(rotation(a)?, rotation(q)?, rotation(b)?)?
            }
            _ => return None,
        }
    };
    let q = sample.rotation;
    data.clear();
    data.extend([q.w, q.x, q.y, q.z]);
    if rates == 1 {
        let v = sample.angular_velocity;
        let a = sample.angular_acceleration;
        data.extend([v.x, v.y, v.z, a.x, a.y, a.z]);
    }
    Some(data.len())
}

/// Mode 1 reads axis xyz, angle and two derivatives. Modes 2–5 follow
/// rotation_convert, with one angle triple or three consecutive triples
/// at t-h, t and t+h for rates. Returns 4 or 10 doubles, zero on error.
#[no_mangle]
pub extern "C" fn rotation_law_sample(mode: u32, rates: u32) -> usize {
    DATA.with_borrow_mut(|data| sample(data, mode, rates).unwrap_or(0))
}
