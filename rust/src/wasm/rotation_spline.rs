use super::geometry::DATA;
use crate::{math::Quat, rotation_spline::RotationSpline};
use std::cell::RefCell;

thread_local! {
    static CURVE: RefCell<Option<RotationSpline>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn rotation_spline_new(degree: usize, n: usize, closed: u32) -> bool {
    if !(1..=128).contains(&degree) || n <= degree || n > 1_000_000 || closed > 1 {
        return false;
    }
    let curve = DATA.with_borrow(|data| {
        let knots = match data.len() {
            len if len == 4 * n => None,
            len if len == 5 * n + degree + 1 => Some(data[4 * n..].to_vec()),
            _ => return None,
        };
        let controls = data[..4 * n]
            .as_chunks::<4>()
            .0
            .iter()
            .map(|q| Quat::new(q[0], q[1], q[2], q[3]))
            .collect();
        RotationSpline::new(degree, controls, knots, closed != 0)
    });
    let Some(curve) = curve else { return false };
    CURVE.with(|slot| slot.replace(Some(curve)));
    true
}

#[no_mangle]
pub extern "C" fn rotation_spline_sample(s: f64, before: f64, after: f64, rates: u32) -> usize {
    CURVE.with_borrow(|slot| {
        let Some(curve) = slot else { return 0 };
        DATA.with_borrow_mut(|out| {
            out.clear();
            match rates {
                0 => {
                    let Some(q) = curve.orientation(s) else {
                        return 0;
                    };
                    out.extend([q.w, q.x, q.y, q.z]);
                }
                1 => {
                    let Some(sample) = curve.sample(before, s, after) else {
                        return 0;
                    };
                    let q = sample.rotation;
                    let v = sample.angular_velocity;
                    let a = sample.angular_acceleration;
                    out.extend([q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]);
                }
                _ => return 0,
            }
            out.len()
        })
    })
}
