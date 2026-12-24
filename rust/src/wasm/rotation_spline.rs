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

/// ComputeKnotUfromU (0) and ComputeUfromKnotU (1) of `u`; GetOrder,
/// GetClosed and the rotation and knot counts (2); Knots (3); Rotations as
/// WXYZ (4). Returns the value count, 0 without a curve or a finite result.
#[no_mangle]
pub extern "C" fn rotation_spline_info(kind: u32, u: f64) -> usize {
    let values: Option<Vec<f64>> = CURVE.with_borrow(|slot| {
        let curve = slot.as_ref()?;
        Some(match kind {
            0 => vec![curve.knot_u_from_u(u)?],
            1 => vec![curve.u_from_knot_u(u)?],
            2 => vec![
                curve.order() as f64,
                curve.closed() as u8 as f64,
                curve.rotations().len() as f64,
                curve.knots().len() as f64,
            ],
            3 => curve.knots().to_vec(),
            4 => curve
                .rotations()
                .iter()
                .flat_map(|q| [q.w, q.x, q.y, q.z])
                .collect(),
            _ => return None,
        })
    });
    let Some(values) = values else { return 0 };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(values);
        out.len()
    })
}
