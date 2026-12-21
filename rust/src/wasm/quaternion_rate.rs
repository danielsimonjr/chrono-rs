use super::geometry::DATA;
use crate::{
    math::{Quat, Vec3},
    quaternion_rate::QuaternionRate,
};

fn quaternion(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

#[no_mangle]
pub extern "C" fn quaternion_rate(mode: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let rate = match (mode, data.as_slice()) {
            (0, [x, y, z]) => {
                let Some(q) = Quat::from_imaginary(Vec3::new(*x, *y, *z)) else {
                    return 0;
                };
                data.clear();
                data.extend(quaternion(q));
                return data.len();
            }
            (1..=3, [w, x, y, z, a, b, c, d, e, f]) => {
                let q = Quat::new(*w, *x, *y, *z);
                let first = Vec3::new(*a, *b, *c);
                let second = Vec3::new(*d, *e, *f);
                match mode {
                    1 => QuaternionRate::from_parent(q, first, second),
                    2 => QuaternionRate::from_local(q, first, second),
                    _ => QuaternionRate::from_imaginary(q, first, second),
                }
            }
            (4, [w, x, y, z, a, b, c, d, e, f, g, h]) => QuaternionRate::from_derivatives(
                Quat::new(*w, *x, *y, *z),
                Quat::new(*a, *b, *c, *d),
                Quat::new(*e, *f, *g, *h),
            ),
            _ => None,
        };
        let Some(rate) = rate else { return 0 };
        data.clear();
        for q in [rate.rotation(), rate.dt(), rate.dt2()] {
            data.extend(quaternion(q));
        }
        for (v, a) in [rate.parent(), rate.local()] {
            data.extend([v.x, v.y, v.z, a.x, a.y, a.z]);
        }
        data.len()
    })
}
