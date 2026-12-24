//! A direction basis per Wasm instance.
use super::geometry::DATA;
use crate::{basis::Basis3, math::Vec3};
use std::cell::Cell;

thread_local! {
    static BASIS: Cell<Option<Basis3>> = const { Cell::new(None) };
}

#[no_mangle]
pub extern "C" fn basis_new(axis: u32) -> usize {
    let basis = DATA.with_borrow(|data| {
        let (direction, rest) = data.split_at_checked(3)?;
        let d = Vec3::new(direction[0], direction[1], direction[2]);
        let suggestion = match rest {
            [] => None,
            &[x, y, z] => Some(Vec3::new(x, y, z)),
            _ => return None,
        };
        match axis {
            0 => Basis3::from_axis_x(d, suggestion),
            1 => Basis3::from_axis_y(d, suggestion),
            2 => Basis3::from_axis_z(d, suggestion),
            _ => None,
        }
    });
    let Some(basis) = basis else { return 0 };
    BASIS.set(Some(basis));
    DATA.with_borrow_mut(|data| {
        data.clear();
        for v in basis.axes() {
            data.extend([v.x, v.y, v.z]);
        }
        let q = basis.quaternion();
        data.extend([q.w, q.x, q.y, q.z]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn basis_transform(x: f64, y: f64, z: f64, inverse: bool) -> usize {
    let v = Vec3::new(x, y, z);
    let Some(p) = BASIS.get().and_then(|basis| {
        if inverse {
            basis.inverse_transform(v)
        } else {
            basis.transform(v)
        }
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([p.x, p.y, p.z]);
        data.len()
    })
}
