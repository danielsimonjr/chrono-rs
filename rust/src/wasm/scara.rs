//! SCARA tool poses in position XYZ and rotation WXYZ order.
use super::geometry::{fields, pose, DATA};
use crate::scara::Scara;
use std::cell::RefCell;

thread_local! {
    static ROBOT: RefCell<Option<Scara>> = const {RefCell::new(None)};
}

#[no_mangle]
pub extern "C" fn scara_new() -> bool {
    let model = DATA.with_borrow(|data| {
        let (transforms, lengths) = data.split_at_checked(35)?;
        let frames: &[[f64; 7]; 5] = transforms.as_chunks::<7>().0.try_into().ok()?;
        Scara::new(frames.map(pose), lengths.try_into().ok()?)
    });
    let Some(model) = model else { return false };
    ROBOT.set(Some(model));
    true
}

#[no_mangle]
pub extern "C" fn scara_forward(a: f64, b: f64, c: f64, d: f64) -> usize {
    let Some(f) = ROBOT.with_borrow(|model| model.as_ref()?.forward([a, b, c, d])) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(fields(f));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn scara_inverse(right_elbow: bool) -> usize {
    let Some(target) = DATA.with_borrow(|data| data.as_slice().try_into().ok()) else {
        return 0;
    };
    let Some(q) = ROBOT.with_borrow(|model| model.as_ref()?.inverse(pose(target), right_elbow))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(q);
        data.len()
    })
}
