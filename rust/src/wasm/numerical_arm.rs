//! Industrial arm poses use XYZ followed by quaternion WXYZ.
use super::geometry::{fields, pose, DATA};
use crate::numerical_arm::{IkOptions, NumericalArm};
use std::cell::RefCell;

thread_local! {
    static ARM: RefCell<Option<NumericalArm>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn numerical_arm_setup() -> bool {
    let arm = DATA.with_borrow(|data| {
        let (records, tail) = data.as_chunks::<7>();
        if !tail.is_empty() || !(2..=65).contains(&records.len()) {
            return None;
        }
        NumericalArm::new(&records.iter().copied().map(pose).collect::<Vec<_>>()).ok()
    });
    let Some(arm) = arm else {
        return false;
    };
    ARM.set(Some(arm));
    true
}

#[no_mangle]
pub extern "C" fn numerical_arm_forward(link: usize) -> usize {
    ARM.with_borrow(|arm| {
        let Some(arm) = arm else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let Ok(frame) = arm.forward_to(data, link) else {
                return 0;
            };
            data.clear();
            data.extend(fields(frame));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn numerical_arm_inverse(
    tolerance: f64,
    max_iterations: usize,
    substeps: usize,
) -> usize {
    ARM.with_borrow(|arm| {
        let Some(arm) = arm else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let Some((target, seed)) = data.split_first_chunk::<7>() else {
                return 0;
            };
            let options = IkOptions {
                tolerance,
                max_iterations,
                substeps,
            };
            let Ok(q) = arm.inverse(pose(*target), seed, options) else {
                return 0;
            };
            *data = q;
            data.len()
        })
    })
}
