use super::geometry::{fields, pose, DATA};
use crate::industrial_arm::IndustrialArm;
use crate::math::Vec3;
use std::cell::RefCell;

thread_local! {
    static ARM: RefCell<Option<IndustrialArm>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn industrial_arm_new() -> usize {
    let arm = DATA.with_borrow(|data| {
        let &[h, a, b, c, x, y, z, w, i, j, k, m1, m2, m3, m4, m5, m6] = data.as_slice() else {
            return None;
        };
        let base = pose([x, y, z, w, i, j, k]);
        IndustrialArm::new([h, a, b, c], base)?.with_masses([m1, m2, m3, m4, m5, m6])
    });
    let Some(arm) = arm else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for &f in arm.kinematics().absolute_frames() {
            data.extend(fields(f));
        }
        ARM.set(Some(arm));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn industrial_arm_sample() -> usize {
    let state = DATA.with_borrow(|data| {
        let &[a, b, c, d, e, f, x, y, z] = data.as_slice() else {
            return None;
        };
        ARM.with_borrow(|arm| arm.as_ref()?.sample([a, b, c, d, e, f], Vec3::new(x, y, z)))
    });
    let Some(state) = state else { return 0 };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(fields(state.tool));
        data.extend(state.compensation);
        for p in state.centers {
            data.extend([p.x, p.y, p.z]);
        }
        data.len()
    })
}
