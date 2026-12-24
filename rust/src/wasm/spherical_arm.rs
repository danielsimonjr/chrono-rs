//! One immutable spherical arm per Wasm instance.
use super::geometry::{fields, pose, DATA};
use crate::spherical_arm::SphericalArm;
use std::cell::RefCell;

thread_local! {
    static ARM: RefCell<Option<SphericalArm>> = const { RefCell::new(None) };
}

fn setup(data: &[f64]) -> Option<SphericalArm> {
    let (poses, rest) = data.split_at_checked(49)?;
    let frames: [[f64; 7]; 7] = poses.as_chunks::<7>().0.try_into().ok()?;
    let (angles, lengths) = rest.split_first_chunk::<2>()?;
    if lengths.is_empty() {
        SphericalArm::infer(frames.map(pose), *angles)
    } else {
        SphericalArm::new(frames.map(pose), *angles, lengths.try_into().ok()?)
    }
}

/// Seven absolute poses (XYZ WXYZ), two vertical angles and optionally four lengths.
#[no_mangle]
pub extern "C" fn spherical_arm_new() -> bool {
    let Some(arm) = DATA.with_borrow(|data| setup(data)) else {
        return false;
    };
    ARM.with(|slot| slot.replace(Some(arm)));
    true
}

fn query(run: impl FnOnce(&SphericalArm, &mut Vec<f64>) -> Option<()>) -> usize {
    ARM.with_borrow(|slot| {
        let Some(arm) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            if run(arm, data).is_some() {
                data.len()
            } else {
                0
            }
        })
    })
}

#[no_mangle]
pub extern "C" fn spherical_arm_frames(relative: u32) -> usize {
    query(|arm, data| {
        let frames = match relative {
            0 => arm.absolute_frames(),
            1 => arm.relative_frames(),
            _ => return None,
        };
        data.clear();
        data.extend(frames.iter().copied().flat_map(fields));
        Some(())
    })
}

#[no_mangle]
pub extern "C" fn spherical_arm_lengths() -> usize {
    query(|arm, data| {
        data.clear();
        data.extend(arm.lengths());
        Some(())
    })
}

/// Six motor angles to the pose of link 0 through 6.
#[no_mangle]
pub extern "C" fn spherical_arm_link(index: usize) -> usize {
    query(|arm, data| {
        let frame = arm.link(data.as_slice().try_into().ok()?, index)?;
        data.clear();
        data.extend(fields(frame));
        Some(())
    })
}

/// Absolute tool pose to six motor angles.
#[no_mangle]
pub extern "C" fn spherical_arm_inverse() -> usize {
    query(|arm, data| {
        let q = arm.inverse(pose(data.as_slice().try_into().ok()?))?;
        data.clear();
        data.extend(q);
        Some(())
    })
}
