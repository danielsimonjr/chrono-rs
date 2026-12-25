//! One spherical arm per Wasm instance.
use super::geometry::{fields, pose, Input, DATA};
use crate::{industrial_kinematics::IndustrialKinematics, spherical_arm::SphericalArm};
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

/// `IndustrialKinematics6dofSpherical()`: an arm without joints.
#[no_mangle]
pub extern "C" fn spherical_arm_default() {
    ARM.with(|slot| slot.replace(Some(SphericalArm::default())));
}

fn edit(run: impl FnOnce(&mut SphericalArm) -> bool) -> bool {
    ARM.with_borrow_mut(|slot| slot.as_mut().is_some_and(run))
}

/// Seven absolute poses.
#[no_mangle]
pub extern "C" fn spherical_arm_coords() -> bool {
    let input = Input::take();
    let (poses, []) = input.as_chunks::<7>() else {
        return false;
    };
    let Ok(poses) = <[[f64; 7]; 7]>::try_from(poses) else {
        return false;
    };
    edit(|arm| arm.setup_coords(poses.map(pose)))
}

/// Two vertical angles and four lengths.
#[no_mangle]
pub extern "C" fn spherical_arm_geometry(
    a: f64,
    b: f64,
    h: f64,
    l1: f64,
    l2: f64,
    l3: f64,
) -> bool {
    edit(|arm| arm.setup_geometry([a, b], [h, l1, l2, l3]))
}

#[no_mangle]
pub extern "C" fn spherical_arm_flags(verbose: bool, compiled_quirks: bool) -> bool {
    edit(|arm| {
        arm.set_verbose(verbose);
        arm.set_compiled_quirks(compiled_quirks);
        true
    })
}

/// Joint count, verbosity flag, two vertical angles and four lengths.
#[no_mangle]
pub extern "C" fn spherical_arm_state() -> usize {
    query(|arm, data| {
        data.clear();
        data.extend([arm.num_joints() as f64, f64::from(arm.verbose())]);
        data.extend(arm.vertical_angles());
        data.extend(arm.lengths());
        Some(())
    })
}

/// Six motor angles to the tool pose; the base of an arm without joints.
#[no_mangle]
pub extern "C" fn spherical_arm_forward() -> usize {
    query(|arm, data| {
        let frame = arm.forward(data.as_slice().try_into().ok()?)?;
        data.clear();
        data.extend(fields(frame));
        Some(())
    })
}
