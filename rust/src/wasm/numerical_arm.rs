//! Industrial arm poses use XYZ followed by quaternion WXYZ.
use super::geometry::{fields, pose, Input, DATA};
use crate::{
    industrial_kinematics::{IkWarning, IndustrialKinematics},
    numerical_arm::{IkOptions, NumericalArm},
};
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

/// `IndustrialKinematicsNdofNumerical()`: an arm without joints.
#[no_mangle]
pub extern "C" fn numerical_arm_default() {
    ARM.set(Some(NumericalArm::default()));
}

/// Absolute poses from the base to the tool.
#[no_mangle]
pub extern "C" fn numerical_arm_coords() -> bool {
    let input = Input::take();
    let (poses, []) = input.as_chunks::<7>() else {
        return false;
    };
    if poses.len() > 65 {
        return false;
    }
    let frames: Vec<_> = poses.iter().copied().map(pose).collect();
    ARM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|arm| arm.setup_coords(&frames).is_ok())
    })
}

#[no_mangle]
pub extern "C" fn numerical_arm_flags(verbose: bool, compiled_quirks: bool) -> bool {
    ARM.with_borrow_mut(|slot| {
        let Some(arm) = slot else {
            return false;
        };
        arm.set_verbose(verbose);
        arm.set_compiled_quirks(compiled_quirks);
        true
    })
}

/// Joint count, or the count plus 128 for a verbose arm. -1 without an arm.
#[no_mangle]
pub extern "C" fn numerical_arm_state() -> i32 {
    ARM.with_borrow(|slot| {
        slot.as_ref().map_or(-1, |arm| {
            arm.num_joints() as i32 + 128 * i32::from(arm.verbose())
        })
    })
}

/// `GetIK` of the target pose and the seed: a converged flag, the number of
/// warnings (0 revert to the seed, 1 fallback to substeps, 2 substeps failed),
/// the warnings and then the joints.
#[no_mangle]
pub extern "C" fn numerical_arm_solve(
    tolerance: f64,
    max_iterations: usize,
    substeps: usize,
) -> usize {
    let input = Input::take();
    let Some((target, seed)) = input.split_first_chunk::<7>() else {
        return 0;
    };
    let options = IkOptions {
        tolerance,
        max_iterations,
        substeps,
    };
    let Some(outcome) = ARM.with_borrow(|slot| {
        slot.as_ref()?
            .inverse_or_seed(pose(*target), seed, options)
            .ok()
    }) else {
        return 0;
    };
    let mut out = vec![f64::from(outcome.converged), outcome.warnings.len() as f64];
    out.extend(outcome.warnings.iter().map(|w| match w {
        IkWarning::RevertToSeed => 0.,
        IkWarning::Fallback => 1.,
        IkWarning::SubstepsFailed => 2.,
    }));
    out.extend(outcome.joints);
    input.publish_within(out, 128)
}
