//! SCARA tool poses in position XYZ and rotation WXYZ order.
use super::geometry::{fields, pose, Input, DATA};
use crate::{industrial_kinematics::IndustrialKinematics, scara::Scara};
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

/// `IndustrialKinematicsSCARA()`: a robot without joints.
#[no_mangle]
pub extern "C" fn scara_default() {
    ROBOT.set(Some(Scara::default()));
}

fn edit(run: impl FnOnce(&mut Scara) -> bool) -> bool {
    ROBOT.with_borrow_mut(|slot| slot.as_mut().is_some_and(run))
}

/// Five absolute poses.
#[no_mangle]
pub extern "C" fn scara_coords() -> bool {
    let input = Input::take();
    let (poses, []) = input.as_chunks::<7>() else {
        return false;
    };
    let Ok(poses) = <[[f64; 7]; 5]>::try_from(poses) else {
        return false;
    };
    edit(|robot| robot.setup_coords(poses.map(pose)))
}

/// Five lengths in the input array and the elbow of `scara_inverse_selected`.
#[no_mangle]
pub extern "C" fn scara_geometry(right_elbow: bool) -> bool {
    let input = Input::take();
    let Ok(lengths) = <[f64; 5]>::try_from(&input[..]) else {
        return false;
    };
    edit(|robot| robot.setup_geometry(lengths, right_elbow))
}

#[no_mangle]
pub extern "C" fn scara_flags(verbose: bool, compiled_quirks: bool) -> bool {
    edit(|robot| {
        robot.set_verbose(verbose);
        robot.set_compiled_quirks(compiled_quirks);
        true
    })
}

/// Joint count, verbosity flag, right-elbow flag and five lengths.
#[no_mangle]
pub extern "C" fn scara_state() -> usize {
    ROBOT.with_borrow(|slot| {
        let Some(robot) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                robot.num_joints() as f64,
                f64::from(robot.verbose()),
                f64::from(robot.right_elbow()),
            ]);
            data.extend(robot.lengths());
            data.len()
        })
    })
}

/// The inverse with the elbow of `scara_geometry`.
#[no_mangle]
pub extern "C" fn scara_inverse_selected() -> usize {
    let right_elbow = ROBOT.with_borrow(|slot| slot.as_ref().map(Scara::right_elbow));
    right_elbow.map_or(0, |right| scara_inverse(right))
}
