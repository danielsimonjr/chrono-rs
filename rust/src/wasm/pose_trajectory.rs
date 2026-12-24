use super::geometry::{fields, pose, DATA};
use crate::pose_trajectory::{PoseTrajectory, Position, Rotation, TimeLaw, Timing};
use std::cell::RefCell;

thread_local! {
    static TRAJECTORY:RefCell<Option<PoseTrajectory>>=const { RefCell::new(None) };
}

// Flat xyz + signed wxyz per waypoint, followed by optional leg durations.
#[no_mangle]
pub extern "C" fn pose_trajectory_new(
    n: usize,
    duration: f64,
    position: u32,
    rotation: u32,
    law: u32,
) -> usize {
    if !(2..=100_000).contains(&n) || law >= 8 {
        return 0;
    }
    let Some(path) = DATA.with_borrow_mut(|data| {
        let manual = match data.len() {
            size if size == 7 * n => None,
            size if size == 8 * n - 1 => Some(&data[7 * n..]),
            _ => return None,
        };
        let frames: Vec<_> = data[..7 * n]
            .as_chunks::<7>()
            .0
            .iter()
            .copied()
            .map(pose)
            .collect();
        let position =
            *[Position::Line, Position::BSpline2, Position::Bezier].get(position as usize)?;
        let rotation =
            *[Rotation::BSpline1, Rotation::BSpline2, Rotation::Squad].get(rotation as usize)?;
        let base = [
            TimeLaw::Linear,
            TimeLaw::Poly345,
            TimeLaw::ConstAcc,
            TimeLaw::Cycloidal,
        ][law as usize % 4];
        let timing = if law < 4 {
            Timing::Single(base)
        } else {
            Timing::Piecewise(base)
        };
        let path = PoseTrajectory::new(duration, &frames, position, rotation, timing, manual)?;
        data.clear();
        data.extend_from_slice(path.durations());
        data.extend_from_slice(path.cumulative());
        Some(path)
    }) else {
        return 0;
    };
    let size = path.durations().len() + path.cumulative().len();
    TRAJECTORY.with(|slot| slot.replace(Some(path)));
    size
}

#[no_mangle]
pub extern "C" fn pose_trajectory_parameter(time: f64) -> f64 {
    TRAJECTORY.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|path| path.parameter(time))
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn pose_trajectory_evaluate(time: f64) -> usize {
    let Some(frame) = TRAJECTORY.with_borrow(|slot| slot.as_ref()?.evaluate(time)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(fields(frame));
        data.len()
    })
}
