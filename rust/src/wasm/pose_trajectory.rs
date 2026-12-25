use super::geometry::{fields, pose, DATA};
use crate::{
    joint_trajectory::TrajectoryInterpolator,
    pose_trajectory::{PoseTrajectory, Position, Rotation, TimeLaw, Timing},
};
use std::cell::RefCell;

thread_local! {
    static TRAJECTORY:RefCell<Option<PoseTrajectory>>=const { RefCell::new(None) };
}

// Flat xyz + signed wxyz per waypoint, followed by optional leg durations. `laws` holds the law of the position plus
// eight times that of the rotation.
#[no_mangle]
pub extern "C" fn pose_trajectory_new(
    n: usize,
    duration: f64,
    position: u32,
    rotation: u32,
    laws: u32,
) -> usize {
    if !(2..=100_000).contains(&n) || laws >= 64 {
        return 0;
    }
    let accepted = DATA.with_borrow_mut(|data| {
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
        let timings = [laws % 8, laws / 8].map(|law| {
            let base = [
                TimeLaw::Linear,
                TimeLaw::Poly345,
                TimeLaw::ConstAcc,
                TimeLaw::Cycloidal,
            ][law as usize % 4];
            if law < 4 {
                Timing::Single(base)
            } else {
                Timing::Piecewise(base)
            }
        });
        TRAJECTORY.with_borrow_mut(|slot| {
            let path = slot.get_or_insert_default();
            path.setup(duration, &frames, position, rotation, timings, manual)
                .then_some(())
        })
    });
    accepted.map_or(0, |()| pose_trajectory_times())
}

/// `true` for the next `pose_trajectory_new` as compiled.
#[no_mangle]
pub extern "C" fn pose_trajectory_quirks(compiled: bool) {
    TRAJECTORY.with_borrow_mut(|slot| {
        slot.get_or_insert_default().set_compiled_quirks(compiled);
    });
}

/// `TrajectoryInterpolatorOperationSpace()`: no waypoints and no times.
#[no_mangle]
pub extern "C" fn pose_trajectory_default() {
    TRAJECTORY.set(Some(PoseTrajectory::default()));
}

/// Total time, number of durations, durations and cumulative times.
#[no_mangle]
pub extern "C" fn pose_trajectory_times() -> usize {
    TRAJECTORY.with_borrow(|slot| {
        let Some(path) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([path.duration(), path.durations().len() as f64]);
            data.extend_from_slice(path.durations());
            data.extend_from_slice(path.cumulative());
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn pose_trajectory_total(total: f64) -> bool {
    TRAJECTORY.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|path| path.set_total_motion_time(total))
    })
}

/// One duration for each leg in the input array.
#[no_mangle]
pub extern "C" fn pose_trajectory_durations() -> bool {
    DATA.with_borrow(|data| {
        TRAJECTORY
            .with_borrow_mut(|slot| slot.as_mut().is_some_and(|path| path.set_durations(data)))
    })
}

/// Position and signed quaternion of each waypoint. 0 without waypoints.
#[no_mangle]
pub extern "C" fn pose_trajectory_waypoints() -> usize {
    TRAJECTORY.with_borrow(|slot| {
        let Some(path) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            for (p, q) in path.positions().iter().zip(path.rotations()) {
                data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            }
            data.len()
        })
    })
}

/// Position and signed quaternion of the geometric functions at the path coordinate `u`.
#[no_mangle]
pub extern "C" fn pose_trajectory_geometry(u: f64) -> usize {
    let Some((p, q)) = TRAJECTORY.with_borrow(|slot| {
        let path = slot.as_ref()?;
        Some((path.position_at(u)?, path.rotation_at(u)?))
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn pose_trajectory_parameter(time: f64, rotation: bool) -> f64 {
    TRAJECTORY.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|path| {
                if rotation {
                    path.rotation_parameter(time)
                } else {
                    path.parameter(time)
                }
            })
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
