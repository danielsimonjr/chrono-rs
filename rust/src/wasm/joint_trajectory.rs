use super::geometry::DATA;
use crate::joint_trajectory::{JointTrajectory, TimeLaw, TrajectoryInterpolator, MAX_SCALARS};
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<Option<JointTrajectory>> = const {RefCell::new(None)};
}

/// `Setup` from waypoint rows followed by optional segment durations. Return the
/// times as `joint_trajectory_times` does.
#[no_mangle]
pub extern "C" fn joint_trajectory_create(
    duration: f64,
    count: usize,
    width: usize,
    law: u32,
) -> usize {
    let law = match law {
        0 => TimeLaw::Linear,
        1 => TimeLaw::Poly345,
        2 => TimeLaw::ConstAcc,
        3 => TimeLaw::Cycloidal,
        _ => return 0,
    };
    if !(2..=65536).contains(&count) || !(1..=4096).contains(&width) || count * width > MAX_SCALARS
    {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        let Some((rows, times)) = data.split_at_checked(count * width) else {
            return 0;
        };
        let waypoints: Vec<_> = rows.chunks_exact(width).map(<[f64]>::to_vec).collect();
        let done = MODEL.with_borrow_mut(|cell| {
            cell.get_or_insert_default().setup(
                duration,
                &waypoints,
                law,
                (!times.is_empty()).then_some(times),
            )
        });
        if !done {
            return 0;
        }
        times_of(data)
    })
}

// Total time, number of durations, durations and cumulative times.
fn times_of(data: &mut Vec<f64>) -> usize {
    MODEL.with_borrow(|cell| {
        let Some(model) = cell else {
            return 0;
        };
        data.clear();
        data.extend([model.total_motion_time(), model.durations().len() as f64]);
        data.extend_from_slice(model.durations());
        data.extend_from_slice(model.cumulative());
        data.len()
    })
}

/// `TrajectoryInterpolatorJointSpace()`: no joints and no times.
#[no_mangle]
pub extern "C" fn joint_trajectory_default(compiled_quirks: bool) {
    let mut model = JointTrajectory::default();
    model.set_compiled_quirks(compiled_quirks);
    MODEL.set(Some(model));
}

#[no_mangle]
pub extern "C" fn joint_trajectory_times() -> usize {
    DATA.with_borrow_mut(times_of)
}

#[no_mangle]
pub extern "C" fn joint_trajectory_total(total: f64) -> bool {
    MODEL.with_borrow_mut(|cell| {
        cell.as_mut()
            .is_some_and(|m| m.set_total_motion_time(total))
    })
}

/// One duration for each leg in the input array.
#[no_mangle]
pub extern "C" fn joint_trajectory_durations() -> bool {
    DATA.with_borrow(|data| {
        MODEL.with_borrow_mut(|cell| cell.as_mut().is_some_and(|m| m.set_durations(data)))
    })
}

#[no_mangle]
pub extern "C" fn joint_trajectory_sample(time: f64) -> usize {
    let Some(samples) = MODEL.with_borrow(|slot| slot.as_ref()?.sample(time)) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(samples.into_iter().flatten());
        data.len()
    })
}
