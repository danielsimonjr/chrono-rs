use super::geometry::DATA;
use crate::joint_trajectory::{JointTrajectory, TimeLaw};
use std::cell::RefCell;

thread_local! {
    static MODEL: RefCell<Option<JointTrajectory>> = const {RefCell::new(None)};
}

/// Read waypoint rows followed by optional segment durations. Return durations
/// and Chrono's cumulative times in the shared buffer.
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
    if !(2..=65536).contains(&count) || !(1..=4096).contains(&width) || count * width > 1_000_000 {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        let Some((rows, times)) = data.split_at_checked(count * width) else {
            return 0;
        };
        let waypoints: Vec<_> = rows.chunks_exact(width).map(<[f64]>::to_vec).collect();
        let Some(model) = JointTrajectory::new(
            duration,
            &waypoints,
            law,
            (!times.is_empty()).then_some(times),
        ) else {
            return 0;
        };
        data.clear();
        data.extend_from_slice(model.durations());
        data.extend_from_slice(model.cumulative());
        MODEL.with(|cell| cell.replace(Some(model)));
        data.len()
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
