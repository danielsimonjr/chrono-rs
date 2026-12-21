use super::{geometry::INPUT, Vec3};
use crate::ros::ImuHandler;
use std::cell::RefCell;

thread_local! {
    static IMU: RefCell<Option<ImuHandler>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn ros_imu_init(rate: f64) -> bool {
    let Some(handler) =
        INPUT.with_borrow(|data| ImuHandler::new(rate, std::str::from_utf8(data).ok()?))
    else {
        return false;
    };
    IMU.set(Some(handler));
    true
}

/// Positive byte length, zero when no message is due, or -1 on rejection.
#[no_mangle]
pub extern "C" fn ros_imu_advance(
    time: f64,
    dt: f64,
    ax: f64,
    ay: f64,
    az: f64,
    gx: f64,
    gy: f64,
    gz: f64,
) -> i32 {
    IMU.with_borrow_mut(|slot| {
        let Some(handler) = slot else {
            return -1;
        };
        match handler.advance(time, dt, Vec3::new(ax, ay, az), Vec3::new(gx, gy, gz)) {
            Ok(Some(packet)) => {
                let len = packet.len();
                INPUT.set(packet);
                len as i32
            }
            Ok(None) => 0,
            Err(_) => -1,
        }
    })
}

#[no_mangle]
pub extern "C" fn ros_imu_ticks() -> f64 {
    IMU.with_borrow(|slot| slot.as_ref().map_or(0., |h| h.tick_count() as f64))
}
