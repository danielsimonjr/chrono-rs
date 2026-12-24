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

/// ChROSIMUHandler::SetMagnetometerHandler by the rate of the magnetometer
/// handler. False with no change for a slower or invalid rate.
#[no_mangle]
pub extern "C" fn ros_imu_magnetometer(rate: f64) -> bool {
    IMU.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|h| h.set_magnetometer_handler(rate))
    })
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

use super::geometry::DATA;
use crate::{
    lidar::Return,
    ros::{ScanConfig, VehicleBridge},
};

thread_local! {
    static BRIDGE:RefCell<Option<VehicleBridge>>=const{RefCell::new(None)};
}

#[no_mangle]
pub extern "C" fn ros_vehicle_init(
    width: usize,
    horizontal_fov: f64,
    max_distance: f64,
    sensor_rate: f64,
    publish_rate: f64,
    driver_rate: f64,
) -> bool {
    let Some(frame_id) = INPUT.with_borrow(|s| std::str::from_utf8(s).ok().map(str::to_owned))
    else {
        return false;
    };
    let Some(bridge) = VehicleBridge::new(
        ScanConfig {
            frame_id,
            width,
            horizontal_fov,
            max_distance,
            sensor_rate,
            publish_rate,
        },
        driver_rate,
    ) else {
        return false;
    };
    BRIDGE.set(Some(bridge));
    true
}

fn bridge_call<T>(op: impl FnOnce(&mut VehicleBridge) -> Option<T>) -> Option<T> {
    BRIDGE.with_borrow_mut(|s| op(s.as_mut()?))
}

#[no_mangle]
pub extern "C" fn ros_vehicle_subscribe() -> u32 {
    bridge_call(|b| b.subscribe().ok()).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn ros_vehicle_unsubscribe(id: u32) -> bool {
    bridge_call(|b| b.unsubscribe(id).ok()).is_some()
}

#[no_mangle]
pub extern "C" fn ros_vehicle_receive(id: u32) -> i32 {
    match bridge_call(|b| b.receive(id).ok()) {
        Some(Some(bytes)) => {
            INPUT.set(bytes.to_vec());
            bytes.len() as i32
        }
        Some(None) => 0,
        None => -1,
    }
}

#[no_mangle]
pub extern "C" fn ros_vehicle_driver(steering: f64, throttle: f64, braking: f64) -> bool {
    bridge_call(|b| b.publish_driver(steering, throttle, braking).ok()).is_some()
}

/// Input interleaved range/intensity pairs, or zero columns during warm-up.
#[no_mangle]
pub extern "C" fn ros_vehicle_update(time: f64, dt: f64, columns: usize) -> usize {
    DATA.with_borrow_mut(|data| {
        if columns > 65536 || (columns != 0 && data.len() != columns * 2) {
            return 0;
        }
        let row = (columns != 0).then(|| {
            data.as_chunks::<2>()
                .0
                .iter()
                .map(|&[range, intensity]| Return {
                    range,
                    intensity,
                    ..Default::default()
                })
                .collect::<Vec<_>>()
        });
        let Some(s) = bridge_call(|b| b.update(time, dt, row.as_deref()).ok()) else {
            return 0;
        };
        data.clear();
        data.extend([
            s.inputs.steering,
            s.inputs.throttle,
            s.inputs.brake,
            s.driver_ticks as f64,
            s.scan_ticks as f64,
            f64::from(s.published),
        ]);
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn ros_vehicle_shutdown() {
    BRIDGE.set(None);
}
