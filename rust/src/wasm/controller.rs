use super::geometry::{pose, DATA, INPUT};
use crate::{
    controller::{PathSteering, Pid},
    curve::BezierCurve,
};
use std::cell::RefCell;

thread_local! {
    static STEERING:RefCell<Option<PathSteering>> = const { RefCell::new(None) };
    pub(super) static PID: RefCell<Pid> = RefCell::new(Pid::default());
}

#[no_mangle]
pub extern "C" fn pid_gains(p: f64, i: f64, d: f64) -> bool {
    PID.with_borrow_mut(|pid| pid.set_gains(p, i, d))
}
#[no_mangle]
pub extern "C" fn pid_reset() {
    PID.with_borrow_mut(Pid::reset);
}
#[no_mangle]
pub extern "C" fn pid_update(error: f64, time: f64) -> f64 {
    PID.with_borrow_mut(|pid| pid.update(error, time).unwrap_or(f64::NAN))
}
#[no_mangle]
pub extern "C" fn pid_term(index: usize) -> f64 {
    PID.with_borrow(|pid| pid.terms().get(index).copied().unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn pid_update_limited(error: f64, time: f64, lower: f64, upper: f64) -> f64 {
    PID.with_borrow_mut(|pid| {
        pid.update_limited(error, time, lower, upper)
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn path_steering_init(
    closed: bool,
    rear: bool,
    lookahead: f64,
    p: f64,
    i: f64,
    d: f64,
) -> bool {
    let Some(controller) = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        PathSteering::new(
            BezierCurve::parse(text, closed)?,
            lookahead,
            [p, i, d],
            rear,
        )
    }) else {
        return false;
    };
    STEERING.with(|state| state.replace(Some(controller)));
    true
}

#[no_mangle]
pub extern "C" fn path_steering_segment() -> i32 {
    STEERING.with_borrow(|state| state.as_ref().map_or(-1, |s| s.tracked_segment() as i32))
}

#[no_mangle]
pub extern "C" fn path_steering_reset() -> bool {
    STEERING.with_borrow_mut(|state| {
        DATA.with_borrow(|v| {
            let Ok(frame) = v.as_slice().try_into() else {
                return false;
            };
            state
                .as_mut()
                .is_some_and(|controller| controller.reset(pose(frame)).is_some())
        })
    })
}

#[no_mangle]
pub extern "C" fn path_steering_advance(dt: f64) -> usize {
    STEERING
        .with_borrow_mut(|state| {
            DATA.with_borrow_mut(|v| {
                let frame = pose(v.as_slice().try_into().ok()?);
                let sample = state.as_mut()?.advance(frame, dt)?;
                let (s, t) = (sample.sentinel, sample.target);
                v.clear();
                v.extend([
                    s.x,
                    s.y,
                    s.z,
                    t.x,
                    t.y,
                    t.z,
                    sample.error,
                    sample.raw,
                    sample.steering,
                ]);
                Some(v.len())
            })
        })
        .unwrap_or(0)
}

use crate::controller::LaneChangeMonitor;
thread_local! {
    static LANE: RefCell<Option<LaneChangeMonitor>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn lane_monitor_init(dt: f64) -> bool {
    let Some(monitor) = LaneChangeMonitor::new(dt) else {
        return false;
    };
    LANE.set(Some(monitor));
    true
}

#[no_mangle]
pub extern "C" fn lane_monitor_reset() -> bool {
    LANE.with_borrow_mut(|state| {
        let Some(monitor) = state else {
            return false;
        };
        monitor.reset();
        true
    })
}

#[no_mangle]
pub extern "C" fn lane_monitor_advance(speed: f64, lateral: f64, steering: f64) -> usize {
    let Some(s) = LANE.with_borrow_mut(|state| state.as_mut()?.advance(speed, lateral, steering))
    else {
        return 0;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend([
            s.mean_speed,
            s.lateral_acceleration,
            s.steering_angle,
            s.steering_rate,
        ]);
        v.len()
    })
}

use crate::{driver::ClosedLoopDriver, kinematics::MovingFrame, math::Vec3};

thread_local! {
    static DRIVER:RefCell<Option<ClosedLoopDriver>>=const{RefCell::new(None)};
}

/// Pair a configured path tracker with the vehicle speed controller.
#[no_mangle]
pub extern "C" fn closed_loop_init(
    target: f64,
    p: f64,
    i: f64,
    d: f64,
    hold: f64,
    ramp: f64,
) -> bool {
    let Some(driver) =
        STEERING.with_borrow(|s| ClosedLoopDriver::new(s.clone()?, target, [p, i, d], hold, ramp))
    else {
        return false;
    };
    DRIVER.set(Some(driver));
    STEERING.set(None);
    true
}

#[no_mangle]
pub extern "C" fn closed_loop_target(speed: f64) -> bool {
    DRIVER.with_borrow_mut(|s| s.as_mut().is_some_and(|d| d.set_target_speed(speed)))
}

#[no_mangle]
pub extern "C" fn closed_loop_reset() -> bool {
    DATA.with_borrow(|v| {
        let Ok(frame) = v.as_slice().try_into() else {
            return false;
        };
        DRIVER.with_borrow_mut(|s| s.as_mut().is_some_and(|d| d.reset(pose(frame)).is_some()))
    })
}

/// DATA supplies reference position, quaternion and reference-origin velocity.
#[no_mangle]
pub extern "C" fn closed_loop_advance(time: f64, dt: f64) -> usize {
    DATA.with_borrow_mut(|v| {
        let [x, y, z, w, i, j, k, vx, vy, vz]: [f64; 10] = v.as_slice().try_into().ok()?;
        let reference = MovingFrame {
            frame: pose([x, y, z, w, i, j, k]),
            velocity: Vec3::new(vx, vy, vz),
            ..MovingFrame::default()
        };
        let out = DRIVER.with_borrow_mut(|s| s.as_mut()?.advance(reference, time, dt))?;
        let a = out.inputs;
        v.clear();
        v.extend([a.steering, a.throttle, a.brake, out.forward_speed]);
        if let Some(h) = out.tracking {
            let (s, t) = (h.sentinel, h.target);
            v.extend([s.x, s.y, s.z, t.x, t.y, t.z, h.error, h.raw, h.steering]);
        }
        Some(v.len())
    })
    .unwrap_or(0)
}
