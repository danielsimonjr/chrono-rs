use super::geometry::{pose, DATA, INPUT};
use crate::{
    controller::{
        PathSteering, PathSteeringPp, PathSteeringSr, PathSteeringStanley, PathSteeringXt, Pid,
        RecordedSteering, SteeringController,
    },
    curve::BezierCurve,
    driver::DataLog,
};
use std::cell::RefCell;

thread_local! {
    pub(super) static STEERING:RefCell<Option<PathSteering>> = const { RefCell::new(None) };
    static PATHCTL:RefCell<Option<RecordedSteering>> = const { RefCell::new(None) };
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

/// Like `path_steering_init`, with the gains and the look-ahead distance from
/// the file text that precedes the path text, separated by a NUL byte.
#[no_mangle]
pub extern "C" fn path_steering_init_json(closed: bool, rear: bool) -> bool {
    let Some(controller) = INPUT.with_borrow(|bytes| {
        let (json, path) = std::str::from_utf8(bytes).ok()?.split_once('\0')?;
        PathSteering::from_json(json, BezierCurve::parse(path, closed)?, rear)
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

/// Build one of the other steering controllers. Kinds: 1 XT, 2 SR, 3 Stanley,
/// 4 pure pursuit. INPUT holds the path, or a JSON description, a NUL byte and
/// the path when `json` is set. DATA holds [lookahead, p0, p1, p2, p3, p4]:
/// XT (Kp, Wy, Wh, Wa, maximum wheel angle), SR (Klat, Kug, preview time,
/// maximum wheel angle, axle space), Stanley (Kp, Ki, Kd, dead zone, maximum
/// wheel angle), pure pursuit (Kdd, Vstart, maximum wheel angle, wheel base).
/// A JSON description supplies the values that its file defines. `closed`
/// closes the path and, for SR, joins its last point to the first.
#[no_mangle]
pub extern "C" fn path_controller_init(kind: u32, closed: bool, rear: bool, json: bool) -> bool {
    let Some(controller) = (|| {
        let [look, p0, p1, p2, p3, p4]: [f64; 6] =
            DATA.with_borrow(|v| v.as_slice().try_into().ok())?;
        INPUT.with_borrow(|bytes| {
            let text = std::str::from_utf8(bytes).ok()?;
            let (description, text) = match json {
                true => text.split_once('\0').map(|(j, p)| (Some(j), p))?,
                false => (None, text),
            };
            let path = BezierCurve::parse(text, closed)?;
            Some(match kind {
                1 => {
                    let mut c = match description {
                        Some(j) => PathSteeringXt::from_json(j, path, p4)?,
                        None => {
                            let mut c = PathSteeringXt::new(path, p4)?;
                            (c.set_gains(p0, p1, p2, p3) && c.set_look_ahead_distance(look))
                                .then_some(())?;
                            c
                        }
                    };
                    c.set_rear_steering(rear);
                    SteeringController::from(c)
                }
                2 => {
                    let mut c = match description {
                        Some(j) => PathSteeringSr::from_json(j, path, closed, p3, p4)?,
                        None => {
                            let mut c = PathSteeringSr::new(path, closed, p3, p4)?;
                            (c.set_gains(p0, p1) && c.set_preview_time(p2)).then_some(())?;
                            c
                        }
                    };
                    c.set_rear_steering(rear);
                    c.into()
                }
                3 => {
                    let mut c = match description {
                        Some(j) => PathSteeringStanley::from_json(j, path, p4)?,
                        None => {
                            let mut c = PathSteeringStanley::new(path, p4)?;
                            (c.set_gains(p0, p1, p2)
                                && c.set_dead_zone(p3)
                                && c.set_look_ahead_distance(look))
                            .then_some(())?;
                            c
                        }
                    };
                    c.set_rear_steering(rear);
                    c.into()
                }
                4 => {
                    let mut c = match description {
                        Some(j) => PathSteeringPp::from_json(j, path, p2, p3)?,
                        None => {
                            let mut c = PathSteeringPp::new(path, p2, p3)?;
                            (c.set_gain(p0)
                                && c.set_start_speed(p1)
                                && c.set_preview_distance(look))
                            .then_some(())?;
                            c
                        }
                    };
                    c.set_rear_steering(rear);
                    c.into()
                }
                _ => return None,
            })
        })
    })() else {
        return false;
    };
    PATHCTL.set(Some(RecordedSteering::new(controller)));
    true
}

#[no_mangle]
pub extern "C" fn path_controller_segment() -> i32 {
    PATHCTL.with_borrow(|s| s.as_ref().map_or(-1, |s| s.controller.segment() as i32))
}

#[no_mangle]
pub extern "C" fn path_controller_reset() -> bool {
    DATA.with_borrow(|v| {
        let Ok(frame) = v.as_slice().try_into() else {
            return false;
        };
        PATHCTL.with_borrow_mut(|s| {
            s.as_mut()
                .is_some_and(|c| c.controller.reset(pose(frame)).is_some())
        })
    })
}

/// DATA supplies position, quaternion and reference-origin velocity. The
/// result is the sentinel, the target, the error, the raw and the clipped output.
#[no_mangle]
pub extern "C" fn path_controller_advance(time: f64, dt: f64) -> usize {
    DATA.with_borrow_mut(|v| {
        let [x, y, z, w, i, j, k, vx, vy, vz]: [f64; 10] = v.as_slice().try_into().ok()?;
        let frame = MovingFrame {
            frame: pose([x, y, z, w, i, j, k]),
            velocity: Vec3::new(vx, vy, vz),
            ..MovingFrame::default()
        };
        let s = PATHCTL.with_borrow_mut(|c| c.as_mut()?.advance(frame, time, dt))?;
        let (a, t) = (s.sentinel, s.target);
        v.clear();
        v.extend([a.x, a.y, a.z, t.x, t.y, t.z, s.error, s.raw, s.steering]);
        Some(v.len())
    })
    .unwrap_or(0)
}

/// Data collection of the path controller: `op` 0 stops it, 1 starts it, any
/// other value leaves it. Returns 1 while it is enabled plus 2 once data are
/// available, or -1 without a controller.
#[no_mangle]
pub extern "C" fn path_controller_collect(op: u32) -> i32 {
    PATHCTL.with_borrow_mut(|c| c.as_mut().map_or(-1, |c| collect(&mut c.log, op)))
}

/// The `WriteOutputFile` text in INPUT: its length plus one, or 0 when data
/// collection never started.
#[no_mangle]
pub extern "C" fn path_controller_output() -> usize {
    PATHCTL.with_borrow(|c| c.as_ref().map_or(0, |c| log_text(&c.log)))
}

pub(super) fn collect(log: &mut DataLog, op: u32) -> i32 {
    match op {
        0 => log.stop(),
        1 => log.start(),
        _ => {}
    }
    i32::from(log.is_enabled()) + 2 * i32::from(log.is_available())
}

pub(super) fn log_text(log: &DataLog) -> usize {
    log.text().map_or(0, |text| {
        INPUT.set(text.as_bytes().to_vec());
        text.len() + 1
    })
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
    let Some(driver) = STEERING
        .with_borrow(|s| s.clone().map(SteeringController::from))
        .or_else(|| PATHCTL.with_borrow(|c| Some(c.as_ref()?.controller.clone())))
        .and_then(|c| ClosedLoopDriver::new(c, target, [p, i, d], hold, ramp))
    else {
        return false;
    };
    DRIVER.set(Some(driver));
    STEERING.set(None);
    PATHCTL.set(None);
    true
}

#[no_mangle]
pub extern "C" fn closed_loop_target(speed: f64) -> bool {
    DRIVER.with_borrow_mut(|s| s.as_mut().is_some_and(|d| d.set_target_speed(speed)))
}

/// `SetThresholdThrottle`.
#[no_mangle]
pub extern "C" fn closed_loop_threshold(value: f64) -> bool {
    DRIVER.with_borrow_mut(|d| d.as_mut().is_some_and(|d| d.set_throttle_threshold(value)))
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
