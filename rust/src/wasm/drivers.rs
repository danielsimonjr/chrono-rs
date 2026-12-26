//! Exports for the adaptive cruise, AI and human drivers of
//! `rust/src/driver/`. Frames arrive in DATA as position, quaternion (w, x, y, z)
//! and, where a velocity is needed, the world velocity of the reference
//! origin: 7 or 10 numbers. Results leave in DATA.

use super::{
    controller::{collect, log_text, STEERING},
    geometry::{pose, DATA, INPUT, PATH},
};
use crate::{
    controller::SteeringSample,
    curve::BezierCurve,
    driver::{
        circle_path, double_lane_change_path, straight_line_path, AccDriver,
        AdaptiveSpeedController, AiDriver, DataDriver, DriverFeedback, DriverInputs,
        DriverPathLine, HumanDriver, InputKey, InputMode, InteractiveDriver, KeyboardMode,
        SpeedController, MAX_DATA_ENTRIES,
    },
    kinematics::MovingFrame,
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
    static SPEED: RefCell<Option<AdaptiveSpeedController>> = const { RefCell::new(None) };
    static SPEED_PID: RefCell<Option<SpeedController>> = const { RefCell::new(None) };
    static DATA_DRIVER: RefCell<Option<DataDriver>> = const { RefCell::new(None) };
    static ACC: RefCell<Option<AccDriver>> = const { RefCell::new(None) };
    static AI: RefCell<Option<AiDriver>> = const { RefCell::new(None) };
    static HUMAN: RefCell<Option<HumanDriver>> = const { RefCell::new(None) };
}

fn moving(values: &[f64]) -> Option<MovingFrame> {
    let [x, y, z, w, i, j, k, vx, vy, vz]: [f64; 10] = values.try_into().ok()?;
    Some(MovingFrame {
        frame: pose([x, y, z, w, i, j, k]),
        velocity: Vec3::new(vx, vy, vz),
        ..MovingFrame::default()
    })
}

fn tracking(v: &mut Vec<f64>, s: SteeringSample) {
    let (a, b) = (s.sentinel, s.target);
    v.extend([a.x, a.y, a.z, b.x, b.y, b.z, s.error, s.raw, s.steering]);
}

fn feedback(v: &mut Vec<f64>, out: DriverFeedback) {
    let a = out.inputs;
    v.clear();
    v.extend([a.steering, a.throttle, a.brake, out.forward_speed]);
    if let Some(s) = out.tracking {
        tracking(v, s);
    }
}

/// Build a ChVehiclePath curve into the path slot of the geometry exports:
/// `kind` 0 is StraightLinePath to (a, b, c) with `count` interior knots,
/// 1 is CirclePath with radius `a`, run `b` and `count` turns, and 2 is
/// DoubleLaneChangePath with ramp `a`, width `b`, length `c` and run `d`.
/// Returns the knot count, or 0 with the slot unchanged for invalid input.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn vehicle_path(
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    left: bool,
    count: i32,
) -> usize {
    let start = Vec3::new(x, y, z);
    let path = match kind {
        0 => u32::try_from(count)
            .ok()
            .and_then(|n| straight_line_path(start, Vec3::new(a, b, c), n)),
        1 => circle_path(start, a, b, left, count),
        2 => double_lane_change_path(start, a, b, c, d, left),
        _ => None,
    };
    let Some(path) = path else { return 0 };
    let n = path.knots().len();
    PATH.with(|p| p.replace(Some(path)));
    n
}

/// Make the adaptive speed controller from the three gains, or from the JSON
/// text of its file constructor when `json` is set.
#[no_mangle]
pub extern "C" fn adaptive_speed_init(kp: f64, ki: f64, kd: f64, json: bool) -> bool {
    let controller = if json {
        INPUT.with_borrow(|bytes| {
            std::str::from_utf8(bytes)
                .ok()
                .and_then(AdaptiveSpeedController::from_json)
        })
    } else {
        AdaptiveSpeedController::new([kp, ki, kd])
    };
    let ok = controller.is_some();
    if ok {
        SPEED.set(controller);
    }
    ok
}

/// DATA holds the reference frame: position, quaternion and world velocity.
#[no_mangle]
pub extern "C" fn adaptive_speed_reset() -> bool {
    DATA.with_borrow(|v| {
        let Some(frame) = moving(v) else {
            return false;
        };
        SPEED.with_borrow_mut(|c| c.as_mut().is_some_and(|c| c.reset(&frame).is_some()))
    })
}

/// Leave the controller output and the forward speed in DATA.
#[no_mangle]
pub extern "C" fn adaptive_speed_advance(
    target_speed: f64,
    time_gap: f64,
    min_distance: f64,
    distance: f64,
    time: f64,
    dt: f64,
) -> usize {
    DATA.with_borrow_mut(|v| {
        let frame = moving(v)?;
        let (output, speed) = SPEED.with_borrow_mut(|c| {
            let c = c.as_mut()?;
            let output = c.advance(
                &frame,
                target_speed,
                time_gap,
                min_distance,
                distance,
                time,
                dt,
            )?;
            Some((output, c.current_speed()))
        })?;
        v.clear();
        v.extend([output, speed]);
        Some(v.len())
    })
    .unwrap_or(0)
}

/// Make a ChDataDriver from the text in INPUT (`entries` false) or from the
/// rows of time, steering, throttle, braking and clutch in DATA. `sorted`
/// keeps the given order, as the C++ default does. `compiled_quirks` reads
/// text as Chrono on Linux does (see [DataDriver::parse_with]). Returns the
/// entry count, or 0 with the previous driver kept. At most
/// [MAX_DATA_ENTRIES] entries.
#[no_mangle]
pub extern "C" fn data_driver_init(
    entries: bool,
    automatic: bool,
    sorted: bool,
    compiled_quirks: bool,
) -> usize {
    let driver = if entries {
        DATA.with_borrow(|v| {
            let (rows, rest) = v.as_chunks::<5>();
            if !rest.is_empty() || rows.len() > MAX_DATA_ENTRIES {
                return None;
            }
            let rows = rows
                .iter()
                .map(|&[time, steering, throttle, brake, clutch]| {
                    let inputs = DriverInputs {
                        steering,
                        throttle,
                        brake,
                        clutch,
                    };
                    (time, inputs)
                });
            DataDriver::from_entries(rows.collect(), sorted)
        })
    } else {
        INPUT.with_borrow(|bytes| {
            let text = std::str::from_utf8(bytes).ok()?;
            DataDriver::parse_with(text, automatic, sorted, compiled_quirks)
        })
    };
    let Some(driver) = driver else { return 0 };
    let n = driver.entries().len();
    DATA_DRIVER.set(Some(driver));
    n
}

/// Leave the time-ordered entries in DATA, five numbers each.
#[no_mangle]
pub extern "C" fn data_driver_entries() -> usize {
    DATA_DRIVER.with_borrow(|d| {
        let Some(d) = d else { return 0 };
        DATA.with_borrow_mut(|v| {
            v.clear();
            for (t, u) in d.entries() {
                v.extend([*t, u.steering, u.throttle, u.brake, u.clutch]);
            }
            v.len()
        })
    })
}

/// Synchronize: leave steering, throttle, braking and clutch in DATA.
#[no_mangle]
pub extern "C" fn data_driver_sample(time: f64) -> usize {
    let Some(u) = DATA_DRIVER.with_borrow(|d| d.as_ref()?.sample(time)) else {
        return 0;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend([u.steering, u.throttle, u.brake, u.clutch]);
        v.len()
    })
}

/// Make a ChSpeedControllerPID from three gains, or from the JSON text in
/// INPUT when `json` is set.
#[no_mangle]
pub extern "C" fn speed_pid_init(kp: f64, ki: f64, kd: f64, json: bool) -> bool {
    let controller = if json {
        INPUT.with_borrow(|bytes| {
            std::str::from_utf8(bytes)
                .ok()
                .and_then(SpeedController::from_json)
        })
    } else {
        SpeedController::new([kp, ki, kd])
    };
    let ok = controller.is_some();
    if ok {
        SPEED_PID.set(controller);
    }
    ok
}

/// `op` 0 sets the gains, 1 resets from the frame in DATA, 2 starts and 3
/// stops data collection.
#[no_mangle]
pub extern "C" fn speed_pid_set(op: u32, kp: f64, ki: f64, kd: f64) -> bool {
    SPEED_PID.with_borrow_mut(|c| {
        let Some(c) = c.as_mut() else { return false };
        match op {
            0 => c.set_gains(kp, ki, kd),
            1 => DATA.with_borrow(|v| moving(v).is_some_and(|f| c.reset(&f).is_some())),
            2 => {
                c.start_data_collection();
                true
            }
            3 => {
                c.stop_data_collection();
                true
            }
            _ => false,
        }
    })
}

/// Advance from the frame in DATA. DATA then holds the output, the current
/// speed, the error, its derivative and integral, and the collection flag.
#[no_mangle]
pub extern "C" fn speed_pid_advance(target_speed: f64, time: f64, step: f64) -> usize {
    DATA.with_borrow_mut(|v| {
        let frame = moving(v)?;
        SPEED_PID.with_borrow_mut(|c| {
            let c = c.as_mut()?;
            let output = c.advance(&frame, target_speed, time, step)?;
            v.clear();
            v.push(output);
            v.push(c.current_speed());
            v.extend(c.error_terms());
            v.push(f64::from(u8::from(c.is_data_collection_enabled())));
            Some(v.len())
        })
    })
    .unwrap_or(0)
}

/// Put the WriteOutputFile text in INPUT and return its length plus one, or
/// 0 when data collection never started.
#[no_mangle]
pub extern "C" fn speed_pid_output() -> usize {
    let Some(text) = SPEED_PID.with_borrow(|c| c.as_ref()?.output_text().map(str::to_owned)) else {
        return 0;
    };
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n + 1
}

/// Data collection of the adaptive speed controller, or of that of the ACC
/// driver with `acc`; see `path_controller_collect`.
#[no_mangle]
pub extern "C" fn adaptive_speed_collect(acc: bool, op: u32) -> i32 {
    adaptive(acc, |c| collect(&mut c.log, op)).unwrap_or(-1)
}

/// See `path_controller_output`.
#[no_mangle]
pub extern "C" fn adaptive_speed_output(acc: bool) -> usize {
    adaptive(acc, |c| log_text(&c.log)).unwrap_or(0)
}

/// `AdaptiveSpeedController::set_compiled_quirks` of the adaptive speed
/// controller, or of that of the ACC driver with `acc`: 1 for the compiled
/// C++ distance scaling, 0 for the documented one. False when there is no
/// controller.
#[no_mangle]
pub extern "C" fn adaptive_speed_quirks(acc: bool, compiled_quirks: bool) -> bool {
    adaptive(acc, |c| c.set_compiled_quirks(compiled_quirks)).is_some()
}

fn adaptive<T>(acc: bool, f: impl FnOnce(&mut AdaptiveSpeedController) -> T) -> Option<T> {
    if acc {
        ACC.with_borrow_mut(|d| Some(f(d.as_mut()?.speed_controller_mut())))
    } else {
        SPEED.with_borrow_mut(|c| c.as_mut().map(f))
    }
}

/// The controllers of the ACC driver: the PID steering gains, the look-ahead
/// distance in metres, the speed gains and the throttle threshold. False
/// leaves the driver unchanged.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn acc_driver_configure(
    kp: f64,
    ki: f64,
    kd: f64,
    lookahead: f64,
    speed_kp: f64,
    speed_ki: f64,
    speed_kd: f64,
    threshold: f64,
) -> bool {
    let values = [
        kp, ki, kd, lookahead, speed_kp, speed_ki, speed_kd, threshold,
    ];
    values.into_iter().all(f64::is_finite)
        && ACC.with_borrow_mut(|d| {
            d.as_mut().is_some_and(|d| {
                let steering = d.steering_controller_mut();
                steering.set_gains(kp, ki, kd)
                    && steering.set_look_ahead_distance(lookahead)
                    && d.speed_controller_mut()
                        .set_gains(speed_kp, speed_ki, speed_kd)
                    && d.set_throttle_threshold(threshold)
            })
        })
}

/// `DriverPathLine` of the name and the path text in INPUT, a NUL byte between
/// them. With `povray`, INPUT receives the include file and the result is its
/// length. Otherwise DATA receives the render points and the result is their
/// count. 0 when refused.
#[no_mangle]
pub extern "C" fn driver_path_line(closed: bool, povray: bool) -> usize {
    let line = INPUT.with_borrow(|bytes| {
        let (name, path) = std::str::from_utf8(bytes).ok()?.split_once('\0')?;
        DriverPathLine::new(BezierCurve::parse(path, closed)?, name)
    });
    let Some(line) = line else {
        return 0;
    };
    if povray {
        return line.povray().map_or(0, |text| {
            let n = text.len();
            INPUT.set(text.into_bytes());
            n
        });
    }
    line.points().map_or(0, |points| {
        DATA.set(points.iter().flat_map(|p| [p.x, p.y, p.z]).collect());
        points.len()
    })
}

/// Take the PID path steering made by `path_steering_init`, plus the speed
/// gains and following parameters of the driver.
#[no_mangle]
pub extern "C" fn acc_driver_init(
    target_speed: f64,
    time_gap: f64,
    min_distance: f64,
    distance: f64,
    kp: f64,
    ki: f64,
    kd: f64,
) -> bool {
    let Some(driver) = STEERING.with_borrow(|s| {
        AccDriver::new(
            s.clone()?,
            AdaptiveSpeedController::new([kp, ki, kd])?,
            target_speed,
            time_gap,
            min_distance,
            distance,
        )
    }) else {
        return false;
    };
    ACC.set(Some(driver));
    STEERING.set(None);
    true
}

#[no_mangle]
pub extern "C" fn acc_driver_set(
    target_speed: f64,
    time_gap: f64,
    min_distance: f64,
    distance: f64,
) -> bool {
    // The setters run on a copy, so a rejected value leaves the driver as it was.
    ACC.with_borrow_mut(|d| {
        d.as_mut().is_some_and(|d| {
            let mut next = d.clone();
            let ok = next.set_target_speed(target_speed)
                && next.set_following(time_gap, min_distance)
                && next.set_distance(distance);
            if ok {
                *d = next;
            }
            ok
        })
    })
}

#[no_mangle]
pub extern "C" fn acc_driver_reset() -> bool {
    DATA.with_borrow(|v| {
        let Some(frame) = moving(v) else {
            return false;
        };
        ACC.with_borrow_mut(|d| d.as_mut().is_some_and(|d| d.reset(frame).is_some()))
    })
}

#[no_mangle]
pub extern "C" fn acc_driver_advance(time: f64, dt: f64) -> usize {
    DATA.with_borrow_mut(|v| {
        let frame = moving(v)?;
        let out = ACC.with_borrow_mut(|d| d.as_mut()?.advance(frame, time, dt))?;
        feedback(v, out);
        Some(v.len())
    })
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn ai_driver_init(kp: f64, ki: f64, kd: f64) -> bool {
    let driver = AiDriver::new([kp, ki, kd]);
    let ok = driver.is_some();
    if ok {
        AI.set(driver);
    }
    ok
}

/// Make the driver from the text of an `AIDriver` file. Its steering map
/// then serves `ai_driver_synchronize_mapped`.
#[no_mangle]
pub extern "C" fn ai_driver_init_json() -> bool {
    let driver = INPUT.with_borrow(|bytes| {
        std::str::from_utf8(bytes)
            .ok()
            .and_then(AiDriver::from_json)
    });
    let ok = driver.is_some();
    if ok {
        AI.set(driver);
    }
    ok
}

/// Make the driver of `Sedan_AIDriver` (AiDriver::sedan); its steering law
/// then serves `ai_driver_synchronize_mapped`.
#[no_mangle]
pub extern "C" fn ai_driver_init_sedan() {
    AI.set(Some(AiDriver::sedan()));
}

/// Speed PID gains and the throttle threshold of the AI driver.
#[no_mangle]
pub extern "C" fn ai_driver_configure(kp: f64, ki: f64, kd: f64, threshold: f64) -> bool {
    // The setters run on a copy, so a rejected value leaves the driver as it was.
    AI.with_borrow_mut(|d| {
        d.as_mut().is_some_and(|d| {
            let mut next = d.clone();
            let ok = next.set_speed_controller_gains(kp, ki, kd)
                && next.set_throttle_threshold(threshold);
            if ok {
                *d = next;
            }
            ok
        })
    })
}

/// Like `ai_driver_synchronize`, with the steering from the driver's map.
#[no_mangle]
pub extern "C" fn ai_driver_synchronize_mapped(
    time: f64,
    long_acc: f64,
    front: f64,
    rear: f64,
) -> bool {
    AI.with_borrow_mut(|d| {
        d.as_mut().is_some_and(|d| {
            let Some(steering) = d.steering_for(front) else {
                return false;
            };
            d.synchronize(time, long_acc, front, rear, |_, _| steering)
                .is_some()
        })
    })
}

/// The steering input replaces the virtual `CalculateSteering` of the C++ class.
#[no_mangle]
pub extern "C" fn ai_driver_synchronize(
    time: f64,
    long_acc: f64,
    front: f64,
    rear: f64,
    steering: f64,
) -> bool {
    AI.with_borrow_mut(|d| {
        d.as_mut().is_some_and(|d| {
            d.synchronize(time, long_acc, front, rear, |_, _| steering)
                .is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn ai_driver_reset() -> bool {
    AI.with_borrow_mut(|d| d.as_mut().map(AiDriver::reset).is_some())
}

#[no_mangle]
pub extern "C" fn ai_driver_advance(dt: f64) -> usize {
    DATA.with_borrow_mut(|v| {
        let frame = moving(v)?;
        let inputs = AI.with_borrow_mut(|d| d.as_mut()?.advance(frame, dt))?;
        v.clear();
        v.extend([inputs.steering, inputs.throttle, inputs.brake, d_target()]);
        Some(v.len())
    })
    .unwrap_or(0)
}

fn d_target() -> f64 {
    AI.with_borrow(|d| d.as_ref().map_or(f64::NAN, AiDriver::target_speed))
}

/// The largest sum of repeat counts, and of the sub-steps of the advance runs, of
/// one [interactive_driver_script] call.
const INTERACTIVE_WORK_LIMIT: f64 = (1 << 24) as f64;

/// Run an interactive driver (`ChInteractiveDriver`) from its defaults through a
/// script in DATA: one triple of action, repeat count and argument per run. The
/// actions are 0 increase throttle, 1 decrease throttle, 2 steering left, 3 steering
/// right, 4 increase clutch, 5 decrease clutch, 6 steering center, 7 release pedals,
/// 8 advance by the argument in s, 9 input mode (0 lock, 1 keyboard, 2 joystick),
/// 10 keyboard mode (0 cumulative, 1 held), 11 default keyboard mode, 12 key state
/// (key = argument / 2 in the order throttle, brake, steer left, steer right,
/// clutch; pressed = argument % 2), 13 release all keys, 14 internal step in s,
/// 15 gains (a, 2a, a/2, 3a for steering, throttle, braking, clutch) and
/// 16 increments (same pattern). After each run DATA holds the input mode, the
/// keyboard mode, the four targets and the four inputs. Return the count, or 0 when
/// an input is rejected, the output would pass 2^22 numbers, or the repeat counts or
/// the advance sub-steps add up to more than 2^24.
#[no_mangle]
pub extern "C" fn interactive_driver_script() -> usize {
    // A rejected script leaves DATA as it was.
    match DATA.with_borrow(|script| interactive_run(script)) {
        Some(out) => DATA.with_borrow_mut(|data| {
            *data = out;
            data.len()
        }),
        None => 0,
    }
}

/// The rows of [interactive_driver_script], or `None` for a rejected script.
fn interactive_run(script: &[f64]) -> Option<Vec<f64>> {
    let runs = script.as_chunks::<3>();
    if !runs.1.is_empty() || runs.0.len().saturating_mul(10) > 1 << 22 {
        return None;
    }
    let mut d = InteractiveDriver::new();
    let mut out = Vec::with_capacity(10 * runs.0.len());
    let mut work = 0.;
    for &[op, count, a] in runs.0 {
        if !(0. ..=INTERACTIVE_WORK_LIMIT).contains(&count)
            || count.fract() != 0.
            || op.fract() != 0.
        {
            return None;
        }
        work += count;
        if op == 8. && a > 0. {
            work += count * (a / d.step_size()).ceil();
        }
        if work.is_nan() || work > INTERACTIVE_WORK_LIMIT {
            return None;
        }
        for _ in 0..count as usize {
            interactive_action(&mut d, op, a)?;
        }
        let i = d.inputs();
        out.extend([
            d.input_mode() as usize as f64,
            d.keyboard_mode() as usize as f64,
        ]);
        out.extend(d.targets());
        out.extend([i.steering, i.throttle, i.brake, i.clutch]);
    }
    Some(out)
}

fn interactive_action(d: &mut InteractiveDriver, op: f64, a: f64) -> Option<()> {
    let code = |n: usize| (a.fract() == 0. && (0. ..n as f64).contains(&a)).then_some(a as usize);
    match op as i64 {
        0 => d.increase_throttle(),
        1 => d.decrease_throttle(),
        2 => d.steering_left(),
        3 => d.steering_right(),
        4 => d.increase_clutch(),
        5 => d.decrease_clutch(),
        6 => d.steering_center(),
        7 => d.release_pedals(),
        8 => d.advance(a)?,
        9 => {
            d.set_input_mode([InputMode::Lock, InputMode::Keyboard, InputMode::Joystick][code(3)?])
        }
        10 => d.set_keyboard_mode([KeyboardMode::Cumulative, KeyboardMode::Held][code(2)?]),
        11 => d.set_default_keyboard_mode([KeyboardMode::Cumulative, KeyboardMode::Held][code(2)?]),
        12 => {
            let k = code(10)?;
            let keys = [
                InputKey::Throttle,
                InputKey::Brake,
                InputKey::SteerLeft,
                InputKey::SteerRight,
                InputKey::Clutch,
            ];
            d.set_key_state(keys[k / 2], k % 2 == 1);
        }
        13 => d.release_all_keys(),
        14 => d.set_step_size(a)?,
        15 => d.set_gains(a, 2. * a, a / 2., 3. * a)?,
        16 => d.set_deltas(a, 2. * a, a / 2., 3. * a)?,
        _ => return None,
    }
    Some(())
}

/// INPUT holds the path, or a JSON description, a NUL byte and the path when
/// `json` is set. The path has the closure flag `closed`.
#[no_mangle]
pub extern "C" fn human_driver_init(
    closed: bool,
    json: bool,
    road_width: f64,
    max_wheel_turn_angle: f64,
    axle_space: f64,
) -> bool {
    let driver = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        if json {
            let (description, path) = text.split_once('\0')?;
            HumanDriver::from_json(
                description,
                BezierCurve::parse(path, closed)?,
                road_width,
                max_wheel_turn_angle,
                axle_space,
            )
        } else {
            HumanDriver::new(
                BezierCurve::parse(text, closed)?,
                road_width,
                max_wheel_turn_angle,
                axle_space,
            )
        }
    });
    let ok = driver.is_some();
    if ok {
        HUMAN.set(driver);
    }
    ok
}

/// Settings 0 preview time, 1 lateral gains (a, b), 2 longitudinal gains
/// (a, b, c), 3 speed range (a, b).
#[no_mangle]
pub extern "C" fn human_driver_set(which: u32, a: f64, b: f64, c: f64) -> bool {
    HUMAN.with_borrow_mut(|d| {
        d.as_mut().is_some_and(|d| match which {
            0 => d.set_preview_time(a),
            1 => d.set_lateral_gains(a, b),
            2 => d.set_longitudinal_gains(a, b, c),
            3 => d.set_speed_range(a, b),
            _ => false,
        })
    })
}

/// DATA holds the chassis pose (7 numbers) and returns steering, throttle,
/// brake, sentinel (3) and target (3).
#[no_mangle]
pub extern "C" fn human_driver_advance(speed: f64, ax: f64, ay: f64, az: f64, dt: f64) -> usize {
    DATA.with_borrow_mut(|v| {
        let frame = pose(v.as_slice().try_into().ok()?);
        let out = HUMAN
            .with_borrow_mut(|d| d.as_mut()?.advance(frame, speed, Vec3::new(ax, ay, az), dt))?;
        let (i, s, t) = (out.inputs, out.sentinel, out.target);
        v.clear();
        v.extend([
            i.steering, i.throttle, i.brake, s.x, s.y, s.z, t.x, t.y, t.z,
        ]);
        Some(v.len())
    })
    .unwrap_or(0)
}

/// Statistics: 0 distance, 1 average speed, 2 maximum speed, 3 minimum speed,
/// 4 maximum and 5 minimum filtered world-Y acceleration.
#[no_mangle]
pub extern "C" fn human_driver_statistic(index: u32) -> f64 {
    HUMAN.with_borrow(|d| {
        d.as_ref().map_or(f64::NAN, |d| match index {
            0 => d.traveled_distance(),
            1 => d.average_speed(),
            2 => d.max_speed(),
            3 => d.min_speed(),
            4 => d.max_lateral_acceleration(),
            5 => d.min_lateral_acceleration(),
            _ => f64::NAN,
        })
    })
}
