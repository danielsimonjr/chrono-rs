//! Wasm exports of the rover nodes of the vehicle co-simulation
//! (`ChVehicleCosimViperNode`, `ChVehicleCosimCuriosityNode`; [RoverNode] in
//! [WheeledMbsNode]) as rank 0 of a recorded run. Numbers come back in DATA
//! (`output_buffer`), texts in INPUT.
use super::vehicle_cosim::{rover_input, rover_kind};
use super::vehicle_cosim_granular::{publish, put_text};
use super::vehicle_cosim_rig::{advance, errors, MbsReplay};
use super::vehicle_cosim_wheeled::drawbar_rig;
use crate::math::Vec3;
use crate::robot::rover::DriveMode;
use crate::vehicle_cosim::{RoverNode, WheeledMbsNode};
use std::cell::RefCell;
use std::f64::consts::PI;

type Replay = MbsReplay<RoverNode>;

thread_local! {
    static NODE: RefCell<Option<Replay>> = const { RefCell::new(None) };
}

fn with<T>(none: T, f: impl FnOnce(&mut Replay) -> T) -> T {
    NODE.with_borrow_mut(|n| n.as_mut().map_or(none, f))
}

/// Open the node of the rover `kind` (0 Viper, 1 Curiosity, 2 its scarecrow) at
/// the initial location (m) and yaw (rad) with the driver `drive` (0 direct, 1
/// speed with `ramp` in s and `speed` in rad/s, 2 DC motors of 300 N m and pi
/// rad/s) as rank 0 of the trace in INPUT, which the collision meshes follow
/// after NUL bytes, at most 16 MiB in all; with `quirks` as the compiled C++
/// ([RoverNode::compiled_quirks]), the largest step `step_size` (s),
/// `SetChassisFixed` and the drawbar-pull rig of `cosim_wheeled_replay_open`
/// (`rig` 0 for none), and run its initialization. False, with the previous
/// node kept, for a setting or a text it refuses.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cosim_rover_open(
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    drive: u32,
    ramp: f64,
    speed: f64,
    quirks: bool,
    chassis_fixed: bool,
    step_size: f64,
    rig: u32,
    actuation: u32,
    a: f64,
    b: f64,
    dbp_window: f64,
    slip_window: f64,
    delay: f64,
    rig_ramp: f64,
    rig_quirks: bool,
) -> bool {
    let settings = [a, b, dbp_window, slip_window, delay, rig_ramp];
    let open = || {
        let kind = rover_kind(kind)?;
        let dbp = drawbar_rig(rig, actuation, settings, rig_quirks)?;
        let (trace, meshes) = rover_input(kind.mesh_count())?;
        let mut model = RoverNode::new(kind, meshes)?;
        model.init_loc = Vec3::new(x, y, z);
        model.init_yaw = yaw;
        model.compiled_quirks = quirks;
        model.drive = match drive {
            0 => DriveMode::Direct,
            1 => DriveMode::Speed { ramp, speed },
            2 => DriveMode::DcMotor {
                stall_torque: vec![300.; kind.wheels()],
                no_load_speed: vec![PI; kind.wheels()],
            },
            _ => return None,
        };
        let mut node = WheeledMbsNode::new(model, step_size)?;
        node.dbp = dbp;
        node.chassis_fixed = chassis_fixed;
        let want = trace.ranks.into_iter().next()?;
        let mut replay = Replay::new(node, want, 1)?;
        replay.initialize().ok()?;
        Some(replay)
    };
    match open() {
        Some(replay) => {
            NODE.set(Some(replay));
            true
        }
        None => false,
    }
}

/// The commands of the driver from the next step on: the speed (rad/s) of each
/// wheel for a direct driver, the steering angles (rad) of the left front,
/// right front, left back and right back wheels and the lift angle (rad) of a
/// Viper, from DATA (11 values). False, without a change, for another count, a
/// value that is not finite or no node.
#[no_mangle]
pub extern "C" fn cosim_rover_driver() -> bool {
    let v = super::geometry::DATA.with_borrow(|d| <[f64; 11]>::try_from(d.as_slice()));
    let Some(v) = v.ok().filter(|v| v.iter().all(|x| x.is_finite())) else {
        return false;
    };
    with(false, |r| {
        let rover = &mut r.node.node.physics;
        rover.speeds = [v[0], v[1], v[2], v[3], v[4], v[5]];
        rover.steering = [v[6], v[7], v[8], v[9]];
        rover.lifting = v[10];
        true
    })
}

/// `count` more steps of `step_size` s, each an exchange and an `Advance`. The
/// codes and the limit of `cosim_wheeled_replay_advance`.
#[no_mangle]
pub extern "C" fn cosim_rover_advance(count: i32, step_size: f64) -> i32 {
    with(-5, |r| advance(r, count, step_size))
}

/// Into DATA: the largest differences from the trace so far (pose, velocity,
/// force and other values), or one value, -1 - k for the first call k that
/// differs. Returns the count, or 0 without a node.
#[no_mangle]
pub extern "C" fn cosim_rover_errors() -> usize {
    with(0, |r| errors(r))
}

/// Into DATA: the steps taken, the time (s), the spindle load (kg,
/// `GetSpindleLoad`) and the chassis center of mass (m); then for each spindle
/// its center of mass (m) and its state: position (m), rotation, velocity (m/s)
/// and angular velocity (rad/s) in world axes. Returns the count, or 0 without
/// a node.
#[no_mangle]
pub extern "C" fn cosim_rover_state() -> usize {
    use crate::vehicle_cosim::WheeledMbs;
    with(0, |r| {
        let rover = &r.node.node.physics;
        let Some(model) = rover.rover() else {
            return 0;
        };
        let c = rover.chassis_position();
        let time = model.state().system.time();
        let mut v = vec![f64::from(r.steps), time, rover.spindle_load(0)];
        v.extend([c.x, c.y, c.z]);
        for i in 0..rover.kind().wheels() {
            let c = rover.spindle_position(i);
            v.extend([c.x, c.y, c.z]);
            v.extend(rover.spindle_state(i).to_array());
        }
        publish(&v)
    })
}

/// The line of `results.dat` that `OutputData` appends, with the four solver
/// timers (step, setup, solve and update, in s), into INPUT. Returns the
/// length plus one, or 0 without a node and for a timer that is not finite.
#[no_mangle]
pub extern "C" fn cosim_rover_results(step: f64, setup: f64, solve: f64, update: f64) -> usize {
    put_text(with(None, |r| {
        let rover = &r.node.node.physics;
        rover.results_line([step, setup, solve, update])
    }))
}

/// The frame file of `OutputData` into INPUT. Returns the length plus one, or 0
/// without a node.
#[no_mangle]
pub extern "C" fn cosim_rover_frame() -> usize {
    put_text(with(None, |r| r.node.node.physics.frame_file()))
}

/// The line of `DBP.dat` at the present time into INPUT. Returns the length
/// plus one, or 0 where the C++ writes none: without a rig or before its delay.
#[no_mangle]
pub extern "C" fn cosim_rover_dbp() -> usize {
    put_text(with(None, |r| {
        let node = &r.node.node;
        let time = node.physics.rover()?.state().system.time();
        node.dbp.as_ref()?.output_line(time)
    }))
}
