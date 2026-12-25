//! `ChVehicleCosimWheeledVehicleNode` ([WheeledVehicleNode]) driven through
//! its MBS interface: one node at a time, in its own system; or, as rank 0
//! of a recorded co-simulation, inside `ChVehicleCosimWheeledMBSNode`
//! ([WheeledMbsNode]) fed with the recorded receives ([OpenLoopReplay]).
use super::{
    geometry::{DATA, INPUT},
    wheeled_sync::read_vehicle,
};
use crate::{
    driver::{DataDriver, DriverInputs, MAX_DATA_ENTRIES},
    math::Vec3,
    physics::BbContactSettings,
    vehicle_cosim::{
        frame_file,
        nodes::substeps,
        replay::{OpenLoopReplay, Trace},
        results_frame, CosimError, DataDriverInputs, DbpRig, DbpRigKind, ImposedSlipActuation,
        TerrainForce, WheeledMbs, WheeledMbsNode, WheeledVehicleNode,
    },
};
use std::cell::RefCell;

type Replay = OpenLoopReplay<WheeledMbsNode<WheeledVehicleNode>>;

thread_local! {
    static NODE: RefCell<Option<WheeledVehicleNode>> = const { RefCell::new(None) };
    static REPLAY: RefCell<Option<Replay>> = const { RefCell::new(None) };
}

/// Largest trace text of [cosim_wheeled_replay_open]: 8 MiB.
const MAX_TRACE_BYTES: usize = 8 << 20;

/// Most vehicle substeps in one [cosim_wheeled_replay_advance] call: 2^16,
/// tens of seconds of vehicle steps. A tiny node step would otherwise make
/// one step of the replay run 2^20 substeps.
pub(super) const MAX_ADVANCE_SUBSTEPS: u64 = 1 << 16;

/// Values of [cosim_wheeled_state].
const STATE: usize = 72;

/// Make a node from the input of `wheeled_sync_add` (manifest, engine and
/// transmission files, part pairs) with the initial location (m) and yaw
/// (rad). It replaces the previous node. False, with the previous node
/// kept, for unreadable files or a non-finite pose.
#[no_mangle]
pub extern "C" fn cosim_wheeled_new(x: f64, y: f64, z: f64, yaw: f64) -> bool {
    let location = Vec3::new(x, y, z);
    if !location.is_finite() || !yaw.is_finite() {
        return false;
    }
    let Some((spec, power)) = read_vehicle() else {
        return false;
    };
    let mut node = WheeledVehicleNode::new(spec, power);
    node.init_loc = location;
    node.init_yaw = yaw;
    NODE.set(Some(node));
    true
}

/// `InitializeMBS` above the terrain height (m): returns the spindle count,
/// or 0 with the node unchanged.
#[no_mangle]
pub extern "C" fn cosim_wheeled_initialize(height: f64) -> u32 {
    NODE.with_borrow_mut(|node| {
        let node = node.as_mut()?;
        let n = node.initialize_mbs([0., 0.], height, &[]).ok()?;
        u32::try_from(n).ok()
    })
    .unwrap_or(0)
}

/// `ApplyTireInfo` from DATA: mass (kg), radius and width (m) of the four
/// tires. False, with the node unchanged, for another count, a mass that is
/// not positive or a node that is not initialized.
#[no_mangle]
pub extern "C" fn cosim_wheeled_tires() -> bool {
    let info = DATA.with_borrow(|data| {
        if data.len() != 12 || !data.iter().all(|v| v.is_finite()) {
            return None;
        }
        let info: Vec<[f64; 3]> = data.as_chunks::<3>().0.to_vec();
        info.iter().all(|t| t[0] > 0.).then_some(info)
    });
    let Some(info) = info else {
        return false;
    };
    NODE.with_borrow_mut(|node| {
        let Some(node) = node.as_mut().filter(|n| n.vehicle().is_some()) else {
            return false;
        };
        node.apply_tire_info(&info);
        true
    })
}

/// `ApplySpindleForce` for the four spindles from DATA (point, force and
/// moment per spindle, world frame, 36 values), then one step of `step`
/// seconds. False, with the node unchanged, for bad input or a failed step.
#[no_mangle]
pub extern "C" fn cosim_wheeled_step(step: f64) -> bool {
    let forces = DATA.with_borrow(|data| {
        if data.len() != 36 || !data.iter().all(|v| v.is_finite()) {
            return None;
        }
        let v = |c: &[f64], i: usize| Vec3::new(c[i], c[i + 1], c[i + 2]);
        Some(
            data.as_chunks::<9>()
                .0
                .iter()
                .map(|c| TerrainForce {
                    point: v(c, 0),
                    force: v(c, 3),
                    moment: v(c, 6),
                })
                .collect::<Vec<_>>(),
        )
    });
    let Some(forces) = forces else {
        return false;
    };
    NODE.with_borrow_mut(|slot| {
        let Some(node) = slot.as_ref() else {
            return false;
        };
        let mut trial = node.clone();
        for (i, f) in forces.iter().enumerate() {
            trial.apply_spindle_force(i, f);
        }
        if trial.advance(step).is_err() {
            return false;
        }
        *slot = Some(trial);
        true
    })
}

fn state(node: &WheeledVehicleNode) -> Option<Vec<f64>> {
    let (world, train, car) = node.vehicle()?;
    let mut out = Vec::with_capacity(STATE);
    for i in 0..4 {
        let s = node.spindle_state(i);
        out.extend([
            s.pos.x, s.pos.y, s.pos.z, s.rot.w, s.rot.x, s.rot.y, s.rot.z,
        ]);
        out.extend([s.lin_vel.x, s.lin_vel.y, s.lin_vel.z]);
        out.extend([s.ang_vel.x, s.ang_vel.y, s.ang_vel.z]);
    }
    let frame = car.ref_frame(world)?.frame;
    let (p, q) = (frame.position, frame.rotation);
    out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z, car.speed(world)?]);
    out.extend(car.spindle_omegas(train)?);
    out.push(f64::from(car.gear(train).unwrap_or(0)));
    let power = car.power.as_ref();
    // ChEngineShafts::GetMotorSpeed: the speed of the engine motorshaft, not relative to the block.
    out.push(power.map_or(0., |p| train.shafts[p.engine_motor].speed));
    out.push(power.and_then(|p| p.output_torque(train)).unwrap_or(0.));
    out.extend([car.mass(world)?, node.spindle_load(0)]);
    let c = node.chassis_position();
    out.extend([c.x, c.y, c.z]);
    debug_assert_eq!(out.len(), STATE);
    Some(out)
}

fn publish(out: Vec<f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(out);
        data.len()
    })
}

/// DATA receives per spindle (front left to rear right) the position,
/// rotation (w, x, y, z), velocity and angular velocity in the world frame;
/// then the chassis reference position and rotation, the speed (m/s), the
/// four spindle omegas (rad/s), the gear, the engine motorshaft speed (rad/s), the
/// powertrain output torque (N·m, 0 without a powertrain), the vehicle mass
/// (kg), the spindle load (kg) and the chassis center of mass. Returns the
/// count, or 0 before `InitializeMBS`.
#[no_mangle]
pub extern "C" fn cosim_wheeled_state() -> usize {
    NODE.with_borrow(|node| state(node.as_ref()?))
        .map_or(0, publish)
}

/// A `ChDataDriver` of `count` entries from DATA, as [cosim_wheeled_driver] reads
/// them. None for a table that it refuses.
pub(super) fn table_driver(count: u32) -> Option<DataDriverInputs> {
    let count = count as usize;
    if count == 0 || count > MAX_DATA_ENTRIES {
        return None;
    }
    DATA.with_borrow(|data| {
        if data.len() != 5 * count {
            return None;
        }
        let entries = data
            .as_chunks::<5>()
            .0
            .iter()
            .map(|e| {
                let inputs = DriverInputs {
                    steering: e[1],
                    throttle: e[2],
                    brake: e[3],
                    clutch: e[4],
                };
                (e[0], inputs)
            })
            .collect();
        DataDriver::new(entries).map(DataDriverInputs::new)
    })
}

/// `SetDriver` with a `ChDataDriver` of `count` entries from DATA (time in s,
/// steering, throttle, braking, clutch per entry), sorted by time. False,
/// with the node unchanged, without a node, for another DATA length, more
/// than 2^18 entries, no entry or a non-finite value.
#[no_mangle]
pub extern "C" fn cosim_wheeled_driver(count: u32) -> bool {
    let Some(driver) = table_driver(count) else {
        return false;
    };
    NODE.with_borrow_mut(|node| match node.as_mut() {
        Some(node) => {
            node.set_driver(Box::new(driver));
            true
        }
        None => false,
    })
}

/// `compiled_quirks` of the node: the drawbar-pull driver turns the axle
/// shafts at plus the rig speed, as the compiled C++ does, and the brakes
/// apply the torque of the last Update. False without a node.
#[no_mangle]
pub extern "C" fn cosim_wheeled_quirks(on: bool) -> bool {
    NODE.with_borrow_mut(|node| node.as_mut().map(|n| n.compiled_quirks = on).is_some())
}

/// The drawbar-pull rig of an MBS node, `Some(None)` for `kind` 0 and `None`
/// for settings it refuses. `kind` 1 is ImposedSlip and 2 ImposedAngVel; the
/// settings are the two numbers of the rig, the drawbar-pull and slip filter
/// windows and the ramping intervals (see [cosim_wheeled_replay_open]).
pub(super) fn drawbar_rig(
    kind: u32,
    actuation: u32,
    [a, b, dbp_window, slip_window, delay, ramp]: [f64; 6],
    compiled_quirks: bool,
) -> Option<Option<DbpRig>> {
    let kind = match kind {
        0 => return Some(None),
        1 => DbpRigKind::ImposedSlip {
            actuation: match actuation {
                0 => ImposedSlipActuation::SetLinVel,
                1 => ImposedSlipActuation::SetAngVel,
                _ => return None,
            },
            base_vel: a,
            slip: b,
        },
        2 => DbpRigKind::ImposedAngVel {
            ang_vel: a,
            force_rate: b,
        },
        _ => return None,
    };
    let mut rig = DbpRig::new(kind)?;
    if !rig.set_ramping_intervals(delay, ramp) {
        return None;
    }
    rig.dbp_filter_window = dbp_window;
    rig.slip_filter_window = slip_window;
    rig.compiled_quirks = compiled_quirks;
    Some(Some(rig))
}

/// The trace text in INPUT (`M` and `D` rows, at most 8 MiB).
pub(super) fn input_trace() -> Option<Trace> {
    INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_TRACE_BYTES {
            return None;
        }
        Trace::parse(std::str::from_utf8(bytes).ok()?)
    })
}

/// Open rank 0 of the trace text in INPUT (`M` and `D` rows, at most 8 MiB)
/// with a copy of the node, not yet initialized, inside the wheeled MBS node of
/// largest step `step_size` (s), and run its initialization. The trace keeps
/// the sends of every `send_every`-th step. The rig: `rig` 0 none, 1
/// ImposedSlip (`actuation` 0 SET_LIN_VEL, 1 SET_ANG_VEL; `a` base speed,
/// `b` slip), 2 ImposedAngVel (`a` wheel speed in rad/s, `b` force rate in
/// N/s), with the filter windows, the ramping intervals (s) and its
/// `compiled_quirks`. `chassis_fixed` is `SetChassisFixed`. False, with the previous replay kept, for a node that
/// is missing or initialized, a malformed trace or setting, or a failed
/// initialization.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cosim_wheeled_replay_open(
    step_size: f64,
    send_every: i32,
    rig: u32,
    actuation: u32,
    a: f64,
    b: f64,
    dbp_window: f64,
    slip_window: f64,
    delay: f64,
    ramp: f64,
    rig_quirks: bool,
    chassis_fixed: bool,
) -> bool {
    let Some(trace) = input_trace() else {
        return false;
    };
    let settings = [a, b, dbp_window, slip_window, delay, ramp];
    let Some(dbp) = drawbar_rig(rig, actuation, settings, rig_quirks) else {
        return false;
    };
    let Some(node) = NODE.with_borrow(|n| n.as_ref().filter(|n| n.vehicle().is_none()).cloned())
    else {
        return false;
    };
    let Some(mut mbs) = WheeledMbsNode::new(node, step_size) else {
        return false;
    };
    mbs.dbp = dbp;
    mbs.chassis_fixed = chassis_fixed;
    let want = trace.ranks.into_iter().next().unwrap_or_default();
    let Some(mut replay) = OpenLoopReplay::new(mbs, want, send_every) else {
        return false;
    };
    if replay.initialize().is_err() {
        return false;
    }
    REPLAY.set(Some(replay));
    true
}

pub(super) fn status(r: Result<(), CosimError>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(CosimError::Mismatch { .. }) => -1,
        Err(CosimError::Census(_)) => -2,
        Err(CosimError::Invalid(_)) => -3,
        Err(CosimError::Phase(_)) => -4,
    }
}

/// `count` more steps of `step_size` s of the replay (at most 2^20), each in
/// substeps of at most the node step of [cosim_wheeled_replay_open]. 0, or
/// -1 mismatch, -2 census, -3 invalid, -4 phase, -5 no replay. More than
/// [MAX_ADVANCE_SUBSTEPS] vehicle substeps in one call is invalid, with the
/// replay unchanged. A failed step stops the replay where it failed, as an
/// MPI rank would abort.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_advance(count: i32, step_size: f64) -> i32 {
    REPLAY.with_borrow_mut(|r| match r.as_mut() {
        Some(r) => {
            let per_step = match substeps(step_size, r.node.node.step_size) {
                Ok(h) => h.len() as u64,
                Err(e) => return status(Err(e)),
            };
            if u64::try_from(count).is_ok_and(|n| n * per_step > MAX_ADVANCE_SUBSTEPS) {
                return status(Err(CosimError::Invalid("too many substeps in one call")));
            }
            status(r.advance(count, step_size))
        }
        None => -5,
    })
}

/// The state of [cosim_wheeled_state] for the replayed node, then the
/// steps taken. Returns the count, or 0 without a replay.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_state() -> usize {
    REPLAY
        .with_borrow(|r| {
            let r = r.as_ref()?;
            let mut out = state(&r.node.node.physics)?;
            out.push(f64::from(r.steps));
            Some(out)
        })
        .map_or(0, publish)
}

/// [WheeledVehicleNode::restart_from] for the replayed node with the flat values of
/// [crate::wheeled::VehicleState::from_values] (no tires), which the caller writes with `mesh_values(len)`. False,
/// with the replay unchanged, without a replay, for `len` other than the length of the written values, values that
/// do not form a state or a state that the vehicle refuses.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_restart(len: usize) -> bool {
    let Some(state) = DATA.with_borrow(|values| {
        (values.len() == len)
            .then(|| crate::wheeled::VehicleState::from_values(values))
            .flatten()
    }) else {
        return false;
    };
    REPLAY.with_borrow_mut(|r| {
        r.as_mut()
            .is_some_and(|r| r.node.node.physics.restart_from(&state).is_some())
    })
}

/// The Barzilai-Borwein sweeps of the replayed node (100 from `InitializeMBS`), 1 to 4096. False, with the replay
/// unchanged, without a replay or for another count.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_sweeps(sweeps: u32) -> bool {
    let settings = BbContactSettings {
        max_iterations: sweeps as usize,
        ..Default::default()
    };
    REPLAY.with_borrow_mut(|r| {
        r.as_mut()
            .is_some_and(|r| r.node.node.physics.set_bb_contact_settings(settings))
    })
}

/// DATA receives the throttle of the last step of the replayed node, then per body of its vehicle the ID, the mass
/// (kg) and the position (m), as a restart maps the bodies of a recorded state. Returns the count, or 0 without a
/// replay.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_census() -> usize {
    REPLAY
        .with_borrow(|r| {
            let node = &r.as_ref()?.node.node.physics;
            let (world, _, car) = node.vehicle()?;
            let mut out = vec![node.last_inputs().throttle];
            for id in car.body_range() {
                let b = world.body(id)?;
                out.extend([
                    id as f64,
                    b.mass(),
                    b.position.x,
                    b.position.y,
                    b.position.z,
                ]);
            }
            Some(out)
        })
        .map_or(0, publish)
}

/// Largest difference of the replay's thinned traffic with the trace: `slot`
/// 0 spindle poses, 1 spindle velocities, 2 forces, 3 other values;
/// -(1 + index) of the first call that differs otherwise; NaN without a
/// replay or for another slot.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_error(slot: u32) -> f64 {
    REPLAY.with_borrow(|r| {
        let Some(r) = r.as_ref().filter(|_| slot < 4) else {
            return f64::NAN;
        };
        match r.error() {
            Ok(e) => e[slot as usize],
            Err(k) => -1. - k as f64,
        }
    })
}

/// The output of the replay node at its current state, placed in INPUT:
/// `kind` 0 the lines of one frame of `results.dat` with the solver timers
/// `timers` (s), 1 the frame file of `WriteBodyInformation`, 2 the
/// `DBP.dat` line. Returns the length plus one, or 0 without a replay or
/// before `InitializeMBS`, for a non-finite timer, without a rig or before
/// its time delay (kind 2) or for another kind.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_output(
    kind: u32,
    t0: f64,
    t1: f64,
    t2: f64,
    t3: f64,
) -> usize {
    let text = REPLAY.with_borrow(|r| {
        let mbs = &r.as_ref()?.node.node;
        let records = mbs.physics.output_records()?;
        match kind {
            0 => results_frame(&records, [t0, t1, t2, t3]),
            1 => frame_file(&records),
            2 => mbs.dbp.as_ref()?.output_line(records.time),
            _ => None,
        }
    });
    let Some(text) = text else {
        return 0;
    };
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n + 1
}

/// The rig of the replay: `which` 0 carrier position along X (m), 1 carrier
/// speed (m/s) and 2 drawbar pull (N) of the last advance, 3 slip, 4
/// filtered slip, 5 filtered drawbar pull, 6 nominal wheel speed (rad/s).
/// NaN without a replay or rig, or for another index.
#[no_mangle]
pub extern "C" fn cosim_wheeled_replay_dbp(which: u32) -> f64 {
    REPLAY
        .with_borrow(|r| {
            let mbs = &r.as_ref()?.node.node;
            let rig = mbs.dbp.as_ref()?;
            let (v, d) = rig.last_inputs();
            Some(match which {
                0 => {
                    let (world, _, _) = mbs.physics.vehicle()?;
                    world
                        .body(mbs.physics.dbp_mechanism()?.carrier())?
                        .position
                        .x
                }
                1 => v,
                2 => d,
                3 => rig.slip(v),
                4 => rig.filtered_slip(),
                5 => rig.filtered_dbp(),
                6 => rig.ang_vel(),
                _ => return None,
            })
        })
        .unwrap_or(f64::NAN)
}
