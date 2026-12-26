//! Wasm exports of the single-wheel test rig node of the vehicle
//! co-simulation (`ChVehicleCosimRigNode`, [TestRig] in [WheeledMbsNode]) as
//! rank 0 of a recorded run. Numbers come back in DATA (`output_buffer`),
//! texts in INPUT.
use super::vehicle_cosim_granular::{publish, put_text};
use super::vehicle_cosim_wheeled::{drawbar_rig, input_trace, status, MAX_ADVANCE_SUBSTEPS};
use crate::math::Vec3;
use crate::vehicle_cosim::nodes::substeps;
use crate::vehicle_cosim::replay::OpenLoopReplay;
use crate::vehicle_cosim::{CosimError, RigBody, TestRig, WheeledMbs, WheeledMbsNode};
use std::cell::RefCell;

pub(super) type MbsReplay<P> = OpenLoopReplay<WheeledMbsNode<P>>;
type Replay = MbsReplay<TestRig>;

thread_local! {
    static NODE: RefCell<Option<Replay>> = const { RefCell::new(None) };
}

fn with<T>(none: T, f: impl FnOnce(&mut Replay) -> T) -> T {
    NODE.with_borrow_mut(|n| n.as_mut().map_or(none, f))
}

/// `count` more steps of `step_size` s of a replay: the code of [status], with
/// the limit on the substeps of one call.
pub(super) fn advance<P: WheeledMbs>(r: &mut MbsReplay<P>, count: i32, step_size: f64) -> i32 {
    let per_step = match substeps(step_size, r.node.node.step_size) {
        Ok(h) => h.len() as u64,
        Err(e) => return status(Err(e)),
    };
    if u64::try_from(count).is_ok_and(|n| n * per_step > MAX_ADVANCE_SUBSTEPS) {
        return status(Err(CosimError::Invalid("too many substeps in one call")));
    }
    status(r.advance(count, step_size))
}

/// The largest differences from the trace so far into DATA, or -1 - k for the
/// first call k that differs. Returns the count.
pub(super) fn errors<P: WheeledMbs>(r: &MbsReplay<P>) -> usize {
    match r.error() {
        Ok(e) => publish(&e),
        Err(k) => publish(&[-1. - k as f64]),
    }
}

/// Open the rig node with the total mass `mass` (kg, `SetTotalMass`), the toe
/// angle `toe` (rad, `SetToeAngle`), the initial location (m,
/// `SetInitialLocation`) and `chassis_fixed` (`SetChassisFixed`) as rank 0 of
/// the trace text in INPUT (`M` rows, at most 8 MiB), with the largest step
/// `step_size` (s) and the drawbar-pull rig of `cosim_wheeled_replay_open`
/// (`rig` 1 or 2: the node needs one), and run its initialization. False, with
/// the previous node kept, for a setting or a trace it refuses.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cosim_rig_open(
    mass: f64,
    toe: f64,
    x: f64,
    y: f64,
    z: f64,
    chassis_fixed: bool,
    step_size: f64,
    rig: u32,
    actuation: u32,
    a: f64,
    b: f64,
    dbp_window: f64,
    slip_window: f64,
    delay: f64,
    ramp: f64,
    rig_quirks: bool,
) -> bool {
    let settings = [a, b, dbp_window, slip_window, delay, ramp];
    let open = || {
        let trace = input_trace()?;
        let dbp = drawbar_rig(rig, actuation, settings, rig_quirks)??;
        let mut model = TestRig::new(Vec3::new(x, y, z), mass)?;
        model.toe_angle = toe;
        let mut node = WheeledMbsNode::new(model, step_size)?;
        node.dbp = Some(dbp);
        node.chassis_fixed = chassis_fixed;
        let want = trace.ranks.into_iter().next()?;
        let mut replay = OpenLoopReplay::new(node, want, 1)?;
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

/// `count` more steps of `step_size` s, each an exchange and an `Advance`. The
/// codes and the limit of `cosim_wheeled_replay_advance`.
#[no_mangle]
pub extern "C" fn cosim_rig_advance(count: i32, step_size: f64) -> i32 {
    with(-5, |r| advance(r, count, step_size))
}

/// Into DATA: the largest differences from the trace so far (pose, velocity,
/// force and other values), or one value, -1 - k for the first call k that
/// differs. Returns the count, or 0 without a node.
#[no_mangle]
pub extern "C" fn cosim_rig_errors() -> usize {
    with(0, |r| errors(r))
}

/// Into DATA: the steps taken, the time (s), the total mass and the spindle
/// load (`GetSpindleLoad`, kg); for the spindle and the chassis the mass (kg),
/// 1 when the body is fixed, and the state as position (m), rotation, velocity
/// (m/s) and angular velocity (rad/s) in world axes; then the force (N) and
/// torque (N m) of the spindle motor on the spindle (`GetReaction2`). Returns
/// the count (40), or 0 without a node.
#[no_mangle]
pub extern "C" fn cosim_rig_state() -> usize {
    with(0, |r| {
        let rig = &r.node.node.physics;
        let Some(sys) = rig.system() else {
            return 0;
        };
        let mut v = vec![
            f64::from(r.steps),
            sys.time(),
            rig.total_mass,
            rig.spindle_load(0),
        ];
        for which in [RigBody::Spindle, RigBody::Chassis] {
            let Some(b) = sys.body(which as usize) else {
                return 0;
            };
            v.extend([b.mass(), f64::from(u8::from(b.fixed))]);
            v.extend(rig.body_state(which).to_array());
        }
        let reaction = rig.motor_reaction();
        for w in [reaction.force, reaction.torque] {
            v.extend([w.x, w.y, w.z]);
        }
        publish(&v)
    })
}

/// Into DATA: the points of the path that the terrain node sent (`GetPath`),
/// three values each. Returns the count plus one, or 0 without a node.
#[no_mangle]
pub extern "C" fn cosim_rig_path() -> usize {
    with(0, |r| {
        let path = r.node.node.path().iter();
        publish(&path.flat_map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>()) + 1
    })
}

/// The file `settings.info` of `InitializeMBS` into INPUT. Returns the length
/// plus one, or 0 without a node.
#[no_mangle]
pub extern "C" fn cosim_rig_settings() -> usize {
    put_text(with(None, |r| {
        let node = &r.node.node;
        node.physics.settings_info(node.step_size)
    }))
}

/// The line of `results.dat` that `OutputData` appends, with the four solver
/// timers (step, setup, solve and update, in s), into INPUT. Returns the
/// length plus one, or 0 without a node and for a timer that is not finite.
#[no_mangle]
pub extern "C" fn cosim_rig_results(step: f64, setup: f64, solve: f64, update: f64) -> usize {
    put_text(with(None, |r| {
        let rig = &r.node.node.physics;
        rig.results_line([step, setup, solve, update])
    }))
}

/// The frame file of `OutputData` with the identifiers of the chassis and the
/// spindle, into INPUT. Returns the length plus one, or 0 without a node.
#[no_mangle]
pub extern "C" fn cosim_rig_frame(chassis: i32, spindle: i32) -> usize {
    put_text(with(None, |r| {
        r.node.node.physics.frame_file([chassis, spindle])
    }))
}

/// The line of `DBP.dat` at the present time into INPUT. Returns the length
/// plus one, or 0 where the C++ writes none: before the delay of the rig.
#[no_mangle]
pub extern "C" fn cosim_rig_dbp() -> usize {
    put_text(with(None, |r| {
        let node = &r.node.node;
        let time = node.physics.system()?.time();
        node.dbp.as_ref()?.output_line(time)
    }))
}
