//! Wasm export of the tracked vehicle node of the vehicle co-simulation
//! (`ChVehicleCosimTrackedVehicleNode`, [TrackedVehicleNode]): the node over
//! the port's tracked vehicle at its initialized configuration
//! ([InitialTrackedVehicle]) beside a replay of the terrain rank of a
//! recorded run ([TrackedReplay]), both ranks in this instance. The port has
//! no stepped tracked vehicle, so the run covers the initialization and the
//! exchange of step 0. [cosim_tracked_open] makes either rank the node of
//! this instance instead, for a Web Worker that drives it through the
//! exports of [super::vehicle_cosim] (`cosim_poll`, `cosim_deliver`, ...).
//!
//! [TrackedVehicleNode]: crate::vehicle_cosim::tracked_vehicle::TrackedVehicleNode
use super::chassis::read_parts;
use super::geometry::{DATA, INPUT};
use crate::math::Vec3;
use crate::vehicle_cosim::replay::{Recorder, RigReplayNode, Trace};
use crate::vehicle_cosim::tracked_vehicle::{
    InitialTrackedVehicle, TrackedReplay, TrackedVehicleModel,
};

/// Largest INPUT of [cosim_tracked_replay], bytes: a trace of a few hundred
/// steps with the files of a vehicle.
pub const MAX_TRACKED_INPUT: usize = 8 << 20;

/// Run the tracked vehicle node of the trace in INPUT: the trace text, the
/// TrackedVehicle JSON, then name/text pairs of the files it names (relative
/// to the vehicle data directory), separated by NUL bytes. The vehicle
/// starts at (x, y, z) m with yaw `yaw` (rad); `steps` exchanges of
/// `step_size` (s) are asked. Returns the number of values written to the
/// DATA buffer (`output_buffer`): the calls of the vehicle and terrain
/// ranks, 1 when the vehicle refused a step, the largest differences with
/// the trace (pose, velocity, force, other doubles; -(1 + k) in all four when
/// call k differs otherwise), the shoes of each side, the shoe mass (kg) and
/// the sprocket addendum radius (m). 0, with DATA unchanged, for an INPUT
/// over [MAX_TRACKED_INPUT] (checked before parsing), a malformed trace, an
/// unreadable vehicle or an invalid value.
#[no_mangle]
pub extern "C" fn cosim_tracked_replay(
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    step_size: f64,
    steps: i32,
) -> usize {
    let Some(values) = INPUT.with_borrow(|b| {
        if b.len() > MAX_TRACKED_INPUT {
            return None;
        }
        let text = std::str::from_utf8(b).ok()?;
        let mut fields = text.split('\0');
        let trace = Trace::parse(fields.next()?)?;
        let json = fields.next()?;
        let parts = read_parts(fields)?;
        let read = |name: &str| parts.get(name).map(|t| t.to_string());
        let vehicle = InitialTrackedVehicle::from_files(json, read).ok()?;
        let run =
            TrackedReplay::run(&trace, vehicle, Vec3::new(x, y, z), yaw, step_size, steps).ok()?;
        let error = run.error(&trace).unwrap_or_else(|k| [-1. - k as f64; 4]);
        let v = &run.vehicle;
        let mut values = vec![
            run.traffic[0].len() as f64,
            run.traffic[1].len() as f64,
            f64::from(u8::from(run.stopped.is_some())),
        ];
        values.extend(error);
        values.extend([
            v.num_shoes(0) as f64,
            v.num_shoes(1) as f64,
            v.shoe_mass(),
            v.sprocket_addendum_radius(),
        ]);
        Some(values)
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend_from_slice(&values);
        d.len()
    })
}

/// Open rank `rank` of the tracked vehicle trace in INPUT (laid out as for
/// [cosim_tracked_replay]) as the node of this instance, replacing the
/// previous one: rank 0 the tracked vehicle node with the vehicle at
/// (x, y, z) m and yaw `yaw` (rad), rank 1 the replay of the recorded
/// terrain rank, both with the step `step_size` (s). False, with the
/// previous node kept, for another rank or an input that
/// [cosim_tracked_replay] refuses.
#[no_mangle]
pub extern "C" fn cosim_tracked_open(
    rank: u32,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    step_size: f64,
) -> bool {
    let Some((node, want)) = INPUT.with_borrow(|b| {
        if b.len() > MAX_TRACKED_INPUT || rank > 1 {
            return None;
        }
        let text = std::str::from_utf8(b).ok()?;
        let mut fields = text.split('\0');
        let trace = Trace::parse(fields.next()?)?;
        let json = fields.next()?;
        let parts = read_parts(fields)?;
        let read = |name: &str| parts.get(name).map(|t| t.to_string());
        let vehicle = InitialTrackedVehicle::from_files(json, read).ok()?;
        let (mbs, terrain) =
            TrackedReplay::nodes(&trace, vehicle, Vec3::new(x, y, z), yaw, step_size).ok()?;
        let node = if rank == 0 {
            RigReplayNode::TrackedVehicle(Box::new(Recorder::new(mbs)))
        } else {
            RigReplayNode::Terrain(Recorder::new(terrain))
        };
        Some((node, trace.ranks.get(rank as usize)?.clone()))
    }) else {
        return false;
    };
    super::vehicle_cosim::open_node(node, want);
    true
}

/// `OnOutputData` of the tracked vehicle node opened by [cosim_tracked_open]
/// as rank 0, placed in INPUT: `kind` 0 the line of `results.dat` with the
/// solver timers `timers` (s), 1 the frame file. Returns the length plus one,
/// or 0 on another rank, for a non-finite timer or another kind.
#[no_mangle]
pub extern "C" fn cosim_tracked_output(kind: u32, t0: f64, t1: f64, t2: f64, t3: f64) -> usize {
    let text = super::vehicle_cosim::with_node(|node| match node {
        RigReplayNode::TrackedVehicle(r) => {
            let (results, frame) = r.node.physics.output([t0, t1, t2, t3])?;
            match kind {
                0 => Some(results),
                1 => Some(frame),
                _ => None,
            }
        }
        _ => None,
    });
    let Some(text) = text else {
        return 0;
    };
    let n = text.len();
    INPUT.with(|p| p.replace(text.into_bytes()));
    n + 1
}
