//! Wasm export of the tracked vehicle node of the vehicle co-simulation
//! (`ChVehicleCosimTrackedVehicleNode`, [TrackedVehicleNode]): the node over
//! the port's tracked vehicle at its initialized configuration
//! ([InitialTrackedVehicle]) beside a replay of the terrain rank of a
//! recorded run ([TrackedReplay]), both ranks in this instance. The port has
//! no stepped tracked vehicle, so the run covers the initialization and the
//! exchange of step 0.
//!
//! [TrackedVehicleNode]: crate::vehicle_cosim::tracked_vehicle::TrackedVehicleNode
use super::chassis::read_parts;
use super::geometry::{DATA, INPUT};
use crate::math::Vec3;
use crate::vehicle_cosim::replay::Trace;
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
