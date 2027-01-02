//! ChTrackedVehicle::Synchronize and Advance of [crate::vehicle_models::tracked_sync::TrackedDrive] in the shared
//! system: one vehicle in a world. A second installation is refused while the bodies of the first are in the world
//! that `reset` or an importer installed, so that repeated calls cannot fill the memory. A checkpoint of the scene does
//! not hold the vehicle: a restore leaves none.
use super::geometry::{DATA, INPUT};
use super::shafts::with_parts;
use crate::{
    coupled::Couplings,
    math::Vec3,
    physics::System,
    powertrain::DriveMode,
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    vehicle_cosim::TerrainForce,
    vehicle_models::tracked_sync::{InstalledTrackBrake, TrackedDrive},
};
use std::cell::RefCell;

struct Installed {
    car: TrackedDrive,
    /// The number of its world (super::world_source).
    source: u64,
    /// The bodies of the world after the installation.
    bodies: usize,
}

thread_local! {
    static VEHICLE: RefCell<Option<Installed>> = const { RefCell::new(None) };
}

/// Numbers per shoe of [tracked_sync_synchronize].
const FORCE: usize = 9;

/// Call `f` with the vehicle and its systems while its bodies are in its world.
fn with_vehicle<T>(
    f: impl FnOnce(&mut TrackedDrive, &mut System, &mut Train, &mut Couplings) -> Option<T>,
) -> Option<T> {
    VEHICLE.with_borrow_mut(|slot| {
        let installed = slot.as_mut()?;
        with_parts(|world, train, links| {
            if installed.source != super::world_source() || installed.bodies > world.bodies().len()
            {
                return None;
            }
            f(&mut installed.car, world, train, links)
        })
    })
}

/// A restore replaced the world or the train: the vehicle is gone, and a new one can be installed.
pub(super) fn forget() {
    VEHICLE.set(None);
}

/// Build the tracked wrapper of the options in INPUT ([super::vehicle_models::vehicle_model_tracked]) in the shared
/// system ([TrackedDrive::install_along]) with the unit vectors `m*` (SetMotorBlockDirection) and `a*`
/// (SetAxleDirection) of a BDS driveline. DATA receives the body count, the chassis body, the sprocket axle shafts left
/// and right, the joints of the simple brakes left and right (-1 for shaft brakes), the shoe counts left and right and
/// the shoe bodies, left then right. Returns the number of values, or 0 with the system unchanged for refused options,
/// also while the bodies of an installed vehicle are in the world.
#[no_mangle]
pub extern "C" fn tracked_sync_add(mx: f64, my: f64, mz: f64, ax: f64, ay: f64, az: f64) -> usize {
    if with_vehicle(|_, _, _, _| Some(())).is_some() {
        return 0;
    }
    let Some((model, vis)) = INPUT
        .with_borrow(|bytes| super::vehicle_models::read_tracked(std::str::from_utf8(bytes).ok()?))
    else {
        return 0;
    };
    if !vis.is_empty() {
        return 0;
    }
    let directions = [Vec3::new(mx, my, mz), Vec3::new(ax, ay, az)];
    let installed = with_parts(|world, train, links| {
        let car = TrackedDrive::install_along(&model, world, train, links, directions).ok()?;
        Some((car, world.bodies().len()))
    });
    publish(installed)
}

/// Install a JSON vehicle with the same catalog as track_vehicle. DATA
/// supplies reference position, scalar-first quaternion and speed (m/s).
#[no_mangle]
pub extern "C" fn tracked_sync_add_json() -> usize {
    if with_vehicle(|_, _, _, _| Some(())).is_some() {
        return 0;
    }
    let Ok([x, y, z, w, i, j, k, speed]) = DATA.with_borrow(|d| <[f64; 8]>::try_from(d.as_slice()))
    else {
        return 0;
    };
    let position = crate::math::Frame {
        position: Vec3::new(x, y, z),
        rotation: crate::math::Quat::new(w, i, j, k),
    };
    let installed = super::track_parts::with_vehicle_files(|json, read| {
        with_parts(|world, train, links| {
            let car =
                TrackedDrive::install_json(json, read, position, speed, (world, train, links))
                    .ok()?;
            Some((car, world.bodies().len()))
        })
    });
    publish(installed)
}

fn publish(installed: Option<(TrackedDrive, usize)>) -> usize {
    let Some((car, bodies)) = installed else {
        return 0;
    };
    let brake = |b: &InstalledTrackBrake| match b {
        InstalledTrackBrake::Simple { joint, .. } => *joint as f64,
        InstalledTrackBrake::Shafts(_) => -1.,
    };
    let tracks = &car.installed.tracks;
    let mut row = vec![bodies as f64, car.installed.chassis.body as f64];
    row.extend(car.axles.map(|id| id as f64));
    row.extend(car.brakes.iter().map(brake));
    row.extend(tracks.iter().map(|t| t.shoes.len() as f64));
    row.extend(
        tracks
            .iter()
            .flat_map(|t| t.shoes.iter().map(|&id| id as f64)),
    );
    let count = row.len();
    DATA.set(row);
    VEHICLE.set(Some(Installed {
        car,
        source: super::world_source(),
        bodies,
    }));
    count
}

/// [TrackedDrive::set_direct_solver]: the shared world and train solve as a direct solver does. False without a vehicle.
#[no_mangle]
pub extern "C" fn tracked_sync_direct_solver() -> bool {
    with_vehicle(|car, world, train, _| car.set_direct_solver(world, train).then_some(())).is_some()
}

/// [TrackedDrive::set_lag] with `lag` 0 or 1. False, with everything unchanged, for another value or without a vehicle.
#[no_mangle]
pub extern "C" fn tracked_sync_lag(lag: u32) -> bool {
    lag <= 1
        && with_vehicle(|car, world, _, _| car.set_lag(world, lag == 1).then_some(())).is_some()
}

/// `Synchronize` with steering in [-1, 1] and throttle, braking and clutch in [0, 1], clamped as ChDriver clamps them.
/// `shoes` -1 takes no shoe forces; otherwise it is the number of shoes of both tracks, whose forces the caller wrote
/// with `mesh_values(9 shoes)`: per shoe, left then right, the force (N), the world point (m) and the moment (N·m).
/// False, with the system unchanged, for a NaN input, another number of shoes, a value that is not finite or without a
/// vehicle.
#[no_mangle]
pub extern "C" fn tracked_sync_synchronize(
    steering: f64,
    throttle: f64,
    braking: f64,
    clutch: f64,
    shoes: i32,
) -> bool {
    let mut driver = DriverCommands::default();
    if shoes < -1
        || !(driver.set_steering(steering)
            && driver.set_throttle(throttle)
            && driver.set_braking(braking)
            && driver.set_clutch(clutch))
    {
        return false;
    }
    with_vehicle(|car, world, train, _| {
        let Ok(shoes) = usize::try_from(shoes) else {
            return car.synchronize(world, train, &driver);
        };
        let left = car.installed.tracks[0].shoes.len();
        if shoes != left + car.installed.tracks[1].shoes.len() {
            return None;
        }
        let forces = DATA.with_borrow(|values| {
            if values.len() != FORCE * shoes {
                return None;
            }
            let v = |r: &[f64]| Vec3::new(r[0], r[1], r[2]);
            let mut all = values.as_chunks::<FORCE>().0.iter().map(|r| TerrainForce {
                force: v(r),
                point: v(&r[3..]),
                moment: v(&r[6..]),
            });
            let first = all.by_ref().take(left).collect();
            Some([first, all.collect()])
        })?;
        car.synchronize_with_forces(world, train, &driver, &forces)
    })
    .is_some()
}

/// `Advance` by `step` seconds. False, with the system unchanged, when the step fails or there is no vehicle in the world.
#[no_mangle]
pub extern "C" fn tracked_sync_advance(step: f64) -> bool {
    with_vehicle(|car, world, train, links| car.advance(world, train, links, step).ok()).is_some()
}

/// `DisconnectDriveline`. False without a vehicle or when the driveline no longer matches the shafts.
#[no_mangle]
pub extern "C" fn tracked_sync_disconnect() -> bool {
    with_vehicle(|car, _, train, _| car.disconnect_driveline(train)).is_some()
}

/// `LockDifferential(lock != 0)`. False, with the system unchanged, for a value above 1, a driveline without a locking
/// clutch or without a vehicle.
#[no_mangle]
pub extern "C" fn tracked_sync_lock_differential(lock: u32) -> bool {
    lock <= 1
        && with_vehicle(|car, _, train, _| car.lock_differential(train, lock == 1).then_some(()))
            .is_some()
}

/// `SetDriveMode` of the automatic transmission: 0 forward, 1 neutral, 2 reverse. False, with the system unchanged, for
/// another mode, a manual or no transmission or without a vehicle.
#[no_mangle]
pub extern "C" fn tracked_sync_drive_mode(mode: u32) -> bool {
    let mode = match mode {
        0 => DriveMode::Forward,
        1 => DriveMode::Neutral,
        2 => DriveMode::Reverse,
        _ => return false,
    };
    with_vehicle(|car, _, train, _| car.set_drive_mode(train, mode)).is_some()
}

/// `EnableTrackBendingStiffness(enable != 0)` of the track of side 0 (left) or 1. False, with the system unchanged, for
/// a value above 1 or without a vehicle. A track without bending springs stays as it is.
#[no_mangle]
pub extern "C" fn tracked_sync_bending(side: u32, enable: u32) -> bool {
    side <= 1
        && enable <= 1
        && with_vehicle(|car, world, _, _| {
            car.enable_track_bending_stiffness(world, side as usize, enable == 1)
                .then_some(())
        })
        .is_some()
}

/// `ReportSuspensionForce`: DATA receives the count of the left suspensions and then per suspension, left and right, the
/// torque of the torsional spring (N·m), its angle (rad) and rate (rad/s), and the force, length and rate of the shock
/// (N, m, m/s, or N·m, rad, rad/s of a rotational one; zeros without a shock). Returns the count, or 0 without a vehicle.
#[no_mangle]
pub extern "C" fn tracked_sync_suspensions() -> usize {
    let forces = with_vehicle(|car, world, _, _| car.suspension_forces(world));
    let Some([left, right]) = forces else {
        return 0;
    };
    let mut row = vec![left.len() as f64];
    for f in left.iter().chain(&right) {
        row.extend([
            f.spring_torque,
            f.spring_displacement,
            f.spring_velocity,
            f.shock,
            f.shock_displacement,
            f.shock_velocity,
        ]);
    }
    let count = row.len();
    DATA.set(row);
    count
}

/// Mass, local COM frame and row-major tensor shared by both tracked vehicle interfaces.
pub(super) fn append_inertia(row: &mut Vec<f64>, inertia: &crate::driveline::track::PartInertia) {
    let (p, q) = (inertia.com.position, inertia.com.rotation);
    row.extend([inertia.mass, p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    row.extend(inertia.inertia.iter().flatten());
}

/// DATA receives the reference position (m) and rotation (w, x, y, z), left and right the axle speeds (rad/s), the
/// sprocket torques (N·m), the sprocket speeds (rad/s), the brake torques (N·m) and the brake speeds (rad/s, -1 for
/// shaft brakes), the driveshaft speed (rad/s), the powertrain torque (N·m), the engine speed (rad/s) and torque (N·m),
/// the motorshaft speed of the transmission (rad/s), the gear, the drive mode (0 forward, 1 neutral, 2 reverse) and 1
/// after DisconnectDriveline; then the mass (kg), the centre of mass in the reference frame (m) with its rotation and
/// the nine entries of the inertia (kg·m²). Without powertrain its five values are 0. Returns the count 42, or 0
/// without a vehicle.
#[no_mangle]
pub extern "C" fn tracked_sync_state() -> usize {
    let row = with_vehicle(|car, world, train, links| {
        let frame = car.installed.chassis.reference_frame(world)?;
        let (p, q) = (frame.position, frame.rotation);
        let mut row = vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z];
        for axle in car.axles {
            row.push(train.shafts.get(axle)?.speed);
        }
        row.extend(car.sprocket_torques(train)?);
        row.extend(car.sprocket_speeds(train)?);
        row.extend(car.brake_torques(world, train)?);
        row.extend([0, 1].map(|side| car.brake_speed(world, side).unwrap_or(-1.)));
        row.extend([car.driveshaft_speed(train)?, car.powertrain_torque(train)?]);
        let power = car.powertrain_queries(train, links).unwrap_or_default();
        row.extend([
            power.motor_speed,
            power.motorshaft_torque,
            power.motorshaft_speed,
            f64::from(power.gear),
            match car.drive_mode() {
                DriveMode::Forward => 0.,
                DriveMode::Neutral => 1.,
                DriveMode::Reverse => 2.,
            },
            f64::from(car.is_driveline_disconnected()),
        ]);
        append_inertia(&mut row, &car.inertia(world)?);
        Some(row)
    });
    let Some(row) = row else {
        return 0;
    };
    let count = row.len();
    DATA.set(row);
    count
}
