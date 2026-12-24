//! ChWheeledVehicle::Synchronize and Advance of [crate::wheeled::WheeledVehicle]
//! in the shared system: one vehicle in a world. A second installation is
//! refused while the bodies of the first are in the world that `reset` or an
//! importer installed, so that repeated calls cannot fill the memory.
use super::{
    chassis::read_parts,
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    WORLD,
};
use crate::{
    archive::{Reader, Writer},
    math::{Frame, Quat, Vec3},
    powertrain::{DriveMode, ShaftPowertrainSpec},
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    wheel::Side,
    wheeled::{ChassisLoad, VehicleSpec, WheeledVehicle},
};
use std::cell::{Cell, RefCell};

/// The installed vehicle, the number of its world (super::world_source) or
/// None once a restore without its state left it, and the number of its
/// installation, which a vehicle checkpoint names.
struct Installed {
    car: WheeledVehicle,
    source: Option<u64>,
    id: u64,
}

thread_local! {
    static VEHICLE: RefCell<Option<Installed>> = const { RefCell::new(None) };
    static INSTALLS: Cell<u64> = const { Cell::new(0) };
}

/// Values of [wheeled_sync_state].
const STATE: usize = 18;

/// Tag of a coupled checkpoint that carries the state of the vehicle.
const VEHICLE_CHECKPOINT: [u8; 4] = *b"WVCP";

/// Call `f` with the installed vehicle while its bodies are in its world: a
/// new world from `reset` or an importer, or a checkpoint restore without
/// the state of the vehicle, leaves no vehicle.
fn with_vehicle<T>(f: impl FnOnce(&mut WheeledVehicle) -> T) -> Option<T> {
    with_installed(|installed| f(&mut installed.car))
}

fn with_installed<T>(f: impl FnOnce(&mut Installed) -> T) -> Option<T> {
    VEHICLE.with_borrow_mut(|slot| {
        let installed = slot.as_mut()?;
        let present = installed.source == Some(super::world_source())
            && WORLD.with_borrow(|w| installed.car.body_range().end <= w.bodies().len());
        present.then(|| f(installed))
    })
}

/// A restore that replaced the world or the train without the state of the
/// vehicle: the vehicle is gone, and a new one can be installed.
pub(super) fn forget() {
    VEHICLE.with_borrow_mut(|slot| {
        if let Some(installed) = slot {
            installed.source = None;
        }
    });
}

/// The coupled checkpoint `coupled` with the state of the vehicle in the
/// world ([WheeledVehicle::save_state]) and the number of its installation,
/// or `coupled` unchanged without a vehicle.
pub(super) fn wrap_checkpoint(coupled: Vec<u8>) -> Option<Vec<u8>> {
    let Some((id, state)) = with_installed(|i| (i.id, i.car.save_state())) else {
        return Some(coupled);
    };
    let mut w = Writer::new(VEHICLE_CHECKPOINT);
    w.bytes(&coupled)?;
    w.i64(i64::try_from(id).ok()?)?;
    w.bytes(&state?)?;
    Some(w.finish())
}

/// Restore a coupled checkpoint. One of [wrap_checkpoint] with a vehicle
/// state needs the same installation of the vehicle in this instance, its
/// bodies in the restored world and a state that matches that world
/// ([WheeledVehicle::restore_state]); the vehicle then continues as it was.
/// A checkpoint without the state leaves no vehicle. Returns the body count,
/// or -1 with everything unchanged.
pub(super) fn load_coupled(bytes: &[u8]) -> i32 {
    let Some(mut r) = Reader::new(bytes, VEHICLE_CHECKPOINT) else {
        let Some((c, world, train)) = crate::coupled::Couplings::restore(bytes) else {
            return -1;
        };
        let count = world.bodies().len();
        commit(c, world, train);
        forget();
        return count as i32;
    };
    let restored = (|| {
        let coupled = r.bytes()?;
        let id = u64::try_from(r.i64()?).ok()?;
        let state = r.bytes()?;
        if !r.done() {
            return None;
        }
        let (c, world, train) = crate::coupled::Couplings::restore(coupled)?;
        VEHICLE.with_borrow_mut(|slot| {
            let installed = slot.as_mut().filter(|i| i.id == id)?;
            if installed.car.body_range().end > world.bodies().len() {
                return None;
            }
            let mut car = installed.car.clone();
            car.restore_state(state, &world, &train)?;
            let count = world.bodies().len();
            commit(c, world, train);
            installed.car = car;
            installed.source = Some(super::world_source());
            Some(count)
        })
    })();
    restored.map_or(-1, |count| count as i32)
}

fn commit(c: crate::coupled::Couplings, world: crate::physics::System, train: Train) {
    WORLD.with(|slot| slot.replace(world));
    TRAIN.with(|slot| slot.replace(train));
    COUPLINGS.with(|slot| slot.replace(c));
}

/// The NUL-separated input of [wheeled_sync_add]: manifest, engine file,
/// transmission file (both empty for no powertrain), then name/text pairs.
pub(super) fn read_vehicle() -> Option<(VehicleSpec, Option<ShaftPowertrainSpec>)> {
    INPUT.with_borrow(|bytes| {
        let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
        let manifest = fields.next()?;
        let engine = fields.next()?;
        let transmission = fields.next()?;
        let parts = read_parts(fields)?;
        let power = match (engine.is_empty(), transmission.is_empty()) {
            (true, true) => None,
            (false, false) => Some(ShaftPowertrainSpec::from_json(engine, transmission)?),
            _ => return None,
        };
        Some((VehicleSpec::from_json(manifest, &parts)?, power))
    })
}

/// Install a vehicle from the NUL-separated input: manifest, engine file,
/// transmission file (both empty for no powertrain), then name/text pairs
/// of the part catalog. The reference frame is placed at the pose, moving
/// forward at `speed` m/s; the spindles start at rest. DATA receives the
/// body count, the chassis body, the four wheels (front left to rear right),
/// the four hub brakes, the steering actuator and 1 with a powertrain or 0.
/// Returns the number of values, or 0 with the system unchanged, also while
/// the bodies of an installed vehicle are in the world.
#[no_mangle]
pub extern "C" fn wheeled_sync_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
) -> usize {
    let Some((spec, power)) = read_vehicle() else {
        return 0;
    };
    let frame = Frame::new(Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    install(|world, train, couplings| {
        WheeledVehicle::install(
            &spec,
            power.as_ref(),
            (world, train, couplings),
            frame,
            speed,
        )
    })
}

/// Install the vehicle that `build` adds to the shared world, train and
/// couplings as the vehicle of these calls, and write DATA as
/// [wheeled_sync_add] does. Returns the number of values, or 0 without
/// calling `build` while the bodies of an installed vehicle are in the world,
/// and 0 when `build` fails (it leaves the systems unchanged then).
pub(super) fn install(
    build: impl FnOnce(
        &mut crate::physics::System,
        &mut Train,
        &mut crate::coupled::Couplings,
    ) -> Option<WheeledVehicle>,
) -> usize {
    let source = super::world_source();
    if with_vehicle(|_| ()).is_some() {
        return 0;
    }
    let installed = WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| {
                let car = build(world, train, couplings)?;
                Some((car, world.bodies().len()))
            })
        })
    });
    let Some((car, count)) = installed else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(count as f64);
        data.push(car.car.chassis.body as f64);
        data.extend(car.car.wheels.map(|id| id as f64));
        data.extend(car.car.brakes.map(|id| id as f64));
        data.push(car.car.steering.actuator() as f64);
        data.push(f64::from(u8::from(car.power.is_some())));
        let id = INSTALLS.get() + 1;
        INSTALLS.set(id);
        VEHICLE.set(Some(Installed {
            car,
            source: Some(source),
            id,
        }));
        data.len()
    })
}

/// `Synchronize` with steering in [-1, 1] and throttle, braking and clutch
/// in [0, 1], clamped as ChDriver clamps them. False for a NaN input, no
/// vehicle in the world or IDs that no longer match the system, with the
/// system unchanged.
#[no_mangle]
pub extern "C" fn wheeled_sync_synchronize(
    steering: f64,
    throttle: f64,
    braking: f64,
    clutch: f64,
) -> bool {
    let mut driver = DriverCommands::default();
    if !(driver.set_steering(steering)
        && driver.set_throttle(throttle)
        && driver.set_braking(braking)
        && driver.set_clutch(clutch))
    {
        return false;
    }
    with_vehicle(|car| {
        WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| car.synchronize(world, train, &driver).is_some())
        })
    })
    .unwrap_or(false)
}

/// `Advance` by `step` seconds. False, with the system unchanged, when the
/// step fails or there is no vehicle in the world.
#[no_mangle]
pub extern "C" fn wheeled_sync_advance(step: f64) -> bool {
    with_vehicle(|car| {
        WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS
                    .with_borrow_mut(|couplings| car.advance(world, train, couplings, step).is_ok())
            })
        })
    })
    .unwrap_or(false)
}

/// `ChAutomaticTransmission::SetDriveMode`: 0 forward, 1 neutral, 2
/// reverse; the following Synchronize calls keep it. False, with the system
/// unchanged, for another mode, no vehicle in the world, no powertrain or a
/// manual transmission.
#[no_mangle]
pub extern "C" fn wheeled_sync_drive_mode(mode: u32) -> bool {
    let mode = match mode {
        0 => DriveMode::Forward,
        1 => DriveMode::Neutral,
        2 => DriveMode::Reverse,
        _ => return false,
    };
    with_vehicle(|car| TRAIN.with_borrow_mut(|train| car.set_drive_mode(train, mode).is_some()))
        .unwrap_or(false)
}

/// `GetDriveMode`, `ParkingBrake` and the disconnect flag of the vehicle:
/// the drive mode (0 forward, 1 neutral, 2 reverse) plus 4 when the parking
/// brake is on and 8 after `DisconnectDriveline`; -1 without a vehicle in
/// the world.
#[no_mangle]
pub extern "C" fn wheeled_sync_flags() -> i32 {
    with_vehicle(|car| {
        let mode = match car.drive_mode() {
            DriveMode::Forward => 0,
            DriveMode::Neutral => 1,
            DriveMode::Reverse => 2,
        };
        mode + 4 * i32::from(car.parking_brake()) + 8 * i32::from(car.is_driveline_disconnected())
    })
    .unwrap_or(-1)
}

/// `DisconnectDriveline`. False without a vehicle or when the driveline IDs
/// no longer match the shaft train.
#[no_mangle]
pub extern "C" fn wheeled_sync_disconnect() -> bool {
    with_vehicle(|car| TRAIN.with_borrow_mut(|train| car.disconnect_driveline(train).is_some()))
        .unwrap_or(false)
}

/// `Relocate((x, y), yaw)`: the reference frame moves to (x, y) m at its
/// height with yaw `yaw` rad, the vehicle bodies with it. False, with the
/// world unchanged, without a vehicle, for a value that is not finite or for
/// a place where rounding would move a body by more than
/// [crate::wheeled::RELOCATION_SPACING] in the reference frame.
#[no_mangle]
pub extern "C" fn wheeled_sync_relocate(x: f64, y: f64, yaw: f64) -> bool {
    with_vehicle(|car| WORLD.with_borrow_mut(|world| car.relocate(world, [x, y], yaw).is_some()))
        .unwrap_or(false)
}

/// [WheeledVehicle::restart_from] with the flat values of [crate::wheeled::VehicleState::from_values], which the
/// caller writes with `mesh_values(len)`. False, with the world and the train unchanged, without a vehicle, for `len`
/// other than the length of the written values, values that do not form a state or a state that the vehicle refuses.
#[no_mangle]
pub extern "C" fn wheeled_sync_restart(len: usize) -> bool {
    let Some(state) = DATA.with_borrow(|values| {
        (values.len() == len)
            .then(|| crate::wheeled::VehicleState::from_values(values))
            .flatten()
    }) else {
        return false;
    };
    with_vehicle(|car| {
        WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| car.restart_from(world, train, &state).is_some())
        })
    })
    .unwrap_or(false)
}

/// `GetChassis()->SetAerodynamicDrag(cd, area, air_density)`: returns the
/// index of the new chassis load, or -1, with the world unchanged, without a
/// vehicle, for a value or a coefficient `½ cd area air_density` that is not
/// finite or after [crate::wheeled::MAX_CHASSIS_LOADS] loads.
#[no_mangle]
pub extern "C" fn wheeled_sync_aerodynamic_drag(cd: f64, area: f64, air_density: f64) -> i32 {
    with_vehicle(|car| {
        WORLD.with_borrow_mut(|world| car.set_aerodynamic_drag(world, cd, area, air_density))
    })
    .flatten()
    .and_then(|id| i32::try_from(id).ok())
    .unwrap_or(-1)
}

/// A chassis load in the COM frame: force (N) at a point (m) and torque
/// (N·m). With `index` -1, `AddExternalForceTorque` adds it and the result is
/// its index; otherwise it replaces the values of load `index` and the result
/// is that index. -1, with the world and the vehicle unchanged, without a
/// vehicle, for a drag or unknown index, a value that is not finite or a new
/// load after [crate::wheeled::MAX_CHASSIS_LOADS] loads.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn wheeled_sync_external_load(
    index: i32,
    fx: f64,
    fy: f64,
    fz: f64,
    px: f64,
    py: f64,
    pz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) -> i32 {
    let load = ChassisLoad {
        force: Vec3::new(fx, fy, fz),
        point: Vec3::new(px, py, pz),
        torque: Vec3::new(tx, ty, tz),
    };
    with_vehicle(|car| match usize::try_from(index) {
        Ok(id) => car.set_external_load(id, load).map(|()| id),
        Err(_) if index == -1 => WORLD.with_borrow_mut(|world| car.add_external_load(world, load)),
        Err(_) => None,
    })
    .flatten()
    .and_then(|id| i32::try_from(id).ok())
    .unwrap_or(-1)
}

/// `LockAxleDifferential(axle, lock != 0)` with `axle` -1 for every driven
/// axle, or `LockCentralDifferential(0, lock != 0)` when `central` is 1.
/// False, with the train unchanged, without a vehicle, for an axle that is
/// not driven, a driveline without a central differential or a flag above 1.
#[no_mangle]
pub extern "C" fn wheeled_sync_lock_differential(central: u32, axle: i32, lock: u32) -> bool {
    if central > 1 || lock > 1 || axle < -1 {
        return false;
    }
    let axle = usize::try_from(axle).ok();
    with_vehicle(|car| {
        TRAIN.with_borrow_mut(|train| match central {
            1 => car.lock_central_differential(train, lock == 1).is_some(),
            _ => car.lock_axle_differential(train, axle, lock == 1).is_some(),
        })
    })
    .unwrap_or(false)
}

/// `ApplyParkingBrake(lock != 0)`: locks or frees the spindles of the axles
/// whose suspension is not steerable. Returns 1 for a brake that is now on,
/// 0 for one that is now off, -1 without a vehicle or when a hub joint no
/// longer matches the world, which then stays unchanged.
#[no_mangle]
pub extern "C" fn wheeled_sync_parking_brake(lock: u32) -> i32 {
    if lock > 1 {
        return -1;
    }
    with_vehicle(|car| {
        WORLD.with_borrow_mut(|world| {
            car.apply_parking_brake(world, lock == 1)
                .map(|()| i32::from(car.parking_brake()))
        })
    })
    .flatten()
    .unwrap_or(-1)
}

/// `GetMinTurningRadius` and `GetMaxSteeringAngle`: DATA receives the
/// radius (m), then the angle (rad) when it has a value. Returns the count
/// (1 when the default angle has no arcsine), or 0 without a vehicle.
#[no_mangle]
pub extern "C" fn wheeled_sync_limits() -> usize {
    with_vehicle(|car| {
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(car.min_turning_radius());
            data.extend(car.max_steering_angle());
            data.len()
        })
    })
    .unwrap_or(0)
}

/// DATA receives the reference frame position (m) and rotation (w, x, y, z),
/// the forward speed (m/s), the four spindle omegas (rad/s), the gear, the
/// engine motorshaft, transmission motorshaft and driveline driveshaft
/// speeds (rad/s), the powertrain output torque (N·m) and the vehicle mass
/// (kg). Without a powertrain the gear, the two motorshaft speeds and the
/// torque are 0. Returns the count, or 0 without a vehicle.
#[no_mangle]
pub extern "C" fn wheeled_sync_state() -> usize {
    with_vehicle(|car| {
        WORLD.with_borrow(|world| {
            TRAIN.with_borrow(|train| {
                let row = (|| {
                    let frame = car.ref_frame(world)?.frame;
                    let (p, q) = (frame.position, frame.rotation);
                    let mut row = vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z, car.speed(world)?];
                    row.extend(car.spindle_omegas(train)?);
                    let (gear, engine, motor, torque) = match &car.power {
                        Some(power) => (
                            f64::from(power.gear(train)?),
                            train.shafts.get(power.engine_motor)?.speed,
                            train.shafts.get(power.motor)?.speed,
                            power.output_torque(train)?,
                        ),
                        None => (0., 0., 0., 0.),
                    };
                    let drive = train.shafts.get(car.car.line.drive)?.speed;
                    row.extend([gear, engine, motor, drive, torque, car.mass(world)?]);
                    Some(row)
                })();
                let Some(row) = row else {
                    return 0;
                };
                debug_assert_eq!(row.len(), STATE);
                DATA.with_borrow_mut(|data| {
                    data.clear();
                    data.extend(row);
                    data.len()
                })
            })
        })
    })
    .unwrap_or(0)
}

/// State of the spindle of axle 0 (front) or 1 on the left (0) or right (1):
/// DATA receives the position (m), the rotation (w, x, y, z), the velocity
/// (m/s) and angular velocity (rad/s) in world axes, GetSpindleOmega (rad/s)
/// and GetSteeringAngle (rad). Returns 15, or 0 for invalid input.
#[no_mangle]
pub extern "C" fn wheeled_sync_spindle(axle: usize, right: u32) -> usize {
    let side = match right {
        0 => Side::Left,
        1 => Side::Right,
        _ => return 0,
    };
    with_vehicle(|car| {
        let row = WORLD.with_borrow(|world| {
            TRAIN.with_borrow(|train| {
                let s = car.spindle(world, axle, side)?;
                let omega = car.spindle_omegas(train)?[2 * axle + right as usize];
                let angle = car.steering_angle(world, axle, side)?;
                let (p, q) = (s.frame.position, s.frame.rotation);
                let (v, w) = (s.velocity, s.angular_velocity);
                Some(vec![
                    p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, omega, angle,
                ])
            })
        });
        row.map_or(0, |row| {
            let size = row.len();
            DATA.set(row);
            size
        })
    })
    .unwrap_or(0)
}

/// GetWheelbase (m), or a negative value without a vehicle.
#[no_mangle]
pub extern "C" fn wheeled_sync_wheelbase() -> f64 {
    with_vehicle(|car| car.wheelbase()).unwrap_or(-1.)
}

/// Switch a property of the vehicle on (1) or off (0): `what` 0 brake
/// locking, 1 chassis contact, 2 contact of the chassis with the wheels, 3
/// wheel contact, 4 the brake torque of the last Update
/// ([WheeledVehicle::set_brake_lag]). Returns false, with the scene unchanged,
/// for invalid input.
#[no_mangle]
pub extern "C" fn wheeled_sync_switch(what: u32, state: u32) -> bool {
    let on = match state {
        0 => false,
        1 => true,
        _ => return false,
    };
    with_vehicle(|car| {
        WORLD.with_borrow_mut(|world| match what {
            0 => car.enable_brake_locking(world, on),
            1 => car.set_chassis_collide(world, on),
            2 => car.set_chassis_vehicle_collide(world, on),
            3 => car.set_wheel_collide(world, on),
            4 => car.set_brake_lag(world, on),
            _ => None,
        })
    })
    .flatten()
    .is_some()
}
