//! ChWheeledVehicle::Synchronize and Advance of [crate::wheeled::WheeledVehicle]
//! in the shared system: one vehicle in a world. A second installation is
//! refused while the bodies of the first are in the world that `reset` or an
//! importer installed, so that repeated calls cannot fill the memory.
use super::shafts::{with_parts, with_train_mut};
use super::{
    chassis::read_parts,
    geometry::{index, Input, DATA, INPUT},
    WORLD,
};
use crate::{
    archive::{Reader, Writer},
    math::{Frame, Quat, Vec3},
    powertrain::{ConfiguredPowertrain, DriveMode, PowertrainQueries, ShaftPowertrainSpec},
    shaft::{checkpoint::Train, SetpointState},
    vehicle_core::DriverCommands,
    wheel::Side,
    wheeled::{
        ChassisLoad, LoggedPart, ModelVehicleSpec, SuspensionRigInputs, SuspensionRigKind,
        SuspensionRigModel, VehicleSpec, WheeledVehicle, NO_PART,
    },
};
use std::cell::{Cell, RefCell};

/// The installed vehicle, the number of its world (super::world_source) or
/// None once a restore without its state left it, and the number of its
/// installation, which a vehicle checkpoint names.
struct Installed {
    car: WheeledVehicle,
    /// The rig of [wheeled_sync_rig_add]. A restore ends it.
    rig: Option<SuspensionRigModel>,
    source: Option<u64>,
    id: u64,
}

thread_local! {
    static VEHICLE: RefCell<Option<Installed>> = const { RefCell::new(None) };
    static INSTALLS: Cell<u64> = const { Cell::new(0) };
}

/// Values of [wheeled_sync_state] besides the spindle omegas.
const STATE: usize = 14;

/// Tag of a coupled checkpoint that carries the state of the vehicle.
const VEHICLE_CHECKPOINT: [u8; 4] = *b"WVCP";

/// Call `f` with the installed vehicle while its bodies are in its world: a
/// new world from `reset` or an importer, or a checkpoint restore without
/// the state of the vehicle, leaves no vehicle.
pub(super) fn with_vehicle<T>(f: impl FnOnce(&mut WheeledVehicle) -> T) -> Option<T> {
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
pub(super) fn load_coupled(bytes: &[u8], kind: u32) -> i32 {
    use crate::physics::System;

    // Old saves contained a bare train (kind 3) or wrapped a world and
    // another train together (kind 4). Upgrade a temporary world only.
    let decode_legacy = |bytes: &[u8]| -> Option<System> {
        let (links, mut world, train) = match kind {
            3 => (
                Default::default(),
                System::default(),
                crate::shaft::checkpoint::load(bytes)?,
            ),
            4 => crate::coupled::Couplings::restore(bytes)?,
            _ => return None,
        };
        world.import_train(train, links)?;
        Some(world)
    };
    let decode = |bytes: &[u8]| -> Option<System> {
        let mut world = System::from_checkpoint(bytes).or_else(|| decode_legacy(bytes))?;
        if kind == 3 {
            world.mark_standalone_train();
        }
        Some(world)
    };
    let count = |world: &System| {
        if kind == 3 {
            world.shaft_train().map_or(0, |t| t.shafts.len())
        } else {
            world.bodies().len()
        }
    };
    let Some(mut r) = Reader::new(bytes, VEHICLE_CHECKPOINT) else {
        let Some(world) = decode(bytes) else {
            return -1;
        };
        let count = count(&world);
        commit(world);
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
        let world = decode(coupled)?;
        VEHICLE.with_borrow_mut(|slot| {
            let installed = slot.as_mut().filter(|i| i.id == id)?;
            if installed.car.body_range().end > world.bodies().len() {
                return None;
            }
            let mut car = installed.car.clone();
            car.restore_state(state, &world, world.shaft_train()?)?;
            let count = count(&world);
            commit(world);
            installed.car = car;
            installed.rig = None;
            installed.source = Some(super::world_source());
            Some(count)
        })
    })();
    restored.map_or(-1, |count| count as i32)
}

fn commit(world: crate::physics::System) {
    WORLD.with(|slot| slot.replace(world));
    super::tracked_sync::forget();
}

/// The engine and transmission files of [wheeled_sync_add].
enum Power {
    /// ChEngineShafts with a shaft transmission.
    Shafts(ShaftPowertrainSpec),
    /// ChEngineSimple or ChEngineSimpleMap with a simple transmission.
    Simple(ConfiguredPowertrain),
    Mixed(String, String),
}

/// The vehicle file of [wheeled_sync_add].
enum AnyVehicle {
    /// Four hub brakes and a shaft driveline.
    Hubs(VehicleSpec),
    /// Shaft brakes, an axle without brakes or an analytical driveline.
    Model(ModelVehicleSpec),
}

/// The NUL-separated input of [wheeled_sync_add]: manifest, engine file,
/// transmission file (both empty for no powertrain), then name/text pairs.
fn read_any_vehicle() -> Option<(AnyVehicle, Option<Power>)> {
    INPUT.with_borrow(|bytes| {
        let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
        let manifest = fields.next()?;
        let engine = fields.next()?;
        let transmission = fields.next()?;
        let parts = read_parts(fields)?;
        let power = match (engine.is_empty(), transmission.is_empty()) {
            (true, true) => None,
            (false, false) => Some(match ShaftPowertrainSpec::from_json(engine, transmission) {
                Some(spec) => Power::Shafts(spec),
                None => match ConfiguredPowertrain::from_json(engine, transmission) {
                    Some(p) => Power::Simple(p),
                    None => Power::Mixed(engine.to_owned(), transmission.to_owned()),
                },
            }),
            _ => return None,
        };
        let spec = match VehicleSpec::from_json(manifest, &parts) {
            Some(spec) => AnyVehicle::Hubs(spec),
            None => AnyVehicle::Model(ModelVehicleSpec::from_json(manifest, &parts)?),
        };
        Some((spec, power))
    })
}

/// [read_any_vehicle] for the readers that take hub brakes, a shaft driveline and a shaft powertrain only.
pub(super) fn read_vehicle() -> Option<(VehicleSpec, Option<ShaftPowertrainSpec>)> {
    match read_any_vehicle()? {
        (AnyVehicle::Hubs(spec), None) => Some((spec, None)),
        (AnyVehicle::Hubs(spec), Some(Power::Shafts(power))) => Some((spec, Some(power))),
        _ => None,
    }
}

/// Install a vehicle from the NUL-separated input: manifest, engine file,
/// transmission file (both empty for no powertrain), then name/text pairs
/// of the part catalog. A shaft or simple engine can use a shaft transmission
/// or ChAutomaticTransmissionSimpleMap. Simple engines can also use
/// ChAutomaticTransmissionSimpleCVT. The reference frame is placed at the pose, moving
/// forward at `speed` m/s, with the wheel angular velocities `omega_*` in
/// rad/s and `compiled_quirks` 0 or 1 ([WheeledVehicle::install_spinning]:
/// `SetInitWheelAngVel`). `create` 1, 2 or 3 creates the powertrain
/// (bit 1), the tires (bit 2) or both of the manifest's `Powertrain` and
/// `Tire Input File` keys from the part catalog
/// ([WheeledVehicle::from_manifest_spinning]); the engine and transmission
/// fields are empty then. DATA receives the
/// body count, the chassis body, the four wheels (front left to rear right),
/// the four hub brakes (-1 for a wheel with a shaft brake or without a brake),
/// the steering actuator, 1 with a powertrain or 0 and the driveshaft of the
/// driveline (-1 for a driveline without shafts).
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
    omega_fl: f64,
    omega_fr: f64,
    omega_rl: f64,
    omega_rr: f64,
    compiled_quirks: u32,
    create: u32,
) -> usize {
    if compiled_quirks > 1 || create > 3 {
        return 0;
    }
    let frame = Frame::new(Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    let omega = [omega_fl, omega_fr, omega_rl, omega_rr];
    let quirks = compiled_quirks == 1;
    install(|world, train, couplings| {
        let (mut w, mut t, mut c) = (world.clone(), train.clone(), couplings.clone());
        let systems = (&mut w, &mut t, &mut c);
        let car = if create == 0 {
            let (spec, power) = read_any_vehicle()?;
            let (shafts, simple, mixed) = match power {
                Some(Power::Shafts(spec)) => (Some(spec), None, None),
                Some(Power::Simple(p)) => (None, Some(p), None),
                Some(Power::Mixed(e, t)) => (None, None, Some((e, t))),
                None => (None, None, None),
            };
            let shafts = shafts.as_ref();
            let mut car = match &spec {
                AnyVehicle::Hubs(spec) => WheeledVehicle::install_spinning(
                    spec, shafts, systems, frame, speed, omega, quirks,
                )?,
                AnyVehicle::Model(spec) => WheeledVehicle::install_model(
                    spec, shafts, systems, frame, speed, omega, quirks,
                )?,
            };
            if let Some(p) = simple {
                car.initialize_simple_powertrain(p)?;
            } else if let Some((e, tr)) = mixed {
                car.initialize_mixed(&e, &tr, &mut t, &mut c)?;
            }
            car
        } else {
            INPUT.with_borrow(|bytes| {
                let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
                let manifest = fields.next()?;
                let power = [fields.next()?, fields.next()?];
                if power.iter().any(|f| !f.is_empty()) {
                    return None;
                }
                let parts = read_parts(fields)?;
                let flags = (create & 1 == 1, create & 2 == 2);
                WheeledVehicle::from_manifest_spinning(
                    manifest, &parts, flags, systems, frame, speed, omega, quirks,
                )
            })?
        };
        (*world, *train, *couplings) = (w, t, c);
        Some(car)
    })
}

/// Install the vehicle that `build` adds to the shared world, train and
/// couplings as the vehicle of these calls, and write DATA as
/// [wheeled_sync_add] does. A vehicle with more than two axles appends their
/// number, the further wheels and hub brakes (left then right per axle) and
/// the actuators of the further steering mechanisms. Returns the number of values, or 0 without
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
    let installed = with_parts(|world, train, couplings| {
        let car = build(world, train, couplings)?;
        Some((car, world.bodies().len()))
    });
    let Some((car, count)) = installed else {
        return 0;
    };
    let part = |id: usize| if id == NO_PART { -1. } else { id as f64 };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(count as f64);
        data.push(car.car.chassis.body as f64);
        data.extend(car.car.wheels.map(|id| id as f64));
        data.extend(car.car.brakes.map(part));
        data.push(part(car.car.steering.actuator()));
        let power = car.power.is_some() || car.simple_powertrain().is_some() || car.mixed.is_some();
        data.push(f64::from(u8::from(power)));
        data.push(part(car.car.line.drive));
        let axles = car.axle_count();
        if axles > 2 {
            data.push(axles as f64);
            data.extend(car.wheels().skip(4).map(|id| id as f64));
            data.extend(
                car.hub_brake_ids()
                    .skip(4)
                    .map(|id| part(id.unwrap_or(NO_PART))),
            );
            data.extend(car.steerings().skip(1).map(|s| s.actuator() as f64));
        }
        let id = INSTALLS.get() + 1;
        INSTALLS.set(id);
        VEHICLE.set(Some(Installed {
            car,
            rig: None,
            source: Some(source),
            id,
        }));
        data.len()
    })
}

/// [crate::wheeled::Trailer] of the vehicle. DATA receives the number of axles of the pulling vehicle, which come
/// first, the body of the trailer chassis, the joint of the connector and the first body of the trailer. Returns 4, or 0
/// without a trailer.
#[no_mangle]
pub extern "C" fn wheeled_sync_trailer() -> usize {
    let values = with_vehicle(|car| {
        let t = car.trailer()?;
        Some([t.first_axle, t.chassis.body, t.joint, t.first_body].map(|v| v as f64))
    });
    let Some(values) = values.flatten() else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

/// Shaft-driven Pitman steering handles, in the order of pitman_column_add after body count.
#[no_mangle]
pub extern "C" fn wheeled_sync_column() -> usize {
    let Some(crate::wheeled::Steering::Column(p)) = with_vehicle(|car| car.car.steering) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        super::steering::write_column(data, p);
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
        with_parts(|world, train, _| car.synchronize(world, train, &driver).is_some())
    })
    .unwrap_or(false)
}

/// `Advance` by `step` seconds. False, with the system unchanged, when the
/// step fails or there is no vehicle in the world.
#[no_mangle]
pub extern "C" fn wheeled_sync_advance(step: f64) -> bool {
    with_vehicle(|car| {
        with_parts(|world, train, couplings| car.advance(world, train, couplings, step).is_ok())
    })
    .unwrap_or(false)
}

/// Build a [SuspensionRigModel] on the vehicle: `kind` 0 platform or 1 pushrod, the displacement limit and the ride height
/// in m (none unless positive) and `compiled_quirks` 0 or 1. DATA holds the tested axles. DATA receives the body count, the
/// delay in s, then per axle the displacement offset, the left and right motor joint and the left and right body that
/// the motors move. Returns the number of values, or 0 with everything unchanged, also without a vehicle or with a rig on
/// it already.
#[no_mangle]
pub extern "C" fn wheeled_sync_rig_add(
    kind: u32,
    limit: f64,
    ride_height: f64,
    compiled_quirks: u32,
) -> usize {
    let kind = match kind {
        0 => SuspensionRigKind::Platform,
        1 => SuspensionRigKind::Pushrod,
        _ => return 0,
    };
    if compiled_quirks > 1 {
        return 0;
    }
    let input = Input::take();
    if input.len() > 2 {
        return 0;
    }
    let Some(axles) = input.iter().map(|&v| index(v)).collect::<Option<Vec<_>>>() else {
        return 0;
    };
    let built = with_installed(|installed| {
        if installed.rig.is_some() {
            return None;
        }
        let quirks = compiled_quirks == 1;
        let (rig, bodies) = with_parts(|world, train, _| {
            let systems = (&mut *world, train);
            let car = &mut installed.car;
            let rig = SuspensionRigModel::install(
                kind,
                car,
                systems,
                &axles,
                limit,
                ride_height,
                quirks,
            )?;
            Some((rig, world.bodies().len()))
        })?;
        let mut out = vec![bodies as f64, rig.stage().delay()];
        for (i, offset) in rig.stage().offsets().iter().enumerate() {
            let pair = rig.actuators(i)?;
            out.push(*offset);
            out.extend(pair.map(|a| a.motor as f64));
            out.extend(pair.map(|a| a.body as f64));
        }
        installed.rig = Some(rig);
        Some(out)
    });
    built
        .flatten()
        .map_or(0, |out| input.publish_within(out, usize::MAX))
}

/// `ChSuspensionTestRig::Advance` by `step` seconds. DATA holds the driver inputs before its synchronization at the present
/// time: the steering, then per tested axle the left and right displacement input and their rates in 1/s. DATA receives
/// the steering passed to the vehicle and per axle the left and right setpoints in m and their rates in m/s. Returns the
/// number of values, or 0 with everything unchanged when the step fails or there is no rig.
#[no_mangle]
pub extern "C" fn wheeled_sync_rig_advance(step: f64) -> usize {
    let input = Input::take();
    let [steering, rest @ ..] = &input[..] else {
        return 0;
    };
    let (axles, []) = rest.as_chunks::<4>() else {
        return 0;
    };
    let column = |k: usize| axles.iter().map(|a| a[k]).collect::<Vec<_>>();
    let inputs = SuspensionRigInputs {
        steering: *steering,
        left: column(0),
        right: column(1),
        left_speed: column(2),
        right_speed: column(3),
        time: 0.,
        ended: false,
    };
    let done = with_installed(|installed| {
        let rig = installed.rig.as_mut()?;
        with_parts(|world, train, couplings| {
            let systems = (world, train, couplings);
            rig.advance(&mut installed.car, systems, &inputs, step).ok()
        })
    });
    let Some(done) = done.flatten() else {
        return 0;
    };
    let mut out = vec![done.steering];
    for (value, rate) in done.setpoint.iter().zip(&done.setpoint_speed) {
        out.extend(value.iter().chain(rate));
    }
    input.publish_within(out, usize::MAX)
}

/// The rig after its last step: DATA receives per tested axle `GetRideHeight` in m, the left and right `GetActuatorForce`
/// in N (zero before the first step) and the left and right `GetWheelTravel` in m. Returns the number of values, or 0
/// with DATA unchanged without a rig.
#[no_mangle]
pub extern "C" fn wheeled_sync_rig_state() -> usize {
    let state = with_installed(|installed| {
        let rig = installed.rig.as_ref()?;
        WORLD.with_borrow(|world| {
            let mut out = Vec::with_capacity(5 * rig.axles().len());
            let sides = [Side::Left, Side::Right];
            for axle in 0..rig.axles().len() {
                out.push(rig.ride_height(world, axle)?);
                out.extend(sides.map(|s| rig.actuator_force(world, axle, s).unwrap_or(0.)));
                for side in sides {
                    out.push(rig.wheel_travel(&installed.car, world, axle, side)?);
                }
            }
            Some(out)
        })
    });
    let Some(out) = state.flatten() else {
        return 0;
    };
    let count = out.len();
    DATA.set(out);
    count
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
    with_vehicle(|car| with_train_mut(|train| car.set_drive_mode(train, mode).is_some()))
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
    with_vehicle(|car| with_train_mut(|train| car.disconnect_driveline(train).is_some()))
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
        with_parts(|world, train, _| car.restart_from(world, train, &state).is_some())
    })
    .unwrap_or(false)
}

/// [WheeledVehicle::set_steering_setpoint]: the held value and rate (rad and rad/s, in the direction of the actuator),
/// the clock, the time of the last call and, with `has_updated` 1, the value of the last update of steering mechanism
/// `index`. False, with the world unchanged, without a vehicle, for another index or a state that the motor refuses.
#[no_mangle]
pub extern "C" fn wheeled_sync_steering_setpoint(
    index: usize,
    value: f64,
    rate: f64,
    clock: f64,
    last_x: f64,
    has_updated: u32,
    updated: f64,
) -> bool {
    let updated = match has_updated {
        0 => None,
        1 => Some(updated),
        _ => return false,
    };
    let state = SetpointState {
        value,
        rate,
        clock,
        last_x,
        updated,
    };
    with_vehicle(|car| {
        WORLD.with_borrow_mut(|world| car.set_steering_setpoint(world, index, state).is_some())
    })
    .unwrap_or(false)
}

/// [WheeledVehicle::set_driveshaft_speed]: the driveshaft speed (rad/s) that an analytical driveline holds. False,
/// with the vehicle unchanged, without a vehicle, for a shaft driveline or a value that is not finite.
#[no_mangle]
pub extern "C" fn wheeled_sync_driveshaft_speed(speed: f64) -> bool {
    with_vehicle(|car| car.set_driveshaft_speed(speed).is_some()).unwrap_or(false)
}

/// `GetBrakeTorque` ([WheeledVehicle::brake_torques]): DATA receives the torque (N·m) of each brake, left then right
/// of every axle, NaN for a wheel without a brake. Returns the count, or 0 without a vehicle.
#[no_mangle]
pub extern "C" fn wheeled_sync_brake_torques() -> usize {
    let torques = with_vehicle(|car| with_parts(|world, train, _| car.brake_torques(world, train)));
    let Some(torques) = torques.flatten() else {
        return 0;
    };
    let row: Vec<f64> = torques.into_iter().map(|t| t.unwrap_or(f64::NAN)).collect();
    let count = row.len();
    DATA.set(row);
    count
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
/// (N·m). With `index` -1 (unnamed) or -2 (UTF-8 name in INPUT),
/// `AddExternalForceTorque` adds it and the result is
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
        Err(_) if index == -2 => INPUT.with_borrow(|bytes| {
            let name = std::str::from_utf8(bytes).ok()?;
            WORLD.with_borrow_mut(|world| car.add_named_external_load(world, name, load))
        }),
        Err(_) => None,
    })
    .flatten()
    .and_then(|id| i32::try_from(id).ok())
    .unwrap_or(-1)
}

/// Return the length of the UTF-8 name in INPUT, or -1 for an unknown load.
#[no_mangle]
pub extern "C" fn wheeled_sync_external_load_name(index: usize) -> i32 {
    with_vehicle(|car| {
        let name = car.external_load_name(index)?;
        INPUT.set(name.as_bytes().to_vec());
        Some(name.len() as i32)
    })
    .flatten()
    .unwrap_or(-1)
}

/// [WheeledVehicle::set_held_load]: the values of load `index` that the next step applies with the load lag, as
/// [wheeled_sync_external_load] takes them. False, with the vehicle unchanged, without a vehicle or the lag, for an
/// unknown index or a value that is not finite.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn wheeled_sync_held_load(
    index: usize,
    fx: f64,
    fy: f64,
    fz: f64,
    px: f64,
    py: f64,
    pz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) -> bool {
    let load = ChassisLoad {
        force: Vec3::new(fx, fy, fz),
        point: Vec3::new(px, py, pz),
        torque: Vec3::new(tx, ty, tz),
    };
    with_vehicle(|car| car.set_held_load(index, load).is_some()).unwrap_or(false)
}

/// `LockAxleDifferential(axle, lock != 0)` with `axle` -1 for every driven
/// axle, or `LockCentralDifferential(axle, lock != 0)` when `central` is 1.
/// False, with the train unchanged, without a vehicle, for an axle that is
/// not driven, a driveline without that central differential or a flag above 1.
#[no_mangle]
pub extern "C" fn wheeled_sync_lock_differential(central: u32, axle: i32, lock: u32) -> bool {
    if central > 1 || lock > 1 || axle < -1 {
        return false;
    }
    let axle = usize::try_from(axle).ok();
    with_vehicle(|car| {
        with_train_mut(|train| match central {
            1 => car
                .lock_central_differential(train, axle, lock == 1)
                .is_some(),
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

/// The queries of a simple powertrain after the last synchronization: the
/// gear, the engine GetMotorSpeed (rad/s) and GetOutputMotorshaftTorque
/// (N·m), the transmission GetOutputMotorshaftSpeed (rad/s) and
/// GetOutputDriveshaftTorque (N·m) and the gear ratio. Returns the count 6,
/// or 0 without a vehicle or a simple powertrain.
#[no_mangle]
pub extern "C" fn wheeled_sync_simple_powertrain() -> usize {
    let row = with_vehicle(|car| {
        let p = car.simple_powertrain()?;
        let q = p.queries();
        Some([
            f64::from(p.gear()),
            q.motor_speed,
            q.motorshaft_torque,
            q.motorshaft_speed,
            q.driveshaft_torque,
            q.gear_ratio,
        ])
    })
    .flatten();
    let Some(row) = row else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(row);
        data.len()
    })
}

/// Set the state of the simple powertrain as a checkpoint restores it
/// (WheeledVehicle::set_simple_powertrain_state): the gear, the engine
/// motor speed (rad/s) and motorshaft torque (N·m), the transmission
/// motorshaft speed (rad/s) and driveshaft torque (N·m) of an update. The
/// gear must be a whole number. A CVT keeps the ratio of `ratio`; a map
/// takes that of the gear. False, with the vehicle unchanged, without a
/// simple powertrain or for a state that the powertrain refuses.
#[no_mangle]
pub extern "C" fn wheeled_sync_simple_powertrain_state(
    gear: f64,
    motor_speed: f64,
    motor_torque: f64,
    motorshaft_speed: f64,
    driveshaft_torque: f64,
    ratio: f64,
) -> bool {
    if gear.fract() != 0. || gear.abs() > 64. {
        return false;
    }
    let gear = gear as i32;
    let last = PowertrainQueries {
        motor_speed,
        motorshaft_torque: motor_torque,
        driveshaft_torque,
        motorshaft_speed,
        gear,
        gear_ratio: ratio,
        ..PowertrainQueries::default()
    };
    with_vehicle(|car| car.set_simple_powertrain_state(gear, last).is_some()).unwrap_or(false)
}

/// DATA receives the reference frame position (m) and rotation (w, x, y, z),
/// the forward speed (m/s), the spindle omegas (rad/s, left then right of every
/// axle), the gear, the
/// engine motorshaft, transmission motorshaft and driveline driveshaft
/// speeds (rad/s), the powertrain output torque (N·m) and the vehicle mass
/// (kg). A simple powertrain gives its queries of the last update: the
/// engine GetMotorSpeed, the transmission GetOutputMotorshaftSpeed and the
/// GetOutputTorque that the next synchronization applies. Without a
/// powertrain the gear, the two motorshaft speeds and the torque are 0. Returns the count, or 0 without a vehicle.
#[no_mangle]
pub extern "C" fn wheeled_sync_state() -> usize {
    with_vehicle(|car| {
        with_parts(|world, train, _| {
            let row = (|| {
                let frame = car.ref_frame(world)?.frame;
                let (p, q) = (frame.position, frame.rotation);
                let mut row = vec![p.x, p.y, p.z, q.w, q.x, q.y, q.z, car.speed(world)?];
                row.extend(car.wheel_omegas(train)?);
                let (gear, engine, motor) = match (&car.power, car.simple_powertrain()) {
                    (Some(power), _) => (
                        f64::from(power.gear(train)?),
                        train.shafts.get(power.engine_motor)?.speed,
                        train.shafts.get(power.motor)?.speed,
                    ),
                    (None, Some(p)) => {
                        let q = p.queries();
                        (f64::from(p.gear()), q.motor_speed, q.motorshaft_speed)
                    }
                    (None, None) if car.mixed.is_some() => {
                        let (engine, motor) = car.mixed.as_ref()?.speeds(train)?;
                        (f64::from(car.gear(train)?), engine, motor)
                    }
                    (None, None) => (0., 0., 0.),
                };
                let torque = car.powertrain_output_torque(train)?;
                let drive = car.driveshaft_speed(train)?;
                row.extend([gear, engine, motor, drive, torque, car.mass(world)?]);
                Some(row)
            })();
            let Some(row) = row else {
                return 0;
            };
            debug_assert_eq!(row.len(), STATE + 2 * car.axle_count());
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.extend(row);
                data.len()
            })
        })
    })
    .unwrap_or(0)
}

/// State of the spindle of an axle from 0 (front) on the left (0) or right (1):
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
        let row = with_parts(|world, train, _| {
            let s = car.spindle(world, axle, side)?;
            let omega = *car.wheel_omegas(train)?.get(2 * axle + right as usize)?;
            let angle = car.steering_angle(world, axle, side)?;
            let (p, q) = (s.frame.position, s.frame.rotation);
            let (v, w) = (s.velocity, s.angular_velocity);
            Some(vec![
                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, omega, angle,
            ])
        });
        row.map_or(0, |row| {
            let size = row.len();
            DATA.set(row);
            size
        })
    })
    .unwrap_or(0)
}

/// Spring and shock of the suspension of an axle from 0 (front) on the left (0) or right (1)
/// ([WheeledVehicle::spring_query], [WheeledVehicle::shock_query]): DATA receives the length (m), the deformation (m),
/// the rate of the length (m/s) and the force (N) of the spring, then of the shock, NaN for one that the suspension does
/// not have. Returns 8, or 0 for invalid input.
#[no_mangle]
pub extern "C" fn wheeled_sync_suspension(axle: usize, right: u32) -> usize {
    if right > 1 {
        return 0;
    }
    with_vehicle(|car| {
        if axle >= car.axle_count() {
            return 0;
        }
        let row = WORLD.with_borrow(|world| {
            [
                car.spring_query(world, axle, right as usize),
                car.shock_query(world, axle, right as usize),
            ]
            .map(|q| {
                q.map_or([f64::NAN; 4], |q| {
                    [q.length, q.deformation, q.velocity, q.force]
                })
            })
        });
        DATA.set(row.concat());
        8
    })
    .unwrap_or(0)
}

/// LogConstraintViolations ([WheeledVehicle::constraint_violations]): DATA receives per joint the axle, the side (0
/// left, 1 right; -1 for the steering, whose index stands in place of the axle), the joint ID and the norms of its
/// position (m) and rotation violations. INPUT receives the labels, one per line. Returns the length of INPUT, or -1.
#[no_mangle]
pub extern "C" fn wheeled_sync_violations() -> i32 {
    let blocks = with_vehicle(|car| WORLD.with_borrow(|world| car.constraint_violations(world)));
    let Some(blocks) = blocks.flatten() else {
        return -1;
    };
    let (mut row, mut names) = (Vec::new(), Vec::new());
    for block in &blocks {
        let (part, side) = match block.part {
            LoggedPart::Suspension { axle, side } => (axle as f64, side as f64),
            LoggedPart::Steering { index } => (index as f64, -1.),
        };
        for v in &block.violations {
            let (joint, error) = (v.joint as f64, v.violation);
            row.extend([part, side, joint, error.position, error.rotation]);
            names.push(&*v.name);
        }
    }
    DATA.set(row);
    let text = names.join("\n").into_bytes();
    let length = text.len() as i32;
    INPUT.set(text);
    length
}

/// GetWheelbase (m), or a negative value without a vehicle.
#[no_mangle]
pub extern "C" fn wheeled_sync_wheelbase() -> f64 {
    with_vehicle(|car| car.wheelbase()).unwrap_or(-1.)
}

/// Switch a property of the vehicle on (1) or off (0): `what` 0 brake
/// locking, 1 chassis contact, 2 contact of the chassis with the wheels, 3
/// wheel contact, 4 brake locking with the compiled quirks
/// ([WheeledVehicle::enable_brake_locking_with]), 5 the brake torque of the
/// last Update ([WheeledVehicle::set_brake_lag]), 6 the engine and converter
/// torques of the last Update ([WheeledVehicle::set_powertrain_lag]), 7 the rack
/// input of the last Update ([WheeledVehicle::set_steering_lag]), 8 the
/// chassis loads of the last Update ([WheeledVehicle::set_load_lag]). Returns
/// false, with the scene unchanged, for invalid input.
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
            4 => car.enable_brake_locking_with(world, on, true),
            5 => car.set_brake_lag(world, on),
            6 => {
                car.set_powertrain_lag(on);
                Some(())
            }
            7 => car.set_steering_lag(world, on),
            8 => {
                car.set_load_lag(on);
                Some(())
            }
            _ => None,
        })
    })
    .flatten()
    .is_some()
}
