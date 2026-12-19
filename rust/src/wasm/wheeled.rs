//! Assemble a wheeled vehicle from a manifest and an in-memory part catalog.
use super::{
    antiroll::write_bar,
    axle::{write_guided, write_leaf, write_reduced, write_rigid},
    chassis::write_chassis,
    coupled::COUPLINGS,
    double::write_double,
    driveline::save_ids,
    geometry::{DATA, INPUT},
    independent::{write_multi, write_single, write_strut},
    semi::write_semi,
    shafts::TRAIN,
    steering::{pitman_ids, rack_ids, rotary_values},
    three::write_three,
    WORLD,
};
use crate::{
    coupled::Couplings,
    driveline::ShaftDriveline,
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::Driveline,
    shaft::checkpoint::Train,
    wheel::FialaTire,
    wheeled::{
        Axle, ShaftVehicleSpec, SimpleDrive, SimpleVehicleSpec, Steering, VehicleAssembly,
        VehicleDefinition, VehicleSpec, WheelBrake,
    },
};
use std::collections::BTreeMap;

// NUL-separated UTF-8 fields: manifest, optional tire, then filename/JSON pairs.
fn parse<D, B>(
    omit_contact: u32,
    from_json: impl FnOnce(&str, &BTreeMap<&str, &str>) -> Option<VehicleDefinition<D, B>>,
    without_contact: impl FnOnce(&str, &BTreeMap<&str, &str>) -> Option<VehicleDefinition<D, B>>,
) -> Option<VehicleDefinition<D, B>> {
    if omit_contact > 1 {
        return None;
    }
    INPUT.with_borrow(|bytes| {
        let mut fields = std::str::from_utf8(bytes).ok()?.split('\0');
        let manifest = fields.next()?;
        let tire = fields.next()?;
        let mut parts = BTreeMap::new();
        while let Some(key) = fields.next() {
            let text = fields.next()?;
            if key.is_empty() || text.is_empty() || parts.insert(key, text).is_some() {
                return None;
            }
        }
        let mut spec = if omit_contact == 1 {
            without_contact(manifest, &parts)?
        } else {
            from_json(manifest, &parts)?
        };
        if !tire.is_empty() {
            spec.tire = Some(FialaTire::from_json(tire)?);
        }
        Some(spec)
    })
}

// Prefix the existing handle records with their lengths for variant decoding.
fn write_axle(data: &mut Vec<f64>, axle: Axle) {
    let start = data.len();
    data.push(0.);
    match axle {
        Axle::Double(axle) => write_double(data, *axle),
        Axle::Reduced(axle) => write_reduced(data, *axle),
        Axle::Guided(axle) => write_guided(data, *axle),
        Axle::Leaf(axle) => write_leaf(data, *axle),
        Axle::Rigid(axle) => write_rigid(data, axle),
        Axle::Semi(axle) => write_semi(data, *axle),
        Axle::Single(axle) => write_single(data, *axle),
        Axle::Three(axle) => write_three(data, *axle),
        Axle::Strut(axle) => write_strut(data, *axle),
        Axle::Multi(axle) => write_multi(data, *axle),
    }
    data[start] = (data.len() - start - 1) as f64;
}

fn write_steering(data: &mut Vec<f64>, ids: &[usize]) {
    data.push(ids.len() as f64);
    data.extend(ids.iter().map(|&id| id as f64));
}

// Body count, wheelbase, chassis, prefixed steering and axle records,
// four wheels, two optional bars, up to two driven axle indices and
// optional outer wheel handles for both axles. The largest axle record
// is a double wishbone (39 values), followed by a guided axle (36).
const COMMON: usize = 2 + 23 + (1 + 25) + 2 * (1 + 39) + 4 + 2 * 6 + 2 + 4;

fn install<L, B>(
    extra: usize,
    build: impl FnOnce(&mut System, &mut Train, &mut Couplings) -> Option<VehicleAssembly<L, B>>,
    write_brake: impl Fn(&mut Vec<f64>, B),
    write_line: impl FnOnce(&mut Vec<f64>, L),
) -> usize {
    DATA.with_borrow_mut(|data| {
        // Reserve the largest record before the world can be changed.
        data.clear();
        if data.try_reserve_exact(COMMON + extra).is_err() {
            return 0;
        }
        let result = WORLD.with_borrow_mut(|world| {
            let vehicle = TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| build(world, train, couplings))
            })?;
            Some((vehicle, world.bodies().len()))
        });
        let Some((vehicle, count)) = result else {
            return 0;
        };
        data.extend([count as f64, vehicle.wheelbase]);
        write_chassis(data, vehicle.chassis);
        match vehicle.steering {
            Steering::Rack(rack) => write_steering(data, &rack_ids(rack)),
            Steering::Pitman(pitman) => write_steering(data, &pitman_ids(pitman)),
            Steering::Rotary(arm) => {
                // A reserved slot distinguishes the rotary record from six Pitman IDs.
                data.push(7.);
                data.extend(rotary_values(arm));
                data.push(0.);
            }
            Steering::Articulated {
                joint, actuator, ..
            } => {
                data.push(25.);
                write_chassis(
                    data,
                    vehicle.rear_chassis.expect("articulated rear chassis"),
                );
                data.extend([joint as f64, actuator as f64]);
            }
        }
        write_axle(data, vehicle.front);
        write_axle(data, vehicle.rear);
        data.extend(vehicle.wheels.map(|id| id as f64));
        for brake in vehicle.brakes {
            write_brake(data, brake);
        }
        for bar in vehicle.bars {
            if let Some(bar) = bar {
                write_bar(data, bar);
            } else {
                data.extend([-1.; 6]);
            }
        }
        write_line(data, vehicle.line);
        data.extend(vehicle.driven.into_iter().map(|id| id as f64));
        // Keep the original one- or two-index tail on single-wheel vehicles.
        if vehicle.outer_wheels.iter().any(Option::is_some) {
            for pair in vehicle.outer_wheels {
                data.extend(pair.map_or([-1.; 2], |ids| ids.map(|id| id as f64)));
            }
        }
        debug_assert!(data.len() <= COMMON + extra);
        data.len()
    })
}

fn save_driveline(_: &mut Vec<f64>, line: ShaftDriveline) {
    save_ids(Some(line));
}

fn write_brake(data: &mut Vec<f64>, brake: WheelBrake) {
    match brake {
        WheelBrake::Hub(id) => data.extend([id as f64, -1., -1.]),
        WheelBrake::Shaft(b) => data.extend([b.shaft, b.clutch, b.coupling].map(|id| id as f64)),
    }
}

/// DATA contains total body count, wheelbase, chassis, length-prefixed
/// steering (rack, Pitman, rotary or rear chassis plus joint and actuator) and axle
/// records, four wheels, four brakes, two anti-roll bars
/// (six IDs per axle, -1 if absent), then driven axle indices.
/// Dual wheels append front and rear outer ID pairs (-1 for single wheels).
/// Use driveline_id for the matching driveline before the next installation.
#[no_mangle]
pub extern "C" fn wheeled_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
    omit_contact: u32,
) -> usize {
    let Some(spec) = parse(
        omit_contact,
        VehicleSpec::from_json,
        VehicleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        4,
        |world, train, couplings| {
            spec.install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        |data, id| data.push(id as f64),
        save_driveline,
    )
}

/// Shaft drive with brake triples (hub, -1, -1) or (shaft, clutch, coupling).
/// As for wheeled_add, retrieve the shaft IDs using driveline_id.
#[no_mangle]
pub extern "C" fn wheeled_with_brakes_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
    omit_contact: u32,
) -> usize {
    let Some(spec) = parse(
        omit_contact,
        ShaftVehicleSpec::from_json,
        ShaftVehicleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        4 * 3,
        |world, train, couplings| {
            spec.install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        write_brake,
        save_driveline,
    )
}

/// Same records as wheeled_add, with brake triples (hub, -1, -1) or
/// (shaft, clutch, coupling). The nine drive values precede the driven indices.
#[no_mangle]
pub extern "C" fn simple_vehicle_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fl: f64,
    fr: f64,
    rl: f64,
    rr: f64,
    omit_contact: u32,
) -> usize {
    let Some(spec) = parse(
        omit_contact,
        SimpleVehicleSpec::from_json,
        SimpleVehicleSpec::from_json_without_contact,
    ) else {
        return 0;
    };
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        4 * 3 + 9,
        |world, train, couplings| {
            spec.install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        write_brake,
        |data, line| {
            let (fraction, ratios, biases) = line.model.parameters();
            data.extend(line.axles.map(|id| id as f64));
            data.push(fraction);
            data.extend(ratios);
            data.extend(biases);
        },
    )
}

// Keep all drive parameters in the caller's handle so checkpoint restore
// needs no independent per-instance table of simple drivelines.
fn simple_drive(
    axles: [usize; 4],
    fraction: f64,
    ratios: [f64; 2],
    biases: [f64; 2],
) -> Option<SimpleDrive> {
    Some(SimpleDrive {
        axles,
        model: Driveline::new(fraction, ratios, biases)?,
    })
}

/// Return speed and (when loads changed) four spindle torques in DATA.
#[no_mangle]
pub extern "C" fn simple_drive_apply(
    fl: usize,
    fr: usize,
    rl: usize,
    rr: usize,
    fraction: f64,
    front_ratio: f64,
    rear_ratio: f64,
    front_bias: f64,
    rear_bias: f64,
    torque: f64,
) -> usize {
    let Some(line) = simple_drive(
        [fl, fr, rl, rr],
        fraction,
        [front_ratio, rear_ratio],
        [front_bias, rear_bias],
    ) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(5).is_err() {
            return 0;
        }
        let Some((speed, torques)) = TRAIN.with_borrow_mut(|train| line.apply(train, torque))
        else {
            return 0;
        };
        data.push(speed);
        if let Some(values) = torques {
            data.extend(values);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn simple_drive_release(
    fl: usize,
    fr: usize,
    rl: usize,
    rr: usize,
    fraction: f64,
    front_ratio: f64,
    rear_ratio: f64,
    front_bias: f64,
    rear_bias: f64,
) -> bool {
    let Some(line) = simple_drive(
        [fl, fr, rl, rr],
        fraction,
        [front_ratio, rear_ratio],
        [front_bias, rear_bias],
    ) else {
        return false;
    };
    TRAIN.with_borrow_mut(|train| line.release(train))
}
