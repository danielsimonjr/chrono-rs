//! Install complete HMMWVs in the coupled rigid-body and shaft system.
use super::{
    axle::write_reduced,
    coupled::COUPLINGS,
    double::{write_double, DOUBLE_SIZE},
    geometry::DATA,
    shafts::TRAIN,
    WORLD,
};
use crate::{
    coupled::Couplings,
    driveline::Driveline4WD,
    hmmwv::{HmmwvFull, HmmwvReduced},
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::ShaftPowertrain,
    shaft::checkpoint::Train,
};

const SHARED: usize = 4 + 4 + 13 + 8;

fn install<T>(
    size: usize,
    build: impl FnOnce(&mut System, &mut Train, &mut Couplings) -> Option<T>,
    write: impl FnOnce(&mut Vec<f64>, T),
) -> usize {
    DATA.with_borrow_mut(|data| {
        // Allocate before installation so every installed component can be reported.
        data.clear();
        if data.try_reserve_exact(size).is_err() {
            return 0;
        }
        let vehicle = WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| build(world, train, couplings))
            })
        });
        let Some(vehicle) = vehicle else {
            return 0;
        };
        write(data, vehicle);
        debug_assert_eq!(data.len(), size);
        data.len()
    })
}

fn write_shared(
    data: &mut Vec<f64>,
    wheels: [usize; 4],
    brakes: [usize; 4],
    line: Driveline4WD,
    power: ShaftPowertrain,
) {
    data.extend(wheels.map(|id| id as f64));
    data.extend(brakes.map(|id| id as f64));

    data.push(line.drive as f64);
    data.extend(line.branches.map(|id| id as f64));
    data.extend(line.carriers.map(|id| id as f64));
    data.extend(line.differentials.map(|id| id as f64));
    data.extend(line.locks.map(|id| id as f64));
    data.extend(line.gears.map(|id| id as f64));

    data.extend([
        power.motor as f64,
        power.block as f64,
        power.input as f64,
        power.engine as f64,
        power.converter.map_or(-1., |id| id as f64),
        power.transmission as f64,
        power.clutch.map_or(-1., |id| id as f64),
        power.coupling as f64,
    ]);
}

/// Wheel spins are ordered front left, front right, rear left, rear right.
/// Return 79 values in DATA or zero on failure. Missing component IDs use -1.
#[no_mangle]
pub extern "C" fn hmmwv_reduced_add(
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
) -> usize {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        4 + 2 * 23 + SHARED,
        |world, train, couplings| {
            HmmwvReduced::install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        |data, vehicle| {
            let rack = vehicle.rack;
            data.extend(
                [vehicle.chassis, rack.link, rack.guide, rack.actuator].map(|id| id as f64),
            );
            write_reduced(data, vehicle.front);
            write_reduced(data, vehicle.rear);
            write_shared(
                data,
                vehicle.wheels,
                vehicle.brakes,
                vehicle.line,
                vehicle.power,
            );
        },
    )
}

/// Wheel spins are ordered front left, front right, rear left, rear right.
/// Return 122 values in DATA or zero on failure. Missing component IDs use -1.
#[no_mangle]
pub extern "C" fn hmmwv_full_add(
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
) -> usize {
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    install(
        7 + 2 * DOUBLE_SIZE + SHARED,
        |world, train, couplings| {
            HmmwvFull::install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
        },
        |data, vehicle| {
            let pitman = vehicle.pitman;
            data.push(vehicle.chassis as f64);
            data.extend(
                [
                    pitman.link,
                    pitman.arm,
                    pitman.hinge,
                    pitman.actuator,
                    pitman.universal,
                    pitman.idler,
                ]
                .map(|id| id as f64),
            );
            write_double(data, vehicle.front);
            write_double(data, vehicle.rear);
            write_shared(
                data,
                vehicle.wheels,
                vehicle.brakes,
                vehicle.line,
                vehicle.power,
            );
        },
    )
}
