//! Install a reduced HMMWV in the coupled rigid-body and shaft system.
use super::{axle::write_reduced, coupled::COUPLINGS, geometry::DATA, shafts::TRAIN, WORLD};
use crate::{
    hmmwv::HmmwvReduced,
    math::{Frame, Quat, Vec3},
};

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
    const SIZE: usize = 4 + 2 * 23 + 4 + 4 + 13 + 8;
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    DATA.with_borrow_mut(|data| {
        // Allocate before installation so every installed component can be reported.
        data.clear();
        if data.try_reserve_exact(SIZE).is_err() {
            return 0;
        }
        let vehicle = WORLD.with_borrow_mut(|world| {
            TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    HmmwvReduced::install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
                })
            })
        });
        let Some(vehicle) = vehicle else {
            return 0;
        };
        let rack = vehicle.rack;
        data.extend([vehicle.chassis, rack.link, rack.guide, rack.actuator].map(|id| id as f64));
        write_reduced(data, vehicle.front);
        write_reduced(data, vehicle.rear);
        data.extend(vehicle.wheels.map(|id| id as f64));
        data.extend(vehicle.brakes.map(|id| id as f64));

        let line = vehicle.line;
        data.push(line.drive as f64);
        data.extend(line.branches.map(|id| id as f64));
        data.extend(line.carriers.map(|id| id as f64));
        data.extend(line.differentials.map(|id| id as f64));
        data.extend(line.locks.map(|id| id as f64));
        data.extend(line.gears.map(|id| id as f64));

        let power = vehicle.power;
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
        debug_assert_eq!(data.len(), SIZE);
        data.len()
    })
}
