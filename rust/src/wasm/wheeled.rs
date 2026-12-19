//! Assemble a wheeled vehicle from a manifest and an in-memory part catalog.
use super::{
    antiroll::write_bar,
    axle::{write_reduced, write_rigid},
    chassis::write_chassis,
    coupled::COUPLINGS,
    double::write_double,
    driveline::save_ids,
    geometry::{DATA, INPUT},
    semi::write_semi,
    shafts::TRAIN,
    steering::{pitman_ids, rack_ids},
    three::write_three,
    WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    wheel::FialaTire,
    wheeled::{Axle, Steering, VehicleSpec},
};
use std::collections::BTreeMap;

// NUL-separated UTF-8 fields: manifest, optional tire, then filename/JSON pairs.
fn parse(bytes: &[u8], omit_contact: bool) -> Option<VehicleSpec> {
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
    let mut spec = if omit_contact {
        VehicleSpec::from_json_without_contact(manifest, &parts)
    } else {
        VehicleSpec::from_json(manifest, &parts)
    }?;
    if !tire.is_empty() {
        spec.tire = Some(FialaTire::from_json(tire)?);
    }
    Some(spec)
}

// Prefix the existing handle records with their lengths for variant decoding.
fn write_axle(data: &mut Vec<f64>, axle: Axle) {
    let start = data.len();
    data.push(0.);
    match axle {
        Axle::Double(axle) => write_double(data, *axle),
        Axle::Reduced(axle) => write_reduced(data, *axle),
        Axle::Rigid(axle) => write_rigid(data, axle),
        Axle::Semi(axle) => write_semi(data, *axle),
        Axle::Three(axle) => write_three(data, *axle),
    }
    data[start] = (data.len() - start - 1) as f64;
}

fn write_steering(data: &mut Vec<f64>, ids: &[usize]) {
    data.push(ids.len() as f64);
    data.extend(ids.iter().map(|&id| id as f64));
}

/// DATA contains total body count, wheelbase, chassis, length-prefixed
/// steering and axle records, four wheels, four brakes, two anti-roll bars
/// (six IDs per axle, -1 if absent), then driven axle indices.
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
    const MAX_SIZE: usize = 2 + 23 + (1 + 6) + 2 * (1 + 39) + 4 + 4 + 2 * 6 + 2;
    if omit_contact > 1 {
        return 0;
    }
    let Some(spec) = INPUT.with_borrow(|bytes| parse(bytes, omit_contact == 1)) else {
        return 0;
    };
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    DATA.with_borrow_mut(|data| {
        // Reserve the largest record before the world can be changed.
        data.clear();
        if data.try_reserve_exact(MAX_SIZE).is_err() {
            return 0;
        }
        let result = WORLD.with_borrow_mut(|world| {
            let vehicle = TRAIN.with_borrow_mut(|train| {
                COUPLINGS.with_borrow_mut(|couplings| {
                    spec.install(world, train, couplings, frame, speed, [fl, fr, rl, rr])
                })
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
        }
        write_axle(data, vehicle.front);
        write_axle(data, vehicle.rear);
        data.extend(vehicle.wheels.map(|id| id as f64));
        data.extend(vehicle.brakes.map(|id| id as f64));
        for bar in vehicle.bars {
            if let Some(bar) = bar {
                write_bar(data, bar);
            } else {
                data.extend([-1.; 6]);
            }
        }
        data.extend(vehicle.driven.into_iter().map(|id| id as f64));
        save_ids(Some(vehicle.line));
        debug_assert!(data.len() <= MAX_SIZE);
        data.len()
    })
}
