//! Rigid chassis installation from Chrono vehicle JSON.
use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    chassis::{Chassis, ChassisSpec, ConnectorSpec},
    math::{Frame, Quat, Vec3},
    physics::System,
};
use std::collections::BTreeMap;

// An exact filename followed by its UTF-8 contents for each supplied asset.
pub(super) fn read_parts<'a>(
    mut fields: impl Iterator<Item = &'a str>,
) -> Option<BTreeMap<&'a str, &'a str>> {
    let mut parts = BTreeMap::new();
    while let Some(key) = fields.next() {
        let text = fields.next()?;
        if key.is_empty() || text.is_empty() || parts.insert(key, text).is_some() {
            return None;
        }
    }
    Some(parts)
}

fn frame_values(frame: Frame) -> [f64; 7] {
    let p = frame.position;
    let q = frame.rotation;
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

pub(super) fn write_chassis(data: &mut Vec<f64>, chassis: Chassis) {
    data.push(chassis.body as f64);
    data.extend(frame_values(chassis.reference));
    data.push(f64::from(chassis.driver.is_some()));
    data.extend(chassis.driver.map_or([0.; 7], frame_values));
    data.push(f64::from(chassis.front.is_some()));
    for point in [chassis.front.unwrap_or(Vec3::ZERO), chassis.rear] {
        data.extend([point.x, point.y, point.z]);
    }
}

fn install<const N: usize>(
    build: impl FnOnce(&mut System) -> Option<(Chassis, [f64; N])>,
) -> usize {
    let size = 23 + N;
    DATA.with_borrow_mut(|data| {
        // Reserve before installing so a failed allocation never leaves an unreported body.
        data.clear();
        if data.try_reserve_exact(size).is_err() {
            return 0;
        }
        let Some((chassis, extra)) = WORLD.with_borrow_mut(build) else {
            return 0;
        };
        write_chassis(data, chassis);
        data.extend(extra);
        debug_assert_eq!(data.len(), size);
        data.len()
    })
}

/// Mount the chassis reference frame at the requested world pose. Return
/// the body ID followed by body-local reference and driver frames and
/// front and rear connectors. Driver and front each have a presence flag.
#[no_mangle]
pub extern "C" fn chassis_add(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fixed: u32,
    omit_contact: u32,
) -> usize {
    add_chassis(
        Vec3::new(x, y, z),
        Quat::new(qw, qx, qy, qz),
        speed,
        fixed,
        omit_contact,
        false,
    )
}

/// Like chassis_add, with NUL-separated chassis JSON and filename/asset pairs.
#[no_mangle]
pub extern "C" fn chassis_add_with_parts(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    speed: f64,
    fixed: u32,
    omit_contact: u32,
) -> usize {
    add_chassis(
        Vec3::new(x, y, z),
        Quat::new(qw, qx, qy, qz),
        speed,
        fixed,
        omit_contact,
        true,
    )
}

fn add_chassis(
    position: Vec3,
    rotation: Quat,
    speed: f64,
    fixed: u32,
    omit_contact: u32,
    with_parts: bool,
) -> usize {
    if fixed > 1 || omit_contact > 1 {
        return 0;
    }
    let frame = Frame { position, rotation };
    let spec = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        if !with_parts {
            return ChassisSpec::from_json(text);
        }
        let mut fields = text.split('\0');
        let json = fields.next()?;
        let parts = read_parts(fields)?;
        if omit_contact == 1 {
            ChassisSpec::from_json(json)
        } else {
            ChassisSpec::from_json_with_parts(json, &parts)
        }
    });
    let Some(spec) = spec else {
        return 0;
    };
    install(|world| {
        let chassis = if omit_contact == 1 {
            spec.install_without_contact(world, frame, speed, fixed == 1)
        } else {
            spec.install(world, frame, speed, fixed == 1)
        }?;
        Some((chassis, []))
    })
}

/// INPUT contains rear chassis JSON followed by connector JSON, split at
/// rear_bytes. Parent reference and hitch are local to the parent body.
/// Append joint and actuator IDs to the chassis record, using -1 if passive.
#[no_mangle]
pub extern "C" fn rear_chassis_add(
    body: usize,
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    rx: f64,
    ry: f64,
    rz: f64,
    rear_bytes: usize,
) -> usize {
    let parent = Chassis {
        body,
        reference: Frame {
            position: Vec3::new(px, py, pz),
            rotation: Quat::new(qw, qx, qy, qz),
        },
        rear: Vec3::new(rx, ry, rz),
        driver: None,
        front: None,
    };
    let specs = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        let rear = ChassisSpec::from_json(text.get(..rear_bytes)?)?;
        let connector = ConnectorSpec::from_json(text.get(rear_bytes..)?)?;
        Some((rear, connector))
    });
    let Some((rear, connector)) = specs else {
        return 0;
    };
    install(|world| {
        let attached = rear.attach(world, &parent, connector)?;
        let actuator = attached.actuator.map_or(-1., |id| id as f64);
        Some((attached.chassis, [attached.joint as f64, actuator]))
    })
}
