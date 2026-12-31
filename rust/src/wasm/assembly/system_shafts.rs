//! The shafts of the instance's system (ChSystem::AddShaft and the other shaft items of ChAssembly), stepped with
//! its bodies by `step`. Vehicle and legacy train callers see these same IDs and reactions.
use super::{input_name, DATA, WORLD};
use crate::{coupled::Coupling, math::Vec3, shaft::Link, shaft::Shaft};

fn index(id: Option<usize>) -> i32 {
    id.and_then(|i| i32::try_from(i).ok()).unwrap_or(-1)
}

fn write(values: Vec<f64>) -> usize {
    let len = values.len();
    DATA.with(|data| data.replace(values));
    len
}

/// `ChSystem::AddShaft` with inertia (kg m²), angle (rad), speed (rad/s), applied torque (N m) and the fixed flag:
/// the index of the new shaft, or -1 for an invalid shaft or a full system.
#[no_mangle]
pub extern "C" fn system_shaft_add(
    inertia: f64,
    angle: f64,
    speed: f64,
    torque: f64,
    fixed: bool,
) -> i32 {
    let shaft = Shaft {
        inertia,
        angle,
        speed,
        torque,
        fixed,
    };
    index(WORLD.with_borrow_mut(|world| world.add_shaft(shaft)))
}

/// Write the inertia, angle, speed, applied torque and fixed flag (0 or 1) of shaft `id`; return 5, or 0 for a
/// missing or removed shaft.
#[no_mangle]
pub extern "C" fn system_shaft_read(id: usize) -> usize {
    match WORLD.with_borrow(|world| world.shaft(id).copied()) {
        Some(s) => write(vec![
            s.inertia,
            s.angle,
            s.speed,
            s.torque,
            f64::from(u8::from(s.fixed)),
        ]),
        None => 0,
    }
}

/// Replace the values of shaft `id`; false with the shaft unchanged for a missing shaft or an invalid value.
#[no_mangle]
pub extern "C" fn system_shaft_set(
    id: usize,
    inertia: f64,
    angle: f64,
    speed: f64,
    torque: f64,
    fixed: bool,
) -> bool {
    let shaft = Shaft {
        inertia,
        angle,
        speed,
        torque,
        fixed,
    };
    WORLD.with_borrow_mut(|world| world.set_shaft(id, shaft))
}

/// A ChShaftsGear of ratio `ratio` (speed b / speed a) between two shafts of the system: its index, or -1.
#[no_mangle]
pub extern "C" fn system_shaft_gear(a: usize, b: usize, ratio: f64) -> i32 {
    index(WORLD.with_borrow_mut(|world| world.add_shaft_link(Link::Gear { a, b, ratio })))
}

/// A ChShaftsTorsionSpring between two shafts of the system.
#[no_mangle]
pub extern "C" fn system_shaft_torsion_load(
    a: usize,
    b: usize,
    stiffness: f64,
    damping: f64,
) -> i32 {
    index(WORLD.with_borrow_mut(|world| {
        let link = Link::torsion_load(a, b, stiffness, damping, &world.shaft_train()?.shafts)?;
        world.add_shaft_link(link)
    }))
}

/// A ChShaftBodyRotation (kind 0, axis in body axes) or ChShaftBodyTranslation (kind 1, axis and point in body
/// coordinates, m) between a shaft and a body of the system: its index, or -1.
#[no_mangle]
pub extern "C" fn system_shaft_coupling(
    kind: u32,
    shaft: usize,
    body: usize,
    x: f64,
    y: f64,
    z: f64,
    u: f64,
    v: f64,
    w: f64,
) -> i32 {
    let axis = Vec3::new(x, y, z);
    let link = match kind {
        0 => Coupling::Rotation { shaft, body, axis },
        1 => Coupling::Translation {
            shaft,
            body,
            axis,
            point: Vec3::new(u, v, w),
        },
        _ => return -1,
    };
    index(WORLD.with_borrow_mut(|world| world.add_shaft_coupling(link)))
}

/// `ChSystem::RemoveShaft`; false for a missing shaft or one that a shaft item uses.
#[no_mangle]
pub extern "C" fn system_shaft_remove(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.remove_shaft(id))
}

/// `ChSystem::RemoveAllShafts` with the shaft links and shaft-to-body constraints: the number of shafts removed.
#[no_mangle]
pub extern "C" fn system_shafts_remove_all() -> usize {
    let count = WORLD.with_borrow_mut(|world| world.remove_all_shafts());
    super::super::wheeled_sync::forget();
    super::super::tracked_sync::forget();
    count
}

/// `ChSystem::GetShafts`: write the indices of all live shafts and return their number.
#[no_mangle]
pub extern "C" fn system_shaft_ids() -> usize {
    write(WORLD.with_borrow(|world| world.shaft_ids().into_iter().map(|i| i as f64).collect()))
}

/// `ChObj::SetName` of shaft `id` from the UTF-8 input bytes, at most 4096 of them.
#[no_mangle]
pub extern "C" fn system_shaft_set_name(id: usize) -> bool {
    input_name(|name| WORLD.with_borrow_mut(|world| world.set_shaft_name(id, name).then_some(())))
        .is_some()
}

/// `ChSystem::SearchShaft` with the name in the UTF-8 input bytes: the index of the shaft, or -1.
#[no_mangle]
pub extern "C" fn system_shaft_search() -> i32 {
    index(input_name(|name| {
        WORLD.with_borrow(|world| world.search_shaft(name))
    }))
}

/// `ChAssembly::ForceToRest`: every body and every shaft of the system at rest at the same pose.
#[no_mangle]
pub extern "C" fn system_force_to_rest() {
    WORLD.with_borrow_mut(|world| world.force_to_rest_all());
}
