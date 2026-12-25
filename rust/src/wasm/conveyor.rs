//! ChConveyor of the world: a fixed truss body and a fixed plate body that carries the belt velocity. The
//! conveyors live with the Wasm instance; one whose bodies are no longer those of the world refuses every call.
//! Parameters and results pass through the values buffer of `mesh_values` and `output_buffer`.
use std::cell::RefCell;

use super::{geometry::DATA, WORLD};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{Conveyor, Material, SmcMaterial, System};

/// Largest number of conveyors of one instance.
const MAX_CONVEYORS: usize = 64;

thread_local! {
    static CONVEYORS: RefCell<Vec<Conveyor>> = const { RefCell::new(Vec::new()) };
}

/// `ChConveyor(xlength, ythick, zwidth)` with a fixed truss, in m. Returns the conveyor index, or -1.
#[no_mangle]
pub extern "C" fn conveyor_new(length: f64, thickness: f64, width: f64) -> i32 {
    if CONVEYORS.with_borrow(Vec::len) >= MAX_CONVEYORS {
        return -1;
    }
    let Some(conveyor) = WORLD.with_borrow_mut(|w| Conveyor::new(w, length, thickness, width).ok())
    else {
        return -1;
    };
    CONVEYORS.with_borrow_mut(|c| {
        c.push(conveyor);
        c.len() as i32 - 1
    })
}

/// The copy constructor and Clone of ChConveyor: a conveyor of new bodies with the size, pose, speed and surface of this
/// one. Returns the index of the copy, or -1.
#[no_mangle]
pub extern "C" fn conveyor_copy(id: usize) -> i32 {
    if CONVEYORS.with_borrow(Vec::len) >= MAX_CONVEYORS {
        return -1;
    }
    let Some(copy) = with_conveyor(id, |c, w| c.duplicate(w).ok()) else {
        return -1;
    };
    CONVEYORS.with_borrow_mut(|c| {
        c.push(copy);
        c.len() as i32 - 1
    })
}

pub(super) fn with_conveyor<T>(
    id: usize,
    f: impl FnOnce(&mut Conveyor, &mut System) -> Option<T>,
) -> Option<T> {
    CONVEYORS.with_borrow_mut(|c| WORLD.with_borrow_mut(|w| f(c.get_mut(id)?, w)))
}

/// Change one setting: 0 SetConveyorSpeed (m/s), 1 SetFixed (only 1 is accepted), 2 SetCoordsys with x, y, z, qw,
/// qx, qy, qz of the values buffer, 3 SetPos with x, y, z, 4 SetRot with qw, qx, qy, qz, 5 SetMaterialSurface with
/// friction, kn, kt, gn, gt. Returns 0, or -1 with no change.
#[no_mangle]
pub extern "C" fn conveyor_set(id: usize, op: u32, value: f64) -> i32 {
    let d = DATA.with_borrow(Clone::clone);
    with_conveyor(id, |c, w| match op {
        0 => c.set_conveyor_speed(w, value).ok(),
        1 => c.set_fixed(w, value == 1.).ok(),
        2 => {
            let [x, y, z, qw, qx, qy, qz] = <[f64; 7]>::try_from(&d[..]).ok()?;
            let pose = Frame {
                position: Vec3::new(x, y, z),
                rotation: Quat::new(qw, qx, qy, qz),
            };
            c.set_coordsys(w, pose).ok()
        }
        3 => {
            let [x, y, z] = <[f64; 3]>::try_from(&d[..]).ok()?;
            c.set_pos(w, Vec3::new(x, y, z)).ok()
        }
        4 => {
            let [qw, qx, qy, qz] = <[f64; 4]>::try_from(&d[..]).ok()?;
            c.set_rot(w, Quat::new(qw, qx, qy, qz)).ok()
        }
        5 => {
            let [friction, kn, kt, gn, gt] = <[f64; 5]>::try_from(&d[..]).ok()?;
            let material = Material {
                friction: Some(friction),
                ..Material::default()
            };
            let smc = SmcMaterial {
                kn,
                kt,
                gn,
                gt,
                ..SmcMaterial::default()
            };
            c.set_material_surface(w, material, smc).ok()
        }
        6 => {
            let on = match value {
                0. => false,
                1. => true,
                _ => return None,
            };
            c.set_compiled_quirks(w, on).ok()
        }
        _ => None,
    })
    .map_or(-1, |()| 0)
}

/// Write the state of a conveyor to the values buffer and return its length (23), or -1: speed, fixed, coordinates
/// at position and velocity level, bilateral constraints, collision, truss and plate body indices, position (3),
/// rotation (4), friction (NaN for the default), kn, kt, gn, gt and the plate velocity (3).
#[no_mangle]
pub extern "C" fn conveyor_state(id: usize) -> i32 {
    let Some(out) = with_conveyor(id, |c, w| {
        let frame = c.coordsys(w)?;
        let (material, smc) = c.material_surface(w)?;
        let belt = w.body(c.plate())?.velocity;
        let (p, q) = (frame.position, frame.rotation);
        let mut out = vec![c.conveyor_speed(), f64::from(u8::from(c.is_fixed()))];
        out.extend(
            [
                c.num_coords_pos_level(),
                c.num_coords_vel_level(),
                c.num_constraints_bilateral(),
            ]
            .map(|n| n as f64),
        );
        out.push(f64::from(u8::from(c.is_collision_enabled())));
        out.extend([
            c.truss() as f64,
            c.plate() as f64,
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
        ]);
        out.extend([
            material.friction.unwrap_or(f64::NAN),
            smc.kn,
            smc.kt,
            smc.gn,
            smc.gt,
            belt.x,
            belt.y,
            belt.z,
            f64::from(u8::from(c.compiled_quirks())),
        ]);
        Some(out)
    }) else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.with(|d| d.replace(out));
    n
}
