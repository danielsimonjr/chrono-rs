//! Standalone link initialization, geometry and edits.
mod archive;
use super::DATA;
use crate::{joints::Mode, math::Vec3, wasm::WORLD};

const MODES: [Mode; 3] = [Mode::Rod, Mode::MaxDistance, Mode::MinDistance];

pub(super) fn mode_id(mode: Mode) -> f64 {
    match mode {
        Mode::Rod => 0.,
        Mode::MaxDistance => 1.,
        Mode::MinDistance => 2.,
    }
}

#[no_mangle]
pub extern "C" fn system_distance_add(
    a: usize,
    b: usize,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    relative: bool,
    automatic: bool,
    length: f64,
    mode: usize,
) -> i32 {
    let Some(&mode) = MODES.get(mode) else {
        return -1;
    };
    WORLD.with_borrow_mut(|world| {
        if world.joints.len() > i32::MAX as usize {
            return -1;
        }
        world
            .add_distance_link(
                [a, b],
                [Vec3::new(ax, ay, az), Vec3::new(bx, by, bz)],
                relative,
                (!automatic).then_some(length),
                mode,
            )
            .map_or(-1, |id| id as i32)
    })
}

#[no_mangle]
pub extern "C" fn system_distance_clone(id: usize) -> i32 {
    WORLD.with_borrow_mut(|world| {
        if world.joints.len() > i32::MAX as usize {
            return -1;
        }
        world
            .clone_distance_link(id)
            .map_or(-1, |new_id| new_id as i32)
    })
}

#[no_mangle]
pub extern "C" fn system_distance_endpoint(
    id: usize,
    end: usize,
    x: f64,
    y: f64,
    z: f64,
    relative: bool,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world
            .set_distance_endpoint(id, end, Vec3::new(x, y, z), relative)
            .is_ok()
    })
}

#[no_mangle]
pub extern "C" fn system_distance_length(id: usize, length: f64) -> bool {
    WORLD.with_borrow_mut(|world| world.set_imposed_distance(id, length).is_ok())
}

#[no_mangle]
pub extern "C" fn system_distance_mode(id: usize, mode: usize) -> bool {
    let Some(&mode) = MODES.get(mode) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| world.set_distance_mode(id, mode).is_ok())
}

#[no_mangle]
pub extern "C" fn system_distance_link(id: usize) -> usize {
    let Ok(link) = WORLD.with_borrow(|world| world.distance_link(id)) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            link.bodies[0] as f64,
            link.bodies[1] as f64,
            mode_id(link.mode),
            link.bilateral_count() as f64,
            link.unilateral_count() as f64,
            link.imposed_distance,
            link.current_distance,
            link.gap,
        ]);
        for p in link.absolute {
            out.extend([p.x, p.y, p.z]);
        }
        for frame in link.frames {
            let p = frame.position;
            let q = frame.rotation;
            out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        out.len()
    })
}
