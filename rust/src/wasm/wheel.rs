//! Wheel and optional Fiala tire assembly for a rigid spindle.
use super::{
    driving::{add_grid, sample_terrain},
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    math::{Frame, Quat, Vec3},
    terrain::Terrain,
    wheel::{FialaTire, WheelSpec},
};
use std::cell::RefCell;

thread_local! {
    static WHEEL: RefCell<Option<WheelSpec>> = const { RefCell::new(None) };
}

fn parse_input<T>(parse: fn(&str) -> Option<T>) -> Option<T> {
    let bytes = INPUT.take();
    parse(std::str::from_utf8(&bytes).ok()?)
}

/// Replace any earlier pending wheel, including on invalid input.
#[no_mangle]
pub extern "C" fn wheel_stage() -> bool {
    let wheel = parse_input(WheelSpec::from_json);
    let valid = wheel.is_some();
    WHEEL.set(wheel);
    valid
}

/// Consume the pending wheel once. A tire requires a second JSON buffer.
#[no_mangle]
pub extern "C" fn wheel_add(spindle: usize, offset: f64, has_tire: u32) -> i32 {
    let Some(spec) = WHEEL.take() else {
        return -1;
    };
    let tire = match has_tire {
        0 => None,
        1 => {
            let Some(tire) = parse_input(FialaTire::from_json) else {
                return -1;
            };
            Some(tire)
        }
        _ => return -1,
    };
    WORLD.with_borrow_mut(|world| {
        world
            .add_wheel(spindle, spec, offset, tire)
            .and_then(|id| i32::try_from(id).ok())
            .unwrap_or(-1)
    })
}

#[no_mangle]
pub extern "C" fn wheel_road(
    id: usize,
    px: f64,
    py: f64,
    pz: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    friction: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world.set_wheel_road(id, Vec3::new(px, py, pz), Vec3::new(nx, ny, nz), friction)
    })
}

#[no_mangle]
pub extern "C" fn wheel_use_terrain(id: usize) -> bool {
    WORLD.with_borrow_mut(|world| world.use_wheel_terrain(id))
}

/// Replace the entire shared terrain, including any existing patches.
#[no_mangle]
pub extern "C" fn wheel_terrain_flat(height: f64, mu: f64) -> bool {
    let Some(terrain) = Terrain::flat(height, mu) else {
        return false;
    };
    WORLD.with_borrow_mut(|world| *world.wheel_terrain_mut() = terrain);
    true
}

#[no_mangle]
pub extern "C" fn wheel_terrain_plane(
    px: f64,
    py: f64,
    pz: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    mu: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        world
            .wheel_terrain_mut()
            .add_plane(Vec3::new(px, py, pz), Vec3::new(nx, ny, nz), mu)
            .is_some()
    })
}

#[no_mangle]
pub extern "C" fn wheel_terrain_patch(
    x: f64,
    y: f64,
    z: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    length: f64,
    width: f64,
    mu: f64,
) -> bool {
    // Terrain validates the quaternion before normalizing it.
    let frame = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(qw, qx, qy, qz),
    };
    WORLD.with_borrow_mut(|world| {
        world
            .wheel_terrain_mut()
            .add_patch(frame, length, width, mu)
            .is_some()
    })
}

#[no_mangle]
pub extern "C" fn wheel_terrain_grid(
    x: f64,
    y: f64,
    z: f64,
    length: f64,
    width: f64,
    cols: usize,
    mu: f64,
) -> bool {
    WORLD.with_borrow_mut(|world| {
        add_grid(
            world.wheel_terrain_mut(),
            Vec3::new(x, y, z),
            length,
            width,
            cols,
            mu,
        )
    })
}

#[no_mangle]
pub extern "C" fn wheel_terrain_sample(x: f64, y: f64) -> usize {
    WORLD.with_borrow(|world| sample_terrain(world.wheel_terrain(), x, y))
}

/// Pack position, WXYZ rotation, linear and angular velocity, spin, depth,
/// force and moment. Return the number of doubles, or zero on failure.
#[no_mangle]
pub extern "C" fn wheel_state(id: usize) -> usize {
    WORLD.with_borrow(|world| {
        let Some(state) = world.wheel_state(id) else {
            return 0;
        };
        let p = state.position;
        let q = state.orientation;
        let v = state.velocity;
        let w = state.angular_velocity;
        let f = state.force;
        let m = state.moment;
        let values = [
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            v.x,
            v.y,
            v.z,
            w.x,
            w.y,
            w.z,
            state.omega,
            state.depth,
            f.x,
            f.y,
            f.z,
            m.x,
            m.y,
            m.z,
        ];
        DATA.with_borrow_mut(|data| {
            data.clear();
            if data.try_reserve_exact(values.len()).is_err() {
                return 0;
            }
            data.extend(values);
            data.len()
        })
    })
}
