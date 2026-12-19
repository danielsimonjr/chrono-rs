use crate::{math::Vec3, thermal::ThermalMesh};
use std::cell::RefCell;

thread_local! {
    static HEAT: RefCell<ThermalMesh> = RefCell::new(ThermalMesh::default());
}

#[no_mangle]
pub extern "C" fn heat_node(x: f64, y: f64, z: f64, t: f64, fixed: bool) -> i32 {
    HEAT.with_borrow_mut(|m| {
        m.add_node(Vec3::new(x, y, z), t, fixed)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn heat_tetra(
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    k: f64,
    rho: f64,
    cp: f64,
) -> i32 {
    HEAT.with_borrow_mut(|m| {
        m.add_tetra([a, b, c, d], k, rho, cp)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn heat_power(id: usize, power: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.set_power(id, power).is_ok())
}

#[no_mangle]
pub extern "C" fn heat_steady() -> bool {
    HEAT.with_borrow_mut(|m| m.solve_steady().is_ok())
}

#[no_mangle]
pub extern "C" fn heat_step(dt: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.step(dt).is_ok())
}

#[no_mangle]
pub extern "C" fn temperature(id: usize) -> f64 {
    HEAT.with_borrow(|m| m.temperature(id).unwrap_or(f64::NAN))
}

#[no_mangle]
pub extern "C" fn heat_flux(id: usize, i: usize) -> f64 {
    HEAT.with_borrow(|m| {
        m.heat_flux(id)
            .and_then(|v| [v.x, v.y, v.z].get(i).copied())
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn heat_step_direct(dt: f64) -> bool {
    HEAT.with_borrow_mut(|m| m.step_direct(dt).is_ok())
}
