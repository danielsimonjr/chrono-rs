//! Mesh and rigid body worlds have separate clocks and lifetimes.
use crate::{fea::Mesh, math::Vec3};
use std::cell::RefCell;

thread_local! {
    pub(super) static MESH: RefCell<Mesh> = RefCell::new(Mesh::new(Vec3::ZERO));
}

#[no_mangle]
pub extern "C" fn mesh_reset(x: f64, y: f64, z: f64) -> bool {
    let g = Vec3::new(x, y, z);
    if !g.is_finite() {
        return false;
    }
    MESH.with(|m| m.replace(Mesh::new(g)));
    true
}

#[no_mangle]
pub extern "C" fn mesh_node(x: f64, y: f64, z: f64, fixed: bool) -> i32 {
    MESH.with_borrow_mut(|m| {
        m.add_node(Vec3::new(x, y, z), fixed)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_bar(
    a: usize,
    b: usize,
    area: f64,
    density: f64,
    young: f64,
    damping: f64,
) -> i32 {
    MESH.with_borrow_mut(|m| {
        m.add_bar(a, b, area, density, young, damping)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_load(i: usize, x: f64, y: f64, z: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_load(i, Vec3::new(x, y, z)).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_time() -> f64 {
    MESH.with_borrow(Mesh::time)
}

#[no_mangle]
pub extern "C" fn mesh_step(dt: f64, implicit: bool) -> bool {
    MESH.with_borrow_mut(|m| {
        if implicit {
            m.step_implicit(dt).is_ok()
        } else {
            m.step(dt).is_ok()
        }
    })
}

#[no_mangle]
pub extern "C" fn mesh_step_explicit(dt: f64, method: u32) -> bool {
    use crate::fea::ExplicitMethod;
    let method = match method {
        0 => ExplicitMethod::Euler,
        1 => ExplicitMethod::Heun,
        2 => ExplicitMethod::RungeKutta,
        _ => return false,
    };
    MESH.with_borrow_mut(|m| m.step_with(dt, method).is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_static() -> bool {
    MESH.with_borrow_mut(|m| m.solve_static().is_ok())
}

#[no_mangle]
pub extern "C" fn mesh_read_node(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Some(n) = m.node(i) else { return f64::NAN };
        let (p, v) = (n.position, n.velocity);
        [p.x, p.y, p.z, v.x, v.y, v.z, n.mass]
            .get(j)
            .copied()
            .unwrap_or(f64::NAN)
    })
}

pub(super) fn bar_values(b: crate::fea::BarState) -> [f64; 6] {
    [b.length, b.rest_length, b.force, b.strain, b.stress, b.mass]
}

#[no_mangle]
pub extern "C" fn mesh_read_bar(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Ok(b) = m.bar_state(i) else {
            return f64::NAN;
        };
        bar_values(b).get(j).copied().unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn mesh_tetra(
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    density: f64,
    young: f64,
    poisson: f64,
) -> i32 {
    MESH.with_borrow_mut(|m| {
        m.add_tetra([a, b, c, d], density, young, poisson)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn mesh_stress(id: usize, i: usize) -> f64 {
    MESH.with_borrow(|m| {
        m.tetra_stress(id)
            .ok()
            .and_then(|s| s.get(i).copied())
            .unwrap_or(f64::NAN)
    })
}
