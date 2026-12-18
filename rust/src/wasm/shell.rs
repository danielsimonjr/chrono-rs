use crate::{
    math::Vec3,
    shell::{Mesh, Ply},
    shell_material::Material,
};
use std::cell::RefCell;

thread_local! {
    static PLIES:RefCell<Vec<Ply>>=const { RefCell::new(Vec::new()) };
    static MESH: RefCell<Mesh> = RefCell::new(Mesh::new(Vec3::ZERO));
}

#[no_mangle]
pub extern "C" fn shell_init(x: f64, y: f64, z: f64) -> bool {
    let g = Vec3::new(x, y, z);
    if !g.is_finite() {
        return false;
    }
    MESH.with(|m| m.replace(Mesh::new(g)));
    true
}
#[no_mangle]
pub extern "C" fn shell_node(x: f64, y: f64, z: f64, fixed: bool) -> i32 {
    MESH.with_borrow_mut(|m| {
        m.add_node(Vec3::new(x, y, z), fixed)
            .map_or(-1, |i| i as i32)
    })
}

#[no_mangle]
pub extern "C" fn shell_ply(
    first: bool,
    rho: f64,
    h: f64,
    angle: f64,
    orthotropic: bool,
    ex: f64,
    ey: f64,
    nu: f64,
    g: f64,
) -> bool {
    let material = if orthotropic {
        Material::orthotropic(ex, ey, nu, g)
    } else {
        Material::isotropic(ex, nu)
    };
    let Ok(material) = material else { return false };
    PLIES.with_borrow_mut(|plies| {
        if first {
            plies.clear()
        }
        plies.push(Ply {
            material,
            density: rho,
            thickness: h,
            angle,
        });
    });
    true
}
#[no_mangle]
pub extern "C" fn shell_triangle(a: usize, b: usize, c: usize) -> i32 {
    PLIES.with_borrow(|plies| {
        MESH.with_borrow_mut(|m| m.add_laminate([a, b, c], plies).map_or(-1, |i| i as i32))
    })
}
#[no_mangle]
pub extern "C" fn shell_load(i: usize, x: f64, y: f64, z: f64) -> bool {
    MESH.with_borrow_mut(|m| m.set_load(i, Vec3::new(x, y, z)).is_ok())
}
#[no_mangle]
pub extern "C" fn shell_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|m| m.step(dt).is_ok())
}
#[no_mangle]
pub extern "C" fn shell_time() -> f64 {
    MESH.with_borrow(Mesh::time)
}
#[no_mangle]
pub extern "C" fn shell_read_node(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Some(n) = m.node(i) else { return f64::NAN };
        let (p, v) = (n.position, n.velocity);
        [p.x, p.y, p.z, v.x, v.y, v.z, n.mass]
            .get(j)
            .copied()
            .unwrap_or(f64::NAN)
    })
}
#[no_mangle]
pub extern "C" fn shell_read_triangle(i: usize, j: usize) -> f64 {
    MESH.with_borrow(|m| {
        let Ok(t) = m.triangle_state(i) else {
            return f64::NAN;
        };
        let (n, e, k, f, b) = (t.normal, t.strain, t.curvature, t.force, t.moment);
        [
            t.area, n.x, n.y, n.z, e.x, e.y, e.z, k.x, k.y, k.z, f.x, f.y, f.z, b.x, b.y, b.z,
        ]
        .get(j)
        .copied()
        .unwrap_or(f64::NAN)
    })
}
