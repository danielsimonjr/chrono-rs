//! Build particle and boundary distributions directly in Wasm.
use super::{
    fluid::{COUPLING, FLUID},
    WORLD,
};
use crate::{
    bce,
    math::Vec3,
    sampling::{self, Axis, Volume},
};

#[no_mangle]
pub extern "C" fn attach_shape(
    id: usize,
    kind: u32,
    x: f64,
    y: f64,
    z: f64,
    spacing: f64,
    layers: usize,
    exterior: bool,
    polar: bool,
    fx: i32,
    fy: i32,
    fz: i32,
) -> i32 {
    let size = Vec3::new(x, y, z);
    let points = match kind {
        0 => bce::plate(x, y, spacing, layers),
        1 => bce::box_container(size, [fx, fy, fz], spacing, layers),
        2 => bce::box_shell(size, spacing, layers, exterior),
        3 => bce::sphere(x, spacing, layers, exterior, polar),
        _ => None,
    };
    let Some(points) = points else { return -1 };
    WORLD.with_borrow(|s| {
        COUPLING.with_borrow_mut(|c| {
            c.attach(s, id, &points)
                .map_or(-1, |()| points.len() as i32)
        })
    })
}

#[no_mangle]
pub extern "C" fn seed_fluid(
    kind: u32,
    pattern: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    x: f64,
    y: f64,
    z: f64,
    spacing: f64,
    seed: u32,
    vx: f64,
    vy: f64,
    vz: f64,
    density: f64,
) -> i32 {
    let center = Vec3::new(cx, cy, cz);
    let volume = match kind {
        0 => Volume::Box(Vec3::new(x, y, z) * 0.5),
        1 => Volume::Sphere(x),
        2 => Volume::Cylinder {
            axis: Axis::Z,
            radius: x,
            half_height: z * 0.5,
        },
        _ => return -1,
    };
    let points = match pattern {
        0 => sampling::grid(center, volume, Vec3::new(spacing, spacing, spacing)),
        1 => sampling::hcp(center, volume, spacing),
        2 => sampling::poisson(center, volume, spacing, seed as u64),
        _ => None,
    };
    let Some(points) = points else { return -1 };
    let v = Vec3::new(vx, vy, vz);
    FLUID.with_borrow_mut(|f| {
        let Some(f) = f else { return -1 };
        if !points.iter().all(|p| p.is_finite())
            || points.len() > crate::fluid::MAX_PARTICLES - f.particles().len()
        {
            return -1;
        }
        // All particles have identical velocity and density and the cloud
        // fits the particle limit, so validation cannot fail part way.
        for p in &points {
            if f.add_particle(*p, v, density).is_none() {
                return -1;
            }
        }
        points.len() as i32
    })
}
