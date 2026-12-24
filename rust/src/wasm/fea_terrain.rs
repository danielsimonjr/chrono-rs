//! FEATerrain (FEATerrain.h): one soil box of ANCF bricks per module
//! instance. Results go to the shared output buffer.
use super::geometry::DATA;
use crate::math::Vec3;
use crate::terrain::{FeaSoil, FeaTerrain};
use std::cell::RefCell;

thread_local! {
    static FEA: RefCell<FeaTerrain> = RefCell::new(FeaTerrain::new());
}

fn output(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

/// A fresh FEATerrain: default soil, no mesh.
#[no_mangle]
pub extern "C" fn fea_terrain_new() {
    FEA.set(FeaTerrain::new());
}

/// SetSoilParametersFEA(rho, E, nu, yield, hardening, friction, dilatancy).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn fea_terrain_set_soil(
    density: f64,
    young: f64,
    poisson: f64,
    yield_stress: f64,
    hardening_slope: f64,
    friction_angle: f64,
    dilatancy_angle: f64,
) -> bool {
    let soil = FeaSoil {
        density,
        young,
        poisson,
        yield_stress,
        hardening_slope,
        friction_angle,
        dilatancy_angle,
    };
    FEA.with_borrow_mut(|t| t.set_soil(soil))
}

/// The seven soil parameters, then the plasticity and compiled-quirk flags.
#[no_mangle]
pub extern "C" fn fea_terrain_settings() -> usize {
    let (s, plastic, quirks) = FEA.with_borrow(|t| (t.soil(), t.plasticity(), t.compiled_quirks()));
    output([
        s.density,
        s.young,
        s.poisson,
        s.yield_stress,
        s.hardening_slope,
        s.friction_angle,
        s.dilatancy_angle,
        f64::from(u8::from(plastic)),
        f64::from(u8::from(quirks)),
    ])
}

#[no_mangle]
pub extern "C" fn fea_terrain_options(plasticity: bool, compiled_quirks: bool) {
    FEA.with_borrow_mut(|t| {
        t.set_plasticity(plasticity);
        t.set_compiled_quirks(compiled_quirks);
    });
}

/// Initialize(start, size, divisions) under gravity (gz along Z); returns
/// the number of nodes (corners, then one curvature node per element), 0
/// when refused.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn fea_terrain_initialize(
    sx: f64,
    sy: f64,
    sz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
    nx: u32,
    ny: u32,
    nz: u32,
    gz: f64,
) -> u32 {
    FEA.with_borrow_mut(|t| {
        let ok = t.initialize(
            Vec3::new(sx, sy, sz),
            Vec3::new(lx, ly, lz),
            [nx as usize, ny as usize, nz as usize],
            [0., 0., gz],
        );
        if ok {
            t.mesh().map_or(0, |m| m.node_count() as u32)
        } else {
            0
        }
    })
}

/// GetHeight, GetPoint, GetNormal and GetCoefficientFriction: 8 values.
#[no_mangle]
pub extern "C" fn fea_terrain_query(x: f64, y: f64, z: f64) -> usize {
    let loc = Vec3::new(x, y, z);
    let v = FEA.with_borrow(|t| {
        let (p, n) = (t.point(loc), t.normal(loc));
        [
            t.height(loc),
            p.x,
            p.y,
            p.z,
            n.x,
            n.y,
            n.z,
            f64::from(t.coefficient_friction(loc)),
        ]
    });
    output(v)
}

/// Corner nodes: x, y, z and the fixed flag, 4 values each.
#[no_mangle]
pub extern "C" fn fea_terrain_corners() -> usize {
    let values = FEA.with_borrow(|t| {
        let mesh = t.mesh()?;
        let mut v = Vec::with_capacity(4 * t.fixed().len());
        for (i, &f) in t.fixed().iter().enumerate() {
            v.extend_from_slice(&mesh.node(i)?.0[..3]);
            v.push(f64::from(u8::from(f)));
        }
        Some(v)
    });
    values.map_or(0, output)
}

/// The nine node indices of every element.
#[no_mangle]
pub extern "C" fn fea_terrain_elements() -> usize {
    let values = FEA.with_borrow(|t| {
        let mesh = t.mesh()?;
        let mut v = Vec::with_capacity(9 * mesh.element_count());
        for e in 0..mesh.element_count() {
            v.extend(mesh.element(e)?.0.iter().map(|&i| i as f64));
        }
        Some(v)
    });
    values.map_or(0, output)
}

/// The coordinates of every node: 3 per corner, then 9 per curvature node.
#[no_mangle]
pub extern "C" fn fea_terrain_state() -> usize {
    let values = FEA.with_borrow(|t| {
        let mesh = t.mesh()?;
        let mut v = Vec::new();
        for i in 0..mesh.node_count() {
            v.extend_from_slice(mesh.node(i)?.0);
        }
        Some(v)
    });
    values.map_or(0, output)
}

/// A force on a corner node (SetForce), newtons.
#[no_mangle]
pub extern "C" fn fea_terrain_set_force(node: u32, fx: f64, fy: f64, fz: f64) -> bool {
    FEA.with_borrow_mut(|t| {
        let corners = t.fixed().len();
        (node as usize) < corners
            && t.mesh_mut()
                .is_some_and(|m| m.set_force(node as usize, [fx, fy, fz]).is_ok())
    })
}

/// One ChTimestepperEulerImplicitLinearized step; false (unchanged) when the
/// step fails or there is no mesh.
#[no_mangle]
pub extern "C" fn fea_terrain_step(dt: f64) -> bool {
    FEA.with_borrow_mut(|t| {
        t.mesh_mut()
            .is_some_and(|m| m.step_chrono_implicit(dt).is_ok())
    })
}
