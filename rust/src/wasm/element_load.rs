//! WebAssembly access to `crate::element_load`: ChLoaderGravity and
//! ChLoaderPressure on a ChElementTetraCorot_4 and its faces. The calls are
//! stateless; results go to the shared output buffer as twelve f64 values,
//! three per element node. A count of zero means invalid input.
use super::geometry::DATA;
use crate::{
    element_load::{Gravity, Pressure},
    math::Vec3,
};

fn publish(q: [Vec3; 4]) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(q.iter().flat_map(|v| [v.x, v.y, v.z]));
        data.len()
    })
}

/// `ChLoaderGravity` on a tetrahedron of reference `volume` (m³) and element
/// density `rho` (kg/m³). `density` is the overriding density of the
/// constructor; `quirks` non-zero reproduces the compiled zero override.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn element_load_tetra_gravity(
    points: u32,
    gx: f64,
    gy: f64,
    gz: f64,
    density: f64,
    quirks: u32,
    volume: f64,
    rho: f64,
) -> usize {
    let gravity = Gravity {
        acceleration: Vec3::new(gx, gy, gz),
        points: points as usize,
        density,
        compiled_quirks: quirks != 0,
    };
    gravity.tetra_forces(volume, rho).map_or(0, publish)
}

/// `ChLoaderPressure` on face `face` of a tetrahedron. The twelve current
/// node coordinates are passed as arguments `x0` to `z3`, in metres.
/// `quirks` non-zero uses the compiled node-order normal.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn element_load_tetra_pressure(
    face: u32,
    points: u32,
    pressure: f64,
    quirks: u32,
    x0: f64,
    y0: f64,
    z0: f64,
    x1: f64,
    y1: f64,
    z1: f64,
    x2: f64,
    y2: f64,
    z2: f64,
    x3: f64,
    y3: f64,
    z3: f64,
) -> usize {
    let loader = Pressure {
        pressure,
        points: points as usize,
        stiff: false,
        compiled_quirks: quirks != 0,
    };
    let positions = [
        Vec3::new(x0, y0, z0),
        Vec3::new(x1, y1, z1),
        Vec3::new(x2, y2, z2),
        Vec3::new(x3, y3, z3),
    ];
    loader
        .tetra_face_forces(positions, face as usize)
        .map_or(0, publish)
}
