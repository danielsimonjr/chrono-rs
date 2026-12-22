//! Exports for `rust/src/sampling.rs` (ChGridSampler, ChHCPSampler, ChPDSampler).
use super::geometry::DATA;
use crate::{
    math::Vec3,
    sampling::{self, Axis, Volume},
};

/// `sampler` 0 grid (separation sx, sy, sz), 1 HCP (sx), 2 Poisson disk (sx, `seed`).
/// `volume` 0 box (half sizes a, b, c), 1 sphere (radius a), 2, 3 or 4 cylinder along
/// X, Y or Z (radius a, half height b). On return DATA holds x, y, z of every point.
/// Returns the number of values, or -1 when the input is rejected.
#[no_mangle]
pub extern "C" fn sample_points(
    sampler: u32,
    volume: u32,
    cx: f64,
    cy: f64,
    cz: f64,
    a: f64,
    b: f64,
    c: f64,
    sx: f64,
    sy: f64,
    sz: f64,
    seed: u32,
) -> i32 {
    let cylinder = |axis| Volume::Cylinder {
        axis,
        radius: a,
        half_height: b,
    };
    let volume = match volume {
        0 => Volume::Box(Vec3::new(a, b, c)),
        1 => Volume::Sphere(a),
        2 => cylinder(Axis::X),
        3 => cylinder(Axis::Y),
        4 => cylinder(Axis::Z),
        _ => return -1,
    };
    let center = Vec3::new(cx, cy, cz);
    let points = match sampler {
        0 => sampling::grid(center, volume, Vec3::new(sx, sy, sz)),
        1 => sampling::hcp(center, volume, sx),
        2 => sampling::poisson(center, volume, sx, seed as u64),
        _ => None,
    };
    let Some(points) = points.filter(|p| p.len() <= i32::MAX as usize / 3) else {
        return -1;
    };
    DATA.with_borrow_mut(|v| {
        v.clear();
        v.extend(points.iter().flat_map(|p| [p.x, p.y, p.z]));
        v.len() as i32
    })
}
