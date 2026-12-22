//! Exports for `rust/src/sampling.rs` (ChGridSampler, ChHCPSampler, ChPDSampler).
use super::geometry::DATA;
use crate::{
    math::Vec3,
    sampling::{self, Axis, Volume},
};

/// Most lattice sites of a grid or HCP call: the sampler reserves one point per site of
/// the bounding box, and DATA holds a second copy (48 bytes per site in all).
const MAX_SITES: f64 = (1 << 20) as f64;
/// Most cells of a Poisson disk call, which also keeps a cell map and an active list.
/// 2¹⁸ cells took 7 s in Node; 2¹⁶ cells take under 2 s.
const MAX_CELLS: f64 = (1 << 16) as f64;

/// `sampler` 0 grid (separation sx, sy, sz), 1 HCP (sx), 2 Poisson disk (sx, `seed`).
/// `volume` 0 box (half sizes a, b, c), 1 sphere (radius a), 2, 3 or 4 cylinder along
/// X, Y or Z (radius a, half height b). On return DATA holds x, y, z of every point.
/// Returns the number of values, or -1 when the input is rejected, including a bounding
/// box with more than 2²⁰ lattice sites (2¹⁶ Poisson cells), so that one call stays
/// within about 50 MiB.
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
    // An upper bound of the sites in the bounding box, before the sampler reserves them.
    let half = match volume {
        Volume::Box(h) => h,
        Volume::Sphere(r) => Vec3::new(r, r, r),
        Volume::Cylinder { axis, .. } => match axis {
            Axis::X => Vec3::new(b, a, a),
            Axis::Y => Vec3::new(a, b, a),
            Axis::Z => Vec3::new(a, a, b),
        },
    };
    let (step, limit) = match sampler {
        0 => (Vec3::new(sx, sy, sz), MAX_SITES),
        // The HCP rows are 0.816 and 0.866 separations apart.
        1 => (Vec3::new(sx, sx, sx) * 0.8, MAX_SITES),
        // Cells of separation / sqrt(3) in 3D, / sqrt(2) in a plane.
        _ => (Vec3::new(sx, sx, sx) * 0.57, MAX_CELLS),
    };
    let sites = |h: f64, s: f64| (2. * h / s).max(0.) + 2.;
    if sites(half.x, step.x) * sites(half.y, step.y) * sites(half.z, step.z) > limit {
        return -1;
    }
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
