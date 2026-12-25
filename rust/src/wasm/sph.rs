//! Stateless SPH kernels, equations of state and grid helpers of SphGeneral.cuh.
//! Kernel and equation indices follow `KernelType` and `EosType`. A vector
//! result comes one component at a time through the trailing index. Integer
//! results are exact in a double. A rejected input yields NaN.

use super::geometry::{index, DATA};
use crate::{
    math::Vec3,
    sph::{
        self,
        grid::{self, neighbor_search_within, Grid, SearchError, SearchParams},
        Eos, Kernel,
    },
};

/// Values per marker in the input block of the granular and boundary kernels: position, velocity,
/// density, pressure, viscosity, marker code, then three vectors that depend on the kernel.
pub(super) const MARKER: usize = 19;

/// The marker body and the neighbor list of an input block: `params` values, `count` markers,
/// `count + 1` neighbor offsets, then the neighbor list.
pub(super) struct Block<'a> {
    pub(super) body: &'a [f64],
    pub(super) start: Vec<u32>,
    pub(super) list: Vec<u32>,
}

pub(super) fn block(values: &[f64], params: usize, count: usize) -> Option<Block<'_>> {
    let body_end = params.checked_add(count.checked_mul(MARKER)?)?;
    let head = body_end.checked_add(count)?.checked_add(1)?;
    let indices = |v: &[f64]| -> Option<Vec<u32>> {
        v.iter()
            .map(|&x| index(x).and_then(|i| u32::try_from(i).ok()))
            .collect()
    };
    Some(Block {
        body: values.get(params..body_end)?,
        start: indices(values.get(body_end..head)?)?,
        list: indices(values.get(head..)?)?,
    })
}

pub(super) fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// The vector at `offset` inside each of the `count` markers of a body.
pub(super) fn marker_vectors(body: &[f64], count: usize, offset: usize) -> Vec<Vec3> {
    (0..count)
        .map(|i| vec3(&body[i * MARKER + offset..]))
        .collect()
}

/// Density, pressure, viscosity and marker code of each marker.
pub(super) fn marker_rho_pres_mu(body: &[f64], count: usize) -> Vec<[f64; 4]> {
    (0..count)
        .map(|i| {
            let b = &body[i * MARKER + 6..];
            [b[0], b[1], b[2], b[3]]
        })
        .collect()
}

/// Store a result block for `output_buffer` and return its length.
pub(super) fn publish(out: Vec<f64>) -> usize {
    let count = out.len();
    DATA.with_borrow_mut(|data| *data = out);
    count
}

const KERNELS: [Kernel; 4] = [
    Kernel::Quadratic,
    Kernel::CubicSpline,
    Kernel::QuinticSpline,
    Kernel::Wendland,
];
const EOS: [Eos; 2] = [Eos::Tait, Eos::Isothermal];

fn component(v: Vec3, i: usize) -> f64 {
    [v.x, v.y, v.z].get(i).copied().unwrap_or(f64::NAN)
}

// Cell counts and cell indices are integers of at most 31 bits.
fn integer(x: f64) -> Option<i32> {
    (x.fract() == 0.0 && x.abs() <= f64::from(i32::MAX)).then_some(x as i32)
}

fn cell(x: f64, y: f64, z: f64) -> Option<[i32; 3]> {
    Some([integer(x)?, integer(y)?, integer(z)?])
}

// A grid at the origin with unit cells, `n` cells per axis and periodic axes
// in the bits of `flags`.
fn unit_grid(n: [f64; 3], flags: usize) -> Option<Grid> {
    Grid::new(
        Vec3::ZERO,
        Vec3::new(1.0, 1.0, 1.0),
        cell(n[0], n[1], n[2])?,
        [flags & 1 != 0, flags & 2 != 0, flags & 4 != 0],
    )
}

/// `EPSILON` of SphGeneral.cuh.
#[no_mangle]
pub extern "C" fn sph_epsilon() -> f64 {
    sph::EPSILON
}

#[no_mangle]
pub extern "C" fn sph_kernel_value(kernel: usize, distance: f64, h: f64) -> f64 {
    KERNELS
        .get(kernel)
        .map_or(f64::NAN, |k| k.value(distance, h))
}

#[no_mangle]
pub extern "C" fn sph_kernel_gradient(
    kernel: usize,
    x: f64,
    y: f64,
    z: f64,
    h: f64,
    i: usize,
) -> f64 {
    KERNELS.get(kernel).map_or(f64::NAN, |k| {
        component(k.gradient(Vec3::new(x, y, z), h), i)
    })
}

#[no_mangle]
pub extern "C" fn sph_kernel_support(kernel: usize, h: f64) -> f64 {
    KERNELS
        .get(kernel)
        .map_or(f64::NAN, |k| k.support_radius(h))
}

#[no_mangle]
pub extern "C" fn sph_eos_pressure(eos: usize, rho: f64, rho0: f64, speed: f64, base: f64) -> f64 {
    EOS.get(eos)
        .map_or(f64::NAN, |e| e.pressure(rho, rho0, speed, base))
}

#[no_mangle]
pub extern "C" fn sph_eos_density(
    eos: usize,
    pressure: f64,
    rho0: f64,
    speed: f64,
    base: f64,
) -> f64 {
    EOS.get(eos)
        .map_or(f64::NAN, |e| e.density(pressure, rho0, speed, base))
}

#[no_mangle]
pub extern "C" fn sph_ferrari_ci(rho: f64, rho0: f64, v_max: f64) -> f64 {
    sph::ferrari_ci(rho, rho0, v_max)
}

#[no_mangle]
pub extern "C" fn sph_min_image_shift(dist: f64, period: f64) -> f64 {
    grid::min_image_shift(dist, period)
}

/// Components 0..3 hold the separation and 3..6 the moved marker b. The
/// periods are the box lengths of the periodic axes and zero for the others.
#[no_mangle]
pub extern "C" fn sph_distance(
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
    px: f64,
    py: f64,
    pz: f64,
    min_distance: f64,
    i: usize,
) -> f64 {
    let (dist, moved) = grid::periodic_distance(
        Vec3::new(ax, ay, az),
        Vec3::new(bx, by, bz),
        Vec3::new(px, py, pz),
        min_distance,
    );
    match i {
        0..=2 => component(dist, i),
        3..=5 => component(moved, i - 3),
        _ => f64::NAN,
    }
}

/// calcGridPos for the grid origin `o`, the cell size `c` and the point `p`.
#[no_mangle]
pub extern "C" fn sph_grid_position(
    ox: f64,
    oy: f64,
    oz: f64,
    cell_size: f64,
    px: f64,
    py: f64,
    pz: f64,
    i: usize,
) -> f64 {
    let size = Vec3::new(cell_size, cell_size, cell_size);
    Grid::new(Vec3::new(ox, oy, oz), size, [1, 1, 1], [false; 3])
        .and_then(|g| g.position(Vec3::new(px, py, pz)))
        .and_then(|c| c.get(i).copied())
        .map_or(f64::NAN, f64::from)
}

/// calcGridHash for `n` cells per axis, the periodic axes in the bits of
/// `flags` and the cell `(x, y, z)`.
#[no_mangle]
pub extern "C" fn sph_grid_hash(
    nx: f64,
    ny: f64,
    nz: f64,
    flags: usize,
    x: f64,
    y: f64,
    z: f64,
) -> f64 {
    unit_grid([nx, ny, nz], flags)
        .zip(cell(x, y, z))
        .map_or(f64::NAN, |(g, c)| f64::from(g.hash(c)))
}

/// calcCellID: the cell index, or the cell count for a cell outside the grid
/// as in the C++ code.
#[no_mangle]
pub extern "C" fn sph_grid_cell_id(nx: f64, ny: f64, nz: f64, x: f64, y: f64, z: f64) -> f64 {
    unit_grid([nx, ny, nz], 0)
        .zip(cell(x, y, z))
        .map_or(f64::NAN, |(g, c)| {
            f64::from(g.cell_id(c).unwrap_or_else(|| g.cell_count()))
        })
}

#[no_mangle]
pub extern "C" fn sph_reduce_index(i: f64, n: f64, periodic: bool) -> f64 {
    integer(i).zip(integer(n)).map_or(f64::NAN, |(i, n)| {
        f64::from(grid::reduce_index(i, n, periodic))
    })
}

#[no_mangle]
pub extern "C" fn sph_cell_pos(trial: f64, ub: f64) -> f64 {
    integer(trial)
        .zip(integer(ub))
        .map_or(f64::NAN, |(t, u)| f64::from(grid::cell_pos(t, u)))
}

/// getCenterCellID for the eight counts of the center cells.
#[no_mangle]
pub extern "C" fn sph_center_cell_id(
    c0: u32,
    c1: u32,
    c2: u32,
    c3: u32,
    c4: u32,
    c5: u32,
    c6: u32,
    c7: u32,
    thread: u32,
) -> f64 {
    f64::from(grid::center_cell_id(
        &[c0, c1, c2, c3, c4, c5, c6, c7],
        thread,
    ))
}

/// Row `i / 3`, column `i % 3` of RotationMatrixFromQuaternion for (w, x, y, z).
#[no_mangle]
pub extern "C" fn sph_rotation_matrix(w: f64, x: f64, y: f64, z: f64, i: usize) -> f64 {
    grid::rotation_matrix([w, x, y, z])
        .get(i / 3)
        .map_or(f64::NAN, |row| component(*row, i % 3))
}

/// Component `i` of InverseRotate_By_RotationMatrix_DeviceHost for the matrix of
/// the quaternion (w, x, y, z) and the vector `r`.
#[no_mangle]
pub extern "C" fn sph_inverse_rotate(
    w: f64,
    x: f64,
    y: f64,
    z: f64,
    rx: f64,
    ry: f64,
    rz: f64,
    i: usize,
) -> f64 {
    let rows = grid::rotation_matrix([w, x, y, z]);
    component(grid::inverse_rotate(rows, Vec3::new(rx, ry, rz)), i)
}

/// Most markers, cells and list entries of one `sph_neighbor_search` call,
/// which keep its Wasm memory below 64 MiB.
pub const MAX_WASM_SEARCH: usize = 1 << 17;
pub const MAX_WASM_CELLS: usize = 1 << 20;
pub const MAX_WASM_PAIRS: usize = 1 << 20;

/// The neighbor search of SphCollisionSystem.cu (`sph::grid::neighbor_search`).
/// Input: origin, cell size, cell counts, periodic flags (0 or 1), h, h
/// multiplier, minimum distance over h and the box dimensions (18 values),
/// then x, y, z and the fluid flag (0 or 1) of `count` markers, then the
/// `active` original indices. Result: the number m of nonempty cells, then
/// for each of the n active markers in sorted order the original index and
/// the cell hash, the n + 1 list offsets, m triples (cell, start, end) and
/// the lists. Returns the number of result values, 0 for a rejected input
/// (block unchanged), or 1 holding -1 - index for an active marker with a
/// non-finite position and -1 - count - index for a fluid marker outside the
/// domain.
#[no_mangle]
pub extern "C" fn sph_neighbor_search(count: usize, active: usize, compiled_quirks: bool) -> usize {
    if count > MAX_WASM_SEARCH || active > count {
        return 0;
    }
    let result = DATA.with_borrow(|v| -> Option<Result<Vec<f64>, f64>> {
        let head: &[f64; 18] = v.get(..18)?.try_into().ok()?;
        let int = |x: f64| -> Option<i32> {
            (x.fract() == 0.0 && x.abs() <= f64::from(i32::MAX)).then_some(x as i32)
        };
        let flag = |x: f64| -> Option<bool> { (x == 0.0 || x == 1.0).then_some(x == 1.0) };
        let size = [int(head[6])?, int(head[7])?, int(head[8])?];
        let cells = size
            .iter()
            .try_fold(1usize, |acc, &n| acc.checked_mul(usize::try_from(n).ok()?))?;
        if cells > MAX_WASM_CELLS {
            return None;
        }
        let grid = Grid::new(
            vec3(&head[0..3]),
            vec3(&head[3..6]),
            size,
            [flag(head[9])?, flag(head[10])?, flag(head[11])?],
        )?;
        let p = SearchParams {
            grid,
            h: head[12],
            h_multiplier: head[13],
            eps_min_dis: head[14],
            box_dims: vec3(&head[15..18]),
            compiled_quirks,
        };
        let body = v.get(18..18 + 4 * count)?;
        let position: Vec<Vec3> = body
            .as_chunks::<4>()
            .0
            .iter()
            .map(|m| Vec3::new(m[0], m[1], m[2]))
            .collect();
        let fluid = body
            .as_chunks::<4>()
            .0
            .iter()
            .map(|m| flag(m[3]))
            .collect::<Option<Vec<_>>>()?;
        let list = v.get(18 + 4 * count..)?;
        if list.len() != active {
            return None;
        }
        let ids = list
            .iter()
            .map(|&x| index(x).and_then(|i| u32::try_from(i).ok()))
            .collect::<Option<Vec<_>>>()?;
        Some(
            match neighbor_search_within(&p, &position, &fluid, &ids, MAX_WASM_PAIRS) {
                Ok(n) => {
                    let filled: Vec<usize> = (0..n.cell_start.len())
                        .filter(|&c| n.cell_start[c] < n.cell_end[c])
                        .collect();
                    let mut out = Vec::new();
                    out.try_reserve_exact(
                        1 + 3 * n.order.len() + 1 + 3 * filled.len() + n.list.len(),
                    )
                    .ok()?;
                    out.push(filled.len() as f64);
                    out.extend(
                        n.order
                            .iter()
                            .zip(&n.hashes)
                            .flat_map(|(&i, &h)| [f64::from(i), f64::from(h)]),
                    );
                    out.extend(n.start.iter().map(|&x| f64::from(x)));
                    out.extend(filled.iter().flat_map(|&c| {
                        [
                            c as f64,
                            f64::from(n.cell_start[c]),
                            f64::from(n.cell_end[c]),
                        ]
                    }));
                    out.extend(n.list.iter().map(|&x| f64::from(x)));
                    Ok(out)
                }
                Err(SearchError::NonFinite(i)) => Err(-1.0 - f64::from(i)),
                Err(SearchError::OutOfDomain(i)) => Err(-1.0 - count as f64 - f64::from(i)),
                Err(SearchError::InvalidInput) => return None,
            },
        )
    });
    match result {
        Some(Ok(out)) => publish(out),
        Some(Err(code)) => publish(vec![code]),
        None => 0,
    }
}
