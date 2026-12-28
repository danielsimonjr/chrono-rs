//! Periodic distance, neighbor-grid indexing and rotation helpers of
//! `src/chrono_fsi/sph/physics/SphGeneral.cuh`.
//!
//! Each function is one upstream device function with plain inputs and
//! outputs, so a GPU port can compare against it directly. Lengths are in m.
//! A period of zero marks an axis without periodic boundary conditions.

use super::types::MarkerSet;
use crate::{math::Vec3, neighbors::image};

/// MinimumImageShift: the shift that brings a marker onto the periodic image
/// nearest to another one along one axis, for a separation `dist` and a box
/// length `period`. Returns 0 for a non-periodic axis (`period <= 0`) and for
/// a separation within half a period. The shift reduces any number of periods,
/// with ties to the even multiple (C++ `rint`). The reduction is the periodic
/// image of the neighbor search (`neighbors::image`). The upstream code shifts b
/// and subtracts again, which rounds differently: the replay of the C++ values
/// differs by at most 8e-15 relative.
pub fn min_image_shift(dist: f64, period: f64) -> f64 {
    if period.is_nan() || period <= 0.0 {
        return 0.0;
    }
    dist - image(dist, 0.0, period)
}

/// Modify_Local_PosB and Distance: the separation a - b, with b moved to the
/// periodic image nearest to a, and a separation shorter than `min_distance`
/// replaced by (`min_distance`, 0, 0). Returns the separation and the moved
/// position of b. `periods` holds the box length of each periodic axis and
/// zero for the other axes. `min_distance` is `epsMinMarkersDis * h`.
pub fn periodic_distance(a: Vec3, b: Vec3, periods: Vec3, min_distance: f64) -> (Vec3, Vec3) {
    let axis = |a: f64, b: f64, period: f64| {
        if period > 0.0 {
            image(a, b, period)
        } else {
            a - b
        }
    };
    let mut dist = Vec3::new(
        axis(a.x, b.x, periods.x),
        axis(a.y, b.y, periods.y),
        axis(a.z, b.z, periods.z),
    );
    let squared = dist.x * dist.x + dist.y * dist.y + dist.z * dist.z;
    if squared < min_distance * min_distance {
        dist = Vec3::new(min_distance, 0.0, 0.0);
    }
    (dist, a - dist)
}

/// reduceGridIndex: a bin index reduced into [0, n). A periodic axis wraps,
/// any other axis clamps to its edge bin. The reduction has no range limit.
/// Returns 0 for `n <= 0`.
pub fn reduce_index(i: i32, n: i32, periodic: bool) -> i32 {
    if n <= 0 {
        return 0;
    }
    if periodic {
        let r = i.wrapping_rem(n);
        return if r < 0 { r + n } else { r };
    }
    i.clamp(0, n - 1)
}

/// getCellPos: a trial cell coordinate shifted by one period of `ub` cells.
pub fn cell_pos(trial: i32, ub: i32) -> u32 {
    if (0..ub).contains(&trial) {
        trial as u32
    } else if trial < 0 {
        trial.wrapping_add(ub) as u32
    } else {
        trial.wrapping_sub(ub) as u32
    }
}

/// getCenterCellID: the center cell that holds the thread with index
/// `thread`, found by the binary search of the upstream code over the eight
/// cumulative counts `counts` of the center cells.
pub fn center_cell_id(counts: &[u32; 8], thread: u32) -> u32 {
    let mut offsets = [0u32; 9];
    offsets[1..].copy_from_slice(counts);
    let (mut left, mut right) = (0u32, 8u32);
    while left < right {
        let mid = (left + right) / 2;
        if offsets[mid as usize] < thread {
            left = mid + 1;
        } else if offsets[mid as usize] > thread {
            right = mid;
        } else {
            return mid;
        }
    }
    left.wrapping_sub(1)
}

/// The neighbor-search grid of the parameters `worldOrigin`, `cellSize`,
/// `gridSize` and the periodic flags.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grid {
    origin: Vec3,
    cell: Vec3,
    size: [i32; 3],
    periodic: [bool; 3],
}

impl Grid {
    /// Returns `None` unless every cell length is finite and positive, the
    /// origin is finite and every cell count is positive.
    pub fn new(origin: Vec3, cell: Vec3, size: [i32; 3], periodic: [bool; 3]) -> Option<Self> {
        let valid = origin.is_finite()
            && [cell.x, cell.y, cell.z]
                .iter()
                .all(|c| c.is_finite() && *c > 0.0)
            && size.iter().all(|&n| n > 0);
        valid.then_some(Self {
            origin,
            cell,
            size,
            periodic,
        })
    }

    /// The same cells with the origin at `origin` (m): the translation of the computational
    /// domain that `ChFsiFluidSystemSPH::ApplyComputationalDomain` accepts. None for a non-finite
    /// origin.
    pub fn translated(&self, origin: Vec3) -> Option<Self> {
        origin.is_finite().then_some(Self { origin, ..*self })
    }

    /// calcGridPos: the integer cell of a point, which can lie outside the
    /// grid. Returns `None` for a non-finite point or a cell index beyond the
    /// 32-bit range.
    pub fn position(&self, p: Vec3) -> Option<[i32; 3]> {
        let axis = |x: f64, o: f64, c: f64| {
            let cell = ((x - o) / c).floor();
            (cell.is_finite() && cell.abs() <= f64::from(i32::MAX)).then_some(cell as i32)
        };
        Some([
            axis(p.x, self.origin.x, self.cell.x)?,
            axis(p.y, self.origin.y, self.cell.y)?,
            axis(p.z, self.origin.z, self.cell.z)?,
        ])
    }

    /// calcGridHash: the index of a cell after reducing every axis into the
    /// grid. The result is always inside the cell arrays.
    pub fn hash(&self, pos: [i32; 3]) -> u32 {
        let [x, y, z] = [0, 1, 2].map(|k| reduce_index(pos[k], self.size[k], self.periodic[k]));
        (z.wrapping_mul(self.size[1])
            .wrapping_mul(self.size[0])
            .wrapping_add(y.wrapping_mul(self.size[0]))
            .wrapping_add(x)) as u32
    }

    /// calcCellID: the index of a cell inside the grid. A cell outside the
    /// grid yields `None`. The C++ code prints "shouldn't be here" and returns
    /// the cell count, the first index past the arrays.
    pub fn cell_id(&self, pos: [i32; 3]) -> Option<u32> {
        let inside = (0..3).all(|k| (0..self.size[k]).contains(&pos[k]));
        inside
            .then(|| (pos[2] * self.size[0] * self.size[1] + pos[1] * self.size[0] + pos[0]) as u32)
    }

    /// Number of cells, which calcCellID returns for a cell outside the grid.
    pub fn cell_count(&self) -> u32 {
        (self.size[0] * self.size[1] * self.size[2]) as u32
    }
}

/// Most markers of one neighbor search. With [MAX_SEARCH_CELLS] and
/// [MAX_SEARCH_PAIRS], one search holds at most about 76 MiB besides its input.
pub const MAX_SEARCH_MARKERS: usize = 1 << 20;
/// Most grid cells of one neighbor search.
pub const MAX_SEARCH_CELLS: usize = 1 << 21;
/// Most neighbor-list entries of one neighbor search.
pub const MAX_SEARCH_PAIRS: usize = 1 << 22;
/// Most candidate distance tests of one neighbor search.
pub const MAX_SEARCH_TESTS: usize = 1 << 28;

/// The parameters of a neighbor search (SphCollisionSystem.cu).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SearchParams {
    pub grid: Grid,
    /// Kernel length h (m).
    pub h: f64,
    /// Support radius over h.
    pub h_multiplier: f64,
    /// `epsMinMarkersDis`: minimum marker distance over h.
    pub eps_min_dis: f64,
    /// `boxDims` of the computational domain (m), which is also the period of
    /// each periodic axis of the grid.
    pub box_dims: Vec3,
    /// Reproduce the compiled lists of a marker whose own cell is not visited
    /// (a marker more than one cell outside a non-periodic axis):
    /// neighborSearchNum then does not count the marker itself, but
    /// neighborSearchID still writes it first, so the last entry of its list
    /// spills into the first slot of the next marker and is overwritten there
    /// (past the end of the list for the last marker). The host order is
    /// reproduced: on the device that write races with the next marker, which
    /// writes itself into the same slot. Without the flag, every list holds
    /// its marker and all neighbors found.
    pub compiled_quirks: bool,
}

/// The sorted marker order and the neighbor lists of one search.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Neighbors {
    /// `gridMarkerIndexD`: the original index of each sorted marker.
    pub order: Vec<u32>,
    /// `gridMarkerHashD`: the cell hash of each sorted marker, nondecreasing.
    pub hashes: Vec<u32>,
    /// `cellStartD` and `cellEndD`: the sorted range of each cell, (0, 0)
    /// for an empty cell.
    pub cell_start: Vec<u32>,
    pub cell_end: Vec<u32>,
    /// `numNeighborsPerPart` after its exclusive scan: `n + 1` offsets into
    /// `list`.
    pub start: Vec<u32>,
    /// `neighborList`: for each sorted marker, the marker itself, then every
    /// other sorted marker within the support radius, in the order of the 27
    /// cells (z, y, x from -1 to 1) and of the sorted array within each cell.
    pub list: Vec<u32>,
}

/// Failure of [neighbor_search].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SearchError {
    /// A count above the limits, an active index out of range or invalid
    /// parameters.
    InvalidInput,
    /// calcHashD: an active marker has a non-finite position (its index).
    NonFinite(u32),
    /// calcHashD: an active fluid marker lies more than 40 h outside the
    /// computational domain (its index).
    OutOfDomain(u32),
}

/// ArrangeData and NeighborSearch of SphCollisionSystem: hash the active
/// markers (`active` holds their original indices in order, as fillActiveListD
/// leaves them), sort them by cell with a stable sort, find the range of each cell and list
/// the neighbors of each sorted marker. `fluid[i]` tells whether marker i is a
/// fluid marker, which calcHashD checks against the domain. A non-periodic axis
/// visits only cells inside the grid; a marker outside it is binned into the
/// edge cell. The C++ code sets an error flag and leaves the arrays partly
/// written; the port returns the first error in sorted order and no lists.
///
/// Thrust documents sort_by_key as not stable. Its CUDA backend sorts 32-bit
/// keys with a radix sort, which is stable, so the markers of a cell keep the
/// order of the active list there, and the port keeps that order. The order
/// of each list rests on it, and so do the results of kernels that keep the
/// last neighbor, such as the Holmes boundary velocity.
pub fn neighbor_search(
    p: &SearchParams,
    position: &[Vec3],
    fluid: &[bool],
    active: &[u32],
) -> Result<Neighbors, SearchError> {
    neighbor_search_within(p, position, fluid, active, MAX_SEARCH_PAIRS)
}

/// [neighbor_search] with at most `max_pairs` list entries (at most
/// [MAX_SEARCH_PAIRS]), the markers themselves included.
pub fn neighbor_search_within(
    p: &SearchParams,
    position: &[Vec3],
    fluid: &[bool],
    active: &[u32],
    max_pairs: usize,
) -> Result<Neighbors, SearchError> {
    bounded_search(p, position, fluid, active, max_pairs.min(MAX_SEARCH_PAIRS))
}

/// The coupled baffle model has 4,908,192 list entries on its first step.
/// Keep the lower public search limit for ordinary runs.
pub(super) fn coupled_search(
    p: &SearchParams,
    position: &[Vec3],
    fluid: &[bool],
    active: &[u32],
) -> Result<Neighbors, SearchError> {
    bounded_search(p, position, fluid, active, 2 * MAX_SEARCH_PAIRS)
}

fn bounded_search(
    p: &SearchParams,
    position: &[Vec3],
    fluid: &[bool],
    active: &[u32],
    limit: usize,
) -> Result<Neighbors, SearchError> {
    let g = &p.grid;
    let cells = g
        .size
        .iter()
        .try_fold(1usize, |acc, &n| acc.checked_mul(n as usize));
    let radius = p.h_multiplier * p.h;
    if position.len() != fluid.len()
        || position.len() > MAX_SEARCH_MARKERS
        || active.len() > position.len()
        || active.iter().any(|&i| i as usize >= position.len())
        || cells.is_none_or(|c| c > MAX_SEARCH_CELLS)
        || !(radius.is_finite()
            && radius > 0.0
            && p.eps_min_dis.is_finite()
            && p.box_dims.is_finite())
        // As DeriveDomainGridQuantities: a periodic axis needs 3 cells (with
        // fewer, a wrapped cell is visited twice) and a cell is at least as
        // long as the support radius (else neighbors are missed).
        || (0..3).any(|k| g.periodic[k] && g.size[k] < 3)
        || [g.cell.x, g.cell.y, g.cell.z].iter().any(|&c| c < radius * (1.0 - 1e-12))
    {
        return Err(SearchError::InvalidInput);
    }
    let margin = Vec3::splat(40.0 * p.h);
    let (low, high) = (g.origin - margin, g.origin + p.box_dims + margin);
    let mut keyed = Vec::with_capacity(active.len());
    for &index in active {
        let x = position[index as usize];
        if !x.is_finite() {
            return Err(SearchError::NonFinite(index));
        }
        let outside = x.x < low.x
            || x.y < low.y
            || x.z < low.z
            || x.x > high.x
            || x.y > high.y
            || x.z > high.z;
        if outside && fluid[index as usize] {
            return Err(SearchError::OutOfDomain(index));
        }
        let cell = g.position(x).ok_or(SearchError::InvalidInput)?;
        keyed.push((g.hash(cell), index));
    }
    keyed.sort_by_key(|&(hash, _)| hash);
    let (hashes, order): (Vec<u32>, Vec<u32>) = keyed.into_iter().unzip();
    let cells = cells.unwrap_or(0);
    let (mut cell_start, mut cell_end) = (vec![0u32; cells], vec![0u32; cells]);
    let n = order.len();
    for (k, &hash) in hashes.iter().enumerate() {
        if k == 0 || hash != hashes[k - 1] {
            cell_start[hash as usize] = k as u32;
            if k > 0 {
                cell_end[hashes[k - 1] as usize] = k as u32;
            }
        }
        if k == n - 1 {
            cell_end[hash as usize] = n as u32;
        }
    }
    let sorted: Vec<Vec3> = order.iter().map(|&i| position[i as usize]).collect();
    let periods = Vec3::new(
        if g.periodic[0] { p.box_dims.x } else { 0.0 },
        if g.periodic[1] { p.box_dims.y } else { 0.0 },
        if g.periodic[2] { p.box_dims.z } else { 0.0 },
    );
    let min_distance = p.eps_min_dis * p.h;
    let squared = radius * radius;
    let mut start = Vec::with_capacity(n + 1);
    let mut list = Vec::new();
    let mut tests = 0usize;
    // Every entry, the marker itself included, counts against the limit, so
    // the list never grows past it.
    if limit > MAX_SEARCH_PAIRS {
        list.try_reserve_exact(limit)
            .map_err(|_| SearchError::InvalidInput)?;
    }
    for (index, &a) in sorted.iter().enumerate() {
        start.push(list.len() as u32);
        if list.len() >= limit {
            return Err(SearchError::InvalidInput);
        }
        list.push(index as u32);
        let mut counted = false;
        let cell = g.position(a).ok_or(SearchError::InvalidInput)?;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let c = [
                        cell[0].wrapping_add(dx),
                        cell[1].wrapping_add(dy),
                        cell[2].wrapping_add(dz),
                    ];
                    if (0..3).any(|k| !g.periodic[k] && !(0..g.size[k]).contains(&c[k])) {
                        continue;
                    }
                    let hash = g.hash(c) as usize;
                    tests += (cell_end[hash] - cell_start[hash]) as usize;
                    if tests > MAX_SEARCH_TESTS {
                        return Err(SearchError::InvalidInput);
                    }
                    for j in cell_start[hash]..cell_end[hash] {
                        if j as usize == index {
                            counted = true;
                            continue;
                        }
                        let (d, _) =
                            periodic_distance(a, sorted[j as usize], periods, min_distance);
                        if d.x * d.x + d.y * d.y + d.z * d.z < squared {
                            if list.len() >= limit {
                                return Err(SearchError::InvalidInput);
                            }
                            list.push(j);
                        }
                    }
                }
            }
        }
        if p.compiled_quirks && !counted {
            list.pop();
        }
    }
    start.push(list.len() as u32);
    Ok(Neighbors {
        order,
        hashes,
        cell_start,
        cell_end,
        start,
        list,
    })
}

/// RotationMatrixFromQuaternion: the three rows of the rotation matrix of the
/// quaternion `q` = (w, x, y, z). The upstream function writes `0.5f`, so the
/// constant is the exact float 0.5. The result is meaningful for a unit
/// quaternion only.
pub fn rotation_matrix(q: [f64; 4]) -> [Vec3; 3] {
    let [w, x, y, z] = q;
    [
        Vec3::new(0.5 - y * y - z * z, x * y - w * z, x * z + w * y) * 2.0,
        Vec3::new(x * y + w * z, 0.5 - x * x - z * z, y * z - w * x) * 2.0,
        Vec3::new(x * z - w * y, y * z + w * x, 0.5 - x * x - y * y) * 2.0,
    ]
}

/// InverseRotate_By_RotationMatrix_DeviceHost: the product of the transpose of
/// the matrix with the rows `rows` and the vector `r`.
pub fn inverse_rotate(rows: [Vec3; 3], r: Vec3) -> Vec3 {
    Vec3::new(
        rows[0].x * r.x + rows[1].x * r.y + rows[2].x * r.z,
        rows[0].y * r.x + rows[1].y * r.y + rows[2].y * r.z,
        rows[0].z * r.x + rows[1].z * r.y + rows[2].z * r.z,
    )
}

/// `reorderDataD`: the values of the original markers in sorted order, `sorted[k] =
/// original[order[k]]`. None for an index out of range.
pub fn reorder_data<T: Copy>(order: &[u32], original: &[T]) -> Option<Vec<T>> {
    order
        .iter()
        .map(|&i| original.get(i as usize).copied())
        .collect()
}

/// `CopySortedToOriginalISPH_D` and `CopySortedToOriginalWCSPH_D` for one array: the first
/// `num_active` sorted values whose marker code (`codes`, in sorted order) is in `set` go back to
/// their original place. The kernels copy each array of the markers this way. False, with
/// `original` unchanged, for lengths that do not match or an index out of range.
pub fn copy_sorted_to_original<T: Copy>(
    set: MarkerSet,
    codes: &[f64],
    order: &[u32],
    num_active: usize,
    sorted: &[T],
    original: &mut [T],
) -> bool {
    let valid = codes.len() == order.len()
        && sorted.len() == order.len()
        && num_active <= order.len()
        && order.iter().all(|&i| (i as usize) < original.len());
    if valid {
        for (k, &i) in order.iter().enumerate().take(num_active) {
            if set.contains(codes[k]) {
                original[i as usize] = sorted[k];
            }
        }
    }
    valid
}

/// `calIndexOfIndex`: for each sorted marker its own index (`indexOfIndex`) and whether it is one
/// of the `num_boundary` fixed wall markers that follow the `num_fluid` particles
/// (`identityOfIndex`). No kernel of the C++ launches it.
pub fn index_of_index(order: &[u32], num_fluid: usize, num_boundary: usize) -> Vec<(u32, bool)> {
    let wall = num_fluid..num_fluid.saturating_add(num_boundary);
    let identity = |(id, &i): (usize, &u32)| (id as u32, wall.contains(&(i as usize)));
    order.iter().enumerate().map(identity).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn minimum_image_reduces_any_number_of_periods() {
        assert_eq!(min_image_shift(3.0, 0.0), 0.0);
        assert_eq!(min_image_shift(0.5, 1.0), 0.0);
        assert_eq!(min_image_shift(-0.5, 1.0), 0.0);
        assert_eq!(min_image_shift(0.75, 1.0), 1.0);
        assert_eq!(min_image_shift(-2.75, 2.0), -2.0);
        assert_eq!(min_image_shift(7.2, 1.0), 7.0);
    }

    #[test]
    fn overlapping_markers_get_the_minimum_separation() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let (d, b) = periodic_distance(a, a, Vec3::ZERO, 0.01);
        assert_eq!(d, Vec3::new(0.01, 0.0, 0.0));
        assert_eq!(b, a - d);
        let (d, b) = periodic_distance(a, Vec3::new(4.9, 2.0, 3.0), Vec3::new(5.0, 0.0, 0.0), 0.01);
        assert!((d.x - 1.1).abs() < 1e-12 && d.y == 0.0 && d.z == 0.0);
        assert!((b.x + 0.1).abs() < 1e-12);
    }

    #[test]
    fn grid_hash_wraps_periodic_axes_and_clamps_the_others() {
        let grid = Grid::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(0.5, 0.5, 0.5),
            [4, 3, 2],
            [true, false, false],
        )
        .unwrap();
        assert_eq!(grid.position(Vec3::new(-0.9, 0.2, 0.0)), Some([0, 2, 2]));
        assert_eq!(grid.hash([-1, 0, 0]), 3);
        assert_eq!(grid.hash([9, 7, -4]), 2 * 4 + 1);
        assert_eq!(grid.cell_id([1, 1, 1]), Some(12 + 4 + 1));
        assert_eq!(grid.cell_id([4, 0, 0]), None);
        assert_eq!(grid.cell_count(), 24);
        assert!(grid.position(Vec3::new(f64::NAN, 0.0, 0.0)).is_none());
        assert!(Grid::new(Vec3::ZERO, Vec3::ZERO, [1, 1, 1], [false; 3]).is_none());
        assert_eq!([cell_pos(-1, 5), cell_pos(2, 5), cell_pos(5, 5)], [4, 2, 0]);
    }

    #[test]
    fn identity_quaternion_gives_the_identity_matrix() {
        let rows = rotation_matrix([1.0, 0.0, 0.0, 0.0]);
        assert_eq!(rows, [Vec3::X, Vec3::Y, Vec3::Z]);
        let r = Vec3::new(1.0, -2.0, 3.0);
        assert_eq!(inverse_rotate(rows, r), r);
    }

    #[test]
    fn center_cell_search_finds_the_range_of_each_thread() {
        let counts = [3, 3, 5, 9, 9, 9, 12, 20];
        let found: Vec<u32> = [0, 1, 3, 4, 8, 9, 15]
            .map(|t| center_cell_id(&counts, t))
            .to_vec();
        assert_eq!(found, [0, 0, 2, 2, 3, 4, 7]);
    }
}
