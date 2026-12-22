//! Periodic distance, neighbor-grid indexing and rotation helpers of
//! `src/chrono_fsi/sph/physics/SphGeneral.cuh`.
//!
//! Each function is one upstream device function with plain inputs and
//! outputs, so a GPU port can compare against it directly. Lengths are in m.
//! A period of zero marks an axis without periodic boundary conditions.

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
