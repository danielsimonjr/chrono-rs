//! Uniform-grid broadphase of the multicore collision system:
//! `ChBroadphase::Process` (one-level grid) in ChBroadphase.cpp with the
//! binning and pair kernels of ChCollisionUtilsBroadphase.cpp and the hashing
//! helpers of ChCollisionUtils.h. Lengths are in meters and AABBs are in the
//! global frame. Arithmetic follows the double-precision `real` build of
//! Chrono operation by operation, so the pair list and its order match the
//! C++ output exactly.

use crate::math::Vec3;

/// Most shapes a call accepts (AABBs, inactive ones included).
pub const MAX_GRID_SHAPES: usize = 1 << 16;
/// Most bodies a call accepts.
pub const MAX_GRID_BODIES: usize = 1 << 16;
/// Most grid bins (product of the bins per axis).
pub const MAX_GRID_BINS: u64 = 1 << 24;
/// Most shape–bin intersections, checked before they are stored.
pub const MAX_BIN_ENTRIES: u64 = 1 << 20;
/// Most shape pairs sharing a bin, checked before they are tested: a bound on
/// time. A layer of 16384 spheres fills the ten bins of the default grid
/// across its thickness and needs 14 million tests.
pub const MAX_PAIR_TESTS: u64 = 1 << 26;
/// Most pairs reported: a bound on memory. With 2^21, repeated Wasm calls
/// reached 110 MiB.
pub const MAX_GRID_PAIRS: usize = 1 << 20;

/// Grid resolution rule, `ChBroadphase::GridType` with its parameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GridType {
    /// `FIXED_RESOLUTION`: bins per axis (each at least 1).
    FixedResolution([u32; 3]),
    /// `FIXED_BIN_SIZE`: requested bin size per axis in meters; the bin count
    /// is `ceil(extent / size)` and the bins are then stretched to fit.
    FixedBinSize(Vec3),
    /// `FIXED_DENSITY`: shapes per bin `k`; bins per axis are
    /// `max(1, int(d * (k n / V)^(1/3)))` (`Compute_Grid_Resolution`).
    FixedDensity(f64),
}

/// One collision shape seen by the broadphase: its AABB, the body it belongs
/// to (`None` for an inactive shape, `UINT_MAX` in C++) and its collision
/// family bits and mask (`short2` of `ChCollisionData::shape_data.fam_rigid`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridShape {
    pub aabb_min: Vec3,
    pub aabb_max: Vec3,
    pub body: Option<usize>,
    pub family: i16,
    pub mask: i16,
}

/// Body flags of `ChCollisionData::state_data`: `active_rigid` and
/// `collide_rigid`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridBody {
    pub active: bool,
    pub collide: bool,
}

/// Grid and candidate pairs: `bins_per_axis`, `bin_size`, `global_origin`
/// and `pair_shapeIDs` of `ChCollisionData`, each pair as (lower, higher)
/// shape index in broadphase order (by bin, then by shape order in the bin).
#[derive(Clone, Debug, PartialEq)]
pub struct GridOutcome {
    pub bins_per_axis: [u32; 3],
    pub bin_size: Vec3,
    pub origin: Vec3,
    /// Upper grid corner (`max_bounding_point`).
    pub top: Vec3,
    pub pairs: Vec<(usize, usize)>,
    /// Shape–bin intersections sorted by bin, then shape (`bin_number`
    /// and `bin_aabb_number` after the sort), as (bin index, shape).
    pub entries: Vec<(u64, usize)>,
}

pub(super) fn axes(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn vec(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

// HashMin: floor of the scaled position.
pub(super) fn hash_min(p: [f64; 3], inv: [f64; 3]) -> [i64; 3] {
    [0, 1, 2].map(|i| (p[i] * inv[i]).floor() as i32 as i64)
}

// HashMax: ceil of the scaled position minus one.
fn hash_max(p: [f64; 3], inv: [f64; 3]) -> [i64; 3] {
    [0, 1, 2].map(|i| (p[i] * inv[i]).ceil() as i32 as i64 - 1)
}

// Hash_Index.
pub(super) fn hash_index(c: [i64; 3], bins: [u32; 3]) -> u64 {
    let b = bins.map(u64::from);
    (c[2] as u64 * b[1]) * b[0] + c[1] as u64 * b[0] + c[0] as u64
}

fn valid_vec(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Candidate shape pairs of `ChBroadphase::Process` on a one-level grid.
///
/// A pair is reported when both shapes have a body, the bodies differ, both
/// bodies collide, at least one is active, each family is in the other's
/// mask and the AABBs overlap (touching counts). The grid spans the union of
/// the AABBs of shapes on colliding bodies, inflated by 1e-3 of its size.
/// With no such shape there is no grid: the outcome has zero bins and no
/// pairs.
///
/// Two C++ defects are not reproduced unless `compiled_quirks` is set:
/// an AABB of zero thickness lying exactly on a bin boundary gets
/// `HashMax < HashMin` (ChCollisionUtils.h:44-60), so C++ stores it in no
/// bin and drops its pairs; the documented mode bins it where it lies.
/// Shapes of non-colliding bodies are left out of the bins in both modes;
/// C++ bins them although they are outside the grid bounds
/// (ChBroadphase.cpp:57 against :280-285), which overruns its bin arrays
/// when such a shape lies outside, and they never form pairs.
///
/// Returns `None`, with nothing stored, for more than [`MAX_GRID_SHAPES`]
/// shapes or [`MAX_GRID_BODIES`] bodies, a body index out of range, a
/// non-finite or inverted AABB, a bad grid parameter (zero bins, size or
/// density not finite and positive), a grid whose extent is zero on an axis,
/// more than [`MAX_GRID_BINS`] bins, more than [`MAX_BIN_ENTRIES`]
/// shape–bin intersections, more than [`MAX_PAIR_TESTS`] shape pairs
/// sharing a bin or more than [`MAX_GRID_PAIRS`] pairs.
pub fn grid_broadphase(
    shapes: &[GridShape],
    bodies: &[GridBody],
    grid: GridType,
    compiled_quirks: bool,
) -> Option<GridOutcome> {
    grid_broadphase_bounded(shapes, bodies, grid, compiled_quirks, None)
}

/// [`grid_broadphase`] with the box of the 3-DOF particles
/// (`part_min_bounding_point`, `part_max_bounding_point`) merged into the
/// bounds before the inflation, as `DetermineBoundingBox` does when the
/// system holds particles. The box takes part only when a colliding shape
/// makes a grid. `None` also for a non-finite or inverted box.
pub fn grid_broadphase_bounded(
    shapes: &[GridShape],
    bodies: &[GridBody],
    grid: GridType,
    compiled_quirks: bool,
    particles: Option<(Vec3, Vec3)>,
) -> Option<GridOutcome> {
    if let Some((a, b)) = particles {
        if !valid_vec(a) || !valid_vec(b) || a.x > b.x || a.y > b.y || a.z > b.z {
            return None;
        }
    }
    if shapes.len() > MAX_GRID_SHAPES || bodies.len() > MAX_GRID_BODIES {
        return None;
    }
    for s in shapes {
        let lo = axes(s.aabb_min);
        let hi = axes(s.aabb_max);
        if !valid_vec(s.aabb_min) || !valid_vec(s.aabb_max) || (0..3).any(|i| lo[i] > hi[i]) {
            return None;
        }
        if s.body.is_some_and(|b| b >= bodies.len()) {
            return None;
        }
    }
    match grid {
        GridType::FixedResolution(r) if r.contains(&0) => return None,
        GridType::FixedBinSize(b) if !(valid_vec(b) && b.x > 0. && b.y > 0. && b.z > 0.) => {
            return None
        }
        GridType::FixedDensity(k) if !(k.is_finite() && k > 0.) => return None,
        _ => {}
    }
    let colliding = |s: &GridShape| s.body.is_some_and(|b| bodies[b].collide);

    // DetermineBoundingBox: union of the colliding AABBs, inflated.
    let mut lo = [f64::MAX; 3];
    let mut hi = [-f64::MAX; 3];
    let mut any = false;
    for s in shapes.iter().filter(|s| colliding(s)) {
        any = true;
        let (a, b) = (axes(s.aabb_min), axes(s.aabb_max));
        for i in 0..3 {
            lo[i] = lo[i].min(a[i]);
            hi[i] = hi[i].max(b[i]);
        }
    }
    if let (true, Some((a, b))) = (any, particles) {
        let (a, b) = (axes(a), axes(b));
        for i in 0..3 {
            lo[i] = lo[i].min(a[i]);
            hi[i] = hi[i].max(b[i]);
        }
    }
    if !any {
        return Some(GridOutcome {
            bins_per_axis: [0; 3],
            bin_size: Vec3::default(),
            origin: Vec3::default(),
            top: Vec3::default(),
            pairs: Vec::new(),
            entries: Vec::new(),
        });
    }
    let size = [0, 1, 2].map(|i| hi[i] - lo[i]);
    let origin = [0, 1, 2].map(|i| lo[i] - 1e-3 * size[i]);
    let top = [0, 1, 2].map(|i| hi[i] + 1e-3 * size[i]);
    // ComputeTopLevelResolution.
    let diag = [0, 1, 2].map(|i| (top[i] - origin[i]).abs());
    if diag.contains(&0.) {
        return None;
    }
    let bins: [i64; 3] = match grid {
        GridType::FixedResolution(r) => r.map(i64::from),
        GridType::FixedBinSize(b) => {
            let b = axes(b);
            [0, 1, 2].map(|i| (diag[i] / b[i]).ceil().min(i32::MAX as f64) as i64)
        }
        GridType::FixedDensity(k) => {
            let v = diag[0] * diag[1] * diag[2];
            let f = (k * shapes.len() as f64 / v).powf(1.0 / 3.0);
            [0, 1, 2].map(|i| ((diag[i] * f).min(i32::MAX as f64) as i64).max(1))
        }
    };
    // Three counts below 2^32 can exceed 64 bits: multiply with a check.
    let count = bins
        .iter()
        .try_fold(1u64, |p, &b| p.checked_mul(u64::try_from(b).ok()?));
    if bins.iter().any(|&b| b < 1) || count.is_none_or(|n| n > MAX_GRID_BINS) {
        return None;
    }
    let bins = bins.map(|b| b as u32);
    let bin_size = [0, 1, 2].map(|i| diag[i] / f64::from(bins[i]));
    let inv = bin_size.map(|b| 1.0 / b);

    // OffsetAABB, then the bins of each shape (f_Count/Store_AABB_BIN_Intersection).
    let offset: Vec<([f64; 3], [f64; 3])> = shapes
        .iter()
        .map(|s| {
            let (a, b) = (axes(s.aabb_min), axes(s.aabb_max));
            (
                [0, 1, 2].map(|i| a[i] - origin[i]),
                [0, 1, 2].map(|i| b[i] - origin[i]),
            )
        })
        .collect();
    let last = bins.map(|b| i64::from(b) - 1);
    let range = |index: usize| {
        let (a, b) = offset[index];
        let gmin = hash_min(a, inv).map(|g| g.max(0));
        let mut gmax = hash_max(b, inv);
        for i in 0..3 {
            gmax[i] = gmax[i].min(last[i]);
            if !compiled_quirks {
                gmax[i] = gmax[i].max(gmin[i].min(last[i]));
            }
        }
        (gmin, gmax)
    };
    let mut total = 0u64;
    for (index, _) in shapes.iter().enumerate().filter(|(_, s)| colliding(s)) {
        let (gmin, gmax) = range(index);
        total += (0..3)
            .map(|i| (gmax[i] - gmin[i] + 1).max(0) as u64)
            .product::<u64>();
        if total > MAX_BIN_ENTRIES {
            return None;
        }
    }
    let mut entries: Vec<(u64, usize)> = Vec::with_capacity(total as usize);
    for (index, _) in shapes.iter().enumerate().filter(|(_, s)| colliding(s)) {
        let (gmin, gmax) = range(index);
        for x in gmin[0]..=gmax[0] {
            for y in gmin[1]..=gmax[1] {
                for z in gmin[2]..=gmax[2] {
                    entries.push((hash_index([x, y, z], bins), index));
                }
            }
        }
    }
    // Thrust_Sort_By_Key is a stable radix sort: shapes keep index order in a bin.
    entries.sort_unstable();
    let tests: u64 = entries
        .chunk_by(|a, b| a.0 == b.0)
        .map(|g| (g.len() as u64 * (g.len() as u64 - 1)) / 2)
        .sum();
    if tests > MAX_PAIR_TESTS {
        return None;
    }

    // f_Store_AABB_AABB_Intersection over the active bins. Reserve the
    // largest possible list once instead of doubling.
    let mut pairs = Vec::with_capacity((tests as usize).min(MAX_GRID_PAIRS));
    for group in entries.chunk_by(|a, b| a.0 == b.0) {
        let bin = group[0].0;
        for (i, &(_, a)) in group.iter().enumerate() {
            let sa = &shapes[a];
            let body_a = sa.body.unwrap_or(usize::MAX);
            let (amin, amax) = offset[a];
            for &(_, b) in &group[i + 1..] {
                let sb = &shapes[b];
                let body_b = sb.body.unwrap_or(usize::MAX);
                if body_a == body_b || (!bodies[body_a].active && !bodies[body_b].active) {
                    continue;
                }
                if (sa.mask & sb.family) == 0 || (sb.mask & sa.family) == 0 {
                    continue;
                }
                let (bmin, bmax) = offset[b];
                if !(0..3).all(|k| amin[k] <= bmax[k] && bmin[k] <= amax[k]) {
                    continue;
                }
                // current_bin: report the pair only in the bin of the overlap's lower corner.
                let corner = [0, 1, 2].map(|k| amin[k].max(bmin[k]));
                if hash_index(hash_min(corner, inv), bins) != bin {
                    continue;
                }
                if pairs.len() == MAX_GRID_PAIRS {
                    return None;
                }
                pairs.push((a.min(b), a.max(b)));
            }
        }
    }
    Some(GridOutcome {
        bins_per_axis: bins,
        bin_size: vec(bin_size),
        origin: vec(origin),
        top: vec(top),
        pairs,
        entries,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shape(lo: [f64; 3], hi: [f64; 3], body: usize) -> GridShape {
        GridShape {
            aabb_min: vec(lo),
            aabb_max: vec(hi),
            body: Some(body),
            family: 1,
            mask: 0x7fff,
        }
    }

    const BODY: GridBody = GridBody {
        active: true,
        collide: true,
    };

    #[test]
    fn flat_box_on_a_bin_boundary_keeps_its_pairs() {
        // Two slabs fix the grid at 1 x 1 x 2 bins; the flat box sits on the
        // scaled height where ceil - 1 falls below floor (an exact bin boundary).
        let mut shapes = vec![
            shape([0., 0., 0.], [4., 4., 0.5], 0),
            shape([0., 0., 3.5], [4., 4., 4.], 1),
            shape([1., 1., 2.], [2., 2., 2.], 2),
            shape([1.5, 1.5, 1.], [2.5, 2.5, 3.], 3),
        ];
        let bodies = [BODY; 4];
        let grid = GridType::FixedResolution([1, 1, 2]);
        let g = grid_broadphase(&shapes, &bodies, grid, false).unwrap();
        let inv = 1.0 / g.bin_size.z;
        let mut z = 2.0f64;
        for step in 0..64i64 {
            let c = f64::from_bits(
                (2.0f64.to_bits() as i64
                    + if step % 2 == 0 {
                        step / 2
                    } else {
                        -(step + 1) / 2
                    }) as u64,
            );
            if (c - g.origin.z) * inv == 1.0 {
                z = c;
                break;
            }
        }
        assert_eq!((z - g.origin.z) * inv, 1.0);
        shapes[2].aabb_min.z = z;
        shapes[2].aabb_max.z = z;
        let fixed = grid_broadphase(&shapes, &bodies, grid, false).unwrap();
        let compiled = grid_broadphase(&shapes, &bodies, grid, true).unwrap();
        assert_eq!(fixed.pairs, vec![(2, 3)]);
        assert!(compiled.pairs.is_empty());
    }

    #[test]
    fn filters_and_rejections() {
        let mut shapes = vec![
            shape([0.; 3], [1.; 3], 0),
            shape([0.5; 3], [1.5; 3], 1),
            shape([0.5; 3], [1.5; 3], 0),
        ];
        let mut bodies = vec![BODY, BODY];
        let grid = GridType::FixedResolution([3, 3, 3]);
        let both = grid_broadphase(&shapes, &bodies, grid, false)
            .unwrap()
            .pairs;
        assert_eq!(both, vec![(0, 1), (1, 2)]);
        bodies[1].active = false;
        assert_eq!(
            grid_broadphase(&shapes, &bodies, grid, false)
                .unwrap()
                .pairs
                .len(),
            2
        );
        bodies[0].active = false;
        assert!(grid_broadphase(&shapes, &bodies, grid, false)
            .unwrap()
            .pairs
            .is_empty());
        bodies[0].active = true;
        shapes[1].mask = 0x7ffe;
        assert!(grid_broadphase(&shapes, &bodies, grid, false)
            .unwrap()
            .pairs
            .is_empty());
        shapes[1].mask = 0x7fff;
        shapes[1].body = None;
        assert!(grid_broadphase(&shapes, &bodies, grid, false)
            .unwrap()
            .pairs
            .is_empty());
        shapes[1].body = Some(2);
        assert!(grid_broadphase(&shapes, &bodies, grid, false).is_none());
        shapes[1].body = Some(1);
        shapes[1].aabb_max.x = 0.4;
        assert!(grid_broadphase(&shapes, &bodies, grid, false).is_none());
        shapes[1].aabb_max.x = f64::NAN;
        assert!(grid_broadphase(&shapes, &bodies, grid, false).is_none());
        shapes[1].aabb_max.x = 1.5;
        assert!(grid_broadphase(
            &shapes,
            &bodies,
            GridType::FixedResolution([0, 1, 1]),
            false
        )
        .is_none());
        let corners = [shape([0.; 3], [1e-3; 3], 0), shape([0.999; 3], [1.; 3], 1)];
        assert!(grid_broadphase(
            &corners,
            &bodies,
            GridType::FixedResolution([256, 256, 256]),
            false
        )
        .is_some());
        assert!(grid_broadphase(
            &corners,
            &bodies,
            GridType::FixedResolution([256, 256, 257]),
            false
        )
        .is_none());
        // 2^20 shape-bin intersections are accepted, one more is not: a wide
        // box covers 1022 x 1022 bins, point boxes at bin centres fill the rest.
        let r = GridType::FixedResolution([1024, 1024, 1]);
        let mut many = vec![shape([0.; 3], [1.; 3], 0)];
        let g = grid_broadphase(&many, &bodies, r, false).unwrap();
        let point = |i: usize| {
            let p = [
                g.origin.x + (i % 1024) as f64 * g.bin_size.x + 0.5 * g.bin_size.x,
                g.origin.y + 0.5 * g.bin_size.y,
                0.5,
            ];
            shape(p, p, 1)
        };
        many.extend((0..(1 << 20) - 1022 * 1022).map(point));
        assert_eq!(
            grid_broadphase(&many, &bodies, r, false).map(|o| o.bins_per_axis),
            Some([1024, 1024, 1])
        );
        many.push(point(0));
        assert!(grid_broadphase(&many, &bodies, r, false).is_none());
        // 11585 shapes in one bin give 11585 * 11584 / 2 pair tests, within
        // 2^26 (all on one body, so none reported); one more passes it.
        let one = GridType::FixedResolution([1, 1, 1]);
        let mut crowd: Vec<GridShape> = (0..11585)
            .map(|i| shape([i as f64 * 1e-5; 3], [1.; 3], 0))
            .collect();
        assert_eq!(
            grid_broadphase(&crowd, &bodies, one, false).map(|o| o.pairs.len()),
            Some(0)
        );
        crowd.push(crowd[0]);
        assert!(grid_broadphase(&crowd, &bodies, one, false).is_none());
        // 1448 overlapping shapes on bodies of their own report
        // 1448 * 1447 / 2 pairs, within 2^20; one more passes it by 500.
        let own = [BODY; 1449];
        let mut crowd: Vec<GridShape> = (0..1448)
            .map(|i| shape([i as f64 * 1e-4; 3], [1.; 3], i))
            .collect();
        assert_eq!(
            grid_broadphase(&crowd, &own, one, false).map(|o| o.pairs.len()),
            Some(1448 * 1447 / 2)
        );
        crowd.push(shape([0.; 3], [1.; 3], 1448));
        assert!(grid_broadphase(&crowd, &own, one, false).is_none());
        // A last box that touches 948 of them reaches 2^20 pairs, the most;
        // one that touches 949 passes it.
        crowd[1448] = shape([-1.; 3], [0.09475; 3], 1448);
        assert_eq!(
            grid_broadphase(&crowd, &own, one, false).map(|o| o.pairs.len()),
            Some(MAX_GRID_PAIRS)
        );
        crowd[1448].aabb_max = vec([0.09485; 3]);
        assert!(grid_broadphase(&crowd, &own, one, false).is_none());
        assert!(grid_broadphase(&shapes, &bodies, GridType::FixedDensity(0.), false).is_none());
        assert!(grid_broadphase(
            &shapes,
            &bodies,
            GridType::FixedBinSize(Vec3::new(1., -1., 1.)),
            false
        )
        .is_none());
        let flat = [shape([0., 0., 1.], [1., 1., 1.], 0)];
        assert!(grid_broadphase(&flat, &bodies, grid, false).is_none());
        let none = grid_broadphase(&[], &[], grid, false).unwrap();
        assert_eq!((none.bins_per_axis, none.pairs.len()), ([0; 3], 0));
    }
}
