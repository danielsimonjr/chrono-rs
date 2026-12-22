//! Sparse SPH neighbor search following the 27-cell stencil in
//! `src/chrono_fsi/sph/physics/SphCollisionSystem.cu`.
//!
//! A sparse cell map replaces the CUDA bounded grid. Each pair occurs only
//! once, so symmetric force updates can be performed in a single pass.

mod periodic;
pub(crate) use periodic::image;
pub use periodic::PeriodicDomain;

use crate::math::Vec3;
use std::collections::HashMap;

/// Reusable storage for a uniform grid of particles. Memory scales with
/// the particle and neighbor counts, independently of the volume occupied.
#[derive(Clone, Debug, Default)]
pub struct NeighborGrid {
    heads: HashMap<[i64; 3], usize>,
    next: Vec<Option<usize>>,
    pairs: Vec<(usize, usize)>,
}

/// Pairs of one fluid or [NeighborGrid::pairs] search. A dense wasm32 cloud
/// stops at 2^21 pairs (32 MiB of pairs) and the step fails with its state
/// unchanged.
pub const MAX_PAIRS: usize = if cfg!(target_arch = "wasm32") {
    1 << 21
} else {
    usize::MAX
};

struct Search {
    sources: usize,
    inclusive: bool,
    limit: usize,
}

impl NeighborGrid {
    /// Reuse the most recent successful search for additional passes over
    /// the same positions. Only valid until the next search starts.
    pub(crate) fn current_pairs(&self) -> &[(usize, usize)] {
        &self.pairs
    }

    /// Rebuild and return lexicographically sorted `(i, j)` with `i < j` and
    /// distance strictly less than the full kernel support radius. Coincident
    /// particles are neighbors. Add self-density terms separately.
    ///
    /// Returns `None` for nonfinite positions, a nonpositive or nonfinite
    /// radius, or more than [MAX_PAIRS] pairs.
    pub fn pairs(&mut self, positions: &[Vec3], support_radius: f64) -> Option<&[(usize, usize)]> {
        self.search(positions, support_radius, false, MAX_PAIRS)
    }

    /// As [Self::pairs], with minimum-image distances along the periodic axes.
    /// Positions may lie outside the domain. Each periodic axis must contain
    /// at least three cells of width at least `support_radius`.
    pub fn periodic_pairs(
        &mut self,
        positions: &[Vec3],
        support_radius: f64,
        domain: PeriodicDomain,
    ) -> Option<&[(usize, usize)]> {
        self.fluid_pairs(positions, positions.len(), support_radius, Some(domain))
    }

    /// Append walls after the fluid particles. Only fluid points enter the
    /// spatial index, so walls query nearby fluid without generating any
    /// wall-wall candidates, even when many layers share a cell.
    pub(crate) fn fluid_pairs(
        &mut self,
        positions: &[Vec3],
        particles: usize,
        radius: f64,
        domain: Option<PeriodicDomain>,
    ) -> Option<&[(usize, usize)]> {
        if particles > positions.len() || !radius.is_finite() || radius <= 0. {
            return None;
        }
        let search = Search {
            sources: particles,
            inclusive: false,
            limit: MAX_PAIRS,
        };
        if let Some(domain) = domain {
            let stencil = domain.stencil(radius)?;
            self.scan(positions, radius, search, stencil, |a, b| {
                domain.displacement(a, b)
            })
        } else {
            self.open(positions, radius, search)
        }
    }

    /// Peridynamic horizons include their boundary. Stop dense clouds
    /// before allocating a pair list larger than the caller can process.
    pub(crate) fn search(
        &mut self,
        positions: &[Vec3],
        support_radius: f64,
        inclusive: bool,
        limit: usize,
    ) -> Option<&[(usize, usize)]> {
        if !support_radius.is_finite() || support_radius <= 0.0 {
            return None;
        }
        self.open(
            positions,
            support_radius,
            Search {
                sources: positions.len(),
                inclusive,
                limit,
            },
        )
    }

    fn open(
        &mut self,
        positions: &[Vec3],
        support_radius: f64,
        search: Search,
    ) -> Option<&[(usize, usize)]> {
        self.scan(
            positions,
            support_radius,
            search,
            |p| [p.x, p.y, p.z].map(|v| open_stencil(v, support_radius)),
            |a, b| a - b,
        )
    }

    fn scan(
        &mut self,
        positions: &[Vec3],
        support_radius: f64,
        search: Search,
        stencil: impl Fn(Vec3) -> [[i64; 3]; 3],
        displacement: impl Fn(Vec3, Vec3) -> Vec3,
    ) -> Option<&[(usize, usize)]> {
        self.heads.clear();
        self.next.clear();
        self.pairs.clear();
        self.next.try_reserve(search.sources).ok()?;
        let radius_sq = support_radius * support_radius;
        for (j, &p) in positions.iter().enumerate() {
            if !p.is_finite() {
                return None;
            }
            let [xs, ys, zs] = stencil(p);
            let key = [xs[1], ys[1], zs[1]];
            for x in xs {
                for y in ys {
                    for z in zs {
                        let mut current = self.heads.get(&[x, y, z]).copied();
                        while let Some(i) = current {
                            let delta = displacement(p, positions[i]);
                            let in_range = if search.inclusive {
                                delta.norm() <= support_radius
                            } else if radius_sq.is_normal() {
                                delta.norm_squared() < radius_sq
                            } else {
                                delta.norm() < support_radius
                            };
                            if in_range {
                                if self.pairs.len() == search.limit {
                                    return None;
                                }
                                self.pairs.try_reserve(1).ok()?;
                                self.pairs.push((i, j));
                            }
                            current = self.next[i];
                        }
                    }
                }
            }
            // Only prior particles are present, excluding self and duplicates.
            if j < search.sources {
                self.next.push(self.heads.insert(key, j));
            }
        }
        self.pairs.sort_unstable();
        Some(&self.pairs)
    }
}

// Keep stencil offsets representable even when a coordinate/radius
// overflows. The exact distance test rejects extra candidates.
const CELL_LIMIT: f64 = (1_u64 << 52) as f64;

fn open_stencil(value: f64, radius: f64) -> [i64; 3] {
    let cell = (value / radius).floor().clamp(-CELL_LIMIT, CELL_LIMIT) as i64;
    [cell - 1, cell, cell + 1]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walls_do_not_pair_with_each_other() {
        let domain =
            PeriodicDomain::new(Vec3::ZERO, Vec3::new(1., 1., 1.), [true, false, false]).unwrap();
        let mut grid = NeighborGrid::default();
        let mut points = vec![Vec3::X * 0.99, Vec3::X * 0.01];
        points.resize(1026, Vec3::ZERO);
        for boundary in [None, Some(domain)] {
            let pairs = grid.fluid_pairs(&points, 2, 0.05, boundary).unwrap();
            assert_eq!(pairs.len(), if boundary.is_some() { 2049 } else { 1024 });
            assert!(pairs.iter().all(|&(i, j)| i < 2 && i < j));
            assert!(grid
                .fluid_pairs(&points, 0, 0.05, boundary)
                .unwrap()
                .is_empty());
        }
    }

    #[test]
    fn matches_brute_force_after_motion_and_support_changes() {
        let mut grid = NeighborGrid::default();
        let mut points: Vec<_> = (0..240)
            .map(|i| {
                Vec3::new(
                    (i * 17 % 37) as f64 - 18.0,
                    (i * 29 % 47) as f64 - 23.0,
                    (i * 7 % 13) as f64 - 6.0,
                ) * 0.1
            })
            .collect();
        for radius in [0.4, 1.2, 0.3] {
            let mut expected = vec![];
            for (i, &a) in points.iter().enumerate() {
                for (j, &b) in points.iter().enumerate().skip(i + 1) {
                    if (a - b).norm_squared() < radius * radius {
                        expected.push((i, j));
                    }
                }
            }
            assert!(!expected.is_empty());
            assert_eq!(grid.pairs(&points, radius).unwrap(), expected);
            points.reverse();
            points[0] = Vec3::ZERO;
        }
        assert!(grid.pairs(&[], 1.0).unwrap().is_empty());
    }

    #[test]
    fn diagonal_neighbors_coincidence_and_exact_cutoff() {
        let mut grid = NeighborGrid::default();
        let p = Vec3::new(0.25, 0.25, 0.25);
        assert_eq!(
            grid.pairs(&[-p, p, p, p + Vec3::X], 1.0).unwrap(),
            &[(0, 1), (0, 2), (1, 2)]
        );
    }

    #[test]
    fn invalid_inputs_and_extreme_scales() {
        let mut grid = NeighborGrid::default();
        for radius in [-1.0, 0.0, f64::NAN, f64::INFINITY] {
            assert!(grid.pairs(&[], radius).is_none());
        }
        assert!(grid
            .pairs(&[Vec3::ZERO, Vec3::X * f64::INFINITY], 1.0)
            .is_none());
        for r in [1e-200, 1e200] {
            let huge = Vec3::X * f64::MAX;
            let points = [Vec3::ZERO, Vec3::X * (0.5 * r), huge, huge];
            assert_eq!(grid.pairs(&points, r).unwrap(), &[(0, 1), (2, 3)]);
        }
    }
}
