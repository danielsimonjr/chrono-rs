//! Periodic images and exact cell tiling following MinimumImageShift in
//! SphGeneral.cuh and the domain grid in ChFsiFluidSystemSPH.cpp.

use super::{open_stencil, Vec3, CELL_LIMIT};

/// Rectangular domain with independently periodic X, Y and Z axes.
/// Disabled dimensions are unbounded and never change a displacement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PeriodicDomain {
    min: Vec3,
    max: Vec3,
    // A zero period denotes an open axis, as in SphGeneral.cuh.
    period: Vec3,
}

impl PeriodicDomain {
    /// All three bounds must have finite, strictly positive spans.
    pub fn new(min: Vec3, max: Vec3, axes: [bool; 3]) -> Option<Self> {
        let span = max - min;
        if !span.is_finite() || span.x <= 0. || span.y <= 0. || span.z <= 0. {
            return None;
        }
        let period = Vec3::new(
            if axes[0] { span.x } else { 0. },
            if axes[1] { span.y } else { 0. },
            if axes[2] { span.z } else { 0. },
        );
        Some(Self { min, max, period })
    }

    /// Map periodic coordinates to their half-open intervals `[min, max)`.
    #[must_use]
    pub fn wrap(self, position: Vec3) -> Vec3 {
        let wrap = |x: f64, lo: f64, hi: f64, period: f64| {
            if period == 0. || (lo <= x && x < hi) || !x.is_finite() {
                return x;
            }
            if x == hi {
                return lo;
            }
            let delta = image(x, lo, period);
            let mapped = if delta < 0. { hi + delta } else { lo + delta };
            // A remainder smaller than one ulp of the upper bound can
            // round back onto that bound. Both endpoints represent lo.
            if mapped < hi {
                mapped.max(lo)
            } else {
                lo
            }
        };
        Vec3::new(
            wrap(position.x, self.min.x, self.max.x, self.period.x),
            wrap(position.y, self.min.y, self.max.y, self.period.y),
            wrap(position.z, self.min.z, self.max.z, self.period.z),
        )
    }

    /// Minimum-image `a - b`, including for markers many periods apart.
    #[must_use]
    pub fn displacement(self, a: Vec3, b: Vec3) -> Vec3 {
        Vec3::new(
            image(a.x, b.x, self.period.x),
            image(a.y, b.y, self.period.y),
            image(a.z, b.z, self.period.z),
        )
    }

    /// Require three distinct stencil cells per periodic axis.
    pub fn supports(self, support_radius: f64) -> bool {
        support_radius.is_finite()
            && support_radius > 0.
            && self
                .periods()
                .into_iter()
                .all(|p| p == 0. || p / support_radius >= 3.)
    }

    fn periods(self) -> [f64; 3] {
        [self.period.x, self.period.y, self.period.z]
    }

    pub(super) fn stencil(self, radius: f64) -> Option<impl Fn(Vec3) -> [[i64; 3]; 3]> {
        if !self.supports(radius) {
            return None;
        }
        // Tiling the full period avoids a short last bin that could hide
        // pairs across the seam. Capping the count only widens cells.
        let axes = self.periods().map(|period| {
            if period == 0. {
                return None;
            }
            // Rounding the width and dividing opposite-signed remainders
            // can move a bin boundary by several ulps of the full period.
            // Leave that slack in each cell. Removing just one bin gives
            // too little slack at large counts. With only three cells the
            // stencil already covers the entire axis.
            let slack = 8. * (period * f64::EPSILON).max(f64::from_bits(1));
            let count = (period / (radius + slack)).floor().clamp(3., CELL_LIMIT);
            Some((period, period / count, count as i64))
        });
        Some(move |p: Vec3| {
            let coords = [p.x, p.y, p.z];
            std::array::from_fn(|i| {
                let Some((period, width, count)) = axes[i] else {
                    return open_stencil(coords[i], radius);
                };
                // A periodic grid can start at zero regardless of the box
                // origin. Reduce before dividing to avoid giant cell IDs.
                let cell = ((coords[i] % period) / width).floor() as i64;
                [cell - 1, cell, cell + 1].map(|c| c.rem_euclid(count))
            })
        })
    }
}

/// Signed separation `a - b` on the nearest periodic image, for the box length `period` (zero for
/// an open axis). An exact half period takes the even image, like `rint` in SphGeneral.cuh.
pub(crate) fn image(a: f64, b: f64, period: f64) -> f64 {
    let delta = a - b;
    if period == 0. || delta.abs() <= 0.5 * period {
        return delta;
    }
    // Reduce each coordinate separately so subtracting large excursions
    // cannot overflow or discard the smaller coordinate's contribution.
    let center = |v: f64| {
        let other = v - period.copysign(v);
        if other.abs() < v.abs() {
            other
        } else {
            v
        }
    };
    let reduced = center(center(a % period) - center(b % period));
    // At an exact half-period, Chrono's rint chooses the even image.
    if reduced.abs() == 0.5 * period && delta.is_finite() {
        let turns = delta / period;
        if turns.abs().fract() == 0.5 {
            return (turns - turns.round_ties_even()) * period;
        }
    }
    reduced
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::neighbors::NeighborGrid;

    #[test]
    fn every_mask_matches_brute_force_for_unwrapped_markers() {
        // Binary fractions make minimum-image arithmetic exact on this set.
        let lo = Vec3::new(-4., -2., -5.);
        let span = Vec3::new(3.25, 4.75, 6.5);
        let mut positions: Vec<_> = (0..180)
            .map(|i| {
                Vec3::new(
                    (i * 13 % 101) as f64 - 52.,
                    (i * 29 % 157) as f64 - 83.,
                    (i * 53 % 211) as f64 - 101.,
                ) * 0.125
            })
            .collect();
        positions.extend([lo, lo, lo + span, lo + span * 13., lo - span * 7.]);
        let mut grid = NeighborGrid::default();
        for mask in 0..8 {
            let axes = [mask & 1 != 0, mask & 2 != 0, mask & 4 != 0];
            let domain = PeriodicDomain::new(lo, lo + span, axes).unwrap();
            for radius in [1., 0.625] {
                let mut expected = Vec::new();
                for (i, &a) in positions.iter().enumerate() {
                    for (j, &b) in positions.iter().enumerate().skip(i + 1) {
                        let mut d = a - b;
                        for (periodic, component, width) in [
                            (axes[0], &mut d.x, span.x),
                            (axes[1], &mut d.y, span.y),
                            (axes[2], &mut d.z, span.z),
                        ] {
                            if periodic {
                                *component -= width * (*component / width).round_ties_even();
                            }
                        }
                        if d.norm_squared() < radius * radius {
                            expected.push((i, j));
                        }
                    }
                }
                assert_eq!(
                    grid.periodic_pairs(&positions, radius, domain).unwrap(),
                    expected,
                    "mask {mask}"
                );
                if mask == 0 {
                    assert_eq!(grid.pairs(&positions, radius).unwrap(), expected);
                }
                positions.reverse();
            }
        }
    }

    #[test]
    fn rounded_seam_cells_keep_neighbors_strictly_inside_support() {
        let mut grid = NeighborGrid::default();
        for (lo, hi, radius, a, b) in [
            // With 100 bins the quotients round into cells 3 and 5.
            (
                -0.955,
                0.045,
                0.01,
                0.039999999999999994,
                -0.9500000000000001,
            ),
            // At a trillion bins, subtracting one from the count still
            // leaves this pair two cells apart.
            (
                -0.9371241406425,
                0.0628758593575,
                1e-12,
                0.06287585935706286,
                -0.9371241406419372,
            ),
        ] {
            let domain = PeriodicDomain::new(
                Vec3::new(lo, 0., 0.),
                Vec3::new(hi, 1., 1.),
                [true, false, false],
            )
            .unwrap();
            let points = [Vec3::X * a, Vec3::X * b];
            assert_eq!(points.map(|p| domain.wrap(p)), points);
            let delta = domain.displacement(points[0], points[1]);
            assert!(delta.x < 0. && delta.norm() < radius);
            assert_eq!(
                grid.periodic_pairs(&points, radius, domain).unwrap(),
                &[(0, 1)]
            );

            // Extra width must affect only the candidate search.
            let cutoff = [Vec3::ZERO, Vec3::X * radius];
            assert_eq!(domain.displacement(cutoff[1], cutoff[0]).norm(), radius);
            assert!(grid
                .periodic_pairs(&cutoff, radius, domain)
                .unwrap()
                .is_empty());
        }
    }

    #[test]
    fn exact_tiling_finds_pairs_across_short_remainder_and_corners() {
        let extent = Vec3::new(5.25, 5.25, 5.25);
        let domain = PeriodicDomain::new(Vec3::ZERO, extent, [true; 3]).unwrap();
        let mut grid = NeighborGrid::default();
        // Unit bins plus a short sixth bin would miss 4.875 and 0.
        let points = [Vec3::ZERO, Vec3::new(4.875, 4.875, 4.875), Vec3::X * 4.25];
        assert_eq!(
            grid.periodic_pairs(&points, 1., domain).unwrap(),
            &[(0, 1), (1, 2)]
        );
        // Pair (0, 2) lies exactly at the cutoff and is excluded.
        let short = PeriodicDomain::new(Vec3::ZERO, Vec3::new(3., 3., 3.), [true; 3]).unwrap();
        assert_eq!(
            grid.periodic_pairs(&[Vec3::ZERO, Vec3::X * -2.5, Vec3::X * 9.], 1., short)
                .unwrap(),
            &[(0, 1), (0, 2), (1, 2)]
        );
    }

    #[test]
    fn wrapping_and_minimum_images_use_only_active_axes() {
        let lo = Vec3::new(-3., -2., -1.);
        let hi = Vec3::new(1., 2., 7.);
        let domain = PeriodicDomain::new(lo, hi, [true, false, true]).unwrap();
        assert_eq!(domain.wrap(hi), Vec3::new(-3., 2., -1.));
        assert_eq!(domain.wrap(lo), lo);
        let p = Vec3::new(-81.5, 200., 84.5);
        let wrapped = Vec3::new(-1.5, 200., 4.5);
        assert_eq!(domain.wrap(p), wrapped);
        assert_eq!(domain.displacement(p, wrapped), Vec3::ZERO);
        let d = Vec3::new(6., -100., -4.);
        let expected = Vec3::new(-2., -100., -4.);
        assert_eq!(domain.displacement(d, Vec3::ZERO), expected);
        assert_eq!(domain.displacement(Vec3::ZERO, d), -expected);
    }

    #[test]
    fn distant_images_do_not_overflow_or_erase_local_offsets() {
        let domain =
            PeriodicDomain::new(Vec3::ZERO, Vec3::new(4., 1., 1.), [true, false, false]).unwrap();
        let huge = Vec3::X * f64::MAX;
        let near = Vec3::X * 0.25;
        assert_eq!(domain.wrap(-huge), Vec3::ZERO);
        assert_eq!(domain.displacement(huge, -huge), Vec3::ZERO);
        assert_eq!(domain.displacement(huge, near), -near);
        let mut grid = NeighborGrid::default();
        for radius in [0.5, 1e-200] {
            let points = [huge, -huge, Vec3::X * (radius / 2.), Vec3::Y * 20.];
            assert_eq!(
                grid.periodic_pairs(&points, radius, domain).unwrap(),
                &[(0, 1), (0, 2), (1, 2)]
            );
        }
    }

    #[test]
    fn invalid_domains_radii_and_positions_are_rejected() {
        let ones = Vec3::new(1., 1., 1.);
        for max in [
            Vec3::ZERO,
            -ones,
            Vec3::new(1., 1., f64::NAN),
            Vec3::new(f64::INFINITY, 1., 1.),
        ] {
            assert!(PeriodicDomain::new(Vec3::ZERO, max, [false; 3]).is_none());
        }
        assert!(PeriodicDomain::new(-ones * f64::MAX, ones * f64::MAX, [true; 3]).is_none());
        let max = Vec3::new(3., 0.01, 0.25);
        let domain = PeriodicDomain::new(Vec3::ZERO, max, [true, false, false]).unwrap();
        assert!(domain.supports(1.));
        let mut grid = NeighborGrid::default();
        for radius in [1.01, 0., -1., f64::INFINITY, f64::NAN] {
            assert!(!domain.supports(radius));
            assert!(grid.periodic_pairs(&[], radius, domain).is_none());
        }
        assert!(grid
            .periodic_pairs(&[Vec3::new(0., f64::NAN, 0.)], 1., domain)
            .is_none());
        assert!(grid.periodic_pairs(&[], 1., domain).unwrap().is_empty());
    }
}
