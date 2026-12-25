//! Four-connected contact patches from SCMLoader::ComputeInternalForces.

use super::{Hit, MAX_NODES};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Patch {
    pub(super) area: f64,
    pub(super) perimeter: f64,
}

// Keep orientation and twice the signed area exact until scaling to metres.
// Coordinates and point counts are bounded by MAX_NODES (2^18).
type Point = (i64, i64);

fn turn(a: Point, b: Point, c: Point) -> i64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

// One half of Andrew's monotone chain. Discard intermediate collinear
// points, which contribute no additional length or area.
fn chain(points: impl Iterator<Item = Point>, hull: &mut Vec<Point>) -> (i64, f64) {
    hull.clear();
    for point in points {
        while hull.len() >= 2 {
            let n = hull.len();
            if turn(hull[n - 2], hull[n - 1], point) > 0 {
                break;
            }
            hull.pop();
        }
        hull.push(point);
    }
    let mut twice_area = 0;
    let mut length = 0.;
    for edge in hull.windows(2) {
        let (a, b) = (edge[0], edge[1]);
        twice_area += a.0 * b.1 - a.1 * b.0;
        length += crate::math::hypot((b.0 - a.0) as f64, (b.1 - a.1) as f64);
    }
    (twice_area, length)
}

fn measure(points: &mut [Point], hull: &mut Vec<Point>, spacing: f64) -> Patch {
    // ChConvexHull2D counts the lone segment only once for two points.
    // Two four-connected nodes are always one grid spacing apart.
    if points.len() <= 2 {
        return Patch {
            area: 0.,
            perimeter: if points.len() == 2 { spacing } else { 0. },
        };
    }
    points.sort_unstable();
    let (a, lower) = chain(points.iter().copied(), hull);
    let (b, upper) = chain(points.iter().rev().copied(), hull);
    Patch {
        area: 0.5 * (a + b).abs() as f64 * spacing * spacing,
        perimeter: (lower + upper) * spacing,
    }
}

/// Assign patch IDs in row-major seed order. Connectivity depends only on
/// horizontal and vertical grid adjacency, even across different hit bodies.
pub(super) fn cluster(
    hits: &mut [Option<Hit>],
    columns: usize,
    spacing: f64,
) -> Option<Vec<Patch>> {
    if !(1..=MAX_NODES).contains(&hits.len())
        || columns == 0
        || !hits.len().is_multiple_of(columns)
        || !spacing.is_finite()
        || spacing <= 0.
    {
        return None;
    }
    let mut count = 0;
    for hit in hits.iter().flatten() {
        if hit.patch != usize::MAX || !hit.level.is_finite() {
            return None;
        }
        count += 1;
    }
    let rows = hits.len() / columns;
    let mut patches = Vec::new();
    let mut points = Vec::new();
    let mut hull = Vec::new();
    patches.try_reserve_exact(count).ok()?;
    points.try_reserve_exact(count).ok()?;
    hull.try_reserve_exact(count).ok()?;

    for seed in 0..hits.len() {
        let Some(hit) = &mut hits[seed] else { continue };
        if hit.patch != usize::MAX {
            continue;
        }
        let id = patches.len();
        hit.patch = id;
        // The queue doubles as the point list for this component's hull.
        points.clear();
        points.push(((seed % columns) as i64, (seed / columns) as i64));
        let mut head = 0;
        while head < points.len() {
            let (x, y) = points[head];
            head += 1;
            for (i, j) in [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)] {
                if i < 0 || i >= columns as i64 || j < 0 || j >= rows as i64 {
                    continue;
                }
                if let Some(neighbor) = &mut hits[j as usize * columns + i as usize] {
                    if neighbor.patch == usize::MAX {
                        neighbor.patch = id;
                        points.push((i, j));
                    }
                }
            }
        }
        let patch = measure(&mut points, &mut hull, spacing);
        if !patch.area.is_finite() || !patch.perimeter.is_finite() {
            for hit in hits.iter_mut().flatten() {
                hit.patch = usize::MAX;
            }
            return None;
        }
        patches.push(patch);
    }
    Some(patches)
}

#[cfg(test)]
mod tests {
    use super::*;

    const HIT: Hit = Hit {
        face: None,
        body: 0,
        level: 0.,
        patch: usize::MAX,
    };

    #[test]
    fn distinct_bodies_share_one_translated_square() {
        let mut hits = [None; 12];
        for i in [6, 7, 10, 11] {
            hits[i] = Some(Hit {
                body: i,
                level: -(i as f64),
                ..HIT
            });
        }
        let patches = cluster(&mut hits, 4, 0.25).unwrap();
        assert_eq!(
            patches,
            [Patch {
                area: 0.0625,
                perimeter: 1.
            }]
        );
        for (i, hit) in hits.iter().enumerate() {
            if let Some(hit) = hit {
                assert_eq!((hit.patch, hit.body, hit.level), (0, i, -(i as f64)));
            }
        }
    }

    #[test]
    fn row_wrap_and_diagonals_are_disconnected() {
        let mut hits = [None; 12];
        assert!(cluster(&mut hits, 4, 0.5).unwrap().is_empty());
        for i in [3, 4, 7, 9] {
            hits[i] = Some(HIT);
        }
        let patches = cluster(&mut hits, 4, 0.5).unwrap();
        assert_eq!(patches.len(), 3);
        assert_eq!(
            patches[0],
            Patch {
                area: 0.,
                perimeter: 0.5
            }
        );
        assert_eq!(
            patches[1..],
            [Patch {
                area: 0.,
                perimeter: 0.
            }; 2]
        );
        assert_eq!([3, 4, 7, 9].map(|i| hits[i].unwrap().patch), [0, 1, 0, 2]);
    }

    #[test]
    fn collinear_and_concave_sets_use_closed_convex_hulls() {
        for columns in [1, 5] {
            let patches = cluster(&mut [Some(HIT); 5], columns, 0.25).unwrap();
            assert_eq!(
                patches,
                [Patch {
                    area: 0.,
                    perimeter: 2.
                }]
            );
        }
        // An L-shaped contact has a triangular hull of unit leg lengths.
        let mut hits = [None; 9];
        for i in [2, 5, 6, 7, 8] {
            hits[i] = Some(HIT);
        }
        let patches = cluster(&mut hits, 3, 0.5).unwrap();
        assert_eq!(patches.len(), 1);
        assert_eq!(patches[0].area, 0.5);
        assert!((patches[0].perimeter - 2. - 2f64.sqrt()).abs() < 1e-14);
    }

    #[test]
    fn invalid_input_or_overflow_leaves_hits_unassigned() {
        let mut hits = [Some(HIT); 4];
        for (columns, spacing) in [
            (0, 1.),
            (3, 1.),
            (2, 0.),
            (2, f64::NAN),
            (2, f64::MAX),
            (1, f64::MAX),
        ] {
            assert!(cluster(&mut hits, columns, spacing).is_none());
            assert!(hits.iter().flatten().all(|hit| hit.patch == usize::MAX));
        }
        hits[3].as_mut().unwrap().level = f64::INFINITY;
        assert!(cluster(&mut hits, 2, 1.).is_none());
        assert!(hits.iter().flatten().all(|hit| hit.patch == usize::MAX));
    }
}
