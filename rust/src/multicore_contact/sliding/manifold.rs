// Copyright (c) 2016, 2021 projectchrono.org. BSD license, see LICENSE.
//! Box pairs through the PRIMS narrowphase of collision::prims.
use super::BoxHit;
use crate::math::Quat;
use crate::multicore_contact::spheres::{partition, FixedBox};

// ChNarrowphasePRIMS box_box, with the separating axis as the normal of
// witness points that coincide at exact tangency.
fn pair(ab: [usize; 2], boxes: &[FixedBox], rotations: &[Quat], pad: f64) -> Vec<BoxHit> {
    use crate::collision::prims::{box_box, DEFAULT_EDGE_RADIUS};
    let [i, j] = ab;
    let (a, b) = (boxes[i], boxes[j]);
    box_box(
        a.center,
        rotations[i],
        a.half,
        b.center,
        rotations[j],
        b.half,
        pad,
        DEFAULT_EDGE_RADIUS,
        false,
    )
    .into_iter()
    .map(|c| BoxHit {
        boxes: ab,
        points: [c.point_a, c.point_b],
        normal: c.normal,
        gap: c.depth,
        ..BoxHit::default()
    })
    .collect()
}

pub(super) fn detect(
    boxes: &[FixedBox],
    rotations: &[Quat],
    pad: f64,
    workers: usize,
) -> Option<Vec<BoxHit>> {
    // At most 64 boxes. Cull by enclosing sphere before the full 15-axis
    // test, in second then first index order regardless of worker count.
    let mut pairs = Vec::new();
    let radii: Vec<_> = boxes.iter().map(|b| b.half.norm()).collect();
    for (j, b) in boxes.iter().enumerate() {
        if !radii[j].is_finite() {
            return None;
        }
        for (i, a) in boxes[..j].iter().enumerate() {
            if (a.center - b.center).norm() <= radii[i] + radii[j] + pad {
                pairs.push([i, j]);
            }
        }
    }
    let mut results = vec![vec![]; pairs.len()];
    partition(&mut results, workers, |i| {
        pair(pairs[i], boxes, rotations, pad)
    })?;
    let hits: Vec<_> = results.into_iter().flatten().collect();
    hits.iter()
        .all(|h| {
            h.gap.is_finite() && h.normal.is_finite() && h.points.iter().all(|x| x.is_finite())
        })
        .then_some(hits)
}
