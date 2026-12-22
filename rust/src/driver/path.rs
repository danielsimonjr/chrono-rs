// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Reference paths for the path-following drivers, ported from
//! `src/chrono_vehicle/utils/ChVehiclePath.cpp` (`StraightLinePath`,
//! `CirclePath` and `DoubleLaneChangePath`).
//!
//! Each function returns an open Bezier curve with explicit control polygon,
//! as the C++ functions do through the `ChBezierCurve(points, inCV, outCV)`
//! constructor. Lengths are in meters. The lateral offsets use the ISO world
//! frame (X forward, Y left, Z up), which is the default `ChWorldFrame`.
//! Unlike the C++ code, invalid input (non-finite values, or a straight line
//! of zero length, where the C++ code divides by zero) returns `None`.

use crate::{curve::BezierCurve, math::Vec3};

/// Largest knot count a generated path may have (4.5 MiB of knots, so two
/// paths and a copy of the knots stay far below the 96 MiB budget of one
/// WebAssembly call). Larger requests return `None` instead of allocating.
pub const MAX_PATH_KNOTS: usize = 1 << 16;

/// Straight line from `start` to `end` with `num_intermediate` equally spaced
/// interior knots (C++ `StraightLinePath`). The handles lie on the line, one
/// tenth of a segment from their knot. At most [MAX_PATH_KNOTS] knots.
pub fn straight_line_path(start: Vec3, end: Vec3, num_intermediate: u32) -> Option<BezierCurve> {
    let count = usize::try_from(num_intermediate).ok()?.checked_add(2)?;
    if count > MAX_PATH_KNOTS {
        return None;
    }
    let mut dir = end - start;
    let mut len = dir.norm();
    if !(len > 0.0 && len.is_finite()) {
        return None;
    }
    dir /= len;
    len /= f64::from(num_intermediate) + 1.0;
    let offset = len / 10.0;
    let mut knots = Vec::with_capacity(count);
    knots.push([start, start, start + dir * offset]);
    for i in 1..=num_intermediate {
        let s = f64::from(i) * len;
        knots.push([
            start + dir * s,
            start + dir * (s - offset),
            start + dir * (s + offset),
        ]);
    }
    knots.push([end, end - dir * offset, end]);
    BezierCurve::with_controls(knots, false)
}

/// Straight run of length `run` along X, followed by `num_turns` full circles
/// of radius `radius`, to the left (+Y) or to the right (C++ `CirclePath`).
/// The circle is drawn with four cubic arcs per turn. A turn count of zero or
/// less leaves only the straight run, as in the C++ loop. At most
/// [MAX_PATH_KNOTS] knots.
pub fn circle_path(
    start: Vec3,
    radius: f64,
    run: f64,
    left_turn: bool,
    num_turns: i32,
) -> Option<BezierCurve> {
    let turns = usize::try_from(num_turns.max(0)).ok()?;
    let count = turns.checked_mul(4)?.checked_add(2)?;
    if !(start.is_finite() && radius.is_finite() && run.is_finite()) || count > MAX_PATH_KNOTS {
        return None;
    }
    let left = if left_turn { 1.0 } else { -1.0 };
    let factor = radius * (4.0 / 3.0) * (std::f64::consts::PI / 8.0).tan();
    let v = |x: f64, y: f64| Vec3::new(x, y, 0.0);

    let p0 = start;
    let k0 = [p0, p0, p0 + v(factor, 0.0)];
    let p1 = start + v(run, 0.0);
    let k1 = [p1, p1 + v(-factor, 0.0), p1 + v(factor, 0.0)];
    let p2 = start + v(run + radius, left * radius);
    let k2 = [p2, p2 + v(0.0, -left * factor), p2 + v(0.0, left * factor)];
    let p3 = start + v(run, 2.0 * left * radius);
    let k3 = [p3, p3 + v(factor, 0.0), p3 + v(-factor, 0.0)];
    let p4 = start + v(run - radius, left * radius);
    let k4 = [p4, p4 + v(0.0, left * factor), p4 + v(0.0, -left * factor)];

    let mut knots = Vec::with_capacity(count);
    knots.push(k0);
    for _ in 0..turns {
        knots.extend([k1, k2, k3, k4]);
    }
    knots.push(k1);
    BezierCurve::with_controls(knots, false)
}

/// Double lane change (C++ `DoubleLaneChangePath`): a straight run, a ramp to
/// the lane at lateral offset `width` (left for `left_turn`), `length` in that
/// lane, a ramp back and a final run of length `run`. Every handle lies one
/// third of `length` before and after its knot along X.
pub fn double_lane_change_path(
    start: Vec3,
    ramp: f64,
    width: f64,
    length: f64,
    run: f64,
    left_turn: bool,
) -> Option<BezierCurve> {
    if !(start.is_finite() && [ramp, width, length, run].iter().all(|x| x.is_finite())) {
        return None;
    }
    let offset = Vec3::new(length * (1.0 / 3.0), 0.0, 0.0);
    let left = if left_turn { 1.0 } else { -1.0 };
    let knots = [
        (0.0, 0.0),
        (run, 0.0),
        (run + ramp, left * width),
        (run + ramp + length, left * width),
        (run + 2.0 * ramp + length, 0.0),
        (2.0 * run + 2.0 * ramp + length, 0.0),
    ]
    .into_iter()
    .map(|(x, y)| {
        let p = start + Vec3::new(x, y, 0.0);
        [p, p - offset, p + offset]
    })
    .collect();
    BezierCurve::with_controls(knots, false)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_degenerate_input_and_keeps_the_circle_closed() {
        let o = Vec3::new(1.0, 2.0, 0.5);
        assert!(straight_line_path(o, o, 3).is_none());
        assert!(straight_line_path(o, Vec3::new(f64::INFINITY, 0.0, 0.0), 0).is_none());
        assert!(circle_path(o, f64::NAN, 1.0, true, 1).is_none());
        assert!(double_lane_change_path(o, 1.0, 1.0, f64::INFINITY, 1.0, false).is_none());
        // Four quarter arcs end where the first one starts.
        let c = circle_path(o, 10.0, 5.0, false, 2).unwrap();
        assert_eq!(c.knots().len(), 10);
        assert_eq!(c.knots()[1], c.knots()[5]);
        assert_eq!(c.knots()[9], c.knots()[1]);
        assert_eq!(c.knots()[3][0], o + Vec3::new(5.0, -20.0, 0.0));
        assert_eq!(
            circle_path(o, 10.0, 5.0, true, -3).unwrap().knots().len(),
            2
        );
        // Knot counts beyond MAX_PATH_KNOTS are rejected before allocating.
        assert!(straight_line_path(o, Vec3::ZERO, u32::MAX).is_none());
        assert!(circle_path(o, 1.0, 1.0, true, i32::MAX).is_none());
        let limit = (MAX_PATH_KNOTS - 2) as u32;
        assert!(straight_line_path(o, Vec3::ZERO, limit + 1).is_none());
        assert!(circle_path(o, 1.0, 1.0, true, (limit / 4 + 1) as i32).is_none());
        assert_eq!(
            circle_path(o, 1.0, 1.0, true, (limit / 4) as i32)
                .unwrap()
                .knots()
                .len(),
            4 * (limit / 4) as usize + 2
        );
        assert_eq!(
            straight_line_path(o, Vec3::ZERO, limit)
                .unwrap()
                .knots()
                .len(),
            MAX_PATH_KNOTS
        );
    }
}
