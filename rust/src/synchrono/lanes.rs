//! SynControllerFunctions: the lane geometry that SynChrono traffic-light
//! controllers use with the MAP and SPAT messages of a SynEnvironmentAgent.
//! Positions and widths are in metres; only x and y count where the C++
//! functions drop z.
//!
//! Differences from the C++ functions, which compute with NaN or read out of
//! range on such input:
//! - [distance_to_line] and [barycentric] return `None` for a degenerate line
//!   or triangle (the C++ result is NaN).
//! - A lane with fewer than two control points matches no position (the C++
//!   code reads `controlPoints[1]`).
//! - [LaneMatch::Documented] tests the documented half width of a lane
//!   (`ApproachLane::width`: "Control points to the side is width/2").
//!   IsInsideBox tests the full width, with a TODO that names the half width;
//!   [LaneMatch::CompiledQuirks] reproduces it, and the SynChrono demos rely
//!   on it.
use super::messages::{ApproachState, MapState, SpatState};
use crate::math::Vec3;

fn length(v: Vec3) -> f64 {
    // ChVector3::Length: sqrt of the sum of squares.
    v.norm_squared().sqrt()
}

/// DistanceToLine: the distance in the xy plane from `p` to the line through
/// `l1` and `l2`, or `None` when the two points coincide in that plane.
pub fn distance_to_line(p: Vec3, l1: Vec3, l2: Vec3) -> Option<f64> {
    let a = l1.y - l2.y;
    let b = -(l1.x - l2.x);
    let c = l1.x * l2.y - l1.y * l2.x;
    let denominator = (a * a + b * b).sqrt();
    (denominator > 0.).then(|| (a * p.x + b * p.y + c).abs() / denominator)
}

/// IsInsideBox: `pos` is nearer than the segment length to both ends (in 3D)
/// and nearer than `width` to the line through them (in xy). All tests are strict.
pub fn is_inside_box(pos: Vec3, front: Vec3, back: Vec3, width: f64) -> bool {
    let len = length(front - back);
    length(pos - front) < len
        && length(pos - back) < len
        && distance_to_line(pos, front, back).is_some_and(|d| d < width)
}

/// Barycentric: the coordinates `[u, v, w]` of `p` against the triangle
/// `a, b, c`, with `p = u a + v b + w c` for `p` in the plane of the
/// triangle, or `None` for collinear corners.
pub fn barycentric(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<[f64; 3]> {
    let (v0, v1, v2) = (b - a, c - a, p - a);
    let (d00, d01, d11) = (v0.dot(v0), v0.dot(v1), v1.dot(v1));
    let (d20, d21) = (v2.dot(v0), v2.dot(v1));
    let denominator = d00 * d11 - d01 * d01;
    if denominator == 0. || !denominator.is_finite() {
        return None;
    }
    let v = (d11 * d20 - d01 * d21) / denominator;
    let w = (d00 * d21 - d01 * d20) / denominator;
    Some([1. - v - w, v, w])
}

/// IsInsideQuad: `pos` lies strictly inside the triangle `sp1, sp2, cp3` or
/// the triangle `sp1, cp3, cp4`, all projected onto the xy plane. A point on
/// the diagonal `sp1, cp3` or on an edge is outside.
pub fn is_inside_quad(pos: Vec3, sp1: Vec3, sp2: Vec3, cp3: Vec3, cp4: Vec3) -> bool {
    let flat = |v: Vec3| Vec3::new(v.x, v.y, 0.);
    let inside = |a, b, c| {
        barycentric(flat(pos), flat(a), flat(b), flat(c))
            .is_some_and(|coordinates| coordinates.into_iter().all(|x| x > 0.))
    };
    inside(sp1, sp2, cp3) || inside(sp1, cp3, cp4)
}

/// The lateral limit of a lane test.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LaneMatch {
    /// Half the lane width on each side of the line, as `ApproachLane` documents.
    #[default]
    Documented,
    /// The full lane width on each side, as IsInsideBox compiles.
    CompiledQuirks,
}

/// Where a position was found: indices into the MAP message and the
/// distance in metres from the first control point of the lane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaneHit {
    pub intersection: usize,
    pub approach: usize,
    pub lane: usize,
    pub distance: f64,
}

/// UpdateInsideBoxFromApproachMessage: the first lane of the approach whose
/// box holds `pos`, with the distance from its first control point.
pub fn approach_lane(approach: &ApproachState, pos: Vec3, rule: LaneMatch) -> Option<(usize, f64)> {
    approach.lanes.iter().enumerate().find_map(|(i, lane)| {
        let [front, back] = [lane.control_points.first()?, lane.control_points.get(1)?]
            .map(|p| Vec3::new(p[0], p[1], p[2]));
        let width = match rule {
            LaneMatch::Documented => lane.width / 2.,
            LaneMatch::CompiledQuirks => lane.width,
        };
        is_inside_box(pos, front, back, width).then(|| (i, length(front - pos)))
    })
}

/// UpdateLaneInfoFromMAP: the first intersection, approach and lane, in
/// message order, whose box holds `pos`. The C++ function leaves its lane,
/// approach, intersection and distance arguments unchanged when it finds none.
pub fn map_lane(map: &MapState, pos: Vec3, rule: LaneMatch) -> Option<LaneHit> {
    map.intersections
        .iter()
        .enumerate()
        .find_map(|(intersection, approaches)| {
            approaches.iter().enumerate().find_map(|(approach, a)| {
                approach_lane(a, pos, rule).map(|(lane, distance)| LaneHit {
                    intersection,
                    approach,
                    lane,
                    distance,
                })
            })
        })
}

/// GetLaneColorFromMessage: the color of the first matching SPAT lane
/// ([GREEN](super::messages::GREEN), [YELLOW](super::messages::YELLOW) or
/// [RED](super::messages::RED)). The C++ function returns RED when no lane
/// matches; this one returns `None`.
pub fn lane_color(spat: &SpatState, intersection: i32, approach: i32, lane: i32) -> Option<i8> {
    spat.lanes
        .iter()
        .find(|l| (l.intersection, l.approach, l.lane) == (intersection, approach, lane))
        .map(|l| l.color)
}

/// The intensity below which GetProximityToPointCloud ignores a lidar return.
pub const PROXIMITY_MIN_INTENSITY: f64 = 10e-2;

/// GetProximityToPointCloud: the smaller of `min_range` and the range in
/// metres of every return with an intensity of at least
/// [PROXIMITY_MIN_INTENSITY]. A miss has zero intensity and is ignored. The
/// C++ function also keeps the last non-empty lidar buffer; pass that buffer.
pub fn proximity_to_point_cloud(returns: &[crate::lidar::Return], min_range: f64) -> f64 {
    proximity_to_pairs(returns.iter().map(|r| (r.range, r.intensity)), min_range)
}

/// [proximity_to_point_cloud] on (range, intensity) pairs, which a caller can stream without building returns.
pub fn proximity_to_pairs(pairs: impl IntoIterator<Item = (f64, f64)>, min_range: f64) -> f64 {
    pairs
        .into_iter()
        .filter(|&(_, intensity)| intensity >= PROXIMITY_MIN_INTENSITY)
        .fold(min_range, |m, (range, _)| if range < m { range } else { m })
}

#[cfg(test)]
mod tests {
    use super::super::messages::{ApproachLane, RED};
    use super::*;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    #[test]
    fn half_width_is_the_documented_lane() {
        let mut map = MapState::default();
        let lane = ApproachLane {
            width: 3.,
            control_points: vec![[10., 0., 0.], [0., 0., 0.]],
        };
        map.add_lane(0, 0, lane).unwrap();
        let p = v(5., 2., 0.);
        assert_eq!(map_lane(&map, p, LaneMatch::Documented), None);
        let hit = map_lane(&map, p, LaneMatch::CompiledQuirks).unwrap();
        assert_eq!((hit.intersection, hit.approach, hit.lane), (0, 0, 0));
        assert_eq!(hit.distance, 29f64.sqrt());
        assert!(map_lane(&map, v(5., 1.4, 0.), LaneMatch::Documented).is_some());
    }

    #[test]
    fn short_lanes_and_degenerate_shapes_match_nothing() {
        let approach = ApproachState {
            time: 0.,
            lanes: vec![
                ApproachLane {
                    width: 100.,
                    control_points: vec![[0.; 3]],
                },
                ApproachLane::default(),
                ApproachLane {
                    width: 1.,
                    control_points: vec![[2., 0., 0.], [0., 0., 0.], [9., 9., 9.]],
                },
            ],
        };
        assert_eq!(
            approach_lane(&approach, v(1., 0.1, 0.), LaneMatch::Documented),
            Some((2, 1.004987562112089))
        );
        assert_eq!(
            approach_lane(&approach, v(0., 0., 0.), LaneMatch::CompiledQuirks),
            None
        );
        assert_eq!(
            distance_to_line(v(1., 1., 0.), v(2., 3., 0.), v(2., 3., 7.)),
            None
        );
        assert_eq!(
            barycentric(v(0., 0., 0.), v(1., 1., 0.), v(2., 2., 0.), v(3., 3., 0.)),
            None
        );
        assert!(!is_inside_box(
            v(2., 3., 0.),
            v(2., 3., 0.),
            v(2., 3., 0.),
            1.
        ));
        assert_eq!(
            lane_color(&SpatState::default(), 0, 0, 0).unwrap_or(RED),
            RED
        );
    }

    #[test]
    fn proximity_takes_the_nearest_bright_return() {
        let hit = |range, intensity| crate::lidar::Return {
            range,
            intensity,
            ..Default::default()
        };
        let cloud = [hit(4., 0.5), hit(2., 0.0999), hit(3., 0.1), hit(0., 0.)];
        assert_eq!(proximity_to_point_cloud(&cloud, 10.), 3.);
        assert_eq!(proximity_to_point_cloud(&cloud, 2.5), 2.5);
        assert_eq!(proximity_to_point_cloud(&[], 7.), 7.);
    }
}
