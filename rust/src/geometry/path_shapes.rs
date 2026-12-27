//! The 2D paths of `ChCollisionModelBullet::InjectPath2D`: `cbt2DsegmentShape`, `cbt2DarcShape`,
//! `cbtArcSegmentCollisionAlgorithm` and `cbtArcArcCollisionAlgorithm`. The solid part lies on the right side of the path.
use super::{
    float_math::atan2,
    scalar::{Transform, V},
    ScalarContact,
};
use crate::line_path::{Element, LinePath, Piece};
use crate::line_spline::Line;
use crate::math::{Quat, Vec3};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// One piece of a path in the XY plane of its shape, in m and rad.
#[derive(Clone, Copy, Debug)]
pub(super) enum PathShape {
    Segment {
        ends: [V; 2],
        thickness: f32,
    },
    Arc {
        center: V,
        radius: f32,
        /// First and last angle along the path.
        angles: [f32; 2],
        /// Whether the solid part is outside of the arc.
        concave: bool,
        thickness: f32,
    },
}

/// The pieces of a path with an arc of radius zero after each convex corner. None for a path that C++ refuses: a gap, a
/// piece that is no segment or arc, or a piece that is not parallel to the XY plane.
pub(super) fn pieces(path: &LinePath, sweep: f64) -> Option<Vec<PathShape>> {
    let thickness = sweep as f32;
    let lines = path.elements();
    let pieces: Vec<Piece> = lines
        .iter()
        .map(|(e, _)| match e {
            Element::Primitive(p) => Some(*p),
            Element::Spline(_) => None,
        })
        .collect::<Option<_>>()?;
    let [first, last] = path.end_points()?;
    let closed = (first - last).norm() < 1e-9;
    let mut shapes = Vec::with_capacity(2 * pieces.len());
    let flat = |p: Vec3| V(p.x as f32, p.y as f32, 0.);
    for (i, &piece) in pieces.iter().enumerate() {
        shapes.push(match piece {
            Piece::Segment { start, end } => {
                if start.z != end.z {
                    return None;
                }
                PathShape::Segment {
                    ends: [flat(start), flat(end)],
                    thickness,
                }
            }
            Piece::Arc {
                origin,
                radius,
                mut angle1,
                mut angle2,
                counterclockwise,
            } => {
                let q = origin.rotation;
                if q.x != 0. || q.y != 0. {
                    return None;
                }
                // The range of a full circle would be empty.
                if angle1 - angle2 == TAU {
                    angle1 -= 1e-7;
                } else if counterclockwise && angle2 - angle1 == TAU {
                    angle2 -= 1e-7;
                }
                // The compiled class drops the rotation of the arc about Z. A zero quaternion turns by half a circle.
                let turn = if q == Quat::new(0., 0., 0., 0.) {
                    PI
                } else {
                    2. * q.z.atan2(q.w)
                };
                PathShape::Arc {
                    center: flat(origin.position),
                    radius: radius as f32,
                    angles: [(angle1 + turn) as f32, (angle2 + turn) as f32],
                    concave: counterclockwise,
                    thickness,
                }
            }
        });
        let next = match pieces.get(i + 1) {
            Some(next) => next,
            None if closed => &pieces[0],
            None => continue,
        };
        let (corner, start) = (piece.point(1.), next.point(0.));
        if (corner - start).norm() > 1e-9 {
            return None;
        }
        let unit = |v: Vec3| {
            let length = v.norm();
            (length > 0.).then(|| v * length.recip())
        };
        let before = unit(piece.finite_tangent(1.)?)?;
        let after = unit(next.finite_tangent(0.)?)?;
        if before.cross(after).z < -1e-9 {
            shapes.push(PathShape::Arc {
                center: flat(corner),
                radius: 0.,
                angles: [before, after].map(|d| (d.y.atan2(d.x) + FRAC_PI_2) as f32),
                concave: false,
                thickness,
            });
        }
    }
    let finite = |s: &PathShape| match s {
        PathShape::Segment { ends, .. } => ends.iter().all(|p| p.sq().is_finite()),
        PathShape::Arc {
            center,
            radius,
            angles,
            ..
        } => {
            center.sq().is_finite()
                && (radius * radius).is_finite()
                && angles.iter().all(|a| a.is_finite())
        }
    };
    (thickness.is_finite() && shapes.iter().all(finite)).then_some(shapes)
}

fn turned(frame: &Transform, v: V) -> V {
    let [x, y, z] = frame.rows;
    V(x.dot(v), y.dot(v), z.dot(v))
}

fn normal(frame: &Transform) -> V {
    let [x, y, z] = frame.rows;
    V(x.2, y.2, z.2)
}

impl PathShape {
    fn thickness(self) -> f32 {
        match self {
            Self::Segment { thickness, .. } | Self::Arc { thickness, .. } => thickness,
        }
    }

    /// The least and the greatest corner of the box around the shape in the world. The compiled classes add the margin
    /// along the X and Y axes of the world and take the height of the first end of a segment, so that a path in another
    /// plane misses contacts; here the margin follows the plane of the path.
    pub(super) fn bounds(self, frame: &Transform, margin: f32) -> [V; 2] {
        let n = normal(frame);
        let along = |c: f32| margin * (1. - c * c).max(0.).sqrt();
        let margins = V(along(n.0), along(n.1), along(n.2));
        match self {
            Self::Segment { ends, thickness } => {
                let [p, q] = ends.map(|e| frame.apply(e));
                let half = V(n.0.abs(), n.1.abs(), n.2.abs()) * (thickness * 0.5);
                [
                    V(p.0.min(q.0), p.1.min(q.1), p.2.min(q.2)) - half - margins,
                    V(p.0.max(q.0), p.1.max(q.1), p.2.max(q.2)) + half + margins,
                ]
            }
            Self::Arc {
                center,
                radius,
                thickness,
                ..
            } => {
                let center = frame.apply(center);
                let half = V(radius, radius, thickness * 0.5);
                let [x, y, z] = frame
                    .rows
                    .map(|V(x, y, z)| V(x.abs(), y.abs(), z.abs()).dot(half));
                let extent = V(x, y, z) + margins;
                [center - extent, center + extent]
            }
        }
    }
}

fn positive(angle: f64) -> f64 {
    let a = angle % TAU;
    if a < 0. {
        (a + TAU) % TAU
    } else {
        a
    }
}

// Whether the point of an arc at `angle` lies between the ends of the arc.
fn on_arc(angle: f64, [first, last]: [f64; 2], concave: bool) -> bool {
    let (angle, first, last) = (positive(angle), positive(first), positive(last));
    match (concave, first < last) {
        (true, true) => angle >= first && angle <= last,
        (true, false) => angle >= first || angle <= last,
        (false, true) => angle >= last || angle <= first,
        (false, false) => angle >= last && angle <= first,
    }
}

// The turn of the frame `a` about the normal of the frame `b`.
fn turn(a: &Transform, b: &Transform) -> f64 {
    let x = b.inverse_rotate(turned(a, V(1., 0., 0.)));
    atan2(x.1, x.0).into()
}

/// The single contact of two pieces, an arc before a segment. The normal points from the second piece to the first.
/// Two segments and a concave arc with a segment never collide: a corner has an arc.
pub(super) fn detect(
    shapes: [PathShape; 2],
    [a, b]: &[Transform; 2],
    margins: [f32; 2],
) -> Option<ScalarContact> {
    if f64::from(normal(a).dot(normal(b)).abs()) < 0.99 {
        return None;
    }
    let apart = b.inverse_rotate(a.origin - b.origin);
    if apart.2.abs() > shapes[0].thickness() + shapes[1].thickness() {
        return None;
    }
    let PathShape::Arc {
        center,
        radius,
        angles,
        concave,
        ..
    } = shapes[0]
    else {
        return None;
    };
    let center = b.inverse_rotate(a.apply(center) - b.origin);
    let rotation = turn(a, b);
    let (point, n, distance) = match shapes[1] {
        PathShape::Segment {
            ends: [start, end], ..
        } => {
            if concave {
                return None;
            }
            let angles = angles.map(|x| rotation + f64::from(x) + 1e-30);
            let line = end - start;
            let length = line.len();
            if f64::from(length) < 1e-30 {
                return None;
            }
            let direction = line * (1. / length);
            let along = (center - start).dot(direction);
            if !(0. ..=length).contains(&along) {
                return None;
            }
            let foot = start + direction * along;
            let mut offset = center - foot;
            offset.2 = 0.;
            let unit = offset.unit();
            let reach = unit * radius;
            let (point, n) = if line.cross(offset).2 > 0. {
                (center - reach, unit)
            } else {
                (center + reach, -unit)
            };
            if !on_arc(f64::from(atan2(-n.1, -n.0)), angles, false) {
                return None;
            }
            (foot, n, f64::from(n.dot(point - foot)))
        }
        PathShape::Arc {
            center: other,
            radius: other_radius,
            angles: other_angles,
            concave: other_concave,
            ..
        } => {
            let line = center - other;
            let length = line.len();
            if f64::from(length) < 1e-8 {
                return None;
            }
            let direction = line * (1. / length);
            let angle = f64::from(atan2(line.1, line.0));
            let (point, n, distance, on_a, on_b) = match (concave, other_concave) {
                (false, false) => (
                    other + direction * other_radius,
                    direction,
                    length - radius - other_radius,
                    angle + PI,
                    angle,
                ),
                (false, true) if radius <= other_radius => (
                    other + direction * other_radius,
                    -direction,
                    -length - radius + other_radius,
                    angle,
                    angle,
                ),
                (true, false) if radius >= other_radius => (
                    other - direction * other_radius,
                    -direction,
                    -length + radius - other_radius,
                    angle + PI,
                    angle + PI,
                ),
                _ => return None,
            };
            let angles = angles.map(|x| rotation + f64::from(x));
            if !on_arc(on_a, angles, concave)
                || !on_arc(on_b, other_angles.map(f64::from), other_concave)
            {
                return None;
            }
            (point, n, f64::from(distance))
        }
    };
    if distance.is_nan() || distance.abs() > f64::from(margins[0] + margins[1]) {
        return None;
    }
    let (point, n) = (b.apply(point), turned(b, n));
    Some(ScalarContact {
        point_a: (point + n * distance as f32).widened(),
        point_b: point.widened(),
        normal_on_b: n.widened(),
        distance,
    })
}

#[cfg(test)]
mod tests {
    use super::on_arc;

    #[test]
    fn an_arc_covers_its_angles_also_across_zero() {
        let inside = |ends, concave| [0.1, 1., 3., 6.].map(|a| on_arc(a, ends, concave));
        // A concave arc runs counterclockwise from its first to its last angle, a convex one clockwise.
        assert_eq!(inside([0.5, 2.], true), [false, true, false, false]);
        assert_eq!(inside([5., 0.5], true), [true, false, false, true]);
        assert_eq!(inside([2., 0.5], false), [false, true, false, false]);
        assert_eq!(inside([0.5, 5.], false), [true, false, false, true]);
        // Angles below zero and above a turn.
        assert_eq!(inside([-1., 0.5], true), [true, false, false, true]);
        assert_eq!(inside([5., 7.], true), [true, false, false, true]);
    }
}
