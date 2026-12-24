//! Initial layout of a continuous band track: ChTrackAssemblyBand::FindAssemblyPoints with its
//! circle tangents and circle intersections, and the body frames of
//! ChTrackAssemblyBandBushing::Assemble. All coordinates are chassis-local in metres. The belt
//! lies in the sprocket XZ plane and runs counter-clockwise seen from -Y.
//!
//! The belt path is the tight wrap around the sprocket, the idler and the road wheels. All radii
//! grow by one offset until the closed polygon of the connection lengths fits the path; the offset
//! comes from a bisection that ends when the ends meet within 1e-12 m, or after 200 steps.
use crate::math::{Frame, Quat, Vec3};
use core::f64::consts::{FRAC_PI_2, PI, TAU};

type Point = [f64; 2];

/// The largest number of belt points of a layout.
const MAX_POINTS: usize = 1 << 16;

fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn length(a: Point) -> f64 {
    dot(a, a).sqrt()
}

/// The angle of `p` seen from `c`, in (-π, π].
fn angle(p: Point, c: Point) -> f64 {
    (p[1] - c[1]).atan2(p[0] - c[0])
}

fn on_circle(c: Circle, angle: f64) -> Point {
    [
        angle.cos() * c.radius + c.center[0],
        angle.sin() * c.radius + c.center[1],
    ]
}

/// Add full turns until `angle` is at least `start`.
fn unwind(mut angle: f64, start: f64) -> f64 {
    while angle < start {
        angle += TAU;
    }
    angle
}

#[derive(Clone, Copy, Debug)]
struct Circle {
    center: Point,
    radius: f64,
}

/// Start and end point of a straight run between two circles.
type Tangent = [Point; 2];

/// ChTrackAssemblyBand::FindCircleTangentPoints: the two outer tangents from `a` to `b`.
fn tangents(a: Circle, b: Circle) -> [Tangent; 2] {
    let d = sub(b.center, a.center);
    let beta = ((b.radius - a.radius) / length(d)).asin();
    let gamma = d[1].atan2(d[0]);
    [1., -1.].map(|side| {
        let turn = gamma + side * (FRAC_PI_2 + beta);
        [on_circle(a, turn), on_circle(b, turn)]
    })
}

/// A piece of the belt path.
#[derive(Clone, Copy, Debug)]
enum Feature {
    Arc {
        circle: Circle,
        start: f64,
        end: f64,
    },
    Line([Point; 2]),
}

impl Feature {
    /// The next belt point on this piece, at the distance `reach` from `from`.
    fn next(&self, from: Point, reach: f64) -> Option<Point> {
        match *self {
            Self::Arc { circle, start, end } => arc_point(circle, start, end, from, reach),
            Self::Line(line) => line_point(line, from, reach),
        }
    }
}

/// ChTrackAssemblyBand::CheckCircleCircle.
fn arc_point(circle: Circle, start: f64, end: f64, from: Point, reach: f64) -> Option<Point> {
    let r = circle.radius;
    let d = length(sub(circle.center, from));
    let square = d * d - reach * reach + r * r;
    if (4. * d * d * r * r - square * square) / (4. * d * d) < 0. {
        return None;
    }
    let theta = (((r * r + d * d) - reach * reach) / (2. * r * d)).acos();
    let base = angle(from, circle.center);
    let first = unwind(base - theta, start);
    let second = unwind(base + theta - TAU, start);
    // Take the intersection that comes first after the present point.
    let origin = unwind(base, 0.);
    let ahead = |a: f64| unwind(a - 6. * PI, origin);
    let next = if ahead(first) < ahead(second) {
        first
    } else {
        second
    };
    (next <= end).then(|| {
        [
            circle.center[0] + r * next.cos(),
            circle.center[1] + r * next.sin(),
        ]
    })
}

/// ChTrackAssemblyBand::CheckCircleLine.
fn line_point(line: [Point; 2], from: Point, reach: f64) -> Option<Point> {
    let [a, b] = line.map(|p| sub(p, from));
    let [dx, dy] = sub(b, a);
    let dr = (dx * dx + dy * dy).sqrt();
    let det = a[0] * b[1] - b[0] * a[1];
    let discriminant = reach * reach * dr * dr - det * det;
    if discriminant < 0. {
        return None;
    }
    let root = discriminant.sqrt();
    let side = if dy < 0. { -1. } else { 1. };
    let at = |s: f64| {
        [
            (det * dy + s * side * dx * root) / (dr * dr),
            (-det * dx + s * dy.abs() * root) / (dr * dr),
        ]
    };
    let (first, second) = (at(1.), at(-1.));
    // The intersection farther along the line.
    let along = sub(b, a);
    let last = if dot(along, sub(first, a)) > dot(along, sub(second, a)) {
        first
    } else {
        second
    };
    (length(sub(last, a)) <= dr && length(sub(last, b)) <= dr)
        .then(|| [last[0] + from[0], last[1] + from[1]])
}

/// A circle that the belt passes, as a body position and the radius of its track.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandWheel {
    pub position: Vec3,
    pub radius: f64,
}

/// Parameters of a band track assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct BandSpec {
    /// Gear centre and assembly radius (GetAssemblyRadius).
    pub sprocket: BandWheel,
    pub idler: BandWheel,
    pub road_wheels: Vec<BandWheel>,
    /// Length of the tread body between its pins (GetToothBaseLength) in m.
    pub tread_length: f64,
    /// Length of the web of a shoe (GetWebLength) in m, and its number of segments.
    pub web_length: f64,
    pub web_segments: usize,
    pub count: usize,
}

/// Result of assembling a band.
#[derive(Clone, Debug, PartialEq)]
pub struct BandLayout {
    /// Per shoe the frame of its tread body, then of its web segments.
    pub shoes: Vec<Vec<Frame>>,
    /// Belt points in the XZ plane: the pins between the bodies, first to last.
    pub points: Vec<[f64; 2]>,
    /// Growth of the wheel radii in m that fits the belt to the path.
    pub radius_offset: f64,
}

impl BandLayout {
    /// Distance of the last pin from the first in m.
    pub fn closure_error(&self) -> f64 {
        match (self.points.first(), self.points.last()) {
            (Some(&a), Some(&b)) => length(sub(a, b)),
            _ => 0.,
        }
    }
}

/// An arc of the tight wrap: the circle and its start and end angles.
type Arc = (Circle, f64, f64);

impl BandSpec {
    pub fn valid(&self) -> bool {
        let positive = |v: f64| v.is_finite() && v > 0.;
        let wheel = |w: &BandWheel| w.position.is_finite() && positive(w.radius);
        wheel(&self.sprocket)
            && wheel(&self.idler)
            && self.road_wheels.iter().all(wheel)
            && positive(self.tread_length)
            && positive(self.web_length)
            && self.web_segments >= 1
            && self.count >= 1
            && self
                .web_segments
                .checked_add(1)
                .and_then(|n| n.checked_mul(self.count))
                .is_some_and(|n| n < MAX_POINTS)
    }

    /// The tight wrap around the circles, from the sprocket on, with the straight run that
    /// follows each arc. `None` when the wrap does not return to the sprocket.
    fn wrap(circles: &[Circle], front: bool) -> Option<(Vec<Arc>, Vec<Tangent>)> {
        let mut start = if front { 0. } else { PI };
        let mut current = 0;
        let mut order = vec![0];
        let mut runs: Vec<Tangent> = Vec::new();
        loop {
            // The farthest circles first, so that a tangent of several circles joins the ends.
            let mut others: Vec<usize> = (0..circles.len()).filter(|&c| c != current).collect();
            let distance = |c: usize| {
                let d = sub(circles[c].center, circles[current].center);
                dot(d, d)
            };
            others.sort_by(|&a, &b| distance(b).total_cmp(&distance(a)));
            let mut best: Option<(f64, usize, Tangent)> = None;
            for c in others {
                for run in tangents(circles[current], circles[c]) {
                    let turn = angle(run[0], circles[current].center);
                    if !turn.is_finite() {
                        // One circle inside another has no outer tangent.
                        return None;
                    }
                    let turn = unwind(turn, start + 0.00001);
                    if best.is_none_or(|(least, ..)| turn < least) {
                        best = Some((turn, c, run));
                    }
                }
            }
            let (_, next, run) = best?;
            runs.push(run);
            current = next;
            start = angle(run[1], circles[current].center);
            if start < 0. {
                start += TAU;
            }
            if current == 0 {
                break;
            }
            order.push(current);
            if order.len() > circles.len() {
                return None;
            }
        }
        let arcs = order
            .iter()
            .enumerate()
            .map(|(i, &c)| {
                let circle = circles[c];
                let arrival = runs[(i + runs.len() - 1) % runs.len()][1];
                let mut start = angle(arrival, circle.center);
                if start < 0. {
                    start += TAU;
                }
                let end = unwind(angle(runs[i][0], circle.center), start);
                (circle, start, end)
            })
            .collect();
        Some((arcs, runs))
    }

    /// `ChTrackAssemblyBandBushing::Assemble`. `None` for invalid parameters and for wheels
    /// that the belt cannot wrap (where Chrono prints an error or keeps unset points).
    pub fn assemble(&self) -> Option<BandLayout> {
        if !self.valid() {
            return None;
        }
        let circle = |w: &BandWheel| Circle {
            center: [w.position.x, w.position.z],
            radius: w.radius,
        };
        let mut circles = vec![circle(&self.sprocket), circle(&self.idler)];
        circles.extend(self.road_wheels.iter().map(circle));
        let mean = circles.iter().map(|c| c.center[0]).sum::<f64>() / circles.len() as f64;
        let front = circles[0].center[0] >= mean;
        let (arcs, runs) = Self::wrap(&circles, front)?;

        let segment = self.web_length / self.web_segments as f64;
        let mut links = vec![self.tread_length];
        links.extend(core::iter::repeat_n(segment, self.web_segments));
        let total = links.iter().sum::<f64>() * self.count as f64;
        let tight: f64 = arcs.iter().map(|(c, a, b)| (b - a) * c.radius).sum::<f64>()
            + runs.iter().map(|r| length(sub(r[1], r[0]))).sum::<f64>();
        let mut offset = (total - tight) / TAU;
        let mut limits = [offset, 0.];
        let mut points = vec![[0.; 2]; 1 + self.count * links.len()];
        for iteration in 0..200 {
            let extra = lay(&arcs, offset, front, &links, &mut points)?;
            if extra.abs() < 1e-12 {
                break;
            }
            if extra > 0. {
                limits[0] = offset.max(limits[0]);
            } else if offset < limits[1] || limits[1] == 0. {
                limits[1] = offset;
            }
            offset = if iteration == 0 {
                offset + extra * 10.
            } else {
                (limits[0] + limits[1]) / 2.
            };
        }
        let y = self.sprocket.position.y;
        let frames: Vec<Frame> = points
            .windows(2)
            .map(|p| {
                let d = sub(p[1], p[0]);
                Frame::new(
                    Vec3::new((p[1][0] + p[0][0]) / 2., y, (p[1][1] + p[0][1]) / 2.),
                    Quat::from_axis_angle(Vec3::Y, -d[1].atan2(d[0])),
                )
            })
            .collect();
        let finite = frames.iter().all(|f| f.position.is_finite());
        finite.then(|| BandLayout {
            shoes: frames.chunks(links.len()).map(<[Frame]>::to_vec).collect(),
            points,
            radius_offset: offset,
        })
    }
}

/// Lay the belt points on the wrap with all radii grown by `offset`. Returns the belt length
/// beyond the first point (positive when the belt is too long). A point that the belt passes
/// the start with ends the search, and the later points keep their values, as in Chrono.
fn lay(arcs: &[Arc], offset: f64, front: bool, links: &[f64], points: &mut [Point]) -> Option<f64> {
    let grown: Vec<Arc> = arcs
        .iter()
        .map(|&(c, a, b)| {
            let radius = c.radius + offset;
            (Circle { radius, ..c }, a, b)
        })
        .collect();
    let mut features = Vec::with_capacity(2 * grown.len());
    for (i, &(circle, start, end)) in grown.iter().enumerate() {
        let (next, arrival, _) = grown[(i + 1) % grown.len()];
        features.push(Feature::Arc { circle, start, end });
        features.push(Feature::Line([
            on_circle(circle, end),
            on_circle(next, arrival),
        ]));
    }
    let (sprocket, first, _) = grown[0];
    // The first tread is centred on the horizontal through the sprocket.
    let mut begin = 2. * (-0.5 * links[0] / (2. * sprocket.radius)).asin();
    if !front {
        begin += PI;
    }
    if !begin.is_finite() {
        return None;
    }
    let begin = unwind(begin, first);
    points[0] = on_circle(sprocket, begin);

    let (mut link, mut feature) = (0, 0);
    let mut on_first_arc = true;
    let mut extra = 0.;
    let mut turn = 0.;
    let mut index = 1;
    while index < points.len() {
        let mut found = None;
        for _ in 0..features.len() {
            found = features[feature].next(points[index - 1], links[link]);
            if found.is_some() {
                break;
            }
            on_first_arc = false;
            feature = (feature + 1) % features.len();
        }
        points[index] = found.filter(|p| p[0].is_finite() && p[1].is_finite())?;
        link = (link + 1) % links.len();
        extra = 0.;
        if !on_first_arc && feature == 0 {
            turn = unwind(angle(points[index], sprocket.center), first);
            if turn > begin {
                extra = (turn - begin) * sprocket.radius;
                break;
            }
        }
        index += 1;
    }
    for _ in index + 1..points.len() {
        extra += links[link];
        link = (link + 1) % links.len();
    }
    let gap = length(sub(points[points.len() - 1], points[0]));
    Some(if feature > 0 {
        -gap
    } else if extra != 0. {
        extra
    } else if turn > begin {
        gap
    } else {
        -gap
    })
}
