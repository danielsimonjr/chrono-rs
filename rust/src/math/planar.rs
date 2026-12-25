//! ChVector2d and the planar hulls of ChConvexHull.cpp.
use core::convert::identity;
use core::ops::{
    Add, AddAssign, Div, DivAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub, SubAssign,
};

/// A planar vector. Vector products and quotients are componentwise.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const ZERO: Self = Self::new(0., 0.);
    pub const X: Self = Self::new(1., 0.);
    pub const Y: Self = Self::new(0., 1.);

    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub const fn splat(value: f64) -> Self {
        Self::new(value, value)
    }

    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y
    }

    pub fn norm_squared(self) -> f64 {
        self.dot(self)
    }

    /// Uses ChVector2d's direct sum of squares, including its underflow
    /// and overflow behavior for extremely small or large coordinates.
    pub fn norm(self) -> f64 {
        self.norm_squared().sqrt()
    }

    pub fn norm_inf(self) -> f64 {
        self.x.abs().max(self.y.abs())
    }

    /// Index of the largest absolute component. Ties select Y.
    pub fn max_component(self) -> usize {
        usize::from(self.x.abs() <= self.y.abs())
    }

    #[must_use]
    pub fn abs(self) -> Self {
        Self::new(self.x.abs(), self.y.abs())
    }

    /// Normalize in place. A zero length selects positive X and returns false.
    pub fn normalize(&mut self) -> bool {
        let length = self.norm();
        if length < f64::MIN_POSITIVE {
            *self = Self::X;
            false
        } else {
            *self *= length.recip();
            true
        }
    }

    #[must_use]
    pub fn normalized(mut self) -> Self {
        self.normalize();
        self
    }

    #[must_use]
    pub fn with_length(self, length: f64) -> Self {
        self.normalized() * length
    }

    /// Counterclockwise angle in radians.
    #[must_use]
    pub fn rotated(self, angle: f64) -> Self {
        let (s, c) = angle.sin_cos();
        Self::new(self.x * c - self.y * s, self.x * s + self.y * c)
    }

    /// Unit left normal, or positive X for a vector of zero length.
    #[must_use]
    pub fn orthogonal(self) -> Self {
        Self::new(-self.y, self.x).normalized()
    }

    /// ChVector2::Equals uses a strict bound in both coordinates.
    pub fn equals_within(self, other: Self, tolerance: f64) -> bool {
        (self.x - other.x).abs() < tolerance && (self.y - other.y).abs() < tolerance
    }

    // The C++ comparisons are componentwise, so a common X and different
    // Y can satisfy <= without satisfying either < or ==. Keep them
    // separate from Rust's PartialOrd contract.
    pub fn all_lt(self, other: Self) -> bool {
        self.x < other.x && self.y < other.y
    }

    pub fn all_le(self, other: Self) -> bool {
        self.x <= other.x && self.y <= other.y
    }
}

impl Index<usize> for Vec2 {
    type Output = f64;
    fn index(&self, i: usize) -> &f64 {
        [&self.x, &self.y][i]
    }
}

impl IndexMut<usize> for Vec2 {
    fn index_mut(&mut self, i: usize) -> &mut f64 {
        match i {
            0 => &mut self.x,
            1 => &mut self.y,
            _ => panic!("Vec2 component index {i} out of bounds"),
        }
    }
}

impl Neg for Vec2 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y)
    }
}

macro_rules! componentwise {
    ($trait:ident, $op:ident, $assign:ident, $update:ident, $arg:ty, $pair:expr) => {
        impl $trait<$arg> for Vec2 {
            type Output = Self;
            fn $op(self, rhs: $arg) -> Self {
                let v: Self = $pair(rhs);
                Self::new(self.x.$op(v.x), self.y.$op(v.y))
            }
        }
        impl $assign<$arg> for Vec2 {
            fn $update(&mut self, rhs: $arg) {
                *self = self.$op(rhs);
            }
        }
    };
}
componentwise!(Add, add, AddAssign, add_assign, Vec2, identity);
componentwise!(Sub, sub, SubAssign, sub_assign, Vec2, identity);
componentwise!(Mul, mul, MulAssign, mul_assign, Vec2, identity);
componentwise!(Div, div, DivAssign, div_assign, Vec2, identity);
componentwise!(Mul, mul, MulAssign, mul_assign, f64, Vec2::splat);

impl Mul<Vec2> for f64 {
    type Output = Vec2;
    fn mul(self, rhs: Vec2) -> Vec2 {
        rhs * self
    }
}

impl Div<f64> for Vec2 {
    type Output = Vec2;
    fn div(self, rhs: f64) -> Self {
        // ChVector2d computes the reciprocal once.
        let k = rhs.recip();
        Self::new(self.x.mul(k), self.y.mul(k))
    }
}
impl DivAssign<f64> for Vec2 {
    fn div_assign(&mut self, rhs: f64) {
        *self = *self / rhs;
    }
}

/// Boundary reported by ChConvexHull2D.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarHull {
    pub points: Vec<Vec2>,
    pub perimeter: f64,
    pub area: f64,
}

fn signed_area(a: Vec2, b: Vec2, c: Vec2) -> Option<f64> {
    let p = b - a;
    let q = c - b;
    let area = p.y * q.x - p.x * q.y;
    area.is_finite().then_some(area)
}

/// Orientation threshold of ChConvexHull.cpp, on twice the area of a triangle.
const EPS: f64 = 1e-10;

/// Orientation 0 and InBetween of ChConvexHull.cpp: P is on the segment from A to B.
fn on_segment(a: Vec2, p: Vec2, b: Vec2) -> Option<bool> {
    Some(
        signed_area(a, p, b)?.abs() < EPS
            && (a.x.min(b.x)..=a.x.max(b.x)).contains(&p.x)
            && (a.y.min(b.y)..=a.y.max(b.y)).contains(&p.y),
    )
}

impl PlanarHull {
    /// ChConvexHull2D with `Method::GRAHAM`: the convex hull by a Graham scan, in Andrew's variant
    /// that sorts by x and y. Four or more points give the vertices only, counterclockwise from the
    /// leftmost, lowest point, which is repeated at the end as in [PlanarHull::jarvis]; repeated
    /// points and points on an edge are left out. Collinear points give the two ends of their
    /// line and the way back, equal points give one point. Up to three points are kept as the C++
    /// constructor keeps them for both methods.
    ///
    /// With `compiled_quirks` the compiled C++ result: ChConvexHull.cpp:87-89 leaves the call of
    /// ComputeGraham commented out, so more than three points give an empty hull with zero
    /// perimeter and area.
    ///
    /// Returns None for empty or nonfinite data and for arithmetic failure.
    pub fn graham(points: &[Vec2], compiled_quirks: bool) -> Option<Self> {
        if points.len() <= 3 {
            return Self::wrap(points);
        }
        if !points.iter().all(|p| p.is_finite()) {
            return None;
        }
        if compiled_quirks {
            return Some(Self {
                points: Vec::new(),
                perimeter: 0.,
                area: 0.,
            });
        }
        let mut sorted = points.to_vec();
        // Adding zero turns -0 into 0, so that the order agrees with the equality of dedup.
        sorted.sort_unstable_by(|a, b| {
            let x = (a.x + 0.).total_cmp(&(b.x + 0.));
            x.then((a.y + 0.).total_cmp(&(b.y + 0.)))
        });
        sorted.dedup();
        let mut hull: Vec<Vec2> = vec![sorted[0]];
        // The lower chain from left to right, then the upper chain back to the first point.
        let mut scan = |chain: &mut dyn Iterator<Item = &Vec2>| -> Option<()> {
            let start = hull.len();
            for &p in chain {
                while hull.len() > start {
                    let [a, b] = [hull[hull.len() - 2], hull[hull.len() - 1]];
                    // Negative for a left turn at b.
                    if signed_area(a, b, p)? < 0. {
                        break;
                    }
                    hull.pop();
                }
                hull.push(p);
            }
            Some(())
        };
        scan(&mut sorted.iter().skip(1))?;
        scan(&mut sorted.iter().rev().skip(1))?;
        let (mut perimeter, mut twice_area) = (0., 0.);
        for w in hull.windows(2) {
            perimeter += (w[1] - w[0]).norm();
            // Relative to the first vertex, so that a hull far from the origin keeps its digits.
            twice_area -= signed_area(hull[0], w[0], w[1])?;
        }
        (perimeter.is_finite() && twice_area.is_finite()).then_some(Self {
            points: hull,
            perimeter,
            area: 0.5 * twice_area,
        })
    }

    /// ChConvexHull2D with `Method::JARVIS`: every point on the boundary, counterclockwise from the
    /// leftmost, lowest point, which is repeated at the end: the vertices of [PlanarHull::graham]
    /// and, in order along each edge, the other points within the C++ orientation threshold (twice
    /// the area of the triangle below 1e-10). Repeated points are given once. Up to three points
    /// retain their order, and the two-point perimeter is one length.
    ///
    /// With `compiled_quirks` the traversal of the compiled C++, with edge points in input order:
    /// ChConvexHull.cpp:121-125 takes the first of several points in the same direction and not the
    /// farthest, so the traversal can leave out vertices or close early when points repeat or lie
    /// on one line.
    ///
    /// Returns None for empty or nonfinite data, arithmetic failure, a nonclosing traversal, or
    /// more than 2^24 point visits.
    pub fn jarvis(points: &[Vec2], compiled_quirks: bool) -> Option<Self> {
        if compiled_quirks || points.len() <= 3 {
            return Self::wrap(points);
        }
        let vertices = Self::graham(points, false)?;
        if points.len().checked_mul(2 * vertices.points.len())? > 1 << 24 {
            return None;
        }
        let mut hull = vec![vertices.points[0]];
        // A point on two edges, as on the way back of a line, belongs to the first.
        let mut used = vec![false; points.len()];
        for edge in vertices.points.windows(2) {
            let (a, b) = (edge[0], edge[1]);
            let mut between = Vec::new();
            for (&p, used) in points.iter().zip(&mut used) {
                if !*used && on_segment(a, p, b)? && !vertices.points.contains(&p) {
                    between.push(((p - a).norm(), p));
                    *used = true;
                }
            }
            // In order along the edge; the coordinates bring repeated points together.
            between.sort_by(|(d, p), (e, q)| {
                let x = (p.x + 0.).total_cmp(&(q.x + 0.));
                let y = (p.y + 0.).total_cmp(&(q.y + 0.));
                d.total_cmp(e).then(x).then(y)
            });
            between.dedup();
            hull.extend(between.iter().map(|&(_, p)| p));
            hull.push(b);
        }
        Some(Self {
            points: hull,
            ..vertices
        })
    }

    /// The special cases of the C++ constructor and ComputeJarvis as compiled.
    fn wrap(points: &[Vec2]) -> Option<Self> {
        let n = points.len();
        let mut budget = 1usize << 24;
        if n == 0 || n > budget || !points.iter().all(|p| p.is_finite()) {
            return None;
        }
        let mut perimeter = 0.;
        let mut twice_area = 0.;
        let mut hull = Vec::new();
        if n <= 3 {
            hull.extend_from_slice(points);
            if n >= 2 {
                perimeter = (points[1] - points[0]).norm();
            }
            if let &[a, b, c] = points {
                perimeter += (c - b).norm();
                perimeter += (a - c).norm();
                twice_area = signed_area(a, b, c)?.abs();
            }
        } else {
            let mut added = vec![false; n];
            let first = (0..n).min_by(|&i, &j| {
                let (a, b) = (points[i], points[j]);
                a.x.partial_cmp(&b.x)
                    .unwrap()
                    .then_with(|| a.y.partial_cmp(&b.y).unwrap())
            })?;
            let mut current = first;
            hull.push(points[first]);
            loop {
                budget = budget.checked_sub(2 * n)?;
                let mut next = (0..n).find(|&i| i != current && !added[i])?;
                let a = points[current];
                for (i, &p) in points.iter().enumerate() {
                    if signed_area(a, p, points[next])? <= -EPS {
                        next = i;
                    }
                }
                let b = points[next];
                for (i, &p) in points.iter().enumerate() {
                    if i != current && i != next && !added[i] && on_segment(a, p, b)? {
                        hull.push(p);
                        added[i] = true;
                    }
                }
                hull.push(b);
                added[next] = true;
                if hull.len() > n + 1 {
                    return None;
                }
                perimeter += (b - a).norm();
                twice_area += signed_area(b, a, Vec2::ZERO)?;
                current = next;
                if current == first {
                    break;
                }
            }
        }
        (perimeter.is_finite() && twice_area.is_finite()).then_some(Self {
            points: hull,
            perimeter,
            area: 0.5 * twice_area,
        })
    }
}
