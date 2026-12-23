//! Expanding polytope query for nonparallel convex pairs. Support samples
//! retain both witnesses, so interpolation on a closest facet also gives
//! the two contact points, including points in the interior of a flat face.
use super::{Capsule, Contact, Cuboid, Cylinder, Frame, Vec3, EDGE_RADIUS, EPS};
use crate::geometry::capsule_box::snap;
use crate::math::Quat;

// Largest difference between the depth of a hit and the bounds of the depth,
// in units of the larger shape.
const AGREEMENT: f64 = 1e-10;

// Support points on a flat face are coplanar. Rounding alone then decides
// which facets a new point can see, and a wrong choice breaks the polytope.
// A ball of this radius swept over the difference puts these points on a
// curved surface.
const SWEEP: f64 = 1. / 64.;

// Rounding breaks the facets of a much smaller ball. At this radius a corner
// that touches the other shape still has a depth error below 1e-8.
const LEAST_SWEEP: f64 = 1e-6;

#[derive(Clone, Copy)]
pub(super) enum Shape {
    Cylinder(f64, f64),
    Capsule(f64, f64),
    Box(Vec3),
}

// A supporting plane can touch an entire disk, segment or rectangle.
// Use its center for an exact tie to avoid selecting arbitrary corners.
fn sign(x: f64) -> f64 {
    if x.abs() <= EPS {
        0.
    } else {
        x.signum()
    }
}

impl From<Cylinder> for Shape {
    fn from(c: Cylinder) -> Self {
        Self::Cylinder(c.radius(), c.height() * 0.5)
    }
}

impl From<Capsule> for Shape {
    fn from(c: Capsule) -> Self {
        Self::Capsule(c.radius(), c.height() * 0.5)
    }
}

impl From<Cuboid> for Shape {
    fn from(c: Cuboid) -> Self {
        Self::Box(c.lengths() * 0.5)
    }
}

impl Shape {
    fn size(self) -> f64 {
        match self {
            Self::Cylinder(r, h) | Self::Capsule(r, h) => r.max(h),
            Self::Box(h) => h.x.max(h.y).max(h.z),
        }
    }

    fn scaled(self, scale: f64) -> Self {
        match self {
            Self::Cylinder(r, h) => Self::Cylinder(r / scale, h / scale),
            Self::Capsule(r, h) => Self::Capsule(r / scale, h / scale),
            Self::Box(h) => Self::Box(h / scale),
        }
    }

    fn support(self, n: Vec3) -> Vec3 {
        match self {
            Self::Cylinder(r, h) => {
                let d = crate::math::hypot(n.x, n.y);
                let s = if d > EPS { r / d } else { 0. };
                Vec3::new(n.x * s, n.y * s, sign(n.z) * h)
            }
            Self::Capsule(r, h) => n * r + Vec3::Z * (sign(n.z) * h),
            Self::Box(h) => Vec3::new(sign(n.x) * h.x, sign(n.y) * h.y, sign(n.z) * h.z),
        }
    }

    fn inside(self, p: Vec3) -> bool {
        match self {
            Self::Cylinder(r, h) => crate::math::hypot(p.x, p.y) < r && p.z.abs() < h,
            Self::Capsule(r, h) => {
                crate::math::hypot(crate::math::hypot(p.x, p.y), (p.z.abs() - h).max(0.)) < r
            }
            Self::Box(h) => p.x.abs() < h.x && p.y.abs() < h.y && p.z.abs() < h.z,
        }
    }

    // A point interpolated from a coarse facet can lie inside a curved
    // shape. Recover the boundary along the same normal. In normalized
    // coordinates every shape has diameter at most four.
    fn exit(self, p: Vec3, n: Vec3) -> f64 {
        if !self.inside(p) {
            return 0.;
        }
        let (mut lo, mut hi) = (0_f64, 4_f64);
        for _ in 0..54 {
            let t = lo.midpoint(hi);
            if self.inside(p + t * n) {
                lo = t;
            } else {
                hi = t;
            }
        }
        hi
    }

    // Nearest point of the solid.
    fn project(self, p: Vec3) -> Vec3 {
        let end = |h: f64| p.z.clamp(-h, h);
        match self {
            Self::Cylinder(r, h) => {
                let s = r / crate::math::hypot(p.x, p.y).max(r);
                Vec3::new(p.x * s, p.y * s, end(h))
            }
            Self::Capsule(r, h) => {
                let center = Vec3::Z * end(h);
                let arm = p - center;
                center + arm * (r / arm.norm().max(r))
            }
            Self::Box(h) => snap(p, h),
        }
    }

    fn outside(self, p: Vec3) -> f64 {
        match self {
            Self::Cylinder(r, h) => (crate::math::hypot(p.x, p.y) - r).max(p.z.abs() - h),
            Self::Capsule(r, h) => {
                crate::math::hypot(crate::math::hypot(p.x, p.y), (p.z.abs() - h).max(0.)) - r
            }
            Self::Box(h) => (p.x.abs() - h.x).max(p.y.abs() - h.y).max(p.z.abs() - h.z),
        }
    }
}

#[derive(Clone, Copy)]
struct Pair {
    a: Shape,
    b: Shape,
    rotation: Quat,
    offset: Vec3,
    // Radius of a ball swept over the Minkowski difference. It adds the same
    // length to the support distance in every direction, so the direction of
    // the minimum does not change. Contact depths and witnesses always
    // describe the shapes themselves, without the ball.
    margin: f64,
}

#[derive(Clone, Copy)]
struct Vertex {
    a: Vec3,
    b: Vec3,
    p: Vec3,
}

impl Pair {
    fn local_b(&self, p: Vec3) -> Vec3 {
        self.rotation.conjugate().rotate(p - self.offset)
    }

    // The swept ball and the interpolation on a thin facet can leave a small
    // offset between the witnesses, normal to the contact direction. Move the
    // witness that stays closer to its shape.
    fn aligned(&self, mut hit: Contact) -> Contact {
        let b = hit.point_a + hit.normal * hit.depth;
        if (hit.point_b - b).norm() <= AGREEMENT {
            return hit;
        }
        let a = hit.point_b - hit.normal * hit.depth;
        if self.a.outside(a) < self.b.outside(self.local_b(b)) {
            hit.point_a = a;
        } else {
            hit.point_b = b;
        }
        hit
    }

    fn boundary(&self, mut hit: Contact) -> Contact {
        let inv = self.rotation.conjugate();
        let da = self.a.exit(hit.point_a, hit.normal);
        let db = self
            .b
            .exit(self.local_b(hit.point_b), inv.rotate(-hit.normal));
        hit.point_a += hit.normal * da;
        hit.point_b -= hit.normal * db;
        hit.depth -= da + db;
        hit
    }

    // When the nearest normal is perpendicular to one barrel, the other
    // shape can support it on a rim or spherical cap. Match their radial
    // directions in the barrel's transverse plane. This iteration converges
    // rapidly for the small tilts where EPA's depth is nearly constant.
    fn barrel_end(&self, sign: f64) -> Option<Contact> {
        let (ra, ha) = match self.a {
            Shape::Cylinder(r, h) | Shape::Capsule(r, h) => (r, h),
            Shape::Box(_) => return None,
        };
        let (rb, hb) = match self.b {
            Shape::Cylinder(r, h) | Shape::Capsule(r, h) => (r, h),
            Shape::Box(_) => return None,
        };
        let v = self.rotation.rotate(Vec3::Z);
        let center = self.offset + v * (sign * hb);
        let radial = |p: Vec3| Vec3::new(p.x, p.y, 0.).normalized();
        let mut n = radial(center);
        for _ in 0..16 {
            let cosine = n.dot(v);
            let u = match self.b {
                Shape::Cylinder(..) => (n - v * cosine).normalized(),
                _ => n,
            };
            let b = center - rb * u;
            let a = n * ra + Vec3::Z * b.z;
            let depth = (b - a).dot(n);
            if b.z.abs() <= ha
                && cosine * sign <= EPS
                && depth < self.margin - EPS
                && (b - a - depth * n).norm() <= 8. * EPS
            {
                return Some(Contact {
                    normal: n,
                    point_a: a,
                    point_b: b,
                    depth,
                    effective_radius: EDGE_RADIUS,
                });
            }
            n = radial(b + n * rb);
        }
        None
    }

    // A contact of a side with a side, a rim or a cap in closed form.
    fn side(&self, hit: Contact, upper: f64) -> Option<Contact> {
        let inv = self.rotation.conjugate();
        let other = Pair {
            a: self.b,
            b: self.a,
            rotation: inv,
            offset: inv.rotate(-self.offset),
            margin: self.margin,
        };
        let mut best = self.barrels().map(|(c, _)| c);
        for sign in [-1., 1.] {
            let reversed = other.barrel_end(sign).map(|c| Contact {
                normal: self.rotation.rotate(-c.normal),
                point_a: self.offset + self.rotation.rotate(c.point_b),
                point_b: self.offset + self.rotation.rotate(c.point_a),
                ..c
            });
            for candidate in [self.barrel_end(sign), reversed].into_iter().flatten() {
                if best.is_none_or(|b| candidate.depth > b.depth) {
                    best = Some(candidate);
                }
            }
        }
        // Every sampled support plane supplies an upper bound. A side
        // solution deeper than that cannot be the minimum translation.
        best.filter(|side| {
            self.margin - side.depth <= upper + 8. * EPS && side.depth <= hit.depth + 8. * EPS
        })
    }

    // A common perpendicular of the two centerlines can give the exact
    // minimum. If both cross sections contain an entire inscribed sphere
    // at the feet, their overlap is a lower bound matching the support
    // distance in this direction, even for almost coaxial barrels.
    fn barrels(&self) -> Option<(Contact, bool)> {
        let Shape::Cylinder(ra, ha) = self.a else {
            return None;
        };
        let (rb, hb, margin) = match self.b {
            Shape::Cylinder(r, h) => (r, h, r),
            Shape::Capsule(r, h) => (r, h, 0.),
            Shape::Box(_) => return None,
        };
        let v = self.rotation.rotate(Vec3::Z);
        let sin = crate::math::hypot(v.x, v.y);
        if sin <= EPS {
            return None;
        }
        let tangent = Vec3::new(v.x / sin, v.y / sin, 0.);
        let t = -self.offset.dot(tangent) / sin;
        let s = self.offset.z + t * v.z;
        if t.abs() > hb || s.abs() > ha {
            return None;
        }
        let cross = Vec3::Z.cross(tangent);
        let distance = self.offset.dot(cross);
        let normal = cross * distance.signum();
        let hit = Contact {
            normal,
            point_a: Vec3::Z * s + normal * ra,
            point_b: self.offset + v * t - normal * rb,
            depth: distance.abs() - (ra + rb),
            effective_radius: EDGE_RADIUS,
        };
        Some((hit, t.abs() + margin <= hb && s.abs() + ra <= ha))
    }

    // The search bounds the gap to 1e-12, which leaves a small error in the
    // direction. Projections from shape to shape remove it. They need one pass
    // from the sharper feature, for example a corner, and more passes for two
    // curves. The points are the nearest ones when their distance equals the
    // separation of the shapes along their difference.
    fn across(&self, mut hit: Contact) -> (Contact, bool) {
        let on_a = |p: Vec3| self.a.project(p);
        let on_b = |p: Vec3| {
            let local = self.b.project(self.local_b(p));
            self.offset + self.rotation.rotate(local)
        };
        let (from_a, from_b) = (on_b(hit.point_a), on_a(hit.point_b));
        if (from_a - hit.point_a).norm() < (from_b - hit.point_b).norm() {
            hit.point_b = from_a;
        } else {
            hit.point_a = from_b;
            hit.point_b = on_b(from_b);
        }
        for _ in 0..64 {
            let a = on_a(hit.point_b);
            let moved = (a - hit.point_a).norm();
            hit.point_a = a;
            hit.point_b = on_b(a);
            if moved <= EPS {
                break;
            }
        }
        let delta = hit.point_b - hit.point_a;
        let distance = delta.norm();
        hit.depth = hit.depth.min(distance);
        if distance > 0. {
            let normal = delta / distance;
            let separation = self.margin - self.vertex(normal).p.dot(normal);
            // Rounding hides the direction of a gap that is almost closed.
            if distance - separation <= 1e-12 {
                hit.normal = normal;
                hit.depth = distance;
                return (hit, true);
            }
        }
        (self.aligned(hit), false)
    }

    // A nonpositive support distance proves separation or tangency.
    fn support(&self, n: Vec3) -> Option<Vertex> {
        let vertex = self.vertex(n);
        (vertex.p.dot(n) > EPS).then_some(vertex)
    }

    fn vertex(&self, n: Vec3) -> Vertex {
        let a = self.a.support(n);
        let local = self.rotation.conjugate().rotate(-n);
        let b = self.offset + self.rotation.rotate(self.b.support(local));
        let mut p = a - b;
        if self.margin > 0. {
            p += n * self.margin;
        }
        Vertex { a, b, p }
    }

    // Grow a full-dimensional seed. The origin need not be inside yet:
    // negative face distances are expanded first until it is enclosed.
    fn seed(&self) -> Option<[Vertex; 4]> {
        let a = self.support(Vec3::X)?;
        let b = self.support(-Vec3::X)?;
        let line = (a.p - b.p).normalized();
        let direction = if line.z.abs() < 0.8 { Vec3::Z } else { Vec3::Y };
        let farthest = |n: Vec3| {
            let plus = self.support(n)?;
            let minus = self.support(-n)?;
            Some(if (plus.p - a.p).dot(n) > (a.p - minus.p).dot(n) {
                plus
            } else {
                minus
            })
        };
        let c = farthest(line.cross(direction).normalized())?;
        let d = farthest(line.cross(c.p - a.p).normalized())?;
        Some([a, b, c, d])
    }
}

#[derive(Clone, Copy)]
struct Face {
    ids: [usize; 3],
    normal: Vec3,
    distance: f64,
}

impl Face {
    fn new(mut ids: [usize; 3], vertices: &[Vertex], inside: Vec3) -> Option<Self> {
        let [a, b, c] = ids.map(|i| vertices[i].p);
        let cross = (b - a).cross(c - a);
        let length = cross.norm();
        if !length.is_normal() {
            return None;
        }
        let mut normal = cross / length;
        if normal.dot(inside - a) > 0. {
            normal = -normal;
            ids.swap(1, 2);
        }
        Some(Self {
            ids,
            normal,
            distance: normal.dot(a),
        })
    }

    fn contact(self, vertices: &[Vertex], margin: f64) -> Option<Contact> {
        let [p, q, r] = self.ids.map(|i| vertices[i]);
        let normal = self.normal;
        let foot = normal * self.distance;
        let u = q.p - p.p;
        let v = r.p - p.p;
        let w = foot - p.p;
        let area = normal.dot(u.cross(v));
        let beta = normal.dot(w.cross(v)) / area;
        let gamma = normal.dot(u.cross(w)) / area;
        let alpha = 1. - beta - gamma;
        if [alpha, beta, gamma]
            .iter()
            .any(|&t| !t.is_finite() || t < -1e-9)
        {
            return None;
        }
        Some(Contact {
            normal,
            depth: margin - self.distance,
            point_a: p.a * alpha + q.a * beta + r.a * gamma,
            point_b: p.b * alpha + q.b * beta + r.b * gamma,
            effective_radius: EDGE_RADIUS,
        })
    }
}

// The best hit of one expansion. The polytope lies inside the difference, so
// its nearest facet gives a lower bound of the depth. Each support distance
// is an upper bound.
struct Search {
    hit: Contact,
    // Support distance along the normal of the hit, less its depth.
    gap: f64,
    // Least support distance of all sampled directions.
    bound: f64,
    // All steps were used. The polytope is sound but too coarse.
    exhausted: bool,
}

impl Search {
    fn agrees(&self, margin: f64) -> bool {
        self.gap <= AGREEMENT && margin - self.hit.depth <= self.bound + AGREEMENT
    }
}

impl Pair {
    // Return no result for separated shapes.
    fn grow(&self, steps: usize) -> Option<Search> {
        let mut vertices = Vec::from(self.seed()?);
        let inside = vertices.iter().fold(Vec3::ZERO, |sum, v| sum + v.p * 0.25);
        let mut faces = Vec::new();
        for ids in [[0, 1, 2], [1, 2, 3], [2, 3, 0], [3, 0, 1]] {
            faces.push(Face::new(ids, &vertices, inside)?);
        }
        let mut horizon = Vec::new();
        let mut enclosed: Option<Contact> = None;
        let mut bound = f64::INFINITY;
        let mut best_gap = f64::INFINITY;
        let mut exhausted = true;
        'grow: for _ in 0..steps {
            let closest = *faces
                .iter()
                .min_by(|a, b| a.distance.total_cmp(&b.distance))?;
            // Adding a support point cannot shrink the inscribed sphere.
            // A smaller bound indicates a sliver facet with a spurious normal.
            if enclosed.is_some_and(|h| closest.distance + 8. * EPS < self.margin - h.depth) {
                exhausted = false;
                break;
            }
            let vertex = self.support(closest.normal)?;
            let upper = vertex.p.dot(closest.normal);
            bound = bound.min(upper);
            if closest.distance > EPS {
                // For coplanar triangles the perpendicular foot can lie on a
                // neighboring facet instead of the first minimum in the list.
                if let Some(hit) = closest.contact(&vertices, self.margin).or_else(|| {
                    faces
                        .iter()
                        .filter(|f| f.distance <= closest.distance + EPS)
                        .find_map(|f| f.contact(&vertices, self.margin))
                }) {
                    let gap = self.support(hit.normal)?.p.dot(hit.normal) + hit.depth - self.margin;
                    if gap < best_gap {
                        best_gap = gap;
                        enclosed = Some(hit);
                    }
                    if gap <= 1e-12 {
                        exhausted = false;
                        break;
                    }
                }
            } else if upper - closest.distance <= EPS {
                return None;
            }
            // Cancel opposite edges shared by two visible triangles. The
            // unpaired edges form the boundary of the cap that is replaced.
            horizon.clear();
            faces.retain(|f| {
                let [i, j, k] = f.ids;
                if f.normal.dot(vertex.p - vertices[i].p) <= 0. {
                    return true;
                }
                for (a, b) in [(i, j), (j, k), (k, i)] {
                    if let Some(pos) = horizon.iter().position(|&e| e == (b, a)) {
                        horizon.swap_remove(pos);
                    } else {
                        horizon.push((a, b));
                    }
                }
                false
            });
            // A triangular convex hull with V vertices has at most 2V-4
            // faces. Reject a broken horizon before it can grow unbounded.
            if horizon.is_empty() || faces.len() + horizon.len() > 2 * vertices.len() - 2 {
                exhausted = false;
                break;
            }
            let id = vertices.len();
            vertices.push(vertex);
            for &(i, j) in &horizon {
                let Some(face) = Face::new([i, j, id], &vertices, inside) else {
                    exhausted = false;
                    break 'grow;
                };
                faces.push(face);
            }
        }
        // Only use an approximate witness once a hull has proven overlap.
        enclosed.map(|hit| Search {
            hit,
            gap: best_gap,
            bound,
            exhausted,
        })
    }

    // Nearly concentric cylinders can need many indistinguishable facets.
    // Their closed forms are exact, and any other hit must agree with the
    // bounds.
    fn settle(&self, search: &Search) -> Option<Contact> {
        let agrees = search.agrees(self.margin);
        if agrees && search.gap <= 1e-12 {
            return Some(search.hit);
        }
        if agrees || search.exhausted {
            if let Some(side) = self.side(search.hit, search.bound) {
                return Some(side);
            }
        }
        agrees.then(|| self.boundary(search.hit))
    }
}

fn expand(pair: &Pair) -> Option<Contact> {
    if let Some((hit, certified)) = pair.barrels() {
        if hit.depth >= pair.margin - EPS {
            return None;
        }
        if certified {
            return Some(hit);
        }
    }
    let first = pair.grow(128)?;
    let hit = pair.settle(&first).unwrap_or_else(|| {
        // The search ended before the depth agreed with its bounds.
        let swept = Pair {
            margin: pair.margin + SWEEP,
            ..*pair
        };
        match swept.grow(512) {
            Some(second) if second.gap < first.gap => swept
                .settle(&second)
                .unwrap_or_else(|| swept.boundary(second.hit)),
            _ => pair.boundary(first.hit),
        }
    });
    Some(pair.aligned(hit))
}

// Nearest points of separated shapes within the given reach. The swept ball
// closes the gap, and the same search then finds the nearest direction.
fn nearest(pair: &Pair, reach: f64) -> Option<Contact> {
    // Two sides whose feet lie on both shapes: the closed form is exact.
    if let Some((hit, _)) = pair.barrels() {
        return Some(hit);
    }
    let mut best: Option<Contact> = None;
    let mut margin = reach;
    // A corner or an edge under a ball that is much larger than the gap has
    // almost the same depth in many directions. The bounds of the first
    // searches give a smaller ball.
    for _ in 0..8 {
        let swept = Pair { margin, ..*pair };
        let Some(search) = swept.grow(128) else {
            break;
        };
        let settled = swept.settle(&search);
        let (hit, exact) = swept.across(settled.unwrap_or_else(|| swept.boundary(search.hit)));
        if exact || settled.is_some() {
            return Some(hit);
        }
        best = Some(hit);
        let spread = search.bound + search.hit.depth - margin;
        let next = (search.hit.depth + 2. * spread).max(LEAST_SWEEP);
        if next > 0.9 * margin {
            break;
        }
        margin = next;
    }
    best
}

/// The nearest pair of points of two shapes, if they overlap or their gap is
/// less than the separation.
pub(super) fn contacts(
    first: Shape,
    a: Frame,
    other: Shape,
    b: Frame,
    separation: f64,
) -> Vec<Contact> {
    // Compute all support differences in A's frame with unit-scale lengths.
    // Large translations and underflow in cross products then disappear.
    let scale = first.size().max(other.size());
    let delta = (b.position - a.position) / scale;
    let reach = separation / scale;
    if !delta.is_finite() || delta.norm() > 4. + reach {
        return Vec::new();
    }
    let inv = a.rotation.conjugate();
    let pair = Pair {
        a: first.scaled(scale),
        b: other.scaled(scale),
        rotation: (inv * b.rotation).normalized(),
        offset: inv.rotate(delta),
        margin: 0.,
    };
    let hit = expand(&pair).or_else(|| (reach > 0.).then(|| nearest(&pair, reach)).flatten());
    let Some(mut hit) = hit else {
        return Vec::new();
    };
    hit.normal = a.rotation.rotate(hit.normal);
    hit.depth *= scale;
    hit.point_a = a.transform_point(hit.point_a * scale);
    hit.point_b = a.transform_point(hit.point_b * scale);
    if hit.depth.is_finite()
        && hit.depth < separation
        && hit.point_a.is_finite()
        && hit.point_b.is_finite()
    {
        vec![hit]
    } else {
        Vec::new()
    }
}
